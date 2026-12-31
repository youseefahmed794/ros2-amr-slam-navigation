"""Headless Gazebo stationary readiness only; no action client or motion publisher."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

ALLOWED_GZ_TO_ROS={"/clock","/wheel_odom","/imu/data","/scan","/ground_truth","/joint_states","/tf"}
EXPECTED_NODES={"map_server","amcl","controller_server","planner_server","bt_navigator"}
MAX_STATIONARY_DRIFT_M=0.05
RUN_SECONDS=60

def strip_motion_bridge(path):
    """Mutate staged disposable copy only. Refuse unknown direction/topic."""
    import yaml
    rows=yaml.safe_load(path.read_text())
    if not isinstance(rows,list):raise RuntimeError("invalid bridge config")
    kept=[];removed=[];topics=set()
    for row in rows:
        topic=row.get("ros_topic_name")
        direction=row.get("direction")
        if topic=="/cmd_vel" and direction=="ROS_TO_GZ":
            if row.get("gz_topic_name")!="/cmd_vel" or row.get("ros_type_name")!="geometry_msgs/msg/Twist":
                raise RuntimeError("unexpected motion bridge")
            removed.append(topic);continue
        if direction!="GZ_TO_ROS" or topic not in ALLOWED_GZ_TO_ROS or topic in topics:
            raise RuntimeError("unexpected bridge entry")
        topics.add(topic);kept.append(row)
    if removed!=["/cmd_vel"] or topics!=ALLOWED_GZ_TO_ROS:raise RuntimeError("bridge set mismatch")
    path.write_text(yaml.safe_dump(kept,sort_keys=False))
    return {"removed":removed,"remaining":sorted(topics),"all_read_only":True}

def group_alive(pid):
    try:os.killpg(pid,0);return True
    except ProcessLookupError:return False

def stop_group(proc):
    # Only terminate own new session group, never the user's other processes.
    for sig,seconds in ((signal.SIGINT,10),(signal.SIGTERM,5),(signal.SIGKILL,3)):
        proc.poll()
        if not group_alive(proc.pid):break
        try:os.killpg(proc.pid,sig)
        except ProcessLookupError:break
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            proc.poll()
            if not group_alive(proc.pid):break
            time.sleep(.1)
    proc.poll()
    return not group_alive(proc.pid)

def resources(pids=()):
    vals={}
    for line in Path("/proc/meminfo").read_text().splitlines():
        if line.startswith(("MemAvailable:","SwapFree:")): key,v,*_=line.split();vals[key.rstrip(":")+"_KiB"]=int(v)
    vals["disk_free_bytes"]=shutil.disk_usage(".").free
    vals["loadavg"]=list(os.getloadavg())
    # Only owned process-group totals are logged.
    out=subprocess.run(["ps","-eo","pgid=,rss=,pcpu="],capture_output=True,text=True,timeout=2,check=True)
    owned=[line.split() for line in out.stdout.splitlines() if line.strip()]
    vals["owned_rss_KiB"]=sum(int(rss) for pgid,rss,cpu in owned if int(pgid) in pids)
    vals["owned_cpu_percent"]=sum(float(cpu) for pgid,rss,cpu in owned if int(pgid) in pids)
    return vals

def enough(r):
    return r["MemAvailable_KiB"]>=2*1024*1024 and r["disk_free_bytes"]>=2*1024**3

class AmclDiagnostic:
    """Bounded aggregate counters; never influences the readiness gate."""
    KEYS=("frame_map","covariance_length_36","pose_and_covariance_finite",
          "quaternion_unit","planar_diagonal_nonnegative")
    def __init__(self):
        self.messages=0
        self.valid_messages=0
        self.failed={key:0 for key in self.KEYS}
        self.not_assessed={key:0 for key in self.KEYS}
        self.exceptions=0
        self.latest=None
        self.first_source_ns=None
        self.last_source_ns=None
        self.planar_first=None
        self.planar_latest=None
        self.planar_min=dict.fromkeys(("x_m2","y_m2","yaw_rad2"))
        self.planar_negative=dict.fromkeys(self.planar_min,0)

    def observe(self,m):
        self.messages+=1
        checks=dict.fromkeys(self.KEYS)
        try:
            p=m.pose.pose.position;q=m.pose.pose.orientation;c=m.pose.covariance
            checks["frame_map"]=bool(m.header.frame_id=="map")
            checks["covariance_length_36"]=len(c)==36
            checks["pose_and_covariance_finite"]=all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,*c))
            if all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w)):
                checks["quaternion_unit"]=abs(math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)-1)<.001
            if len(c)==36 and all(math.isfinite(c[i]) for i in (0,7,35)):
                checks["planar_diagonal_nonnegative"]=bool(min(c[0],c[7],c[35])>=0)
        except (AttributeError,TypeError,ValueError,OverflowError,IndexError):
            self.exceptions+=1
        ok=all(value is True for value in checks.values())
        self.valid_messages+=int(ok)
        for key,value in checks.items():
            if value is False:self.failed[key]+=1
            elif value is None:self.not_assessed[key]+=1
        self.latest={"valid":ok,"predicates":checks}
        # Observation only; preserve the original predicates and motion gate.
        try:
            c=m.pose.covariance
            if len(c)==36:
                values={key:float(c[index]) for key,index in
                        zip(self.planar_min,(0,7,35))}
                snapshot={key:(v if math.isfinite(v) else
                           ("NaN" if math.isnan(v) else ("+Inf" if v>0 else "-Inf")))
                          for key,v in values.items()}
                if self.planar_first is None:self.planar_first=snapshot.copy()
                self.planar_latest=snapshot
                for key,v in values.items():
                    if math.isfinite(v):
                        old=self.planar_min[key]
                        self.planar_min[key]=v if old is None else min(old,v)
                        self.planar_negative[key]+=int(v<0)
        except (AttributeError,TypeError,ValueError,OverflowError,IndexError):
            pass
        try:
            sec=m.header.stamp.sec; ns=m.header.stamp.nanosec
            if type(sec) is int and type(ns) is int and 0<=ns<1_000_000_000:
                stamp=sec*1_000_000_000+ns
                if self.first_source_ns is None:self.first_source_ns=stamp
                self.last_source_ns=stamp
        except (AttributeError,TypeError,ValueError,OverflowError):
            pass

    def report(self):
        return {"messages_received":self.messages,"messages_valid":self.valid_messages,
                "status":"no_sample" if not self.messages else
                         ("latest_valid" if self.latest["valid"] else "latest_invalid"),
                "predicate_false_counts":self.failed.copy(),
                "predicate_not_assessed_counts":self.not_assessed.copy(),
                "diagnostic_exceptions":self.exceptions,"latest":self.latest,
                "first_planar_covariance":self.planar_first,
                "latest_planar_covariance":self.planar_latest,
                "min_finite_planar_covariance":self.planar_min.copy(),
                "negative_finite_planar_counts":self.planar_negative.copy(),
                "first_source_ros_ns":self.first_source_ns,"last_source_ros_ns":self.last_source_ns}

def offered_qos_diagnostic(node):
    """Read-only endpoint query. Bounded output; no identities or GIDs."""
    try:
        infos=node.get_publishers_info_by_topic("/amcl_pose")
        return {"publisher_count":len(infos),"profiles":[
            {"reliability":info.qos_profile.reliability.name,
             "durability":info.qos_profile.durability.name}
            for info in infos[:8]],"truncated":len(infos)>8}
    except Exception as exc:
        return {"query_error_type":type(exc).__name__}

def verify_env():
    if os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST" or os.environ.get("GZ_IP")!="127.0.0.1":
        raise RuntimeError("isolated loopback environment missing")
    if not os.environ.get("GZ_PARTITION","").startswith("warehouse-stationary-ci-") or not os.environ.get("ROS_DOMAIN_ID"):
        raise RuntimeError("dedicated domains missing")
    if any(os.environ.get(v) for v in ("ROS_STATIC_PEERS","ROS_DISCOVERY_SERVER","CYCLONEDDS_URI","FASTRTPS_DEFAULT_PROFILES_FILE","FASTDDS_DEFAULT_PROFILES_FILE")):
        raise RuntimeError("external discovery override")

def verify_bridge(path):
    import yaml
    rows=yaml.safe_load(path.read_text())
    if len(rows)!=len(ALLOWED_GZ_TO_ROS) or {r["ros_topic_name"] for r in rows}!=ALLOWED_GZ_TO_ROS or any(r["direction"]!="GZ_TO_ROS" for r in rows):
        raise RuntimeError("runtime bridge is not exclusively read-only")

def observe(out):
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from rclpy.action.graph import get_action_names_and_types
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry,OccupancyGrid
    from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
    from lifecycle_msgs.srv import GetState
    from tf2_ros import Buffer,TransformListener
    verify_env()
    report={"mode":"actual_stationary_gazebo_readiness_no_goal","passed":False,
            "thresholds":{"max_stationary_drift_m":MAX_STATIONARY_DRIFT_M,"wall_seconds":RUN_SECONDS}}
    node=None
    amcl_live=AmclDiagnostic();amcl_latched=AmclDiagnostic()
    rclpy.init(args=["--ros-args","--disable-rosout-logs","--disable-external-lib-logs"])
    try:
        node=Node("warehouse_stationary_observer",enable_rosout=False)
        qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        mapq=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        clock=[];gt=[];valid={"scan":False,"wheel_odom":False,"amcl":False,"map":False}
        nonzero=[False]
        def clock_cb(m):
            t=m.clock.sec+m.clock.nanosec/1e9
            if not clock:clock.extend([t,t])
            else:clock[1]=t
        def gt_cb(m):
            p=m.pose.pose.position
            if not all(math.isfinite(v) for v in (p.x,p.y,p.z)):return
            if not gt:gt.extend([p.x,p.y,0.,0])
            gt[2]=max(gt[2],math.hypot(p.x-gt[0],p.y-gt[1]));gt[3]+=1
        def scan_cb(m):
            valid["scan"]=bool(m.ranges and any(math.isfinite(v) and m.range_min<=v<=m.range_max for v in m.ranges))
        def odom_cb(m):
            p=m.pose.pose.position
            valid["wheel_odom"]=all(math.isfinite(v) for v in (p.x,p.y,p.z))
        def amcl_cb(m):
            amcl_live.observe(m)
            p=m.pose.pose.position;q=m.pose.pose.orientation;c=m.pose.covariance
            valid["amcl"]=(m.header.frame_id=="map" and len(c)==36 and
                all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,*c)) and
                abs(math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)-1)<.001 and
                min(c[0],c[7],c[35])>=0)
        def map_cb(m):
            valid["map"]=(m.header.frame_id=="map" and m.info.width==620 and m.info.height==420
                and abs(m.info.resolution-.05)<1e-6 and len(m.data)==620*420)
        def twist_cb(m):
            if any(not math.isfinite(v) or abs(v)>1e-6 for v in (m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z)):
                nonzero[0]=True
        node.create_subscription(Clock,"/clock",clock_cb,qos)
        node.create_subscription(Odometry,"/ground_truth",gt_cb,qos)
        node.create_subscription(LaserScan,"/scan",scan_cb,qos)
        node.create_subscription(Odometry,"/wheel_odom",odom_cb,qos)
        node.create_subscription(PoseWithCovarianceStamped,"/amcl_pose",amcl_cb,qos)
        # Diagnostic only: does a reliable transient-local subscriber see a
        # retained pose missed by the original BEST_EFFORT/VOLATILE observer?
        # This callback never sets valid["amcl"] or any readiness criterion.
        node.create_subscription(PoseWithCovarianceStamped,"/amcl_pose",amcl_latched.observe,mapq)
        node.create_subscription(OccupancyGrid,"/map",map_cb,mapq)
        node.create_subscription(Twist,"/cmd_vel",twist_cb,qos)
        tf=Buffer();listener=TransformListener(tf,node)
        clients={n:node.create_client(GetState,"/"+n+"/get_state") for n in EXPECTED_NODES}
        future={};states={};deadline=time.monotonic()+RUN_SECONDS-5;stable_since=None
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            for n,c in clients.items():
                if n not in future and c.service_is_ready():future[n]=c.call_async(GetState.Request())
                f=future.get(n)
                if f is not None and f.done():
                    response=f.result();states[n]=response.current_state.label if response else "unknown"
                    future.pop(n)
            ready={
                **valid,
                "clock_advances":len(clock)==2 and clock[1]-clock[0]>=.25,
                "ground_truth_stationary":bool(gt and gt[3]>=2 and gt[2]<=MAX_STATIONARY_DRIFT_M),
                "tf_map_base":tf.can_transform("map","base_footprint",Time()),
                "nav2_active":all(states.get(n)=="active" for n in EXPECTED_NODES),
                "navigate_to_pose_graph_only":any(n=="/navigate_to_pose" and "nav2_msgs/action/NavigateToPose" in types
                    for n,types in get_action_names_and_types(node)),
                "no_nonzero_cmd_vel_observed":not nonzero[0],
            }
            report.update(checks={key: bool(value) for key, value in ready.items()},
                lifecycle=states.copy(),ground_truth_samples=gt[3] if gt else 0,
                max_stationary_drift_m=gt[2] if gt else None,clock_advance_s=clock[1]-clock[0] if clock else None)
            if nonzero[0] or (gt and gt[2]>MAX_STATIONARY_DRIFT_M):break
            if all(ready.values()):
                stable_since=stable_since or time.monotonic()
                if time.monotonic()-stable_since>=3:
                    report["passed"]=True;break
            else:stable_since=None
    except Exception as exc:
        report["error"]=str(exc)
    finally:
        report["amcl_diagnostics"]={"original_live":amcl_live.report(),
            "diagnostic_transient_local":amcl_latched.report(),
            "offered_qos":offered_qos_diagnostic(node) if node else {"query_error_type":"node_unavailable"},
            "gate_unchanged":True}
        if node:node.destroy_node()
        rclpy.shutdown()
        out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
        print(json.dumps(report,allow_nan=False),flush=True)
    return 0 if report["passed"] else 1

def run(out):
    verify_env()
    from ament_index_python.packages import get_package_share_directory
    share=Path(get_package_share_directory("amr_slam_navigation"))
    verify_bridge(share/"config/gazebo_bridge.yaml")
    if not (share/"launch/navigation.launch.py").is_file():raise RuntimeError("installed launch missing")
    pre=subprocess.run([sys.executable,"-B","-m","amr_slam_navigation.runtime_execution","check-domain"],timeout=15,check=True)
    report={"mode":"stationary_no_goal","passed":False,"resources":[],"owned_cleanup":[]}
    out.mkdir(exist_ok=False)
    processes=[]
    try:
        initial=resources();report["resources"].append(initial)
        if not enough(initial):raise RuntimeError("resource gate")
        with (out/"launch.log").open("w") as launchlog,(out/"observer.log").open("w") as observerlog:
            launch=subprocess.Popen(["xvfb-run","-a","-s","-screen 0 1280x720x24",
                "ros2","launch","amr_slam_navigation","navigation.launch.py","gui:=false","rviz:=false"],
                env={**os.environ,"LIBGL_ALWAYS_SOFTWARE":"1"},stdout=launchlog,stderr=subprocess.STDOUT,start_new_session=True)
            processes.append(launch)
            worker=subprocess.Popen([sys.executable,"-B",__file__,"--observe",str(out/"observation.json")],
                stdout=observerlog,stderr=subprocess.STDOUT,start_new_session=True)
            processes.append(worker)
            deadline=time.monotonic()+RUN_SECONDS
            while worker.poll() is None:
                if launch.poll() is not None:raise RuntimeError("launch exited early")
                if time.monotonic()>=deadline:raise RuntimeError("stationary wall deadline")
                r=resources([p.pid for p in processes]);report["resources"].append(r)
                if not enough(r):raise RuntimeError("resource gate")
                time.sleep(2)
            report["observer_exit_code"]=worker.returncode
            report["passed"]=worker.returncode==0 and json.loads((out/"observation.json").read_text())["passed"]
    except Exception as exc:
        report["error"]=str(exc)
    finally:
        for p in reversed(processes):report["owned_cleanup"].append({"pgid":p.pid,"stopped":stop_group(p)})
        report["cleanup_passed"]=all(x["stopped"] for x in report["owned_cleanup"])
        report["passed"]=report["passed"] and report["cleanup_passed"]
        (out/"result.json").write_text(json.dumps(report,indent=2)+"\n")
        print(json.dumps(report),flush=True)
    return 0 if report["passed"] else 1

def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--strip-bridge",type=Path);g.add_argument("--observe",type=Path);g.add_argument("--run",type=Path)
    a=p.parse_args()
    if a.strip_bridge:print(json.dumps(strip_motion_bridge(a.strip_bridge)));return 0
    if a.observe:return observe(a.observe)
    def terminate(signum,frame):raise KeyboardInterrupt("stationary runner interrupted")
    signal.signal(signal.SIGTERM,terminate)
    return run(a.run)
if __name__=="__main__":raise SystemExit(main())
