"""Headless Gazebo stationary readiness; opt-in isolated planning diagnostic only."""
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

def planning_enabled():
    flag=os.environ.get("WAREHOUSE_PLAN_ONLY","0")
    if flag not in ("0","1"):raise RuntimeError("invalid planning-only flag")
    if flag=="1" and os.environ.get("GITHUB_ACTIONS")!="true":
        raise RuntimeError("planning diagnostic restricted to disposable GitHub CI")
    return flag=="1"

def guard_readiness_enabled():
    flag=os.environ.get("WAREHOUSE_GUARD_READINESS","0")
    if flag not in ("0","1"):raise RuntimeError("invalid guard-readiness flag")
    if flag=="1" and (os.environ.get("GITHUB_ACTIONS")!="true" or planning_enabled()):
        raise RuntimeError("guard-readiness requires isolated CI with planning disabled")
    return flag=="1"

def actual_observer_enabled():
    flag=os.environ.get("WAREHOUSE_OBSERVER_NO_GOAL","0")
    if flag not in ("0","1"):raise RuntimeError("invalid actual-observer flag")
    if flag=="1" and not guard_readiness_enabled():
        raise RuntimeError("actual observer requires the isolated guard experiment")
    return flag=="1"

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

class LifecycleTimeline:
    """Bounded read-only audit of the unchanged get_state polling."""
    def __init__(self,names):
        self.origin=time.monotonic_ns()
        self.items={n:{"requests":0,"responses":0,"pending_since_ns":None,
                       "max_response_latency_ns":None,"last_state":None,"transitions":[],"transition_overflow":0}
                    for n in sorted(names)}
    def request(self,name):
        r=self.items[name];r["requests"]+=1
        r["pending_since_ns"]=time.monotonic_ns()-self.origin
    def response(self,name,state):
        r=self.items[name];r["responses"]+=1;now=time.monotonic_ns()-self.origin
        if r["pending_since_ns"] is not None:
            age=now-r["pending_since_ns"]
            old=r["max_response_latency_ns"]
            r["max_response_latency_ns"]=age if old is None else max(old,age)
        r["pending_since_ns"]=None
        transitions=r["transitions"]
        if r["last_state"]!=state:
            if len(transitions)<32:
                transitions.append({"state":str(state),"observer_elapsed_ns":now})
            else:r["transition_overflow"]+=1
            r["last_state"]=state
    def report(self):
        now=time.monotonic_ns()-self.origin
        return {"observer_elapsed_ns":now,"nodes":{
            n:{**r,"pending_age_ns":now-r["pending_since_ns"] if r["pending_since_ns"] is not None else None}
            for n,r in self.items.items()}}

LIFECYCLE_POLL_PERIOD_NS=500_000_000  # at most two requests/s per node
LIFECYCLE_STATE_MAX_AGE_NS=1_000_000_000  # conservative request-age, no stale active relabel
NAVIGATION_STARTUP_QUIET_NS=8_000_000_000
NAVIGATION_STARTUP_QUIET_NODES=("planner_server","controller_server","bt_navigator")

def navigation_startup_deferral_ns(value):
    """Only the two prospectively fixed A/B conditions; default preserves PR15."""
    if value=="0":return 0
    if value=="8":return NAVIGATION_STARTUP_QUIET_NS
    raise ValueError("NAV_DIAGNOSTIC_QUIET_S must be exactly 0 or 8")


class BoundedLifecyclePoller:
    """Read-only GetState cadence; no catch-up bursts or overlapping requests."""
    def __init__(self,clients,request_factory,timeline,clock=None,defer_ns_by_node=None):
        self.clients=clients;self.request_factory=request_factory;self.timeline=timeline
        self.clock=clock or time.monotonic_ns
        self.next_due={n:None for n in clients}
        self.pending={}
        self.last={}
        self.last_clock=None
        self.request_count=dict.fromkeys(clients,0)
        self.started_ns=None
        self.first_request_elapsed_ns=dict.fromkeys(clients,None)
        self.defer_ns_by_node=dict(defer_ns_by_node or {})
        if any(n not in clients or type(v) is not int or v<0 for n,v in self.defer_ns_by_node.items()):
            raise ValueError("invalid lifecycle poll startup deferral")

    def now(self):
        t=self.clock()
        if type(t) is not int or t<0 or (self.last_clock is not None and t<self.last_clock):
            raise RuntimeError("lifecycle monotonic clock invalid")
        self.last_clock=t
        return t

    def current(self,now_ns):
        # Age from request start (conservative), not late processing time.
        return {n:r["state"] for n,r in self.last.items()
                if 0<=now_ns-r["request_ns"]<=LIFECYCLE_STATE_MAX_AGE_NS}

    def step(self):
        if self.started_ns is None:
            self.started_ns=self.now()
        for n,c in self.clients.items():
            now=self.now()
            pending=self.pending.get(n)
            if pending is not None and pending["future"].done():
                response=pending["future"].result()
                state=response.current_state.label if response else "unknown"
                self.last[n]={"state":state,"state_id":getattr(response.current_state,"id",None) if response else None,
                              "request_ns":pending["request_ns"],
                              "processed_ns":now}
                self.timeline.response(n,state)
                del self.pending[n]
            # Service absence does not create requests or advance the cadence.
            # One slow pending future stays pending; never issue overlap/retry.
            # A fixed quiet window defers observer requests, not readiness predicates.
            # Localisation clients retain their original cadence so the prior gate is unchanged.
            if now-self.started_ns<self.defer_ns_by_node.get(n,0):
                continue
            if n not in self.pending and (self.next_due[n] is None or now>=self.next_due[n]) and c.service_is_ready():
                sent=self.now()
                self.next_due[n]=sent+LIFECYCLE_POLL_PERIOD_NS
                self.request_count[n]+=1
                if self.first_request_elapsed_ns[n] is None:
                    self.first_request_elapsed_ns[n]=sent-self.started_ns
                self.timeline.request(n)
                future=c.call_async(self.request_factory())
                self.pending[n]={"future":future,"request_ns":sent}
        return self.current(self.now())

    def report(self):
        t=self.clock()
        current=self.current(t)
        return {"request_period_ns":LIFECYCLE_POLL_PERIOD_NS,
                "state_max_request_age_ns":LIFECYCLE_STATE_MAX_AGE_NS,
                "max_pending_per_node":1,"no_catchup_or_retry":True,
                "requests":self.request_count.copy(),
                "startup_deferral_ns":self.defer_ns_by_node.copy(),
                "first_request_elapsed_ns":self.first_request_elapsed_ns.copy(),
                "pending_age_ns":{n:t-r["request_ns"] for n,r in self.pending.items()},
                "last_responses":{n:{**r,"request_age_ns":t-r["request_ns"],
                                     "current":n in current} for n,r in self.last.items()},
                "current_state_labels":current}

def owned_group_snapshot(pgid):
    """Read-only ps, only process rows belonging to the newly owned group."""
    try:
        out=subprocess.run(["ps","-eo","pid=,ppid=,pgid=,sid=,stat=,comm="],
            capture_output=True,text=True,timeout=.5,check=True)
        rows=[]
        for line in out.stdout.splitlines():
            cols=line.split(None,5)
            if len(cols)!=6:continue
            pid,ppid,group,sid,status,comm=cols
            if int(group)!=pgid:continue
            rows.append({"pid":int(pid),"ppid":int(ppid),"pgid":int(group),"sid":int(sid),
                "state":status,"comm":comm[:80]})
        return {"members_total":len(rows),"zombie_count":sum(r["state"].startswith("Z") for r in rows),
            "nonzombie_count":sum(not r["state"].startswith("Z") for r in rows),
            "members":rows[:32],"truncated":len(rows)>32}
    except Exception as exc:return {"snapshot_error_type":type(exc).__name__}

def snapshot_launch_before_cleanup(path,dest):
    """Capture immutable-sized bounded head+tail bytes BEFORE send of SIGINT."""
    limit=65536
    with path.open("rb") as f:
        size=os.fstat(f.fileno()).st_size
        head=f.read(min(limit,size))
        tail=b""
        if size>limit:
            f.seek(max(limit,size-limit));tail=f.read(min(limit,size-max(limit,size-limit)))
    separator=b"\n=== bounded gap omitted ===\n" if size>2*limit else b""
    dest.write_bytes(head+separator+tail)
    return {"bytes_at_capture":size,"head_bytes":len(head),"tail_bytes":len(tail),
            "gap_bytes":max(0,size-len(head)-len(tail)),"captured_before_runner_cleanup_signals":True}

def group_alive(pid):
    try:os.killpg(pid,0);return True
    except ProcessLookupError:return False

def stop_group(proc,trace=None):
    # Only terminate own new session group, never the user's other processes.
    for sig,seconds in ((signal.SIGINT,10),(signal.SIGTERM,5),(signal.SIGKILL,3)):
        proc.poll()
        if not group_alive(proc.pid):break
        if trace is not None:trace.append({"stage":"before_"+sig.name,**owned_group_snapshot(proc.pid)})
        try:os.killpg(proc.pid,sig)
        except ProcessLookupError:break
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            proc.poll()
            if not group_alive(proc.pid):break
            time.sleep(.1)
        if trace is not None:trace.append({"stage":"after_"+sig.name,**owned_group_snapshot(proc.pid)})
    proc.poll()
    if trace is not None:trace.append({"stage":"final_before_stop_gate",**owned_group_snapshot(proc.pid)})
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

class ParticleCloudDiagnostic:
    """Passive bounded summaries; a unique observed pair is still not proof of update identity."""
    MAX_PARTICLES=2000
    MAX_SOURCE_DELTA_NS=500_000_000  # diagnostic association only
    MAX_RECEIPT_DELTA_NS=1_000_000_000

    def __init__(self):
        self.cloud_messages=0
        self.pose_messages=0
        self.cloud=None
        self.pose=None

    @staticmethod
    def stamp(m):
        sec=m.header.stamp.sec; ns=m.header.stamp.nanosec
        if m.header.frame_id!="map" or type(sec) is not int or type(ns) is not int or sec<0 or not 0<=ns<1_000_000_000:
            raise ValueError("header")
        return sec*1_000_000_000+ns

    @classmethod
    def moments(cls,particles):
        if not 1<=len(particles)<=cls.MAX_PARTICLES:raise ValueError("particle_count")
        rows=[]
        for p in particles:
            t=p.pose.position;q=p.pose.orientation
            x,y,z,a,b,c,d,w=map(float,(t.x,t.y,t.z,q.x,q.y,q.z,q.w,p.weight))
            if not all(math.isfinite(v) for v in (x,y,z,a,b,c,d,w)) or w<0:
                raise ValueError("nonfinite_or_negative_weight")
            if abs(a)>1e-9 or abs(b)>1e-9 or abs(z)>1e-9 or abs(a*a+b*b+c*c+d*d-1)>1e-9:
                raise ValueError("not_planar_unit_pose")
            theta=math.atan2(2*d*c,1-2*c*c)
            rows.append((x,y,theta,w))
        total=math.fsum(p[3] for p in rows)
        if not math.isfinite(total) or total<=0 or abs(total-1)>1e-9:
            raise ValueError("weight_sum_not_normalized")
        mx=math.fsum(w*x for x,y,t,w in rows)/total
        my=math.fsum(w*y for x,y,t,w in rows)/total
        vx=math.fsum(w*(x-mx)**2 for x,y,t,w in rows)/total
        vy=math.fsum(w*(y-my)**2 for x,y,t,w in rows)/total
        cs=math.fsum(w*math.cos(t) for x,y,t,w in rows)/total
        sn=math.fsum(w*math.sin(t) for x,y,t,w in rows)/total
        resultant=math.hypot(cs,sn)
        circular=-2*math.log(resultant) if 0<resultant<=1 else None
        # Reproduce upstream accumulation order; quaternion-derived yaw can
        # differ from an internal PF angle by rounding or a full revolution.
        sw=ax=ay=xx=yy=ac=ass=0.
        for x,y,t,w in rows:
            sw+=w;ax+=w*x;ay+=w*y;xx+=w*x*x;yy+=w*y*y
            ac+=w*math.cos(t);ass+=w*math.sin(t)
        raw_resultant=math.sqrt(ac*ac+ass*ass)
        raw_circular=-2*math.log(raw_resultant) if raw_resultant>0 else None
        result={"particle_count":len(rows),"weight_sum_fsum":total,
                "weight_sum_naive":sw,
                "x_span_m":max(p[0] for p in rows)-min(p[0] for p in rows),
                "y_span_m":max(p[1] for p in rows)-min(p[1] for p in rows),
                "centered":{"x_m2":vx,"y_m2":vy,"yaw_rad2":circular},
                "normalized_resultant":resultant,
                "naive":{"x_m2":xx/sw-(ax/sw)**2,"y_m2":yy/sw-(ay/sw)**2,"yaw_rad2":raw_circular},
                "raw_resultant":raw_resultant}
        # Reject nonfinite arithmetic rather than clipping any statistic.
        json.dumps(result,allow_nan=False)
        return result

    def observe_cloud(self,m):
        self.cloud_messages+=1
        if self.cloud_messages!=1:return
        receipt=time.monotonic_ns()
        try:self.cloud={"stamp_ns":self.stamp(m),"receipt_monotonic_ns":receipt,
                        "moments":self.moments(m.particles)}
        except (AttributeError,TypeError,ValueError,OverflowError,IndexError) as exc:
            self.cloud={"error":str(exc),"receipt_monotonic_ns":receipt}

    def observe_pose(self,m):
        self.pose_messages+=1
        if self.pose_messages!=1:return
        receipt=time.monotonic_ns()
        try:
            c=m.pose.covariance
            if len(c)!=36 or not all(math.isfinite(c[i]) for i in (0,7,35)):
                raise ValueError("covariance_diagonal")
            self.pose={"stamp_ns":self.stamp(m),"receipt_monotonic_ns":receipt,
                       "diagonal":{"x_m2":float(c[0]),"y_m2":float(c[7]),"yaw_rad2":float(c[35])}}
        except (AttributeError,TypeError,ValueError,OverflowError,IndexError) as exc:
            self.pose={"error":str(exc),"receipt_monotonic_ns":receipt}

    @staticmethod
    def endpoint_summary(node,topic):
        try:
            infos=node.get_publishers_info_by_topic(topic)
            return {"publisher_count":len(infos),"endpoints":[
                {"node_name":i.node_name,"node_namespace":i.node_namespace,
                 "reliability":i.qos_profile.reliability.name,
                 "durability":i.qos_profile.durability.name} for i in infos[:8]]}
        except Exception as exc:return {"query_error_type":type(exc).__name__}

    def report(self,pose_endpoints,cloud_endpoints):
        result={"pose_messages":self.pose_messages,"cloud_messages":self.cloud_messages,
                "first_live_pose":self.pose,"first_cloud":self.cloud,
                "pose_endpoints":pose_endpoints,"cloud_endpoints":cloud_endpoints,
                "association_status":"missing_or_ambiguous",
                "exact_update_identity_proven":False,"gate_unchanged":True}
        if self.pose_messages!=1 or self.cloud_messages!=1 or not self.pose or not self.cloud or "error" in self.pose or "error" in self.cloud:
            return result
        delta=self.cloud["stamp_ns"]-self.pose["stamp_ns"]
        receipt_delta=self.cloud["receipt_monotonic_ns"]-self.pose["receipt_monotonic_ns"]
        result.update(cloud_minus_pose_source_ns=delta,cloud_minus_pose_receipt_ns=receipt_delta)
        def one_amcl(endpoints):
            rows=endpoints.get("endpoints",[])
            return endpoints.get("publisher_count")==1 and len(rows)==1 and rows[0].get("node_name")=="amcl" and rows[0].get("node_namespace")=="/"
        if not (one_amcl(pose_endpoints) and one_amcl(cloud_endpoints)):
            result["association_status"]="ambiguous_publishers";return result
        if abs(delta)>self.MAX_SOURCE_DELTA_NS or abs(receipt_delta)>self.MAX_RECEIPT_DELTA_NS:
            result["association_status"]="temporal_gap";return result
        result["association_status"]="unique_observed_pair_not_update_identity"
        m=self.cloud["moments"];p=self.pose["diagonal"]
        def finite_difference(x,y):
            if y is None:return None
            d=x-y
            return d if math.isfinite(d) else None
        result["reported_minus_recomputed"]={kind:{
            k:finite_difference(p[k],m[kind][k]) for k in p}
            for kind in ("centered","naive")}
        json.dumps(result,allow_nan=False)
        return result

# Experiment constants deliberately use the upstream Nav2 1.3.14 localization
# test's positive diagonal as a synthetic fixture, not measured sensor uncertainty.
PRIOR_DIAGONAL=(0.08,0.08,0.05)  # x/y m^2, yaw rad^2
PRIOR_POSE=(1.5,0.0,0.0)
PRIOR_STAGE=Path("/tmp/warehouse_stationary_ws/src/amr_slam_navigation/config/nav2_params.yaml")
PRIOR_MAX_AGE_NS=1_000_000_000

def prior_params(text):
    import yaml
    p=yaml.safe_load(text)["amcl"]["ros__parameters"]
    if p.get("use_sim_time") is not True or p.get("global_frame_id")!="map" or p.get("odom_frame_id")!="odom" or p.get("base_frame_id")!="base_footprint":
        raise RuntimeError("unexpected AMCL frames/time")
    if p.get("initial_pose")!={"x":1.5,"y":0.0,"z":0.0,"yaw":0.0}:
        raise RuntimeError("unexpected nominal pose")
    return p

def staged_prior_text(text):
    # Only alter the staged copy's automatic initial-pose switch. No production
    # configuration, filter noise, readiness threshold, or control changes.
    import yaml
    if prior_params(text).get("set_initial_pose") is not True:
        raise RuntimeError("unexpected source startup mode")
    old="    set_initial_pose: true\n";new="    set_initial_pose: false\n"
    if text.count(old)!=1:raise RuntimeError("ambiguous startup parameter")
    result=text.replace(old,new)
    a=yaml.safe_load(text);b=yaml.safe_load(result)
    a["amcl"]["ros__parameters"]["set_initial_pose"]=False
    if a!=b:raise RuntimeError("staged prior edit changed other parameters")
    return result

def verify_prior_environment():
    verify_env()
    if os.environ.get("GITHUB_ACTIONS")!="true":raise RuntimeError("experiment restricted to GitHub CI")

def stage_positive_prior(path):
    verify_prior_environment()
    if path.resolve()!=PRIOR_STAGE.resolve() or path.is_symlink():
        raise RuntimeError("not the disposable staged config")
    text=path.read_text();staged=staged_prior_text(text)
    path.write_text(staged)
    return {"staged_set_initial_pose":False,"only_staged_auto_init_changed":True,
            "prior_pose":PRIOR_POSE,"prior_diagonal":PRIOR_DIAGONAL}

def prior_message(factory,stamp_ns):
    if type(stamp_ns) is not int or not 0<stamp_ns<2**31*1_000_000_000:
        raise ValueError("positive simulation clock required")
    m=factory()
    m.header.frame_id="map";m.header.stamp.sec=stamp_ns//1_000_000_000
    m.header.stamp.nanosec=stamp_ns%1_000_000_000
    p=m.pose.pose.position;p.x,p.y,p.z=PRIOR_POSE
    q=m.pose.pose.orientation;q.x=q.y=q.z=0.0;q.w=1.0
    c=[0.0]*36
    for i,v in zip((0,7,35),PRIOR_DIAGONAL):c[i]=v
    if not all(math.isfinite(v) for v in c) or min(c[i] for i in (0,7,35))<=0:
        raise RuntimeError("prior covariance contract")
    m.pose.covariance=c
    return m

class PositivePriorExperiment:
    """One explicit localization initialization, never an action or velocity."""
    def __init__(self):
        self.clock_ns=None;self.clock_receipt_ns=None;self.clock_fault=False
        self.scan_ns=None;self.scan_frame=None;self.scan_receipt_ns=None
        self.pub=None;self.attempted=False;self.published=False;self.blocker=None
        self.publish_stamp_ns=None;self.publish_receipt_ns=None
        self.post_poses=0;self.valid_post_pose=None;self.precondition_checks={}

    def clock_seen(self,m):
        try:
            t=m.clock.sec*1_000_000_000+m.clock.nanosec
            if not 0<=m.clock.nanosec<1_000_000_000 or t<0 or (self.clock_ns is not None and t<self.clock_ns):
                self.clock_fault=True;return
            self.clock_ns=t;self.clock_receipt_ns=time.monotonic_ns()
        except (AttributeError,TypeError,ValueError,OverflowError):self.clock_fault=True

    def scan_seen(self,m,valid):
        self.scan_ns=None;self.scan_frame=None;self.scan_receipt_ns=None
        if not valid:return
        try:
            sec=m.header.stamp.sec;ns=m.header.stamp.nanosec
            if not m.header.frame_id or type(sec) is not int or type(ns) is not int or sec<0 or not 0<=ns<1_000_000_000:return
            self.scan_ns=sec*1_000_000_000+ns;self.scan_frame=m.header.frame_id
            self.scan_receipt_ns=time.monotonic_ns()
        except (AttributeError,TypeError,ValueError,OverflowError):pass

    def fresh(self,now_ns):
        return bool(not self.clock_fault and self.clock_ns is not None and self.clock_ns>0
            and self.scan_ns is not None and self.scan_frame and self.scan_receipt_ns is not None
            and self.clock_receipt_ns is not None and 0<=self.clock_ns-self.scan_ns<=PRIOR_MAX_AGE_NS
            and 0<=now_ns-self.scan_receipt_ns<=PRIOR_MAX_AGE_NS
            and 0<=now_ns-self.clock_receipt_ns<=PRIOR_MAX_AGE_NS)

    @staticmethod
    def sole_amcl(infos):
        return len(infos)==1 and infos[0].node_name=="amcl" and infos[0].node_namespace=="/" and infos[0].topic_type=="geometry_msgs/msg/PoseWithCovarianceStamped"

    @staticmethod
    def sole_own(infos):
        return len(infos)==1 and infos[0].node_name=="warehouse_stationary_observer" and infos[0].node_namespace=="/" and infos[0].topic_type=="geometry_msgs/msg/PoseWithCovarianceStamped"

    def maybe_initialize(self,node,factory,qos,checks,existing_pose_count,tf_ready):
        if self.attempted or self.blocker:return
        if existing_pose_count:
            self.blocker="unexpected_AMCL_pose_before_initialization";return
        if self.clock_fault:
            self.blocker="clock_regression_or_invalid";return
        now=time.monotonic_ns()
        self.precondition_checks={**checks,"fresh_clock_scan":self.fresh(now),"scan_time_tf":bool(tf_ready)}
        if not all(self.precondition_checks.values()):return
        try:
            verify_prior_environment()
            subs=node.get_subscriptions_info_by_topic("/initialpose")
            pubs=node.get_publishers_info_by_topic("/initialpose")
            if not self.sole_amcl(subs):
                # Missing discovery can recover. A different or extra endpoint cannot.
                if subs:self.blocker="unexpected_initialpose_subscriber"
                return
            if self.pub is None:
                if pubs:self.blocker="unexpected_initialpose_publisher";return
                self.pub=node.create_publisher(factory,"/initialpose",qos)
                return  # require a later loop with discovery and match confirmed
            if pubs and not self.sole_own(pubs):
                self.blocker="unexpected_initialpose_publisher";return
            if not self.sole_own(pubs) or self.pub.get_subscription_count()!=1:return
            # Recheck freshness immediately before the single allowed publish.
            if not self.fresh(time.monotonic_ns()):return
            m=prior_message(factory,self.clock_ns)
            self.attempted=True
            self.publish_stamp_ns=self.clock_ns;self.publish_receipt_ns=time.monotonic_ns()
            self.pub.publish(m)
            self.published=True
        except Exception as exc:
            self.blocker="initialpose_error:"+type(exc).__name__

    def pose_seen(self,m,valid):
        if not self.published:return
        self.post_poses+=1
        try:
            stamp=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
            if valid and m.header.frame_id=="map" and 0<=m.header.stamp.nanosec<1_000_000_000 and stamp>=self.publish_stamp_ns:
                self.valid_post_pose={"source_stamp_ns":stamp,"receipt_monotonic_ns":time.monotonic_ns(),
                    "diagonal":{"x_m2":float(m.pose.covariance[0]),"y_m2":float(m.pose.covariance[7]),"yaw_rad2":float(m.pose.covariance[35])}}
        except (AttributeError,TypeError,ValueError,OverflowError,IndexError):pass

    def report(self):
        age=(self.clock_ns-self.valid_post_pose["source_stamp_ns"]) if self.clock_ns is not None and self.valid_post_pose else None
        return {"prior_pose":PRIOR_POSE,"prior_diagonal":PRIOR_DIAGONAL,"attempted":self.attempted,"published":self.published,
                "publish_stamp_ns":self.publish_stamp_ns,"publish_receipt_ns":self.publish_receipt_ns,
                "post_publish_pose_messages":self.post_poses,"valid_post_publish_pose":self.valid_post_pose,
                "last_observed_pose_source_age_ns":age,"precondition_checks":self.precondition_checks,
                "clock_fault":self.clock_fault,"blocker":self.blocker,
                "experiment_observation_ok":bool(self.published and self.valid_post_pose and age is not None and age>=0 and not self.clock_fault and not self.blocker),
                "actual_AMCL_receipt_requires_launch_log_confirmation":True,
                "stationary_snapshot_only":True}

FRESHNESS_LIMIT_NS=1_000_000_000
PASSIVE_HOLD_NS=5_000_000_000
FORCED_INTERVAL_NS=2_000_000_000
FORCED_WAIT_NS=4_000_000_000
# Diagnostic only: schedule strictly inside the observed 10 Hz scan interval.
REQUEST_PHASE_MIN_NS=10_000_000
REQUEST_PHASE_MAX_NS=30_000_000
REQUEST_SCAN_PERIOD_MIN_NS=80_000_000
REQUEST_SCAN_PERIOD_MAX_NS=120_000_000
REQUEST_PHASE_WAIT_NS=2_000_000_000
NOMOTION_SERVICE="/request_nomotion_update"

class StationaryFreshnessExperiment:
    """Separate passive hold and, if needed, two bounded requested update epochs."""
    def __init__(self,phase_guard=False):
        self.phase="startup";self.blocker=None
        self.phase_guard=phase_guard;self.phase_wait_started_ns=None
        self.scan_period_ns=None
        self.pose_messages=0;self.pose_duplicates=0;self.pose_unique=0;self.invalid_poses=0
        self.scan_unique=0;self.scan_duplicates=0;self.scan_stamp=None
        self.latest_pose=None;self.epoch_fault=False
        self.passive=None;self.epochs=[];self.client=None;self.future=None
        self.request_attempts=0;self.completed=False;self.mode=None
        self.final_age=None;self.final_receipt_age=None

    @staticmethod
    def stamp(m):
        sec=m.header.stamp.sec;ns=m.header.stamp.nanosec
        if type(sec) is not int or type(ns) is not int or sec<0 or not 0<=ns<1_000_000_000:
            raise ValueError("invalid stamp")
        return sec*1_000_000_000+ns

    def scan_seen(self,m,valid):
        if not valid:return
        try:t=self.stamp(m)
        except (AttributeError,TypeError,ValueError):self.epoch_fault=True;return
        if self.scan_stamp is not None:
            if t<self.scan_stamp:self.epoch_fault=True;return
            if t==self.scan_stamp:self.scan_duplicates+=1;return
            self.scan_period_ns=t-self.scan_stamp
        self.scan_unique+=1;self.scan_stamp=t

    def pose_seen(self,m,valid):
        """Duplicate/retained data cannot refresh the last unique live receipt."""
        self.pose_messages+=1
        if not valid:self.invalid_poses+=1;return
        try:
            t=self.stamp(m);c=m.pose.covariance
            if m.header.frame_id!="map":raise ValueError("frame")
            if self.latest_pose is not None:
                old=self.latest_pose["source_ns"]
                if t<old:self.epoch_fault=True;return
                if t==old:self.pose_duplicates+=1;return
            self.latest_pose={"source_ns":t,"receipt_monotonic_ns":time.monotonic_ns(),
                "diagonal":{"x_m2":float(c[0]),"y_m2":float(c[7]),"yaw_rad2":float(c[35])}}
            self.pose_unique+=1
        except (AttributeError,TypeError,ValueError,IndexError,OverflowError):self.epoch_fault=True

    def ages(self,clock_ns,now):
        if self.latest_pose is None or clock_ns is None:return (None,None)
        return (clock_ns-self.latest_pose["source_ns"],now-self.latest_pose["receipt_monotonic_ns"])

    def fresh(self,clock_ns,now):
        a,b=self.ages(clock_ns,now)
        return bool(a is not None and b is not None and 0<=a<=FRESHNESS_LIMIT_NS and 0<=b<=FRESHNESS_LIMIT_NS)

    def begin_hold(self,clock_ns,now):
        if self.phase!="startup" or self.epoch_fault or self.latest_pose is None or self.scan_stamp is None or clock_ns is None:
            self.fail("startup_epoch_invalid");return
        self.passive={"start_clock_ns":clock_ns,"start_scan_ns":self.scan_stamp,
            "start_pose_unique":self.pose_unique,"start_scan_unique":self.scan_unique,
            "start_pose_source_ns":self.latest_pose["source_ns"],"observations":0,
            "stale_or_unavailable_observations":0,"max_pose_source_age_ns":None,
            "max_pose_receipt_age_ns":None}
        self.phase="passive"

    def fail(self,reason):
        self.blocker=reason;self.phase="failed";self.completed=False

    @staticmethod
    def sole_nomotion_server(node):
        if node.count_services(NOMOTION_SERVICE)!=1:return False
        rows=[types for name,types in node.get_service_names_and_types_by_node("amcl","/") if name==NOMOTION_SERVICE]
        return rows==[["std_srvs/srv/Empty"]]

    def step(self,node,empty_type,clock_ns,clock_fault,scan_fresh,tf_ready,ready,now=None):
        if self.phase in ("startup","failed","done"):return
        if now is None:now=time.monotonic_ns()
        if self.epoch_fault or clock_fault or clock_ns is None:
            self.fail("clock_or_source_epoch_fault");return
        if not all(ready.values()):
            self.fail("original_readiness_gate_lost");return
        self.final_age,self.final_receipt_age=self.ages(clock_ns,now)
        if self.phase=="passive":
            p=self.passive;p["observations"]+=1
            if not self.fresh(clock_ns,now):p["stale_or_unavailable_observations"]+=1
            for key,value in (("max_pose_source_age_ns",self.final_age),("max_pose_receipt_age_ns",self.final_receipt_age)):
                if value is not None:p[key]=value if p[key] is None else max(p[key],value)
            if clock_ns-p["start_clock_ns"]<PASSIVE_HOLD_NS:return
            p.update(end_clock_ns=clock_ns,end_scan_ns=self.scan_stamp,
                end_pose_source_ns=self.latest_pose["source_ns"],new_unique_poses=self.pose_unique-p["start_pose_unique"],
                new_unique_scans=self.scan_unique-p["start_scan_unique"],end_pose_source_age_ns=self.final_age)
            if not scan_fresh or p["new_unique_scans"]<10 or self.scan_stamp<=p["start_scan_ns"]:
                self.fail("passive_scan_progression_not_verified");return
            if p["stale_or_unavailable_observations"]==0 and p["new_unique_poses"]>=2:
                p["assessment"]="continuous_freshness_in_observed_hold"
                self.mode="passive";self.completed=True;self.phase="done";return
            p["assessment"]="freshness_not_continuously_observed_not_localization_failure"
            self.phase="request_ready"
        if self.phase=="between":
            last=self.epochs[-1]
            if clock_ns-last["complete_clock_ns"]<FORCED_INTERVAL_NS:return
            if self.scan_unique<=last["complete_scan_unique"]:return
            self.phase="request_ready"
        if self.phase=="request_ready":
            if self.phase_guard:
                if self.phase_wait_started_ns is None:self.phase_wait_started_ns=now
                if now-self.phase_wait_started_ns>REQUEST_PHASE_WAIT_NS:
                    self.fail("nomotion_request_phase_timeout_no_request");return
            if not scan_fresh or not tf_ready or self.latest_pose is None or self.latest_pose["source_ns"]>=clock_ns:return
            try:
                verify_prior_environment()
                if not PositivePriorExperiment.sole_amcl(node.get_publishers_info_by_topic("/amcl_pose")):
                    self.fail("ambiguous_AMCL_pose_publisher");return
                n=node.count_services(NOMOTION_SERVICE)
                if n==0:return
                if n!=1 or not self.sole_nomotion_server(node):
                    self.fail("ambiguous_nomotion_service");return
                if self.client is None:
                    if node.count_clients(NOMOTION_SERVICE)!=0:
                        self.fail("unexpected_nomotion_client");return
                    self.client=node.create_client(empty_type,NOMOTION_SERVICE)
                    return
                count=node.count_clients(NOMOTION_SERVICE)
                if count>1:
                    self.fail("unexpected_nomotion_client");return
                if count!=1 or not self.client.service_is_ready():return
                if self.request_attempts>=2:
                    self.fail("request_budget_exhausted");return
                stamp=clock_ns
                scan_phase_ns=stamp-self.scan_stamp if self.scan_stamp is not None else None
                if self.phase_guard and not (self.scan_period_ns is not None and
                    REQUEST_SCAN_PERIOD_MIN_NS<=self.scan_period_ns<=REQUEST_SCAN_PERIOD_MAX_NS and
                    scan_phase_ns is not None and REQUEST_PHASE_MIN_NS<=scan_phase_ns<=REQUEST_PHASE_MAX_NS):
                    return
                self.phase_wait_started_ns=None
                self.request_attempts+=1
                epoch={"number":self.request_attempts,"request_source_epoch_ns":stamp,
                    "request_receipt_monotonic_ns":time.monotonic_ns(),"prior_pose_source_ns":self.latest_pose["source_ns"],
                    "prior_pose_unique":self.pose_unique,"prior_scan_unique":self.scan_unique,
                    "prior_scan_ns":self.scan_stamp,"request_scan_phase_ns":scan_phase_ns,
                    "observed_scan_period_ns":self.scan_period_ns,"response_received":False,"success":False}
                self.epochs.append(epoch)
                self.phase="await_epoch";self.future=self.client.call_async(empty_type.Request())
            except Exception as exc:self.fail("nomotion_request_error:"+type(exc).__name__)
            return
        if self.phase=="await_epoch":
            e=self.epochs[-1]
            if now-e["request_receipt_monotonic_ns"]>FORCED_WAIT_NS:
                self.fail("nomotion_epoch_timeout_no_retry");return
            try:
                if self.future.done() and not e["response_received"]:
                    response=self.future.result()
                    if not isinstance(response,empty_type.Response):
                        self.fail("nomotion_response_type_or_failure");return
                    e["response_received"]=True;e["response_receipt_monotonic_ns"]=now
            except Exception as exc:
                self.fail("nomotion_response_error:"+type(exc).__name__);return
            p=self.latest_pose
            if not e["response_received"] or p is None or self.pose_unique<=e["prior_pose_unique"]:return
            if not (p["source_ns"]>e["request_source_epoch_ns"] and p["source_ns"]>e["prior_pose_source_ns"]
                    and p["receipt_monotonic_ns"]>=e["request_receipt_monotonic_ns"]):
                # A delayed old scan/message cannot satisfy a later epoch.
                return
            if not self.fresh(clock_ns,now) or not scan_fresh or not tf_ready or self.scan_stamp<p["source_ns"] or self.scan_unique<=e["prior_scan_unique"]:
                return
            try:
                if not PositivePriorExperiment.sole_amcl(node.get_publishers_info_by_topic("/amcl_pose")) or not self.sole_nomotion_server(node) or node.count_clients(NOMOTION_SERVICE)!=1:
                    self.fail("epoch_endpoint_identity_not_unique");return
            except Exception as exc:
                self.fail("epoch_endpoint_check_error:"+type(exc).__name__);return
            e.update(success=True,pose=dict(p),complete_clock_ns=clock_ns,
                complete_scan_ns=self.scan_stamp,complete_scan_unique=self.scan_unique,
                pose_source_age_ns=self.final_age,pose_receipt_age_ns=self.final_receipt_age)
            self.future=None
            if self.request_attempts==2:
                self.phase="done";self.completed=True;self.mode="two_explicit_nomotion_updates"
            else:self.phase="between"

    def report(self):
        return {"phase":self.phase,"completed":self.completed,"mode":self.mode,"blocker":self.blocker,
            "pose_messages":self.pose_messages,"pose_unique":self.pose_unique,"pose_duplicates":self.pose_duplicates,
            "invalid_poses":self.invalid_poses,"scan_unique":self.scan_unique,"scan_duplicates":self.scan_duplicates,
            "source_epoch_fault":self.epoch_fault,"passive_hold":self.passive,"request_attempts":self.request_attempts,
            "requested_update_epochs":self.epochs,"last_live_pose":self.latest_pose,
            "latest_pose_source_age_ns":self.final_age,"latest_pose_receipt_age_ns":self.final_receipt_age,
            "request_phase_guard_enabled":self.phase_guard,
            "request_phase_window_ns":[REQUEST_PHASE_MIN_NS,REQUEST_PHASE_MAX_NS] if self.phase_guard else None,
            "request_phase_wait_ns":REQUEST_PHASE_WAIT_NS if self.phase_guard else None,
            "no_pose_relabeling":True,"continuous_freshness_observed_during_sampled_hold":self.completed and self.mode=="passive",
            "requested_updates_are_not_autonomous_periodic_localization":True,
            "no_movement_or_navigation_claim":True}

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
    from rclpy.clock import ClockType
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from rclpy.action.graph import get_action_names_and_types
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan,Imu
    from nav_msgs.msg import Odometry,OccupancyGrid
    from nav2_msgs.msg import ParticleCloud
    from geometry_msgs.msg import PoseWithCovarianceStamped,Twist
    from lifecycle_msgs.srv import GetState
    from std_srvs.srv import Empty
    from tf2_ros import Buffer,TransformListener
    verify_prior_environment()
    plan_probe=None;guard_probe=None
    polled_nodes=EXPECTED_NODES
    if guard_readiness_enabled():
        from ament_index_python.packages import get_package_share_directory
        from readiness_contract import LIFECYCLE
        from guard_readiness_probe import GuardReadinessProbe,valid_pose
        from rclpy.action.graph import get_action_server_names_and_types_by_node
        bridge_path=Path(get_package_share_directory("amr_slam_navigation"))/"config/gazebo_bridge.yaml"
        verify_bridge(bridge_path)
        guard_probe=GuardReadinessProbe()
        polled_nodes=set(LIFECYCLE)
    if planning_enabled():
        from ament_index_python.packages import get_package_share_directory
        verify_bridge(Path(get_package_share_directory("amr_slam_navigation"))/"config/gazebo_bridge.yaml")
        from planning_probe import PlanningProbe
        from rclpy.action import ActionClient
        from rclpy.action.graph import get_action_server_names_and_types_by_node
        from nav2_msgs.action import ComputePathToPose
        plan_probe=PlanningProbe()
    report={"mode":"actual_stationary_guard_readiness" if guard_probe is not None else ("actual_stationary_gazebo_planning_only" if plan_probe is not None else "actual_stationary_gazebo_readiness_no_goal"),"passed":False,
            "thresholds":{"max_stationary_drift_m":MAX_STATIONARY_DRIFT_M,"wall_seconds":RUN_SECONDS}}
    node=None
    amcl_live=AmclDiagnostic();amcl_latched=AmclDiagnostic()
    particle_diagnostic=ParticleCloudDiagnostic()
    positive_prior=PositivePriorExperiment()
    freshness=StationaryFreshnessExperiment(phase_guard=True)
    lifecycle_timeline=LifecycleTimeline(polled_nodes)
    lifecycle_poller=None
    rclpy.init(args=["--ros-args","--disable-rosout-logs","--disable-external-lib-logs"])
    try:
        node=Node("warehouse_stationary_observer",enable_rosout=False)
        qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        mapq=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        priorq=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
        clock=[];gt=[];valid={"scan":False,"wheel_odom":False,"amcl":False,"map":False}
        nonzero=[False];map_snapshot=[None]
        def clock_cb(m):
            positive_prior.clock_seen(m)
            if guard_probe:guard_probe.clock_seen(m)
            t=m.clock.sec+m.clock.nanosec/1e9
            if not clock:clock.extend([t,t])
            else:clock[1]=t
        def gt_cb(m):
            if guard_probe:
                speed=(m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.angular.z)
                guard_probe.sample("ground_truth",m.header,valid_pose(m.pose.pose) and all(math.isfinite(v) for v in speed))
            p=m.pose.pose.position
            if not all(math.isfinite(v) for v in (p.x,p.y,p.z)):return
            if not gt:gt.extend([p.x,p.y,0.,0])
            gt[2]=max(gt[2],math.hypot(p.x-gt[0],p.y-gt[1]));gt[3]+=1
        def scan_cb(m):
            valid["scan"]=bool(m.ranges and any(math.isfinite(v) and m.range_min<=v<=m.range_max for v in m.ranges))
            if guard_probe:guard_probe.sample("scan",m.header,valid["scan"])
            positive_prior.scan_seen(m,valid["scan"])
            freshness.scan_seen(m,valid["scan"])
        def odom_cb(m):
            p=m.pose.pose.position
            valid["wheel_odom"]=all(math.isfinite(v) for v in (p.x,p.y,p.z))
            if guard_probe:guard_probe.sample("wheel_odom",m.header,valid_pose(m.pose.pose))
        def amcl_cb(m):
            amcl_live.observe(m)
            particle_diagnostic.observe_pose(m)
            p=m.pose.pose.position;q=m.pose.pose.orientation;c=m.pose.covariance
            valid["amcl"]=(m.header.frame_id=="map" and len(c)==36 and
                all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,*c)) and
                abs(math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)-1)<.001 and
                min(c[0],c[7],c[35])>=0)
            if guard_probe:guard_probe.amcl_seen(m)
            positive_prior.pose_seen(m,valid["amcl"])
            freshness.pose_seen(m,valid["amcl"])
        def map_cb(m):
            valid["map"]=(m.header.frame_id=="map" and m.info.width==620 and m.info.height==420
                and abs(m.info.resolution-.05)<1e-6 and len(m.data)==620*420)
            if valid["map"] and plan_probe is not None:map_snapshot[0]=m
        def twist_cb(m):
            if any(not math.isfinite(v) or abs(v)>1e-6 for v in (m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z)):
                nonzero[0]=True
        node.create_subscription(Clock,"/clock",clock_cb,qos)
        node.create_subscription(Odometry,"/ground_truth",gt_cb,qos)
        node.create_subscription(LaserScan,"/scan",scan_cb,qos)
        node.create_subscription(Odometry,"/wheel_odom",odom_cb,qos)
        node.create_subscription(ParticleCloud,"/particle_cloud",particle_diagnostic.observe_cloud,qos)
        node.create_subscription(PoseWithCovarianceStamped,"/amcl_pose",amcl_cb,qos)
        # Diagnostic only: does a reliable transient-local subscriber see a
        # retained pose missed by the original BEST_EFFORT/VOLATILE observer?
        # This callback never sets valid["amcl"] or any readiness criterion.
        node.create_subscription(PoseWithCovarianceStamped,"/amcl_pose",amcl_latched.observe,mapq)
        node.create_subscription(OccupancyGrid,"/map",map_cb,mapq)
        node.create_subscription(Twist,"/cmd_vel",twist_cb,qos)
        if guard_probe:node.create_subscription(Imu,"/imu/data",guard_probe.imu_seen,qos)
        tf=Buffer();listener=TransformListener(tf,node)
        clients={n:node.create_client(GetState,"/"+n+"/get_state") for n in (sorted(polled_nodes) if guard_probe else polled_nodes)}
        quiet_nodes=(polled_nodes-{"map_server","amcl"}) if guard_probe else NAVIGATION_STARTUP_QUIET_NODES
        lifecycle_poller=BoundedLifecyclePoller(clients,GetState.Request,lifecycle_timeline,
            defer_ns_by_node={n:navigation_startup_deferral_ns(os.environ.get("NAV_DIAGNOSTIC_QUIET_S","8"))
                              for n in quiet_nodes})
        states={};deadline=time.monotonic()+RUN_SECONDS-5;stable_since=None
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            states=lifecycle_poller.step()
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
            if not positive_prior.attempted and not positive_prior.blocker:
                tf_prior=False
                if positive_prior.scan_ns is not None and positive_prior.scan_frame:
                    try:
                        scan_time=Time(nanoseconds=positive_prior.scan_ns,clock_type=ClockType.ROS_TIME)
                        tf_prior=tf.can_transform("odom","base_footprint",scan_time) and tf.can_transform("base_footprint",positive_prior.scan_frame,scan_time)
                    except Exception:pass
                initial_checks={"map":valid["map"],"scan":valid["scan"],"wheel_odom":valid["wheel_odom"],
                    "clock_advances":ready["clock_advances"],"ground_truth_stationary":ready["ground_truth_stationary"],
                    "ground_truth_at_nominal":bool(gt and math.hypot(gt[0]-PRIOR_POSE[0],gt[1]-PRIOR_POSE[1])<=MAX_STATIONARY_DRIFT_M),
                    "zero_commands":ready["no_nonzero_cmd_vel_observed"],
                    "amcl_active":states.get("amcl")=="active","map_server_active":states.get("map_server")=="active"}
                positive_prior.maybe_initialize(node,PoseWithCovarianceStamped,priorq,initial_checks,
                    amcl_live.messages+amcl_latched.messages,tf_prior)
            if all(ready.values()):
                stable_since=stable_since or time.monotonic()
                if time.monotonic()-stable_since>=3 and freshness.phase=="startup":
                    report["startup_original_gate_passed"]=True
                    freshness.begin_hold(positive_prior.clock_ns,time.monotonic_ns())
            else:stable_since=None
            if freshness.phase!="startup":
                fresh_tf=False
                if (freshness.phase in ("passive","request_ready","between","await_epoch") or ((plan_probe is not None or guard_probe is not None) and freshness.completed)) and positive_prior.scan_ns is not None and positive_prior.scan_frame:
                    try:
                        scan_time=Time(nanoseconds=positive_prior.scan_ns,clock_type=ClockType.ROS_TIME)
                        fresh_tf=tf.can_transform("odom","base_footprint",scan_time) and tf.can_transform("base_footprint",positive_prior.scan_frame,scan_time)
                    except Exception:pass
                freshness.step(node,Empty,positive_prior.clock_ns,positive_prior.clock_fault,
                    positive_prior.fresh(time.monotonic_ns()),fresh_tf,ready)
                if freshness.phase=="failed":break
                if freshness.completed:
                    if guard_probe is not None:
                        now=time.monotonic_ns()
                        guard_probe.step(node,get_action_server_names_and_types_by_node,lifecycle_poller,ready,
                            positive_prior.fresh(now) and fresh_tf,freshness.fresh(positive_prior.clock_ns,now),
                            lambda:verify_bridge(bridge_path),now)
                        if guard_probe.phase in ("done","failed"):break
                        continue
                    if plan_probe is None:break
                    start_xy=None
                    try:
                        tr=tf.lookup_transform("map","base_footprint",Time()).transform.translation
                        if all(math.isfinite(v) for v in (tr.x,tr.y)):start_xy=(float(tr.x),float(tr.y))
                    except Exception:pass
                    now=time.monotonic_ns()
                    plan_probe.step(node,ComputePathToPose,ActionClient,get_action_server_names_and_types_by_node,
                        verify_prior_environment,positive_prior.clock_ns,start_xy,map_snapshot[0],ready,
                        positive_prior.fresh(now) and fresh_tf,freshness.fresh(positive_prior.clock_ns,now),now)
                    if plan_probe.phase in ("done","failed"):break
    except Exception as exc:
        report["error"]=str(exc)
    finally:
        report["amcl_diagnostics"]={"original_live":amcl_live.report(),
            "diagnostic_transient_local":amcl_latched.report(),
            "offered_qos":offered_qos_diagnostic(node) if node else {"query_error_type":"node_unavailable"},
            "gate_unchanged":True}
        pose_eps=particle_diagnostic.endpoint_summary(node,"/amcl_pose") if node else {}
        cloud_eps=particle_diagnostic.endpoint_summary(node,"/particle_cloud") if node else {}
        report["particle_cloud_diagnostic"]=particle_diagnostic.report(pose_eps,cloud_eps)
        report["original_runtime_gate_passed"]=bool(report.get("startup_original_gate_passed",False) and all(report.get("checks",{}).values()))
        report["positive_prior_experiment"]=positive_prior.report()
        report["stationary_freshness_experiment"]=freshness.report()
        report["startup_lifecycle_diagnostic_only"]=False
        report["no_requested_nomotion_updates"]=freshness.request_attempts==0
        report["lifecycle_timeline"]=lifecycle_timeline.report()
        report["bounded_lifecycle_polling"]=lifecycle_poller.report() if lifecycle_poller else {"unavailable":True}
        report["planning_only_experiment"]=plan_probe.report if plan_probe is not None else {"enabled":False}
        report["guard_readiness_experiment"]=guard_probe.report if guard_probe is not None else {"enabled":False}
        report["passed"]=bool(report["original_runtime_gate_passed"] and report["positive_prior_experiment"]["experiment_observation_ok"] and freshness.completed and (plan_probe is None or plan_probe.report["passed"]) and (guard_probe is None or guard_probe.report["passed"]))
        if node:node.destroy_node()
        rclpy.shutdown()
        out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
        print(json.dumps(report,allow_nan=False),flush=True)
    return 0 if report["passed"] else 1

def run(out):
    verify_prior_environment()
    planning_enabled()
    guard_readiness_enabled()
    actual_observer=actual_observer_enabled()
    from ament_index_python.packages import get_package_share_directory
    share=Path(get_package_share_directory("amr_slam_navigation"))
    verify_bridge(share/"config/gazebo_bridge.yaml")
    if prior_params((share/"config/nav2_params.yaml").read_text()).get("set_initial_pose") is not False:
        raise RuntimeError("automatic initialization not disabled in staged config")
    if not (share/"launch/navigation.launch.py").is_file():raise RuntimeError("installed launch missing")
    pre=subprocess.run([sys.executable,"-B","-m","amr_slam_navigation.runtime_execution","check-domain"],timeout=15,check=True)
    report={"mode":"stationary_no_goal","passed":False,"resources":[],"owned_cleanup":[]}
    out.mkdir(exist_ok=False)
    processes=[]
    try:
        initial=resources();report["resources"].append(initial)
        if not enough(initial):raise RuntimeError("resource gate")
        with (out/"launch.log").open("w") as launchlog,(out/"observer.log").open("w") as observerlog,(out/"actual_runtime_observer.log").open("w") as actuallog:
            launch=subprocess.Popen(["xvfb-run","-a","-s","-screen 0 1280x720x24",
                "ros2","launch","amr_slam_navigation","navigation.launch.py","gui:=false","rviz:=false"],
                env={**os.environ,"LIBGL_ALWAYS_SOFTWARE":"1"},stdout=launchlog,stderr=subprocess.STDOUT,start_new_session=True)
            processes.append(launch)
            worker=subprocess.Popen([sys.executable,"-B",__file__,"--observe",str(out/"observation.json")],
                stdout=observerlog,stderr=subprocess.STDOUT,start_new_session=True)
            processes.append(worker)
            actual=None
            if actual_observer:
                actual=subprocess.Popen([sys.executable,"-B",__file__,"--actual-observer",
                    str(out/"actual_runtime_observer.json")],stdout=actuallog,stderr=subprocess.STDOUT,start_new_session=True)
                processes.append(actual)
            deadline=time.monotonic()+RUN_SECONDS
            while worker.poll() is None or (actual is not None and actual.poll() is None):
                if launch.poll() is not None:raise RuntimeError("launch exited early")
                if time.monotonic()>=deadline:raise RuntimeError("stationary wall deadline")
                r=resources([p.pid for p in processes]);report["resources"].append(r)
                if not enough(r):raise RuntimeError("resource gate")
                time.sleep(2)
            report["observer_exit_code"]=worker.returncode
            report["passed"]=worker.returncode==0 and json.loads((out/"observation.json").read_text())["passed"]
            if actual is not None:
                report["actual_observer_exit_code"]=actual.returncode
                evidence_path=out/"actual_runtime_observer.json"
                actual_report=json.loads(evidence_path.read_text()) if evidence_path.is_file() else {}
                report["actual_observer_passed"]=bool(actual.returncode==0
                    and actual_report.get("observation_mode")=="extracted_pr22_read_only_observer_no_goal"
                    and actual_report.get("passive_snapshot_passed") is True
                    and actual_report.get("action_clients_created")==0
                    and actual_report.get("no_navigation_goal_sent") is True
                    and actual_report.get("readiness_all_checks_passed") is False)
                report["passed"]=report["passed"] and report["actual_observer_passed"]
    except Exception as exc:
        report["error"]=str(exc)
    finally:
        if (out/"launch.log").is_file():
            try:report["pre_cleanup_launch_capture"]=snapshot_launch_before_cleanup(out/"launch.log",out/"launch_before_cleanup.log")
            except Exception as exc:report["pre_cleanup_launch_capture"]={"capture_error_type":type(exc).__name__}
        for p in reversed(processes):
            trace=[];stopped=stop_group(p,trace)
            report["owned_cleanup"].append({"pgid":p.pid,"stopped":stopped,"leader_returncode":p.returncode,"signals":trace})
        report["cleanup_passed"]=all(x["stopped"] for x in report["owned_cleanup"])
        report["passed"]=report["passed"] and report["cleanup_passed"]
        (out/"result.json").write_text(json.dumps(report,indent=2)+"\n")
        print(json.dumps(report),flush=True)
    return 0 if report["passed"] else 1

def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--strip-bridge",type=Path);g.add_argument("--observe",type=Path);g.add_argument("--run",type=Path)
    g.add_argument("--stage-positive-prior",type=Path)
    g.add_argument("--actual-observer",type=Path)
    a=p.parse_args()
    if a.strip_bridge:print(json.dumps(strip_motion_bridge(a.strip_bridge)));return 0
    if a.stage_positive_prior:print(json.dumps(stage_positive_prior(a.stage_positive_prior)));return 0
    if a.actual_observer:
        if not actual_observer_enabled():raise RuntimeError("actual observer flag required")
        verify_prior_environment()
        from amr_slam_navigation.runtime_validation import make_plan
        from runtime_observer_read_only import probe
        plan=make_plan("straight",int(os.environ["ROS_DOMAIN_ID"]),os.environ["GZ_PARTITION"],
                       startup_seconds=RUN_SECONDS-6,goal_timeout=1.0)
        return 0 if probe(a.actual_observer,plan) else 1
    if a.observe:return observe(a.observe)
    def terminate(signum,frame):raise KeyboardInterrupt("stationary runner interrupted")
    signal.signal(signal.SIGTERM,terminate)
    return run(a.run)
if __name__=="__main__":raise SystemExit(main())
