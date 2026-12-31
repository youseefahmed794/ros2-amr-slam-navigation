"""CI-only snapshot of integrated guard inputs on a stationary read-only robot.

No action client, goal send, service cancel, velocity publisher or motion.
The original stationary harness owns the simulation and no-motion epochs.
"""
import math
import time
from amr_slam_navigation.runtime_guard_contract import readiness, LIFECYCLE
from amr_slam_navigation.runtime_guard_adapter import Witness, source_ns

MAX_WAIT_NS=250_000_000
def valid_pose(msg):
    p,q=msg.position,msg.orientation
    return all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) and abs(math.hypot(q.x,q.y,q.z,q.w)-1.)<=.001

def stationary_amcl_predicate(m):
    p=m.pose.pose.position;q=m.pose.pose.orientation;c=m.pose.covariance
    # Exact original observer expression. Its final comparison may be a
    # NumPy Boolean because native Jazzy covariance is a fixed numeric array.
    return (m.header.frame_id=="map" and len(c)==36 and
            all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,*c)) and
            abs(math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)-1)<.001 and
            min(c[0],c[7],c[35])>=0)

def attributed(node,query):
    expected={"/navigate_to_pose":("bt_navigator","/","nav2_msgs/action/NavigateToPose"),
              "/compute_path_to_pose":("planner_server","/","nav2_msgs/action/ComputePathToPose")}
    try:
        nodes=node.get_node_names_and_namespaces();seen={key:[] for key in expected}
        for name,ns in set(nodes):
            for action,types in query(node,name,ns):
                if action in seen:seen[action].append((name,ns,tuple(types)))
        return all(seen[k]==[(v[0],v[1],(v[2],))] and nodes.count((v[0],v[1]))==1 for k,v in expected.items())
    except Exception:return False

class GuardReadinessProbe:
    def __init__(self):
        self.witness=Witness();self.started=None;self.phase="waiting"
        self.report={"enabled":True,"passed":False,"scope":"stationary_guard_inputs_only",
                     "no_action_client_or_motion_goal":True,"wait_limit_wall_ns":MAX_WAIT_NS}
    def clock_seen(self,m,now=None):
        self.witness.clock_sample(source_ns(m.clock),time.monotonic_ns() if now is None else now)
    def sample(self,name,header,valid,now=None):
        self.witness.sample(name,source_ns(header),time.monotonic_ns() if now is None else now,valid)
    def amcl_seen(self,m,now=None):
        # Normalize this computed predicate only, not arbitrary validity flags
        # or the pose itself. Keep Witness.sample strict and all checks intact.
        self.sample("amcl_pose",m.header,bool(stationary_amcl_predicate(m)),now)
    def imu_seen(self,m):
        q=m.orientation
        norm=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        self.sample("imu",m.header,math.isfinite(norm) and abs(norm-1.)<=.001)
    def step(self,node,query,poller,ready,scan_tf_fresh,pose_fresh,verify_bridge,now=None):
        if self.phase in ("done","failed"):return
        if now is None:now=time.monotonic_ns()
        if self.started is None:self.started=now
        if now-self.started>MAX_WAIT_NS:
            self.phase="failed";self.report["blocker"]="snapshot_confirmation_timeout";return
        if not all(ready.values()) or not scan_tf_fresh or not pose_fresh:
            self.phase="failed";self.report["blocker"]="original_stationary_freshness_gate_lost";return
        try:
            verify_bridge()
            absent=all(x.node_name!="ros_gz_bridge" for x in node.get_subscriptions_info_by_topic("/cmd_vel"))
            for name in LIFECYCLE:
                row=poller.last.get(name)
                if row is not None:
                    self.witness.lifecycle_reply(name,row.get("state_id"),row["state"],row["request_ns"],row["processed_ns"])
            self.witness.pending=set(poller.pending)
            checks=readiness(now,self.witness.previous_clock,self.witness.clock,
                             self.witness.effective_lifecycle(),self.witness.streams,
                             attributed(node,query),all(ready.values()))
            checks.update(no_clock_fault=not self.witness.clock_fault,
                          no_invalid_stream=not self.witness.stream_faults,
                          installed_read_only_bridge=True,bridge_no_cmd_vel_subscription=absent)
            snapshot={"checks":checks,"clock_ns":self.witness.clock.source if self.witness.clock else None,
                      "streams":{n:{"source_ns":v.source,"receipt_ns":v.receipt,
                          "source_age_ns":self.witness.clock.source-v.source if self.witness.clock else None,
                          "receipt_age_ns":now-v.receipt} for n,v in self.witness.streams.items()},
                      "lifecycle":{n:{"state_id":r.state,"label":r.label,
                          "request_age_ns":now-r.requested,"receipt_age_ns":now-r.received,
                          "pending":n in self.witness.pending} for n,r in self.witness.lifecycle.items()},
                      "invalid_streams":sorted(self.witness.stream_faults),
                      "elapsed_wall_ns":now-self.started}
            self.report.setdefault("first_snapshot",snapshot)
            self.report["last_snapshot"]=snapshot
            if all(checks.values()):
                self.phase="done";self.report["passed"]=True
            elif not absent or self.witness.clock_fault or self.witness.stream_faults:
                self.phase="failed";self.report["blocker"]="unsafe_or_invalid_evidence"
        except Exception as exc:
            self.phase="failed";self.report["blocker"]="guard_snapshot_error:"+type(exc).__name__
