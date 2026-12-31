"""CI-only bounded ComputePathToPose evidence. No navigation or velocity commands."""
import math
import time

GOAL_XY=(2.5,0.0)
ACTION_NAME="/compute_path_to_pose"
ACTION_TYPE="nav2_msgs/action/ComputePathToPose"
MAX_POINTS=4096
ENDPOINT_TOL_M=0.25
PLAN_WAIT_NS=4_000_000_000
STOP_HOLD_NS=1_000_000_000
CLOCK_CONFIRM_WAIT_NS=250_000_000

def finite(v):
    return all(math.isfinite(x) for x in v)

def stamp_ns(header):
    s=header.stamp
    if type(s.sec) is not int or type(s.nanosec) is not int or s.sec<0 or not 0<=s.nanosec<1_000_000_000:
        raise ValueError("invalid timestamp")
    return s.sec*1_000_000_000+s.nanosec

def validate_path(path,start_xy,grid,request_ns,clock_ns):
    """Validate sampled map points, not the swept robot footprint or execution."""
    checks={}
    def result():
        return {"passed":bool(checks and all(checks.values())),"checks":checks}
    try:
        checks["path_frame_map"]=path.header.frame_id=="map"
        t=stamp_ns(path.header)
        checks["path_stamp_in_request_epoch"]=request_ns<=t<=clock_ns
        n=len(path.poses)
        checks["bounded_nonempty_path"]=2<=n<=MAX_POINTS
        if not checks["bounded_nonempty_path"]:return result()
        points=[]
        checks["pose_frames_map"]=True
        checks["finite_unit_poses"]=True
        for q in path.poses:
            p=q.pose.position;r=q.pose.orientation
            if q.header.frame_id!="map":checks["pose_frames_map"]=False
            if not finite((p.x,p.y,p.z,r.x,r.y,r.z,r.w)) or abs(math.sqrt(r.x*r.x+r.y*r.y+r.z*r.z+r.w*r.w)-1)>.001:
                checks["finite_unit_poses"]=False;break
            points.append((float(p.x),float(p.y)))
        if not checks["finite_unit_poses"]:return result()
        checks["start_near_current_map_tf"]=math.dist(points[0],start_xy)<=ENDPOINT_TOL_M
        checks["end_near_fixed_goal"]=math.dist(points[-1],GOAL_XY)<=ENDPOINT_TOL_M
        length=sum(math.dist(a,b) for a,b in zip(points[:-1],points[1:]))
        checks["finite_positive_length"]=math.isfinite(length) and length>=.5
        info=grid.info;o=info.origin.position;r=info.origin.orientation
        checks["axis_aligned_known_map"]=(grid.header.frame_id=="map" and info.width==620 and info.height==420 and
            abs(info.resolution-.05)<1e-6 and len(grid.data)==info.width*info.height and finite((o.x,o.y,r.x,r.y,r.z,r.w)) and
            max(abs(r.x),abs(r.y),abs(r.z))<1e-6 and abs(abs(r.w)-1)<1e-6)
        if not checks["axis_aligned_known_map"]:return result()
        cells=[]
        for x,y in points:
            ix=math.floor((x-o.x)/info.resolution);iy=math.floor((y-o.y)/info.resolution)
            if not (0<=ix<info.width and 0<=iy<info.height):
                checks["all_sampled_points_in_map"]=False;return result()
            cells.append(grid.data[iy*info.width+ix])
        checks["all_sampled_points_in_map"]=True
        checks["sampled_cells_known_free"]=all(v==0 for v in cells)
        return {**result(),"pose_count":n,"path_stamp_ns":t,"start_xy":list(points[0]),"goal_xy":list(points[-1]),
                "start_error_m":math.dist(points[0],start_xy),"endpoint_error_m":math.dist(points[-1],GOAL_XY),
                "polyline_length_m":length,"sampled_occupancy_max":max(cells),
                "sampled_cells_only_not_swept_footprint":True}
    except (AttributeError,ValueError,TypeError,OverflowError,IndexError) as exc:
        return {"passed":False,"checks":checks,"error_type":type(exc).__name__}

def sole_planner_server(node,query):
    """Only the existing root-namespace planner may offer this action."""
    found=[]
    for name,ns in set(node.get_node_names_and_namespaces()):
        rows=[types for action,types in query(node,name,ns) if action==ACTION_NAME]
        if rows:found.append((name,ns,rows))
    return found==[("planner_server","/",[[ACTION_TYPE]])] and node.get_node_names_and_namespaces().count(("planner_server","/"))==1

class PlanningProbe:
    def __init__(self):
        self.phase="wait";self.started_ns=None;self.sent_ns=None;self.request_ns=None
        self.client=None;self.future=None;self.handle=None;self.result_future=None
        self.report={"enabled":True,"action":ACTION_NAME,"fixed_goal_xy":list(GOAL_XY),"request_attempts":0,
                     "accepted":False,"passed":False,"no_navigation_goal_or_velocity_publisher":True}
    def fail(self,reason):
        self.phase="failed";self.report["blocker"]=reason
    def step(self,node,action_type,client_factory,query,verify,clock_ns,start_xy,grid,ready,scan_fresh,pose_fresh,now=None):
        if self.phase in ("done","failed"):return
        now=time.monotonic_ns() if now is None else now
        if self.started_ns is None:self.started_ns=now
        if not all(ready.values()) or not scan_fresh or clock_ns is None:
            self.fail("stationary_or_scan_gate_lost");return
        try:
            if self.phase=="wait":
                if not pose_fresh or now-self.started_ns>1_000_000_000:
                    self.fail("current_pose_or_server_wait_expired");return
                if start_xy is None or grid is None:return
                verify()
                if self.client is None:
                    self.client=client_factory(node,action_type,ACTION_NAME);return
                if not self.client.server_is_ready():return
                if not sole_planner_server(node,query):
                    self.fail("planner_endpoint_not_unique");return
                goal=action_type.Goal()
                goal.goal.header.frame_id="map"
                goal.goal.header.stamp.sec=clock_ns//1_000_000_000
                goal.goal.header.stamp.nanosec=clock_ns%1_000_000_000
                goal.goal.pose.position.x,goal.goal.pose.position.y=GOAL_XY
                goal.goal.pose.orientation.w=1.0
                goal.planner_id="GridBased"
                goal.use_start=False
                self.request_ns=clock_ns;self.sent_ns=now;self.start_xy=tuple(start_xy)
                self.report.update(request_attempts=1,request_source_ns=clock_ns,start_reference_map_tf_xy=list(start_xy))
                self.phase="accept";self.future=self.client.send_goal_async(goal);return
            if self.phase in ("accept","result","clock_confirm") and now-self.sent_ns>PLAN_WAIT_NS:
                self.fail("planning_wall_deadline_no_retry");return
            if self.phase=="accept":
                if not self.future.done():return
                self.handle=self.future.result()
                if not self.handle.accepted:
                    self.fail("planner_goal_rejected");return
                self.report["accepted"]=True;self.report["ack_wall_ms"]=(now-self.sent_ns)/1e6
                self.result_future=self.handle.get_result_async();self.phase="result";return
            if self.phase=="result":
                if not self.result_future.done():return
                result=self.result_future.result()
                self.report.update(status=int(result.status),error_code=int(result.result.error_code),
                                   result_wall_ms=(now-self.sent_ns)/1e6)
                if result.status!=4 or result.result.error_code!=0:
                    self.fail("planner_terminal_result_not_success");return
                if not sole_planner_server(node,query):
                    self.fail("planner_endpoint_changed");return
                self.pending_path=result.result.path
                self.result_observed_ns=now
                self.result_clock_ns=clock_ns
                self.report["clock_confirmation"]={"clock_at_result_ns":clock_ns,
                    "wait_limit_wall_ns":CLOCK_CONFIRM_WAIT_NS,"confirmed":False}
                metrics=validate_path(self.pending_path,self.start_xy,grid,self.request_ns,clock_ns)
                self.report["path"]=metrics
                # DDS action results and /clock are separate streams. A result may
                # arrive before the observer's corresponding clock sample.
                # Only defer an otherwise valid path with exactly this upper-bound
                # failure. Never modify a timestamp or permit a stale path.
                checks=metrics["checks"];t=metrics.get("path_stamp_ns")
                if (t is not None and t>clock_ns and
                        set(k for k,v in checks.items() if not v)=={"path_stamp_in_request_epoch"}):
                    self.phase="clock_confirm";return
                if not metrics["passed"]:self.fail("path_contract_failed");return
                self.report["clock_confirmation"].update(confirmed=True,
                    validation_clock_ns=clock_ns,wait_wall_ms=0.)
                self.hold_ns=now;self.phase="hold";return
            if self.phase=="clock_confirm":
                if clock_ns<self.result_clock_ns:
                    self.fail("clock_regressed_during_confirmation");return
                if now-self.result_observed_ns>CLOCK_CONFIRM_WAIT_NS:
                    self.report["clock_confirmation"].update(last_clock_ns=clock_ns,
                        wait_wall_ms=(now-self.result_observed_ns)/1e6)
                    self.fail("path_clock_confirmation_timeout");return
                self.report["clock_confirmation"]["last_clock_ns"]=clock_ns
                if clock_ns<stamp_ns(self.pending_path.header):return
                if not sole_planner_server(node,query):
                    self.fail("planner_endpoint_changed");return
                metrics=validate_path(self.pending_path,self.start_xy,grid,self.request_ns,clock_ns)
                self.report["path"]=metrics
                if not metrics["passed"]:self.fail("path_contract_failed");return
                self.report["clock_confirmation"].update(confirmed=True,
                    validation_clock_ns=clock_ns,wait_wall_ms=(now-self.result_observed_ns)/1e6)
                self.hold_ns=now;self.phase="hold";return
            if self.phase=="hold" and now-self.hold_ns>=STOP_HOLD_NS:
                self.phase="done";self.report["passed"]=True
                self.report["post_result_stationary_hold_wall_s"]=(now-self.hold_ns)/1e9
        except Exception as exc:self.fail("planning_probe_error:"+type(exc).__name__)
