"""ROS observer for isolated simulation validation.

ROS imports occur inside probe(). The caller owns simulation lifecycle,
domain isolation, process cleanup, and the validated run plan.
"""

import json
import math
import os
from pathlib import Path
import time


def verify_passive_environment(plan, env=None, bridge_rows=None):
    """Fail closed: the no-goal experiment is limited to the staged CI bridge."""
    env = os.environ if env is None else env
    if (env.get('GITHUB_ACTIONS') != 'true' or env.get('WAREHOUSE_OBSERVER_NO_GOAL') != '1'
            or env.get('WAREHOUSE_GUARD_READINESS') != '1' or env.get('WAREHOUSE_PLAN_ONLY') != '0'
            or env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or env.get('GZ_IP') != '127.0.0.1'
            or env.get('ROS_DOMAIN_ID') != str(plan['ros_domain_id'])
            or env.get('GZ_PARTITION') != plan['gz_partition']
            or not plan['gz_partition'].startswith('warehouse-stationary-ci-')
            or any(env.get(k) for k in ('ROS_STATIC_PEERS','ROS_DISCOVERY_SERVER','CYCLONEDDS_URI',
                                         'FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'))):
        raise RuntimeError('passive observer requires isolated stationary GitHub CI')
    if bridge_rows is None:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('amr_slam_navigation'))/'config/gazebo_bridge.yaml'
        bridge_rows = yaml.safe_load(path.read_text())
    topics={'/clock','/wheel_odom','/imu/data','/scan','/ground_truth','/joint_states','/tf'}
    if (not isinstance(bridge_rows,list) or len(bridge_rows)!=len(topics)
            or any(not isinstance(r,dict) or r.get('direction')!='GZ_TO_ROS' for r in bridge_rows)
            or {r.get('ros_topic_name') for r in bridge_rows}!=topics):
        raise RuntimeError('passive observer requires exclusively read-only staged bridge')


def passive_snapshot_checks(checks, bridge_subscriber_absent):
    """Do not redefine the production motion gate. Report a separate CI gate."""
    if 'bridge_subscribes_to_smoothed_command' not in checks:
        raise ValueError('missing original bridge check')
    return {**{k:v for k,v in checks.items() if k!='bridge_subscribes_to_smoothed_command'},
            'read_only_bridge_confirmed_and_no_command_bridge_subscriber': bridge_subscriber_absent is True
            and checks['bridge_subscribes_to_smoothed_command'] is False}


def probe(output, plan, *, readiness_only=False):
    from .runtime_validation import (
        LIMITS, evaluate_navigation_result, make_plan, write_json,
    )
    from .runtime_guard_contract import readiness, LIFECYCLE, SECOND
    from .runtime_guard_adapter import Witness, source_ns, observe_action
    from rclpy.action.graph import get_action_server_names_and_types_by_node
    validated = make_plan(
        plan["case"], plan["ros_domain_id"], plan["gz_partition"],
        plan["startup_seconds"], plan["goal_timeout_seconds"],
    )
    if plan != validated:
        raise ValueError("Plan differs from validated case configuration")
    if type(readiness_only) is not bool:
        raise ValueError('readiness_only must be boolean')
    if readiness_only:
        verify_passive_environment(plan)
    target = plan["target_map_pose"]
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import LaserScan, Imu
    from nav_msgs.msg import Odometry, OccupancyGrid
    from geometry_msgs.msg import PoseWithCovarianceStamped, PolygonStamped, Twist
    from rosgraph_msgs.msg import Clock
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import NavigateToPose, ComputePathToPose
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node('nav2_readiness_observer')
    buffer = Buffer()
    listener = TransformListener(buffer,node)
    witness = Witness()
    data = {'counts':{},'scan_frames':[],'scan_has_valid_range':False,
            'lifecycle_latest':{},'lifecycle_history':{},'footprints':{},
            'maximum_abs_cmd_vel':0.0,'nonzero_cmd_vel_messages':0}
    poses = {}
    received = {}
    subscriptions = []
    first_clock_wall = [None]
    last_clock_wall = [None]
    clock_ns = [None,None]
    last_scan = [None]
    def count(name):
        data['counts'][name] = data['counts'].get(name,0)+1
    def pose(msg):
        p,q = msg.position,msg.orientation
        return [p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
    def valid_pose(msg):
        p,q=msg.position,msg.orientation
        values=(p.x,p.y,p.z,q.x,q.y,q.z,q.w)
        return all(math.isfinite(v) for v in values) and abs(math.hypot(q.x,q.y,q.z,q.w)-1.0)<=.001
    def observe_sample(name,header,valid):
        witness.sample(name,source_ns(header),time.monotonic_ns(),valid)
    def clock_cb(msg):
        count('clock')
        previous=witness.clock
        witness.clock_sample(source_ns(msg.clock),time.monotonic_ns())
        if witness.clock is previous or witness.clock is None:return
        now=witness.clock.receipt/SECOND
        value=witness.clock.source
        if clock_ns[0] is None:
            clock_ns[0]=value
            first_clock_wall[0]=now
        clock_ns[1]=value
        last_clock_wall[0]=now
    def scan_cb(msg):
        count('scan')
        received['scan'] = time.monotonic()
        last_scan[0] = msg.header
        valid = [x for x in msg.ranges if math.isfinite(x) and msg.range_min<=x<=msg.range_max]
        data['last_minimum_scan_range'] = min(valid) if valid else None
        observe_sample('scan',msg.header,bool(valid))
        if msg.header.frame_id not in data['scan_frames']:
            data['scan_frames'].append(msg.header.frame_id)
        data['scan_has_valid_range'] |= any(math.isfinite(x) and msg.range_min<=x<=msg.range_max for x in msg.ranges)
    def odom_cb(msg):
        count('wheel_odom')
        received['wheel_odom'] = time.monotonic()
        poses['odom'] = pose(msg.pose.pose)
        observe_sample('wheel_odom',msg.header,valid_pose(msg.pose.pose))
    def truth_cb(msg):
        count('ground_truth')
        received['ground_truth'] = time.monotonic()
        poses['ground_truth'] = pose(msg.pose.pose)
        data['truth_speed'] = [math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y), abs(msg.twist.twist.angular.z)]
        receipt=time.monotonic_ns()
        valid=valid_pose(msg.pose.pose) and all(math.isfinite(x) for x in data['truth_speed'])
        witness.sample('ground_truth',source_ns(msg.header),receipt,valid)
        witness.collect_truth(source_ns(msg.header),receipt,tuple(data['truth_speed']))
    def amcl_cb(msg):
        count('amcl_pose')
        poses['amcl'] = pose(msg.pose.pose)
        cov=msg.pose.covariance
        data['amcl_covariance_xy_yaw']=[cov[i] for i in (0,7,35)] if len(cov)==36 else []
        valid=(msg.header.frame_id=='map' and valid_pose(msg.pose.pose) and len(cov)==36
               and all(math.isfinite(v) for v in cov) and all(cov[i]>=0 for i in (0,7,35)))
        observe_sample('amcl_pose',msg.header,valid)
    def grid_cb(name,msg):
        count(name)
        data[name] = {'frame':msg.header.frame_id,'size':[msg.info.width,msg.info.height],
                      'resolution':msg.info.resolution,'known_cells':sum(x>=0 for x in msg.data)}
    def footprint_cb(name,msg):
        count(name)
        data['footprints'][name] = {'frame':msg.header.frame_id,'points':[[p.x,p.y,p.z] for p in msg.polygon.points]}
    def cmd_cb(msg):
        count('cmd_vel')
        data['last_command'] = [msg.linear.x, msg.angular.z]
        witness.collect_command(time.monotonic_ns(),(
            max(abs(msg.linear.x),abs(msg.linear.y),abs(msg.linear.z)),
            max(abs(msg.angular.x),abs(msg.angular.y),abs(msg.angular.z))))
        value = max(abs(msg.linear.x),abs(msg.linear.y),abs(msg.linear.z),abs(msg.angular.x),abs(msg.angular.y),abs(msg.angular.z))
        data['maximum_abs_cmd_vel'] = max(data['maximum_abs_cmd_vel'],value)
        data['nonzero_cmd_vel_messages'] += int(value>1e-6)
    def imu_cb(msg):
        count('imu')
        q = msg.orientation
        norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        observe_sample('imu',msg.header,math.isfinite(norm) and abs(norm-1.0)<=.001)
        if norm>1e-8 and math.isfinite(norm):
            received['imu'] = time.monotonic()
            x,y,z,w = q.x/norm,q.y/norm,q.z/norm,q.w/norm
            data['last_roll_deg'] = math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)))
            data['last_pitch_deg'] = math.degrees(math.asin(max(-1.,min(1.,2*(w*y-z*x)))))
    def sub(kind,topic,callback,qos=qos_profile_sensor_data):
        subscriptions.append(node.create_subscription(kind,topic,callback,qos))
    sub(Clock,'/clock',clock_cb)
    sub(LaserScan,'/scan',scan_cb)
    sub(Odometry,'/wheel_odom',odom_cb)
    sub(Odometry,'/ground_truth',truth_cb)
    sub(Imu,'/imu/data',imu_cb)
    sub(PoseWithCovarianceStamped,'/amcl_pose',amcl_cb,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    sub(OccupancyGrid,'/map',lambda msg:grid_cb('map',msg),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    for label,topic in [('local_costmap','/local_costmap/costmap'),('global_costmap','/global_costmap/costmap')]:
        sub(OccupancyGrid,topic,lambda msg,label=label:grid_cb(label,msg),QoSProfile(depth=1))
    for name in ['local_costmap','global_costmap']:
        sub(PolygonStamped,'/'+name+'/published_footprint',lambda msg,name=name:footprint_cb(name,msg))
    sub(Twist,'/cmd_vel',cmd_cb)
    names = LIFECYCLE
    clients = {name:node.create_client(GetState,'/'+name+'/get_state') for name in names}
    pending = {}
    next_query = 0.0
    navigate = planner = None
    if not readiness_only:
        from rclpy.action import ActionClient
        navigate = ActionClient(node,NavigateToPose,'/navigate_to_pose')
        planner = ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
    start = time.monotonic()
    next_progress = 15.0
    def poll_lifecycle():
        nonlocal next_query
        elapsed=time.monotonic()-start
        now=time.monotonic_ns()
        for name,(future,requested) in list(pending.items()):
            if future.done():
                try:
                    response=future.result().current_state
                    state=[response.id,response.label]
                    witness.lifecycle_reply(name,response.id,response.label,requested,now)
                    data['lifecycle_latest'][name]=state
                    history=data['lifecycle_history'].setdefault(name,[])
                    if not history or history[-1]['state']!=state:
                        history.append({'elapsed_wall_s':elapsed,'state':state})
                except Exception as exc:
                    witness.lifecycle.pop(name,None)
                    witness.pending.discard(name)
                    data['lifecycle_latest'].pop(name,None)
                    data.setdefault('lifecycle_query_errors',{})[name]=str(exc)
                del pending[name]
        if elapsed>=next_query:
            for name,client in clients.items():
                if (elapsed>=8.0 or name in ('map_server','amcl')) and name not in pending and client.service_is_ready():
                    requested=time.monotonic_ns()
                    pending[name]=(client.call_async(GetState.Request()),requested)
                    witness.pending.add(name)
            next_query=elapsed+.5
    def pump():
        rclpy.spin_once(node,timeout_sec=.05)
        poll_lifecycle()
    def endpoints_current():
        expected={'/navigate_to_pose':('bt_navigator','/','nav2_msgs/action/NavigateToPose'),
                  '/compute_path_to_pose':('planner_server','/','nav2_msgs/action/ComputePathToPose')}
        try:
            nodes=node.get_node_names_and_namespaces()
            seen={key:[] for key in expected}
            for name,namespace in set(nodes):
                for action,types in get_action_server_names_and_types_by_node(node,name,namespace):
                    if action in seen:seen[action].append((name,namespace,tuple(types)))
            return all(seen[k]==[(v[0],v[1],(v[2],))] and nodes.count((v[0],v[1]))==1
                       for k,v in expected.items())
        except Exception:
            return False
    def snapshot():
        data['poses'] = poses
        attributed=endpoints_current()
        if readiness_only:
            data['action_server_evidence']='graph attribution only; no action client constructed'
        data['action_servers_ready'] = ({'navigate_to_pose':attributed,'compute_path_to_pose':attributed}
                                        if readiness_only else {'navigate_to_pose':navigate.server_is_ready(),
                                        'compute_path_to_pose':planner.server_is_ready()})
        data['tf_available'] = {target+'<-'+source:bool(buffer.can_transform(target,source,rclpy.time.Time()))
                               for target,source in [('odom','base_footprint'),('base_footprint','laser_link'),('map','base_footprint')]}
        header = last_scan[0]
        data['tf_at_latest_scan_stamp'] = bool(header and buffer.can_transform('odom',header.frame_id,rclpy.time.Time.from_msg(header.stamp)))
        data['velocity_topic_endpoints'] = {}
        for topic in ['/cmd_vel_nav','/cmd_vel']:
            data['velocity_topic_endpoints'][topic] = {
                'publishers':[{'node':x.node_name,'namespace':x.node_namespace,'type':x.topic_type} for x in node.get_publishers_info_by_topic(topic)],
                'subscriptions':[{'node':x.node_name,'namespace':x.node_namespace,'type':x.topic_type} for x in node.get_subscriptions_info_by_topic(topic)]}
        if 'amcl' in poses and 'ground_truth' in poses:
            a,b = poses['amcl'],poses['ground_truth']
            data['initial_localization_position_error_m'] = math.hypot(a[0]-b[0],a[1]-b[1])
            data['initial_localization_yaw_error_rad'] = abs(math.atan2(math.sin(a[2]-b[2]),math.cos(a[2]-b[2])))
        publishers = {x['node'] for x in data['velocity_topic_endpoints']['/cmd_vel']['publishers']}
        subscribers = {x['node'] for x in data['velocity_topic_endpoints']['/cmd_vel']['subscriptions']}
        raw_publishers = {x['node'] for x in data['velocity_topic_endpoints']['/cmd_vel_nav']['publishers']}
        raw_subscribers = {x['node'] for x in data['velocity_topic_endpoints']['/cmd_vel_nav']['subscriptions']}
        data['checks'] = {
            'all_lifecycle_nodes_active':all(data['lifecycle_latest'].get(name)==[3,'active'] for name in names),
            'both_action_servers_ready':all(data['action_servers_ready'].values()),
            'clock_advancing':clock_ns[0] is not None and clock_ns[1]>clock_ns[0],
            'valid_lidar_received':data['scan_has_valid_range'],
            'map_and_both_costmaps_received':all(data['counts'].get(name,0)>0 for name in ['map','local_costmap','global_costmap']),
            'both_footprints_published':all(name in data['footprints'] for name in ['local_costmap','global_costmap']),
            'tf_chain_available':all(data['tf_available'].values()) and data['tf_at_latest_scan_stamp'],
            'initial_localization_position_within_0_25_m':data.get('initial_localization_position_error_m',1e9)<=.25,
            'initial_localization_yaw_within_0_25_rad':data.get('initial_localization_yaw_error_rad',1e9)<=.25,
            'smoothed_command_is_only_cmd_vel_publisher':publishers=={'velocity_smoother'},
            'bridge_subscribes_to_smoothed_command':'ros_gz_bridge' in subscribers,
            'controller_and_behaviors_feed_velocity_smoother':{'controller_server','behavior_server'}.issubset(raw_publishers) and 'velocity_smoother' in raw_subscribers,
            'no_nonzero_commands_seen':data['nonzero_cmd_vel_messages']==0,
        }
        now=time.monotonic_ns()
        guard_checks=readiness(now,witness.previous_clock,witness.clock,
                               witness.effective_lifecycle(),witness.streams,
                               attributed,all(data['checks'].values()))
        guard_checks['no_clock_fault']=not witness.clock_fault
        guard_checks['no_invalid_stream']=not witness.stream_faults
        data['current_readiness_contract']=guard_checks
        data['readiness_all_checks_passed'] = all(data['checks'].values()) and all(guard_checks.values())
        data['readiness_checks_before_goal'] = dict(data['checks'])
        data['observation_wall_seconds'] = time.monotonic()-start
        if clock_ns[0] is not None and last_clock_wall[0]>first_clock_wall[0]:
            data['observed_clock_to_wall_ratio'] = (clock_ns[1]-clock_ns[0])/1e9/(last_clock_wall[0]-first_clock_wall[0])
        data['topics'] = node.get_topic_names_and_types()

        if readiness_only:
            passive_checks=passive_snapshot_checks(data['checks'],'ros_gz_bridge' not in subscribers)
            passive_guard=readiness(now,witness.previous_clock,witness.clock,witness.effective_lifecycle(),
                                    witness.streams,attributed,all(passive_checks.values()))
            passive_guard['no_clock_fault']=not witness.clock_fault
            passive_guard['no_invalid_stream']=not witness.stream_faults
            data['passive_checks']=passive_checks
            data['passive_current_readiness_contract']=passive_guard
            data['passive_streams']={k:{'source_age_ns':witness.clock.source-v.source if witness.clock else None,
                                         'receipt_age_ns':now-v.receipt,'valid':v.valid} for k,v in witness.streams.items()}
            data['passive_snapshot_passed']=all(passive_checks.values()) and all(passive_guard.values())
            data['passive_snapshot_attempts']=data.get('passive_snapshot_attempts',0)+1
            blockers=[k for k,v in {**passive_checks,**passive_guard}.items() if not v]
            data.setdefault('passive_first_blockers',blockers)
            data['passive_last_blockers']=blockers
            data['passive_stream_faults']=sorted(witness.stream_faults)

    try:
        next_snapshot=8.0
        while time.monotonic()-start<plan['startup_seconds']:
            pump()
            elapsed=time.monotonic()-start
            if readiness_only and elapsed>=next_snapshot:
                snapshot()
                if data['passive_snapshot_passed']:
                    break
                next_snapshot=elapsed+.15
            if elapsed>=next_progress:
                active = [name for name,state in data['lifecycle_latest'].items() if state==[3,'active']]
                print('NAV2_READINESS_PROGRESS_SECONDS:',round(elapsed,1),'ACTIVE_NODES:',active,flush=True)
                next_progress += 15.0
        if not (readiness_only and data.get('passive_snapshot_passed') is True):
            snapshot()
        if readiness_only:
            data['observation_mode']='actual_runtime_observer_passive_no_goal'
            data['action_clients_created']=0
            data['no_navigation_goal_sent']=True
            data['navigation_result']={'request_sent':False,'accepted':False,'passed':False,
                                       'error':'read-only experiment; navigation not evaluated'}
            data['plan']=plan
            write_json(output,data)
            print(json.dumps(data,indent=2),flush=True)
            print('ACTUAL_RUNTIME_PASSIVE_READINESS_PASSED:',data['passive_snapshot_passed'],flush=True)
            return bool(data['passive_snapshot_passed'])

        report = {'request_sent':False, 'accepted':False, 'passed':False,
                  'safety_abort':None, 'target_map_pose':list(target)}
        data['navigation_result'] = report
        data['no_navigation_goal_sent'] = True

        def safety_problem():
            now = time.monotonic()
            if not witness.current_streams(time.monotonic_ns(),('scan','wheel_odom','ground_truth','imu')):
                return 'clock or sensor source/receipt evidence stale or invalid'
            if not witness.lifecycle_current(time.monotonic_ns(),names):
                return 'current lifecycle evidence unavailable'
            if abs(data.get('last_pitch_deg',90))>LIMITS['max_tilt_deg'] or abs(data.get('last_roll_deg',90))>LIMITS['max_tilt_deg']:
                return 'tilt exceeds five degrees'
            if data.get('last_minimum_scan_range') is None or data['last_minimum_scan_range']<=LIMITS['clearance_m']:
                return 'valid scan range at or below 0.6 m'
            try:
                transform = buffer.lookup_transform('odom','laser_link',rclpy.time.Time())
                stamp = transform.header.stamp
                stamp_ns = stamp.sec*1000000000+stamp.nanosec
                if abs(clock_ns[1]-stamp_ns)>LIMITS['max_tf_delta_s']*1e9:
                    return 'odometry transform timestamp differs from clock by over 0.5 s'
            except Exception as exc:
                return 'TF unavailable: '+str(exc)
            return None

        if data['readiness_all_checks_passed']:
            initial_truth = list(poses['ground_truth'])
            problem = safety_problem()
            if problem:
                report['safety_abort'] = problem
            else:
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = 'map'
                goal.pose.header.stamp.sec = clock_ns[1]//1000000000
                goal.pose.header.stamp.nanosec = clock_ns[1]%1000000000
                goal.pose.pose.position.x = target[0]
                goal.pose.pose.position.y = target[1]
                goal.pose.pose.orientation.z = math.sin(target[2]/2.0)
                goal.pose.pose.orientation.w = math.cos(target[2]/2.0)
                def send_time_problem():
                    current=readiness(time.monotonic_ns(),witness.previous_clock,witness.clock,
                                      witness.effective_lifecycle(),witness.streams,
                                      endpoints_current(),all(data['checks'].values()))
                    if not all(current.values()) or witness.clock_fault or witness.stream_faults:
                        return 'send-time readiness changed'
                    return None
                report.update(observe_action(lambda:navigate.send_goal_async(goal),pump,
                                             safety_problem,time.monotonic_ns,
                                             int(plan['goal_timeout_seconds']*SECOND),send_time_problem))
                data['no_navigation_goal_sent'] = not report['request_sent']
                terminal=report.get('terminal_receipt_ns')
                if terminal is not None:
                    witness.record_stop=True
                    end_ns=time.monotonic_ns()+3*SECOND
                    while time.monotonic_ns()<end_ns:
                        pump()
                        problem=safety_problem()
                        if problem and report['safety_abort'] is None:report['safety_abort']=problem
                    witness.record_stop=False
                    report['stop_observation']=witness.stop_report(terminal,time.monotonic_ns(),LIMITS)

            final_truth = poses.get('ground_truth')
            report['initial_ground_truth'] = initial_truth
            report['final_ground_truth'] = final_truth
            report['last_command'] = data.get('last_command')
            report['final_truth_speed'] = data.get('truth_speed')
            final_problem = safety_problem()
            if report['safety_abort'] is None and final_problem is not None:
                report['safety_abort'] = final_problem
            report.update(evaluate_navigation_result(
                status=report.get('status'),
                safety_abort=report['safety_abort'],
                target=target,
                initial_truth=initial_truth,
                final_truth=final_truth,
                last_command=data.get('last_command'),
                truth_speed=data.get('truth_speed'),
            ))
            report['evaluation_checks']['normal_terminal_verified']=report.get('normal_terminal_verified') is True
            report['evaluation_checks']['observed_stop_hold']=report.get('stop_observation',{}).get('observed_stop') is True
            report['passed']=all(report['evaluation_checks'].values())
        else:
            report['error'] = 'readiness failed; no goal sent'

        data['total_observation_wall_seconds'] = time.monotonic()-start
        print('SINGLE_NAVIGATION_GOAL_CHECK_PASSED:',report['passed'],flush=True)

        data['plan'] = plan
        write_json(output, data)
        print(json.dumps(data,indent=2),flush=True)
        print('NAV2_READINESS_ALL_CHECKS_PASSED:',data['readiness_all_checks_passed'],flush=True)
        return bool(data['readiness_all_checks_passed'] and report['passed'])
    finally:
        node.destroy_node()
        rclpy.shutdown()
