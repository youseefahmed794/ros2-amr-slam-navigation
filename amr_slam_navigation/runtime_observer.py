"""ROS observer for isolated simulation validation.

ROS imports occur inside probe(). The caller owns simulation lifecycle,
domain isolation, process cleanup, and the validated run plan.
"""

import json
import math
import time

def probe(output, plan):
    from .runtime_validation import (
        LIMITS, evaluate_navigation_result, make_plan, write_json,
    )
    validated = make_plan(
        plan["case"], plan["ros_domain_id"], plan["gz_partition"],
        plan["startup_seconds"], plan["goal_timeout_seconds"],
    )
    if plan != validated:
        raise ValueError("Plan differs from validated case configuration")
    target = plan["target_map_pose"]
    import rclpy
    from rclpy.action import ActionClient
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
    def clock_cb(msg):
        count('clock')
        value = msg.clock.sec*1000000000+msg.clock.nanosec
        now = time.monotonic()
        if clock_ns[0] is None:
            clock_ns[0] = value
            first_clock_wall[0] = now
        clock_ns[1] = value
        last_clock_wall[0] = now
    def scan_cb(msg):
        count('scan')
        received['scan'] = time.monotonic()
        last_scan[0] = msg.header
        valid = [x for x in msg.ranges if math.isfinite(x) and msg.range_min<=x<=msg.range_max]
        data['last_minimum_scan_range'] = min(valid) if valid else None
        if msg.header.frame_id not in data['scan_frames']:
            data['scan_frames'].append(msg.header.frame_id)
        data['scan_has_valid_range'] |= any(math.isfinite(x) and msg.range_min<=x<=msg.range_max for x in msg.ranges)
    def odom_cb(msg):
        count('wheel_odom')
        received['wheel_odom'] = time.monotonic()
        poses['odom'] = pose(msg.pose.pose)
    def truth_cb(msg):
        count('ground_truth')
        received['ground_truth'] = time.monotonic()
        poses['ground_truth'] = pose(msg.pose.pose)
        data['truth_speed'] = [math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y), abs(msg.twist.twist.angular.z)]
    def amcl_cb(msg):
        count('amcl_pose')
        poses['amcl'] = pose(msg.pose.pose)
        data['amcl_covariance_xy_yaw'] = [msg.pose.covariance[i] for i in (0,7,35)]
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
        value = max(abs(msg.linear.x),abs(msg.linear.y),abs(msg.angular.z))
        data['maximum_abs_cmd_vel'] = max(data['maximum_abs_cmd_vel'],value)
        data['nonzero_cmd_vel_messages'] += int(value>1e-6)
    def imu_cb(msg):
        count('imu')
        q = msg.orientation
        norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if norm>1e-8:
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
    names = ['map_server','amcl','controller_server','planner_server','behavior_server',
             'bt_navigator','smoother_server','waypoint_follower','velocity_smoother',
             'local_costmap/local_costmap','global_costmap/global_costmap']
    clients = {name:node.create_client(GetState,'/'+name+'/get_state') for name in names}
    pending = {}
    next_query = 0.0
    navigate = ActionClient(node,NavigateToPose,'/navigate_to_pose')
    planner = ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
    start = time.monotonic()
    next_progress = 15.0
    try:
        while time.monotonic()-start<plan['startup_seconds']:
            rclpy.spin_once(node,timeout_sec=0.1)
            elapsed = time.monotonic()-start
            for name,future in list(pending.items()):
                if future.done():
                    try:
                        response = future.result().current_state
                        state = [response.id,response.label]
                        data['lifecycle_latest'][name] = state
                        history = data['lifecycle_history'].setdefault(name,[])
                        if not history or history[-1]['state']!=state:
                            history.append({'elapsed_wall_s':elapsed,'state':state})
                    except Exception as exc:
                        data.setdefault('lifecycle_query_errors',{})[name] = str(exc)
                    del pending[name]
            if elapsed>=next_query:
                for name,client in clients.items():
                    if name not in pending and client.service_is_ready():
                        pending[name] = client.call_async(GetState.Request())
                next_query = elapsed+2.0
            if elapsed>=next_progress:
                active = [name for name,state in data['lifecycle_latest'].items() if state==[3,'active']]
                print('NAV2_READINESS_PROGRESS_SECONDS:',round(elapsed,1),'ACTIVE_NODES:',active,flush=True)
                next_progress += 15.0
        data['poses'] = poses
        data['action_servers_ready'] = {'navigate_to_pose':navigate.server_is_ready(),
                                        'compute_path_to_pose':planner.server_is_ready()}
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
        data['readiness_all_checks_passed'] = all(data['checks'].values())
        data['readiness_checks_before_goal'] = dict(data['checks'])
        data['observation_wall_seconds'] = time.monotonic()-start
        if clock_ns[0] is not None and last_clock_wall[0]>first_clock_wall[0]:
            data['observed_clock_to_wall_ratio'] = (clock_ns[1]-clock_ns[0])/1e9/(last_clock_wall[0]-first_clock_wall[0])
        data['topics'] = node.get_topic_names_and_types()

        report = {'request_sent':False, 'accepted':False, 'passed':False,
                  'safety_abort':None, 'target_map_pose':list(target)}
        data['navigation_result'] = report
        data['no_navigation_goal_sent'] = True

        def wait_future(future, seconds):
            end = time.monotonic()+seconds
            while not future.done() and time.monotonic()<end:
                rclpy.spin_once(node, timeout_sec=0.1)
            return future.result() if future.done() else None

        def safety_problem():
            now = time.monotonic()
            if last_clock_wall[0] is None or now-last_clock_wall[0]>LIMITS['freshness_wall_s']:
                return 'clock data is stale'
            if any(now-received.get(k,-1e9)>LIMITS['freshness_wall_s']
                   for k in ('scan','wheel_odom','ground_truth','imu')):
                return 'sensor data older than one wall-clock second'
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
                report['request_sent'] = True
                data['no_navigation_goal_sent'] = False
                handle = wait_future(navigate.send_goal_async(goal),10.0)
                report['accepted'] = bool(handle and handle.accepted)
                if handle and handle.accepted:
                    future = handle.get_result_async()
                    deadline = time.monotonic()+plan['goal_timeout_seconds']
                    while not future.done() and time.monotonic()<deadline:
                        rclpy.spin_once(node,timeout_sec=0.1)
                        problem = safety_problem()
                        if problem:
                            report['safety_abort'] = problem
                            break
                    if not future.done() or report['safety_abort']:
                        report['cancel_requested'] = True
                        if report['safety_abort'] is None:
                            report['safety_abort'] = 'navigation deadline exceeded'
                        acknowledgement = wait_future(handle.cancel_goal_async(),5.0)
                        report['cancel_acknowledged'] = acknowledgement is not None
                    result = wait_future(future,5.0)
                    if result is not None:
                        report['status'] = result.status
                        report['error_code'] = getattr(result.result,'error_code',None)
                        report['error_msg'] = getattr(result.result,'error_msg','')
                    end = time.monotonic()+2.0
                    while time.monotonic()<end:
                        rclpy.spin_once(node,timeout_sec=0.1)
                else:
                    report['error'] = 'goal rejected or acceptance response timed out'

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
