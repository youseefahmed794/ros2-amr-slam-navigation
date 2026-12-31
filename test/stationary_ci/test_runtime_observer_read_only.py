import unittest
import ast
from pathlib import Path
from runtime_observer_read_only import verify_passive_environment, passive_snapshot_checks
from amr_slam_navigation.runtime_validation import make_plan

TOPICS=('/clock','/wheel_odom','/imu/data','/scan','/ground_truth','/joint_states','/tf')

class PassiveObserverGateTests(unittest.TestCase):
    def setUp(self):
        self.plan=make_plan('straight',108,'warehouse-stationary-ci-guard-test',54,1)
        self.env={'GITHUB_ACTIONS':'true','WAREHOUSE_OBSERVER_NO_GOAL':'1',
                  'WAREHOUSE_GUARD_READINESS':'1','WAREHOUSE_PLAN_ONLY':'0',
                  'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST','GZ_IP':'127.0.0.1',
                  'ROS_DOMAIN_ID':'108','GZ_PARTITION':self.plan['gz_partition']}
        self.rows=[{'ros_topic_name':x,'direction':'GZ_TO_ROS'} for x in TOPICS]
    def test_exact_isolated_read_only_environment(self):
        verify_passive_environment(self.plan,self.env,self.rows)
    def test_any_missing_or_wrong_environment_rejected(self):
        for name in self.env:
            with self.subTest(name=name):
                env=dict(self.env);env[name]='wrong'
                with self.assertRaises(RuntimeError):
                    verify_passive_environment(self.plan,env,self.rows)
    def test_external_discovery_rejected(self):
        env=dict(self.env,ROS_STATIC_PEERS='external')
        with self.assertRaises(RuntimeError):verify_passive_environment(self.plan,env,self.rows)
    def test_missing_duplicate_and_actuation_bridge_rejected(self):
        for rows in (self.rows[:-1],self.rows[:-1]+self.rows[:1],
                     self.rows+[{'ros_topic_name':'/cmd_vel','direction':'ROS_TO_GZ'}],
                     [dict(self.rows[0],direction='BIDIRECTIONAL')]+self.rows[1:]):
            with self.assertRaises(RuntimeError):verify_passive_environment(self.plan,self.env,rows)
    def test_separate_snapshot_preserves_production_gate(self):
        original={'valid_lidar_received':True,'bridge_subscribes_to_smoothed_command':False}
        passive=passive_snapshot_checks(original,True)
        self.assertTrue(all(passive.values()))
        self.assertFalse(all(original.values()))
        self.assertNotIn('bridge_subscribes_to_smoothed_command',passive)
    def test_no_other_gate_weakened(self):
        original={'valid_lidar_received':False,'bridge_subscribes_to_smoothed_command':False}
        self.assertFalse(all(passive_snapshot_checks(original,True).values()))
    def test_bridge_presence_or_unverified_is_failure(self):
        for bridge_check,absence in ((True,True),(False,False),(False,None)):
            with self.subTest(bridge_check=bridge_check,absence=absence):
                self.assertFalse(all(passive_snapshot_checks({'bridge_subscribes_to_smoothed_command':bridge_check},absence).values()))
    def test_no_actuation_api_in_extracted_observer(self):
        source=Path(__file__).with_name('runtime_observer_read_only.py').read_text()
        tree=ast.parse(source)
        blocked={'ActionClient','send_goal_async','cancel_goal_async','create_publisher','publish'}
        names={x.id for x in ast.walk(tree) if isinstance(x,ast.Name)}
        attrs={x.attr for x in ast.walk(tree) if isinstance(x,ast.Attribute)}
        imported={x.name.split('.')[-1] for x in ast.walk(tree) if isinstance(x,ast.alias)}
        self.assertFalse(blocked & (names|attrs|imported))
    def test_missing_original_gate_rejected(self):
        with self.assertRaises(ValueError):passive_snapshot_checks({},True)

if __name__=='__main__':unittest.main()
