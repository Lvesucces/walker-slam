import os,pathlib,sys,time,unittest,subprocess,types
import numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'src/walker_mapping'))
import rclpy
from std_msgs.msg import Header
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from walker_mapping.node import Mapping,make_cloud
if os.environ.get('WALKER_TEST_BASELINE_NODE'):
    module=types.ModuleType('walker_mapping.baseline_node')
    module.__package__='walker_mapping'
    source=subprocess.check_output(['git','show','c17a3f5:src/walker_mapping/walker_mapping/node.py'],text=True)
    exec(source,module.__dict__)
    Mapping=module.Mapping

class PipelineTests(unittest.TestCase):
    def test_two_matched_scans_are_both_integrated_between_map_publications(self):
        rclpy.init(args=['--ros-args','-r','__ns:=/walker_tests','-r','__node:=mapping_pipeline_test'])
        node=Mapping()
        try:
            self.assertEqual(node.get_namespace(),'/walker_tests')
            for ns,point in ((100000000,[1.01,0.,0.,1.]),(200000000,[0.,1.01,0.,1.])):
                h=Header(stamp=Time(sec=100,nanosec=ns),frame_id='walker_map')
                cloud=make_cloud(np.array([point]),h)
                odom=Odometry(header=h,child_frame_id='walker_imu');odom.pose.pose.orientation.w=1.
                node.cloud(cloud);node.odom(odom)
            end=time.monotonic()+1.1
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.03)
            self.assertEqual(node.received,2,'map must retain intermediate scans, not only the latest')
            self.assertEqual(int(node.grid.cells[400,420]),100)
            self.assertEqual(int(node.grid.cells[420,400]),100)
            self.assertIsNotNone(node.snapshot)
            self.assertEqual(node.snapshot[0].header.stamp.nanosec,200000000)
        finally:
            node.destroy_node();rclpy.shutdown()
if __name__=='__main__':unittest.main()
