import importlib,importlib.util,pathlib,sys,time,unittest
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'src/walker_mapping'))
from test_lidar_filter import cloud
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2

class FilterNodeTests(unittest.TestCase):
    def test_real_ros_subset_off_empty_and_malformed_input(self):
        self.assertIsNotNone(importlib.util.find_spec('walker_mapping.filter_node'),'filter ROS layer is missing')
        FilterNode=importlib.import_module('walker_mapping.filter_node').FilterNode
        rclpy.init();executor=SingleThreadedExecutor();nodes=[]
        try:
            probe=rclpy.create_node('filter_probe',namespace='/walker_filter_tests',enable_rosout=False);nodes.append(probe)
            front=FilterNode(config={'mode':'front180','min_range':.35},namespace='/walker_filter_tests/front',input_topic='/walker_filter_tests/raw')
            off=FilterNode(config={'mode':'off','min_range':.35},namespace='/walker_filter_tests/off',input_topic='/walker_filter_tests/raw')
            nodes += [front,off]
            publisher=probe.create_publisher(PointCloud2,'raw',1);received={'front':[],'off':[]}
            for mode in received:
                probe.create_subscription(PointCloud2,'/walker_filter_tests/'+mode+'/lidar_filtered',
                    lambda m,key=mode:received[key].append(m),1)
            for node in nodes:executor.add_node(node)
            end=time.monotonic()+5
            while time.monotonic()<end and (publisher.get_subscription_count()<2 or front.publisher.get_subscription_count()<1 or off.publisher.get_subscription_count()<1):
                executor.spin_once(timeout_sec=.05)
            self.assertEqual(publisher.get_subscription_count(),2)
            m,records=cloud([(-1.,0.,0.,1.),(2.,0.,0.,2.),(.1,0.,0.,3.)])
            publisher.publish(m);end=time.monotonic()+3
            while time.monotonic()<end and not all(received.values()):executor.spin_once(timeout_sec=.05)
            self.assertTrue(all(received.values()),'real ROS messages not received')
            self.assertEqual(bytes(received['front'][-1].data),records[1]);self.assertEqual(received['off'][-1],m)
            empty,_=cloud([(-2.,0.,0.,1.)]);publisher.publish(empty);end=time.monotonic()+2
            while time.monotonic()<end and len(received['front'])<2:executor.spin_once(timeout_sec=.05)
            self.assertEqual(received['front'][-1].width,0)
            before=len(received['front']);bad,_=cloud([(1.,0.,0.,1.)]);bad.point_step=25
            publisher.publish(bad);end=time.monotonic()+.3
            while time.monotonic()<end:executor.spin_once(timeout_sec=.02)
            self.assertEqual(len(received['front']),before)
            self.assertEqual(front.invalid_scans,1)
        finally:
            for node in nodes:executor.remove_node(node);node.destroy_node()
            executor.shutdown();rclpy.shutdown()
if __name__=='__main__':unittest.main()
