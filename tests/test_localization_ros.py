import importlib.util
from pathlib import Path
import struct
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/walker_localization'),str(ROOT/'scripts')]

@unittest.skipUnless(importlib.util.find_spec('rclpy'),'ROS integration runs on Jetson')
class CloudTests(unittest.TestCase):
    def test_transform_preserves_other_fields_and_timestamp(self):
        self.assertTrue((ROOT/'src/walker_localization/walker_localization/ros_support.py').exists(),'ROS transform not implemented')
        from walker_localization.ros_support import transform_cloud
        from sensor_msgs.msg import PointCloud2,PointField
        m=PointCloud2();m.height=1;m.width=1;m.point_step=32;m.row_step=32
        m.header.frame_id='walker_map';m.header.stamp.sec=123
        m.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z','intensity'))]
        m.data=list(struct.pack('<ffffd8s',1,2,3,19,123.456,b'opaque!!'))
        out=transform_cloud(m,[0,-1,0,4,1,0,0,5,0,0,1,6,0,0,0,1])
        self.assertEqual(struct.unpack('<fff',bytes(out.data[:12])),(2,6,9))
        self.assertEqual(bytes(out.data[12:]),bytes(m.data[12:]))
        self.assertEqual(out.header.stamp.sec,123)
        self.assertEqual(out.header.frame_id,'walker_prior_map')
        self.assertEqual(struct.unpack('<fff',bytes(m.data[:12])),(1,2,3))

if __name__=='__main__':unittest.main()
