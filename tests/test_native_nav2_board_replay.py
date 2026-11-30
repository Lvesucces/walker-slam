"""Jetson-only integration of the board RPC, Nav2 actions and execution feed, without an SDK."""
import base64
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
import uuid
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parents[1]
ENABLED = os.getenv('WALKER_NATIVE_REPLAY') == '1'


@unittest.skipUnless(ENABLED, 'requires the isolated Humble overlay and explicit replay flag')
class NativeBoardReplay(unittest.TestCase):
    def test_rpc_plan_preview_execution_binding_and_pause(self):
        self.assertEqual(os.environ.get('ROS_DOMAIN_ID'), '86')
        self.assertEqual(os.environ.get('ROS_LOCALHOST_ONLY'), '1')
        import numpy as np
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointField, PointCloud2
        from tf2_msgs.msg import TFMessage
        from types import SimpleNamespace
        from walker_navigation import node as legacy
        from walker_navigation.native_navigation import NativeNavigation
        from walker_navigation.native_session import ExecutionLease
        from walker_navigation.geometry import validate_profile, rotate
        from walker_navigation.node import atomic_status
        from navigation_feed import read_sample
        from navigation_runtime import control

        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        scratch = Path(os.environ['WALKER_NATIVE_WORKSPACE']) / 'checks'
        scratch.mkdir(exist_ok=True)
        tmp = tempfile.TemporaryDirectory(dir=scratch)
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        runtime = root/'.runtime'
        runtime.mkdir()
        (root/'config').mkdir()
        for name in ('navigation.json', 'fastlio.yaml', 'lidar_filter.yaml'):
            (root/'config'/name).write_bytes((SOURCE/'config'/name).read_bytes())
        profile = json.loads((root/'config/navigation.json').read_text())
        ident = lambda: str(uuid.uuid4())
        session = dict(nav_session_id=ident(), session_id=ident(), generation=0,
                       base_map_id='123-456',base_fingerprint='a'*64,nav_revision='base',content_hash='c'*64,
                       profile_hash=validate_profile(profile)['hash'],command_id=ident(),goal_id=None,
                       goal=None,desired='paused')
        loc = dict(map_id=session['base_map_id'], map_fingerprint=session['base_fingerprint'],
                   session_id=session['session_id'], generation=0, valid=True, state='localized')
        atomic_status(runtime/'navigation-session.json', session)
        atomic_status(runtime/'localization-session.json', loc)
        field = np.zeros((160,160),dtype=np.uint8)
        field[[0,-1],:] = 100
        field[:,[0,-1]] = 100
        entry = dict(content_hash=session['content_hash'],grid=dict(width=160,height=160,resolution=.05,
                     origin=[-4.,-4.,0.],cells_b64=base64.b64encode(field.tobytes()).decode()))
        class MapStore:
            def __init__(self,*args): pass
            def read(self,*args): return entry
        class Manager:
            def running(self,name): return name in ('localization', 'navigation')
        def cloud(points):
            msg=PointCloud2()
            msg.header.frame_id='walker_map'
            msg.width=len(points);msg.height=1;msg.is_dense=True
            msg.fields=[PointField(name=n,offset=i*4,count=1,datatype=PointField.FLOAT32)
                        for i,n in enumerate(('x','y','z'))]
            msg.point_step=12;msg.row_step=12*len(points)
            msg.data=np.asarray(points,dtype='<f4').tobytes()
            return msg
        floor = profile['ground']['local_z']
        prior_z = profile['ground']['prior_z']
        sensor = cloud([[2.8*math.cos(a),2.8*math.sin(a),floor+h]
                        for a in np.linspace(-1.52,1.52,301) for h in (0.,.45,.95)])
        # Only saved-map storage is replaced by an in-memory, known empty room.
        reference = cloud([[3.5,3.5,prior_z]])
        with patch.object(legacy,'NavigationMaps',MapStore), patch.object(legacy,'load_reference',return_value=(None,reference,None,None)):
            nav=NativeNavigation(SimpleNamespace(root=root,nav_session_id=session['nav_session_id']))
        self.addCleanup(nav.destroy_node)
        self.addCleanup(nav.close)
        source=rclpy.create_node('walker_replay_sensor')
        self.addCleanup(source.destroy_node)
        op=source.create_publisher(Odometry,'/walker_slam/odom',10)
        cp=source.create_publisher(PointCloud2,'/walker_slam/cloud_registered',10)
        tp=source.create_publisher(TFMessage,'/walker_slam/tf',10)
        imu_to_base=profile['imu_to_base']
        q=imu_to_base['rotation']
        imu_q=[-q[0],-q[1],-q[2],q[3]]
        shift=rotate(imu_q,imu_to_base['translation'])
        lease=ExecutionLease(runtime)
        last_input=0.
        cloud_online=True
        def feed():
            ns=time.time_ns()
            odom=Odometry();odom.header.frame_id='walker_map';odom.child_frame_id='walker_imu'
            odom.header.stamp.sec=ns//10**9;odom.header.stamp.nanosec=ns%10**9
            odom.pose.pose.position.x=-shift[0];odom.pose.pose.position.y=-shift[1]
            odom.pose.pose.position.z=floor-shift[2]
            orient=odom.pose.pose.orientation
            orient.x,orient.y,orient.z,orient.w=imu_q
            tf=TransformStamped();tf.header.stamp=odom.header.stamp;tf.header.frame_id='walker_prior_map'
            tf.child_frame_id='walker_map';tf.transform.rotation.w=1.
            tf.transform.translation.z=prior_z-floor
            sensor.header.stamp=odom.header.stamp
            op.publish(odom);tp.publish(TFMessage(transforms=[tf]))
            if cloud_online:
                cp.publish(sensor)
            atomic_status(runtime/'localization-status.json',dict(loc,updated_at=time.time()))
        def wait_for(test, *, seconds=35, trial=None):
            nonlocal last_input
            deadline=time.monotonic()+seconds
            sample={}
            while time.monotonic()<deadline:
                if time.monotonic()-last_input>=.075:
                    feed();last_input=time.monotonic()
                if trial: lease.renew(trial, nav.session, time.time())
                rclpy.spin_once(nav,timeout_sec=.01)
                path=runtime/'navigation-control-sample.json'
                if path.exists():
                    sample=json.loads(path.read_text())
                    if test(sample):return sample
            self.fail(f"Timed out: sample={sample.get('state')} reason={sample.get('reason')} "
                      f"paths={len(nav.path)}, action={nav.actions.key}, pose={bool(nav.prior_pose)}")
        wait_for(lambda s: s.get('pose') is not None)
        def rpc(action, params=None):
            return control(action,ident(),params or {},root,Manager(),MapStore())
        rpc('goal',dict(map_id=loc['map_id'],map_fingerprint=loc['map_fingerprint'],revision='base',x=1.6,y=0.,yaw=0.))
        rpc('plan')
        wait_for(lambda s:s['state']=='path_ready' and s['path_length']>1.)
        rpc('start')
        preview=wait_for(lambda s:s.get('preview_candidate') is True and s['candidate_control'][0]>0)
        self.assertFalse(preview['valid'])
        self.assertFalse(read_sample(root)['valid'])
        self.assertTrue(read_sample(root,preview_candidate=True)['valid'])
        trial=ident()
        active=wait_for(lambda s:s['valid'] and s.get('execution_id')==trial,trial=trial)
        self.assertNotEqual(active['sample_id'],preview['sample_id'])
        self.assertGreater(active['control'][0],0.)
        self.assertTrue(read_sample(root)['valid'])
        # Keep the localization heartbeat and execution lease alive while scans stop.
        cloud_online=False
        wait_for(lambda s: not s['valid'] and s.get('execution_id') is None, seconds=5., trial=trial)
        self.assertFalse(read_sample(root)['valid'])
        cloud_online=True
        recovered=wait_for(lambda s:s['valid'] and s.get('execution_id')==trial, seconds=10., trial=trial)
        self.assertEqual(recovered['command_id'],active['command_id'])
        self.assertNotEqual(recovered['sample_id'],active['sample_id'])
        lease.clear()
        rpc('pause')
        wait_for(lambda s:s['command_id']!=active['command_id'] and not s['valid'] and not s.get('execution_id'))
        print('Verified RPC plan, non-executable preview, fresh authorized cycle, scan loss, recovery and pause', flush=True)


if __name__ == '__main__':
    unittest.main()
