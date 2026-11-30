"""Synthetic ROS + actual native planner integration, isolated from robot DDS."""
import base64
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
import uuid

ROOT=Path('/mnt/walker-slam')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/walker_navigation'))
from test_navigation_core import profile


@unittest.skipUnless(importlib.util.find_spec('rclpy') and ROOT.exists(),'ROS integration runs on Jetson')
class NavigationROSTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.environ.get('ROS_DOMAIN_ID')!='92' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':raise RuntimeError('Synthetic integration requires isolated ROS domain 92')
        import rclpy
        rclpy.init(args=['--ros-args','--log-level','error'])
    @classmethod
    def tearDownClass(cls):
        import rclpy
        rclpy.try_shutdown()
    def setup_node(self,configured):
        from types import SimpleNamespace
        from walker_navigation import node as module
        from walker_navigation.geometry import validate_profile
        self.tmp=tempfile.TemporaryDirectory(dir=ROOT/'.runtime');self.addCleanup(self.tmp.cleanup);root=Path(self.tmp.name)
        for name in ('config','.runtime','logs'):(root/name).mkdir()
        (root/'install').symlink_to(Path(os.environ.get('WALKER_NAV_TEST_INSTALL',str(ROOT/'install'))),target_is_directory=True)
        p=profile() if configured else dict(schema=1,geometry=None,imu_to_base=None,ground=None,motion=None)
        if configured:
            p['imu_to_base']['translation']=[0,0,0];p['ground']=dict(local_z=0.,prior_z=0.,tolerance=.025)
            p['geometry'].update(vertices=[[.3,.3],[-.6,0],[.3,-.3]],z_max=1.,margin=.025)
        (root/'config/navigation.json').write_text(json.dumps(p))
        self.session=dict(nav_session_id=str(uuid.uuid4()),session_id=str(uuid.uuid4()),generation=0,base_map_id='123-456',base_fingerprint='a'*64,nav_revision='base',content_hash='c'*64,
            profile_hash=validate_profile(p)['hash'],command_id=str(uuid.uuid4()),goal_id=str(uuid.uuid4()),goal=dict(x=1.,y=0.,yaw=0.),desired='preview')
        (root/'.runtime/navigation-session.json').write_text(json.dumps(self.session))
        entry=dict(base_map_id='123-456',base_fingerprint='a'*64,revision='base',content_hash='c'*64,grid=dict(width=200,height=200,resolution=.05,origin=[-5.,-5.,0.],cells_b64=base64.b64encode(bytes(40000)).decode()))
        class Store:
            def __init__(self,*_):pass
            def read(self,*_):return entry
        key=hashlib.sha256(b'synthetic-nav2-native-test-primitives').hexdigest()
        reference=self.cloud(time.time_ns())
        with patch.object(module,'NavigationMaps',Store),patch.object(module,'load_reference',return_value=(None,reference,None,None)),patch.object(module,'prepare',return_value=key):
            self.node=module.Navigation(SimpleNamespace(root=root,nav_session_id=self.session['nav_session_id']))
        self.addCleanup(self.close_node);self.root=root;return self.node
    def close_node(self):self.node.close();self.node.destroy_node()
    def cloud(self,ns):
        import numpy as np
        from sensor_msgs.msg import PointCloud2,PointField
        msg=PointCloud2();msg.header.frame_id='walker_map';msg.header.stamp.sec=ns//10**9;msg.header.stamp.nanosec=ns%10**9
        points=np.array([[3.,i*.02,0.5] for i in range(-20,21)],dtype='<f4')
        msg.height=1;msg.width=len(points);msg.point_step=12;msg.row_step=12*len(points);msg.is_dense=True
        msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))];msg.data=points.tobytes();return msg
    def feed(self,transform_x=0.,*,ns=None):
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        ns=time.time_ns() if ns is None else ns
        cloud=self.cloud(ns);odom=Odometry();odom.header=cloud.header;odom.child_frame_id='walker_imu';odom.pose.pose.orientation.w=1.
        tf=TransformStamped();tf.header.frame_id='walker_prior_map';tf.header.stamp=cloud.header.stamp;tf.child_frame_id='walker_map';tf.transform.rotation.w=1.
        tf.transform.translation.x=float(transform_x)
        (self.root/'.runtime/localization-status.json').write_text(json.dumps(dict(map_id='123-456',map_fingerprint='a'*64,session_id=self.session['session_id'],generation=0,valid=True,state='localized',updated_at=time.time())))
        self.node.odom(odom);self.node.tf(TFMessage(transforms=[tf]));self.node.cloud(cloud);self.node.tick()
    def test_null_geometry_publishes_status_without_native_computation(self):
        node=self.setup_node(False);self.feed();state=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertEqual(state['state'],'geometry_unconfigured');self.assertFalse(state['path_valid']);self.assertIsNone(node.native.process)
        topics=node.get_publisher_names_and_types_by_node('preview','/walker_slam/navigation')
        self.assertFalse(any('cmd_vel' in name or 'command' in name for name,_ in topics))

    def test_delayed_pair_within_one_second_updates_navigation_and_display(self):
        node=self.setup_node(True);node.preparation=None;node.primitive=None
        instant=time.time()
        with patch('time.time_ns',return_value=int(instant*1e9)):
            node.now=lambda:instant+.7
            self.feed()
        self.assertIsNotNone(node.consumed_ns)
        self.assertTrue(node.state.fresh(instant+.7))
        self.assertTrue(node.map_observation.fresh(instant+.7,True))
        self.assertFalse(node.state.fresh(instant+1.01))
        self.assertFalse(node.map_observation.fresh(instant+1.01,True))

    def test_early_scans_keep_last_due_observation_then_expire_on_silence(self):
        from geometry_msgs.msg import PoseStamped
        node=self.setup_node(True);node.preparation=None
        self.session.update(command_id=str(uuid.uuid4()),desired='paused',goal=None,goal_id=None)
        (self.root/'.runtime/navigation-session.json').write_text(json.dumps(self.session))
        base_ns=time.time_ns()
        clock=[base_ns/1e9]
        node.now=lambda:clock[0]

        def send(offset_ms):
            ns=base_ns+offset_ms*1_000_000
            pose=PoseStamped();pose.header=node.header('walker_prior_map',ns)
            pose.pose.position.x=offset_ms/1000.;pose.pose.orientation.w=1.
            node.localized_pose(pose)
            self.feed(ns=ns)

        def status():
            node.publish_status()
            return json.loads((self.root/'.runtime/navigation-status.json').read_text())

        node.tick()  # Simulate startup before the first observation.
        send(-60)
        epoch=node.state.epoch
        for offset in (40,140):
            send(offset)
            current=status()
            self.assertTrue(current['observation_valid'])
            self.assertEqual(current['obstacles_stamp_ns'],str(base_ns-60_000_000))
            self.assertAlmostEqual(current['localization_pose']['x'],-.06)
            self.assertTrue(node.state.fresh(clock[0]))
            self.assertEqual(node.state.epoch,epoch)
            self.assertEqual(current['reason'],'当前定位与实时点云有效')

        clock[0]=(base_ns+50_000_000)/1e9
        node.tick()
        current=status()
        self.assertEqual(current['obstacles_stamp_ns'],str(base_ns+40_000_000))
        self.assertAlmostEqual(current['localization_pose']['x'],.04)
        clock[0]=(base_ns+150_000_000)/1e9
        node.tick()
        self.assertEqual(status()['obstacles_stamp_ns'],str(base_ns+140_000_000))
        self.assertEqual(node.state.epoch,epoch)

        clock[0]=(base_ns+1_200_000_000)/1e9
        node.tick()
        expired=status()
        self.assertFalse(expired['observation_valid'])
        self.assertIsNone(expired['obstacles_stamp_ns'])
        self.assertNotIn('localization_pose',expired)
        self.assertFalse(node.state.fresh(clock[0]))

    def test_new_result_notifies_status_without_waiting_for_periodic_publication(self):
        node=self.setup_node(True);node.preparation=None;node.primitive=None
        clock=[100.];node.now=lambda:clock[0]
        node.state.observe(100.,100.,100.,True)
        node.state.result.update(state='preview_ready',path_valid=True,local_trajectory_valid=True)
        node.state.local_result_at=100.;node.state.local_valid_until=100.2
        node.publish_status()
        with patch.object(node,'update'),patch.object(node,'publish_control_sample'),patch.object(node,'publish_status',wraps=node.publish_status) as publish:
            clock[0]=100.05;node.tick();self.assertEqual(publish.call_count,0)
            node.state.local_result_at=100.05;node.state.local_valid_until=100.25
            node.tick();self.assertEqual(publish.call_count,1)
            node.state.result.update(state='preview_blocked',local_trajectory_valid=False)
            node.tick();self.assertEqual(publish.call_count,2)

    def test_new_obstacle_or_pose_change_revokes_completed_local_job(self):
        from concurrent.futures import Future
        import copy
        node=self.setup_node(True);node.preparation=None;node.primitive=None;self.feed()
        for changed in ('future_obstacle','persistent_future_obstacle','slow_current_obstacle','pose','pose_with_obstacle'):
            with self.subTest(changed=changed):
                now=node.now();node.state.observe(now,now,now,True)
                node.local_opt_fail_since=now-3.0 if changed=='persistent_future_obstacle' else None
                node.prior_pose=dict(position=[0.,0.,0.],yaw=0.)
                token=node.state.begin('local',now);token.update(transform=[0.,0.,0.],start_pose=[0.,0.,0.])
                node.state.jobs['local']=copy.deepcopy(token);node.job=token;node.transform=[0.,0.,0.]
                grid=dict(width=200,height=200,resolution=.05,origin=[-5.,-5.,0.],cells=bytes(40000))
                node.job_grids=dict(collision=grid,coverage=grid);node.local_grid=copy.deepcopy(grid)
                node.path=[[0.,0.,0.],[1.,0.,0.]];node.need_global=False
                if changed!='pose':
                    cells=bytearray(grid['cells'])
                    # Future-horizon obstacle at x=+0.40 m (clear at x=0, hits x=0.20);
                    # current-pose obstacle at x=+0.15 m (hits robot at x=0 immediately).
                    col=103 if changed=='slow_current_obstacle' else 108
                    cells[100*200+col]=100;node.local_grid['cells']=bytes(cells)
                if changed in ('pose','pose_with_obstacle'):node.prior_pose['position'][0]=.15
                node.future=Future();node.future.set_result(dict(ok=True,trajectory=[[0.,0.,0.],[.2,0.,0.]],controls=[[.05,0.]],coverage_sufficient=False))
                epoch=node.state.epoch
                with patch.object(node,'now',return_value=now+(.31 if changed=='slow_current_obstacle' else .02)),patch.object(node.replanner,'update',return_value=True) as replan:
                    node.collect(node.now())
                if changed=='pose':
                    self.assertEqual(node.state.result['state'],'preview_stale')
                    self.assertEqual(node.state.reason,'局部结果已过期，等待新一轮预览')
                    self.assertEqual(node.state.epoch,epoch)
                    self.assertTrue(node.state.result['path_valid'])
                    self.assertFalse(node.need_global)
                    replan.assert_not_called()
                elif changed=='future_obstacle':
                    # Current pose is clear: revoke velocity immediately (hold zero) and trigger replan.
                    self.assertEqual(node.state.result['state'],'preview_stale')
                    self.assertIn('当前障碍复核未通过',node.state.reason)
                    self.assertTrue(node.need_global)
                    self.assertIsNotNone(node.local_opt_fail_since)
                else:
                    # Current pose blocked or persistent >=2.5 s horizon block: escalate immediately to preview_blocked.
                    self.assertEqual(node.state.result['state'],'preview_blocked')
                    self.assertIn('当前障碍复核未通过',node.state.reason)
                    self.assertGreater(node.state.epoch,epoch)
                self.assertFalse(node.state.snapshot(node.now())['local_trajectory_valid'])
                self.assertIsNone(node.control_proposal)

    def test_completion_race_cannot_check_a_grid_older_than_consumed_scan(self):
        from unittest.mock import Mock
        node=self.setup_node(True);node.preparation=None;node.primitive=None;self.feed()
        node.grid_stamp=1;node.consumed_ns=2;node.local_grid={'version':'old'}
        node.future=Mock();node.future.done.side_effect=[False,True];node.job={'kind':'local'}
        versions=[]
        with patch.object(node,'consume_pair'),patch.object(node,'assemble_local',side_effect=lambda _:setattr(node,'local_grid',{'version':'new'})),patch.object(node,'collect',side_effect=lambda _:versions.append(node.local_grid['version'])):
            node.update()
        self.assertEqual(versions,['new'])

    def test_motion_history_is_not_thinned_by_cloud_or_localization_pairing(self):
        from nav_msgs.msg import Odometry
        from walker_navigation.tracking import observed_velocity
        node=self.setup_node(True);node.preparation=None
        end=time.time_ns()
        for lag in (.4,.3,.2,.1,0):
            msg=Odometry();msg.header=node.header('walker_map',end-int(lag*1e9));msg.child_frame_id='walker_imu';msg.pose.pose.orientation.w=1.
            node.odom(msg)
        self.assertEqual(len(node.base_history),5,'velocity must use all odometry even while cloud pairing waits')
        measured=observed_velocity(node.base_history,end/1e9,node.profile['motion'])
        self.assertTrue(measured['compatible']);self.assertEqual(measured['velocity'],[0.,0.])

    def test_expensive_observation_processing_cannot_backdate_control_acceptance(self):
        from concurrent.futures import Future
        import copy
        node=self.setup_node(True);node.preparation=None;node.primitive=None
        node.velocity=[0.,0.]
        clock=[100.];node.now=lambda:clock[0];node.localization_valid=lambda:True
        node.transform=[0.,0.,0.];node.path=[[0.,0.,0.],[1.,0.,0.]];node.need_global=False
        node.state.observe(100.,100.,100.,True);node.pose_stamp=node.cloud_stamp=100.
        node.prior_pose=dict(position=[0.,0.,0.],yaw=0.)
        node.local_grid=dict(width=200,height=200,resolution=.05,origin=[-5.,-5.,0.],cells=bytes(40000))
        token=node.state.begin('local',100.);token.update(transform=[0.,0.,0.],start_pose=[0.,0.,0.]);node.state.jobs['local']=copy.deepcopy(token)
        node.job=token;node.future=Future();node.future.set_result(dict(ok=True,trajectory=[[0.,0.,0.],[.1,0.,0.]],controls=[[.05,0.]],coverage_sufficient=False))
        node.consume_pair=lambda:clock.__setitem__(0,100.31)
        node.update()
        self.assertIsNone(node.control_proposal,'a result older than the 300ms compute budget must never be exported')
        self.assertIn('计算预算',node.state.reason)
        self.assertFalse(node.state.result.get('local_trajectory_valid'))

    def test_completed_computation_wakes_executor_without_waiting_for_sensor_timer(self):
        import rclpy
        node=self.setup_node(True);node.preparation=None;node.primitive='synthetic'
        def computed(*_):
            time.sleep(.02)
            return dict(ok=True,path=[[0.,0.,0.],[1.,0.,0.]])
        node.global_compute=computed
        for timer in node.timers:timer.cancel()
        self.feed()
        deadline=time.monotonic()+.25
        while time.monotonic()<deadline and not node.state.result.get('path_valid'):
            rclpy.spin_once(node,timeout_sec=.005)
        self.assertTrue(node.state.result.get('path_valid'),'completed work must wake the executor without another periodic tick')

    def test_invalid_body_calibration_keeps_display_obstacles_but_never_planning_fresh(self):
        import math
        from concurrent.futures import Future
        node=self.setup_node(True);node.preparation=Future();node.preparation.set_result('synthetic')
        node.profile['imu_to_base']['rotation']=[math.sin(.15),0.,0.,math.cos(.15)]
        # First observation can be visualized even though the body gate fails.
        self.feed();node.publish_status();state=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertIn('倾斜',state['reason']);self.assertFalse(state['path_valid']);self.assertFalse(state['local_trajectory_valid'])
        self.assertFalse(node.state.fresh(node.now()));self.assertIsNone(node.volume.grid)
        self.assertIsNotNone(state['obstacles_stamp_ns']);self.assertTrue(state['observation_valid'])
        self.assertIsNone(node.native.process);self.assertIsNone(node.future)
        # A tick without a new cloud must not restore planner freshness.
        node.tick();node.publish_status();self.assertFalse(node.state.fresh(node.now()));self.assertIsNone(node.future)
        loc=json.loads((self.root/'.runtime/localization-status.json').read_text());loc['valid']=False
        (self.root/'.runtime/localization-status.json').write_text(json.dumps(loc))
        node.publish_status();state=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertIsNone(state['obstacles_stamp_ns']);self.assertFalse(state['observation_valid'])

    def test_bad_body_pose_revokes_previously_fresh_planning_state(self):
        import math
        node=self.setup_node(True);node.preparation=None;node.primitive='synthetic'
        self.session.update(desired='paused',goal=None,goal_id=None)
        (self.root/'.runtime/navigation-session.json').write_text(json.dumps(self.session))
        self.feed();self.assertTrue(node.state.fresh(node.now()))
        node.profile['imu_to_base']['rotation']=[math.sin(.15),0.,0.,math.cos(.15)]
        self.feed();node.publish_status()
        self.assertFalse(node.state.fresh(node.now()))
        status=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertNotIn('nav_pose',status);self.assertTrue(status['observation_valid'])
        self.assertFalse(status['path_valid']);self.assertFalse(status['local_trajectory_valid'])

    def test_localization_arrow_survives_invalid_body_but_requires_exact_scan_and_localization(self):
        import math
        from geometry_msgs.msg import PoseStamped
        node=self.setup_node(True);node.preparation=None
        node.profile['imu_to_base']['rotation']=[math.sin(.15),0.,0.,math.cos(.15)]
        self.feed();ns=node.map_observation.stamp_ns
        msg=PoseStamped();msg.header=node.header('walker_prior_map',ns)
        msg.pose.position.x=1.25;msg.pose.position.y=-.75
        msg.pose.orientation.z=math.sin(.3);msg.pose.orientation.w=math.cos(.3)
        self.assertTrue(hasattr(node,'localized_pose'),'localization display still depends on body calibration')
        node.localized_pose(msg);node.publish_status()
        status=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertEqual(status['localization_pose']['x'],1.25);self.assertEqual(status['localization_pose']['y'],-.75)
        self.assertAlmostEqual(status['localization_pose']['yaw'],.6)
        self.assertFalse(status['path_valid']);self.assertFalse(node.state.fresh(node.now()))
        self.feed();node.publish_status();status=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertNotIn('localization_pose',status,'old pose cannot follow a newer obstacle packet')
        msg.header=node.header('wrong_frame',node.map_observation.stamp_ns);node.localized_pose(msg);node.publish_status()
        self.assertNotIn('localization_pose',json.loads((self.root/'.runtime/navigation-status.json').read_text()))
        msg.header=node.header('walker_prior_map',node.map_observation.stamp_ns);node.localized_pose(msg)
        loc=json.loads((self.root/'.runtime/localization-status.json').read_text());loc['valid']=False
        (self.root/'.runtime/localization-status.json').write_text(json.dumps(loc));node.publish_status()
        self.assertNotIn('localization_pose',json.loads((self.root/'.runtime/navigation-status.json').read_text()))
    def test_failed_primitive_preparation_leaves_preparing_state(self):
        from concurrent.futures import Future
        node=self.setup_node(True)
        failed=Future();failed.set_exception(ValueError('synthetic primitive preparation failed'))
        node.preparation=failed
        self.feed();node.publish_status()
        state=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertNotEqual(state['state'],'preparing')
        self.assertIn('synthetic primitive preparation failed',state['reason'])
        self.assertFalse(state['path_valid']);self.assertIsNone(node.native.process)
    def test_expired_local_result_clears_candidate_and_published_path(self):
        node=self.setup_node(True);node.preparation=None
        now=node.now();node.state.observe(now,now,now,True)
        node.path=[[0,0,0],[1,0,0]];node.local_candidate=[[0,0,0],[.2,0,0]];node.local_stamp='123'
        node.state.result.update(path_valid=True,local_trajectory_valid=True,coverage_sufficient=True)
        node.state.local_result_at=now-.3
        with patch.object(node,'publish_path') as published:
            node.publish_status()
            published.assert_any_call('local_trajectory',[])
        self.assertFalse(node.local_candidate);self.assertIsNone(node.local_stamp);self.assertTrue(node.path)

    def test_queued_ray_keeps_its_acquisition_timestamp(self):
        import struct
        from unittest.mock import Mock
        from sensor_msgs.msg import PointField
        from walker_navigation import node as module
        node=self.setup_node(True);now=time.time();ns=int(now*1e9)
        raw=self.cloud(ns);raw.width=raw.height=1;raw.point_step=raw.row_step=20
        raw.fields.append(PointField(name='timestamp',offset=12,datatype=8,count=1))
        raw.data=struct.pack('<fffd',1.,0.,.5,float(ns));node.raw.append(raw)
        pose=dict(position=[0.,0.,0.],rotation=[0.,0.,0.,1.])
        node.poses.extend([dict(pose,stamp=now-.1),dict(pose,stamp=now+.1)])
        node.imus.extend([dict(stamp=now-.1,gyro=[0.,0.,0.]),dict(stamp=now+.1,gyro=[0.,0.,0.])])
        node.profile['observation'].update(rays_validated=True,position_error_bound=.001)
        node.volume=Mock(mode='mark_only',reason='synthetic test')
        with patch.object(module,'reconstruct_rays',return_value=[([0,0,0],[1,0,.5])]):
            node.consume_rays(pose,now+.1)
        self.assertAlmostEqual(node.volume.timed_rays.call_args.args[2],ns/1e9,places=6)

    def test_input_expiring_during_local_grid_assembly_skips_job(self):
        import numpy as np
        node=self.setup_node(True);node.preparation=None;node.primitive='synthetic';node.need_global=False
        now=node.now();node.pose_stamp=node.cloud_stamp=now
        node.base_pose=dict(position=[0.,0.,0.],rotation=[0.,0.,0.,1.],yaw=0.)
        node.prior_pose=dict(node.base_pose)
        node.transform=[0.,0.,0.];node.path=[[0.,0.,0.],[1.,0.,0.]];node.velocity=[0.,0.]
        node.volume.update(np.empty((0,3)),node.base_pose,now,1)
        node.consumed_ns=1
        node.local_grid=node.grid;node.coverage_grid=dict(node.grid,has_free=False)
        (self.root/'.runtime/localization-status.json').write_text(json.dumps(dict(map_id='123-456',map_fingerprint='a'*64,session_id=self.session['session_id'],generation=0,valid=True,state='localized',updated_at=time.time())))
        clock=[now]
        with patch.object(node,'now',side_effect=lambda:clock[0]),patch.object(node,'assemble_local',side_effect=lambda _:clock.__setitem__(0,now+1.1)):
            node.update()
        self.assertIsNone(node.job);self.assertIsNone(node.future)
    def test_actual_planner_to_map_based_local_preview_then_stale_clear(self):
        node=self.setup_node(True);deadline=time.monotonic()+12;last={}
        while time.monotonic()<deadline:
            self.feed();last=json.loads((self.root/'.runtime/navigation-status.json').read_text())
            if last['state']=='preview_ready' and node.local_candidate:break
            time.sleep(.04)
        self.assertTrue(last['path_valid'],last);self.assertEqual(last['state'],'preview_ready',last)
        self.assertTrue(node.local_candidate);self.assertFalse(last['coverage_sufficient']);self.assertTrue(last['local_trajectory_valid']);self.assertFalse(last['execution_available'])
        time.sleep(1.05);node.tick();node.publish_status();last=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertFalse(last['path_valid']);self.assertFalse(node.path);self.assertFalse(node.local_candidate)

    def test_fresh_gait_motion_keeps_route_and_submits_local_job(self):
        import math
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from tf2_msgs.msg import TFMessage

        node=self.setup_node(True);node.preparation=None;node.primitive=None
        self.feed()
        node.primitive='synthetic';node.need_global=False
        path=[[0.,0.,0.],[1.,0.,0.]]
        node.path=path;node.state.result['path_valid']=True
        epoch=node.state.epoch
        for forward,side,turn in ((.006,-.015,-.111),(-.003,-.058,-.283),(-.023,0.,0.)):
            with self.subTest(forward=forward,side=side,turn=turn):
                end=time.time_ns()
                for i in range(6):
                    dt=i*.1
                    odom=Odometry()
                    odom.header=node.header('walker_map',end-(5-i)*100000000)
                    odom.child_frame_id='walker_imu'
                    odom.pose.pose.position.x=forward*dt
                    odom.pose.pose.position.y=side*dt
                    odom.pose.pose.orientation.z=math.sin(turn*dt/2)
                    odom.pose.pose.orientation.w=math.cos(turn*dt/2)
                    node.odom(odom)
                transform=TransformStamped()
                transform.header=node.header('walker_prior_map',end)
                transform.child_frame_id='walker_map'
                transform.transform.rotation.w=1.
                node.tf(TFMessage(transforms=[transform]))
                node.cloud(self.cloud(end))
                with patch.object(node,'submit_compute') as submit:
                    node.update()
                self.assertEqual(node.state.epoch,epoch)
                self.assertEqual(node.path,path)
                submit.assert_called_once()
                job=submit.call_args.args[1]
                self.assertEqual(job['start'],[node.prior_pose['position'][0],node.prior_pose['position'][1],node.prior_pose['yaw']])
                self.assertEqual(job['velocity'],node.velocity)
                self.assertGreaterEqual(job['velocity'][0],0.)

    def test_velocity_history_gap_preserves_route(self):
        node=self.setup_node(True);node.preparation=None;node.primitive=None;self.feed()
        path=[[0.,0.,0.],[1.,0.,0.]]
        node.primitive='synthetic';node.need_global=False;node.path=path
        node.state.result['path_valid']=True
        node.velocity=None
        node.control_proposal={'id':'previous'}
        with patch.object(node,'consume_pair'):
            node.update()
        status=node.state.snapshot(node.now())
        self.assertEqual(status['state'],'preview_stale')
        self.assertEqual(status['reason'],'等待连续的新鲜实测位姿')
        self.assertEqual(node.path,path)
        self.assertTrue(status['path_valid'])
        self.assertFalse(status['local_trajectory_valid'])
        self.assertIsNone(node.control_proposal)

    def test_velocity_history_gap_withdraws_previous_and_inflight_controls(self):
        from concurrent.futures import Future
        import copy
        node=self.setup_node(True);node.preparation=None;node.primitive=None;self.feed()
        node.primitive='synthetic';node.need_global=False;node.path=[[0.,0.,0.],[1.,0.,0.]]
        with patch.object(node,'consume_pair'),patch.object(node,'submit_compute'):
            now=node.now();epoch=node.state.epoch
            node.state.result.update(state='preview_ready',path_valid=True,local_trajectory_valid=True)
            node.state.local_result_at=now;node.state.local_valid_until=now+.2
            node.local_grid=node.grid;node.coverage_grid=node.grid
            node.job=node.state.begin('local',now)
            node.job.update(transform=node.transform,start_pose=[0.,0.,0.])
            node.state.jobs['local']=copy.deepcopy(node.job)
            node.job_grids=dict(collision=node.grid,coverage=node.grid);node.future=Future()
            node.control_proposal=dict(id='old',at=now,input_stamp=now,epoch=epoch,control=[.05,0.])
            node.velocity=None
            node.update();node.publish_control_sample()
            sample=json.loads((self.root/'.runtime/navigation-control-sample.json').read_text())
            self.assertFalse(sample['valid'])
            self.assertEqual(sample['state'],'preview_stale')
            self.assertEqual(node.state.epoch,epoch)
            self.assertIsNone(node.control_proposal)
            node.velocity=[0.,0.]
            node.future.set_result(dict(ok=True,trajectory=[[0.,0.,0.],[.1,0.,0.]],controls=[[.05,0.]],coverage_sufficient=False))
            node.collect(node.now())
            self.assertIsNone(node.control_proposal)
            self.assertFalse(node.state.snapshot(node.now())['local_trajectory_valid'])

    def test_measured_arrival_stops_local_predictions_without_advancing_pose(self):
        node=self.setup_node(True);node.preparation=None;node.primitive='synthetic';node.need_global=False
        node.goal=dict(x=0.,y=0.,yaw=0.);node.path=[[0.,0.,0.],[1.,0.,0.]]
        self.feed();node.publish_status()
        state=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertEqual(state['state'],'goal_reached',state.get('reason'))
        self.assertFalse(node.local_candidate);self.assertFalse(state['execution_available'])
        self.assertEqual(node.base_pose['position'],[0.,0.,0.])

    def test_recent_obstacle_grid_is_available_before_a_goal_and_bound_to_sensor_stamp(self):
        node=self.setup_node(True);node.preparation=None;node.goal=None;node.need_global=False
        self.feed();node.publish_status()
        state=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertIsNotNone(state.get('obstacles_stamp_ns'))
        self.assertIsNotNone(node.local_grid)
        self.assertTrue(any(v==100 for v in node.local_grid['live_cells']))
        self.assertIn('/walker_slam/navigation/obstacles',dict(node.get_publisher_names_and_types_by_node('preview','/walker_slam/navigation')))

    def test_first_plan_and_preview_include_live_obstacles_in_prior_coordinates(self):
        from concurrent.futures import Future
        from walker_navigation.geometry import check_sweep
        node=self.setup_node(True);node.preparation=None
        node.primitive=hashlib.sha256(b'synthetic-nav2-native-test-primitives').hexdigest()
        node.grid=dict(node.grid,cells=bytes(40000))
        original=node.grid['cells']
        for desired in ('plan','preview'):
            with self.subTest(desired=desired):
                node.future=None;node.job=None
                self.session.update(desired=desired,command_id=str(uuid.uuid4()),goal=dict(x=4.,y=0.,yaw=0.))
                (self.root/'.runtime/navigation-session.json').write_text(json.dumps(self.session))
                pending=Future();self.addCleanup(pending.cancel)
                with patch.object(node.pool,'submit',return_value=pending) as submit:
                    self.feed(transform_x=-1.)
                self.assertIsNotNone(node.job)
                job,grid=submit.call_args.args[1:]
                # The live wall at odometry x=3 must appear at prior-map x=2.
                self.assertEqual(grid['cells'][100*200+140],100)
                self.assertEqual(node.grid['cells'],original,'live observations must not edit the saved map')
                self.assertEqual(job['start'],[-1.,0.,0.])
                self.assertEqual(job['goal'],[4.,0.,0.])
                self.assertFalse(check_sweep([job['start'],job['goal']],grid,node.profile)['valid'])
                node.future=None;node.job=None;pending.cancel()
                result=node.global_compute(job,grid)
                self.assertTrue(result['ok'],result.get('reason'))
                self.assertTrue(check_sweep(result['path'],grid,node.profile)['valid'])
                self.assertGreater(max(abs(p[1]) for p in result['path']),.4)

    def test_local_window_keeps_original_static_cells_under_rotated_localization(self):
        import math
        import numpy as np
        from walker_navigation.pipeline import to_local,to_prior
        node=self.setup_node(True);node.preparation=None
        cells=bytearray(40000);cells[103*200+106]=100;cells[105*200+104]=255
        node.grid.update(origin=[-5.013,-4.981,0.],cells=bytes(cells))
        node.transform=[.23,-.17,.43];pose=[.011,-.021,.32];local=to_local(pose,node.transform)
        node.prior_pose=dict(position=[*pose[:2],0.],yaw=pose[2])
        node.base_pose=dict(position=[*local[:2],0.],rotation=[0.,0.,math.sin(local[2]/2),math.cos(local[2]/2)],yaw=local[2])
        now=node.now();node.consumed_ns=int(now*1e9);node.volume.update(np.empty((0,3)),node.base_pose,now,1)
        with patch.object(node,'publish_grid') as published:node.assemble_local(now)
        grid=node.local_grid;r=grid['resolution'];x0=(grid['origin'][0]-node.grid['origin'][0])/r;y0=(grid['origin'][1]-node.grid['origin'][1])/r
        self.assertAlmostEqual(x0,round(x0));self.assertAlmostEqual(y0,round(y0))
        for y in range(grid['height']):
            for x in range(grid['width']):
                sx,sy=round(x0)+x,round(y0)+y
                expected=cells[sy*200+sx] if 0<=sx<200 and 0<=sy<200 else 255
                self.assertEqual(grid['prior_cells'][y*grid['width']+x],expected)
        self.assertEqual(published.call_args_list[0].args[2],'walker_prior_map')
        node.volume.update(np.array([[1.,0.,.5]]),node.base_pose,now+.01,2)
        node.assemble_local(now+.01);grid=node.local_grid;point=to_prior([1.,0.,0.],node.transform)
        x=math.floor((point[0]-grid['origin'][0])/r);y=math.floor((point[1]-grid['origin'][1])/r)
        self.assertEqual(grid['live_cells'][y*grid['width']+x],100,'rotated live returns must keep their prior-map position')

    def test_local_request_and_published_result_use_prior_coordinates_once(self):
        from concurrent.futures import Future
        node=self.setup_node(True);node.primitive=None;self.feed(transform_x=1.)
        node.preparation=None;node.primitive='synthetic';node.need_global=False
        node.goal=dict(x=2.,y=0.,yaw=0.);node.path=[[1.,0.,0.],[2.,0.,0.]]
        node.state.result['path_valid']=True;node.velocity=[0.,0.]
        pending=Future()
        with patch.object(node.pool,'submit',return_value=pending) as submit:node.update()
        job=submit.call_args.args[1]
        self.assertEqual(job['start'],[1.,0.,0.]);self.assertEqual(job['goal'],[2.,0.,0.])
        self.assertEqual(job['path'][0],[1.,0.,0.])
        trajectory=[[1.,0.,0.],[1.2,0.,0.]]
        pending.set_result(dict(ok=True,trajectory=trajectory,coverage_sufficient=False))
        with patch.object(node,'publish_path') as published:node.collect(node.now())
        self.assertEqual(published.call_args.args[:2],('local_trajectory',trajectory))

    def test_worker_timeout_recovers_with_global_initialization_budget(self):
        from concurrent.futures import Future
        import copy
        node=self.setup_node(True);node.preparation=None;node.need_global=False
        now=node.now();node.state.observe(now-.2,now-.2,now-.2,True)
        token=node.state.begin('local',now-.2);token['transform']=[0.,0.,0.]
        node.state.jobs['local']=copy.deepcopy(token);node.job=token;node.transform=[0.,0.,0.]
        node.state.observe(now,now,now,True)
        node.future=Future();node.future.set_exception(TimeoutError('Nav2 calculation exceeded its time budget'))
        node.collect(now)
        self.assertTrue(node.need_global,'a cold native worker cannot restart within the short local deadline')
        self.assertFalse(node.state.snapshot(now)['local_trajectory_valid'])

    def test_accepted_trajectory_is_revoked_on_correction_while_next_job_pending(self):
        from concurrent.futures import Future
        import copy
        node=self.setup_node(True);node.preparation=None;node.primitive=None
        self.feed();now=node.now()
        node.path=[[0.,0.,0.],[1.,0.,0.]];node.local_candidate=[[0.,0.,0.],[.2,0.,0.]]
        node.local_transform=[0.,0.,0.];node.local_stamp='123'
        node.state.result.update(path_valid=True,local_trajectory_valid=True,coverage_sufficient=False)
        node.state.local_result_at=now
        token=node.state.begin('local',now);token['transform']=[0.,0.,0.]
        node.state.jobs['local']=copy.deepcopy(token);node.job=token
        node.future=Future();self.addCleanup(node.future.cancel)
        self.feed(transform_x=.5);node.publish_status()
        result=json.loads((self.root/'.runtime/navigation-status.json').read_text())
        self.assertFalse(result['local_trajectory_valid'],'a corrected pose cannot retain a green trajectory checked in the old frame')
        self.assertIsNone(result['local_stamp_ns']);self.assertFalse(node.local_candidate)
        self.assertIsNone(node.local_transform);self.assertTrue(node.need_global)

    def test_preview_retries_failed_route_with_fresh_inputs_after_bounded_delay(self):
        from concurrent.futures import Future
        node=self.setup_node(True);node.preparation=None;node.primitive=None
        self.feed();now=node.now();node.job=node.state.begin('global',now)
        node.future=Future();node.future.set_result(dict(ok=False,reason='no_route'))
        node.collect(now);node.primitive='synthetic'
        pending=Future();self.addCleanup(pending.cancel)
        with patch.object(node.pool,'submit',return_value=pending) as submit:
            self.feed();submit.assert_not_called()
            deadline=time.monotonic()+2.4
            while time.monotonic()<deadline and not submit.called:
                time.sleep(.08);self.feed()
            submit.assert_called_once()
        self.assertEqual(node.job['kind'],'global')
        self.assertEqual(node.goal,dict(x=1.,y=0.,yaw=0.))

    def test_transient_optimizer_failure_replans_at_zero_and_normal_stride_keeps_moving(self):
        from concurrent.futures import Future
        import copy
        node=self.setup_node(True);node.preparation=None;node.primitive=None;self.feed()
        now=node.now();node.state.observe(now,now,now,True)
        grid=dict(width=200,height=200,resolution=.05,origin=[-5.,-5.,0.],cells=bytes(40000))
        node.job_grids=dict(collision=grid,coverage=grid);node.local_grid=copy.deepcopy(grid)
        node.path=[[0.,0.,0.],[1.,0.,0.]];node.need_global=False;node.transform=[0.,0.,0.]
        # 1) 8 cm bipedal stride during solve still passes collision sweep and updates control.
        node.prior_pose=dict(position=[0.,0.,0.],yaw=0.)
        tok=node.state.begin('local',now);tok.update(transform=[0.,0.,0.],start_pose=[0.,0.,0.])
        node.state.jobs['local']=copy.deepcopy(tok);node.job=tok
        node.prior_pose=dict(position=[.08,0.,0.],yaw=0.)
        accel=[[min(.15,.01*(i+1)),0.] for i in range(15)]
        node.future=Future();node.future.set_result(dict(ok=True,trajectory=[[.08,0.,0.],[.2,0.,0.]],controls=accel,coverage_sufficient=False))
        with patch.object(node,'now',return_value=now+.04):node.collect(now+.04)
        self.assertEqual(node.state.result['state'],'preview_ready')
        self.assertIsNotNone(node.control_proposal)
        self.assertGreater(node.control_proposal['control'][0],.10)
        prev_id=node.control_proposal['id']
        # 2) Mid-compute 2 cm localization tweak discards stale job while keeping valid unexpired proposal.
        tok2=node.state.begin('local',now+.06);tok2.update(transform=[0.,0.,0.],start_pose=[.08,0.,0.])
        node.state.jobs['local']=copy.deepcopy(tok2);node.job=tok2;node.transform=[.02,0.,0.]
        node.future=Future();node.future.set_result(dict(ok=True,trajectory=[[.08,0.,0.],[.2,0.,0.]],controls=accel,coverage_sufficient=False))
        with patch.object(node,'now',return_value=now+.10):node.collect(now+.10)
        self.assertEqual(node.control_proposal['id'],prev_id)
        # 3) Single-frame Optimizer fail to compute path holds zero and requests global replan (not blocked).
        tok3=node.state.begin('local',now+.12);tok3.update(transform=[.02,0.,0.],start_pose=[.08,0.,0.])
        node.state.jobs['local']=copy.deepcopy(tok3);node.job=tok3
        node.future=Future();node.future.set_result(dict(ok=False,reason='Optimizer fail to compute path'))
        with patch.object(node,'now',return_value=now+.16):node.collect(now+.16)
        self.assertIsNone(node.control_proposal)
        self.assertEqual(node.state.result['state'],'preview_stale')
        self.assertTrue(node.need_global)
        # 4) Persistent optimizer failure >= 2.5 s escalates to preview_blocked.
        node.state.observe(now+2.8,now+2.8,now+2.8,True)
        tok4=node.state.begin('local',now+2.8);tok4.update(transform=[.02,0.,0.],start_pose=[.08,0.,0.])
        node.state.jobs['local']=copy.deepcopy(tok4);node.job=tok4
        node.future=Future();node.future.set_result(dict(ok=False,reason='Optimizer fail to compute path'))
        with patch.object(node,'now',return_value=now+2.85):node.collect(now+2.85)
        self.assertEqual(node.state.result['state'],'preview_blocked')

    def test_mid_mission_global_replan_holds_zero_retries_and_logs_diagnostics(self):
        from concurrent.futures import Future
        import copy
        node=self.setup_node(True);node.preparation=None;node.primitive=None;self.feed()
        now=node.now();node.state.observe(now,now,now,True)
        static_grid=dict(width=200,height=200,resolution=.05,origin=[-5.,-5.,0.],cells=bytes(40000))
        live_cells=bytearray(static_grid['cells']);live_cells[100*200+120]=100  # x=+1.0 m dynamic cell
        merged_grid=dict(static_grid,cells=bytes(live_cells))
        node.grid=static_grid;node.job_grids=dict(collision=merged_grid,coverage=merged_grid)
        node.path=[[0.,0.,0.],[1.,0.,0.]];node.prior_pose=dict(position=[0.,0.,0.],yaw=0.)
        node.control_proposal=dict(id='active',at=now,input_stamp=now,epoch=node.state.epoch,control=[.2,0.])
        diag_goal=dict(stage='goal',kind='occupied',pose=[1.,0.,0.],polygon=[[1.,0.]],resolution=.05,
                       cells=[dict(index=[120,100],center=[1.025,0.025],value=100)],cell_count=1,truncated=False)
        # 1) Transient mid-mission non-start global failure holds zero (preview_stale) and retries in 0.4 s.
        tok1=node.state.begin('global',now);node.state.jobs['global']=copy.deepcopy(tok1);node.job=tok1
        node.future=Future();node.future.set_result(dict(ok=False,reason='collision_or_unknown',diagnostic=diag_goal))
        with patch.object(node,'now',return_value=now+.05):node.collect(now+.05)
        self.assertIsNone(node.control_proposal)
        self.assertEqual(node.state.result['state'],'preview_stale')
        self.assertAlmostEqual(node.next_global_retry,now+.45,places=4)
        self.assertIsNotNone(node.global_replan_fail_since)
        # Intervening local completion must NOT reset the global replan timer.
        node.local_opt_fail_since=None
        self.assertIsNotNone(node.global_replan_fail_since)
        # 2) Persistent >= 2.5 s global replan failure escalates to no_route with diagnostic summary tag.
        node.state.observe(now+2.7,now+2.7,now+2.7,True)
        tok2=node.state.begin('global',now+2.7);node.state.jobs['global']=copy.deepcopy(tok2);node.job=tok2
        node.future=Future();node.future.set_result(dict(ok=False,reason='collision_or_unknown',diagnostic=diag_goal))
        with patch.object(node,'now',return_value=now+2.75):node.collect(now+2.75)
        self.assertEqual(node.state.result['state'],'no_route')
        self.assertIsNone(node.global_replan_fail_since)
        self.assertIn('global/goal',node.state.reason)
        self.assertIn('动态点',node.state.reason)
        # 3) Start-stage global collision still escalates immediately to no_route even with fresh timer.
        node.global_replan_fail_since=None
        diag_start=dict(diag_goal,stage='start',pose=[0.,0.,0.],cells=[dict(index=[101,100],center=[.075,.025],value=100)])
        tok3=node.state.begin('global',now+2.8);node.state.jobs['global']=copy.deepcopy(tok3);node.job=tok3
        node.future=Future();node.future.set_result(dict(ok=False,reason='collision_or_unknown',diagnostic=diag_start))
        with patch.object(node,'now',return_value=now+2.85):node.collect(now+2.85)
        self.assertEqual(node.state.result['state'],'no_route')
        self.assertIn('global/start',node.state.reason)

    def test_direct_obstacle_grid_projects_exact_005m_cells_without_rotated_bloat(self):
        import math
        from walker_navigation.geometry import check_sweep
        from walker_navigation.live_observation import DirectObstacleGrid, rotation
        node=self.setup_node(True);node.preparation=None;node.primitive=None
        prof=node.profile
        grid=dict(width=200,height=200,resolution=.05,origin=[-5.,-5.,0.],cells=bytes(40000))
        dog=DirectObstacleGrid(prof,grid)
        # Map-to-odom transform rotated by -104 deg (matching real localization session).
        yaw=-1.813
        transform=dict(position=[.323,-.663,0.],rotation=[0.,0.,math.sin(yaw/2),math.cos(yaw/2)])
        R=rotation(transform['rotation'])
        # Real point 0.455 m from goal (outside 0.75 m circle's 0.40 m swept radius -> must NOT bloat into goal).
        goal=[-4.118,-.011,0.]
        pt_prior=[-4.354,-.400,prof['ground']['local_z']+.90]
        # Invert transform to get walker_map coordinates.
        pt_local=((pt_prior[0]-transform['position'][0])*R[0,0]+(pt_prior[1]-transform['position'][1])*R[1,0],
                  (pt_prior[0]-transform['position'][0])*R[0,1]+(pt_prior[1]-transform['position'][1])*R[1,1],
                  pt_prior[2])
        base=dict(position=[0.,0.,prof['ground']['local_z']],rotation=[0.,0.,0.,1.])
        prior=dict(position=[-2.0,-.2,0.],rotation=[0.,0.,0.,1.])
        dog.update([pt_local],base,transform,prior,10.0)
        merged=dog.overlay_global(grid,10.1)
        # Exactly 1 cell marked (no 3x3 rotated-box smear).
        self.assertEqual(merged['live_cells'].count(100),1)
        # Verify point at 0.455 m stays outside goal's 0.40 m swept radius (when using 0.75 m profile or narrower).
        # Also verify point inside footprint IS caught, and expires after 1.0 s.
        pt_near_prior=[-4.118,-.011,prof['ground']['local_z']+.90]
        pt_near_local=((pt_near_prior[0]-transform['position'][0])*R[0,0]+(pt_near_prior[1]-transform['position'][1])*R[1,0],
                       (pt_near_prior[0]-transform['position'][0])*R[0,1]+(pt_near_prior[1]-transform['position'][1])*R[1,1],
                       pt_near_prior[2])
        dog.update([pt_near_local],base,transform,prior,10.2)
        self.assertFalse(check_sweep([goal],dog.overlay_global(grid,10.5),prof)['valid'])
        self.assertTrue(check_sweep([goal],dog.overlay_global(grid,11.3),prof)['valid'])


if __name__=='__main__':unittest.main()
