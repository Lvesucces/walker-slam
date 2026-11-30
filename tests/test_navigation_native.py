"""Synthetic Nav2 protocol checks in an isolated ROS domain; no hardware topics."""
import base64
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import selectors
import shutil
import subprocess
import tempfile
import time
import unittest
import uuid

ROOT=Path('/mnt/walker-slam')
BINARY=Path(os.environ.get('WALKER_NAV_TEST_INSTALL',str(ROOT/'install')))/'walker_navigation/lib/walker_navigation/nav2_preview'


@unittest.skipUnless(platform.system()=='Linux' and ROOT.exists(),'native ROS checks run on Jetson')
class NativeNavigationTest(unittest.TestCase):
    def setUp(self):
        self.assertTrue(BINARY.is_file(),'isolated Nav2 computation host has not been built')
        self.tmp=tempfile.TemporaryDirectory(dir=ROOT/'.runtime');self.addCleanup(self.tmp.cleanup)
        self.log=open(Path(self.tmp.name)/'worker.log','w+');self.addCleanup(self.log.close)
        env=dict(os.environ,ROS_DOMAIN_ID='91',ROS_LOCALHOST_ONLY='1',RCL_LOGGING_USE_STDOUT='0')
        env.pop('FASTRTPS_DEFAULT_PROFILES_FILE',None)
        self.worker=subprocess.Popen([str(BINARY),'--ros-args','--log-level','error'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,env=env,text=True,bufsize=1)
        self.addCleanup(self.close_worker)
        source=ROOT/'deps/navigation/root/opt/ros/humble/share/nav2_smac_planner/sample_primitives/5cm_resolution/0.5m_turning_radius/ackermann/output.json'
        self.key=hashlib.sha256(b'synthetic-nav2-native-test-primitives').hexdigest()
        dest=ROOT/'data/navigation_primitives';dest.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(source,dest/(self.key+'.json'))

    def close_worker(self):
        if self.worker.poll() is None:
            self.worker.stdin.close()
            try:self.worker.wait(timeout=5)
            except subprocess.TimeoutExpired:self.worker.terminate();self.worker.wait(timeout=5)
        self.worker.stdout.close()

    def job(self,kind='plan'):
        return dict(id=str(uuid.uuid4()),kind=kind,primitive_key=self.key,
            footprint=[[.325,.335],[-.68,0],[.325,-.335]],
            motion=dict(min_turning_radius=.5,max_speed=.3,max_yaw_rate=.5,max_acceleration=.2,max_yaw_acceleration=.5,goal_position_tolerance=.1,goal_yaw_tolerance=.1),
            grid=dict(width=200,height=200,resolution=.05,origin=[-5.,-5.],cells_b64=base64.b64encode(bytes(40000)).decode()),
            start=[0.,0.,0.],goal=[2.,0.,0.],velocity=[0.,0.],path=[[i*.1,0.,0.] for i in range(21)])

    def ask(self,job):
        self.worker.stdin.write(json.dumps(job,separators=(',',':'))+'\n');self.worker.stdin.flush()
        selector=selectors.DefaultSelector();selector.register(self.worker.stdout,selectors.EVENT_READ)
        self.addCleanup(selector.close);deadline=time.monotonic()+25
        while time.monotonic()<deadline:
            if not selector.select(.2):continue
            line=self.worker.stdout.readline()
            if not line:
                self.log.flush();self.log.seek(0);self.fail('worker exited: '+self.log.read()[-3000:])
            if line.startswith('WALKER_NAV2_JSON='):
                result=json.loads(line.split('=',1)[1]);self.assertEqual(result['id'],job['id']);self.assertFalse(result['execution_available']);return result
        self.fail('native computation timed out')

    def test_heading_aware_forward_route(self):
        for target in ([2.,0.,0.],[2.,2.,math.pi/2]):
            j=self.job();j['goal']=target;result=self.ask(j)
            self.assertTrue(result['ok'],result);self.assertGreater(len(result['path']),2)
            last=result['path'][-1];self.assertLess(math.hypot(last[0]-target[0],last[1]-target[1]),.1)
            self.assertLess(abs(math.atan2(math.sin(last[2]-target[2]),math.cos(last[2]-target[2]))),.1)

    def test_route_starts_at_measured_position_not_grid_cell_center(self):
        j=self.job();j['start']=[.011,-.013,0.]
        result=self.ask(j);self.assertTrue(result['ok'],result.get('reason'))
        self.assertLess(math.dist(result['path'][0][:2],j['start'][:2]),1e-8)

    def test_clear_direct_route_preserves_subcell_position_and_heading(self):
        j=self.job();j['start']=[.011,-.013,-2.573];j['goal']=[-1.91,-1.18,-2.587]
        result=self.ask(j);self.assertTrue(result['ok'],result.get('reason'))
        self.assertLess(math.dist(result['path'][0],j['start']),1e-6)
        self.assertLess(math.dist(result['path'][-1],j['goal']),1e-6)

    def test_wall_and_obstacle_inside_filled_footprint_are_rejected(self):
        j=self.job();cells=bytearray(40000)
        for y in range(200):cells[y*200+120]=100
        j['grid']['cells_b64']=base64.b64encode(cells).decode()
        self.assertFalse(self.ask(j)['ok'])
        j=self.job('local');cells=bytearray(40000);cells[100*200+102]=100
        j['grid']['cells_b64']=base64.b64encode(cells).decode()
        self.assertFalse(self.ask(j)['ok'])

    def test_searched_detour_preserves_continuous_heading_and_measured_start(self):
        import sys
        sys.path.insert(0,str(ROOT/'scripts'))
        from prepare_navigation_primitives import prepare
        from walker_navigation.geometry import validate_profile,footprint,motion_valid,check_sweep
        p=validate_profile(json.loads((ROOT/'config/navigation.json').read_text()))['config']
        j=self.job();j.update(primitive_key=prepare(p,.05,ROOT),footprint=footprint(p,.025),motion=p['motion'])
        j['start']=[.011,-.013,-2.923];x,y,a=j['start'];c,s=math.cos(a),math.sin(a)
        j['goal']=[x+4.5*c,y+4.5*s,a];cells=bytearray(40000)
        # An oblique start and a side-offset stool force a searched detour.
        # The analytic search tail has continuous poses between heading bins.
        for row in range(200):
            for col in range(200):
                dx=-5+(col+.5)*.05-x;dy=-5+(row+.5)*.05-y
                forward,left=dx*c+dy*s,-dx*s+dy*c
                if 1.85<forward<2.55 and .25<left<.95:cells[row*200+col]=100
        j['grid']['cells_b64']=base64.b64encode(cells).decode()
        result=self.ask(j);self.assertTrue(result['ok'],result.get('reason'))
        self.assertFalse(result['exact_connector'])
        self.assertTrue(motion_valid(result['path'],p),'searched route violates the declared turning radius')
        self.assertLess(math.dist(result['path'][0],j['start']),1e-6)
        self.assertTrue(check_sweep(result['path'],dict(j['grid'],cells=bytes(cells)),p)['valid'])

    def test_searched_chicane_detour_stitches_continuous_dubins_path(self):
        import sys
        sys.path.insert(0,str(ROOT/'scripts'))
        from prepare_navigation_primitives import prepare
        from walker_navigation.geometry import validate_profile,footprint,motion_valid,check_sweep
        p=validate_profile(json.loads((ROOT/'config/navigation.json').read_text()))['config']
        j=self.job();j.update(primitive_key=prepare(p,.05,ROOT),footprint=footprint(p,.025),motion=p['motion'])
        j['start']=[-2.4,0.4,0.];j['goal']=[2.2,-0.1,0.];cells=bytearray(40000)
        # Two staggered obstacles force an S-curve chicane where a single direct Dubins tail cannot clear both.
        for row in range(200):
            for col in range(200):
                wx=-5+(col+.5)*.05;wy=-5+(row+.5)*.05
                if (-1.0<wx<-.6 and .15<wy<1.3) or (.6<wx<1.0 and -1.2<wy<.05):cells[row*200+col]=100
        j['grid']['cells_b64']=base64.b64encode(cells).decode()
        result=self.ask(j);self.assertTrue(result['ok'],result.get('reason'))
        self.assertFalse(result['exact_connector'])
        self.assertTrue(motion_valid(result['path'],p),'chicane route violates forward-arc turning radius')
        self.assertLess(math.dist(result['path'][0],j['start']),1e-6)
        self.assertTrue(check_sweep(result['path'],dict(j['grid'],cells=bytes(cells)),p)['valid'])

    def test_mppi_prediction_respects_hard_motion_limits(self):
        result=self.ask(self.job('local'));self.assertTrue(result['ok'],result)
        self.assertGreater(len(result['trajectory']),2)
        self.assertGreater(result['trajectory'][-1][0],.001)
        previous=(0.,0.)
        for v,w in result['controls']:
            self.assertGreaterEqual(v,-1e-6);self.assertLessEqual(v,.300001)
            self.assertLessEqual(abs(w),min(.5,v/.5)+1e-6)
            self.assertLessEqual(abs(v-previous[0]),.020001)
            self.assertLessEqual(abs(w-previous[1]),.050001)
            previous=(v,w)

    def test_rejected_start_reports_exact_cell_and_stage(self):
        j=self.job('local');cells=bytearray(40000);cells[100*200+102]=100
        j['grid']['cells_b64']=base64.b64encode(cells).decode()
        result=self.ask(j);self.assertFalse(result['ok']);self.assertIn('diagnostic',result)
        d=result['diagnostic'];self.assertEqual(d['stage'],'start');self.assertEqual(d['kind'],'occupied')
        self.assertEqual(d['cells'][0]['index'],[102,100]);self.assertEqual(d['cells'][0]['value'],100)
        self.assertAlmostEqual(d['cells'][0]['center'][0],.125)
        self.assertAlmostEqual(d['cells'][0]['center'][1],.025)

    def test_forecast_matches_independent_kinematic_integration(self):
        j=self.job('local');j['velocity']=[.2,.2]
        result=self.ask(j);self.assertTrue(result['ok'],result.get('reason'))
        x,y,yaw=j['start']
        for (v,w),state in zip(result['controls'],result['trajectory'][1:]):
            x+=v*.1*math.cos(yaw+w*.05);y+=v*.1*math.sin(yaw+w*.05);yaw+=w*.1
            self.assertLess(math.dist([x,y,yaw],state),1e-5)

    def test_local_forecast_anchors_at_goal_in_front_of_wall(self):
        import sys
        sys.path.insert(0,str(ROOT/'scripts'))
        from prepare_navigation_primitives import prepare
        from walker_navigation.geometry import validate_profile,footprint,check_sweep
        p=validate_profile(json.loads((ROOT/'config/navigation.json').read_text()))['config']
        j=self.job('local');j.update(primitive_key=prepare(p,.05,ROOT),footprint=footprint(p,.025),motion=p['motion'])
        # Robot is 0.50 m from goal at full cruise speed; a solid wall sits 0.45 m behind goal
        # (clear at the goal itself, but any coast past the goal would hit it).
        j['start']=[0.,0.,0.];j['goal']=[.50,0.,0.];j['velocity']=[.24,0.]
        j['path']=[[i*.05,0.,0.] for i in range(11)]
        cells=bytearray(40000)
        for row in range(200):
            for col in range(200):
                wx=-5+(col+.5)*.05
                if wx>.95:cells[row*200+col]=100
        j['grid']['cells_b64']=base64.b64encode(cells).decode()
        result=self.ask(j);self.assertTrue(result['ok'],result.get('reason'))
        self.assertEqual(len(result['trajectory']),len(result['controls'])+1)
        end=result['trajectory'][-1]
        self.assertLessEqual(math.hypot(end[0]-.50,end[1]),p['motion']['goal_position_tolerance']+1e-6)
        self.assertTrue(check_sweep(result['trajectory'],dict(j['grid'],cells=bytes(cells)),p)['valid'])

    def test_no_command_publishers_and_no_hardware_subscribers(self):
        result=self.ask(self.job());self.assertTrue(result['ok'],result)
        self.assertTrue(result['publisher_topics'])
        self.assertFalse(any('cmd_vel' in topic or 'command' in topic or 'livox' in topic for topic in result['publisher_topics']))
        self.assertFalse(any('livox' in topic for topic in result['subscriber_topics']))

    def test_provisional_trapezoid_approaches_free_route_near_side_obstacle(self):
        import sys
        sys.path.insert(0,str(ROOT/'scripts'))
        from prepare_navigation_primitives import prepare
        from walker_navigation.geometry import validate_profile,footprint
        p=validate_profile(json.loads((ROOT/'config/navigation.json').read_text()))['config']
        j=self.job('local');j.update(primitive_key=prepare(p,.05,ROOT),footprint=footprint(p,.025),motion=p['motion'])
        cells=bytearray(40000)
        # Outside the expanded rig and its forward sweep, but close enough to
        # exercise inflation + footprint scoring rather than an empty map.
        for y in range(117,123):
            for x in range(105,115):cells[y*200+x]=100
        j['grid']['cells_b64']=base64.b64encode(cells).decode()
        result=self.ask(j);self.assertTrue(result['ok'],{k:v for k,v in result.items() if k!='diagnostic'})
        self.assertGreater(result['trajectory'][-1][0],.04)

    def test_obstacle_on_reference_requests_early_replan_before_short_forecast_collides(self):
        j=self.job('local');cells=bytearray(40000)
        # Beyond the 6 s forecast (<=1.8 m travel + 0.325 m front),
        # but on the longer reference. It should trigger early replanning.
        j['path']=[[i*.1,0.,0.] for i in range(31)];j['goal']=[3.,0.,0.]
        cells[100*200+144]=100;j['grid']['cells_b64']=base64.b64encode(cells).decode()
        result=self.ask(j);self.assertTrue(result['ok'],result.get('reason'))
        self.assertTrue(result.get('reference_blocked'),result.get('reason'))


if __name__=='__main__':unittest.main()
