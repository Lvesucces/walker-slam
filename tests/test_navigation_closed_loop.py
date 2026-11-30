"""Isolated kinematic simulation; only this test advances a synthetic pose."""
import base64
import json
import math
import platform
import sys
import time
import unittest
import test_navigation_native as native
from test_navigation_core import profile
from walker_navigation.geometry import validate_profile,footprint,check_sweep
from walker_navigation.pipeline import local_reference
from walker_navigation.replanning import ReplanPolicy,arrived
ROOT=native.ROOT


@unittest.skipUnless(platform.system()=='Linux' and ROOT.exists(),'native closed loop runs on Jetson')
class ClosedLoopNavigationTest(unittest.TestCase):
    setUp=native.NativeNavigationTest.setUp
    close_worker=native.NativeNavigationTest.close_worker
    job=native.NativeNavigationTest.job
    ask=native.NativeNavigationTest.ask

    def test_replans_and_follows_around_new_obstacle_to_same_goal(self):
        sys.path.insert(0,str(ROOT/'scripts'))
        from prepare_navigation_primitives import prepare
        p=validate_profile(json.loads((ROOT/'config/navigation.json').read_text()))['config']
        j=self.job();j.update(primitive_key=prepare(p,.05,ROOT),footprint=footprint(p,.025),motion=p['motion'],goal=[4.,0.,0.])
        result=self.ask(j);self.assertTrue(result['ok'],result.get('reason'));path=result['path']
        cells=bytearray(40000)
        for y in range(97,103):
            for x in range(132,138):cells[y*200+x]=100
        j['grid']['cells_b64']=base64.b64encode(cells).decode()
        grid=dict(j['grid'],cells=bytes(cells));pose=[0.,0.,0.];velocity=[0.,0.];policy=ReplanPolicy();replans=0;side=0.;latency=[];failures={};plan_failures={};trace=[];began=time.monotonic()
        for step in range(800):
            j.update(kind='local',start=pose,velocity=velocity,path=local_reference(path,pose,[0.,0.,0.],2.6))
            r=self.ask(j);latency.append(r.get('elapsed_ms',0.))
            blocked=not r['ok'] or r.get('reference_blocked',False) or math.dist(r['trajectory'][0][:2],r['trajectory'][-1][:2])<.02
            if not r['ok']:failures[r.get('reason','unknown')]=failures.get(r.get('reason','unknown'),0)+1
            if policy.update(step*.1,blocked):
                planned=self.ask(dict(j,kind='plan'));replans+=1
                if planned['ok']:path=planned['path']
                else:plan_failures[planned.get('reason','unknown')]=plan_failures.get(planned.get('reason','unknown'),0)+1
            v,w=r['controls'][0] if r['ok'] else (0.,0.)
            next_pose=[pose[0]+v*.1*math.cos(pose[2]+w*.05),pose[1]+v*.1*math.sin(pose[2]+w*.05),pose[2]+w*.1]
            self.assertTrue(check_sweep([pose,next_pose],grid,p)['valid'],'simulated physical footprint collided')
            pose=next_pose;velocity=[v,w];side=max(side,abs(pose[1]))
            trace.append(pose)
            if arrived(pose,j['goal'],p['motion']):break
        evidence=dict(steps=step+1,pose=pose,final_goal=j['goal'],replans=replans,max_lateral_m=side,failures=failures,plan_failures=plan_failures,max_compute_ms=max(latency),mean_compute_ms=sum(latency)/len(latency),wall_s=time.monotonic()-began)
        (ROOT/'.runtime/navigation-local-fix-stage/closed-loop-result.json').write_text(json.dumps(dict(evidence,trace=trace,path=path)))
        self.assertTrue(arrived(pose,[4.,0.,0.],p['motion']),evidence)
        self.assertGreater(side,.5,evidence);self.assertEqual(j['goal'],[4.,0.,0.])


if __name__=='__main__':unittest.main()
