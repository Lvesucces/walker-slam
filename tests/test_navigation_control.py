import base64
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
import uuid

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'));sys.path.insert(0,str(ROOT/'src/walker_navigation'))
from test_localization_control import FakeManager


class Store:
    def read(self,map_id,fingerprint,revision):
        return dict(base_map_id=map_id,base_fingerprint=fingerprint,revision=revision,content_hash='c'*64,
            grid=dict(width=3,height=2,resolution=.05,origin=[0,0,0],cells_b64=base64.b64encode(bytes(6)).decode()))


class NavigationControlTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('navigation_runtime'),'preview lifecycle is absent')
        import navigation_runtime
        self.runtime=navigation_runtime
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.root=Path(self.tmp.name)
        (self.root/'config').mkdir();(self.root/'.runtime').mkdir()
        (self.root/'config/navigation.json').write_text(json.dumps(dict(schema=1,geometry=None,imu_to_base=None,ground=None,motion=None)))
        self.manager=FakeManager(['bridge','filter','fastlio','localization']);self.manager.directory=self.root/'.runtime'
        self.params=dict(map_id='123-456',map_fingerprint='a'*64,revision='base')
        self.loc=dict(map_id='123-456',map_fingerprint='a'*64,session_id=str(uuid.uuid4()),generation=0,valid=True,state='localized',updated_at=time.time())
        self.write_loc()
    def write_loc(self):
        (self.root/'.runtime/localization-session.json').write_text(json.dumps(dict(session_id=self.loc['session_id'],parameters={})))
        (self.root/'.runtime/localization-status.json').write_text(json.dumps(self.loc))
    def call(self,action,p=None,id=None):
        p=p or {}
        if action=='observe':p=dict(session_id=self.loc['session_id'],generation=self.loc['generation'],**p)
        return self.runtime.control(action,id or str(uuid.uuid4()),p,root=self.root,manager=self.manager,store=Store())
    def test_map_mismatch_does_not_launch_or_stop_anything(self):
        self.loc['map_fingerprint']='b'*64;self.write_loc()
        with self.assertRaises(ValueError):self.call('select',self.params)
        self.assertNotIn('navigation',self.manager.names);self.assertEqual(self.manager.stopped,[])
    def test_null_geometry_can_edit_and_set_goal_but_does_not_claim_valid_path(self):
        self.call('select',self.params);self.call('goal',dict(self.params,x=0.,y=0.,yaw=0.))
        result=self.call('start');self.assertEqual(result['status']['state'],'geometry_unconfigured')
        self.assertFalse(result['status']['execution_available']);self.assertFalse(result['status']['path_valid'])
        self.assertIn('navigation',self.manager.names)
        self.call('stop');self.assertEqual(self.manager.names,{'bridge','filter','fastlio','localization'})
        self.assertEqual(self.manager.stopped,['navigation'])
    def test_idempotent_request_query_and_conflicting_reuse(self):
        ident=str(uuid.uuid4());a=self.call('select',self.params,ident);b=self.call('select',self.params,ident)
        self.assertEqual(a,b);self.assertEqual(self.runtime.query(self.root,ident)['result'],a)
        with self.assertRaises(ValueError):self.call('stop',id=ident)
    def test_localization_reset_cancels_preview_before_reset_request(self):
        import localization_control
        self.call('select',self.params)
        localization_control.control('localize_reset',{},self.root,self.manager,lambda:None)
        self.assertEqual(self.manager.stopped,['navigation']);self.assertNotIn('navigation',self.manager.names)
        self.assertTrue((self.root/'.runtime/localization-reset.json').is_file())
    def test_old_session_status_is_never_accepted(self):
        self.call('select',self.params)
        (self.root/'.runtime/navigation-status.json').write_text(json.dumps(dict(state='preview_ready',execution_available=True,path_valid=True,updated_at=time.time(),nav_session_id='old')))
        status=self.call('status')['status'];self.assertFalse(status['path_valid']);self.assertFalse(status['execution_available'])
        self.loc['generation']=1;self.write_loc()
        with self.assertRaises(ValueError):self.call('plan')

    def test_observe_replaces_crashed_preview_with_fresh_paused_goal_free_session(self):
        self.call('select',self.params);self.call('goal',dict(self.params,x=0.,y=0.,yaw=0.));old=self.call('start')['status']
        self.manager.names.remove('navigation')
        new=self.call('observe',self.params)['status']
        self.assertNotEqual(old['nav_session_id'],new['nav_session_id'])
        self.assertEqual(new['desired'],'paused');self.assertIsNone(new['goal']);self.assertIsNone(new['goal_id'])
        self.assertEqual(self.manager.stopped,[])

    def test_observe_attaches_without_changing_running_preview_and_rejects_other_revision(self):
        self.call('select',self.params);self.call('goal',dict(self.params,x=0.,y=0.,yaw=0.));old=self.call('start')['status']
        new=self.call('observe',self.params)['status']
        for key in ('nav_session_id','command_id','goal_id','goal','desired'):self.assertEqual(old[key],new[key])
        with self.assertRaises(ValueError):self.call('observe',dict(self.params,revision=str(uuid.uuid4())))
        self.assertEqual(self.manager.stopped,[])

    def test_stop_suppresses_automatic_observation_across_clients_until_explicit_follow(self):
        self.call('observe',self.params);self.call('stop')
        self.call('observe',self.params);self.call('observe',self.params)
        self.assertNotIn('navigation',self.manager.names)
        self.call('observe',dict(self.params,resume=True))
        self.assertIn('navigation',self.manager.names)
        self.call('stop');self.call('stop');self.call('observe',self.params)
        self.assertNotIn('navigation',self.manager.names)
        self.loc['generation']+=1;self.write_loc();self.call('observe',self.params)
        self.assertIn('navigation',self.manager.names)

    def test_observe_rejects_stale_localization_intent(self):
        p=dict(self.params,session_id=str(uuid.uuid4()),generation=0)
        with self.assertRaisesRegex(ValueError,'定位会话已改变'):
            self.runtime.control('observe',str(uuid.uuid4()),p,root=self.root,manager=self.manager,store=Store())
        self.assertNotIn('navigation',self.manager.names)

    def test_stop_after_localization_recovery_suppresses_current_generation(self):
        self.call('observe',self.params)
        self.loc['generation']+=1;self.write_loc()
        self.call('stop');self.call('observe',self.params)
        self.assertNotIn('navigation',self.manager.names)


if __name__=='__main__':unittest.main()
