import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import sys
import tempfile
import threading
import unittest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))


def fixture(root, name='123-456'):
    p = root / 'data/maps' / name
    p.mkdir(parents=True)
    n = 240
    header = f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n'
    (p/'map.pcd').write_bytes(header.encode()+b''.join(struct.pack('<ffff',i*.01,i*.02,i*.003,1) for i in range(n)))
    for name in ('cloud_map.cdr','grid_map.cdr','map.yaml','map.pgm'):
        (p/name).write_bytes(b'fixture '+name.encode())
    (p/'manifest.json').write_text(json.dumps(dict(frame='walker_map',points=n,stamp_ns=123,
        cloud_cdr_sha256=hashlib.sha256((p/'cloud_map.cdr').read_bytes()).hexdigest(),
        grid_cdr_sha256=hashlib.sha256((p/'grid_map.cdr').read_bytes()).hexdigest())))
    return p


class FakeManager:
    def __init__(self, running=(), fail=None):
        self.names=set(running);self.fail=fail;self.stopped=[]
    def running(self,n):return n in self.names
    def start(self,n,cmd):
        if n==self.fail:raise RuntimeError('launch failed')
        self.names.add(n)
    def stop(self,n):self.names.discard(n);self.stopped.append(n)


class CatalogTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name);self.map=fixture(self.root)
    def module(self):
        self.assertTrue((SCRIPTS/'localization_maps.py').exists(), 'immutable map catalog not implemented')
        import localization_maps
        return localization_maps
    def test_map_fingerprint_detects_changed_content(self):
        m=self.module();entry=m.catalog(self.root)[0]
        self.assertEqual(entry['points'],240)
        self.assertEqual(m.validate_map(self.root,entry['id'],entry['fingerprint'])['id'],'123-456')
        (self.map/'map.pgm').write_bytes(b'changed')
        with self.assertRaises(ValueError):m.validate_map(self.root,entry['id'],entry['fingerprint'])
    def test_reject_traversal_symlink_and_bad_pcd(self):
        m=self.module()
        with self.assertRaises(ValueError):m.validate_map(self.root,'../123-456','0'*64)
        (self.map/'map.pcd').unlink();(self.map/'map.pcd').symlink_to(self.map/'map.pgm')
        self.assertEqual(m.catalog(self.root),[])
        (self.map/'map.pcd').unlink();(self.map/'map.pcd').write_bytes(b'DATA binary\ntrash')
        self.assertEqual(m.catalog(self.root),[])


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name);fixture(self.root)
    def module(self):
        self.assertTrue((SCRIPTS/'localization_control.py').exists(), 'localization lifecycle not implemented')
        import localization_control
        return localization_control
    def params(self):
        import localization_maps
        e=localization_maps.catalog(self.root)[0]
        return dict(map_id=e['id'],map_fingerprint=e['fingerprint'])
    def test_mapping_conflict_does_not_stop_or_launch(self):
        c=self.module();manager=FakeManager(['mapping','fastlio','filter','bridge'])
        with self.assertRaises(ValueError):c.control('localize_start',self.params(),self.root,manager,lambda:None)
        self.assertEqual(manager.names,{'mapping','fastlio','filter','bridge'})
        self.assertEqual(manager.stopped,[])
    def test_failed_start_rolls_back_only_new_processes(self):
        c=self.module();manager=FakeManager(['bridge'],fail='localization')
        with self.assertRaises(RuntimeError):c.control('localize_start',self.params(),self.root,manager,lambda:None)
        self.assertEqual(manager.names,{'bridge'})
        self.assertFalse((self.root/'.runtime/localization-session.json').exists())
    def test_running_localization_rejects_different_map_then_stop_clears_ownership(self):
        c=self.module();manager=FakeManager()
        c.control('localize_start',self.params(),self.root,manager,lambda:None)
        with self.assertRaises(ValueError):c.control('localize_start',self.params(),self.root,manager,lambda:None)
        self.assertEqual(c.status(self.root,manager)['mode'],'localization')
        c.control('localize_stop',{},self.root,manager,lambda:None)
        self.assertEqual(manager.names,set())
        self.assertEqual(c.status(self.root,manager)['mode'],'stopped')
    def test_mapping_stack_refuses_owned_localizer_before_any_mutation(self):
        import lifecycle
        manager=FakeManager(['localization','fastlio','filter'])
        manager.directory=self.root/'.runtime'
        with self.assertRaises(RuntimeError):lifecycle.start_stack(manager,['map'],['lio'],['filter'])
        self.assertEqual(manager.names,{'localization','fastlio','filter'})
        self.assertEqual(manager.stopped,[])
    def test_mapping_reset_holds_mode_lock_until_new_stack_is_ready(self):
        c=self.module();entered=threading.Event();release=threading.Event();loc_done=threading.Event()
        class PausedManager(FakeManager):
            def stop(self,name):
                if name=='fastlio' and not entered.is_set():
                    entered.set();release.wait(3)
                super().stop(name)
        manager=PausedManager();manager.directory=self.root/'.runtime';errors=[];loc_errors=[]
        def reset():
            try:c.control('mapping_reset',{},self.root,manager,lambda:None)
            except Exception as e:errors.append(e)
        params=self.params()
        def localize():
            try:c.control('localize_start',params,self.root,manager,lambda:None)
            except Exception as e:loc_errors.append(e)
            finally:loc_done.set()
        reset_thread=threading.Thread(target=reset);loc_thread=threading.Thread(target=localize)
        reset_thread.start()
        try:
            self.assertTrue(entered.wait(1),'No atomic reset transition: '+str(errors))
            loc_thread.start()
            self.assertFalse(loc_done.wait(.1),'localization entered midway through reset')
        finally:
            release.set();reset_thread.join(3)
            if loc_thread.ident is not None:loc_thread.join(3)
        self.assertEqual(errors,[])
        self.assertEqual(len(loc_errors),1)
        self.assertIsInstance(loc_errors[0],ValueError)
        self.assertEqual(manager.names,{'bridge','filter','mapping','fastlio'})
        self.assertFalse((self.root/'.runtime/localization-session.json').exists())
    def test_both_mapping_transitions_preserve_running_localization(self):
        c=self.module();manager=FakeManager();manager.directory=self.root/'.runtime'
        c.control('localize_start',self.params(),self.root,manager,lambda:None)
        for action in ('mapping_start','mapping_reset'):
            with self.assertRaises(ValueError):c.control(action,{},self.root,manager,lambda:None)
        self.assertEqual(manager.names,{'bridge','filter','fastlio','localization'})
        self.assertEqual(manager.stopped,[])


if __name__=='__main__':unittest.main()
