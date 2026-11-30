import importlib.util
import pathlib
import subprocess
import tempfile
import unittest
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]

class LifecycleTests(unittest.TestCase):
    def test_restart_estimator_resets_mapping_but_idempotent_start_preserves_it(self):
        spec=importlib.util.spec_from_file_location('lifecycle',ROOT/'scripts/lifecycle.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        self.assertTrue(hasattr(module,'start_stack'),'coordinated startup missing')
        with tempfile.TemporaryDirectory(dir=ROOT/'.runtime') as d:
            m=module.Manager(pathlib.Path(d),pathlib.Path(d)/'logs')
            cmd=['/bin/sleep','30']
            try:
                module.start_stack(m,cmd,cmd)
                first=m.owned('mapping')['pid']
                module.start_stack(m,cmd,cmd)
                self.assertEqual(m.owned('mapping')['pid'],first)
                m.stop('fastlio')
                module.start_stack(m,cmd,cmd)
                self.assertNotEqual(m.owned('mapping')['pid'],first,'new estimator must not mix with old map')
            finally:m.stop('fastlio');m.stop('mapping')

    def test_runtime_log_is_bounded(self):
        spec=importlib.util.spec_from_file_location('lifecycle',ROOT/'scripts/lifecycle.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory(dir=ROOT/'.runtime') as d:
            m=module.Manager(pathlib.Path(d))
            m.start('log_test',['/usr/bin/python3','-c',"import sys,time;sys.stdout.buffer.write(b'x'*14000000);sys.stdout.flush();time.sleep(3)"])
            try:
                time.sleep(1)
                files=list((ROOT/'logs').glob('log_test.log*'))
                self.assertTrue(files)
                self.assertTrue(all(p.stat().st_size<=4*1024*1024 for p in files),'each log must rotate before 4MiB')
                self.assertLessEqual(len(files),3)
            finally:m.stop('log_test')

    def test_owned_start_idempotent_stop_and_foreign_pid_protection(self):
        spec = importlib.util.spec_from_file_location('lifecycle', ROOT / 'scripts/lifecycle.py')
        self.assertIsNotNone(spec)
        self.assertTrue(pathlib.Path(spec.origin).exists(), 'lifecycle not implemented')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory(dir=ROOT / '.runtime') as d:
            manager = module.Manager(pathlib.Path(d))
            pid = manager.start('test', ['/bin/sleep', '30'])
            try:
                self.assertEqual(manager.start('test', ['/bin/sleep', '30']), pid)
                self.assertTrue(manager.running('test'))
                manager.stop('test')
                self.assertFalse(manager.running('test'))
                foreign = subprocess.Popen(['/bin/sleep', '30'])
                try:
                    manager.write_record('foreign', {'pid': foreign.pid, 'start': module.start_time(foreign.pid), 'token': 'wrong'})
                    manager.stop('foreign')
                    self.assertIsNone(foreign.poll(), 'must not signal an unowned process')
                finally:
                    foreign.terminate(); foreign.wait()
            finally:
                manager.stop('test')


    def test_filter_loss_resets_owned_estimator_and_map_but_healthy_start_is_idempotent(self):
        import inspect
        spec=importlib.util.spec_from_file_location('lifecycle',ROOT/'scripts/lifecycle.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        self.assertIn('filter_command',inspect.signature(module.start_stack).parameters,'filter lifecycle is not coordinated')
        with tempfile.TemporaryDirectory(dir=ROOT/'.runtime') as d:
            m=module.Manager(pathlib.Path(d),pathlib.Path(d)/'logs');cmd=['/bin/sleep','30']
            try:
                module.start_stack(m,cmd,cmd,filter_command=cmd)
                first={key:m.owned(key)['pid'] for key in ('filter','mapping','fastlio')}
                module.start_stack(m,cmd,cmd,filter_command=cmd)
                self.assertEqual(first,{key:m.owned(key)['pid'] for key in first})
                m.stop('filter')
                module.start_stack(m,cmd,cmd,filter_command=cmd)
                for key in first:self.assertNotEqual(m.owned(key)['pid'],first[key],key+' must reset after filter loss')
            finally:
                for key in ('fastlio','mapping','filter'):m.stop(key)

    def test_failed_estimator_start_rolls_back_owned_filter_and_mapping(self):
        import inspect
        spec=importlib.util.spec_from_file_location('lifecycle',ROOT/'scripts/lifecycle.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        self.assertIn('filter_command',inspect.signature(module.start_stack).parameters,'filter lifecycle is not coordinated')
        with tempfile.TemporaryDirectory(dir=ROOT/'.runtime') as d:
            m=module.Manager(pathlib.Path(d),pathlib.Path(d)/'logs');cmd=['/bin/sleep','30']
            try:
                with self.assertRaises(RuntimeError):module.start_stack(m,cmd,['/bin/false'],filter_command=cmd)
                for key in ('fastlio','mapping','filter'):self.assertFalse(m.running(key))
            finally:
                for key in ('fastlio','mapping','filter'):m.stop(key)


    def test_cli_cannot_replace_filter_under_live_estimator_then_preserve_old_map(self):
        import shutil,sys
        from unittest.mock import patch
        spec=importlib.util.spec_from_file_location('lifecycle',ROOT/'scripts/lifecycle.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory(dir=ROOT/'.runtime') as d:
            test_root=pathlib.Path(d);(test_root/'scripts').mkdir()
            shutil.copyfile(ROOT/'scripts/supervise.py',test_root/'scripts/supervise.py')
            (test_root/'scripts/run_filter.sh').write_text('#!/usr/bin/env bash\nexec /bin/sleep 30\n')
            m=module.Manager(test_root/'.runtime',test_root/'logs');cmd=['/bin/sleep','30']
            # Only filesystem roots/CLI argv are substituted; actual Manager and
            # supervised process lifecycles execute, never the live robot stack.
            with patch.object(module,'ROOT',test_root),patch.object(module,'Manager',return_value=m),patch.object(sys,'argv',['lifecycle.py','start','filter']):
                try:
                    module.main();self.assertTrue(m.running('filter'));m.stop('filter')
                    module.start_stack(m,cmd,cmd,filter_command=cmd)
                    first={key:m.owned(key)['pid'] for key in ('mapping','fastlio')}
                    m.stop('filter')
                    with self.assertRaisesRegex(RuntimeError,'coordinated'):
                        module.main()
                    self.assertFalse(m.running('filter'),'no replacement may feed the old estimator')
                    module.start_stack(m,cmd,cmd,filter_command=cmd)
                    for key in first:self.assertNotEqual(first[key],m.owned(key)['pid'])
                finally:
                    for key in ('fastlio','mapping','filter'):m.stop(key)

if __name__ == '__main__':
    unittest.main()
