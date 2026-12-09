import os
import subprocess
import sys
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock
import tempfile
import unittest
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/walker_navigation'))
sys.path.insert(0, str(ROOT / 'execution'))
from walker_navigation.native_session import ActionSlot, ActionTimeout, CycleGate, ExecutionLease


class NativeSessionTests(unittest.TestCase):
    def setUp(self):
        self.gate = CycleGate('stack', {'max_speed': .25, 'max_yaw_rate': .25, 'min_turning_radius': 1.})
        self.gate.reset(100_000_000_000)
        self.gate.record_path(100_010_000_000)
        self.cycle = dict(instance_id='stack', sequence=1, stamp_ns=100_100_000_000,
                          input_stamp_ns=100_050_000_000, path_stamp_ns=100_010_000_000,
                          frame_id='walker_map', state='tracking', control=[.15, .03],
                          trajectory=[[0., 0., 0.], [.01, 0., .002]])

    def test_next_step_must_belong_to_current_action_and_previous_plan_can_finish(self):
        self.gate.record_path(100_090_000_000)
        self.assertTrue(self.gate.accept(self.cycle, 100.15))
        self.assertFalse(self.gate.accept(self.cycle, 100.16))
        self.gate.reset(101_000_000_000)
        self.assertFalse(self.gate.accept(dict(self.cycle, sequence=2), 101.1))

    def test_stale_wrong_source_wrong_path_and_impossible_curvature(self):
        for change in [dict(instance_id='other'), dict(input_stamp_ns=98_000_000_000),
                       dict(path_stamp_ns=100_400_000_000), dict(control=[.01, .25]),
                       dict(control=[0., .2]), dict(control=[float('nan'), 0.]),
                       dict(frame_id='wrong')]:
            self.assertFalse(self.gate.accept(dict(self.cycle, **change), 100.15), change)

    def test_diff_drive_accepts_in_place_rotation_and_rejects_reverse(self):
        gate = CycleGate('stack', {'model': 'diff_drive', 'max_speed': .25, 'max_yaw_rate': .35, 'min_turning_radius': .75})
        gate.reset(100_000_000_000)
        gate.record_path(100_010_000_000)
        self.assertTrue(gate.accept(dict(self.cycle, sequence=1, control=[0., .35]), 100.15))
        self.assertTrue(gate.accept(dict(self.cycle, sequence=2, control=[0., -.35]), 100.15))
        self.assertFalse(gate.accept(dict(self.cycle, sequence=3, control=[-.01, 0.]), 100.15))
        self.assertFalse(gate.accept(dict(self.cycle, sequence=4, control=[0., .40]), 100.15))
        from walker_navigation.geometry import motion_valid
        prof = {'motion': {'model': 'diff_drive', 'min_turning_radius': .75}}
        self.assertTrue(motion_valid([[0., 0., 0.], [0., 0., .035], [0., 0., .07]], prof))
        self.assertFalse(motion_valid([[0., 0., 0.], [-.02, 0., 0.]], prof))
        self.assertFalse(motion_valid([[0., 0., 0.], [0., 0., .035]], {'motion': {'model': 'forward_arc', 'min_turning_radius': .75}}))

    def test_motion_worker_supports_in_place_rotation_and_full_stop(self):
        from motion_worker import NavigationVelocityState
        t = [10.0]
        state = NavigationVelocityState(now=lambda: t[0])
        state.ready_for_command = True
        self.assertTrue(state.accept({'action': 'command', 'seq': 1, 'vx': 0.0, 'wz': -0.35, 'deadline': 10.5}))
        t[0] = 10.1
        vx, vy, wz = state.velocity()
        self.assertEqual(vx, 0.0)
        self.assertEqual(vy, 0.0)
        self.assertLess(wz, -0.05)
        self.assertTrue(state.accept({'action': 'command', 'seq': 2, 'vx': 0.0, 'wz': 0.0, 'deadline': 10.5}))
        t[0] = 10.2
        self.assertEqual(state.velocity(), (0.0, 0.0, 0.0))

    def test_waiting_cycle_retires_earlier_velocity(self):
        self.assertFalse(self.gate.accept(dict(self.cycle, sequence=3, state='waiting', control=[0., 0.]), 100.15))
        self.assertFalse(self.gate.accept(dict(self.cycle, sequence=2), 100.16))

    def test_cancel_before_goal_ack_waits_for_terminal_result(self):
        slot = ActionSlot()
        sent, result, cancel = Future(), Future(), Future()
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = result
        handle.cancel_goal_async.return_value = cancel
        client = Mock(); client.send_goal_async.return_value = sent
        slot.start('old', client, object())
        slot.revoke()
        self.assertIsNone(slot.poll())
        with self.assertRaises(RuntimeError):
            slot.start('new', client, object())
        sent.set_result(handle)
        self.assertIsNone(slot.poll())
        handle.cancel_goal_async.assert_called_once()
        self.assertIsNone(slot.poll())
        cancel.set_result(object())
        self.assertIsNone(slot.poll())
        end = SimpleNamespace(status=5)
        result.set_result(end)
        self.assertEqual(slot.poll(), ('old', True, end))
        self.assertIsNone(slot.key)

    def test_lost_goal_ack_and_lost_cancel_result_have_deadlines(self):
        now = [10.]
        slot = ActionSlot(clock=lambda: now[0])
        sent = Future()
        client = Mock(); client.send_goal_async.return_value = sent
        slot.start(('g','preview',None), client, object())
        now[0] += 4.
        with self.assertRaises(ActionTimeout):
            slot.poll()
        slot = ActionSlot(clock=lambda: now[0])
        handle = Mock(accepted=True); handle.get_result_async.return_value = Future()
        handle.cancel_goal_async.return_value = Future()
        sent.set_result(handle)
        slot.start(('g','preview',None),client,object());slot.poll()
        slot.revoke();slot.poll()
        now[0] += 4.
        with self.assertRaises(ActionTimeout):
            slot.poll()

    def test_supervisor_never_sends_preview_or_previous_session_command(self):
        from navigation_execution import IDENTITY, PROFILE, NavigationExecution
        ident = lambda: str(uuid.uuid4())
        sample = {k: ident() for k in IDENTITY}
        sample.update(backend='nav2', execution_id=None, producer_id=ident(), schema=1, state_epoch=1,
                      valid=True, proposal_expired=False, state='preview_ready', pose=[0.,0.,0.],
                      profile_hash=PROFILE, path_length=2., goal=dict(x=2.,y=0.,yaw=0.),
                      control=[.15,0.], sample_id='preview')
        manual=Mock()
        trial=ident()
        manual.snapshot.return_value = dict(can_start=True, active=True, phase='walking',
                                            session_id=trial, control_ready=True)
        lease=Mock()
        supervisor=NavigationExecution(manual,None,now=lambda:10.,autonomous=True,native_lease=lease)
        supervisor.update(sample,10.9)
        params={k:sample[k] for k in ('command_id','goal_id','nav_session_id')}
        params.update(owner_token=ident(),supervised_navigation=True)
        supervisor.call('start',trial,params)
        supervisor.update(sample,10.9)
        supervisor.update(dict(sample,sample_id='late',execution_id=ident()),10.9)
        supervisor.update(dict(sample,sample_id='stationary',execution_id=trial,control=[0.,0.]),10.9)
        manual.navigation_command.assert_not_called()
        supervisor.update(dict(sample,sample_id='new',execution_id=trial),10.9)
        self.assertEqual(manual.navigation_command.call_count,1)
        self.assertGreater(manual.navigation_command.call_args.args[3],0.)
        supervisor.call('stop',ident(),dict(session_id=trial))
        lease.clear.assert_called_once()
        supervisor.update(dict(sample,sample_id='late-after-cancel',execution_id=trial),10.9)
        self.assertEqual(manual.navigation_command.call_count,1)

    def test_new_session_launcher_selects_nav2_and_old_install_can_start(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            for name in ['scripts','config','bin','deps/native-nav2/install']:
                (root/name).mkdir(parents=True)
            for path in ('scripts/navigation_env.sh','scripts/native_nav2_paths.sh','deps/native-nav2/install/local_setup.bash'):
                (root/path).write_text('')
            (root/'config/navigation-backend').write_text('nav2\n')
            python=root/'bin/python3'
            python.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
            python.chmod(0o755)
            env=dict(os.environ,WALKER_NAV_ROOT=str(root),PATH=str(root/'bin')+':'+os.environ['PATH'])
            env.pop('WALKER_NAV_BACKEND',None)
            launch=['bash',str(ROOT/'scripts/run_navigation.sh'),'session']
            native=subprocess.check_output(launch,env=env,text=True).splitlines()
            self.assertEqual(native[-2:],['--backend','nav2'])
            legacy=subprocess.check_output(launch,env=dict(env,WALKER_NAV_BACKEND='legacy'),text=True).splitlines()
            self.assertEqual(legacy[-2:],['--nav-session-id','session'])
            self.assertNotIn('--backend',legacy)

    def test_execution_lease_is_bound_to_command_and_expires(self):
        with tempfile.TemporaryDirectory() as directory:
            lease = ExecutionLease(Path(directory))
            binding = dict(nav_session_id='nav', command_id='command', goal_id='goal')
            lease.renew('trial', binding, 10.)
            self.assertEqual(lease.current(binding, 10.1), 'trial')
            self.assertIsNone(lease.current(dict(binding, command_id='new'), 10.1))
            self.assertIsNone(lease.current(binding, 12.))
            lease.clear()
            self.assertIsNone(lease.current(binding, 10.1))


if __name__ == '__main__':
    unittest.main()
