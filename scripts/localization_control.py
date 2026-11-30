#!/usr/bin/env python3
"""Mode-aware lifecycle for the independent project. No sensor/robot control."""
import fcntl
import json
from pathlib import Path
import subprocess
import sys
import time
import uuid
from localization_maps import catalog,validate_map

ROOT=Path('/mnt/walker-slam')
NAMES=('bridge','filter','fastlio','mapping','localization','navigation')


def session(root):
    try:return json.loads((root/'.runtime/localization-session.json').read_text())
    except FileNotFoundError:return None


def atomic(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(data));temp.replace(path)


def status(root,manager):
    flags={n:manager.running(n) for n in NAMES};s=session(root)
    mode='mapping' if flags['mapping'] else 'localization' if flags['localization'] or (s and any(flags[n] for n in ('filter','fastlio'))) else 'partial' if flags['filter'] or flags['fastlio'] else 'stopped'
    loc=None
    if mode=='localization':
        loc=dict(state='waiting',valid=False,map_id=(s or {}).get('map_id'),session_id=(s or {}).get('session_id'))
        try:
            reading=json.loads((root/'.runtime/localization-status.json').read_text())
            if reading.get('session_id')==loc['session_id']:
                loc.update(reading)
                loc['status_age']=max(0,time.time()-reading['updated_at'])
                if not flags['localization'] or loc['status_age']>3:
                    loc.update(valid=False,state='lost',reason='定位进程或状态数据中断')
        except (ValueError,KeyError,OSError):pass
    return dict(processes=flags,mode=mode,localization=loc,maps=catalog(root))


def guard_mapping(root,manager):
    if manager.running('localization') or (session(root) and any(manager.running(n) for n in ('filter','fastlio'))):
        raise ValueError('定位模式仍运行；请先停止定位，再开始建图。')


def control(action,parameters,root=ROOT,manager=None,preflight=None):
    root=Path(root)
    if manager is None:
        from lifecycle import Manager
        manager=Manager()
    if preflight is None:
        def preflight():subprocess.run([sys.executable,str(root/'scripts/preflight.py')],check=True,cwd=root,timeout=30)
    runtime=root/'.runtime';runtime.mkdir(parents=True,exist_ok=True)
    with (runtime/'lifecycle.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        flags={n:manager.running(n) for n in NAMES}
        if action in ('mapping_start','mapping_reset'):
            if parameters:raise ValueError('Unexpected parameters')
            guard_mapping(root,manager)
            preflight()
            if manager.running('navigation'):
                from navigation_runtime import invalidate
                invalidate(root,manager)
            # Mode check, teardown and startup share this lock with localize_start.
            if action=='mapping_reset':
                for name in ('fastlio','mapping','filter'):manager.stop(name)
            from lifecycle import start_stack
            def command(name):return ['/bin/bash',str(root/'scripts'/('run_'+name+'.sh'))]
            try:
                manager.start('bridge',command('bridge'))
                start_stack(manager,command('mapping'),command('fastlio'),command('filter'))
            except Exception:
                if not flags['bridge']:manager.stop('bridge')
                raise
            return dict(ok=True,message='建图进程已启动。')
        if action=='stop_all':
            if parameters:raise ValueError('Unexpected parameters')
            if manager.running('navigation'):
                from navigation_runtime import invalidate
                invalidate(root,manager)
            for name in ('localization','fastlio','mapping','filter','bridge'):manager.stop(name)
            (runtime/'localization-session.json').unlink(missing_ok=True)
            return dict(ok=True,message='本项目进程已停止，已有地图保留。')
        if action=='localize_start':
            if set(parameters)!={'map_id','map_fingerprint'}:raise ValueError('Invalid localization parameters')
            entry=validate_map(root,parameters['map_id'],parameters['map_fingerprint'])
            if any(flags[n] for n in ('mapping','filter','fastlio','localization')):raise ValueError('请先结束当前建图或定位；本次操作没有停止它们。')
            preflight()
            meta=dict(parameters,session_id=str(uuid.uuid4()),started_at=time.time(),started=[])
            atomic(runtime/'localization-session.json',meta)
            try:
                for name in ('bridge','filter','fastlio','localization'):
                    if not flags[name]:
                        cmd=['/bin/bash',str(root/'scripts'/('run_'+name+'.sh'))]
                        if name=='localization':cmd += [entry['id'],entry['fingerprint'],meta['session_id']]
                        # Record attempted launch so an exception after spawning is also rolled back.
                        meta['started'].append(name);atomic(runtime/'localization-session.json',meta)
                        manager.start(name,cmd)
            except Exception:
                for name in reversed(meta['started']):manager.stop(name)
                (runtime/'localization-session.json').unlink(missing_ok=True)
                raise
            return dict(ok=True,message='定位进程已启动，正在等待点云并自动搜索位置和朝向。',map_id=entry['id'])
        if parameters:raise ValueError('Unexpected parameters')
        s=session(root)
        if action=='localize_stop':
            if flags['mapping']:raise ValueError('当前是建图模式，请使用建图结束操作。')
            if not s and any(flags.values()):raise ValueError('无法确认定位会话所有权，请核对状态。')
            if manager.running('navigation'):
                from navigation_runtime import invalidate
                invalidate(root,manager)
            for name in ('localization','fastlio','filter','bridge'):
                if s and name in s.get('started',[]):manager.stop(name)
            if any(manager.running(n) for n in ('localization','fastlio','filter')):raise RuntimeError('定位进程未完全停止')
            (runtime/'localization-session.json').unlink(missing_ok=True)
            return dict(ok=True,message='定位已停止，原地图保留。')
        if action=='localize_reset':
            if not s or not all(flags[n] for n in ('localization','fastlio','filter')) or flags['mapping']:raise ValueError('没有健康的定位会话')
            if manager.running('navigation'):
                from navigation_runtime import invalidate
                invalidate(root,manager)
            atomic(runtime/'localization-reset.json',dict(session_id=s['session_id'],id=str(uuid.uuid4())))
            return dict(ok=True,message='已请求重新搜索位置和朝向，旧地图不变。')
        raise ValueError('Unknown localization action')


def main():
    from lifecycle import Manager
    manager=Manager();action=sys.argv[1]
    if action=='guard-mapping':guard_mapping(ROOT,manager);return
    if action=='status':print(json.dumps(status(ROOT,manager),ensure_ascii=False));return
    print(json.dumps(control(action,json.loads(sys.argv[2]) if len(sys.argv)>2 else {},manager=manager),ensure_ascii=False))


if __name__=='__main__':main()
