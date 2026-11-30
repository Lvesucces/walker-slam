"""Idempotent preview-only control, serialized with the existing lifecycle lock."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import time
import uuid
from navigation_maps import NavigationMaps,MapError,canonical,revision_id
from walker_navigation.geometry import validate_profile

ROOT=Path('/mnt/walker-slam')


def read(path,default=None):
    try:return json.loads(path.read_text())
    except (OSError,ValueError):return default


def atomic(path,value):
    path.parent.mkdir(parents=True,exist_ok=True);temp=path.with_suffix('.tmp')
    with temp.open('wb') as stream:stream.write(canonical(value));stream.flush();os.fsync(stream.fileno())
    os.replace(temp,path)
    fd=os.open(path.parent,os.O_RDONLY)
    try:os.fsync(fd)
    finally:os.close(fd)


def query(root,request_id):
    revision_id(request_id,False)
    data=read(Path(root)/'data/navigation_requests'/(request_id+'.json'))
    if not data:return dict(found=False,request_id=request_id)
    return dict(found=data.get('state')=='complete',request_id=request_id,result=data.get('result'),error=data.get('error'),state=data.get('state'))


def localization(root,manager):
    session=read(root/'.runtime/localization-session.json',{})
    reading=read(root/'.runtime/localization-status.json',{})
    if not manager.running('localization') or not reading.get('valid') or reading.get('state')!='localized' or reading.get('session_id')!=session.get('session_id') or not -.1<=time.time()-reading.get('updated_at',0)<=1.5:
        raise ValueError('需要新鲜且稳定的重定位结果；请先在重定位面板完成定位。')
    return reading


def matches_localization(session,loc):
    return all(session.get(k)==loc.get(v) for k,v in (('base_map_id','map_id'),('base_fingerprint','map_fingerprint'),('session_id','session_id'),('generation','generation')))


def status(root,manager):
    session=read(root/'.runtime/navigation-session.json',{})
    profile=validate_profile(read(root/'config/navigation.json',{}))
    baseline=dict(session,state=profile['state'] if profile['missing'] else 'waiting_localization',missing=profile['missing'],profile_hash=profile['hash'],
        path_valid=False,coverage_sufficient=False,local_trajectory_valid=False,execution_available=False,reason='等待预览节点状态',running=manager.running('navigation'))
    if not session:baseline.update(state='idle',reason='选择与当前定位一致的地图并指定目标')
    current=read(root/'.runtime/navigation-status.json',{})
    fields=('nav_session_id','command_id','goal_id','base_map_id','base_fingerprint','nav_revision','profile_hash','session_id','generation')
    valid=bool(session and baseline['running'] and all(current.get(k)==session.get(k) for k in fields) and -.1<=time.time()-current.get('updated_at',0)<=1.)
    if valid:baseline.update(current)
    try:loc=localization(root,manager);loc_valid=matches_localization(session,loc)
    except ValueError:loc_valid=False
    if session and not loc_valid:
        baseline.update(state='waiting_localization',path_valid=False,local_trajectory_valid=False,coverage_sufficient=False,reason='定位失效或会话已改变；重新定位后重新选择地图')
    if session and session.get('profile_hash')!=profile['hash']:
        baseline.update(state='configuration_changed',path_valid=False,local_trajectory_valid=False,coverage_sufficient=False,reason='配置已改变，请停止并重新启动预览')
    baseline['execution_available']=False;baseline['server_time']=time.time()
    return baseline


def invalidate(root,manager,reason='上游定位正在切换'):
    """Caller already holds lifecycle.lock. Never stops any upstream process."""
    root=Path(root)
    (root/'.runtime/navigation-session.json').unlink(missing_ok=True)
    if manager.running('navigation'):manager.stop('navigation')
    atomic(root/'.runtime/navigation-status.json',dict(state='stopped',path_valid=False,local_trajectory_valid=False,coverage_sufficient=False,
        execution_available=False,reason=reason,updated_at=time.time()))


def control(action,request_id,parameters,root=ROOT,manager=None,store=None):
    from navigation_rpc import validate_rpc
    p=validate_rpc(action,request_id,parameters);root=Path(root)
    if manager is None:
        from lifecycle import Manager
        manager=Manager()
    store=store or NavigationMaps(root);runtime=root/'.runtime';runtime.mkdir(parents=True,exist_ok=True)
    if action=='status':return dict(status=status(root,manager))
    if action not in ('select','observe','goal','plan','start','pause','stop'):raise ValueError('Unknown preview action')
    digest=hashlib.sha256(canonical(dict(action=action,parameters=p))).hexdigest()
    journal=root/'data/navigation_requests'/(request_id+'.json')
    with (runtime/'lifecycle.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        previous=read(journal)
        if previous:
            if previous.get('hash')!=digest:raise ValueError('请求 UUID 已用于其他操作')
            if previous.get('state')!='complete':raise MapError('outcome_unknown','上次请求结果尚不明确；请查询状态，勿重发。')
            if previous.get('error'):raise ValueError(previous['error'])
            return previous['result']
        record=dict(hash=digest,action=action,state='pending',created_at=time.time())
        atomic(journal,record)
        try:
            session=read(runtime/'navigation-session.json')
            if action=='stop':
                lifecycle_loc=read(runtime/'localization-session.json',{})
                observed_loc=read(runtime/'localization-status.json',{})
                # Stop applies to the current localization, which may have
                # recovered to a new generation since navigation was bound.
                stopped=(observed_loc if observed_loc.get('session_id')==lifecycle_loc.get('session_id') else lifecycle_loc) if lifecycle_loc.get('session_id') else session or {}
                atomic(runtime/'navigation-observation-stop.json',{k:stopped.get(k) for k in ('session_id','generation')})
                invalidate(root,manager,'用户停止预览')
            elif action=='pause':
                if session:
                    session.update(desired='paused',command_id=request_id);atomic(runtime/'navigation-session.json',session)
            else:
                loc=localization(root,manager)
                if action=='observe' and any(p[k]!=loc.get(k) for k in ('session_id','generation')):raise ValueError('定位会话已改变，请重新读取当前定位地图')
                profile=validate_profile(read(root/'config/navigation.json',{}))
                if action in ('select','observe'):
                    if (p['map_id'],p['map_fingerprint'])!=(loc['map_id'],loc['map_fingerprint']):raise ValueError('导航基图必须与当前重定位地图完全一致')
                    entry=store.read(p['map_id'],p['map_fingerprint'],p['revision'])
                    same=session and matches_localization(session,loc) and session['nav_revision']==p['revision'] and session['profile_hash']==profile['hash']
                    running=manager.running('navigation')
                    if running and not same:raise ValueError('请先停止旧预览，再切换地图、定位会话或配置')
                    suppression=read(runtime/'navigation-observation-stop.json',{})
                    suppressed=action=='observe' and not running and not p.get('resume') and suppression.get('session_id')==loc.get('session_id') and suppression.get('generation') in (None,loc.get('generation'))
                    if suppressed:
                        result=dict(message='已保持停止；点击“使用当前定位地图”可恢复观察。',status=status(root,manager))
                        record.update(state='complete',result=result);atomic(journal,record);return result
                    if not same or (action=='observe' and not running):
                        session=dict(nav_session_id=str(uuid.uuid4()),base_map_id=p['map_id'],base_fingerprint=p['map_fingerprint'],nav_revision=p['revision'],
                            content_hash=entry['content_hash'],profile_hash=profile['hash'],session_id=loc['session_id'],generation=loc['generation'],goal_id=None,goal=None,
                            desired='paused',command_id=request_id,created_at=time.time())
                    atomic(runtime/'navigation-session.json',session)
                    if not running:manager.start('navigation',['/bin/bash',str(root/'scripts/run_navigation.sh'),session['nav_session_id']])
                    if action=='observe' and p.get('resume'):(runtime/'navigation-observation-stop.json').unlink(missing_ok=True)
                else:
                    if not session or not manager.running('navigation') or not matches_localization(session,loc):raise ValueError('预览会话与定位不一致；请停止后重新选择地图')
                    if session['profile_hash']!=profile['hash']:raise ValueError('配置已改变，请停止后重新启动预览')
                    if action=='goal':
                        if (p['map_id'],p['map_fingerprint'],p['revision'])!=(session['base_map_id'],session['base_fingerprint'],session['nav_revision']):raise ValueError('目标绑定的地图版本不一致')
                        entry=store.read(p['map_id'],p['map_fingerprint'],p['revision']);grid=entry['grid'];x,y=p['x'],p['y']
                        if not grid['origin'][0]<=x<grid['origin'][0]+grid['width']*grid['resolution'] or not grid['origin'][1]<=y<grid['origin'][1]+grid['height']*grid['resolution']:raise ValueError('目标位置超出地图')
                        session.update(goal=dict(x=x,y=y,yaw=p['yaw']),goal_id=request_id,desired='paused',command_id=request_id)
                    else:
                        if not session.get('goal_id'):raise ValueError('请先指定目标位置和朝向')
                        session.update(desired='plan' if action=='plan' else 'preview',command_id=request_id)
                    atomic(runtime/'navigation-session.json',session)
            result=dict(message='预览请求已记录；不会发送行走指令。',status=status(root,manager))
            record.update(state='complete',result=result);atomic(journal,record);return result
        except Exception as exc:
            record.update(state='complete',error=str(exc));atomic(journal,record);raise
