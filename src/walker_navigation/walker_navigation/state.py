"""Version and time gates for results; prediction never advances physical pose."""
import copy
import time
import uuid
from .geometry import validate_profile,finite

LOCAL_COMPUTE_BUDGET=.3
# Supervised low-speed trials tolerate bounded sensor delivery jitter and
# normal MPPI frame spacing (up to ~214 ms observed while walking). The 1.0 s
# command watchdog auto-zeros if navigation stalls, while obstacles/stops
# preempt immediately.
INPUT_MAX_AGE=1.
CONTROL_TTL=1.


class PreviewState:
    def __init__(self,profile):
        self.profile=validate_profile(profile);self.binding={};self.epoch=0;self.jobs={}
        self.last_time=None;self.pose_stamp=None;self.cloud_stamp=None;self.localized=False
        self.result={};self.reason='等待有效定位与传感器';self.age_limit=INPUT_MAX_AGE
        self.local_result_at=None;self.local_valid_until=None

    def invalidate(self,reason):
        self.epoch+=1;self.jobs.clear();self.result={};self.reason=reason;self.local_result_at=None;self.local_valid_until=None

    def bind(self,binding):
        if binding!=self.binding:
            self.binding=copy.deepcopy(binding);self.invalidate('地图、目标或定位会话已改变')

    def observe(self,now,pose_stamp,cloud_stamp,localized):
        if self.last_time is not None and now<self.last_time:
            self.invalidate('时钟倒退');self.localized=False;self.last_time=now;return
        if self.last_time is not None and now-self.last_time>self.age_limit:
            self.invalidate('观测中断；等待重新计算')
        self.last_time=now;self.pose_stamp=pose_stamp;self.cloud_stamp=cloud_stamp;self.localized=localized is True
        if not self.fresh(now):self.invalidate('定位或点云／位姿数据失效')

    def fresh(self,now):
        return self.localized and finite(now,0,1e12) and all(finite(t,0,1e12) and -.01<=now-t<=self.age_limit for t in (self.pose_stamp,self.cloud_stamp))

    def begin(self,kind,now):
        if self.profile['missing'] or not self.fresh(now) or not self.binding.get('goal_id'):return None
        if kind not in ('global','local'):raise ValueError('Unknown preview job')
        token=dict(id=str(uuid.uuid4()),epoch=self.epoch,kind=kind,started=now,binding=copy.deepcopy(self.binding),profile_hash=self.profile['hash'])
        if kind=='local':token['input_stamp']=min(self.pose_stamp,self.cloud_stamp)
        self.jobs[kind]=token;return copy.deepcopy(token)

    def finish(self,token,now,result,*,current_sweep_blocked=False):
        if not token or self.jobs.get(token.get('kind'))!=token or token['epoch']!=self.epoch or token['binding']!=self.binding:return False
        del self.jobs[token['kind']]
        local=token['kind']=='local'
        if local and current_sweep_blocked:
            # The main thread just rechecked the current grid. Even if that
            # check ran long, no later speed may resume the old execution epoch.
            self.invalidate(result['reason'])
            self.result.update(result, state='preview_blocked', local_trajectory_valid=False,
                               coverage_sufficient=False)
            return True
        source_fresh=not local or (finite(token.get('input_stamp'),0,1e12) and -.01<=now-token['input_stamp']<self.age_limit)
        if not self.fresh(now) or not source_fresh or not 0<=now-token['started']<=(2. if not local else LOCAL_COMPUTE_BUDGET):
            if local:
                self.result.update(local_trajectory_valid=False,coverage_sufficient=False,state='preview_stale')
                self.local_result_at=None;self.local_valid_until=None
            self.reason='本轮规划使用的点云／位姿已过期，等待新结果' if not source_fresh else '输入已失效，等待新结果' if not self.fresh(now) else '规划处理超过计算预算，等待新结果'
            return False
        self.result.update(result);self.reason=result.get('reason','')
        if local:
            self.local_result_at=now
            self.local_valid_until=min(now+CONTROL_TTL,token['input_stamp']+self.age_limit)
        return True

    def snapshot(self,now):
        fresh=self.fresh(now)
        if not fresh and (self.result or self.jobs):self.invalidate('输入已过期；等待重新计算')
        state=self.profile['state'] if self.profile['missing'] else 'waiting_localization' if not self.localized else 'paused_stale' if not fresh else 'planning' if 'global' in self.jobs else self.result.get('state','goal_ready' if self.binding.get('goal_id') else 'map_ready')
        result=dict(self.result,**self.binding,state=state,missing=self.profile['missing'],profile_hash=self.profile['hash'],reason=self.reason,execution_available=False)
        diagnostic=result.get('diagnostic')
        if diagnostic and (not fresh or not finite(diagnostic.get('observed_at'),0,1e12) or not 0<=now-diagnostic['observed_at']<=.5):
            self.result.pop('diagnostic',None);result.pop('diagnostic',None)
        result['path_valid']=bool(fresh and not self.profile['missing'] and self.result.get('path_valid'))
        result['local_valid_until']=self.local_valid_until
        result['local_trajectory_valid']=bool(fresh and not self.profile['missing'] and self.result.get('local_trajectory_valid') and self.local_result_at is not None and self.local_valid_until is not None and self.local_result_at<=now<self.local_valid_until)
        result['coverage_sufficient']=bool(result['local_trajectory_valid'] and self.result.get('coverage_sufficient'))
        if state=='preview_ready' and not result['local_trajectory_valid']:
            result.update(state='preview_stale',reason='局部结果已过期，等待新一轮预览')
        return result
