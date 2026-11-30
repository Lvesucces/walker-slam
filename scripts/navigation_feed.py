#!/usr/bin/env python3
"""Read-only bounded request/reply feed. Does not initialize ROS or invoke RPC."""
import json
import math
from pathlib import Path
import select
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/walker_navigation'))
from walker_navigation.execution import HARD_BLOCK_STATES, IDENTITY, WAIT_STATES
from walker_navigation.geometry import validate_profile
from walker_navigation.state import CONTROL_TTL, INPUT_MAX_AGE, LOCAL_COMPUTE_BUDGET
from walker_navigation.tracking import HISTORY_WAIT, REVERSE_RECHECK

# Localization reports at 2 Hz; use the navigation node's three-period
# heartbeat allowance. Pose/cloud freshness is bounded by INPUT_MAX_AGE in the producer,
# and no heartbeat can extend the original <=CONTROL_TTL (1.0 s) control expiry below.
LOCALIZATION_STATUS_MAX_AGE=1.5
WAIT_REASONS = {
    '局部结果已过期，等待新一轮预览', '局部控制或本轮感知数据已过期',
    '局部控制已过期，等待新一轮规划',
    '等待当前会话的有效局部控制', '规划处理超过计算预算，等待新结果',
    '本轮规划使用的点云／位姿已过期，等待新结果',
    '输入已失效，等待新结果',
    '全局路线已更新，已结合历史地图与近期障碍；实时覆盖单独检查',
    '输入已过期；等待重新计算', '定位或点云／位姿数据失效', '观测中断；等待重新计算',
    '定位修正超过预览容差，重新规划', '定位修正已更新，重新计算局部预览',
    '等待当前障碍栅格', '无法核对局部轨迹的实测起点',
    '正在规划', '历史地图路径已生成',
    HISTORY_WAIT, REVERSE_RECHECK,
}


def read_sample(root=ROOT,now=None,*,preview_candidate=False):
    def read(name):return json.loads((root/'.runtime'/name).read_text())
    sample=read('navigation-control-sample.json');session=read('navigation-session.json');loc=read('localization-status.json')
    if preview_candidate and sample.get('backend') == 'nav2' and sample.get('preview_candidate') is True:
        sample['valid'] = True
        sample['control'] = sample.get('candidate_control')
    now=time.time() if now is None else now
    profile=validate_profile(json.loads((root/'config/navigation.json').read_text()))
    if (any(sample.get(k)!=session.get(k) for k in IDENTITY) or session.get('desired')!='preview'
        or sample.get('goal')!=session.get('goal')
        or loc.get('valid') is not True or loc.get('state')!='localized'
        or not 0<=now-loc.get('updated_at',0)<=LOCALIZATION_STATUS_MAX_AGE
        or any(loc.get(k)!=session.get(v) for k,v in [('session_id','session_id'),('generation','generation'),('map_id','base_map_id'),('map_fingerprint','base_fingerprint')])
        or profile['hash']!=sample.get('profile_hash')):
        raise ValueError('当前导航、地图、定位或标定已改变/过期')
    motion=(profile.get('config') or {}).get('motion')
    if isinstance(motion,dict) and all(type(motion.get(k)) in (int,float) and math.isfinite(motion[k]) for k in ('max_speed','max_yaw_rate')):
        sample['limits']=dict(speed_m_s=motion['max_speed'],yaw_rad_s=motion['max_yaw_rate'],
                              route_m=None,travel_m=None,duration_s=None)
    generated = sample.get('generated_at')
    if type(generated) not in (int, float) or not math.isfinite(generated) or not 0 < generated <= now:
        raise ValueError('导航样本生成时间无效')
    age = now - generated
    if age > INPUT_MAX_AGE:
        raise ValueError('导航状态已中断，无法核验当前位姿与点云')
    sample['navigation_heartbeat_until'] = generated + INPUT_MAX_AGE
    sample['sample_stale'] = age > LOCAL_COMPUTE_BUDGET
    was_valid = sample.get('valid') is True
    expiry = sample.get('expires_at', 0.)
    if was_valid and (type(expiry) not in (int, float) or not math.isfinite(expiry) or expiry <= 0):
        raise ValueError('导航控制截止时间无效')
    remaining = max(0., min(CONTROL_TTL, expiry - now)) if was_valid and not sample['sample_stale'] else 0.
    sample['valid_for'] = remaining
    state = sample.get('state')
    if state in HARD_BLOCK_STATES:
        waitable = False
    elif 'waitable' in sample:
        waitable = sample.get('valid') is False and sample.get('waitable') is True and state in WAIT_STATES
    else:
        waitable = sample.get('valid') is False and state in WAIT_STATES and sample.get('reason') in WAIT_REASONS
    sample['proposal_expired'] = (was_valid and remaining == 0.) or waitable
    if sample['sample_stale']:
        sample['arrived'] = False
    if sample['proposal_expired']:
        sample.pop('control', None)
        sample['valid_for'] = 0.
        if was_valid or (sample.get('reason') not in (HISTORY_WAIT, REVERSE_RECHECK) and not waitable):
            sample['reason']='局部控制已过期，等待新一轮规划'
    sample['valid']=sample.get('valid') is True and sample['valid_for']>0
    sample['server_time']=now
    return sample


def main():
    # The Mac allows one outstanding nonce and times the entire round trip.
    # A response queued in SSH cannot be treated as freshly computed telemetry.
    while select.select([sys.stdin],[],[],3.)[0]:
        line=sys.stdin.readline(1025)
        if not line:return
        try:
            request=json.loads(line)
            if set(request)!={'nonce'} or not isinstance(request['nonce'],str) or len(request['nonce'])!=36:return
            try:reply={'sample':read_sample()}
            except (OSError,ValueError,KeyError,TypeError) as exc:reply={'error':str(exc)}
            print(json.dumps(dict(reply,nonce=request['nonce']),allow_nan=False),flush=True)
        except (ValueError,TypeError):return


if __name__=='__main__':main()
