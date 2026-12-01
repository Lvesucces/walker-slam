"""Expiring control proposals. This module never publishes motion commands."""
import math
from .state import CONTROL_TTL,INPUT_MAX_AGE

IDENTITY=('nav_session_id','session_id','generation','base_map_id','base_fingerprint',
          'nav_revision','content_hash','profile_hash','goal_id','command_id')
HARD_BLOCK_STATES=('preview_blocked','no_route','error','motion_model_mismatch','waiting_localization','geometry_unconfigured')
WAIT_STATES=('preview_ready','preview_stale','path_ready','planning','goal_ready','paused_stale')


def number(value):
    return type(value) in (int,float) and math.isfinite(value)


MIN_CRUISE_SPEED = .20
MIN_CRUISE_CLEAR_ARC = .15
MODEL_DT = .10


def select_control(controls,motion):
    """Select an executable (vx, wz) from MPPI's collision-checked horizon.

    Bipedal walking at low speed sits inside the full-body RL static deadzone,
    trapping BoundedAckermann's step-0 speed near v_obs + a*dt. When the
    collision-checked horizon is accelerating or cruising toward the goal with
    sufficient swept clearance (>= 0.15 m), hold speed in the effective cruise
    band while preserving controls[0]'s exact instantaneous curvature (wz / vx)
    and hard motion bounds; once arrival tolerance is reached, execution stops
    immediately to zero and STAND. Short clearance (< 0.15 m) is never boosted.
    """
    if not controls:return None
    first=controls[0]
    if not isinstance(first,(list,tuple)) or len(first)!=2 or not all(number(v) for v in first):return list(first) if isinstance(first,(list,tuple)) else first
    v0,w0=float(first[0]),float(first[1])
    if v0<=1e-4 or len(controls)<2 or not isinstance(motion,dict):return [v0,w0]
    max_v=motion.get('max_speed');max_w=motion.get('max_yaw_rate')
    if not (number(max_v) and number(max_w) and max_v>0 and max_w>0):return [v0,w0]
    window=controls[:min(15,len(controls))]
    if not all(isinstance(c,(list,tuple)) and len(c)==2 and number(c[0]) for c in window):return [v0,w0]
    near=window[1:min(6,len(window))]
    peak_v=max(float(c[0]) for c in window)
    swept_arc=sum(max(0.,float(c[0]))*MODEL_DT for c in controls if isinstance(c,(list,tuple)) and len(c)==2 and number(c[0]))
    smooth=window[:min(5,len(window))]
    smooth_v=sum(float(c[0]) for c in smooth if float(c[0])>1e-4)
    smooth_w=sum(float(c[1]) for c in smooth if float(c[0])>1e-4)
    kappa=(smooth_w/smooth_v) if smooth_v>1e-4 else (w0/v0)
    # BoundedAckermann limits wz steps by max_yaw_acceleration * dt (0.04 rad/s per
    # 0.1 s step), trapping steps 0..2 near w_obs when entering a turn from straight.
    # When the collision-checked horizon is ramping consistently into a turn, promote
    # kappa to the post-ramp plateau (steps 3..7) while still rejecting 1-step spikes.
    k_seq=[float(c[1])/float(c[0]) for c in window[:min(8,len(window))] if float(c[0])>1e-4]
    if len(k_seq)>=5 and abs(k_seq[2])>.05:
        sign=1. if k_seq[2]>0 else -1.
        if all(k*sign>-.02 for k in k_seq[1:6]) and k_seq[3]*sign>=k_seq[1]*sign-.02 and k_seq[4]*sign>abs(kappa)+.05:
            plateau=k_seq[3:min(7,len(k_seq))]
            kappa=sum(plateau)/len(plateau)
    radius=motion.get('min_turning_radius')
    if number(radius) and radius>0:
        max_kappa=1./float(radius)
        kappa=max(-max_kappa,min(max_kappa,kappa))
    target_v=v0
    if min(float(c[0]) for c in near)>=v0-1e-4 and peak_v>v0+1e-4:
        target_v=min(peak_v,float(max_v))
    if float(max_v)>=MIN_CRUISE_SPEED-1e-9 and target_v<MIN_CRUISE_SPEED and swept_arc>=MIN_CRUISE_CLEAR_ARC:
        target_v=min(MIN_CRUISE_SPEED,float(max_v))
    if abs(kappa)>1e-6:
        target_v=min(target_v,float(max_w)/abs(kappa))
    target_v=max(v0,target_v)
    wz=max(-float(max_w),min(float(max_w),kappa*target_v))
    return [target_v,wz]


def build_sample(*,status,session,now,proposal,epoch,pose,path,fresh,producer_id=None,odom_pose=None,map_to_odom=None):
    state=status.get('state')
    out={k:session.get(k) for k in IDENTITY}
    out.update(schema=1,state_epoch=epoch,producer_id=producer_id,generated_at=now,valid=False,waitable=False,arrived=False,reason=status.get('reason',''),
               state=state,goal=session.get('goal'),pose=pose,
               coverage_sufficient=status.get('coverage_sufficient') is True,
               path_length=sum(math.dist(a[:2],b[:2]) for a,b in zip(path,path[1:])))
    if odom_pose is not None:out['odom_pose']=odom_pose
    if map_to_odom is not None:out['map_to_odom']=map_to_odom
    def reject(reason,*,waitable=False):
        out['reason']=reason;out['waitable']=waitable and state not in HARD_BLOCK_STATES
        return out
    if session.get('desired')!='preview':return reject('局部预览未运行')
    if not fresh or pose is None:
        reason=status.get('reason') if state!='preview_ready' and status.get('reason') else '当前点云／位姿或定位已失效'
        return reject(reason,waitable=state in WAIT_STATES)
    out['arrived']=state=='goal_reached'
    if out['arrived']:return out
    if not status.get('path_valid') or not status.get('local_trajectory_valid'):
        out['waitable']=state in WAIT_STATES
        return out
    if not proposal or proposal['epoch']!=epoch:return reject('等待当前会话的有效局部控制',waitable=True)
    control=proposal.get('control')
    if not isinstance(control,list) or len(control)!=2 or not all(number(v) for v in control):return reject('局部控制数值无效')
    vx,wz=control
    if vx<0:return reject('局部控制不满足前进模型')
    if not number(proposal.get('input_stamp')):return reject('局部控制缺少感知时间')
    expires=min(proposal['at']+CONTROL_TTL,proposal['input_stamp']+INPUT_MAX_AGE)
    if not proposal['at']<=now<expires:return reject('局部控制或本轮感知数据已过期',waitable=True)
    out.update(valid=True,waitable=False,control=control,sample_id=proposal['id'],expires_at=expires)
    lvy=proposal.get('lateral_vy')
    if number(lvy) and abs(float(lvy))<=.12:
        out['lateral_vy']=float(lvy)
    return out
