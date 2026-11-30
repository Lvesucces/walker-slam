"""Measured-motion and frame-consistency checks for computational previews."""
import math
from .geometry import wrap

FIT_WINDOW = .55
HISTORY_WAIT = '等待连续的新鲜实测位姿'
REVERSE_RECHECK = '速度估计轻微反向，等待复核'


def observed_velocity(history,now,motion):
    recent=[p for p in history if 0<=now-p['stamp']<=FIT_WINDOW]
    invalid=dict(velocity=None,compatible=False,reason=HISTORY_WAIT)
    if len(recent)<3 or now-recent[-1]['stamp']>.3:return invalid
    times=[p['stamp'] for p in recent]
    if times[-1]-times[0]<.15 or any(not 0<b-a<=.25 for a,b in zip(times,times[1:])):return invalid
    mean=sum(times)/len(times);weights=[t-mean for t in times];den=sum(t*t for t in weights)
    slope=lambda values:sum(t*v for t,v in zip(weights,values))/den
    # Unwrap yaw before fitting: a crossing of +/-pi is not a rapid turn.
    angles=[recent[0]['yaw']]
    for p in recent[1:]:angles.append(angles[-1]+wrap(p['yaw']-angles[-1]))
    vx=slope([p['position'][0] for p in recent]);vy=slope([p['position'][1] for p in recent]);w=slope(angles)
    yaw=sum(angles)/len(angles);v=vx*math.cos(yaw)+vy*math.sin(yaw);side=-vx*math.sin(yaw)+vy*math.cos(yaw)
    compatible=abs(side)<=.03 and -.01<=v<=motion['max_speed']+.01 and abs(w)<=motion['max_yaw_rate']+.01 and abs(w)<=max(0.,v)/motion['min_turning_radius']+.02
    marginal_reverse=False
    if -.03<=v<-.01 and abs(side)<=.03 and abs(w)<.015:
        xs=[p['position'][0] for p in recent];ys=[p['position'][1] for p in recent]
        marginal_reverse=math.hypot(max(xs)-min(xs),max(ys)-min(ys))<=.02
    # Bounded odometry noise only; larger measured reverse/lateral motion is rejected.
    if abs(v)<.01 and abs(w)<.015:v=w=0.
    v=max(0.,min(motion['max_speed'],v));limit=min(motion['max_yaw_rate'],v/motion['min_turning_radius']);w=max(-limit,min(limit,w))
    return dict(velocity=[v,w],compatible=compatible,reason='' if compatible else '实测侧移、倒退或转向超过当前前进模型',lateral_speed=side,marginal_reverse=marginal_reverse)


class MotionEstimate:
    """Withhold controls for at most one fit window while checking near-rest reverse drift."""
    def __init__(self):
        self.reverse_since=None

    def update(self,history,stamp,motion):
        measured=observed_velocity(history,stamp,motion)
        if measured.get('marginal_reverse'):
            if self.reverse_since is None:self.reverse_since=stamp
            if 0<=stamp-self.reverse_since<FIT_WINDOW:
                return dict(measured,velocity=None,reason=REVERSE_RECHECK)
        elif measured['velocity'] is not None:
            self.reverse_since=None
        return measured


def transform_compatible(before,after,radius,resolution):
    if before is None or after is None:return False
    displacement=math.hypot(before[0]-after[0],before[1]-after[1])+2*radius*abs(math.sin(wrap(before[2]-after[2])/2))
    return displacement<=min(.01,resolution/4)
