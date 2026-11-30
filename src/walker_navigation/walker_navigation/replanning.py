"""Bounded preview replanning against temporary obstacles, never map writes."""
import math
from .geometry import transformed,wrap


class ReplanPolicy:
    def __init__(self):self.blocked_since=None;self.last_request=-math.inf
    def update(self,now,blocked):
        if not blocked:self.blocked_since=None;return False
        if self.blocked_since is None:self.blocked_since=now
        if now-self.blocked_since>=.4 and now-self.last_request>=1.2:
            self.last_request=now;return True
        return False


def arrived(pose,goal,motion):
    return math.hypot(pose[0]-goal[0],pose[1]-goal[1])<=motion['goal_position_tolerance'] and abs(wrap(pose[2]-goal[2]))<=motion['goal_yaw_tolerance']


def overlay_recent(prior,live,transform):
    """Conservative occupied-cell union. No absence/TTL value clears history."""
    cells=bytearray(prior['cells']);r=live['resolution'];pr=prior['resolution'];w,h=prior['width'],prior['height'];px,py=prior['origin'][:2]
    for i,value in enumerate(live['cells']):
        if value!=100:continue
        x=live['origin'][0]+i%live['width']*r;y=live['origin'][1]+i//live['width']*r
        corners=transformed([[x,y],[x+r,y],[x+r,y+r],[x,y+r]],transform)
        x0=max(0,math.floor((min(v[0] for v in corners)-px)/pr+1e-8));x1=min(w,math.ceil((max(v[0] for v in corners)-px)/pr-1e-8))
        y0=max(0,math.floor((min(v[1] for v in corners)-py)/pr+1e-8));y1=min(h,math.ceil((max(v[1] for v in corners)-py)/pr-1e-8))
        if x0>=x1 or y0>=y1:continue
        for row in range(y0,y1):cells[row*w+x0:row*w+x1]=bytes([100])*max(0,x1-x0)
    return dict(prior,cells=bytes(cells))
