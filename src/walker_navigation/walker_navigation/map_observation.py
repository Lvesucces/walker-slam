"""Read-only map overlay; never supplies planner occupancy or free evidence.

Height is relative to the saved map floor after the full localization transform,
so an old body/ground calibration cannot suppress the localization viewer.
"""
import copy
import numpy as np
from .geometry import compose_pose
from .live_observation import LiveVolume,rotation
from .state import INPUT_MAX_AGE


class MapObservation:
    def __init__(self,profile):
        display=copy.deepcopy(profile)
        display['ground']['local_z']=display['ground']['prior_z']
        self.volume=LiveVolume(display);self.pose=None;self.stamp=None;self.stamp_ns=None

    def reset(self):
        self.volume.grid=None;self.pose=None;self.stamp=None;self.stamp_ns=None

    def update(self,points,base,transform,stamp,stamp_ns):
        if self.stamp is not None and stamp<self.stamp:self.reset()
        prior=compose_pose(transform,dict(translation=base['position'],rotation=base['rotation']))
        points=np.asarray(points)@rotation(transform['rotation']).T+transform['position']
        self.volume.update(points,prior,stamp,stamp_ns)
        self.pose=prior;self.stamp=stamp;self.stamp_ns=stamp_ns

    def fresh(self,now,localized):
        return bool(localized and self.stamp is not None and -.01<=now-self.stamp<=INPUT_MAX_AGE)

    def projected(self,now):
        g=self.volume.grid
        return dict(width=g.shape[0],height=g.shape[1],resolution=g.resolution,origin=g.origin,
                    cells=self.volume.preview_projected(now,self.pose))
