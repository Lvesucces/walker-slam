#!/usr/bin/env python3
"""Read-only localization/sensor consumer. Publishes preview geometry, never motion."""
import argparse
from array import array
from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
import base64
import uuid
ROOT=Path(os.environ.get('WALKER_NAV_ROOT','/mnt/walker-slam'));sys.path.insert(0,str(ROOT/'scripts'))
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped,Point
from nav_msgs.msg import Odometry,OccupancyGrid,Path as RosPath
from sensor_msgs.msg import PointCloud2,Imu
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker,MarkerArray
from walker_mapping.pairing import PairQueue
from walker_localization.ros_support import xyz,load_reference
from walker_localization.core import quaternion
from .geometry import validate_profile,compose_pose,footprint,transformed,rotate
from .state import PreviewState
from .pipeline import prior_grid,to_prior
from .live_observation import DirectObstacleGrid,LiveVolume,rotation
from .map_observation import MapObservation
from .observations import reconstruct_rays
from .tracking import observed_velocity
from .execution import build_sample

from navigation_maps import NavigationMaps
from navigation_runtime import read,matches_localization


def atomic_status(path,value):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False));temp.replace(path)


def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec


def pose_data(p):
    return dict(position=[p.position.x,p.position.y,p.position.z],rotation=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])


def planar(p):return [p['position'][0],p['position'][1],p['yaw']]


def grid_data(entry):
    g=entry['grid'];return dict(g,cells=base64.b64decode(g['cells_b64']))


class Navigation(Node):
    backend = 'nav2'
    def __init__(self,args):
        super().__init__('preview',namespace='/walker_slam/navigation',enable_rosout=False)
        self.root=Path(args.root);self.runtime=self.root/'.runtime';self.id=args.nav_session_id
        self.session=read(self.runtime/'navigation-session.json',{})
        if self.session.get('nav_session_id')!=self.id:raise ValueError('Navigation session changed before startup')
        checked=validate_profile(read(self.root/'config/navigation.json',{}));self.profile=checked['config'];self.state=PreviewState(self.profile)
        if checked['hash']!=self.session['profile_hash']:raise ValueError('Navigation profile changed before startup')
        store=NavigationMaps(self.root);entry=store.read(self.session['base_map_id'],self.session['base_fingerprint'],self.session['nav_revision'])
        self.grid=grid_data(entry);self.original_grid=self.grid;self.goal=self.session.get('goal')
        self.volume=None;self.last_command=None;self.completed_command=None;self.need_global=False
        self.path=[];self.path_stamp=None;self.local_stamp=None;self.footprint_stamp=None;self.local_candidate=[];self.local_transform=None
        self.pairs=PairQueue(capacity=6);self.pending_pair=None;self.transforms={};self.poses=deque(maxlen=200);self.imus=deque(maxlen=2000);self.raw=deque(maxlen=4)
        self.base_pose=None;self.prior_pose=None;self.transform=None;self.velocity=None;self.last_pose=None;self.last_status=-1.;self.stop_requested=False
        self.last_cloud=-1;self.last_obs_stamp=None;self.pose_stamp=None;self.cloud_stamp=None
        self.base_history=deque(maxlen=20)
        self.consumed_ns=None;self.grid_stamp=None;self.obstacles_stamp=None
        self.map_observation=None;self.direct_obstacles=None;self.geometry_error=None
        self.localized_poses={}
        self.control_proposal=None
        self.control_producer_id=str(uuid.uuid4())
        self.closing=False
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pubs={name:self.create_publisher(kind,name,latched if name in ('map','global_costmap') else 1) for name,kind in
            (('map',OccupancyGrid),('global_costmap',OccupancyGrid),('local_costmap',OccupancyGrid),('obstacles',OccupancyGrid),('coverage',OccupancyGrid),('path',RosPath),('local_trajectory',RosPath),('footprint',MarkerArray),('goal',MarkerArray),('status',String))}
        sensor=QoSProfile(depth=2,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry,'/walker_slam/odom',self.odom,20)
        self.create_subscription(PointCloud2,'/walker_slam/cloud_registered',self.cloud,sensor)
        self.create_subscription(TFMessage,'/walker_slam/tf',self.tf,20)
        self.create_subscription(PoseStamped,'/walker_slam/localization/pose',self.localized_pose,20)
        self.extrinsic=None
        if not checked['missing']:
            self.volume=LiveVolume(self.profile)
            self.map_observation=MapObservation(self.profile)
            base=grid_data(store.read(self.session['base_map_id'],self.session['base_fingerprint'],'base'))
            _,reference,_,_=load_reference(self.root,self.session['base_map_id'],self.session['base_fingerprint'])
            self.grid=prior_grid(self.grid,base['cells'],xyz(reference),self.profile)
            self.direct_obstacles=DirectObstacleGrid(self.profile,self.grid)
            if self.profile['observation']['rays_validated']:
                mapping=yaml.safe_load((self.root/'config/fastlio.yaml').read_text())['/**']['ros__parameters']['mapping'];r=mapping['extrinsic_R'];t=mapping['extrinsic_T']
                matrix=[r[0],r[1],r[2],t[0],r[3],r[4],r[5],t[1],r[6],r[7],r[8],t[2],0.,0.,0.,1.]
                self.extrinsic=dict(translation=t,rotation=quaternion(matrix))
                self.create_subscription(PointCloud2,'/walker_slam/lidar_filtered',self.raw.append,sensor)
                self.create_subscription(Imu,'/livox/imu',self.imu,100)
        self.publish_grid('map',self.original_grid,'walker_prior_map');self.publish_grid('global_costmap',self.grid,'walker_prior_map')
        self.create_timer(.05,self.tick)
        self.sync_session();self.publish_status()

    def now(self):return self.get_clock().now().nanoseconds/1e9
    def header(self,frame,ns=None):
        from std_msgs.msg import Header
        h=Header();h.frame_id=frame;value=self.get_clock().now().nanoseconds if ns is None else int(ns)
        h.stamp.sec=value//10**9;h.stamp.nanosec=value%10**9;return h
    def publish_grid(self,name,grid,frame,ns=None,transform=None):
        msg=OccupancyGrid();msg.header=self.header(frame,ns);msg.info.width=grid['width'];msg.info.height=grid['height'];msg.info.resolution=float(grid['resolution'])
        origin=to_prior([*grid['origin'][:2],0.],transform) if transform is not None else [*grid['origin'][:2],0.]
        msg.info.origin.position.x=float(origin[0]);msg.info.origin.position.y=float(origin[1]);msg.info.origin.orientation.z=math.sin(origin[2]/2);msg.info.origin.orientation.w=math.cos(origin[2]/2)
        msg.data=array('b',(v if v<128 else -1 for v in grid['cells']));self.pubs[name].publish(msg)
    def publish_path(self,name,points,ns=None):
        msg=RosPath();msg.header=self.header('walker_prior_map',ns)
        for x,y,yaw in points:
            p=PoseStamped();p.header=msg.header;p.pose.position.x=float(x);p.pose.position.y=float(y);p.pose.orientation.z=math.sin(yaw/2);p.pose.orientation.w=math.cos(yaw/2);msg.poses.append(p)
        self.pubs[name].publish(msg)
    def clear(self):
        self.control_proposal=None
        self.path=[];self.local_candidate=[];self.local_transform=None;self.path_stamp=None;self.local_stamp=None;self.footprint_stamp=None
        self.publish_path('path',[]);self.publish_path('local_trajectory',[])
        marker=Marker();marker.action=Marker.DELETEALL;self.pubs['footprint'].publish(MarkerArray(markers=[marker]))
    def sync_session(self):
        session=read(self.runtime/'navigation-session.json',{})
        if session.get('nav_session_id')!=self.id:self.stop_requested=True;return
        if session['command_id']!=self.last_command:
            self.session=session;self.goal=session.get('goal');self.last_command=session['command_id'];self.completed_command=None
            self.state.bind({k:session.get(k) for k in ('base_map_id','base_fingerprint','nav_revision','nav_session_id','session_id','generation','goal_id','command_id','content_hash')})
            self.clear();self.need_global=session['desired'] in ('plan','preview')
            self.publish_goal()
    def publish_goal(self):
        delete=Marker();delete.action=Marker.DELETEALL;markers=[delete]
        if self.goal:
            m=Marker();m.header=self.header('walker_prior_map');m.ns='preview_goal';m.id=0;m.type=Marker.ARROW;m.action=Marker.ADD
            m.pose.position.x=float(self.goal['x']);m.pose.position.y=float(self.goal['y']);m.pose.orientation.z=math.sin(self.goal['yaw']/2);m.pose.orientation.w=math.cos(self.goal['yaw']/2)
            m.scale.x=.6;m.scale.y=.08;m.scale.z=.08;m.color.r=.9;m.color.g=.4;m.color.a=1.;markers.append(m)
        self.pubs['goal'].publish(MarkerArray(markers=markers))
    def odom(self,msg):
        if msg.header.frame_id!='walker_map' or msg.child_frame_id!='walker_imu':return
        ns=stamp(msg);self.pairs.pose(ns,msg)
        if self.poses and ns/1e9<=self.poses[-1]['stamp']:
            self.poses.clear();self.imus.clear();self.base_history.clear()
        pose=pose_data(msg.pose.pose)
        self.poses.append(dict(pose,stamp=ns/1e9))
        # Velocity uses every odometry sample, independently of the slower
        # exact cloud/localization pairing used to build collision evidence.
        if not self.state.profile['missing']:
            try:base=compose_pose(pose,self.profile['imu_to_base'])
            except (ValueError,TypeError):return
            self.base_history.append(dict(base,stamp=ns/1e9))
    def cloud(self,msg):
        if msg.header.frame_id!='walker_map':return
        ns=stamp(msg)
        if ns<self.last_cloud-500000000:
            self.state.invalidate('传感器时钟倒退');self.pairs=PairQueue(capacity=6);self.clear()
            self.pending_pair=None
            self.pose_stamp=self.cloud_stamp=self.consumed_ns=self.grid_stamp=None
            self.base_history.clear()
            if self.volume:self.volume.grid=None
            if self.map_observation:self.map_observation.reset()
            if self.direct_obstacles:self.direct_obstacles.reset()
            self.localized_poses.clear()
            if self.backend == 'nav2':
                self.transforms.clear()
                if self.nav2_observations is not None:
                    self.nav2_observations.reset()
        self.last_cloud=ns;self.pairs.cloud(ns,msg)
    def imu(self,msg):
        value=dict(stamp=stamp(msg)/1e9,gyro=[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z])
        if self.imus and value['stamp']<=self.imus[-1]['stamp']:self.imus.clear()
        self.imus.append(value)
    def localized_pose(self,msg):
        # The localization node publishes the actual lidar pose. Do not derive
        # a display arrow from a body transform that may be uncalibrated.
        if msg.header.frame_id!='walker_prior_map':return
        try:p=compose_pose(pose_data(msg.pose),dict(translation=[0.,0.,0.],rotation=[0.,0.,0.,1.]))
        except (ValueError,TypeError):return
        self.localized_poses[stamp(msg)]=dict(zip(('x','y','yaw'),planar(p)))
        while len(self.localized_poses)>20:del self.localized_poses[min(self.localized_poses)]
    def tf(self,msg):
        for t in msg.transforms:
            if t.header.frame_id=='walker_prior_map' and t.child_frame_id=='walker_map':
                q=t.transform.rotation;p=t.transform.translation
                self.transforms[stamp(t)]=dict(position=[p.x,p.y,p.z],rotation=[q.x,q.y,q.z,q.w])
        while len(self.transforms)>20:del self.transforms[min(self.transforms)]
    def consume_pair(self):
        # A scan end can arrive ahead of the navigation clock. Keep using the
        # last due observation until a newer pair is due on its source clock.
        now=self.now()
        if self.backend == 'nav2':
            # Localization can deliver TF after its cloud. Only consume up to the
            # newest exact pair, leaving newer clouds queued for their transforms.
            eligible = [ns for ns in self.pairs.ready if ns in self.transforms and ns/1e9 <= now]
            if not eligible:
                return
            newest = max(eligible)
            while self.pairs.ready and min(self.pairs.ready) <= newest:
                self.pending_pair = self.pairs.pop()
        else:
            while self.pairs.ready and min(self.pairs.ready)/1e9<=now:
                self.pending_pair=self.pairs.pop()
        if self.pending_pair is None:return
        cloud,odom=self.pending_pair;ns=stamp(cloud);seconds=ns/1e9
        transform=self.transforms.get(ns)
        if transform is None and self.transforms:
            closest_ns=min(self.transforms.keys(),key=lambda k:abs(k-ns))
            if abs(closest_ns-ns)<=250_000_000:transform=self.transforms[closest_ns]
        if transform is None:
            if now-seconds>.1:self.pending_pair=None
            return
        self.pending_pair=None;self.pose_stamp=self.cloud_stamp=None
        if self.state.profile['missing']:return
        base=compose_pose(pose_data(odom.pose.pose),self.profile['imu_to_base'])
        prior=compose_pose(transform,dict(translation=base['position'],rotation=base['rotation']))
        t=compose_pose(transform,dict(translation=[0.,0.,0.],rotation=[0.,0.,0.,1.]))
        points=xyz(cloud)
        # This view uses the reference-map floor and full SE(3) transform. It
        # cannot make the planner fresh or change its occupancy/coverage volume.
        if self.localization_valid():
            self.map_observation.update(points,base,transform,seconds,ns)
            self.publish_grid('obstacles',self.map_observation.projected(self.now()),'walker_prior_map',ns)
        self.geometry_error=None
        local_z=self.profile['ground']['local_z']
        z_limit=self.profile['ground']['tolerance']+self.profile['geometry']['margin']
        odom_p=odom.pose.pose.position
        self.last_transform=transform
        prior_up=rotate(prior['rotation'],[0,0,1])
        tilt_deg=math.degrees(math.acos(max(-1.,min(1.,prior_up[2]))))
        tf_tilt=abs(rotate(t['rotation'],[0,0,1])[2]-1)
        floor_z=None
        prior_z=self.profile['ground'].get('prior_z')
        use_prior_z=prior_z is not None and math.isfinite(prior_z)
        if len(points):
            pts_np=np.asarray(points,dtype=float).reshape(-1,3)
            pts_np=pts_np[np.isfinite(pts_np).all(axis=1)]
            if len(pts_np):
                if use_prior_z:
                    from .live_observation import rotation as _rot
                    p_np=pts_np@_rot(transform['rotation']).T+np.asarray(transform['position'])
                    d_xy=np.hypot(p_np[:,0]-prior['position'][0],p_np[:,1]-prior['position'][1])
                    bz=prior['position'][2]
                    fl=p_np[(d_xy>=0.5)&(d_xy<=3.0)&(p_np[:,2]>=bz-0.35)&(p_np[:,2]<=bz+0.25),2]
                    if len(fl)>=20:
                        floor_z=float(np.median(fl))
                else:
                    d_xy=np.hypot(pts_np[:,0]-odom_p.x,pts_np[:,1]-odom_p.y)
                    bz=base['position'][2]
                    fl=pts_np[(d_xy>=0.5)&(d_xy<=3.0)&(pts_np[:,2]>=bz-0.35)&(pts_np[:,2]<=bz+0.25),2]
                    if len(fl)>=20:
                        floor_z=float(np.median(fl))
        if use_prior_z:
            z_diff=(prior['position'][2]-floor_z) if floor_z is not None else (prior['position'][2]-prior_z)
        else:
            z_diff=(base['position'][2]-floor_z) if floor_z is not None else (base['position'][2]-local_z)
        if tilt_deg>12.0 or abs(z_diff)>z_limit:self.geometry_error='地面/底盘高度标定不一致'
        elif tf_tilt>.005:self.geometry_error='地图坐标未保持水平，不能使用二维预览'
        if self.geometry_error:
            if now-getattr(self,'_last_geom_log',-math.inf)>=1.0:
                self._last_geom_log=now
                stamp_txt=time.strftime('%H:%M:%S',time.localtime())
                fl_txt=f'{floor_z:+.4f}' if floor_z is not None else 'none'
                print(
                    f'[{stamp_txt}] geometry_error reason={self.geometry_error} '
                    f'odom_z={odom_p.z:+.4f} base_z={base["position"][2]:+.4f} '
                    f'floor_z={fl_txt} local_z={local_z:+.4f} diff={z_diff:+.4f} limit={z_limit:.3f} '
                    f'prior_z={prior["position"][2]:+.4f} base_tilt={tilt_deg:.2f}deg '
                    f'tf_tilt={tf_tilt:.5f}',
                    file=sys.stderr,flush=True)
            raise ValueError(self.geometry_error)
        self.pose_stamp=self.cloud_stamp=seconds;self.consumed_ns=ns
        # MPPI takes a forward-arc velocity seed. Always use the measured base
        # pose for planning and collision checks, including during a gait transient.
        vel_info=observed_velocity(self.base_history,seconds,self.profile['motion'])
        self.velocity=vel_info['velocity']
        self.motion_compatible=vel_info.get('compatible') is True
        self.velocity_reason=vel_info.get('reason')
        if not vel_info.get('compatible') and self.session.get('desired')=='preview':
            if now-getattr(self,'_last_vel_log',-math.inf)>=1.0:
                self._last_vel_log=now
                p_pr=planar(prior)
                stamp_txt=time.strftime('%H:%M:%S',time.localtime())
                print(
                    f'[{stamp_txt}] motion_mismatch reason={vel_info.get("reason")} '
                    f'vel={vel_info.get("velocity")} side={vel_info.get("lateral_speed",0.):+.4f} '
                    f'marginal_rev={vel_info.get("marginal_reverse",False)} '
                    f'pose=({p_pr[0]:.2f},{p_pr[1]:.2f},{math.degrees(p_pr[2]):.1f}deg)',
                    file=sys.stderr,flush=True)
        self.last_pose=(base,seconds);self.base_pose=base;self.prior_pose=prior;self.transform=planar(t)
        self.volume.update(points,base,seconds,ns);self.last_obs_stamp=seconds
        if self.direct_obstacles is not None:
            self.direct_obstacles.update(points,base,transform,prior,seconds)
        self.consume_rays(base,seconds)
        if self.backend == 'nav2':
            self.nav2_observations.observe_scan(points, pose_data(odom.pose.pose), ns)
    def consume_rays(self,base,seconds):
        if not self.profile['observation']['rays_validated']:return
        o=self.profile['observation']
        while self.raw:
            msg=self.raw[0]
            if seconds-stamp(msg)/1e9>.5:self.raw.popleft();continue
            try:
                field=next(f for f in msg.fields if f.name=='timestamp')
                if field.datatype!=8 or field.count!=1 or field.offset+8>msg.point_step:raise ValueError('缺少真实逐点时间戳')
                points=xyz(msg);times=np.ndarray((msg.height,msg.width),dtype=('>' if msg.is_bigendian else '<')+'f8',buffer=msg.data,offset=field.offset,strides=(msg.row_step,msg.point_step)).reshape(-1)/1e9
                if len(times)==0 or not np.isfinite(times).all():raise ValueError('逐点时间戳无效')
                if not self.poses or not self.imus or max(times)>min(seconds,self.poses[-1]['stamp'],self.imus[-1]['stamp']):return
                self.raw.popleft();stride=max(1,math.ceil(len(points)/o['max_rays']))
                rays=reconstruct_rays(points[::stride].tolist(),times[::stride].tolist(),list(self.poses),list(self.imus),self.extrinsic,o['max_pose_gap'],o['max_imu_gap'],o['max_rotation_residual'])
                # Enlarge only verified solid boxes over the scan's motion. A ray
                # is never cleared through a moving entity's earlier position.
                history=[compose_pose(p,self.profile['imu_to_base']) for p in self.poses if min(times)-o['max_pose_gap']<=p['stamp']<=seconds]
                travel=max((math.dist(p['position'],base['position']) for p in history),default=0.)
                turn=sum(math.dist(a['gyro'],[0,0,0])*(b['stamp']-a['stamp']) for a,b in zip(self.imus,list(self.imus)[1:]) if min(times)-o['max_imu_gap']<=a['stamp']<=seconds)
                radius=max(self.profile['geometry']['z_max'],max(math.hypot(*v) for v in footprint(self.profile)))
                # Use the earliest point's acquisition time for this scan's free
                # evidence; processing it later cannot freshen an old ray.
                self.volume.timed_rays(rays,base,float(min(times)),stamp(msg),motion_margin=travel+radius*(turn+o['max_rotation_residual'])+o['position_error_bound'])
            except (ValueError,TypeError,StopIteration) as exc:
                if self.raw and self.raw[0] is msg:self.raw.popleft()
                self.volume.mode='mark_only';self.volume.reason=str(exc)
    def tick(self):
        if self.closing:return
        try:self.update()
        except Exception as exc:
            self.state.observe(self.now(),None,None,False)
            self.state.invalidate(str(exc));self.clear();self.need_global=False;self.completed_command=self.session.get('command_id')
        if self.now()-self.last_status>=.2 or self.status_key()!=self.last_status_key:self.publish_status()
        self.publish_control_sample()
    def status_key(self):
        value=self.state.snapshot(self.now())
        return (value['state'],value['path_valid'],value['local_trajectory_valid'],value['reason'],value['local_valid_until'],self.session['desired'])
    def publish_control_sample(self):
        now=self.now();value=self.state.snapshot(now)
        sample=build_sample(status=value,session=self.session,now=now,proposal=self.control_proposal,
            epoch=self.state.epoch,producer_id=self.control_producer_id,pose=planar(self.prior_pose) if self.prior_pose else None,
            odom_pose=planar(self.base_pose) if self.base_pose else None,
            map_to_odom=list(self.transform) if self.transform is not None else None,
            path=self.path,
            fresh=self.state.fresh(now) and self.localization_valid() and not self.stop_requested and not self.geometry_error)
        self.annotate_sample(sample)
        atomic_status(self.runtime/'navigation-control-sample.json',sample)

    def annotate_sample(self, sample):
        pass

    def localization_valid(self):
        loc=read(self.runtime/'localization-status.json',{})
        return matches_localization(self.session,loc) and loc.get('valid') is True and loc.get('state')=='localized' and -.1<=time.time()-loc.get('updated_at',0)<=1.5

    def update(self):
        raise NotImplementedError('Use NativeNavigation (nav2 backend)')

    def publish_footprints(self,status):
        delete=Marker();delete.action=Marker.DELETEALL;markers=[delete]
        ns=str(self.get_clock().now().nanoseconds);self.footprint_stamp=ns
        if self.prior_pose and self.state.fresh(self.now()) and not self.state.profile['missing']:
            poses=[planar(self.prior_pose)];valid=status.get('local_trajectory_valid',False)
            if self.local_candidate and self.local_transform:poses += self.local_candidate[::5]
            vertices=footprint(self.profile)
            for i,p in enumerate(poses):
                m=Marker();m.header=self.header('walker_prior_map',ns);m.id=i;m.ns='current_rig' if i==0 else 'verified_prediction' if valid else 'candidate_only';m.type=Marker.LINE_STRIP;m.action=Marker.ADD
                m.pose.orientation.w=1.;m.scale.x=.025;m.color.a=1.;m.color.g=.75;m.color.r=.1 if i==0 or valid else .9;m.color.b=.7 if i==0 else .15;m.lifetime.nanosec=500000000
                poly=transformed(vertices,p);m.points=[Point(x=float(x),y=float(y),z=0.) for x,y in poly+[poly[0]]];markers.append(m)
        self.pubs['footprint'].publish(MarkerArray(markers=markers))

    def publish_status(self):
        now=self.now();self.last_status=now;value=self.state.snapshot(now)
        self.last_status_key=self.status_key()
        observation_valid=bool(self.map_observation and self.map_observation.fresh(now,self.localization_valid()))
        if observation_valid and self.map_observation.stamp_ns in self.localized_poses:
            value['localization_pose']=self.localized_poses[self.map_observation.stamp_ns]
        if self.session['desired']=='paused' and not self.state.profile['missing']:
            value.update(state='paused',path_valid=False,local_trajectory_valid=False)
            if self.state.fresh(now):value['reason']='当前定位与实时点云有效'
        if self.local_candidate and not value['local_trajectory_valid']:
            self.local_candidate=[];self.local_transform=None;self.local_stamp=None;self.publish_path('local_trajectory',[])
        if not value['path_valid'] and self.path:self.clear()
        if self.prior_pose and self.state.fresh(now):value['nav_pose']=dict(zip(('x','y','yaw'),planar(self.prior_pose)))
        if self.volume:value.update(observation_mode=self.volume.mode,observation_reason=self.volume.reason)
        self.publish_footprints(value)
        value.update(backend=self.backend,nav_session_id=self.id,command_id=self.session['command_id'],profile_hash=self.session['profile_hash'],updated_at=time.time(),
            path_stamp_ns=self.path_stamp,local_stamp_ns=self.local_stamp,footprint_stamp_ns=self.footprint_stamp,
            obstacles_stamp_ns=str(self.map_observation.stamp_ns) if observation_valid else None,
            observation_valid=observation_valid,observation_basis='localized_points_reference_floor',
            input_age_s=max(0.,now-self.cloud_stamp) if self.cloud_stamp is not None else None,obstacle_persistence_s=1.,preview_basis='map_plus_recent_points',execution_available=False,desired=self.session['desired'])
        atomic_status(self.runtime/'navigation-status.json',value);self.pubs['status'].publish(String(data=json.dumps(value,ensure_ascii=False,allow_nan=False)))

    def close(self):
        self.closing=True
        self.state.invalidate('预览已停止');self.clear()
        self.publish_control_sample()
        if rclpy.ok():self.publish_status()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',default=str(ROOT));parser.add_argument('--nav-session-id',required=True);parser.add_argument('--backend',choices=('nav2',),default='nav2');args=parser.parse_args()
    stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    rclpy.init(args=['--ros-args','--disable-rosout-logs','--disable-external-lib-logs'],signal_handler_options=SignalHandlerOptions.NO);node=None
    try:
        from .native_navigation import NativeNavigation
        node = NativeNavigation(args)
        while rclpy.ok() and not stopping and not node.stop_requested:rclpy.spin_once(node,timeout_sec=.1)
    finally:
        if node is not None:node.close();node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':main()
