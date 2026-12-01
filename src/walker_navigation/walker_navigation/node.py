#!/usr/bin/env python3
"""Read-only localization/sensor consumer. Publishes preview geometry, never motion."""
import argparse
from array import array
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import copy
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
from .geometry import validate_profile,compose_pose,footprint,transformed,check_sweep,motion_valid,wrap,rotate
from .state import PreviewState,LOCAL_COMPUTE_BUDGET,INPUT_MAX_AGE,CONTROL_TTL
from .pipeline import prior_grid,fast_resample_prior,merge_observation,to_prior,to_local,local_reference
from .live_observation import DirectObstacleGrid,LiveVolume,rotation
from .map_observation import MapObservation
from .observations import reconstruct_rays
from .native import NativeWorker
from .diagnostics import enrich
from .tracking import HISTORY_WAIT,observed_velocity,transform_compatible
from .replanning import ReplanPolicy,overlay_recent,arrived
from .execution import build_sample,select_control

from navigation_maps import NavigationMaps
from navigation_runtime import read,matches_localization
from prepare_navigation_primitives import prepare


def atomic_status(path,value):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False));temp.replace(path)


def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec


def pose_data(p):
    return dict(position=[p.position.x,p.position.y,p.position.z],rotation=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])


def planar(p):return [p['position'][0],p['position'][1],p['yaw']]


def grid_data(entry):
    g=entry['grid'];return dict(g,cells=base64.b64decode(g['cells_b64']))


def wire_grid(grid):
    return {**{k:grid[k] for k in ('width','height','resolution','origin')},'cells_b64':base64.b64encode(grid['cells']).decode()}


class Navigation(Node):
    backend = 'legacy'
    def __init__(self,args):
        super().__init__('preview',namespace='/walker_slam/navigation',enable_rosout=False)
        self.root=Path(args.root);self.runtime=self.root/'.runtime';self.id=args.nav_session_id
        self.session=read(self.runtime/'navigation-session.json',{})
        if self.session.get('nav_session_id')!=self.id:raise ValueError('Navigation session changed before startup')
        checked=validate_profile(read(self.root/'config/navigation.json',{}));self.profile=checked['config'];self.state=PreviewState(self.profile)
        if checked['hash']!=self.session['profile_hash']:raise ValueError('Navigation profile changed before startup')
        store=NavigationMaps(self.root);entry=store.read(self.session['base_map_id'],self.session['base_fingerprint'],self.session['nav_revision'])
        self.grid=grid_data(entry);self.original_grid=self.grid;self.goal=self.session.get('goal')
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='navigation-compute');self.future=None;self.job=None;self.native=NativeWorker(self.root)
        self.primitive=None;self.preparation=None;self.preparation_error=None;self.volume=None;self.last_command=None;self.completed_command=None;self.need_global=False
        self.path=[];self.path_stamp=None;self.local_stamp=None;self.footprint_stamp=None;self.local_candidate=[];self.local_transform=None;self.local_grid=None;self.coverage_grid=None
        self.pairs=PairQueue(capacity=6);self.pending_pair=None;self.transforms={};self.poses=deque(maxlen=200);self.imus=deque(maxlen=2000);self.raw=deque(maxlen=4)
        self.base_pose=None;self.prior_pose=None;self.transform=None;self.velocity=None;self.last_pose=None;self.last_local=-1.;self.last_status=-1.;self.stop_requested=False
        self.withdrawn_local_job=None
        self.last_cloud=-1;self.last_obs_stamp=None;self.pose_stamp=None;self.cloud_stamp=None
        self.base_history=deque(maxlen=20)
        self.replanner=ReplanPolicy();self.next_global_retry=None
        self.local_opt_fail_since=None;self.global_replan_fail_since=None
        self.consumed_ns=None;self.grid_stamp=None;self.obstacles_stamp=None
        self.map_observation=None;self.direct_obstacles=None;self.geometry_error=None
        self.localized_poses={}
        self.control_proposal=None
        self.control_producer_id=str(uuid.uuid4())
        self.closing=False
        # Worker completion wakes the same ROS executor; the worker never
        # mutates planner state or publishes a control proposal itself.
        self.compute_guard=self.create_guard_condition(self.tick)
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
            # Preparation is independent of live pose; no synthetic defaults enter this path.
            if self.backend == 'legacy':
                self.preparation=self.pool.submit(prepare,self.profile,self.grid['resolution'],self.root)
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
        self.control_proposal=None;self.global_replan_fail_since=None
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
            self.replanner=ReplanPolicy();self.next_global_retry=None;self.local_opt_fail_since=None;self.global_replan_fail_since=None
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
    def job_input(self,kind,grid,start,goal):
        return dict(id=self.job['id'],kind=kind,primitive_key=self.primitive,grid=wire_grid(grid),footprint=footprint(self.profile,grid['resolution']/2),motion=self.profile['motion'],start=start,goal=goal)
    def global_compute(self,job,grid):
        result=self.native.compute(job,timeout=2.)
        if result.get('ok'):
            if not motion_valid(result['path'],self.profile):return dict(ok=False,reason='路径不满足前进弧线模型')
            checked=check_sweep(result['path'],grid,self.profile)
            if not checked['valid']:return dict(ok=False,reason=checked['reason'],diagnostic=checked.get('diagnostic'))
        return result
    def local_compute(self,job,grid,coverage):
        result=self.native.compute(job,timeout=LOCAL_COMPUTE_BUDGET)
        if result.get('ok'):
            if not motion_valid(result['trajectory'],self.profile):return dict(ok=False,reason='预测轨迹不满足前进弧线模型')
            # Strict 3-D observation coverage is a separate capability, not a
            # prerequisite for showing a static-map + recent-obstacle forecast.
            result['coverage_sufficient']=bool(coverage.get('has_free') and check_sweep(result['trajectory'],coverage,self.profile)['valid'])
        return result
    def _log_failure(self,kind,state,reason,diagnostic):
        pose=planar(self.prior_pose) if self.prior_pose else None
        summary=''
        extra=[]
        if diagnostic:
            stage=diagnostic.get('stage','?')
            cells=diagnostic.get('cells') or []
            count=diagnostic.get('cell_count',len(cells))
            sources={}
            nearest=None
            base=self.grid if kind=='global' else None
            bw=base['width'] if base else 0;bh=base['height'] if base else 0
            br=base['resolution'] if base else 0.;box,boy=(base['origin'][:2] if base else (0.,0.))
            bcells=base['cells'] if base else b''
            for cell in cells:
                src=cell.get('source','unknown')
                cx,cy=cell.get('center',[0.,0.])[:2]
                if base and src=='historical' and br>0:
                    ix=math.floor((cx-box)/br);iy=math.floor((cy-boy)/br)
                    if 0<=ix<bw and 0<=iy<bh and bcells[iy*bw+ix]!=100:
                        src='live'
                sources[src]=sources.get(src,0)+1
                if pose is not None:
                    dx0,dy0=cx-pose[0],cy-pose[1]
                    dist=math.hypot(dx0,dy0)
                    if nearest is None or dist<nearest[0]:
                        c,s=math.cos(pose[2]),math.sin(pose[2])
                        bx=c*dx0+s*dy0;by=-s*dx0+c*dy0
                        nearest=(dist,bx,by,cell.get('latest_hit_age_s'))
            if sources:
                label_map={'live':'动态点','live_and_historical':'静+动态','historical':'静态图','historical_unknown':'未知区','coverage_unknown':'覆盖未知'}
                src_cn='/'.join(label_map.get(k,k) for k in sorted(sources))
            else:
                src_cn=diagnostic.get('kind','?')
            pos_cn=f', 最近({nearest[1]:+.2f},{nearest[2]:+.2f})m' if nearest else ''
            summary=f'[{kind}/{stage}, {count}格, {src_cn}{pos_cn}]'
            extra.append(f'stage={stage} kind={diagnostic.get("kind")} cells={count} src={sources}')
            if nearest:
                age=f',age={nearest[3]:.2f}s' if nearest[3] is not None else ''
                extra.append(f'nearest_body=(dx={nearest[1]:+.2f}m,dy={nearest[2]:+.2f}m{age})')
        pose_txt=f'({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):.1f}deg)' if pose else 'none'
        stamp_txt=time.strftime('%H:%M:%S',time.localtime())
        print(f'[{stamp_txt}] nav_fail kind={kind} state={state} reason={reason} {" ".join(extra)} pose={pose_txt}',file=sys.stderr,flush=True)
        return summary

    def collect(self,now):
        if self.future is None or not self.future.done():return
        future=self.future;token=self.job;self.future=None;self.job=None
        try:result=future.result()
        except Exception as exc:result=dict(ok=False,reason=str(exc),restart_required=self.native.process is None)
        if token['kind']=='local' and result.get('restart_required'):
            # The native process includes plugin initialization. After a timeout
            # it needs the global startup budget, not repeated local cold starts.
            self.need_global=True
        radius=max(math.hypot(*v) for v in footprint(self.profile))
        current_sweep_blocked = False
        retry_from_current = False
        keep_active_proposal = False
        if token['kind']=='local' and not transform_compatible(token['transform'],self.transform,radius,self.grid['resolution']):
            retry_from_current = True
            keep_active_proposal = True
            result=dict(ok=False,reason='定位修正已更新，重新计算局部预览')
        if token['kind']=='local' and result.get('ok'):
            start=token.get('start_pose');current=planar(self.prior_pose) if self.prior_pose else None
            if self.local_grid is None:
                retry_from_current = True
                result=dict(ok=False,reason='等待当前障碍栅格')
            elif not start or not current:
                retry_from_current = True
                result=dict(ok=False,reason='无法核对局部轨迹的实测起点')
            else:
                drift=math.dist(start[:2],current[:2])+2*radius*abs(math.sin(wrap(start[2]-current[2])/2))
                moved=drift>max(.12,min(self.grid['resolution'],self.profile['geometry']['margin']/2))
                # Always verify the robot's current footprint first; a blocked
                # current pose must revoke and terminate execution immediately.
                current_check=check_sweep([current],self.local_grid,self.profile)
                if not current_check['valid']:
                    current_sweep_blocked = True
                    self.job_grids['collision']=self.local_grid
                    result=dict(ok=False,reason='当前障碍复核未通过：'+current_check['reason'],diagnostic=current_check.get('diagnostic'))
                elif moved:
                    retry_from_current = True
                    keep_active_proposal = True
                    result=dict(ok=False,reason='局部结果已过期，等待新一轮预览')
                else:
                    # Current pose is clear; check the future horizon against the
                    # latest obstacle grid. A newly scanned dynamic obstacle ahead
                    # revokes control immediately (hold zero) and triggers replan;
                    # persistent blocks (>= 2.5 s) still escalate to preview_blocked.
                    checked=check_sweep([current]+result['trajectory'],self.local_grid,self.profile)
                    if not checked['valid']:
                        self.job_grids['collision']=self.local_grid
                        result=dict(ok=False,reason='当前障碍复核未通过：'+checked['reason'],diagnostic=checked.get('diagnostic'))
        now=self.now()  # Collision recheck time counts against the same budget.
        kind=token['kind'];diagnostic=None
        if (kind=='local' and retry_from_current and keep_active_proposal and not current_sweep_blocked
                and self.control_proposal is not None
                and self.control_proposal.get('epoch')==self.state.epoch
                and now<min(self.control_proposal['at']+CONTROL_TTL,self.control_proposal['input_stamp']+INPUT_MAX_AGE)
                and self.local_grid is not None and self.prior_pose is not None
                and check_sweep([planar(self.prior_pose)],self.local_grid,self.profile)['valid']):
            # Discard the stale in-flight job without revoking the still-valid
            # previous proposal (its original 1.0 s deadline is never extended).
            if self.state.jobs.get('local')==token:self.state.jobs.pop('local')
            return
        if kind=='local':self.control_proposal=None
        if kind=='local' and token['id']==self.withdrawn_local_job and result.get('ok'):
            # A newer velocity observation withdrew this job. A collision
            # found above still goes through the normal revocation path.
            if self.state.jobs.get('local')==token:self.state.jobs.pop('local')
            return
        if result.get('diagnostic'):
            grid=self.job_grids['coverage'] if result['diagnostic']['stage']=='coverage' else self.job_grids['collision']
            diagnostic=enrich(result['diagnostic'],grid,[0.,0.,0.],token['started'])
        diag_stage=(result.get('diagnostic') or {}).get('stage')
        if (kind=='local' and not result.get('ok') and not current_sweep_blocked
                and not retry_from_current and diag_stage!='start' and not result.get('restart_required')):
            # Non-start local failure (optimizer failure or future-horizon sweep
            # clipping a newly observed obstacle): hold zero immediately and
            # replan globally; escalate to blocked if persistent (>= 2.5 s).
            if self.local_opt_fail_since is None:self.local_opt_fail_since=now
            self.need_global=True
            if now-self.local_opt_fail_since<2.5:
                retry_from_current=True
            else:
                current_sweep_blocked=True
        elif (kind=='global' and not result.get('ok') and self.path
                and self.session.get('desired')=='preview'
                and diag_stage!='start' and not result.get('restart_required')):
            # Mid-mission non-start global replan failure (e.g. transient dynamic
            # obstacle near goal or arc): hold zero and retry every 0.4 s for up
            # to 2.5 s before escalating to no_route. Keep its timer independent
            # of local MPPI so stale-path local runs cannot reset it.
            self.control_proposal=None
            if self.global_replan_fail_since is None:self.global_replan_fail_since=now
            if now-self.global_replan_fail_since<2.5:
                retry_from_current=True
            else:
                self.global_replan_fail_since=None
        failure_state='no_route' if kind=='global' else 'preview_blocked'
        if retry_from_current:failure_state='preview_stale'
        reason_text=result.get('reason','')
        if not result.get('ok'):
            summary=self._log_failure(kind,failure_state,reason_text,diagnostic)
            if summary and failure_state in ('preview_blocked','no_route'):
                reason_text=f'{reason_text} {summary}' if reason_text else summary
        accepted=self.state.finish(token,now,dict(state=failure_state,reason=reason_text,path_valid=bool(self.path),local_trajectory_valid=False,diagnostic=diagnostic),
                                   current_sweep_blocked=current_sweep_blocked)
        if not accepted:
            if kind=='local':
                self.local_candidate=[];self.local_transform=None;self.local_stamp=None;self.publish_path('local_trajectory',[])
            return
        if not result.get('ok'):
            self.completed_command=self.session['command_id']
            if kind=='global':
                self.control_proposal=None
                self.need_global=False
                self.next_global_retry=now+(.4 if retry_from_current else 2.)
                if retry_from_current:
                    self.state.local_result_at=None;self.state.local_valid_until=None
            elif retry_from_current:
                self.state.local_result_at=None;self.state.local_valid_until=None
            elif (result.get('diagnostic') or {}).get('stage')!='start' and self.replanner.update(now,True):
                self.need_global=True
            self.local_candidate=[];self.local_transform=None;self.local_stamp=None;self.publish_path('local_trajectory',[]);return
        ns=str(self.get_clock().now().nanoseconds)
        if kind=='global':
            self.global_replan_fail_since=None
            self.path=result['path'];self.path_stamp=ns;self.need_global=False;self.next_global_retry=None;self.completed_command=self.session['command_id']
            self.state.result.update(path_valid=True,state='path_ready',path_stamp_ns=ns,reason='全局路线已更新，已结合历史地图与近期障碍；实时覆盖单独检查')
            self.state.reason=self.state.result['reason']
            self.publish_path('path',self.path,ns)
        else:
            self.local_opt_fail_since=None
            enough=result['coverage_sufficient'];self.local_candidate=result['trajectory'];self.local_transform=copy.deepcopy(token['transform']);self.local_stamp=ns
            controls=result.get('controls',[])
            selected=select_control(controls,self.profile['motion']) if controls else None
            if selected is not None:self.control_proposal=dict(id=token['id'],at=now,input_stamp=token['input_stamp'],epoch=self.state.epoch,control=selected)
            self.state.result.update(state='preview_ready',local_trajectory_valid=True,coverage_sufficient=enough,local_stamp_ns=ns,preview_basis='map_plus_recent_points',compute_ms=result.get('elapsed_ms'),
                reason='地图与近期障碍检查通过；完整实时覆盖已验证；仅预览' if enough else '地图与近期障碍检查通过；前方感知覆盖有限，仅作绕障预览')
            self.state.reason=self.state.result['reason']
            self.publish_path('local_trajectory',self.local_candidate,ns)
            off_path=bool(self.path and self.prior_pose and min(math.dist(planar(self.prior_pose)[:2],q[:2]) for q in self.path)>.25)
            blocked=result.get('reference_blocked',False) or off_path or math.dist(self.local_candidate[0][:2],self.local_candidate[-1][:2])<.02
            if self.replanner.update(now,blocked):self.need_global=True
    def submit_compute(self,fn,*args):
        self.future=self.pool.submit(fn,*args)
        def wake(_):
            if not self.closing:self.compute_guard.trigger()
        self.future.add_done_callback(wake)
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
        return (value['state'],value['path_valid'],value['local_trajectory_valid'],value['reason'],value['local_valid_until'],self.session['desired'],self.preparation_error)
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

    def assemble_local(self,now):
        # Keep the rolling costmap on the saved map's axes AND cell boundaries.
        # Rotating historical cells into the odometry grid enlarged obstacles
        # a second time and could mark a globally clear starting rig as blocked.
        r=self.grid['resolution'];n=math.ceil(self.profile['observation']['window_m']/r);p=planar(self.prior_pose)
        origin=[o+(math.floor((v-o)/r+1e-9)-n//2)*r for v,o in zip(p[:2],self.grid['origin'][:2])]
        local=fast_resample_prior(self.grid,origin,n,r,[0.,0.,0.])
        _,covered=self.volume.projected(now,self.base_pose)
        obs=self.volume.grid
        obsgrid=dict(width=obs.shape[0],height=obs.shape[1],resolution=obs.resolution,origin=obs.origin,cells=b'')
        inverse=to_local([0.,0.,0.],self.transform)
        coverage=fast_resample_prior(dict(obsgrid,cells=bytes(0 if v else 255 for v in covered)),origin,n,r,inverse);coverage.update(coverage=True,has_free=any(covered))
        if self.direct_obstacles is not None and self.direct_obstacles.has_updates:
            occupied=self.direct_obstacles.slice_local(origin,n,now)
            evidence=self.direct_obstacles.evidence();ev_transform=[0.,0.,0.]
        else:
            occupied=self.volume.preview_projected(now,self.base_pose)
            occupied=fast_resample_prior(dict(obsgrid,cells=occupied),origin,n,r,inverse)['cells']
            evidence=self.volume.evidence();ev_transform=inverse
        prior_cells=local['cells'];local=merge_observation(local,occupied)
        local.update(prior_cells=prior_cells,live_cells=occupied,observation_evidence=evidence,evidence_transform=ev_transform)
        self.local_grid=local;self.coverage_grid=coverage;self.grid_stamp=self.consumed_ns
        self.publish_grid('local_costmap',local,'walker_prior_map');self.publish_grid('coverage',coverage,'walker_prior_map')
    def localization_valid(self):
        loc=read(self.runtime/'localization-status.json',{})
        return matches_localization(self.session,loc) and loc.get('valid') is True and loc.get('state')=='localized' and -.1<=time.time()-loc.get('updated_at',0)<=1.5
    def update(self):
        self.sync_session()
        if self.stop_requested:return
        had_geometry_error=self.geometry_error is not None
        self.consume_pair()
        now=self.now();localized=self.localization_valid()
        if self.geometry_error:raise ValueError(self.geometry_error)
        if had_geometry_error:
            self.state.reason='定位与姿态已恢复，等待重新规划'
            if self.session['desired'] in ('plan','preview'):self.need_global=True
        radius=max(math.hypot(*v) for v in footprint(self.profile))
        if self.local_candidate and not transform_compatible(self.local_transform,self.transform,radius,self.grid['resolution']):
            shift=math.inf if self.local_transform is None or self.transform is None else (
                math.hypot(self.local_transform[0]-self.transform[0],self.local_transform[1]-self.transform[1])
                +2*radius*abs(math.sin(wrap(self.local_transform[2]-self.transform[2])/2)))
            still_clear=False
            if shift<=.05 and self.prior_pose is not None and self.state.fresh(now):
                if self.volume is not None and self.volume.grid is not None and self.grid_stamp!=self.consumed_ns:
                    self.assemble_local(now)
                if self.local_grid is not None:
                    still_clear=check_sweep([planar(self.prior_pose)]+self.local_candidate,self.local_grid,self.profile)['valid']
            if still_clear:
                # Small localization adjustment kept the active short segment
                # collision-free on the latest grid; keep moving smoothly while
                # in-flight pre-correction jobs are still rejected on collect().
                self.local_transform=copy.deepcopy(self.transform)
            else:
                # A larger or unsafe correction invalidates the active forecast
                # immediately and triggers a clean replan at zero speed.
                self.state.invalidate('定位修正超过预览容差，重新规划');self.clear()
                self.need_global=self.session['desired'] in ('plan','preview')
        old_epoch=self.state.epoch;self.state.observe(now,self.pose_stamp,self.cloud_stamp,localized)
        if old_epoch!=self.state.epoch:
            self.clear()
            if self.session['desired'] in ('plan','preview'):self.need_global=True
        if self.preparation is not None and self.preparation.done():
            prepared=self.preparation;self.preparation=None
            try:self.primitive=prepared.result()
            except Exception as exc:
                self.preparation_error='运动基元准备失败，请停止预览后重试：'+str(exc)
                raise ValueError(self.preparation_error) from exc
        # Recheck completed local work on the newest obstacle snapshot. Both
        # assembly and collision checks count against the acceptance deadline.
        if self.state.fresh(self.now()) and self.volume is not None and self.volume.grid is not None and self.grid_stamp!=self.consumed_ns:
            self.assemble_local(self.now())
        speed_unavailable=self.velocity is None
        if speed_unavailable and self.job and self.job.get('kind')=='local':
            self.withdrawn_local_job=self.job.get('id')
        now=self.now();self.collect(now)
        now=self.now()
        if self.state.profile['missing'] or not self.state.fresh(now) or self.session['desired']=='paused' or not self.goal or not self.primitive:return
        if speed_unavailable and self.path and self.session['desired']=='preview':
            prior=self.state.result.get('state')
            if prior not in ('preview_blocked','no_route','goal_reached'):
                self.state.result.update(state='preview_stale',local_trajectory_valid=False,reason=HISTORY_WAIT)
                self.state.reason=HISTORY_WAIT;self.control_proposal=None
                if self.local_candidate or self.local_stamp:self.publish_path('local_trajectory',[])
                self.local_candidate=[];self.local_transform=None;self.local_stamp=None
        if self.future is not None:return
        goal=[self.goal['x'],self.goal['y'],self.goal['yaw']]
        if self.prior_pose and arrived(planar(self.prior_pose),goal,self.profile['motion']):
            self.need_global=False;self.local_candidate=[];self.local_transform=None;self.local_stamp=None
            self.state.result.update(state='goal_reached',path_valid=bool(self.path),local_trajectory_valid=False,reason='实测位姿已在终点位置和朝向容差内；仅预览')
            self.state.reason=self.state.result['reason'];self.publish_path('local_trajectory',[]);return
        if self.session['desired']=='preview' and self.next_global_retry is not None and now>=self.next_global_retry:
            self.need_global=True;self.next_global_retry=None
        if self.need_global:
            self.job=self.state.begin('global',now)
            if self.job is None:return
            grid=self.grid
            # Every global request, including the first, uses a fresh temporary
            # obstacle overlay. The saved grid and final goal remain unchanged.
            if self.direct_obstacles is not None and self.direct_obstacles.has_updates:
                grid=self.direct_obstacles.overlay_global(self.grid,now)
            elif self.volume.grid is not None:
                obs=self.volume.grid;live=dict(width=obs.shape[0],height=obs.shape[1],resolution=obs.resolution,origin=obs.origin,cells=self.volume.preview_projected(now,self.base_pose))
                grid=overlay_recent(self.grid,live,self.transform)
            self.job_grids=dict(collision=grid)
            job=self.job_input('plan',grid,planar(self.prior_pose),goal)
            self.submit_compute(self.global_compute,job,grid);return
        # The 50 ms timer and single in-flight future already bound the work.
        # A second 100 ms throttle quantizes to 150 ms under timer jitter and
        # can leave a 200 ms command without a fresh successor.
        if self.session['desired']!='preview' or not self.path or speed_unavailable or self.global_replan_fail_since is not None:return
        self.last_local=now
        if self.local_grid is None:return
        p=planar(self.prior_pose);local=self.local_grid;coverage=self.coverage_grid
        reference=local_reference(self.path,p,[0.,0.,0.],self.profile['observation']['window_m']/2-max(math.hypot(*v) for v in footprint(self.profile)))
        self.job=self.state.begin('local',self.now())
        if self.job is None:return
        self.job['transform']=copy.deepcopy(self.transform)
        self.job['start_pose']=list(p)
        self.job_grids=dict(collision=local,coverage=coverage)
        # Keep the acceptance token identical to the stored epoch token.
        self.state.jobs['local']=copy.deepcopy(self.job)
        job=self.job_input('local',local,p,goal);job.update(path=reference,velocity=self.velocity)
        self.submit_compute(self.local_compute,job,local,coverage)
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
        if self.preparation is not None and not self.preparation.done():value.update(state='preparing',reason='正在准备该尺寸和转弯半径对应的运动基元')
        if self.preparation_error:value.update(state='error',reason=self.preparation_error,path_valid=False,local_trajectory_valid=False)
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
        if self.future:
            try:self.future.result(timeout=3.)
            except Exception:pass
        self.native.close();self.pool.shutdown(wait=False,cancel_futures=True)
        if rclpy.ok():self.publish_status()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',default=str(ROOT));parser.add_argument('--nav-session-id',required=True);parser.add_argument('--backend',choices=('legacy','nav2'),default='legacy');args=parser.parse_args()
    stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    rclpy.init(args=['--ros-args','--disable-rosout-logs','--disable-external-lib-logs'],signal_handler_options=SignalHandlerOptions.NO);node=None
    try:
        if args.backend == 'nav2':
            from .native_navigation import NativeNavigation
            node = NativeNavigation(args)
        else:
            node = Navigation(args)
        while rclpy.ok() and not stopping and not node.stop_requested:rclpy.spin_once(node,timeout_sec=.1)
    finally:
        if node is not None:node.close();node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':main()
