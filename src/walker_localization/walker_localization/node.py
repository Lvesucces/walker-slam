#!/usr/bin/env python3
"""Read-only sensor subscriber with bounded background prior-map registration."""
import argparse
from array import array
from collections import deque
import copy
import json
import math
from pathlib import Path
import shutil
import signal
import sys
import time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseStamped,TransformStamped
from nav_msgs.msg import Odometry,Path as RosPath,OccupancyGrid
from visualization_msgs.msg import Marker,MarkerArray
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String,Header
from walker_mapping.pairing import PairQueue
from .core import Tracker,multiply,quaternion,rigid
from .worker import Worker

ROOT=Path('/mnt/walker-slam')
sys.path.insert(0,str(ROOT/'scripts'))
from .ros_support import xyz,transform_cloud,load_reference,pcd_bytes


def atomic(path,data):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False));temp.replace(path)


def pose_matrix(p):
    x,y,z,w=p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w
    if abs(x*x+y*y+z*z+w*w-1)>.01:raise ValueError('Invalid quaternion')
    t=[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),p.position.x,
       2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),p.position.y,
       2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y),p.position.z,0,0,0,1]
    if not rigid(t):raise ValueError('Invalid pose')
    return t


def set_pose(p,t):
    p.position.x,p.position.y,p.position.z=t[3],t[7],t[11]
    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=quaternion(t)


class Localization(Node):
    def __init__(self,args):
        super().__init__('walker_localization',namespace='/walker_slam',enable_rosout=False)
        self.root=Path(args.root);self.session_id=args.session_id;self.map_id=args.map_id;self.fingerprint=args.map_fingerprint
        self.runtime=self.root/'.runtime';self.runtime.mkdir(parents=True,exist_ok=True)
        self.config=yaml.safe_load((self.root/'config/localization.yaml').read_text())
        self.tracker=Tracker(self.config['input_timeout'],self.config['correction_timeout'],self.config['confirmations'])
        self.pairs=PairQueue();self.scans=deque(maxlen=8);self.last_buffer=-1.;self.last_pair=None;self.last_job_stamp=-1
        self.last_job_time=-1.;self.last_path=-1.;self.path=RosPath();self.was_valid=False;self.last_reset=None;self.observed_generation=0
        self.entry,self.reference,self.grid,pcd=load_reference(self.root,self.map_id,self.fingerprint)
        cache_root=self.root/'cache/localization';cache_root.mkdir(parents=True,exist_ok=True)
        self.cache=cache_root/(self.fingerprint+'-v1');self.cache.mkdir(exist_ok=True)
        others=sorted((p for p in cache_root.iterdir() if p.is_dir() and p!=self.cache and not p.is_symlink()),key=lambda p:p.stat().st_mtime)
        def size():return sum(p.stat().st_size for p in cache_root.glob('*/*') if p.is_file())
        for old in others:
            if size()+len(pcd)<self.config['cache_quota_bytes']:break
            shutil.rmtree(old)
        self.reference_path=self.cache/'reference.pcd';self.reference_path.write_bytes(pcd)
        binary=ROOT/'install/walker_localization/lib/walker_localization/walker_register'
        self.worker=Worker(binary,self.runtime/'localization-work',self.config['worker_timeout'])
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_pub=self.create_publisher(PointCloud2,'localization/reference_cloud',latched)
        self.grid_pub=self.create_publisher(OccupancyGrid,'localization/reference_grid',latched)
        self.cloud_pub=self.create_publisher(PointCloud2,'localization/cloud',1)
        self.pose_pub=self.create_publisher(PoseStamped,'localization/pose',1)
        self.path_pub=self.create_publisher(RosPath,'localization/path',latched)
        self.marker_pub=self.create_publisher(MarkerArray,'localization/markers',1)
        self.status_pub=self.create_publisher(String,'localization/status',1)
        self.tf_pub=self.create_publisher(TFMessage,'tf',10)
        self.static_pub=self.create_publisher(TFMessage,'tf_static',latched)
        self.create_subscription(Odometry,'odom',self.odom,20)
        self.create_subscription(PointCloud2,'cloud_registered',self.cloud,QoSProfile(depth=2,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(.04,self.tick);self.create_timer(.5,self.publish_status)
        self.extrinsic=yaml.safe_load((self.root/'config/fastlio.yaml').read_text())['/**']['ros__parameters']['mapping']
        if not np.allclose(self.extrinsic['extrinsic_R'],np.eye(3).reshape(-1)):raise ValueError('Extrinsic rotation needs an audit')
        self.lidar_transform=[1.,0,0,self.extrinsic['extrinsic_T'][0],0,1.,0,self.extrinsic['extrinsic_T'][1],0,0,1.,self.extrinsic['extrinsic_T'][2],0,0,0,1.]
        if not rigid(self.lidar_transform):raise ValueError('Invalid lidar extrinsic')
        t=self.tf(self.lidar_transform,'walker_imu','walker_lidar',self.get_clock().now().to_msg());self.static_pub.publish(TFMessage(transforms=[t]))
        self.reference.header.stamp=self.grid.header.stamp=self.get_clock().now().to_msg()
        self.ref_pub.publish(self.reference);self.grid_pub.publish(self.grid);self.clear();self.publish_status()

    def epoch(self):
        try:
            record=json.loads((self.runtime/'fastlio.json').read_text())
            actual=Path('/proc')/str(record['pid'])/'stat'
            if actual.read_text().split(') ',1)[1].split()[19]!=record['start']:return None
            return str((record['pid'],record['start'],record['token']))
        except (OSError,ValueError,KeyError,IndexError):return None

    def odom(self,msg):
        if msg.header.frame_id=='walker_map' and msg.child_frame_id=='walker_imu':self.pairs.pose(self.stamp(msg),msg)

    @staticmethod
    def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

    def cloud(self,msg):
        if msg.header.frame_id!='walker_map':return
        stamp=self.stamp(msg)
        if self.pairs.last>=0 and stamp<self.pairs.last-500000000:
            self.tracker.invalidate('clock_reset');self.pairs=PairQueue();self.scans.clear();self.last_job_stamp=-1
        self.pairs.cloud(stamp,msg)

    def tf(self,t,parent,child,stamp):
        msg=TransformStamped();msg.header.frame_id=parent;msg.header.stamp=stamp;msg.child_frame_id=child
        msg.transform.translation.x,msg.transform.translation.y,msg.transform.translation.z=t[3],t[7],t[11]
        msg.transform.rotation.x,msg.transform.rotation.y,msg.transform.rotation.z,msg.transform.rotation.w=quaternion(t)
        return msg

    def clear(self):
        marker=Marker();marker.action=Marker.DELETEALL;self.marker_pub.publish(MarkerArray(markers=[marker]))
        cloud=PointCloud2();cloud.header.frame_id='walker_prior_map';cloud.header.stamp=self.get_clock().now().to_msg();cloud.height=1
        self.cloud_pub.publish(cloud)
        self.path=RosPath();self.path.header=cloud.header;self.path_pub.publish(self.path);self.last_path=-1.

    def synchronized_generation(self):
        if self.observed_generation!=self.tracker.generation:
            self.worker.cancel();self.scans.clear();self.clear();self.last_job_stamp=-1
            self.observed_generation=self.tracker.generation

    def tick(self):
        now=time.monotonic()
        try:
            reset=json.loads((self.runtime/'localization-reset.json').read_text())
            if reset.get('session_id')==self.session_id and reset.get('id')!=self.last_reset:
                self.last_reset=reset['id'];self.tracker.invalidate('requested_relocalization')
        except (OSError,ValueError,KeyError):pass
        epoch=self.epoch()
        if epoch is None:
            if self.tracker.transform is not None or self.worker.busy:self.tracker.invalidate('estimator_stopped')
        elif self.tracker.epoch is not None and epoch!=self.tracker.epoch:
            self.tracker.invalidate('estimator_restarted');self.tracker.epoch=epoch;self.pairs=PairQueue()
        self.tracker.status(now);self.synchronized_generation()
        result=self.worker.take()
        if result is not None:
            output,metadata=result
            self.tracker.accept(output,metadata['stamp'],metadata['generation'],now,metadata['sample_time'])
            self.synchronized_generation()
        pair=self.pairs.pop()
        if pair is not None and epoch is not None:
            cloud,odom=pair;stamp=self.stamp(cloud)
            age=(self.get_clock().now().nanoseconds-stamp)*1e-9
            if not -.5<=age<=self.config['input_timeout']:
                self.tracker.invalidate('sensor_timestamp_stale');self.synchronized_generation();return
            try:
                points=xyz(cloud);local_pose=pose_matrix(odom.pose.pose)
            except (ValueError,TypeError):
                self.tracker.invalidate('invalid_sensor_data');self.synchronized_generation();return
            self.tracker.observe(stamp,epoch,now);self.synchronized_generation()
            self.last_pair=(cloud,local_pose);state=self.tracker.status(now)
            if state['valid']:self.publish_current(cloud,local_pose,state,now)
            if now-self.last_buffer>=.2:
                self.scans.append((now,stamp,points));self.last_buffer=now
            while self.scans and now-self.scans[0][0]>self.config['submap_seconds']:self.scans.popleft()
        state=self.tracker.status(now)
        if self.was_valid and not state['valid']:self.clear()
        self.was_valid=state['valid']
        if epoch is not None and self.scans and not self.worker.busy and now-self.last_job_time>=self.config['match_interval']:
            sample_time,stamp,_=self.scans[-1]
            if stamp<=self.last_job_stamp or now-sample_time>self.config['input_timeout']:return
            if not state['valid'] and len(self.scans)<4:return
            scans=tuple(row[2] for row in self.scans);limit=self.config['submap_max_points']
            def prepare_submap():
                # Arrays belong to received messages and are never mutated. Hold
                # this bounded snapshot while ROS keeps accepting newer scans.
                points=np.concatenate(scans)
                _,indices=np.unique(np.floor(points/.12).astype(np.int32),axis=0,return_index=True)
                points=points[indices]
                if len(points)>limit:points=points[::math.ceil(len(points)/limit)]
                if len(points)<200:raise ValueError('insufficient_points')
                return pcd_bytes(points)
            guess=self.tracker.transform
            if guess is None and self.tracker.confirmed>=self.tracker.confirmations:
                guess=self.tracker.candidate
            self.worker.start(prepare_submap,self.reference_path,str(self.cache/'target'),guess,
                stamp%4294967295,dict(stamp=stamp,generation=self.tracker.generation,sample_time=sample_time))
            self.last_job_time=now;self.last_job_stamp=stamp

    def publish_current(self,cloud,local_pose,state,now):
        t=self.tracker.transform;pose=multiply(multiply(t,local_pose),self.lidar_transform)
        current=transform_cloud(cloud,t);self.cloud_pub.publish(current)
        msg=PoseStamped();msg.header=current.header;set_pose(msg.pose,pose);self.pose_pub.publish(msg)
        self.tf_pub.publish(TFMessage(transforms=[self.tf(t,'walker_prior_map','walker_map',cloud.header.stamp)]))
        marker=Marker();marker.header=msg.header;marker.ns='walker_localization';marker.id=0;marker.type=Marker.ARROW;marker.action=Marker.ADD
        marker.pose=msg.pose;marker.scale.x=.6;marker.scale.y=.1;marker.scale.z=.1
        marker.color.a=1.;marker.color.g=1.;marker.color.r=.9 if state['state']=='degraded' else .1;marker.lifetime.sec=1
        self.marker_pub.publish(MarkerArray(markers=[marker]))
        if now-self.last_path>=.5:
            self.path.header=msg.header;self.path.poses.append(msg);self.path.poses=self.path.poses[-2000:];self.path_pub.publish(self.path);self.last_path=now

    def publish_status(self):
        state=self.tracker.status(time.monotonic())
        if self.was_valid and not state['valid']:self.clear();self.was_valid=False
        payload=dict(state,map_id=self.map_id,map_fingerprint=self.fingerprint,session_id=self.session_id,
            updated_at=time.time(),worker_busy=self.worker.busy,reference_points=self.entry['points'],scope='lidar_pose')
        atomic(self.runtime/'localization-status.json',payload)
        self.status_pub.publish(String(data=json.dumps(payload,ensure_ascii=False,allow_nan=False)))

    def close(self):
        self.worker.cancel();self.worker.join(2);self.tracker.invalidate('stopped')
        if rclpy.ok():
            self.clear();self.publish_status()
            # Let reliable final clears reach the bridge before lifecycle stops it.
            # Bound total wait even if a subscriber disappears during shutdown.
            from rclpy.duration import Duration
            deadline=time.monotonic()+.5
            for publisher in (self.cloud_pub,self.path_pub,self.marker_pub,self.status_pub):
                remaining=deadline-time.monotonic()
                if remaining>0:publisher.wait_for_all_acked(Duration(seconds=remaining))
            time.sleep(.15)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',default=str(ROOT));parser.add_argument('--map-id',required=True)
    parser.add_argument('--map-fingerprint',required=True);parser.add_argument('--session-id',required=True);args=parser.parse_args()
    # Default rclpy handlers close the context before finally can invalidate views.
    # Receive stop requests here, finish publishing, and only then close ROS.
    stopping=False
    def request_stop(*_):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGINT,request_stop);signal.signal(signal.SIGTERM,request_stop)
    rclpy.init(args=['--ros-args','--disable-rosout-logs','--disable-external-lib-logs'],signal_handler_options=SignalHandlerOptions.NO);node=None
    try:
        node=Localization(args)
        while rclpy.ok() and not stopping:rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:pass
    except Exception as exc:
        root=Path(args.root);(root/'.runtime').mkdir(parents=True,exist_ok=True)
        atomic(root/'.runtime/localization-status.json',dict(valid=False,state='error',reason=str(exc),session_id=args.session_id,
            map_id=args.map_id,updated_at=time.time()))
        raise
    finally:
        if node is not None:node.close();node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':main()
