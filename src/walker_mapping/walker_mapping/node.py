#!/usr/bin/env python3
import hashlib
import json
import pathlib
import time
from array import array
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2,PointField
from nav_msgs.msg import OccupancyGrid,Odometry
from std_msgs.msg import Header,String
from std_srvs.srv import Trigger
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from .core import Grid,transform
from .pairing import PairQueue

ROOT=pathlib.Path('/mnt/walker-slam')
def stamp_ns(h):return h.stamp.sec*10**9+h.stamp.nanosec
def cloud_array(msg):
    offsets={f.name:f.offset for f in msg.fields}
    dtype=np.dtype({'names':['x','y','z','intensity'],'formats':['<f4']*4,'offsets':[offsets[x] for x in ('x','y','z','intensity')],'itemsize':msg.point_step})
    a=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,strides=(msg.row_step,msg.point_step))
    return np.column_stack([a[x].reshape(-1) for x in ('x','y','z','intensity')])

def make_cloud(points,header):
    m=PointCloud2();m.header=header;m.height=1;m.width=len(points);m.is_dense=True;m.is_bigendian=False
    m.fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z','intensity'))]
    m.point_step=16;m.row_step=16*m.width;m.data=array('B',np.asarray(points,dtype='<f4').tobytes());return m

def rotation(q):
    x,y,z,w=q.x,q.y,q.z,q.w
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

class Mapping(Node):
    def __init__(self):
        super().__init__('walker_map_products',namespace='/walker_slam',enable_rosout=False)
        self.config=yaml.safe_load((ROOT/'config/mapping.yaml').read_text())
        self.grid=Grid(**self.config)
        self.extrinsics=yaml.safe_load((ROOT/'config/fastlio.yaml').read_text())['/**']['ros__parameters']['mapping']
        self.pairs=PairQueue();self.header=None;self.snapshot=None
        self.received=0;self.last_receipt=time.monotonic();self.last_duration=0.
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cloud_pub=self.create_publisher(PointCloud2,'cloud_map',latched)
        self.grid_pub=self.create_publisher(OccupancyGrid,'grid_map',latched)
        self.diag_pub=self.create_publisher(String,'diagnostics',1)
        self.tf_pub=self.create_publisher(TFMessage,'tf_static',latched)
        self.create_subscription(Odometry,'odom',self.odom,20)
        self.create_subscription(PointCloud2,'cloud_registered',self.cloud,QoSProfile(depth=2,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_service(Trigger,'save',self.save)
        self.create_timer(.02,self.process_scan)
        self.create_timer(.5,self.publish)
        self.create_timer(2.,self.diagnostics)
        t=TransformStamped();t.header.frame_id='walker_imu';t.child_frame_id='walker_lidar';t.header.stamp=self.get_clock().now().to_msg()
        xyz=self.extrinsics['extrinsic_T'];t.transform.translation.x=xyz[0];t.transform.translation.y=xyz[1];t.transform.translation.z=xyz[2]
        # Live extrinsic audited as identity; refuse a changed matrix until quaternion conversion is supplied.
        if not np.allclose(np.array(self.extrinsics['extrinsic_R']).reshape(3,3),np.eye(3)):raise ValueError('static TF expects audited identity rotation')
        t.transform.rotation.w=1.;self.tf_pub.publish(TFMessage(transforms=[t]))

    def odom(self,msg):
        if msg.header.frame_id!='walker_map' or msg.child_frame_id!='walker_imu':return
        self.pairs.pose(stamp_ns(msg.header),msg)

    def cloud(self,msg):
        if msg.header.frame_id!='walker_map':return
        self.pairs.cloud(stamp_ns(msg.header),msg)

    def process_scan(self):
        pair=self.pairs.pop()
        if pair is not None:self.integrate(*pair)

    def integrate(self,msg,odom):
        begin=time.monotonic();key=stamp_ns(msg.header);p=odom.pose.pose
        # Actual lidar origin, not world origin or the IMU lever arm omitted.
        origin=transform(np.array([self.extrinsics['extrinsic_T']]),rotation(p.orientation),np.array([p.position.x,p.position.y,p.position.z]))[0]
        if self.grid.stamp is not None and key*1e-9<self.grid.stamp-.5:
            self.get_logger().error('Clock reset: restart complete project to clear estimator and map together')
            return
        if self.grid.update(cloud_array(msg),origin,key*1e-9):
            self.header=msg.header;self.received+=1;self.last_receipt=time.monotonic()
        self.last_duration=time.monotonic()-begin

    def publish(self):
        if self.header is None:return
        grid=OccupancyGrid();grid.header=self.header;grid.info.resolution=self.grid.resolution
        cells,origin=self.grid.cropped_occupancy()
        grid.info.height,grid.info.width=cells.shape
        grid.info.origin.position.x=origin[0];grid.info.origin.position.y=origin[1]
        grid.info.origin.orientation.w=1.;grid.info.map_load_time=self.header.stamp
        grid.data=array('b',cells.tobytes())
        points=self.grid.cloud();cloud=make_cloud(points,self.header)
        self.cloud_pub.publish(cloud);self.grid_pub.publish(grid)
        self.snapshot=(cloud,grid,points,cells)

    def diagnostics(self):
        self.diag_pub.publish(String(data=json.dumps(dict(scans=self.received,points=len(self.grid.voxels),grid_hz_target=2,
            integration_ms=round(self.last_duration*1000,2),stale_seconds=round(time.monotonic()-self.last_receipt,2),
            input_scans=self.pairs.received,queued_scans=len(self.pairs.ready),
            dropped_unpaired=self.pairs.dropped,loop_closure=False,ground_z=self.grid.ground_z,grid_origin=self.grid.origin))))

    def save(self,request,response):
        if self.snapshot is None:
            response.success=False;response.message='No published snapshot yet';return response
        cloud,grid,points,cells=self.snapshot
        directory=ROOT/'data/maps';directory.mkdir(parents=True,exist_ok=True)
        if sum(p.stat().st_size for p in directory.rglob('*') if p.is_file())>2*1024**3:
            response.success=False;response.message='Map save quota 2GiB reached';return response
        name=str(stamp_ns(cloud.header))+'-'+str(time.monotonic_ns())
        temp=directory/('.'+name);dest=directory/name;temp.mkdir()
        try:
            cloud_cdr=serialize_message(cloud);grid_cdr=serialize_message(grid)
            (temp/'cloud_map.cdr').write_bytes(cloud_cdr);(temp/'grid_map.cdr').write_bytes(grid_cdr)
            header=f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n'
            (temp/'map.pcd').write_bytes(header.encode()+np.asarray(points,dtype='<f4').tobytes())
            image=np.where(cells<0,205,np.where(cells>=50,0,254)).astype(np.uint8)
            (temp/'map.pgm').write_bytes(f'P5\n{grid.info.width} {grid.info.height}\n255\n'.encode()+np.flipud(image).tobytes())
            (temp/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=self.grid.resolution,origin=[grid.info.origin.position.x,grid.info.origin.position.y,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
            (temp/'manifest.json').write_text(json.dumps(dict(stamp_ns=stamp_ns(cloud.header),frame=cloud.header.frame_id,points=len(points),
                cloud_cdr_sha256=hashlib.sha256(cloud_cdr).hexdigest(),grid_cdr_sha256=hashlib.sha256(grid_cdr).hexdigest(),config=self.config),indent=2))
            temp.rename(dest);response.success=True;response.message=str(dest)
        except Exception as e:
            response.success=False;response.message=str(e)
        return response

def main():
    rclpy.init(args=['--ros-args','--disable-external-lib-logs','--disable-rosout-logs']);n=Mapping()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
