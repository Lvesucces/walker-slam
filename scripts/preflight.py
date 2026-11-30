#!/usr/bin/env python3
"""Read-only live guard: actual driver layout, IMU magnitude, and existing TF."""
import json
import math
import pathlib
import time
import yaml
import numpy as np
import rclpy
from sensor_msgs.msg import Imu,PointCloud2
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy

ROOT=pathlib.Path('/mnt/walker-slam')
def select_extrinsic(live,saved,expected):
    selected=live if live is not None else saved
    if selected is None:raise ValueError('No measured calibration evidence')
    if not np.allclose(selected['translation'],expected['translation'],atol=1e-6):raise ValueError('measured/config extrinsic translation mismatch')
    q=np.array(selected['quaternion']);e=np.array(expected['quaternion'])
    if not (np.allclose(q,e,atol=1e-6) or np.allclose(q,-e,atol=1e-6)):raise ValueError('measured/config rotation mismatch')
    return selected

def main():
    config=yaml.safe_load((ROOT/'config/fastlio.yaml').read_text())['/**']['ros__parameters']['mapping']
    rclpy.init();n=rclpy.create_node('walker_preflight',enable_rosout=False)
    found={};acc=[]
    def tf(m):
        for t in m.transforms:
            if t.header.frame_id=='imu' and t.child_frame_id=='lidar':
                v=t.transform.translation;q=t.transform.rotation
                found['extrinsic']={'translation':[v.x,v.y,v.z],'quaternion':[q.x,q.y,q.z,q.w]}
    def cloud(m):
        expected=[('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('tag',16,2),('line',17,2),('timestamp',18,8)]
        found['layout_ok']=m.point_step==26 and not m.is_bigendian and [(f.name,f.offset,f.datatype) for f in m.fields]==expected
        found['lidar_frame']=m.header.frame_id
    def imu(m):
        acc.append(math.sqrt(m.linear_acceleration.x**2+m.linear_acceleration.y**2+m.linear_acceleration.z**2))
        found['imu_frame']=m.header.frame_id
    n.create_subscription(TFMessage,'/tf',tf,100)
    n.create_subscription(TFMessage,'/tf_static',tf,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    n.create_subscription(PointCloud2,'/livox/lidar',cloud,1)
    n.create_subscription(Imu,'/livox/imu',imu,20)
    end=time.monotonic()+8
    while time.monotonic()<end and not ('extrinsic'in found and found.get('layout_ok') and len(acc)>=100):rclpy.spin_once(n,timeout_sec=.1)
    n.destroy_node();rclpy.shutdown()
    assert found.get('layout_ok'),'no valid live packed cloud'
    assert len(acc)>=100 and .8<sum(acc)/len(acc)<1.2,'IMU not measured in expected g range'
    evidence=yaml.safe_load((ROOT/'config/extrinsics-evidence.json').read_text())
    live=found.get('extrinsic')
    e=select_extrinsic(live,evidence,dict(translation=config['extrinsic_T'],quaternion=[0.,0.,0.,1.]))
    found['extrinsic']=e
    found['extrinsic_source']='live /tf' if live else 'saved measured /tf; factory transform publisher currently absent'
    assert np.allclose(e['translation'],config['extrinsic_T'],atol=1e-6),'live/config extrinsic translation mismatch'
    assert np.allclose(e['quaternion'][:3],[0,0,0],atol=1e-6) and abs(abs(e['quaternion'][3])-1)<1e-6,'live extrinsic rotation changed'
    assert np.allclose(np.array(config['extrinsic_R']).reshape(3,3),np.eye(3)),'configuration rotation mismatch'
    assert found['lidar_frame']=='lidar' and found['imu_frame']=='livox_frame','sensor frame changed'
    found['imu_acc_norm']=sum(acc)/len(acc);found['checked_unix']=time.time()
    (ROOT/'.runtime/preflight-evidence.json').write_text(json.dumps(found,indent=2))
    print(json.dumps(found))

if __name__=='__main__':main()
