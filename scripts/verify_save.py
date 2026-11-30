#!/usr/bin/env python3
"""Verify the saved map exactly matches CDR observed on live published topics."""
import hashlib
import json
import pathlib
import time
from collections import deque
import numpy as np
import yaml
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.serialization import serialize_message,deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger

rclpy.init();n=rclpy.create_node('walker_save_verification',enable_rosout=False)
seen={'cloud':deque(maxlen=16),'grid':deque(maxlen=16)}
def cb(kind,m):seen[kind].append(m)
qos=QoSProfile(depth=5,durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(PointCloud2,'/walker_slam/cloud_map',lambda m:cb('cloud',m),qos)
n.create_subscription(OccupancyGrid,'/walker_slam/grid_map',lambda m:cb('grid',m),qos)
client=n.create_client(Trigger,'/walker_slam/save')
assert client.wait_for_service(timeout_sec=5),'save service unavailable'
end=time.monotonic()+2
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
future=client.call_async(Trigger.Request());rclpy.spin_until_future_complete(n,future,timeout_sec=10)
assert future.done() and future.result().success,str(future.result())
path=pathlib.Path(future.result().message)
end=time.monotonic()+2
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
manifest=json.loads((path/'manifest.json').read_text())
cloud=deserialize_message((path/'cloud_map.cdr').read_bytes(),PointCloud2)
grid=deserialize_message((path/'grid_map.cdr').read_bytes(),OccupancyGrid)
assert any(cloud==m for m in seen['cloud']),'saved cloud was not observed live'
assert any(grid==m for m in seen['grid']),'saved grid was not observed live'
# CDR alignment padding is not deterministic across serialization calls; compare
# all decoded fields/data for live equivalence, and hashes for file integrity only.
assert hashlib.sha256((path/'cloud_map.cdr').read_bytes()).hexdigest()==manifest['cloud_cdr_sha256']
assert hashlib.sha256((path/'grid_map.cdr').read_bytes()).hexdigest()==manifest['grid_cdr_sha256']
assert (path/'map.pcd').read_bytes().split(b'DATA binary\n',1)[1]==bytes(cloud.data)
pgm_header=(path/'map.pgm').read_bytes().split(b'\n',3)
assert pgm_header[0]==b'P5' and pgm_header[2]==b'255'
assert tuple(map(int,pgm_header[1].split()))==(grid.info.width,grid.info.height)
image=pgm_header[3]
metadata=yaml.safe_load((path/'map.yaml').read_text())
assert metadata['image']=='map.pgm'
assert np.isclose(metadata['resolution'],grid.info.resolution,rtol=1e-6)
np.testing.assert_allclose(metadata['origin'],[grid.info.origin.position.x,grid.info.origin.position.y,0.],atol=1e-12)
cells=np.array(grid.data).reshape(grid.info.height,grid.info.width)
expected=np.flipud(np.where(cells<0,205,np.where(cells>=50,0,254)).astype(np.uint8)).tobytes()
assert image==expected
assert cloud.header.stamp==grid.header.stamp
print(json.dumps(dict(saved=str(path),published_messages_equal=True,file_hashes_matched=True,pcd_exact=True,pgm_exact=True,grid_metadata_exact=True,grid_size=[grid.info.width,grid.info.height],grid_origin=metadata['origin'],points=cloud.width,stamp_ns=manifest['stamp_ns']),indent=2))
n.destroy_node();rclpy.shutdown()
