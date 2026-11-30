#!/usr/bin/env python3
"""Exercise production SIGINT stop and observe clears on an isolated DDS domain."""
import argparse
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Path as RosPath
from visualization_msgs.msg import MarkerArray,Marker
from std_msgs.msg import String
import lifecycle
from localization_maps import inspect_map


def main():
    parser=argparse.ArgumentParser();parser.add_argument('map_id');args=parser.parse_args()
    if int(os.environ.get('ROS_DOMAIN_ID','0'))==0:raise RuntimeError('Requires an isolated ROS_DOMAIN_ID')
    root=Path('/mnt/walker-slam')
    with tempfile.TemporaryDirectory(prefix='localization-stop-check-',dir=root/'.runtime') as directory:
        work=Path(directory);(work/'config').mkdir();(work/'scripts').mkdir()
        for name in ('fastlio.yaml','localization.yaml'):shutil.copyfile(root/'config'/name,work/'config'/name)
        shutil.copyfile(root/'scripts/supervise.py',work/'scripts/supervise.py')
        shutil.copytree(root/'data/maps'/args.map_id,work/'data/maps'/args.map_id)
        entry=inspect_map(work,args.map_id);lifecycle.ROOT=work
        manager=lifecycle.Manager(work/'.runtime',work/'logs')
        rclpy.init();observer=Node('walker_stop_verifier',enable_rosout=False)
        messages={'cloud':[],'path':[],'markers':[],'status':[]}
        for name,kind in (('cloud',PointCloud2),('path',RosPath),('markers',MarkerArray),('status',String)):
            observer.create_subscription(kind,'/walker_slam/localization/'+name,lambda m,n=name:messages[n].append(m),10)
        try:
            manager.start('localization',[sys.executable,'-m','walker_localization.node','--root',str(work),
                '--map-id',args.map_id,'--map-fingerprint',entry['fingerprint'],'--session-id','isolated-stop'])
            until=time.monotonic()+10
            while not messages['status'] and time.monotonic()<until:rclpy.spin_once(observer,timeout_sec=.05)
            if not messages['status']:raise AssertionError('No status from real localization process')
            # Require a new stopped status and clears after the actual group SIGINT.
            for rows in messages.values():rows.clear()
            errors=[]
            def stop():
                try:manager.stop('localization')
                except BaseException as exc:errors.append(exc)
            thread=threading.Thread(target=stop);thread.start();until=time.monotonic()+12
            while time.monotonic()<until:
                rclpy.spin_once(observer,timeout_sec=.03)
                stopped=any(json.loads(m.data).get('reason')=='stopped' for m in messages['status'])
                cleared=bool(messages['cloud'] and messages['cloud'][-1].width==0 and messages['path'] and not messages['path'][-1].poses
                    and messages['markers'] and any(m.action==Marker.DELETEALL for m in messages['markers'][-1].markers))
                if not thread.is_alive() and stopped and cleared:break
            thread.join(timeout=1)
            report=dict(stopped_status=stopped,display_cleared=cleared,process_stopped=not manager.running('localization'),errors=[str(e) for e in errors])
            print(json.dumps(report))
            if errors or thread.is_alive() or not all(report[k] for k in ('stopped_status','display_cleared','process_stopped')):
                raise AssertionError('Production SIGINT did not deliver final invalidation/clear: '+str(report))
        finally:
            manager.stop('localization');observer.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
