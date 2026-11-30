#!/usr/bin/env python3
"""Read-only deployment evidence; never starts, stops, or commands the robot."""
import argparse
import hashlib
import json
from pathlib import Path
import time

from lifecycle import Manager
from navigation_runtime import status


def preview_publishers(node):
    if ('preview','/walker_slam/navigation') not in node.get_node_names_and_namespaces():return []
    return node.get_publisher_names_and_types_by_node('preview','/walker_slam/navigation')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--root',type=Path,default=Path('/mnt/walker-slam'))
    parser.add_argument('--baseline',type=Path)
    parser.add_argument('--require-unconfigured',action='store_true')
    args=parser.parse_args();root=args.root;result={};failures=[]
    manager=Manager();current=status(root,manager)
    result['navigation']={k:current.get(k) for k in ('state','running','missing','execution_available','path_valid','local_trajectory_valid','nav_revision','nav_session_id')}
    if current.get('execution_available') is not False:failures.append('Actuation was advertised')
    if args.require_unconfigured and (not current.get('running') or current.get('state')!='geometry_unconfigured' or current.get('path_valid') or current.get('local_trajectory_valid')):
        failures.append('Expected a running, explicitly unconfigured preview')
    if args.baseline:
        before=json.loads(args.baseline.read_text());changed=[]
        for name,digest in before['files'].items():
            path=root/name
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=digest:changed.append(name)
        result['baseline_files']={'count':len(before['files']),'changed':changed}
        if changed:failures.append('Original map or protected file changed')
        processes={}
        for name,record in before['processes'].items():
            path=root/'.runtime'/(name+'.json')
            same=path.is_file() and json.loads(path.read_text())==record
            processes[name]={'same_ownership':same,'running':bool(manager.running(name))}
            if not same or not processes[name]['running']:failures.append(name+' ownership changed or stopped')
        result['protected_processes']=processes
    import rclpy
    rclpy.init(args=['--ros-args','--disable-rosout-logs'])
    node=rclpy.create_node('navigation_readonly_verification',enable_rosout=False)
    try:
        deadline=time.monotonic()+3
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
        pubs=preview_publishers(node)
        allowed={'/walker_slam/navigation/'+name for name in ('map','global_costmap','local_costmap','obstacles','coverage','path','local_trajectory','footprint','goal','status')}
        names={name for name,_ in pubs};result['preview_publishers']=sorted(names)
        internal=set()
        if current.get('backend') == 'nav2':
            prefix='/walker_slam/navigation/native/'
            internal={prefix+k for k in ('static_map','global_obstacles','local_obstacles','tf','tf_static','odom')}
        unexpected=names-allowed-internal-{'/parameter_events'}
        if unexpected:failures.append('Unexpected preview publisher: '+', '.join(sorted(unexpected)))
        if args.require_unconfigured and not allowed.issubset(names):failures.append('Preview outputs missing')
    finally:node.destroy_node();rclpy.try_shutdown()
    result['failures']=failures;result['ok']=not failures
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return int(bool(failures))


if __name__=='__main__':raise SystemExit(main())
