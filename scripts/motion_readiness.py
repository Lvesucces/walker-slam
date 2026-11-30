#!/usr/bin/env python3
"""Bounded discovery/subscription only. No controller clients or publishers."""
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from walker_navigation.readiness import evaluate_readiness

MARKER='MOTION_READINESS_JSON='
ROOT=Path('/mnt/walker-slam')
MESSAGE_PREFIX=Path('/opt/humanoid/install/hric_msgs')


def snapshots(root):
    from lifecycle import Manager
    from navigation_runtime import status,localization
    manager=Manager()
    try:
        nav=status(root,manager)
        loc=dict(localization(root,manager),running=manager.running('localization'))
        return nav,loc
    except (OSError,ValueError,KeyError,TypeError):return {},{}


def inspect(root=ROOT):
    root=Path(root);runtime=root/'.runtime';runtime.mkdir(parents=True,exist_ok=True)
    observation={}
    with (runtime/'motion-readiness.lock').open('a') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:observation={'error':'已有检测正在进行；本次不启动重复探测。'}
        else:
            try:
                env=dict(os.environ)
                env['LD_LIBRARY_PATH']=str(MESSAGE_PREFIX/'lib')+':'+env.get('LD_LIBRARY_PATH','')
                result=subprocess.run([sys.executable,'-B',str(root/'scripts/motion_readiness.py'),'--observe'],
                    capture_output=True,text=True,timeout=8,env=env)
                if result.returncode or len(result.stdout)>100000:raise ValueError('探测未能返回有效结果')
                payload=next(line[len(MARKER):] for line in reversed(result.stdout.splitlines()) if line.startswith(MARKER))
                observation=json.loads(payload,parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Invalid number')))
                if not isinstance(observation,dict):raise ValueError('探测格式无效')
            except subprocess.TimeoutExpired:observation={'error':'只读探测超时；执行仍锁定。'}
            except (OSError,ValueError,StopIteration):observation={'error':'只读探测不可用；执行仍锁定。'}
        nav,loc=snapshots(root)
        try:calibration=json.loads((root/'config/standing-calibration.json').read_text())
        except (OSError,ValueError):calibration=None
        return evaluate_readiness(observation,nav,loc,time.time(),calibration=calibration)


def collect_observation():
    """A transient ROS node, destroyed in finally even when message import fails."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    rclpy.init()
    node=Node('walker_motion_readiness_probe',enable_rosout=False,start_parameter_services=False)
    out={};feedback={};stamps=[];last_received=None;first_received=None;received_count=0;max_receipt_gap=0.
    try:
        try:
            sys.path.insert(0,str(MESSAGE_PREFIX/'local/lib/python3.10/dist-packages'))
            from hric_msgs.msg import MotionStatus
            def receive(message):
                nonlocal last_received,first_received,received_count,max_receipt_gap
                stamps.append(message.header.stamp.sec+message.header.stamp.nanosec/1e9)
                del stamps[:-16]
                received=time.monotonic()
                if last_received is not None:max_receipt_gap=max(max_receipt_gap,received-last_received)
                if first_received is None:first_received=received
                last_received=received;received_count+=1
                feedback['message']=message_to_ordereddict(message)
            subscription=node.create_subscription(MotionStatus,'/hric/motion/status',receive,qos_profile_sensor_data)
        except (ImportError,RuntimeError):out['error']='厂商运动状态消息类型不可读；未安装或修改任何依赖。'
        deadline=time.monotonic()+4.
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
        servers=set()
        for name,namespace in set(node.get_node_names_and_namespaces()):
            for service,types in node.get_service_names_and_types_by_node(name,namespace):
                if service=='/hric/motion/set_motion_mode' and types==['hric_msgs/srv/SetMotionMode']:
                    servers.add(namespace.rstrip('/')+'/'+name)
        def endpoints(topic,method,expected):
            return sorted({e.node_namespace.rstrip('/')+'/'+e.node_name for e in method(topic)
                if e.topic_type==expected and e.node_name!='walker_motion_readiness_probe'})
        out.update(mode_servers=sorted(servers),
            status_publishers=endpoints('/hric/motion/status',node.get_publishers_info_by_topic,'hric_msgs/msg/MotionStatus'),
            cmd_publishers=endpoints('/hric/robot/cmd_vel',node.get_publishers_info_by_topic,'geometry_msgs/msg/TwistStamped'),
            cmd_subscribers=endpoints('/hric/robot/cmd_vel',node.get_subscriptions_info_by_topic,'geometry_msgs/msg/TwistStamped'))
        if last_received is not None:out['feedback']=dict(feedback,stamps=stamps,receipt_age_s=time.monotonic()-last_received,
            received_count=received_count,receipt_span_s=last_received-first_received,max_receipt_gap_s=max_receipt_gap)
        return out
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    if sys.argv[1:]!=['--observe']:raise SystemExit('Only the fixed read-only probe is supported')
    try:observation=collect_observation()
    except Exception:observation={'error':'ROS 只读观察不可用；未尝试启动运控。'}
    print(MARKER+json.dumps(observation,ensure_ascii=False,allow_nan=False),flush=True)
