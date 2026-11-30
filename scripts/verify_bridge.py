#!/usr/bin/env python3
"""Bounded, receive-only Foxglove protocol and CDR probe."""
import asyncio
import json
import struct
import sys
import time
import websockets

async def main():
    wanted = set(sys.argv[1:] or ['/livox/lidar', '/livox/imu'])
    received, subscribed = {}, {}
    async with websockets.connect('ws://192.168.31.47:8765', subprotocols=['foxglove.websocket.v1', 'foxglove.sdk.v1'], max_size=32*1024*1024, proxy=None) as ws:
        print('negotiated_protocol', ws.subprotocol)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            msg = await asyncio.wait_for(ws.recv(), timeout=10)
            if isinstance(msg, str):
                obj = json.loads(msg)
                if obj['op'] == 'serverInfo':
                    print(json.dumps({k: obj.get(k) for k in ('op', 'name', 'capabilities')}))
                    assert not set(obj.get('capabilities', [])) & {'clientPublish','services','parameters','parametersSubscribe','assets'}
                elif obj['op'] == 'advertise':
                    channels = obj['channels']
                    print('topics', [x['topic'] for x in channels])
                    for c in channels:
                        assert c['topic'] in {'/livox/lidar','/livox/imu'} or c['topic'] in {'/walker_slam/'+x for x in ('cloud_registered','cloud_map','odom','path','grid_map','tf','tf_static','diagnostics')}
                        if c['topic'] in wanted:
                            sid = c['id'] + 100
                            subscribed[sid] = c
                            await ws.send(json.dumps({'op':'subscribe','subscriptions':[{'id':sid,'channelId':c['id']}]}))
            elif msg[0] == 1:
                sid, stamp = struct.unpack_from('<IQ', msg, 1)
                c = subscribed[sid]
                payload = msg[13:]
                assert len(payload) > 8
                from rclpy.serialization import deserialize_message
                from rosidl_runtime_py.utilities import get_message
                value = deserialize_message(payload, get_message(c['schemaName']))
                summary = {'topic':c['topic'], 'bytes':len(payload), 'wire_timestamp':stamp}
                if hasattr(value, 'header'):
                    summary.update(frame=value.header.frame_id, sec=value.header.stamp.sec, nanosec=value.header.stamp.nanosec)
                if hasattr(value, 'width'):
                    summary.update(points=value.width*value.height, point_step=value.point_step)
                if c['topic'] not in received:
                    print(json.dumps(summary))
                received[c['topic']] = True
                if wanted <= received.keys():
                    return
        raise RuntimeError('missing binary messages: '+str(wanted-received.keys()))

if __name__ == '__main__':
    asyncio.run(main())
