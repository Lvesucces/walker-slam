"""Small, bounded task RPC shared by the UI proxy and the Jetson daemon."""
import json
import socket
import uuid

MAX_WIRE = 256 * 1024


def uuid_value(value):
    if not isinstance(value, str) or str(uuid.UUID(value)) != value:
        raise ValueError('请求编号无效')
    return value


def validate(kind, action, key, parameters):
    """Validate task shapes before transport; execution limits stay on Jetson."""
    if kind not in ('manual', 'execution') or not isinstance(parameters, dict):
        raise ValueError('执行接口或参数无效')
    uuid_value(key)
    if action == 'start':
        core = set(parameters) - {'walk_mode'}
        expected = ({'nav_session_id','goal_id','command_id','owner_token','supervised_navigation'},) if kind == 'execution' else (
            {'vx','owner_token'}, {'speed','owner_token'})
        if core not in expected: raise ValueError('启动参数不完整，请更新扩展')
        if 'walk_mode' in parameters and parameters['walk_mode'] not in ('full', 'half'):
            raise ValueError('行走模式只能是 full（全身）或 half（半身）')
        for name in ('owner_token','nav_session_id','goal_id','command_id'):
            if name in parameters: uuid_value(parameters[name])
        if kind == 'execution' and parameters['supervised_navigation'] is not True:
            raise ValueError('需要确认现场监督及通道')
    elif action == 'recover':
        if (kind!='execution' or set(parameters)!={'session_ids','confirmed_stopped'}
                or parameters['confirmed_stopped'] is not True
                or not isinstance(parameters['session_ids'],list) or not 0<len(parameters['session_ids'])<=32):
            raise ValueError('需要明确确认现场停稳及异常任务编号')
        for value in parameters['session_ids']: uuid_value(value)
        if len(set(parameters['session_ids']))!=len(parameters['session_ids']): raise ValueError('重复任务编号')
    elif action in ('heartbeat','stop','command'):
        expected = {'session_id'}
        if action != 'stop': expected.add('owner_token')
        if action == 'command':
            if kind != 'manual': raise ValueError('导航速度只能由 Jetson 本机产生')
            expected.update(('seq','vx','wz'))
        if set(parameters) != expected: raise ValueError('任务参数无效')
        uuid_value(parameters['session_id'])
        if 'owner_token' in parameters: uuid_value(parameters['owner_token'])
    else: raise ValueError('未知执行操作')


def encode(value):
    wire = (json.dumps(value, ensure_ascii=False, allow_nan=False) + '\n').encode()
    if len(wire) > MAX_WIRE: raise ValueError('执行消息过大')
    return wire


def socket_request(path, request, timeout=2.):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(timeout)
        connection.connect(str(path)); connection.sendall(encode(request))
        with connection.makefile('rb') as stream:
            line = stream.readline(MAX_WIRE + 1)
        if len(line) > MAX_WIRE or not line.endswith(b'\n'): raise OSError('执行服务响应不完整')
        reply = json.loads(line)
        if not isinstance(reply,dict) or reply.get('nonce') != request.get('nonce'):
            raise ValueError('执行服务响应编号不匹配')
        return reply
