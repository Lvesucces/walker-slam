"""Pure, read-only interpretation of the inspected TG2.0-Pro ROS interface.

No ROS imports, transport, command serializer, publisher or mode client belongs here.
The installed interface defines modes 0..7; additional values remain unknown.
"""
import math

COMMAND_TOPIC='/hric/robot/cmd_vel'
COMMAND_TYPE='geometry_msgs/msg/TwistStamped'
STATUS_TOPIC='/hric/motion/status'
MODE_SERVICE='/hric/motion/set_motion_mode'
MODE_LABELS={0:'stop/停止',1:'zero/零位',2:'Z2S/零位转站立',3:'stand/站立',
             4:'S2W/站立转行走',5:'walk/行走',6:'start/启动',7:'run/RL'}


def finite(value):
    return type(value) in (float,int) and math.isfinite(value)


def receipt_valid(observation):
    f=observation.get('feedback')
    if not isinstance(f,dict):return False
    count,span,gap,age=(f.get(k) for k in ('received_count','receipt_span_s','max_receipt_gap_s','receipt_age_s'))
    return (isinstance(observation.get('status_publishers'),list) and len(observation['status_publishers'])==1
        and type(count) is int and 3<=count<=10000 and finite(span) and 0<span<=8
        and finite(gap) and 0<gap<=.5 and finite(age) and 0<=age<=.5
        and 0<(count-1)/span<=1000)


def feedback_diagnostics(observation,now):
    """Receipt evidence never repairs or replaces a publisher's source timestamp."""
    observation=observation if isinstance(observation,dict) else {}
    feedback=observation.get('feedback');feedback=feedback if isinstance(feedback,dict) else {}
    message=feedback.get('message');message=message if isinstance(message,dict) else {}
    live=receipt_valid(observation);checks=[]
    def add(key,label,status,reason):checks.append(dict(id=key,label=label,status=status,reason=reason))
    add('sdk_contract','SDK 接口核对','unknown',
        '2026-11-11 安装清单快照：TG2.0-Pro v2.0.6；速度接口 TwistStamped。此记录不等于当前控制器已允许执行。')
    reason=(f"本次收到 {feedback['received_count']} 条，约 {(feedback['received_count']-1)/feedback['receipt_span_s']:.1f} Hz；仅证明接收及时，源时间戳另查。"
        if live else '未得到唯一来源的连续及时反馈；接收统计缺失、过期或无效。')
    add('feedback_receipt','状态接收链路','pass' if live else 'fail',reason)
    mode=message.get('walk_mode')
    mode_ok=type(mode) is int and 0<=mode<=255
    label=MODE_LABELS.get(mode,'接口未定义') if mode_ok else '字段无效'
    add('motion_mode','原始运控模式','unknown',
        f"本次收到 mode={mode if mode_ok else '未知'}（{label}）；{'仅作字段释义，不代表可行走。' if live else '反馈未确认及时，不能作为当前模式。'}")
    owner=message.get('is_console_control')
    if type(owner) is bool:
        ownership=f"is_console_control={str(owner).lower()}；安装接口定义：{'遥控器' if owner else '导航'}控制。"
        ownership+='尚未验证实际仲裁及失联停止。' if live else '反馈不及时，当前控制权未知。'
    else:ownership='控制权字段缺失或类型无效；未切换控制权。'
    add('control_owner','控制权反馈','fail' if live and owner is True else 'unknown',ownership)
    matching=(live and observation.get('status_publishers')==['/rl_control']
        and observation.get('mode_servers')==['/rl_control']
        and isinstance(observation.get('cmd_subscribers'),list) and '/rl_control' in observation['cmd_subscribers'])
    nodes=observation.get('cmd_subscribers',[])
    names='、'.join(str(n)[:100] for n in nodes[:8]) if isinstance(nodes,list) else ''
    add('receiver','速度接口接收端','pass' if matching else 'unknown',
        '/rl_control 同时提供状态、模式服务并订阅 TwistStamped；接收回调已静态核对，未做发指令验证。' if matching else
        '未确认匹配的实际运控接收端。发现订阅节点：'+(names or '无'))
    stamps=feedback.get('stamps')
    zero_stamps=isinstance(stamps,list) and len(stamps)>=3 and all(finite(t) and t==0 for t in stamps)
    return dict(checks=checks,zero_source_stamps=zero_stamps)
