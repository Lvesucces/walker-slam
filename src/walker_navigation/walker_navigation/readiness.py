"""Read-only preflight evidence. This module cannot grant motion permission."""
import math
from .motion_sdk import feedback_diagnostics
from .state import INPUT_MAX_AGE

BINDING_FIELDS=('base_map_id','base_fingerprint','nav_revision','nav_session_id',
                'session_id','generation','command_id','goal_id','profile_hash')


def number(value):
    return type(value) in (float,int) and math.isfinite(value)


def fresh(stamp,now,limit):
    return number(stamp) and -.1<=now-stamp<=limit


def feedback_valid(observation,now):
    feedback=observation.get('feedback')
    publishers=observation.get('status_publishers')
    if not isinstance(feedback,dict) or not isinstance(publishers,list) or len(publishers)!=1:return False
    stamps=feedback.get('stamps');message=feedback.get('message');age=feedback.get('receipt_age_s')
    if not isinstance(stamps,list) or len(stamps)<3 or not all(number(t) for t in stamps):return False
    if not all(a<b for a,b in zip(stamps,stamps[1:])) or not fresh(stamps[-1],now,.5):return False
    if not number(age) or not 0<=age<=.5 or not isinstance(message,dict):return False
    if type(message.get('walk_mode')) is not int or message['walk_mode'] not in range(8):return False
    if type(message.get('error_code')) is not int or message['error_code']!=0:return False
    if any(type(message.get(k)) is not bool for k in ('is_console_control','is_swing_arm')):return False
    velocity=message.get('velocity')
    return isinstance(velocity,dict) and all(isinstance(velocity.get(group),dict) and
        all(number(velocity[group].get(axis)) for axis in ('x','y','z')) for group in ('linear','angular'))


def evaluate_readiness(observation,navigation,localization,checked_at,calibration=None):
    """Return evidence only; input flags can never override the execution lock."""
    if not number(checked_at):raise ValueError('Invalid inspection time')
    observation=observation if isinstance(observation,dict) else {}
    nav=navigation if isinstance(navigation,dict) else {}
    loc=localization if isinstance(localization,dict) else {}
    checks=[]
    def add(key,label,status,reason):checks.append(dict(id=key,label=label,status=status,reason=reason))
    add('execution_lock','运动输出','fail','本版本禁止发送运动指令；检测通过也不会启动行走。')
    add('ground_contact','现场落地确认','unknown','站立模式或现场报告不能替代双脚接地检测；本版本不提供解锁。')
    servers=observation.get('mode_servers',[])
    service_ok=isinstance(servers,list) and len(servers)==1
    add('mode_service','运控模式服务','pass' if service_ok else 'fail',
        '已发现一个服务端；未调用模式切换。' if service_ok else '未发现唯一的运控服务端；仅有调用方不算就绪。')
    good_feedback=feedback_valid(observation,checked_at)
    sdk=feedback_diagnostics(observation,checked_at)
    add('feedback','运动反馈新鲜度','pass' if good_feedback else 'fail',
        '收到连续、及时、字段有效且无错误码的反馈。' if good_feedback else
        '源时间戳全为 0；接收及时也无法证明源数据新鲜，不补写时间戳。' if sdk['zero_source_stamps'] else
        '运动反馈缺失、过期、时间戳异常、类型无效或带错误码。')
    checks.extend(sdk['checks'])
    add('feedback_semantics','实际速度含义','unknown','尚未核实反馈为实际运动估计；不把目标速度当作实测速度。')
    publishers=observation.get('cmd_publishers',[])
    publisher_text='、'.join(str(n)[:100] for n in publishers[:8]) if isinstance(publishers,list) else ''
    add('stop_contract','控制权与停止能力','unknown',
        '遥控优先权、零速站稳及失联停止尚未验证。已有命令发布节点：'+(publisher_text or '未发现'))
    identifiers=all(isinstance(nav.get(k),str) and nav[k] for k in BINDING_FIELDS if k not in ('generation','goal_id'))
    identifiers=identifiers and type(nav.get('generation')) is int and nav['generation']>=0
    observer_live=nav.get('running') is True and fresh(nav.get('updated_at'),checked_at,1.)
    loc_ok=identifiers and observer_live and type(loc.get('generation')) is int and loc.get('valid') is True and loc.get('running') is True and loc.get('state')=='localized' and fresh(loc.get('updated_at'),checked_at,1.5)
    loc_ok=loc_ok and all(nav.get(n)==loc.get(l) for n,l in
        [('base_map_id','map_id'),('base_fingerprint','map_fingerprint'),('session_id','session_id'),('generation','generation')])
    add('localization','当前地图与定位','pass' if loc_ok else 'fail',
        '定位新鲜，且与当前导航会话及地图一致。' if loc_ok else '定位缺失、过期，或与当前导航地图/会话不一致。')
    input_age=nav.get('input_age_s')
    has_goal=isinstance(nav.get('goal_id'),str) and bool(nav['goal_id'])
    nav_ok=loc_ok and has_goal and number(input_age) and 0<=input_age<=INPUT_MAX_AGE
    nav_ok=nav_ok and not nav.get('missing') and nav.get('state')=='preview_ready' and nav.get('path_valid') is True and nav.get('local_trajectory_valid') is True
    add('navigation','路径与局部预测','pass' if nav_ok else 'fail',
        '当前路径及局部预测有效；仍仅供预览。' if nav_ok else '当前没有新鲜有效的局部预测，或预览已暂停/运动模型不符。')
    covered=nav_ok and nav.get('coverage_sufficient') is True
    add('coverage','实时观测范围','pass' if covered else 'fail',
        '当前预览报告覆盖检查通过；不替代现场核验。' if covered else '尚未确认整机扫掠空间的实时覆盖，历史地图不能填补当前盲区。')
    calibrated=(isinstance(calibration,dict) and calibration.get('schema')==1 and loc_ok
        and isinstance(calibration.get('profile_hash'),str) and calibration['profile_hash']==nav.get('profile_hash')
        and isinstance(calibration.get('session_id'),str) and calibration['session_id']==loc.get('session_id')
        and number(calibration.get('lidar_height_m')) and .5<=calibration['lidar_height_m']<=2.5)
    add('grounded_geometry','站立导航标定','unknown',
        f"当前配置已标定雷达离地约 {calibration['lidar_height_m']:.2f} m；沿用梯形尺寸及前边投影假设，整机几何与接地仍需现场核验。" if calibrated else
        '没有与当前配置和定位会话匹配的站立标定；机器人与吊架几何及接地未确认。')
    if observation.get('error'):
        add('probe','本次只读探测','fail',str(observation['error'])[:300])
    binding={k:nav.get(k) for k in BINDING_FIELDS}
    return dict(schema=1,state='locked',read_only=True,motion_allowed=False,execution_available=False,
        checked_at=checked_at,expires_at=checked_at+5.,binding=binding,checks=checks)
