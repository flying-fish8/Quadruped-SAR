"""Descriptions and end-of-run handling for the acceptance dashboards."""
import json
from subprocess import TimeoutExpired
import time


MOTION = '前进 ≥0.35 m，左右转向各 ≥0.60 rad，停稳漂移 ≤0.15 m，姿态及高度通过独立评分。'
NAVIGATION = '距终点 <0.24 m 持续 4 s，末 2 s 漂移 ≤0.12 m，高位接触为 0。'
SEARCH = '每个目标各有一次有效物理确认，联合在线可达覆盖 ≥90%，任务终态保持 3 s，无高位接触或异常姿态。'
SEPARATION = '多机最小中心距 ≥0.90 m。'
PASSING = '各机到达各自终点 0.28 m 内并保持 3 s，无高位接触或异常姿态，'+SEPARATION

ENCOUNTERS = {
    'wide': ('双四足宽廊会车', '观察优先方通行、另一机让出空间及通过后恢复。', PASSING),
    'narrow': ('双四足窄廊让行', '观察后退、停车等待、冲突解除和继续通行。', PASSING),
    'outage': ('双四足会车断链', '11–17 s 屏蔽无线电，观察双机保护停车和恢复通行。',
               PASSING+' 断链停稳期漂移 ≤0.08 m，并记录停链保护状态。'),
    'fleet-wide': ('异构宽场会车', '观察 SDUog 与 ROSbot 减速并行通过，第三台继续运动。',
                   PASSING+' 双方流动通行重叠至少 1 s。'),
    'fleet-wide-dual': ('双四足流动会车', '观察双方减速并行通过。', PASSING+' 双方流动通行重叠至少 1 s。'),
    'fleet-narrow': ('车队窄廊让行', '观察车队协议下的安全停车、后退让行和恢复。', PASSING),
    'fleet-step-probe': ('异构台阶通行探测', '观察四足与轮式分别接近同一台阶。',
                         '四足越过台阶，ROSbot 安全停在入口附近，位置和接触通过独立评分。'),
}
FLEETS = {
    'wheel': ('ROSbot 单机搜救', '验证轮式底盘的独立建图、导航和视觉确认。', SEARCH),
    'flat': ('三机平地协同搜救', '观察两台 SDUog 和一台 ROSbot 探索、交换地图和认领目标。', SEARCH+SEPARATION),
    'terrain': ('异构低台地形搜救', '观察不同底盘根据雷达地形观测选择路线。', SEARCH+SEPARATION+' 四足确认台面目标，ROSbot 确认平地目标。'),
    'ridge': ('异构凸脊搜救', '观察四足翻越凸脊及轮式对凸脊的绕行或拒绝。', SEARCH+SEPARATION+' 四足确认另一侧目标，ROSbot 留在平地侧。'),
    'ridge-ramp': ('异构凸脊与坡道搜救', '观察不同底盘对凸脊和坡道的路线选择。', SEARCH+SEPARATION+' 四足确认另一侧目标，ROSbot 留在平地侧。'),
    'active-step': ('25 mm 主动跨阶搜救', '观察低位雷达探测、四足跨阶接管、后足承重与恢复步态。',
                    SEARCH+SEPARATION+' 四足在跨阶后确认台面目标，ROSbot 确认平地目标。'),
    'recovery-open': ('开阔处自主起身', '观察物理扰动后的检测、起身和重新规划。', SEARCH+SEPARATION+' 起身并恢复任务须通过独立评分。'),
    'recovery-blocked': ('受限处安全停机与接替', '观察净空不足时拒绝起身并通知队友接替。',
                         SEARCH+SEPARATION+' 拒绝起身、停车和队友接替均须留有记录。'),
    'recovery-side-single': ('单侧贴墙起身专项', '观察物理扰动后的侧躺资格和定向净空检查。',
                             '初始侧躺须达到评分资格，随后按侧向扫掠、接触、复位及任务进展评分。'),
    'recovery-side-double': ('双侧受限起身专项', '观察物理扰动后的侧躺资格及双侧受限时的保护动作。',
                             '初始侧躺须达到评分资格，随后按拒绝起身、安全停车和接替评分。'),
    'disaster': ('基础综合灾害搜救', '观察三机协作、低顶钻行和跨阶。', '确认 3/3，实际完成钻行及跨阶。'+SEARCH+SEPARATION),
    'disaster-rough': ('进阶综合灾害搜救', '观察钻行、跨阶及凸脊通行。', '确认 4/4，独立记录钻行、跨阶和完整越脊。'+SEARCH+SEPARATION),
    'disaster-recovery': ('综合灾害倾倒恢复', '观察搜救途中受扰倾倒、起身和继续任务。',
                          '确认 3/3，实际完成地形通行、起身及恢复任务。'+SEARCH+SEPARATION),
    'disaster-showcase': ('研究站 · 综合搜救', '观察三机协作、台阶、凸脊和低姿钻行。',
                          '确认 4/4，完成跨阶、越脊和钻行，顶板接触为 0。'+SEARCH+SEPARATION),
    'disaster-quake': ('地震研究站 · 综合搜救', '观察三机搜救扩展研究站及碎石、台阶、凸脊和低顶通行。',
                      '确认 6/6，完成跨阶、越脊及钻行，顶板接触为 0。'+SEARCH+SEPARATION),
}
SKILLS = {
    'gait': ('普通步态', '站稳并可按指令安全行走。'),
    'stand': ('起立', '起立并稳定保持四足支撑。'),
    'lie': ('趴下与起立', '机身低于 0.15 m 稳定保持至少 0.45 s，再站稳。'),
    'lower': ('主动降低机身', '机身降低至少 45 mm 并稳定保持 0.45 s。'),
    'raise': ('主动升高机身', '机身升高至少 18 mm 并稳定保持 0.45 s。'),
    'paw': ('左前腿抬升', '前腿抬起期间三足支撑至少 0.55 s，随后受控落脚。'),
    'front': ('前身抬升', '抬升俯仰幅度超过 0.15 rad，稳定保持至少 0.45 s。'),
    'side': ('左侧躺起身', '初态符合侧躺条件，恢复稳定四足站立。'),
    'side-right': ('右侧躺起身', '初态符合侧躺条件，恢复稳定四足站立。'),
    'back': ('仰躺起身', '初态符合仰躺条件，恢复稳定四足站立。'),
    'prone': ('俯卧起身', '初态符合俯卧条件，恢复稳定四足站立。'),
    'roll': ('受支撑侧滚', '连续地面支撑下翻滚至少 5.75 rad，再站稳。'),
    'rear': ('后腿直立原型', '后足稳定支撑、前足离地、受控回落。'),
    'rear-balance': ('后腿平衡策略', '后足稳定支撑、前足离地、受控回落。'),
}


def run_context(args):
    mode, route = args.mode, args.map
    fleet = args.fleet
    coordination = ('independent' if mode == 'team' else
                    'cooperative' if mode == 'coop' and fleet != 'wheel' else None)
    kind = 'physical'
    if mode == 'keyboard':
        title, purpose, criteria = ('SDUog 键盘控制', '练习平地前后、横移、原地转向和停车。',
                                    '点击三维窗口后用 W/S、A/D、Q/E；松键或空格后安全停稳。')
        kind = 'manual'
    elif mode in ('validate', 'demo'):
        course = {'motion': '平地', 'small': '旧 Small', 'medium': '旧 Medium'}.get(route, route)
        title = 'SDUog 基础运动 · '+course
        purpose, criteria = '观察站立、前行、左右转向及最后停稳。', MOTION
        if mode == 'demo':
            criteria = '依次完成各动作，最后稳定站住。'
            kind = 'manual'
    elif args.lidar_fault_at is not None:
        title, purpose = '雷达失联保护', f'在 {args.lidar_fault_at:g} 仿真秒屏蔽雷达，观察停车保护。'
        criteria = '确认扫描计数停止、速度指令归零；另用 validate_sensor_stop.py 验证实际停稳和接触。'
        kind = 'lidar-fault'
    elif mode == 'autonomous':
        title = '单机自主导航 · '+{'showcase': '展示地图', 'm1-flat': '平地基准', 'm1': '地形基准',
                                  'm1-shifted': '扰动地图'}[route]
        purpose, criteria = '观察雷达、在线栅格、A* 路径和实际避障。', NAVIGATION
        if route != 'm1-flat':
            criteria += ' 须记录抬高地形接触。'
    elif args.encounter or f'fleet-{fleet}' in ENCOUNTERS:
        title, purpose, criteria = ENCOUNTERS[args.encounter or f'fleet-{fleet}']
    elif fleet in FLEETS:
        title, purpose, criteria = FLEETS[fleet]
    elif args.handoff_test or fleet == 'handoff':
        title, purpose, criteria = ('搜救任务转交', '观察 A 停车后的转交、认领、接近和确认。',
                                    SEARCH+SEPARATION+' 队友须实际接手并完成转交目标。')
    elif coordination and not args.full_search and not fleet:
        title = '双四足独立 · 40 秒无线电验收' if mode == 'team' else '双四足协同 · 旧版短验收'
        purpose = '比较两台机器人的状态、轨迹和无线电日志。'
        criteria = ('双向投递率 ≥95%，各机移动 ≥0.50 m，无高位接触或异常姿态。'+SEPARATION if mode == 'team'
                    else '完成短版搜救，通过无线电、运动及安全门槛。'+SEPARATION)
    elif coordination:
        label = '独立搜救对照' if mode == 'team' else '协同完整搜救'
        title, purpose, criteria = '双四足 · '+label, '观察各机探索、地图和目标确认过程。', SEARCH+SEPARATION
    elif args.full_search:
        title, purpose, criteria = '单机完整搜救对照', '在统一试验场中观察单机的探索和有效确认。', SEARCH
    else:
        title = {'rescue-shifted': '单机扰动搜救', 'rescue-empty': '单机无目标搜救',
                 'rescue-passage': '单机自主低顶搜救'}.get(route, '单机自主搜救')
        purpose = '观察前沿探索、RGB 发现、接近、停稳和确认。'
        criteria = '准确且静止时确认全部目标，无误报、重复确认或高位接触，可达覆盖 ≥90%，正常停稳。'
        if route == 'rescue-passage':
            criteria += ' 须真实钻行、恢复步态并确认对侧目标。'
    return dict(title=title, purpose=purpose, criteria=criteria, kind=kind,
                execution='automatic' if args.headless else 'webots', coordination=coordination,
                telemetry=mode in ('autonomous', 'rescue', 'team', 'coop'),
                seed=args.seed if args.full_search or fleet or args.encounter else None)


def skill_context(case, seed):
    if case.startswith('stop-'):
        label = SKILLS.get(case[5:], (case[5:],))[0]
        title, criteria = label+' · 急停', '急停接管且指令归零，解除急停后完成站立或起身。'
    else:
        title, criteria = SKILLS.get(case, (case, '动作达到本专项的支撑、姿态与恢复要求。'))
    return dict(title='SDUog 高级动作 · '+title, purpose='观察技能接管、支撑状态与普通步态恢复。',
                criteria=criteria+' 交回普通步态后实际前行至少 0.30 m，最后稳定站住。',
                kind='physical', execution='webots', telemetry=False, seed=seed)


def wait_for_webots(process, timeout, report_path, hold):
    if not hold:
        return process.wait(timeout=timeout)
    deadline = time.monotonic()+timeout
    while True:
        remaining = deadline-time.monotonic()
        if remaining <= 0:
            raise TimeoutExpired(process.args, timeout)
        try:
            return process.wait(timeout=min(.5, remaining))
        except TimeoutExpired:
            try:
                report = json.loads(report_path.read_text())
            except (OSError, ValueError):
                continue
            if isinstance(report, dict) and isinstance(report.get('passed'), bool):
                print('评分已完成，可以关闭 Webots 窗口。', flush=True)
                return process.wait()
