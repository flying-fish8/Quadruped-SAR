"""Observe skill poses and contacts. The evaluator never writes the robot state."""
import csv
import json
import math
import os
from pathlib import Path

from controller import Supervisor
from low_gait_acceptance import assess_low
from rear_balance_acceptance import assess_rear


def proximal_contact(point, calves, feet):
    if point[2] > .05 or any(math.dist(point, toe) < .065 for toe in feet.values()):
        return False
    for leg, knee in calves.items():
        direction = [b-a for a,b in zip(knee,feet[leg])]
        length = sum(value*value for value in direction)
        if length < 1e-6:
            continue
        u = max(0.,min(.65,sum((p-a)*v for p,a,v in zip(point,knee,direction))/length))
        if math.dist(point,[a+u*v for a,v in zip(knee,direction)])<.045:
            return True
    return False


def sample(time, robot, feet, calves, robot_id):
    x, y, z = robot.getPosition()
    matrix = robot.getOrientation()
    vel = robot.getVelocity()
    contacts = robot.getContactPoints(True)
    cx, cy, cz = robot.getCenterOfMass()
    foot_pos = {name: node.getPosition() for name, node in feet.items()}
    # Webots can report generated collision proxies as contact owners. Assign
    # ground contacts geometrically using the measured 28 mm foot-centre poses.
    foot_mask = 0
    labels = set()
    trunk = 0
    for contact in contacts:
        point=contact.point
        nearby=next((i for i,name in enumerate(feet) if math.dist(point,foot_pos[name])<.040), None)
        delta=(point[0]-x,point[1]-y,point[2]-z)
        local=[sum(matrix[3*j+i]*delta[j] for j in range(3)) for i in range(3)]
        in_trunk=all(abs(v)<=limit for v,limit in zip(local,(.1425,.099,.0485)))
        if nearby is not None:
            labels.add(tuple(feet)[nearby]+'_foot')
            if point[2]<.035:
                foot_mask |= 1 << nearby
        elif contact.node_id==robot_id or in_trunk:
            trunk+=1
            labels.add('body')
        else:
            labels.add(str(contact.node_id))
    knee_pos = {name: node.getPosition() for name, node in calves.items()}
    aft = foot_pos['rl'], foot_pos['rr']
    yaw = math.atan2(matrix[3], matrix[0])
    rear_x = .5*sum(p[0] for p in aft)
    rear_y = .5*sum(p[1] for p in aft)
    fore_x = .5*(foot_pos['fl'][0]+foot_pos['fr'][0])
    fore_y = .5*(foot_pos['fl'][1]+foot_pos['fr'][1])
    return dict(t=time, x=x, y=y, z=z, roll=math.atan2(matrix[7], matrix[8]),
                pitch=math.asin(max(-1., min(1., -matrix[6]))),
                yaw=yaw, com_x=cx, com_y=cy, com_z=cz,
                com_ahead_rear_m=(cx-rear_x)*math.cos(yaw)+(cy-rear_y)*math.sin(yaw),
                stance_span_m=(fore_x-rear_x)*math.cos(yaw)+(fore_y-rear_y)*math.sin(yaw),
                up=matrix[8], speed=math.hypot(*vel[:2]), spin=math.hypot(*vel[3:]),
                contacts=len(contacts), foot_mask=foot_mask, trunk=trunk,
                nonfoot_contacts=sum(not any(math.dist(c.point,toe)<.040 for toe in foot_pos.values())
                                     for c in contacts),
                contact_labels='|'.join(sorted(labels)),
                proximal_shank_contacts=sum(proximal_contact(c.point,knee_pos,foot_pos) for c in contacts),
                knee_z_min=min((p[2] for p in knee_pos.values()),default=0.),
                **{name+'_z': p[2] for name, p in foot_pos.items()})


def window(rows, first, last):
    return [row for row in rows if first <= float(row['t']) <= last]


def duration(rows, predicate):
    longest = 0.
    start = None
    for row in rows:
        if predicate(row):
            start = row['t'] if start is None else start
            longest = max(longest, row['t']-start)
        else:
            start = None
    return longest


def delta(a, b):
    return math.hypot(a['x']-b['x'], a['y']-b['y'])


def classify(row):
    if row['up'] < -.65:
        return 'back'
    if row['up'] < .47:
        return 'side'
    return 'prone' if row['z'] < .16 else 'standing'


def assess(cfg, trace, log):
    case = cfg['case']
    schedule = {action: time for time, action in cfg['schedule']}
    action = cfg['schedule'][0][1]
    first = cfg['schedule'][0][0]
    errors = []
    check = lambda condition, error: None if condition else errors.append(error)
    motion = window(trace, first, schedule.get('stand', schedule['walk']))
    early = window(trace, first-.30, first-.02)[-1]
    finishing = window(trace, cfg['end']-1., cfg['end'])
    walk = window(trace, schedule['forward'], schedule['halt'])
    post_actions = window(log, schedule['walk']+.8, cfg['end']-1.)
    latched = 'stop' in schedule
    completion = [row for row in log if row['action'] == action and row['outcome'] == 'complete']
    if action != 'forward' and not latched:
        check(completion, 'Controller did not complete requested skill')

    min_height = min(row['z'] for row in motion)
    max_height = max(row['z'] for row in motion)
    nose_angle = min(row['pitch'] for row in motion)
    peak_paw = max(row['fl_z'] for row in motion)
    unwrapped_roll = 0.
    max_roll = 0.
    for a, b in zip(motion, motion[1:]):
        unwrapped_roll += math.remainder(b['roll']-a['roll'], 2*math.pi)
        max_roll = max(max_roll, abs(unwrapped_roll))
    paw_hold = duration(motion, lambda r: r['fl_z']>.075 and
                        max(r['fr_z'],r['rl_z'],r['rr_z'])<.048 and r['up']>.935)
    rear_hold = duration(motion, lambda r: r['pitch']<-1.0 and r['fl_z']>.09 and r['fr_z']>.09
                         and max(r['rl_z'],r['rr_z'])<.045 and r['speed']<.07 and r['spin']<.35)

    if case == 'lie':
        check(duration(motion, lambda r: r['z']<.15 and r['up']>.94 and r['speed']<.07)>=.45,
              'No stable lying posture below 0.15 m')
    elif case == 'lower':
        check(duration(motion, lambda r: r['z']<early['z']-.045 and r['up']>.94)>=.45,
              'No sustained lowering of at least 45 mm')
    elif case == 'raise':
        check(duration(motion, lambda r: r['z']>early['z']+.018 and r['up']>.94)>=.45,
              'No sustained increase of at least 18 mm')
    elif case == 'front':
        check(duration(motion, lambda r: r['pitch']<-.15 and r['up']>.91 and r['speed']<.07)>=.45,
              'No stable chest lift above 0.15 rad')
    elif case == 'paw':
        check(paw_hold>=.55, 'No supported left foreleg lift for 0.55 s')
    elif action == 'recover' and not latched:
        expected = 'side' if case.startswith('side') else case
        check(classify(early)==expected, 'Initial physical posture differs from the fixture')
        check(duration(motion, lambda r: r['z']>.267 and r['up']>.95 and r['speed']<.07)>=.45,
              'No stable four-legged stance after recovery')
    elif case == 'roll':
        check(max_roll>=5.75, 'Incomplete axial roll')
        check(duration(motion, lambda r: not r['contacts'])<=.06,
              'No continuous support during roll')
    elif case == 'rear':
        check(rear_hold>=.55, 'No stable rear-leg balance above 1 rad')
    if action in ('lie', 'lower', 'raise', 'paw', 'front') and not latched:
        check(min(r['up'] for r in motion)>.85, 'Unexpected loss of upright stability')

    if latched:
        stop = schedule['stop']
        interrupted = cfg['interrupted']
        entry = window(log,stop-.14,stop-.002)[-1]
        if interrupted == 'gait':
            check(entry['owner']=='gait' and float(entry['vx_command'])>0.,
                  'Emergency trial did not interrupt gait in motion')
        else:
            check(entry['owner']=='trajectory' and entry['action']==interrupted,
                  'Emergency trial did not interrupt the specified active skill')
        before_release = window(log, stop+.02, schedule['release']-.02)
        check(bool(before_release) and all(r['owner']=='emergency' and float(r['vx_command'])==0.
              for r in before_release), 'Emergency stop did not retain control and zero command')
        stopped = window(trace, stop+.55, schedule['release']-.02)
        check(stopped and max(delta(stopped[0],row) for row in stopped)<.065,
              'Emergency stop did not settle translation')
        if 'recover' in schedule:
            check(any(row['action']=='recover' and row['outcome']=='complete' and
                      float(row['t']) > schedule['release'] for row in log),
                  'Did not complete recovery after emergency release')
    if 'stand' in schedule:
        check(any(r['action']=='stand' and r['outcome']=='complete' and
                  float(r['t']) < schedule['walk'] for r in log), 'Did not confirm stable stand')
    check(any(r['owner']=='gait' and int(r['handoffs'])>0 for r in post_actions),
          'No completed return through policy history initialization')
    forward_displacement = (walk[-1]['x']-walk[0]['x'])*math.cos(walk[0]['yaw']) + (
                            walk[-1]['y']-walk[0]['y'])*math.sin(walk[0]['yaw'])
    check(forward_displacement>=.30, 'Did not walk forward 0.30 m after takeover')
    check(all(row['up']>.93 and row['z']>.25 and row['speed']<.12 and not row['trunk']
              for row in finishing) and delta(finishing[0],finishing[-1])<.065,
          'Did not finish standing still')
    return dict(case=case, passed=not errors, errors=errors, initial_pose=classify(early),
                initial_z_m=early['z'], min_z_m=min_height, max_z_m=max_height,
                maximum_chest_pitch_deg=math.degrees(-nose_angle), peak_left_paw_z_m=peak_paw,
                supported_paw_s=paw_hold, supported_rear_s=rear_hold,
                maximum_axial_roll_deg=math.degrees(max_roll), min_upright=min(r['up'] for r in motion),
                trunk_contact_samples=sum(bool(r['trunk']) for r in motion),
                proximal_shank_contact_samples=sum(bool(r['proximal_shank_contacts']) for r in motion),
                minimum_knee_z_m=min(r['knee_z_min'] for r in motion),
                max_angular_speed_rad_s=max(r['spin'] for r in motion),
                max_commanded_torque_nm=max(float(r['peak_torque']) for r in log),
                completed_at_s=float(completion[0]['t']) if completion else None,
                forward_after_handoff_m=forward_displacement, final_z_m=finishing[-1]['z'],
                termination_time_s=trace[-1]['t'])


def main():
    supervisor = Supervisor()
    cfg = json.loads(os.environ['QUADRUPED_SKILL_EVALUATE'])
    out = Path(cfg['output'])
    robot = supervisor.getFromDef('SDUOG')
    feet = {leg.lower(): robot.getFromProtoDef(f'SKILL_{leg}_FOOT') for leg in ('FL','FR','RL','RR')}
    calves = {}
    trace = []
    robot_id = robot.getId()
    for leg in ('FL','FR','RL','RR'):
        calves[leg.lower()] = robot.getFromProtoDef(f'SKILL_{leg}_CALF')
    if not all(feet.values()) or not all(calves.values()):
        raise RuntimeError('Skill scoring requires measured foot and calf nodes')
    while supervisor.step(int(supervisor.getBasicTimeStep())) != -1:
        time = supervisor.getTime()
        if round(time*1000)%20 == 0:
            trace.append(sample(time,robot,feet,calves,robot_id))
        if time >= cfg['end']:
            break
    else:
        return
    with (out/'pose.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(trace[0]))
        writer.writeheader()
        writer.writerows(trace)
    controller_log = out/'controller.csv'
    log = []
    if controller_log.is_file():
        with controller_log.open() as stream:
            log = list(csv.DictReader(stream))
    if not log or float(log[-1]['t']) < cfg['end']-.25:
        report = dict(case=cfg['case'], passed=False, errors=['Missing controller telemetry at the end'])
    else:
        if cfg['case'] in ('rear-balance','stop-rear-balance'):
            report=assess_rear(cfg,trace,log,out)
        else:
            report=assess_low(cfg,trace,log,out) if cfg.get('low_gait') else assess(cfg,trace,log)
    (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    if os.environ.get('QUADRUPED_HOLD_VIEW') == '1':
        supervisor.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
        while supervisor.step(int(supervisor.getBasicTimeStep())) != -1:
            pass
    else:
        supervisor.simulationQuit(int(not report['passed']))


if __name__ == '__main__':
    main()
