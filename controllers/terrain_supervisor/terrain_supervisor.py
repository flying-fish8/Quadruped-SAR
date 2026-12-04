"""Measure the mobility lanes from independent Webots poses and contacts."""
import csv
import json
import math
import os
from pathlib import Path

from controller import Supervisor


def pose(sup, robot, start, passage, roof, feet=None):
    x, y, z = robot.getPosition()
    matrix = robot.getOrientation()
    contacts = robot.getContactPoints(True)
    row=dict(t=sup.getTime(), x=x, y=y, z=z,
                roll=math.atan2(matrix[7],matrix[8]),
                pitch=math.asin(max(-1,min(1,-matrix[6]))),
                yaw=math.atan2(matrix[3],matrix[0]),
                contacts=len(contacts),
                base_contacts=sum(c.node_id==robot.getId() for c in contacts),
                side_contacts=sum(abs(c.point[1]-start)>=passage/2-.004 and c.point[2]>.018
                                  for c in contacts) if passage else 0,
                ceiling_contacts=sum(-.105<=c.point[0]<=.705 and abs(c.point[1]-start)<=.46
                                     and c.point[2]>=roof-.006 for c in contacts) if roof else 0,
                contact_ids=' '.join(str(i) for i in sorted({c.node_id for c in contacts})),
                lane_error=y-start)
    if feet:
        toetips=[toe.getPosition() for toe in feet]
        mask=0
        other=0
        for contact in contacts:
            hits=[i for i,toe in enumerate(toetips) if math.dist(toe,contact.point)<.041]
            if hits:
                for i in hits:
                    mask|=1<<i
            else:
                other+=1
        row.update(foot_contact_mask=mask,nonfoot_contacts=other,
                   rear_x_min=min(p[0] for p in toetips[2:]),rear_z_min=min(p[2] for p in toetips[2:]))
    return row


def report_rows(rows, cfg, robot):
    initial = rows[0]
    moving = [r for r in rows if r['t']>=2]
    if cfg['kind']=='turn':
        good = lambda r: abs(math.remainder(r['yaw']-cfg['value'],2*math.pi))<=.09
    else:
        good = lambda r: r['x']>=cfg['goal']-.05 and abs(r['lane_error'])<.27
    reached = next((r['t'] for r in moving if good(r)),None)
    settled = (reached is not None and all(good(r) for r in moving[-15:])
               and math.hypot(moving[-1]['x']-moving[-15]['x'],moving[-1]['y']-moving[-15]['y'])<.05)
    end = reached or moving[-1]['t']
    active = [r for r in moving if r['t']<=end]
    max_tilt = max(max(abs(r['roll']),abs(r['pitch'])) for r in moving)
    sustained = 0.
    run = 0.
    for prev, current in zip(active,active[1:]):
        if cfg['kind']=='turn':
            delta=abs(math.remainder(current['yaw']-prev['yaw'],2*math.pi))
        else:
            delta=max(0.,current['x']-prev['x'])
        run = run+current['t']-prev['t'] if delta < .0015 else 0.
        sustained=max(sustained,run)
    unsafe = max_tilt>.75 or any(r['base_contacts'] or r['side_contacts'] or r['ceiling_contacts'] for r in moving)
    speeds=[math.hypot(b['x']-a['x'],b['y']-a['y'])/(b['t']-a['t']) for a,b in zip(moving,moving[1:])]
    return dict(robot=robot,traversed=bool(settled and not unsafe),target_reached_s=reached,
                settled=settled,unsafe=unsafe,furthest_x_m=max(r['x'] for r in moving),
                mean_forward_m_s=(active[-1]['x']-active[0]['x'])/max(.1,end-active[0]['t']),
                peak_speed_m_s=max(speeds),max_tilt_rad=max_tilt,
                max_drift_m=max(math.hypot(r['x']-initial['x'],r['y']-initial['y']) for r in moving)
                    if cfg['kind']=='turn' else max(abs(r['lane_error']) for r in moving),
                base_contact_samples=sum(r['base_contacts']>0 for r in moving),
                side_contact_samples=sum(r['side_contacts']>0 for r in moving),
                ceiling_contact_samples=sum(r['ceiling_contacts']>0 for r in moving),
                contact_samples=sum(r['contacts']>0 for r in moving),
                max_contact_points=max(r['contacts'] for r in moving),
                longest_no_progress_s=sustained,finish=[moving[-1][k] for k in ('x','y','z','yaw')])


def assess_learned(rows,cfg,result,output):
    log=output/'step-skill.csv'
    history=[]
    if log.is_file():
        with log.open() as file:
            history=list(csv.DictReader(file))
    start=next((float(r['t']) for r in history if r['reason']=='active_step_policy'),None)
    passed=next((float(r['t']) for r in history if r['reason']=='active_step_passed'),None)
    sampled=[r for r in rows if start is not None and r['t']>=start and (passed is None or r['t']<=passed)]
    stairs=cfg['kind']=='stairs'
    rubble=cfg['kind']=='rubble'
    top=0. if rubble else cfg['value']*(4 if stairs else 1.)
    edge=cfg['rubble_end_m'] if rubble else -.1+(.84 if stairs else 0.)
    rear=next((r['t'] for r in sampled if r['foot_contact_mask']&12==12
               and r['rear_x_min']>edge+.012 and r['rear_z_min']>top+.019),None)
    other=sum(r['nonfoot_contacts']>0 for r in sampled)
    physical=result['traversed']
    skill_ok=passed is not None and rear is not None and other==0
    result['traversed']=physical and skill_ok
    result.update(physical_traversed=physical,learned_step_completed=skill_ok,policy_start_s=start,
                  policy_handoff_s=passed,rear_top_contact_s=None if rubble else rear,
                  rear_clear_of_rubble_s=rear if rubble else None,nonfoot_contact_samples=other,
                  policy_last_reason=history[-1]['reason'] if history else None)


def main():
    supervisor=Supervisor()
    cfg=json.loads(os.environ['QUADRUPED_TERRAIN_MEASUREMENT'])
    output=Path(os.environ['QUADRUPED_RESULTS'])
    names=('sduog-a','rosbot-c')
    robots={name:supervisor.getFromDef(name.upper().replace('-','_')) for name in names}
    feet=None
    if cfg.get('step_policy'):
        feet=[robots['sduog-a'].getFromProtoDef(f'SKILL_{leg}_FOOT') for leg in ('FL','FR','RL','RR')]
        if not all(feet):
            raise RuntimeError('Active step scorer requires four measured toe positions')
    rows={name:[] for name in names}
    while supervisor.step(int(supervisor.getBasicTimeStep()))!=-1:
        t=supervisor.getTime()
        if round(t*1000)%100:
            continue
        for name in names:
            rows[name].append(pose(supervisor,robots[name],cfg['lanes'][name],cfg.get('passage_width_m'),
                                   cfg['value'] if cfg['kind']=='tunnel' else None,
                                   feet if name=='sduog-a' else None))
        if t>=cfg['seconds']:
            break
    else:
        return
    results={}
    for name in names:
        with (output/f'{name}-pose.csv').open('w',newline='') as file:
            writer=csv.DictWriter(file,fieldnames=list(rows[name][0]))
            writer.writeheader()
            writer.writerows(rows[name])
        results[name]=report_rows(rows[name],cfg,name)
        if name=='sduog-a' and feet:
            assess_learned(rows[name],cfg,results[name],output)
    (output/'report.json').write_text(json.dumps(dict(measurement_completed=True,robots=results,**cfg),indent=2)+'\n')
    supervisor.simulationQuit(0)


if __name__=='__main__':
    main()
