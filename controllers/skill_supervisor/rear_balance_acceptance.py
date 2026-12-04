"""Independent physical checks for rear-foot support and four-foot handoff."""
import csv
import math


def assess_rear(cfg, trace, log, folder):
    schedule=dict((action,time) for time,action in cfg['schedule'])
    case=cfg['case']
    emergency='stop' in schedule
    errors=[]
    skill_path=folder/'rear-balance.csv'
    if not skill_path.is_file():
        return dict(case=case,passed=False,errors=['Missing rear balance state log'])
    with skill_path.open() as stream:
        history=list(csv.DictReader(stream))
    if not history:
        return dict(case=case,passed=False,errors=['Empty rear balance state log'])
    first=schedule['rear']
    before=[r for r in trace if first-.35<=r['t']<first]
    motion=[r for r in trace if first<=r['t']<schedule['forward']]
    peak=max(-r['pitch'] for r in motion)
    positions=[r for r in motion if r['foot_mask']==12 and -1.29<r['pitch']<-1.
               and max(abs(r['roll']),r['speed'],r['spin'])<.35 and r['speed']<.07
               and min(r['fl_z'],r['fr_z'])>.09 and not r['nonfoot_contacts']]
    runs=[]
    for row in positions:
        if not runs or row['t']-runs[-1][-1]['t']>.021:
            runs.append([])
        runs[-1].append(row)
    hold=max((run[-1]['t']-run[0]['t'] for run in runs),default=0.)
    support_samples=sum(r['foot_mask']==12 for r in motion)
    high_force_samples=sum(float(row['rl_n'])>12. and float(row['rr_n'])>12. and
                           float(row['fl_n'])<4. and float(row['fr_n'])<4. and float(row['pitch'])< -1.
                           for row in log if first<=float(row['t'])<schedule['forward'])
    bad_contacts=sum(bool(r['nonfoot_contacts']) for r in motion)
    knee_contacts=sum(bool(r['proximal_shank_contacts']) for r in motion)
    post=[r for r in trace if schedule['forward']+.15<=r['t']<=schedule['halt']]
    forward=(post[-1]['x']-post[0]['x'])*math.cos(post[0]['yaw'])+(post[-1]['y']-post[0]['y'])*math.sin(post[0]['yaw'])
    ending=[r for r in trace if r['t']>cfg['end']-.6]
    states={r['state'] for r in history}

    if not before or any(r['foot_mask']!=15 or abs(r['pitch'])>.2 for r in before):
        errors.append('Did not start from measured four-foot standing')
    if emergency:
        stopped=[r for r in log if schedule['stop']+.025<=float(r['t'])<schedule['release']-.02]
        prior=[r for r in history if schedule['stop']-.1<=float(r['t'])<schedule['stop']]
        if not prior or any(r['state']!='rear_rise' for r in prior):
            errors.append('Emergency input did not interrupt the learned rise')
        if (not stopped or any(r['owner']!='emergency' or float(r['vx_command'])!=0. for r in stopped)
            or not any(r['outcome']=='emergency_stop' for r in history)):
            errors.append('Emergency did not revoke the learned controller and retain zero gait command')
        parked=[r for r in trace if schedule['stop']+.55<=r['t']<schedule['release']]
        if not parked or any(math.hypot(r['x']-parked[0]['x'],r['y']-parked[0]['y'])>=.065
                             for r in parked):
            errors.append('Emergency did not settle translation')
    else:
        if hold<.60 or high_force_samples<30:
            errors.append('Less than 0.60 s of stable physical two-rear-foot support above 1 rad')
        if not {'rear_rise','rear_hold','rear_return','stand','gait_restart','complete'}<=states:
            errors.append('Missing controlled rise, dwell, descent or confirmed ordinary gait handoff')
        touchdown=next((r['t'] for r in motion if r['foot_mask']==15 and abs(r['pitch'])<.25
                        and runs and r['t']>max(run[-1]['t'] for run in runs)),None)
        if touchdown is None:
            errors.append('Missing four-foot landing after supported hold')
    if bad_contacts or knee_contacts:
        errors.append('Unexpected body, knee or other nonfoot ground contact')
    resumed=any(int(r['handoffs'])>0 and r['owner']=='gait' for r in log) and forward>=.30
    if not resumed:
        errors.append('Did not reinitialize ordinary walking and travel 0.30 m')
    settled=bool(ending) and all(r['foot_mask']==15 and r['up']>=.93 and r['speed']<.12 for r in ending)
    if not settled:
        errors.append('Did not finish at rest on four feet')
    caught={'front_support','stand','gait_restart'}<=states and not bad_contacts and not knee_contacts
    return dict(case=case,passed=not errors,errors=errors,stable_rear_s=hold,
                peak_pitch_rad=peak,peak_front_clearance_m=max(min(r['fl_z'],r['fr_z']) for r in motion)-.028,
                rear_only_pose_samples=support_samples,rear_only_high_force_samples=high_force_samples,
                nonfoot_contact_samples=bad_contacts,proximal_shank_contact_samples=knee_contacts,
                minimum_knee_z_m=min(r['knee_z_min'] for r in motion),
                maximum_angular_speed_rad_s=max(r['spin'] for r in motion),
                maximum_torque_nm=max(float(r['peak_torque']) for r in log),
                outcome=history[-1]['outcome'],forward_after_handoff_m=forward,
                returned_after_forward_loss=caught and resumed and settled,
                termination_time_s=trace[-1]['t'])
