"""Independent flat-gait acceptance from Webots pose, contacts and controller logs."""
import csv
import math

LEGS = ('fl','fr','rl','rr')


def window(rows, start, end):
    return [row for row in rows if start <= float(row['t']) <= end]


def span(rows):
    return float(rows[-1]['t'])-float(rows[0]['t']) if len(rows)>1 else 0.


def displacement(rows):
    if len(rows)<2:
        return 0.,0.
    start,finish=rows[0],rows[-1]
    dx,dy=finish['x']-start['x'],finish['y']-start['y']
    s,c=math.sin(start['yaw']),math.cos(start['yaw'])
    return dx*c+dy*s,-dx*s+dy*c


def assess_low(cfg, trace, controller, out):
    errors=[]
    case=cfg['case']
    def check(condition,message):
        if not condition:
            errors.append(message)
    if case=='course':
        active=window(trace,2.5,7.5)
        stationary=window(trace,2.,2.45)
        stopped=window(trace,9.5,10.)
        dx,dy=displacement(active)
        unsafe=sum(bool(r['trunk'] or r['proximal_shank_contacts']) for r in active)
        check(dx>.50,'The course gait did not advance at least 0.50 m')
        check(not unsafe and max(max(abs(r['roll']),abs(r['pitch'])) for r in active)<.35,
              'Unstable course gait in the flat reference run')
        check(math.hypot(*displacement(stopped))<.065,'Course gait did not settle')
        return dict(case=case,passed=not errors,errors=errors,
                    distance_x_m=dx,drift_y_m=dy,mean_forward_m_s=dx/span(active),
                    stand_height_m=sum(r['z'] for r in stationary)/len(stationary),
                    drive_mean_height_m=sum(r['z'] for r in active)/len(active),
                    min_drive_height_m=min(r['z'] for r in active),abnormal_samples=unsafe)
    with (out/'low-gait.csv').open() as file:
        low=list(csv.DictReader(file))
    moving=[r for r in low if r['stage']=='driving']
    check(bool(moving),'The low gait did not enter its guarded driving stage')
    if not moving:
        return dict(case=case,passed=False,errors=errors,last_state=low[-1]['stage'],reason=low[-1]['reason'])
    active=window(trace,float(moving[0]['t']),float(moving[-1]['t']))
    if case=='emergency':
        stop=float(cfg['stop'])
        latched=window(controller,stop+.04,cfg['end'])
        post=window(trace,stop+.65,cfg['end'])
        drift=math.hypot(*displacement(post))
        check(low[-1]['stage']=='aborted' and low[-1]['reason']=='emergency_stop',
              'Low gait did not relinquish ownership at emergency stop')
        check(latched and all(r['owner']=='emergency' for r in latched),'Emergency protection did not latch')
        check(drift<.12,'Robot did not remain stationary after the emergency transient')
        return dict(case=case,passed=not errors,errors=errors,drive_s=span(active),drift_after_stop_m=drift,
                    last_state=low[-1]['stage'],reason=low[-1]['reason'])

    dx,dy=displacement(active)
    core=window(active,active[0]['t']+.55,active[-1]['t'])
    masks=[r['foot_mask'] for r in core]
    reported=[int(r['feet']) for r in moving]
    foot_changes={leg.upper():sum(bool(a&(1<<i))!=bool(b&(1<<i)) for a,b in zip(masks,masks[1:]))
                  for i,leg in enumerate(LEGS)}
    diagonal={str(mask):masks.count(mask) for mask in (6,9)}
    bad=sum(bool(r['trunk'] or r['proximal_shank_contacts']) for r in active)
    heights=[r['z'] for r in core]
    tilt=max(max(abs(r['roll']),abs(r['pitch'])) for r in active)
    yaw=math.remainder(active[-1]['yaw']-active[0]['yaw'],math.tau)
    torque=max(float(r['max_torque']) for r in moving)
    ordinary=window(trace,16.5,20.5)
    final=window(trace,22.1,23.)
    resumed=any(r['input']=='walk' and r['owner']=='handoff' for r in controller)
    forward_after=displacement(ordinary)[0]
    check(low[-1]['stage']=='completed','Low gait failed to stand and surrender control')
    check(span(active)>=5.85 and dx>=.48,'Did not sustain at least 0.48 m in the low stage')
    check(len(heights) and all(.167<=h<=.264 for h in heights),'Height left the flat low-gait envelope')
    check(abs(dy)<.20 and abs(yaw)<.35 and tilt<.33,'Low gait has excessive drift or attitude error')
    check(min(foot_changes.values())>=6 and min(diagonal.values())>=8,
          'Independent contacts did not show repeated diagonal support')
    check(bad==0,'Trunk or proximal shank contacted the floor during low gait')
    check(torque<=20.001,'Low gait exceeded the configured torque bound')
    check(resumed and forward_after>.35 and math.hypot(*displacement(final))<.09,
          'Normal gait handoff, subsequent travel or final stop failed')
    return dict(case=case,passed=not errors,errors=errors,
                drive_s=span(active),distance_x_m=dx,mean_forward_m_s=dx/max(.001,span(active)),
                drift_y_m=dy,yaw_delta_rad=yaw,max_tilt_rad=tilt,
                height_min_m=min(heights,default=0),height_max_m=max(heights,default=0),
                height_mean_m=sum(heights)/max(1,len(heights)),
                independent_foot_contact_transitions=foot_changes,independent_diagonal_samples=diagonal,
                force_diagonal_samples={str(mask):reported.count(mask) for mask in (6,9)},
                min_knee_height_m=min(r['knee_z_min'] for r in active),abnormal_samples=bad,
                max_torque_nm=torque,after_handoff_distance_m=forward_after,
                last_state=low[-1]['stage'],reason=low[-1]['reason'])
