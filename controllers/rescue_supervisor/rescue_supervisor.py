"""Independent physical/visual task evaluator; never supplies navigation input."""
import csv
import json
import math
import os
from pathlib import Path
from controller import Supervisor
from passage_metrics import PassageMetrics

s=Supervisor();dt=int(s.getBasicTimeStep());robot=s.getFromDef('SDUOG')
if 'QUADRUPED_RESULTS' not in os.environ:
    while s.step(dt)!=-1:pass
    raise SystemExit(0)
out=Path(os.environ['QUADRUPED_RESULTS']);(out/'report.json').unlink(missing_ok=True)
(out/'rescue.json').unlink(missing_ok=True)
children=s.getRoot().getField('children')
truth=[]
for i in range(children.getCount()):
    n=children.getMFNode(i)
    if n.getTypeName()=='Victim':truth.append(dict(name=n.getField('name').getSFString(),position=n.getPosition()[:2]))
samples=[];contacts=0;confirmed={};observed={};seen_ids=set();done_since=None
mission={};max_tilt=0;errors=[];last_report=0
passage=PassageMetrics(json.loads(os.environ['QUADRUPED_PASSAGE_VALIDATION'])) if 'QUADRUPED_PASSAGE_VALIDATION' in os.environ else None
while s.step(dt)!=-1:
    t=s.getTime()
    if round(t*1000)%100:continue
    x,y,z=robot.getPosition();r=robot.getOrientation()
    roll=math.atan2(r[7],r[8]);pitch=math.asin(max(-1,min(1,-r[6])));yaw=math.atan2(r[3],r[0])
    samples.append(dict(t=t,x=x,y=y,z=z,roll=roll,pitch=pitch,yaw=yaw))
    authorized_low=False
    if t>2:
        ground_contacts=robot.getContactPoints(True)
        contacts+=sum(p.point[2]>.13 for p in ground_contacts)
        max_tilt=max(max_tilt,abs(roll),abs(pitch))
        if passage:
            authorized_low=passage.sample(t,x,y,z,roll,pitch,r,ground_contacts)
    try:mission=json.loads((out/'rescue.json').read_text())
    except (OSError,ValueError):pass
    for v in mission.get('victims',[]):
        if v['id'] not in seen_ids:
            seen_ids.add(v['id']);observed[v['id']]=dict(first_seen=t,pose=[x,y,yaw])
        if v['confirmed'] and v['id'] not in confirmed:
            nearest=min(enumerate(truth),key=lambda a:math.hypot(v['x']-a[1]['position'][0],v['y']-a[1]['position'][1]),default=None)
            error=math.hypot(v['x']-nearest[1]['position'][0],v['y']-nearest[1]['position'][1]) if nearest else 999
            distance=math.hypot(x-nearest[1]['position'][0],y-nearest[1]['position'][1]) if nearest else 999
            window=[p for p in samples if p['t']>t-1.5]
            drift=max(math.hypot(p['x']-window[0]['x'],p['y']-window[0]['y']) for p in window)
            confirmed[v['id']]=dict(time=t,truth=nearest[0] if nearest else None,estimate=[v['x'],v['y']],error_m=error,physical_range_m=distance,confirmation_drift_m=drift)
            s.exportImage(str(out/f'confirmed-{v["id"]}.jpg'),85)
            print('[RESCUE] confirmation',confirmed[v['id']],flush=True)
    if mission.get('finished'):
        if done_since is None:done_since=t
    else:done_since=None
    fall=t>2 and (abs(roll)>.75 or abs(pitch)>.75 or (z<.19 and not authorized_low))
    window=[p for p in samples if p['t']>t-15]
    # Replanning is still navigation: keep the same physical stall test active.
    stalled=mission.get('state') in ('exploring','approaching','replanning') and len(window)>=149 and max(math.hypot(p['x']-x,p['y']-y) for p in window)<.08 and max(abs(math.atan2(math.sin(p['yaw']-yaw),math.cos(p['yaw']-yaw))) for p in window)<.35
    completed=done_since is not None and t-done_since>3
    if fall or stalled or t>=1000 or completed:
        if fall:errors.append('Fall or unsafe body height')
        if stalled:errors.append('No physical navigation progress for 15 seconds')
        if not completed:errors.append('Search did not complete')
        if mission.get('state')=='search_blocked':errors.append('Online reachable map disconnected; search stopped')
        if mission.get('state')=='motion_blocked':errors.append('Motion recovery exhausted or rear retreat blocked')
        valid=[v for v in confirmed.values() if v['error_m']<.45 and .55<v['physical_range_m']<1.55 and v['confirmation_drift_m']<.08]
        matched={v['truth'] for v in valid}
        if len(matched)!=len(truth):errors.append('Not every physical victim was confirmed accurately and at rest')
        if len(confirmed)>len(truth) or len({v['truth'] for v in confirmed.values()})<len(confirmed):errors.append('False or duplicate confirmations')
        if contacts:errors.append('High obstacle contacts detected')
        coverage=mission.get('searched',0)/max(1,mission.get('reachable',0))
        if coverage<.90:errors.append('Insufficient camera search coverage of online reachable free cells')
        travel=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(samples,samples[1:]))
        passage_record=passage.report((x,y),confirmed) if passage else None
        if passage_record:
            errors.extend(passage_record['errors'])
        report=dict(passed=not errors,errors=errors,world=Path(s.getWorldPath()).name,simulation_time_s=t,localization='onboard GPS/IMU; not SLAM',perception='RGB red marker segmentation; known 0.4 m diameter; no Recognition API',truth=truth,confirmations=confirmed,metrics=dict(victims_total=len(truth),confirmed_valid=len(matched),confirmed_reported=len(confirmed),coverage=coverage,reachable_cells=mission.get('reachable',0),exploration_goals=mission.get('exploration_goals',0),path_length_m=travel,high_contacts=contacts,max_tilt_rad=max_tilt))
        if passage_record:
            report['low_passage']=passage_record
        (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        with (out/'pose.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(samples[0]));w.writeheader();w.writerows(samples)
        print('[RESCUE] final',report,flush=True)
        if os.environ.get('QUADRUPED_HOLD_VIEW')=='1':
            s.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
            while s.step(dt)!=-1:pass
        else:s.simulationQuit(0 if report['passed'] else 1)
        break
