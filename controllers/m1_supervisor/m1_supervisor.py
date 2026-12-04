"""Physical evaluator; no motor, pose or obstacle commands are sent to the robot."""
import csv,json,math,os
from pathlib import Path
from controller import Supervisor

s=Supervisor();dt=int(s.getBasicTimeStep());robot=s.getFromDef('SDUOG')
if 'QUADRUPED_RESULTS' not in os.environ:
 while s.step(dt)!=-1:pass
 raise SystemExit(0)
output=Path(os.environ['QUADRUPED_RESULTS']);samples=[];settled_since=None;contacts=0;terrain_contacts=0
(output/'report.json').unlink(missing_ok=True)  # A manual Webots reset begins a fresh episode.
root=Path(__file__).resolve().parents[2]
with (root/'common/m1_goal.csv').open() as f:goal=next(csv.DictReader(f))
goal_x,goal_y=float(goal['x']),float(goal['y'])
is_terrain='_flat' not in s.getWorldPath()
last_motion=2.;anchor=None;anchor_yaw=0.
while s.step(dt)!=-1:
 t=s.getTime()
 if round(t*1000)%100:continue
 x,y,z=robot.getPosition();r=robot.getOrientation()
 roll=math.atan2(r[7],r[8]);pitch=math.asin(max(-1,min(1,-r[6])));yaw=math.atan2(r[3],r[0])
 d=math.hypot(x-goal_x,y-goal_y)
 if anchor is None or math.hypot(x-anchor[0],y-anchor[1])>.08 or abs(math.atan2(math.sin(yaw-anchor_yaw),math.cos(yaw-anchor_yaw)))>.35:
  anchor=(x,y);anchor_yaw=yaw;last_motion=t
 if t>2:
  # Contacts above low terrain height reveal wall/furniture impacts, including feet.
  points=robot.getContactPoints(True)
  contacts+=sum(p.point[2]>.13 for p in points)
  terrain_contacts+=sum(4.65<p.point[0]<5.85 and .020<p.point[2]<.065 for p in points)
 samples.append(dict(t=t,x=x,y=y,z=z,roll=roll,pitch=pitch,yaw=yaw,goal_distance=d))
 if d<.24 and t>5:
  if settled_since is None:settled_since=t
 else:settled_since=None
 failed= t>2 and (abs(roll)>.75 or abs(pitch)>.75 or z<.19)
 stalled=t-last_motion>10 and d>.24
 if failed or stalled or t>=180 or (settled_since is not None and t-settled_since>=4):
  good=[p for p in samples if p['t']>2]
  travel=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(samples,samples[1:]))
  window=[p for p in samples if p['t']>t-2]
  drift=max(math.hypot(p['x']-window[0]['x'],p['y']-window[0]['y']) for p in window)
  errors=[]
  if stalled:errors.append('No physical progress for 10 seconds')
  if is_terrain and not terrain_contacts:errors.append('No elevated terrain contact recorded')
  if failed:errors.append('Fall or unsafe body height')
  if d>=.24:errors.append('Goal not reached')
  if settled_since is None or t-settled_since<4:errors.append('Goal hold not completed')
  if drift>.12:errors.append('Goal stopping drift > 0.12 m')
  if contacts:errors.append('High obstacle contacts detected')
  report=dict(passed=not errors,errors=errors,seed=42,localization='onboard Webots GPS/IMU',goal=[goal_x,goal_y],world=Path(s.getWorldPath()).name,simulation_time_s=t,
   metrics=dict(goal_error_m=d,path_length_m=travel,stop_drift_m=drift,high_contacts=contacts,terrain_contacts=terrain_contacts,
   max_tilt_rad=max(max(abs(p['roll']),abs(p['pitch'])) for p in good),
   min_height_m=min(p['z'] for p in good),max_height_m=max(p['z'] for p in good)))
  with (output/'pose.csv').open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=list(samples[0]),lineterminator='\n');w.writeheader();w.writerows(samples)
  (output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
  print('[M1]',report,flush=True)
  if os.environ.get('QUADRUPED_HOLD_VIEW')=='1':
   s.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
   while s.step(dt)!=-1:pass
  else:s.simulationQuit(0 if report['passed'] else 1)
  break
