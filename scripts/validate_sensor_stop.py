#!/usr/bin/env python3
"""Inject missing lidar scans and verify physical stop, independent of success cases."""
import csv,datetime,json,math,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
if __name__=='__main__':
 cmd=[sys.executable,'-u',str(ROOT/'scripts/run.py'),'--map','m1','--mode','autonomous','--headless','--lidar-fault-at','8','--timeout','180']
 r=subprocess.run(cmd,cwd=ROOT,capture_output=True,text=True,timeout=195)
 print(r.stdout+r.stderr,flush=True)
 location=next((line[len('Results: '):] for line in r.stdout.splitlines() if line.startswith('Results: ')),None)
 if location is None:raise SystemExit('No result directory')
 folder=Path(location);report=json.loads((folder/'report.json').read_text())
 with (folder/'controller.csv').open() as f:control=[s for s in csv.DictReader(f) if float(s['time_s'])>8.2]
 with (folder/'pose.csv').open() as f:poses=[s for s in csv.DictReader(f) if float(s['t'])>9.]
 zero=bool(control) and all(all(abs(float(s[k]))<1e-6 for k in ['vx_command','vy_command','wz_command']) for s in control)
 drift=max((math.hypot(float(s['x'])-float(poses[0]['x']),float(s['y'])-float(poses[0]['y'])) for s in poses),default=999)
 passed=r.returncode==1 and report['passed'] is False and zero and drift<.1 and report['metrics']['high_contacts']==0
 result=dict(passed=passed,expected_mission_failure=True,mission_returncode=r.returncode,zero_commands_after_fault=zero,post_fault_drift_m=drift)
 (folder/'sensor-stop-report.json').write_text(json.dumps(result,indent=2)+'\n')
 print(json.dumps(result),flush=True)
 raise SystemExit(0 if passed else 1)
