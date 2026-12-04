#!/usr/bin/env python3
"""Run fresh physical M1 cases; accept only reports accompanied by successful exit."""
import argparse,datetime,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--cases',nargs='+',choices=['m1-flat','m1','m1-shifted'],default=['m1-flat','m1','m1-shifted'])
 p.add_argument('--include-m0',action='store_true')
 p.add_argument('--headless',action='store_true')
 p.add_argument('--timeout',type=float,default=300)
 a=p.parse_args();summary=[]
 folder=ROOT/'results'/('m1-suite-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
 folder.mkdir(parents=True)
 cases=[(c,'autonomous') for c in a.cases]+([('small','validate')] if a.include_m0 else [])
 for name,mode in cases:
  cmd=[sys.executable,'-u',str(ROOT/'scripts/run.py'),'--map',name,'--mode',mode,'--timeout',str(a.timeout)]
  if a.headless:cmd.append('--headless')
  print('Running '+name,flush=True)
  try:
   r=subprocess.run(cmd,cwd=ROOT,text=True,capture_output=True,timeout=a.timeout+15)
   print(r.stdout+r.stderr,flush=True)
   (folder/(name+'.log')).write_text(r.stdout+r.stderr)
   location=next((line[len('Results: '):] for line in r.stdout.splitlines() if line.startswith('Results: ')),None)
   report=Path(location)/'report.json' if location else None
   passed=r.returncode==0 and report is not None and report.is_file() and json.loads(report.read_text()).get('passed') is True
   summary.append(dict(case=name,mode=mode,returncode=r.returncode,passed=passed,results=location))
  except subprocess.TimeoutExpired:
   summary.append(dict(case=name,mode=mode,passed=False,error='outer timeout'))
  (folder/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
 print('Suite: '+str(folder/'summary.json'),flush=True)
 return 0 if all(c['passed'] for c in summary) else 1
if __name__=='__main__':raise SystemExit(main())
