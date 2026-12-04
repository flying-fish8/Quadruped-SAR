#!/usr/bin/env python3
"""Run physical unknown-target search missions and preserve per-case evidence."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--maps',nargs='+',choices=['rescue','rescue-shifted','rescue-empty'],default=['rescue','rescue-shifted','rescue-empty'])
    parser.add_argument('--output',type=Path,default=ROOT/'results/rescue-suite')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    summary=[]
    for name in args.maps:
        command=[sys.executable,'-u',str(ROOT/'scripts/run.py'),'--map',name,'--mode','rescue','--timeout','1200']
        if args.headless:command.append('--headless')
        print('Running '+name,flush=True)
        run=subprocess.run(command,cwd=ROOT,capture_output=True,text=True,timeout=1220)
        (args.output/(name+'.log')).write_text(run.stdout+run.stderr)
        directory=next((line[9:] for line in run.stdout.splitlines() if line.startswith('Results: ')),None)
        passed=run.returncode==0 and directory is not None
        report=json.loads((Path(directory)/'report.json').read_text()) if directory and (Path(directory)/'report.json').exists() else {}
        passed=passed and report.get('passed') is True
        summary.append(dict(case=name,passed=passed,returncode=run.returncode,results=directory,metrics=report.get('metrics')))
        (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(('PASS' if passed else 'FAIL')+': '+str(directory),flush=True)
    return 0 if all(r['passed'] for r in summary) else 1


if __name__=='__main__':raise SystemExit(main())
