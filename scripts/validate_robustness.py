#!/usr/bin/env python3
"""Three small, reproducible perturbations; never rewrite the shipped worlds."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import datetime
import json
from pathlib import Path
import re
import subprocess
import sys
import uuid

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from common.wbt import nodes

CASES={
    'start-yaw':dict(start=[1.1,4.1,.39],yaw=1.5707963267948966),
    'victim-shift':dict(victims=[[-.65,-1.35,.85],[.9,1.45,.85],[4.9,.8,.85]]),
    'mixed-east':dict(start=[5.6,.4,.39],yaw=2.4,
                      victims=[[-1.,-1.3,.85],[.4,.9,.85],[5.1,2.,.85]],
                      baffles=[[2.75,3.15,.325],[4.2,4.25,.325]]),
}


def make_world(spec):
    text=(ROOT/'worlds/SAR_small_rescue.wbt').read_text();changes=[];victim=0
    def translation(block,point):
        return re.sub(r'\btranslation\s+[-+\d.eE]+\s+[-+\d.eE]+\s+[-+\d.eE]+',
                      'translation '+' '.join(map(str,point)),block,count=1)
    for kind,a,b,block in nodes(text):
        changed=block
        if kind=='Sduog' and 'start' in spec:
            changed=translation(block,spec['start'])
            changed=changed.replace('  sensors [',f'  rotation 0 0 1 {spec["yaw"]}\n  sensors [',1)
        if kind=='Victim':
            if 'victims' in spec:changed=translation(block,spec['victims'][victim])
            victim+=1
        if 'baffles' in spec:
            for i in range(2):
                if f'DEF BAFFLE_{i+1} ' in block:changed=translation(block,spec['baffles'][i])
        if changed!=block:changes.append((a,b,changed))
    for a,b,block in reversed(changes):text=text[:a]+block+text[b:]
    return text


def run_case(case,output,headless):
    spec=CASES[case];text=make_world(spec)
    world=ROOT/'worlds'/f'.sar-robust-{case}-{uuid.uuid4().hex[:8]}.wbt'
    world.write_text(text);location=None
    try:
        command=[sys.executable,'-u',str(ROOT/'scripts/run.py'),'--map','rescue','--mode','rescue',
                 '--world',str(world),'--timeout','1200','--results',str(output/'runs')]
        if headless:command.append('--headless')
        run=subprocess.run(command,cwd=ROOT,capture_output=True,text=True,timeout=1220)
        (output/(case+'.log')).write_text(run.stdout+run.stderr)
        location=next((line[9:] for line in run.stdout.splitlines() if line.startswith('Results: ')),None)
        report={}
        if location:
            folder=Path(location)
            (folder/'case.json').write_text(json.dumps(dict(case=case,changes=spec),indent=2)+'\n')
            (folder/'scene.wbt.txt').write_text(text)
            if (folder/'report.json').exists():report=json.loads((folder/'report.json').read_text())
        result=dict(case=case,passed=run.returncode==0 and report.get('passed') is True,
                    returncode=run.returncode,results=location,metrics=report.get('metrics'),errors=report.get('errors'))
        print(('PASS' if result['passed'] else 'FAIL')+': '+case+' '+str(location),flush=True)
        return result
    finally:
        world.unlink(missing_ok=True)
        world.with_name('.'+world.stem+'.wbproj').unlink(missing_ok=True)
        world.with_name('.'+world.stem+'.jpg').unlink(missing_ok=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',choices=list(CASES),action='append')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--jobs',type=int,choices=[1,2,3],default=1)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    output=(args.output or ROOT/'results'/('robustness-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))).resolve()
    output.mkdir(parents=True,exist_ok=False)
    print('Suite: '+str(output),flush=True)
    cases=args.case or list(CASES)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futures=[pool.submit(run_case,case,output,args.headless) for case in cases]
        results=[f.result() for f in futures]
    (output/'summary.json').write_text(json.dumps(results,indent=2)+'\n')
    return 0 if all(r['passed'] for r in results) else 1


if __name__=='__main__':raise SystemExit(main())
