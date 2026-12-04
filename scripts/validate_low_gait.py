#!/usr/bin/env python3
"""Run the stock gait, an experimental low gait, or its emergency stop in Webots."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import uuid

from evaluate_skills import ROOT, WORLD, clean_environment, command
from webots_overlays import configure as configure_overlays


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case',choices=('course','reference','policy','emergency'))
    parser.add_argument('--policy',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--speed',default=.16,type=float)
    parser.add_argument('--seed',default=42,type=int)
    parser.add_argument('--timeout',default=240.,type=float)
    parser.add_argument('--show',action='store_true')
    args=parser.parse_args()
    if not os.environ.get('DISPLAY'):
        parser.error('Use an X session or xvfb-run')
    if args.case=='policy' and args.policy is None:
        parser.error('Policy acceptance needs --policy path/to/low-gait.onnx')
    if args.policy is not None and (not args.policy.is_file() or args.case in ('course','reference')):
        parser.error('Choose an existing ONNX for policy or emergency acceptance')
    if not .10<=args.speed<=.19 or not math.isfinite(args.timeout) or args.timeout<=0:
        parser.error('Provide a speed between 0.10 and 0.19 m/s and positive wall timeout')
    if not 0<=args.seed<=2147483647:
        parser.error('Invalid Webots seed')
    out=args.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    world=ROOT/'worlds'/('.sar-m32-low-'+uuid.uuid4().hex[:10]+'.wbt')
    source=WORLD.read_text().replace('randomSeed 42',f'randomSeed {args.seed}')
    source+='\nRobot { name "low gait observer" supervisor TRUE controller "skill_supervisor" }\n'
    env=clean_environment()
    finish=23.
    stop=None
    if args.case=='course':
        sequence='2.5 forward 7.5 halt'
        finish=10.
    else:
        sequence='2.5 lower 14.9 walk 16.5 forward 20.5 halt'
        if args.case=='emergency':
            stop=7.
            sequence='2.5 lower 7 stop 8.2 walk'
            finish=10.
        env.update(QUADRUPED_LOW_GAIT=str(args.policy.resolve()) if args.policy else 'reference',
                   QUADRUPED_LOW_GAIT_LOG=str(out/'low-gait.csv'),QUADRUPED_LOW_GAIT_SPEED=str(args.speed))
    scenario={'case':args.case,'end':finish,'output':str(out),'low_gait':True,'stop':stop}
    env.update(QUADRUPED_SKILL_SEQUENCE=sequence,QUADRUPED_SKILL_LOG=str(out/'controller.csv'),
               QUADRUPED_SKILL_EVALUATE=json.dumps(scenario))
    world.write_text(source)
    configure_overlays(world,('SDUog',),skills=True)
    metadata=dict(scenario,seed=args.seed,speed=args.speed,sequence=sequence,
                  model=env.get('QUADRUPED_LOW_GAIT'),status='running')
    record=out/'run.json'
    record.write_text(json.dumps(metadata,indent=2)+'\n')
    try:
        with (out/'webots.log').open('w') as log:
            child=subprocess.Popen(command(world,args.show),env=env,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,
                                   start_new_session=True)
            try:
                metadata.update(status='finished',returncode=child.wait(timeout=args.timeout))
            except (subprocess.TimeoutExpired,KeyboardInterrupt):
                os.killpg(child.pid,signal.SIGTERM)
                try:
                    child.wait(5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGKILL)
                    child.wait()
                metadata.update(status='interrupted',returncode=child.returncode)
    finally:
        record.write_text(json.dumps(metadata,indent=2)+'\n')
        world.unlink(missing_ok=True)
        world.with_name('.'+world.stem+'.wbproj').unlink(missing_ok=True)
    path=out/'report.json'
    if path.is_file():
        report=json.loads(path.read_text())
        print(json.dumps(report,indent=2))
        return int(not (metadata.get('returncode')==0 and report['passed']))
    print('No complete independent report. See '+str(out/'webots.log'))
    return 1


if __name__=='__main__':
    raise SystemExit(main())
