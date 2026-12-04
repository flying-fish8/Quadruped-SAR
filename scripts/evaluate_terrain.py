#!/usr/bin/env python3
"""Run paired chassis trials in real Webots and preserve the measured results."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import uuid

from m31_scenes import LANES, RIDGE_PASSAGE, RIDGE_WIDTH, TRIALS, rubble_stones, scene
from webots_overlays import configure as configure_overlays

ROOT = Path(__file__).resolve().parents[1]


def run(output, case, seed, mobility, timeout, show, low_passage, step_policy):
    trial=TRIALS[case]
    out=output/f'{case}-{seed}'
    out.mkdir()
    world=ROOT/'worlds'/f'.sar-m31-{uuid.uuid4().hex[:10]}.wbt'
    cfg=dict(**asdict(trial),case=case,seed=seed,lanes=LANES,enhanced=mobility)
    if case=='ridge':
        cfg.update(ridge_width_m=RIDGE_WIDTH,passage_width_m=RIDGE_PASSAGE)
    source=scene(case,seed)
    (out/'scene.wbt.txt').write_text(source)
    world.write_text(source)
    configure_overlays(world,LANES)
    env={k:v for k,v in os.environ.items() if not k.startswith('QUADRUPED_')}
    env.update(QUADRUPED_MODE='terrain-probe',QUADRUPED_RESULTS=str(out),
               QUADRUPED_TERRAIN_MEASUREMENT=json.dumps(cfg),
               QUADRUPED_PROBE=f'{trial.kind} {trial.goal} {trial.speed} {trial.value}')
    if mobility:
        env['QUADRUPED_MOBILITY']='1'
    if case.startswith('skill-'):
        env['QUADRUPED_TRAVERSE_PROBE']='1'
    if low_passage:
        env['QUADRUPED_LOW_PASSAGE']=str(low_passage)
        cfg['low_passage_policy']=low_passage.name
        env['QUADRUPED_TERRAIN_MEASUREMENT']=json.dumps(cfg)
    if step_policy:
        env['QUADRUPED_ACTIVE_STEP']=str(step_policy)
        cfg['step_policy']=step_policy.name
        if trial.kind=='rubble':
            cfg['rubble_end_m']=max(x+size*.5 for _,x,_,_,size in rubble_stones(seed,trial.value))
        env['QUADRUPED_TERRAIN_MEASUREMENT']=json.dumps(cfg)
    webots=str(Path(env['WEBOTS_HOME'])/'webots') if env.get('WEBOTS_HOME') else shutil.which('webots')
    command=([webots,'--mode=realtime','--stdout','--stderr',str(world)] if show else
             [webots,'--mode=fast','--batch','--no-rendering','--minimize','--stdout','--stderr',str(world)])
    meta=dict(command=command,configuration=cfg,status='running')
    (out/'run.json').write_text(json.dumps(meta,indent=2)+'\n')
    try:
        with (out/'webots.log').open('w') as log:
            process=subprocess.Popen(command,env=env,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                meta['returncode']=process.wait(timeout=timeout)
                meta['status']='finished'
            except (subprocess.TimeoutExpired,KeyboardInterrupt):
                os.killpg(process.pid,signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL)
                    process.wait()
                meta['status']='interrupted'
                raise
    finally:
        (out/'run.json').write_text(json.dumps(meta,indent=2)+'\n')
        world.unlink(missing_ok=True)
        world.with_name('.'+world.stem+'.wbproj').unlink(missing_ok=True)
    report=out/'report.json'
    if meta['returncode'] or not report.exists():
        raise RuntimeError(f'{case}: no physical report, see {out}')
    result=json.loads(report.read_text())
    print(case, seed, *(f"{k}={v['traversed']}" for k,v in result['robots'].items()),flush=True)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='*', metavar='CASE', help='Choose from '+', '.join(TRIALS))
    parser.add_argument('--output',type=Path)
    parser.add_argument('--jobs',type=int,choices=(1,2,3),default=2)
    parser.add_argument('--seed',action='append',type=int)
    parser.add_argument('--mobility',action='store_true',help='Use the measured-progress legged motion adapter')
    parser.add_argument('--timeout',type=float,default=250.)
    parser.add_argument('--show',action='store_true',help='Observe one trial in a real-time Webots window')
    parser.add_argument('--low-passage',type=Path,help='Use the v2 learned low gait in the two tunnel fixtures')
    parser.add_argument('--step-policy',type=Path,help='Use learned active stepping in an explicit step, stair or rubble fixture')
    args=parser.parse_args()
    if any(case not in TRIALS for case in args.cases):
        parser.error('Unknown case')
    if args.show and (len(args.cases)!=1 or len(args.seed or [42])!=1):
        parser.error('--show requires one case and one seed')
    if args.low_passage:
        args.low_passage=args.low_passage.resolve()
        if not args.low_passage.is_file() or not args.cases or any(case not in ('skill-tunnel','skill-tunnel-low') for case in args.cases):
            parser.error('--low-passage requires an existing ONNX and explicit tunnel cases')
    if args.step_policy:
        args.step_policy=args.step_policy.resolve()
        allowed=('skill-step-25','skill-step-35','skill-step-45','skill-stairs-25','skill-rubble')
        if not args.step_policy.is_file() or not args.cases or any(case not in allowed for case in args.cases):
            parser.error('--step-policy requires an existing ONNX and explicit step, stair or rubble cases')
    if not os.environ.get('DISPLAY'):
        parser.error('An X server is required. Use xvfb-run -a without a desktop.')
    output=(args.output or ROOT/'results'/datetime.datetime.now().strftime('m31-%Y%m%d-%H%M%S')).resolve()
    output.mkdir(parents=True,exist_ok=False)
    jobs=[(case,seed) for seed in args.seed or [42] for case in args.cases or TRIALS]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        reports=[pool.submit(run,output,case,seed,args.mobility,args.timeout,args.show,args.low_passage,args.step_policy) for case,seed in jobs]
        (output/'summary.json').write_text(json.dumps([result.result() for result in reports],indent=2)+'\n')


if __name__=='__main__':
    main()
