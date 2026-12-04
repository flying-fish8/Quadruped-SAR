#!/usr/bin/env python3
"""Run or observe independent, torque-driven SDUog skills in Webots."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import uuid
from acceptance_ui import skill_context, wait_for_webots
from webots_overlays import configure as configure_overlays

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / 'worlds/SAR_sduog_skills.wbt'
RECOVERY_POSES = {
    'side': ('1 0 0 1.57079632679', .225),
    'side-right': ('1 0 0 -1.57079632679', .225),
    'back': ('1 0 0 3.14159265359', .14),
    'prone': ('0 0 1 0', .125),
}
ACTIONS = {
    'lie': 'lie',
    'lower': 'lower',
    'raise': 'raise',
    'paw': 'paw',
    'front': 'front',
    'roll': 'roll',
    'rear': 'rear',
    **dict.fromkeys(RECOVERY_POSES, 'recover'),
}
STOP_ACTIONS = {'lie': 3.0, 'stand': 6.1, 'lower': 3.0, 'raise': 3.0, 'paw': 5.05, 'front': 3.1,
                'prone': 3.1, 'side': .72, 'side-right': .72, 'back': 3.1, 'roll': 3.48, 'rear': 3.12}
REAR_CASES = ('rear-balance','stop-rear-balance')
CASES = (*ACTIONS, 'stop-gait', *(f'stop-{case}' for case in STOP_ACTIONS), *REAR_CASES)
DEFAULT_CASES = ('lie', 'lower', 'raise', 'paw', 'front', *RECOVERY_POSES, 'stop-gait',
                 'stop-lie', 'stop-stand', 'stop-lower', 'stop-raise', 'stop-paw',
                 'stop-front', 'stop-prone', 'stop-back')


def plan(case):
    if case == 'rear-balance':
        return [(2.5,'rear'),(14.,'forward'),(18.5,'halt')],21.
    if case == 'stop-rear-balance':
        return [(2.5,'rear'),(3.22,'stop'),(4.1,'walk'),(5.5,'release'),
                (6.2,'stand'),(9.2,'walk'),(10.7,'forward'),(15.2,'halt')],17.7
    if case == 'rear':
        return [(2.5,'rear'),(12.6,'walk'),(14.1,'forward'),(18.6,'halt')], 21.
    if case == 'roll':
        return [(2.5,'roll'),(14.5,'walk'),(16.,'forward'),(20.5,'halt')], 23.
    if case == 'stop-gait':
        return [(2.5, 'forward'), (4., 'stop'), (5.1, 'walk'), (6.2, 'release'),
                (6.8, 'stand'), (9.6, 'walk'), (11., 'forward'), (15., 'halt')], 17.
    if case.startswith('stop-'):
        base = case[5:]
        stop = STOP_ACTIONS[base]
        first = .43 if base.startswith('side') else 2.5
        retry = 'recover' if base in RECOVERY_POSES or base == 'roll' else 'stand'
        walk = stop+(9.4 if retry == 'recover' else 7.0)
        onset = [(2.5, 'lie'), (5.3, 'stand')] if base == 'stand' else [(first, ACTIONS[base])]
        return [*onset, (stop, 'stop'), (stop+1.1, 'walk'),
                (stop+2.4, 'release'), (stop+3.9, retry), (walk, 'walk'),
                (walk+1.5, 'forward'), (walk+5.5, 'halt')], walk+7.5
    action = ACTIONS[case]
    schedule = [(.43 if case.startswith('side') else 2.5, action)]
    if action in ('lie', 'lower', 'raise', 'front'):
        schedule.append((6.6, 'stand'))
    schedule += [(10.8, 'walk'), (12.3, 'forward'), (16.8, 'halt')]
    return schedule, 19.


def command(world, interactive):
    webots = str(Path(os.environ['WEBOTS_HOME'])/'webots') if os.environ.get('WEBOTS_HOME') else shutil.which('webots')
    if not webots:
        raise RuntimeError('Webots executable missing')
    return [webots, '--mode=realtime', str(world)] if interactive else [
        webots, '--mode=fast', '--batch', '--no-rendering', '--minimize', '--stdout', '--stderr', str(world)]


def clean_environment():
    return {key: value for key, value in os.environ.items() if not key.startswith('QUADRUPED_')}


def run_case(case, seed, out, timeout, show, rear_policy):
    schedule, end = plan(case)
    out = out / case
    out.mkdir()
    world = ROOT / 'worlds' / f'.sar-m32-{uuid.uuid4().hex[:10]}.wbt'
    source = WORLD.read_text().replace('randomSeed 42', f'randomSeed {seed}')
    pose = case.removeprefix('stop-')
    if pose in RECOVERY_POSES:
        orientation, z = RECOVERY_POSES[pose]
        source = source.replace('translation 0 0 0.39', f'translation 0 0 {z}')
        source = source.replace('rotation 0 0 1 0', f'rotation {orientation}')
    source += '\nRobot { name "skill observer" supervisor TRUE controller "skill_supervisor" }\n'
    args = command(world, show)
    env = clean_environment()
    interrupted = (ACTIONS.get(pose, pose) if case.startswith('stop-') else None)
    env.update(QUADRUPED_SKILL_LOG=str(out/'controller.csv'),
               QUADRUPED_SKILL_SEQUENCE=' '.join(f'{t} {action}' for t, action in schedule),
               QUADRUPED_SKILL_EVALUATE=json.dumps(dict(case=case, schedule=schedule,
                   end=end, interrupted=interrupted, output=str(out))))
    if case in REAR_CASES:
        env['QUADRUPED_REAR_POLICY']=str(rear_policy)
        env['QUADRUPED_REAR_LOG']=str(out/'rear-balance.csv')
    if pose in RECOVERY_POSES:
        env['QUADRUPED_SKILL_START_RESTING'] = '1'
    metadata = dict(command=args, case=case, seed=seed, schedule=schedule, status='running')
    if show:
        metadata['acceptance'] = skill_context(case, seed)
        env['QUADRUPED_HOLD_VIEW'] = '1'
    if case in REAR_CASES:
        metadata['rear_policy']=str(rear_policy)
    record = out/'run.json'
    record.write_text(json.dumps(metadata, indent=2)+'\n')
    world.write_text(source)
    configure_overlays(world,('SDUog',),skills=True)
    (out/'scene.wbt.txt').write_text(source)
    report = out/'report.json'
    server = None
    try:
        if show:
            from live_navigation import start_server
            server = start_server(out)
            url = f'http://127.0.0.1:{server.server_port}/'
            print('Live dashboard:', url, flush=True)
            subprocess.Popen([sys.executable, '-m', 'webbrowser', '-t', url],
                             env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        with (out/'webots.log').open('w') as log:
            process = subprocess.Popen(args, env=env, cwd=ROOT, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            try:
                metadata['returncode'] = wait_for_webots(process, timeout, report, show)
                metadata['status'] = 'finished'
            except (subprocess.TimeoutExpired, KeyboardInterrupt):
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                metadata['status'] = 'interrupted'
                metadata['returncode'] = process.returncode
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        record.write_text(json.dumps(metadata, indent=2)+'\n')
        world.unlink(missing_ok=True)
        world.with_name('.'+world.stem+'.wbproj').unlink(missing_ok=True)
    if report.exists():
        result = json.loads(report.read_text())
        expected = 0 if show else int(not result['passed'])
        if metadata['returncode'] != expected:
            result['passed'] = False
            result['errors'].append('Unexpected Webots exit code')
    else:
        result = dict(case=case, passed=False, errors=['No complete physical report'])
    print(f'{"PASS" if result["passed"] else "FAIL"} {case} {out}', flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='*', metavar='CASE', help=', '.join(CASES))
    parser.add_argument('--interactive', action='store_true', help='Open the keyboard skill showcase')
    parser.add_argument('--experimental', action='store_true', help='Enable trial roll and rear keys in the showcase')
    parser.add_argument('--rear-policy',type=Path,help='Use a rear balance ONNX in the rear-balance cases or the keyboard showcase')
    parser.add_argument('--show', action='store_true', help='Show one scripted case in real time')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--jobs', type=int, choices=(1, 2, 3), default=2)
    parser.add_argument('--timeout', type=float, default=180.)
    args = parser.parse_args()
    if args.rear_policy:
        args.rear_policy=args.rear_policy.resolve()
        if not args.rear_policy.is_file() or (not args.interactive and not any(c in REAR_CASES for c in args.cases)):
            parser.error('--rear-policy needs an existing ONNX and a rear-balance case or --interactive')
    elif any(c in REAR_CASES for c in args.cases):
        parser.error('The rear-balance cases require --rear-policy')
    if not os.environ.get('DISPLAY'):
        parser.error('Use an active desktop session or xvfb-run -a.')
    if not os.access(ROOT/'controllers/sduog_rl/sduog_rl',os.X_OK):
        parser.error('Build the SDUog controller with bash scripts/build.sh')
    if not 0 <= args.seed <= 2147483647 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('Provide a nonnegative Webots seed and a positive wall timeout')
    if args.experimental and not args.interactive:
        parser.error('--experimental enables keys during --interactive')
    if args.interactive:
        if args.cases or args.show:
            parser.error('--interactive opens the showcase without a test sequence')
        env = clean_environment()
        if args.experimental:
            env['QUADRUPED_SKILL_EXPERIMENTAL'] = '1'
        if args.rear_policy:
            env['QUADRUPED_REAR_POLICY']=str(args.rear_policy)
        configure_overlays(WORLD,('SDUog',),skills=True)
        return subprocess.call(command(WORLD, True), cwd=ROOT, env=env)
    if args.show and len(args.cases) != 1:
        parser.error('--show requires one named case')
    selected = args.cases or DEFAULT_CASES
    if any(case not in CASES for case in selected) or len(set(selected)) != len(selected):
        parser.error('Select distinct cases from '+', '.join(CASES))
    out = (args.output or ROOT/'results'/datetime.now().strftime('m32-%Y%m%d-%H%M%S-%f')).resolve()
    out.mkdir(parents=True, exist_ok=False)
    print('Results:', out, flush=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        runs = [pool.submit(run_case, case, args.seed, out, args.timeout, args.show,args.rear_policy) for case in selected]
        results = [job.result() for job in runs]
    (out/'summary.json').write_text(json.dumps(results, indent=2)+'\n')
    return int(not all(result['passed'] for result in results))


if __name__ == '__main__':
    raise SystemExit(main())
