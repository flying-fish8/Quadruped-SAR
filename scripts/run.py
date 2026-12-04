#!/usr/bin/env python3
"""Launch Webots locomotion, navigation or rescue with physical acceptance reports."""
import argparse
import atexit
import datetime
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import uuid

from m24_scenes import CASES, DISASTER_CASES, ENCOUNTERS, SIDE_RECOVERY_CASES, members
from acceptance_ui import run_context, wait_for_webots
from webots_overlays import CAMERA_LAYOUTS, configure as configure_overlays

ROOT = Path(__file__).resolve().parents[1]
VALIDATION_MODES = ('validate', 'autonomous', 'rescue', 'team', 'coop')
ABLATIONS = ('distance-bids', 'step-reference', 'low-reference', 'no-local-search', 'stop-on-fall')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', choices=['motion', 'small', 'medium', 'large', 'm1-flat', 'm1', 'm1-shifted', 'showcase', 'rescue', 'rescue-shifted', 'rescue-empty', 'rescue-passage', 'team'], default='motion')
    parser.add_argument('--mode', choices=['keyboard', 'demo', 'validate', 'autonomous', 'rescue', 'team', 'coop'], default='keyboard')
    parser.add_argument('--no-visualize',action='store_true',help='Disable visualization for motion/performance comparison')
    parser.add_argument('--visualize',action='store_true',help='Publish live controller state and render the Webots navigation Display')
    parser.add_argument('--live',action='store_true',help='Serve and open a read-only local live dashboard')
    parser.add_argument('--ai', choices=('mock','api'), help='Enable the local AI command desk and live dashboard')
    parser.add_argument('--live-port',type=int,default=0,help='Dashboard loopback port (default: automatic)')
    parser.add_argument('--keep-view',type=float,default=0,help='Keep dashboard server available after simulation, in seconds')
    parser.add_argument('--realtime',action='store_true',help='Run at real time for presentation')
    parser.add_argument('--reset-view',action='store_true',help='Reset managed robot overlay layout')
    parser.add_argument('--camera',choices=CAMERA_LAYOUTS,help='Initial RGB overlays in rescue modes')
    parser.add_argument('--hold',action='store_true',help='Pause after evaluation; the wall timeout applies until a report is ready')
    parser.add_argument('--lidar-fault-at',type=float,help='Test only: inject missing lidar scans at this simulation time')
    parser.add_argument('--headless', action='store_true', help='Needs an X server; use xvfb-run on CI')
    parser.add_argument('--timeout', type=float, default=180, help='Wall-clock limit for validation (seconds)')
    parser.add_argument('--results', type=Path, help='Parent directory for a new per-run results directory')
    parser.add_argument('--world', type=Path, help='Test override: rescue world directly inside this project worlds directory')
    parser.add_argument('--fleet', choices=CASES, help='M2.4 heterogeneous or dual flow fixture')
    parser.add_argument('--classic-look', action='store_true', help='Use the original research station presentation')
    parser.add_argument('--adaptive-skills', action='store_true', help='Enable sensor-guarded SDUog self-righting')
    parser.add_argument('--low-passage',type=Path,help='Use a v2 low-passage policy in a sensor-equipped fixture')
    parser.add_argument('--step-policy',type=Path,help='Use an active-step policy in a sensor-equipped fleet')
    parser.add_argument('--full-search', action='store_true', help='Shared M2.3 full search evaluator')
    parser.add_argument('--encounter', choices=['wide','narrow','outage'], help='Physical peer traffic fixture')
    parser.add_argument('--seed', type=int, default=42, help='Full search fixture seed')
    parser.add_argument('--swap-starts', action='store_true', help='Swap robot start poses for a matched full-search block')
    parser.add_argument('--handoff-test', action='store_true', help='Inject a stopped controller in a cooperative full search')
    parser.add_argument('--ablation', choices=ABLATIONS, help='Change one decision or action source for a disaster benchmark')
    args = parser.parse_args()
    if args.classic_look and args.fleet != 'disaster-showcase':
        parser.error('--classic-look requires --fleet disaster-showcase')
    passage_fixture=args.map=='rescue-passage'
    disaster=args.fleet in DISASTER_CASES
    if args.ablation and (not disaster or args.ai or (args.ablation=='stop-on-fall' and args.fleet!='disaster-recovery')):
        parser.error('--ablation requires a disaster fleet without AI; stop-on-fall requires disaster-recovery')
    if disaster:
        args.low_passage=args.low_passage or ROOT/'training/artifacts/low-gait-m3r11.onnx'
        args.step_policy=args.step_policy or ROOT/'training/artifacts/active-step-m3r2.onnx'
    if passage_fixture and (not args.low_passage or args.world or args.full_search or args.swap_starts):
        parser.error('rescue-passage needs --low-passage and uses its own world and observer')
    if args.low_passage:
        args.low_passage=args.low_passage.resolve()
        if not (passage_fixture or disaster) or not args.low_passage.is_file():
            parser.error('--low-passage requires a passage or disaster fixture and an existing ONNX')
        args.adaptive_skills=True
    if args.fleet=='active-step' and not args.step_policy:
        parser.error('The active-step fleet requires --step-policy')
    if args.step_policy:
        args.step_policy=args.step_policy.resolve()
        if not (args.fleet=='active-step' or disaster) or not args.step_policy.is_file():
            parser.error('--step-policy requires an active-step or disaster fleet and an existing ONNX')
        args.adaptive_skills=True
    if args.ai:
        if args.mode not in ('rescue','team','coop') or args.encounter or args.fleet in ENCOUNTERS:
            parser.error('--ai requires an autonomous rescue mission without an encounter fixture')
        args.live=True
    if args.ai=='api':
        from ai_model import ModelError, settings
        try:
            settings()
        except ModelError as error:
            parser.error(error.detail+' 参见 docs/USAGE.md。')
    if args.fleet and (args.map!='team' or args.mode!='coop' or args.encounter or args.handoff_test or args.world or args.swap_starts):
        parser.error('--fleet requires --map team --mode coop without additional scenario options')
    if not 0 <= args.seed <= 2147483647 or ((args.seed!=42 or args.swap_starts) and not (args.full_search or args.fleet or passage_fixture)):
        parser.error('Custom seed requires --full-search, --fleet or rescue-passage')
    if args.full_search and args.mode not in ('rescue','team','coop'):
        parser.error('--full-search requires rescue, team or coop')
    if args.encounter and (args.mode != 'coop' or args.full_search or args.world):
        parser.error('--encounter requires --map team --mode coop, without other world options')
    if args.full_search and args.world:
        parser.error('--full-search uses the matched search world')
    if args.handoff_test and (args.mode != 'coop' or not args.full_search):
        parser.error('--handoff-test requires --mode coop --full-search')

    if args.world is not None:
        args.world=args.world.resolve()
        if args.mode!='rescue' or args.world.parent!=ROOT/'worlds' or args.world.suffix!='.wbt' or not args.world.is_file():
            parser.error('--world requires rescue mode and an existing .wbt directly inside this project worlds directory')
    if (args.map == 'team') != (args.mode in ('team','coop')):
        parser.error('The team world and mode must be used together: --map team --mode team or coop')
    if args.map.startswith('rescue') != (args.mode=='rescue'):
        parser.error('Rescue worlds require --mode rescue, and rescue mode requires --map rescue[-shifted/-empty]')
    if (args.map.startswith('m1') or args.map=='showcase') and args.mode != 'autonomous':
        parser.error('M1 courses require --mode autonomous')
    if args.mode == 'autonomous' and not (args.map.startswith('m1') or args.map=='showcase'):
        parser.error('Autonomous mode requires --map m1, m1-flat or m1-shifted')
    if args.mode == 'validate' and args.map == 'large':
        parser.error('large is reserved for terrain work; M0 acceptance uses small and medium')
    if args.no_visualize and (args.live or args.visualize):parser.error('--no-visualize cannot be combined with --live/--visualize')
    if args.keep_view<0 or not math.isfinite(args.keep_view):parser.error('--keep-view must be finite and nonnegative')
    if args.lidar_fault_at is not None and (args.mode not in ('autonomous','rescue') or not math.isfinite(args.lidar_fault_at) or args.lidar_fault_at<0):
        parser.error('--lidar-fault-at requires autonomous mode and a finite nonnegative time')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be a finite positive number')
    if args.adaptive_skills and args.mode not in ('autonomous','rescue','team','coop'):
        parser.error('--adaptive-skills requires a navigation or search mode')
    webots = (str(Path(os.environ['WEBOTS_HOME']) / 'webots')
              if os.environ.get('WEBOTS_HOME') else shutil.which('webots'))
    if not webots or not Path(webots).is_file():
        parser.error('Install Webots R2025a and set WEBOTS_HOME or add webots to PATH')
    executable = ROOT / 'controllers/sduog_rl/sduog_rl'
    if not executable.is_file() or not os.access(executable, os.X_OK):
        parser.error('Controller is missing; run bash scripts/build.sh first')
    if args.headless and not os.environ.get('DISPLAY'):
        parser.error('Headless Webots needs X: run xvfb-run -a python3 scripts/run.py ... --headless')
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    base = (args.results or ROOT / 'results').resolve()
    output = base / f'{args.map}-{args.mode}-{stamp}'
    output.mkdir(parents=True, exist_ok=False)
    env = os.environ.copy()
    for key in tuple(env):
        if key in ('OPENAI_API_KEY','DEEPSEEK_API_KEY','QUADRUPED_AI') or key.startswith('QUADRUPED_AI_'):
            env.pop(key,None)
    if args.ai:env['QUADRUPED_AI']='1'
    # Clear stale validation settings inherited from a previous shell launch.
    for key in ('QUADRUPED_VALIDATE', 'QUADRUPED_RESULTS', 'QUADRUPED_TELEMETRY'):
        env.pop(key, None)
    env.pop('QUADRUPED_TEST_LIDAR_FAULT_AT',None)
    env.pop('QUADRUPED_VISUALIZE',None)
    env.pop('QUADRUPED_HOLD_VIEW',None)
    env.pop('QUADRUPED_ADAPTIVE_SKILLS',None)
    env.pop('QUADRUPED_LOW_PASSAGE',None)
    env.pop('QUADRUPED_PASSAGE_VALIDATION',None)
    env.pop('QUADRUPED_ACTIVE_STEP',None)
    env.pop('QUADRUPED_DISASTER_SKILLS',None)
    env.pop('QUADRUPED_DIRECTIONAL_RECOVERY',None)
    env.pop('QUADRUPED_BENCHMARK_ABLATION',None)
    if args.ablation:
        env['QUADRUPED_BENCHMARK_ABLATION']=args.ablation
    if args.step_policy:
        env['QUADRUPED_ACTIVE_STEP']=str(args.step_policy)
    if disaster:
        env['QUADRUPED_DISASTER_SKILLS']='1'
        env['QUADRUPED_LOW_PASSAGE']=str(args.low_passage)
    if args.fleet in SIDE_RECOVERY_CASES:env['QUADRUPED_DIRECTIONAL_RECOVERY']='1'
    if args.adaptive_skills or args.fleet in ('recovery-open','recovery-blocked',*SIDE_RECOVERY_CASES):
        env['QUADRUPED_ADAPTIVE_SKILLS']='1'
    for key in ('QUADRUPED_FULL_SEARCH','QUADRUPED_ENCOUNTER','QUADRUPED_STOP_A','QUADRUPED_RADIO_OUTAGE','QUADRUPED_FLEET_CASE','QUADRUPED_ROSTER','QUADRUPED_MOBILITY','QUADRUPED_SURFACES','QUADRUPED_PROBE'):
        env.pop(key,None)
    if args.full_search or args.fleet:env['QUADRUPED_FULL_SEARCH']='1'
    if args.fleet:
        env['QUADRUPED_FLEET_CASE']=args.fleet
        env['QUADRUPED_ROSTER']=' '.join(members(args.fleet))
        if args.fleet in ENCOUNTERS:
            env['QUADRUPED_ENCOUNTER']=args.fleet
            for i,name in enumerate(members(args.fleet)):
                env[f'QUADRUPED_GOAL_{i}']=' '.join(map(str,ENCOUNTERS[args.fleet][name]))
        if args.fleet=='handoff':env['QUADRUPED_STOP_A']='3.5'
        if args.fleet in ('ridge','ridge-ramp','active-step') or disaster:
            env.update(QUADRUPED_MOBILITY='1',QUADRUPED_SURFACES='1')
    if args.encounter:env['QUADRUPED_ENCOUNTER']=args.encounter
    if args.handoff_test:
        from m23_scenes import FAULT_AT
        env['QUADRUPED_STOP_A']=str(FAULT_AT)
    if args.encounter=='outage':
        from m23_scenes import OUTAGE
        env['QUADRUPED_RADIO_OUTAGE']=' '.join(map(str,OUTAGE))
    if not args.no_visualize and (args.visualize or args.live or (args.map=='showcase' or args.map.startswith('rescue') or args.map=='team')):env['QUADRUPED_VISUALIZE']='1'
    hold = args.hold and not args.headless and args.mode in VALIDATION_MODES
    if hold:env['QUADRUPED_HOLD_VIEW']='1'
    if args.lidar_fault_at is not None:env['QUADRUPED_TEST_LIDAR_FAULT_AT']=str(args.lidar_fault_at)
    env.update(QUADRUPED_MODE=args.mode if args.mode in ('autonomous','rescue','team','coop') else 'keyboard' if args.mode == 'keyboard' else 'demo',
               QUADRUPED_TELEMETRY=str(output / 'controller.csv'))
    if args.fleet=='wheel':env['QUADRUPED_MODE']='rescue'
    if args.mode in VALIDATION_MODES:
        env.update(QUADRUPED_VALIDATE='1', QUADRUPED_RESULTS=str(output))
    command = [webots, '--mode=' + ('fast' if args.mode in VALIDATION_MODES and not args.realtime else 'realtime')]
    if args.headless:
        command += ['--batch', '--no-rendering', '--minimize', '--stdout', '--stderr']
    world={'motion':'SAR_motion.wbt','m1':'SAR_small_m1.wbt','m1-flat':'SAR_small_m1_flat.wbt','m1-shifted':'SAR_small_m1_shifted.wbt','showcase':'SAR_small_showcase.wbt','rescue':'SAR_small_rescue.wbt','rescue-shifted':'SAR_small_rescue_shifted.wbt','rescue-empty':'SAR_small_rescue_empty.wbt'}.get(args.map, f'SAR_{args.map}_disaster.wbt')
    if args.map == 'team':
        world = 'SAR_small_team.wbt'
    if args.world is not None:world=args.world.name
    shifted_view=args.map=='m1-shifted' and not args.headless
    if args.full_search or args.encounter or args.fleet or passage_fixture or shifted_view:
        from m23_scenes import scene
        fixture=ROOT/'worlds'/f'.sar-m23-{uuid.uuid4().hex[:10]}.wbt'
        if passage_fixture:
            from m3r11_scene import ROOF, scene as passage_scene
            fixture.write_text(passage_scene(args.seed))
            env['QUADRUPED_LOW_PASSAGE']=str(args.low_passage)
            env['QUADRUPED_PASSAGE_VALIDATION']=json.dumps(ROOF)
        elif args.fleet:
            from m24_scenes import scene as fleet_scene
            fixture.write_text(fleet_scene(args.fleet,args.seed,classic_look=args.classic_look))
        elif shifted_view:
            # Preserve the local disturbance world, including any uncommitted layout edits.
            viewpoint = r'Viewpoint \{[^}]+\}'
            default_view = re.search(viewpoint,(ROOT/'worlds/SAR_small_m1.wbt').read_text()).group()
            source = (ROOT/'worlds'/world).read_text()
            fixture.write_text(re.sub(viewpoint,lambda _:default_view,source,count=1))
        else:fixture.write_text(scene(args.mode,args.encounter,args.seed,args.swap_starts,args.handoff_test))
        (output/'scene.wbt.txt').write_bytes(fixture.read_bytes())
        def cleanup_fixture():
            fixture.unlink(missing_ok=True)
            fixture.with_name('.'+fixture.stem+'.wbproj').unlink(missing_ok=True)
        atexit.register(cleanup_fixture)
        world=fixture.name
    command.append(str(ROOT / 'worlds' / world))
    context = run_context(args)
    run_metadata=dict(command=command,mode=args.mode,map=args.map,world=world,status='running',
                      full_search=args.full_search,encounter=args.encounter,handoff_test=args.handoff_test,
                      seed=args.seed,swap_starts=args.swap_starts,fleet=args.fleet,ai=args.ai,
                      low_passage=args.low_passage.name if args.low_passage else None,
                      active_step=args.step_policy.name if args.step_policy else None,acceptance=context)
    if args.ablation:
        run_metadata['ablation']=args.ablation
    if args.fleet == 'disaster-showcase':
        run_metadata['classic_look']=args.classic_look
    (output/'run.json').write_text(json.dumps(run_metadata,indent=2)+'\n')
    server=None
    desk=None
    if args.live:
        from live_navigation import start_server
        is_team=args.map=='team' and args.fleet!='wheel'
        robots=members(args.fleet) if args.fleet else ('sduog-a','sduog-b')
        if args.ai:
            from ai_command import CommandDesk
            desk=CommandDesk(output,robots if is_team else ('solo',),args.ai)
            atexit.register(desk.close)
        server=start_server(output,args.live_port,team=is_team,members=robots,ai=desk,scenario=args.fleet)
        url='http://127.0.0.1:'+str(server.server_port)+'/'
        (output/'dashboard.json').write_text(json.dumps(dict(url=url))+'\n')
        atexit.register(server.server_close)
        print('Live dashboard: '+url,flush=True)
        if not args.headless:
            # The browser launcher gets the same credential-free environment as Webots.
            subprocess.Popen([sys.executable, '-m', 'webbrowser', '-t', url],
                             env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    view_robots=members(args.fleet) if args.fleet else ('sduog-a','sduog-b') if args.map=='team' else ('SDUog',)
    configure_overlays(ROOT/'worlds'/world,view_robots,navigation='QUADRUPED_VISUALIZE' in env,
                       camera=args.mode in ('rescue','team','coop'),reset=args.reset_view,
                       camera_mode=args.camera,open_navigation=args.visualize or args.live)
    print('Results: ' + str(output), flush=True)
    if args.mode not in VALIDATION_MODES:
        returncode = subprocess.call(command, cwd=ROOT, env=env)
        run_metadata.update(status='finished', returncode=returncode)
        (output/'run.json').write_text(json.dumps(run_metadata,indent=2)+'\n')
        return returncode
    report_path = output / 'report.json'
    with (output / 'webots.log').open('w') as log:
        try:
            process = subprocess.Popen(command, cwd=ROOT, env=env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            returncode = wait_for_webots(process, args.timeout, report_path, hold)
        except (subprocess.TimeoutExpired,KeyboardInterrupt) as interruption:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            run_metadata.update(status='timeout' if isinstance(interruption,subprocess.TimeoutExpired) else 'interrupted')
            (output/'run.json').write_text(json.dumps(run_metadata,indent=2)+'\n')
            print('FAIL: Webots timed out or was interrupted; inspect ' + str(output / 'webots.log'), file=sys.stderr)
            return 1
    if desk is not None:desk.close()
    run_metadata.update(status='finished',returncode=returncode)
    (output/'run.json').write_text(json.dumps(run_metadata,indent=2)+'\n')
    if not report_path.exists():
        print('FAIL: no physical acceptance report; inspect ' + str(output / 'webots.log'), file=sys.stderr)
        return 1
    report = json.loads(report_path.read_text())
    passed = returncode == 0 and report.get('passed') is True
    print(('PASS' if passed else 'FAIL') + ': ' + str(report_path))
    for error in report.get('errors', []):
        print('  ' + error)
    if server is not None and args.keep_view>0:
        import time
        print('Keeping dashboard available for '+str(args.keep_view)+' s',flush=True)
        time.sleep(args.keep_view)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
