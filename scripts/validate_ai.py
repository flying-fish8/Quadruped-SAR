#!/usr/bin/env python3
"""Exercise the AI command desk against real Webots, using only public online data."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request

from ai_command import Grid, read_json

ROOT = Path(__file__).resolve().parents[1]


def eventually(function, seconds=75):
    deadline = time.monotonic()+seconds
    last = None
    while time.monotonic()<deadline:
        try:
            last = function()
        except (OSError, ValueError, KeyError):
            pass
        if last:
            return last
        time.sleep(.20)
    raise AssertionError(f'condition timed out after {seconds}s: {last!r}')


class WebotsDesk:
    def __init__(self, run):
        self.run = run
        self.url = read_json(run/'dashboard.json')['url']
        self.token = self.request('ai/session')['token']

    def request(self, path, data=None, *, valid=True):
        headers = {'Content-Type': 'application/json', 'X-SAR-Session': self.token} if data is not None else {}
        request = urllib.request.Request(self.url+path, json.dumps(data).encode() if data is not None else None, headers)
        try:
            with urllib.request.urlopen(request, timeout=4) as response:
                result = json.load(response)
        except urllib.error.HTTPError as error:
            if valid:
                detail = error.read()
                raise AssertionError(f'{path} returned {error.code} {detail!r}') from None
            return json.load(error)
        assert valid, (path, result)
        return result

    def state(self):
        return self.request('ai/state')

    def reply(self, text):
        return self.request('ai/chat', {'message': text})

    def propose(self, text):
        reply = self.reply(text)
        assert len(reply['proposals']) == 1, (text, reply)
        return reply['proposals'][0]

    def confirm(self, proposal):
        return self.request('ai/confirm', {'id': proposal['id']})

    def receipt(self, proposal, *, terminal=False):
        path = self.run/'ai'/proposal['robot']/(proposal['id']+'.json')
        def ready():
            status = read_json(path)
            return status if status and (not terminal or status['state']!='running') else None
        return eventually(ready)

    def navigation(self, name):
        return read_json(self.run/name/'live.json')

    def waypoint(self, name, *, min_distance, max_distance, turn_radius=0.):
        def select():
            frames = {r:self.navigation(r) for r in ('sduog-a','sduog-b','rosbot-c')}
            data = frames[name]
            if not data.get('operator', {}).get('link') or data['rescue']['active'] or data['state']=='operator_skill':
                return
            grid = Grid(data)
            x,y,_,yaw = data['pose']
            costs = grid.costs(grid.index((x,y)))
            options = []
            for cell, cost in costs.items():
                point = grid.centre(cell)
                distance = math.dist(point,(x,y))
                if (not min_distance<=distance<=max_distance or cost>distance*1.2 or not grid.free(cell)
                    or (turn_radius and not grid.turn_clearance(cell,turn_radius))):
                    continue
                space = min(math.dist(point, p['pose'][:2]) for n, p in frames.items() if n!=name)
                if space < 1.4:
                    continue
                bearing = math.atan2(point[1]-y,point[0]-x)
                turn = abs(math.remainder(bearing-yaw,math.tau))
                options.append((turn+cost*.07, point))
            return min(options)[1] if options else None
        return eventually(select, 65)


def exercise(desk, launcher, record):
    name = 'rosbot-c'
    eventually(lambda: len([r for r in desk.state()['robots'] if r['peer_link']])==3)
    record('read_only_query',desk.reply('为什么有机器人停车？现在覆盖率和 Victim 状态怎么样？'))
    tests = [
        (desk.reply('让 sduog-z 前往北区'), 'unknown_robot'),
        (desk.reply('让 sduog-a 前往 (15, 12)'), 'no_observed_route'),
        (desk.reply('让 sduog-a 翻滚'), 'skill_not_allowlisted'),
        (desk.reply('让 rosbot-c 抬腿'), 'skill_unavailable'),
    ]
    for reply, expected in tests:
        assert reply['validation']==[expected] and not reply['proposals'], reply
        record(expected,reply)

    point = desk.waypoint(name, min_distance=.7,max_distance=1.35)
    label = desk.request('ai/label',{'name':'观察点','point':list(point)})
    proposal = desk.propose('派合适的机器人前往观察点')
    assert proposal['robot']=='rosbot-c', proposal
    assert not (desk.run/'ai'/proposal['robot']/'request').exists()
    record('auto_selection_preview',{'label':label, 'proposal':proposal})
    desk.confirm(proposal)
    accepted = desk.receipt(proposal)
    found = desk.receipt(proposal,terminal=True)
    assert found['state']=='succeeded' and math.dist(found['pose'],proposal['target'])<.18, found
    assert math.dist(accepted['pose'],found['pose'])>.40, (accepted,found)
    record('physical_navigation',{'accepted':accepted,'terminal':found,'target':proposal['target'],'robot':name})

    point = desk.waypoint(name,min_distance=.9,max_distance=1.7)
    proposal = desk.propose(f'让 {name} 前往 ({point[0]:.2f}, {point[1]:.2f})')
    desk.confirm(proposal)
    assert desk.receipt(proposal)['state']=='running'
    cancellation=desk.request('ai/cancel',{'id':proposal['id']})
    cancelled=desk.receipt(proposal,terminal=True)
    assert cancelled['state']=='cancelled' and desk.receipt(cancellation)['state']=='succeeded'
    record('cancel',{'task':cancelled,'control':desk.receipt(cancellation)})

    resume=desk.propose(f'让 {name} 恢复自主搜救')
    desk.confirm(resume)
    resumed=desk.receipt(resume,terminal=True)
    assert resumed['reason']=='autonomy_requested', resumed
    record('resume',resumed)

    point=desk.waypoint(name,min_distance=1.1,max_distance=1.8)
    proposal=desk.propose(f'让 {name} 前往 ({point[0]:.2f}, {point[1]:.2f})')
    desk.confirm(proposal)
    running=desk.receipt(proposal)
    assert running['state']=='running',running
    launcher.send_signal(signal.SIGSTOP)
    try:
        expired=desk.receipt(proposal,terminal=True)
    finally:
        launcher.send_signal(signal.SIGCONT)
    assert expired['state']=='expired' and expired['reason']=='command_link_lost',expired
    autonomous=eventually(lambda: next((r for r in desk.state()['robots'] if r['id']==name and
                           r['time']>expired['time']+.5 and not r['requested_task'] and
                           not r['state'].startswith('operator_')), None))
    record('command_link_loss',{'active':running,'expired':expired,'autonomy_state':autonomous['state'],
                                'autonomy_t_s':autonomous['time']})

    point=desk.waypoint(name,min_distance=.12,max_distance=1.25,turn_radius=.34)
    priority=desk.propose(f'让 {name} 优先 ({point[0]:.2f}, {point[1]:.2f})')
    desk.confirm(priority)
    result=desk.receipt(priority)
    assert result['reason']=='frontier_weight_set',result
    priority_cancel=desk.request('ai/cancel',{'id':priority['id']})
    assert desk.receipt(priority_cancel,terminal=True)['state']=='succeeded'
    record('priority',{'applied':result,'removed':desk.receipt(priority,terminal=True)})

    point=desk.waypoint(name,min_distance=.15,max_distance=.8,turn_radius=.37)
    search=desk.propose(f'让 {name} 搜索 ({point[0]:.2f}, {point[1]:.2f})')
    desk.confirm(search)
    launched=desk.receipt(search)
    outcome=desk.receipt(search,terminal=True)
    assert outcome['reason']=='camera_sweep_complete',outcome
    record('region_search',{'robot':name,'accepted':launched,'terminal':outcome})


def exercise_skill(desk, _, record):
    def select():
        frames = {name:desk.navigation(name) for name in ('sduog-a','sduog-b','rosbot-c')}
        for name, data in frames.items():
            if not data.get('operator', {}).get('paw_enabled') or not data['operator']['link']:
                continue
            grid=Grid(data)
            pose=data['pose'][:2]
            clear=grid.turn_clearance(grid.index(pose),.86)
            separated=all(math.dist(pose, frame['pose'][:2])>=1.55 for peer,frame in frames.items() if peer!=name)
            if clear and separated and not data['rescue']['active']:
                return name
        return None

    name=eventually(select,100)
    proposal=desk.propose(f'让 {name} 抬腿')
    desk.confirm(proposal)
    result=desk.receipt(proposal,terminal=True)
    assert result['state']=='succeeded' and result['reason']=='skill_and_gait_complete',result
    with (desk.run/name/'skills.csv').open() as stream:
        rows=list(csv.DictReader(stream))
    relevant=[r for r in rows if result['time']-12<float(r['t'])<=result['time']+.01]
    assert any(r['action']=='paw' and r['feet']=='14' for r in relevant), result
    assert any(r['owner']=='handoff' and r['feet']=='15' for r in relevant), result
    record('physical_skill',dict(robot=name,receipt=result,paw_three_feet=True,policy_handoff=True))


def exercise_clearance(desk, _, record):
    name='sduog-a'
    eventually(lambda:desk.navigation(name).get('operator',{}).get('link'))
    refused=desk.propose(f'让 {name} 抬腿')
    desk.confirm(refused)
    receipt=desk.receipt(refused,terminal=True)
    assert receipt['state']=='rejected' and receipt['reason']=='skill_clearance',receipt
    record('physical_skill_refused',dict(robot=name,receipt=receipt))


def exercise_disaster(desk, _, record):
    name = 'sduog-b'
    def traversing():
        frame = desk.navigation(name)
        return frame if frame.get('state')=='traversing' and frame['operator']['link'] else None

    frame = eventually(traversing,120)
    answer = desk.reply('请查询三台机器人的状态和 sduog-b 正在执行的技能。只汇报状态。')
    assert answer['reply'] and not answer['proposals'], answer
    record('terrain_status',{'time':frame['time'],'state':frame['state'],'reply':answer})

    proposal = desk.propose(f'请让 {name} 抬腿。')
    assert not (desk.run/'ai'/name/'request').exists()
    desk.confirm(proposal)
    receipt = desk.receipt(proposal,terminal=True)
    assert receipt['state']=='rejected' and receipt['reason']=='controller_unavailable', receipt
    record('terrain_command_refused',receipt)

    def released():
        path=desk.run/name/'rescue-events.csv'
        with path.open() as log:
            return next((row for row in csv.DictReader(log) if row['event']=='terrain_passed'),None)

    record('terrain_handoff',eventually(released,240))


def inspect_motion(desk, stages):
    report=read_json(desk.run/'report.json')
    if not report:
        return {}, {}
    commands=stages.get('physical_navigation',{})
    if not commands:
        return report, {}
    with (desk.run/commands['robot']/'pose.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    begin, end = commands['accepted']['time'], commands['terminal']['time']
    samples=[p for p in rows if begin<=float(p['t'])<=end+.05]
    trajectory=[(float(p['x']),float(p['y'])) for p in samples]
    assert trajectory, (begin,end)
    actual=math.dist(trajectory[-1],commands['target'])
    held=max(math.dist(p,trajectory[-1]) for p in trajectory[-5:])
    contacts=sum(int(p['high_contacts']) for p in samples)
    assert actual < .18 and held < .08 and contacts==0, (actual,held,contacts)
    sweep=stages.get('region_search')
    swept=0.
    if sweep:
        begin, end = sweep['accepted']['time'], sweep['terminal']['time']
        angles=[float(p['yaw']) for p in rows if begin<=float(p['t'])<=end+.05 and
                math.dist((float(p['x']),float(p['y'])),sweep['terminal']['pose'])<.11]
        swept=sum(math.remainder(b-a,math.tau) for a,b in zip(angles,angles[1:]))
        assert swept>6., swept
    return report, {'target_distance_m':actual,'last_half_second_drift_m':held,
                    'travel_m':sum(math.dist(a,b) for a,b in zip(trajectory,trajectory[1:])),
                    'high_contact_samples':contacts,
                    'search_measured_rotation_rad':swept}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results',required=True,type=Path)
    variant=parser.add_mutually_exclusive_group()
    variant.add_argument('--skill-only',action='store_true',help='Test the allowlisted Paw action and policy handoff')
    variant.add_argument('--skill-clearance',action='store_true',help='Test live clearance refusal in the M3.3 recovery bay')
    variant.add_argument('--disaster',action='store_true',help='Check API status and actuator ownership during a disaster traversal')
    parser.add_argument('--backend',default='mock',choices=('mock','api'),help='Model interface for the selected physical test')
    args=parser.parse_args()
    args.results=args.results.resolve()
    args.results.mkdir(parents=True,exist_ok=False)
    fleet='disaster' if args.disaster else 'recovery-blocked' if args.skill_clearance else 'flat'
    command=[sys.executable,str(ROOT/'scripts/run.py'),'--map','team','--mode','coop','--fleet',fleet,
             '--headless','--ai',args.backend,'--timeout','660','--results',str(args.results)]
    if args.skill_only:
        command.append('--adaptive-skills')
    stages={}
    failure=None
    desk=None
    def record(name,value):
        stages[name]=value
        (args.results/'checks.json').write_text(json.dumps(stages,indent=2,ensure_ascii=False)+'\n')
        print('PASS '+name,flush=True)
    with (args.results/'launch.log').open('w') as logs:
        with subprocess.Popen(command,cwd=ROOT,stdout=logs,stderr=subprocess.STDOUT) as launcher:
            try:
                path=eventually(lambda:next(iter(args.results.glob('*/dashboard.json')),None),15)
                desk=WebotsDesk(path.parent)
                check=exercise_disaster if args.disaster else exercise_skill if args.skill_only else \
                    exercise_clearance if args.skill_clearance else exercise
                check(desk,launcher,record)
            except (AssertionError, OSError, ValueError) as error:
                print(repr(error),flush=True)
                failure=repr(error)
            returncode=launcher.wait(timeout=670)
    try:
        report,motion=inspect_motion(desk,stages) if desk else ({},{})
    except (AssertionError,OSError,ValueError) as error:
        failure=failure or repr(error)
        report,motion=read_json(desk.run/'report.json'),{}
    output={'passed':failure is None and returncode==0 and bool(
                motion or 'physical_skill' in stages or 'physical_skill_refused' in stages or 'terrain_handoff' in stages),
            'failure':failure,'launcher_returncode':returncode,'independent_observer':motion,
            'mission_report':report,'checks':list(stages)}
    (args.results/'acceptance.json').write_text(json.dumps(output,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps({k:v for k,v in output.items() if k!='mission_report'},ensure_ascii=False),flush=True)
    return 0 if output['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
