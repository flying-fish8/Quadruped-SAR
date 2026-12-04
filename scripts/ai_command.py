"""High-level command validation, online semantic regions and the local Webots bridge."""
import csv
import heapq
import json
import math
import os
import re
import secrets
import threading
import time
from pathlib import Path

from ai_model import EVENTS, STATUS, ModelError, complete, model_identity

ACTIONS = ('navigate', 'search', 'prioritize', 'cancel', 'resume', 'skill')
TERMINAL = ('succeeded', 'rejected', 'cancelled', 'expired', 'failed')
BLOCKED = {'initializing', 'unavailable', 'fault', 'sensor_stop', 'manual_stop',
           'fall_assessment', 'self_righting', 'gait_restart', 'recovery_gait_restart', 'link_lost', 'radio_lost'}
DIRECTIONS = {'北区': 'north', '南区': 'south', '东区': 'east', '西区': 'west', '中央': 'center',
              '北侧': 'north', '南侧': 'south', '东侧': 'east', '西侧': 'west', '中部': 'center'}
ID = re.compile(r'[0-9a-f]{24}')


class Rejected(ValueError):
    pass


def read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def atomic_text(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(value)
    os.replace(temporary, path)


class Grid:
    def __init__(self, data):
        layout = data['map']
        self.nx, self.ny = layout['nx'], layout['ny']
        self.grid = layout['grid']
        self.x, self.y, self.res = layout['xmin'], layout['ymin'], layout['resolution']
        self.blocked = set(data['inflated'])
        self.terrain = set(data.get('terrain', []))
        self.covered = set(data['rescue']['covered'])

    def index(self, point):
        x = math.floor((point[0] - self.x) / self.res)
        y = math.floor((point[1] - self.y) / self.res)
        return y * self.nx + x if 0 <= x < self.nx and 0 <= y < self.ny else -1

    def centre(self, cell):
        y, x = divmod(cell, self.nx)
        return (self.x+(x+.5)*self.res, self.y+(y+.5)*self.res)

    def free(self, cell):
        return 0 <= cell < len(self.grid) and self.grid[cell] == '1' and cell not in self.blocked

    def turn_clearance(self, cell, radius):
        cy, cx = divmod(cell, self.nx)
        steps = math.ceil(radius/self.res)
        known = total = 0
        for dy in range(-steps, steps+1):
            for dx in range(-steps, steps+1):
                if math.hypot(dx, dy)*self.res > radius:
                    continue
                x, y = cx+dx, cy+dy
                i = y*self.nx+x
                if not (0 <= x < self.nx and 0 <= y < self.ny) or self.grid[i] == '2':
                    return False
                known += self.grid[i] == '1'
                total += 1
        return known*5 >= total*4

    def costs(self, start):
        if start < 0:
            return {}
        costs = {start: 0.}
        pending = [(0., start)]
        while pending:
            cost, cell = heapq.heappop(pending)
            if cost != costs[cell]:
                continue
            y, x = divmod(cell, self.nx)
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)):
                c = cell + dy*self.nx + dx
                if not (0 <= x+dx < self.nx and 0 <= y+dy < self.ny and self.free(c)):
                    continue
                if dx and dy and not (self.free(cell+dx) and self.free(cell+dy*self.nx)):
                    continue
                leg = math.hypot(dx, dy)*self.res*(1.45 if c in self.terrain else 1.)
                if cost+leg < costs.get(c, math.inf):
                    costs[c] = cost+leg
                    heapq.heappush(pending, (cost+leg, c))
        return costs


class CommandDesk:
    def __init__(self, directory, names, backend):
        self.directory = Path(directory)
        self.bridge = self.directory/'ai'
        self.bridge.mkdir(mode=0o700, exist_ok=False)
        self.names = tuple(names)
        self.backend = backend
        self.token = secrets.token_urlsafe(32)
        self.lock = threading.RLock()
        self.chat_lock = threading.Lock()
        self.stop = threading.Event()
        self.history = []
        self.proposals = {}
        self.labels = {}
        self.live = True
        for name in names:
            (self.bridge/name).mkdir()
        self.worker = threading.Thread(target=self.heartbeat, daemon=True)
        self.worker.start()

    def heartbeat(self):
        while not self.stop.is_set():
            atomic_text(self.bridge/'lease', f'{time.time()+2.0:.4f}\n')
            self.stop.wait(.25)

    def close(self):
        with self.lock:
            if not self.live:
                return
            self.live = False
            self.stop.set()
            self.worker.join()
            (self.bridge/'lease').unlink(missing_ok=True)

    def folder(self, name):
        return self.directory if name == 'solo' else self.directory/name

    def frames(self):
        result = {}
        for name in self.names:
            path = self.folder(name)/'live.json'
            try:
                current = read_json(path)
                age = max(0., time.time()-path.stat().st_mtime)
            except OSError:
                continue
            if 'operator' in current and 'rescue' in current:
                result[name] = current, age
        return result

    def regions(self, frames):
        if not frames:
            return list(self.labels.values())
        grids = [Grid(data) for data, age in frames.values() if age < 3.0]
        if not grids:
            return list(self.labels.values())
        common = grids[0]
        observed = {i for grid in grids for i, value in enumerate(grid.grid) if value == '1'}
        if not observed:
            return list(self.labels.values())
        xs, ys = zip(*(common.centre(i) for i in observed))
        mid_x = (min(xs)+max(xs))/2
        mid_y = (min(ys)+max(ys))/2
        dx, dy = (max(xs)-min(xs))*.28, (max(ys)-min(ys))*.28
        result = list(self.labels.values())
        for name, x, y in (('north', mid_x, mid_y+dy), ('south', mid_x, mid_y-dy),
                           ('east', mid_x+dx, mid_y), ('west', mid_x-dx, mid_y), ('center', mid_x, mid_y)):
            result.append({'name': name, 'point': [round(x, 3), round(y, 3)], 'radius': 1.6,
                           'source': 'observed_bounds'})
        covered = {i for grid in grids for i in grid.covered}
        for index, region in enumerate(result):
            nearby = {i for i in observed if math.dist(common.centre(i), region['point']) <= region['radius']}
            result[index] = dict(region, observed_cells=len(nearby), inspected_cells=len(nearby & covered))
        return result

    def status(self, proposal):
        state = proposal.copy()
        if state['state'] == 'proposed' and time.time() > state['confirm_by']:
            state.update(state='expired', reason='confirmation_expired')
        if 'queued_at' in state:
            evidence = read_json(self.bridge/state['robot']/(state['id']+'.json'))
            if evidence:
                state.update(state=evidence['state'], reason=evidence['reason'], receipt=evidence)
            elif time.time() - state['queued_at'] > 8:
                state.update(state='expired', reason='controller_no_receipt')
        if not self.live and state['state'] not in TERMINAL:
            state.update(state='expired', reason='simulation_ended')
        return state

    def active(self, name, *, priority=False):
        for item in reversed(self.proposals.values()):
            if item['robot'] != name or (item['action']=='prioritize') != priority:
                continue
            state = self.status(item)
            if state['state'] in ('queued', 'running', 'cancelling'):
                return state
        return None

    def events(self, name=None):
        if name and name not in self.names:
            raise Rejected('unknown_robot')
        result = []
        for robot in (name,) if name else self.names:
            path = self.folder(robot)/'rescue-events.csv'
            try:
                with path.open('rb') as file:
                    file.seek(max(0, path.stat().st_size-12288))
                    rows = list(csv.reader(file.read().decode('ascii', errors='ignore').splitlines()))
            except OSError:
                continue
            for row in rows[-24:]:
                if len(row) != 5 or not re.fullmatch(r'[a-z_]+', row[1]):
                    continue
                try:
                    result.append({'robot': robot, 'time': float(row[0]), 'event': row[1],
                                   'id': int(row[2]), 'point': [float(row[3]), float(row[4])]})
                except ValueError:
                    continue
        return sorted(result, key=lambda e: e['time'])[-32:]

    def state(self):
        frames = self.frames()
        robots = []
        for name, (data, age) in frames.items():
            team, rescue = data.get('team', {}), data['rescue']
            external = self.active(name)
            coverage = {'reachable': rescue['reachable'], 'inspected': rescue['searched']}
            if external and external['state']=='running' and external['action'] in ('navigate','search','skill'):
                grid = Grid(data)
                cells = grid.costs(grid.index(data['pose'][:2])).keys()
                coverage = {'reachable': len(cells), 'inspected': len(cells & grid.covered)}
            peers = team.get('peers')
            if peers is None:
                peer = team.get('peer')
                peers = [dict(peer,id=team['peer_id'])] if peer else []
            robots.append({'id': name, 'type': self.kind(name, data), 'time': data['time'],
                           'position': data['pose'][:2], 'state': data['state'],
                           'stationary_command': not any(data['command']), 'survey_reason': rescue['survey_reason'],
                           'coverage': coverage, 'victims': rescue['victims'][:30],
                           'active_victim': rescue['active'], 'claim': team.get('claim'),
                           'requested_task': external, 'priority': self.active(name, priority=True),
                           'observed_terrain_cells': len(data.get('terrain', [])),
                           'peers': [{k: p.get(k) for k in ('id', 'fresh', 'state', 'opponent', 'offer')} for p in peers],
                           'skill': data.get('skill'), 'paw_enabled': data['operator']['paw_enabled'],
                           'controller_fresh': age < 3, 'peer_link': data['operator']['link']})
        return {'robots': robots, 'regions': self.regions(frames), 'events': self.events()}

    @staticmethod
    def kind(name, data):
        return data['operator'].get('type', 'wheeled' if name.startswith('rosbot-') else 'legged')

    @staticmethod
    def point(value):
        if (not isinstance(value, list) or len(value) != 2 or
            any(type(n) not in (float, int) or not -100 < n < 100 for n in value)):
            raise Rejected('invalid_coordinates')
        return value

    def label(self, spec):
        if set(spec) != {'name', 'point'} or not isinstance(spec['name'], str):
            raise Rejected('invalid_region_label')
        name = spec['name'].strip().casefold()
        if not re.fullmatch(r'[\w \-]{1,32}', name) or name in (*DIRECTIONS, *DIRECTIONS.values()):
            raise Rejected('invalid_region_label')
        if name not in self.labels and len(self.labels) >= 32:
            raise Rejected('too_many_regions')
        point = self.point(spec['point'])
        for data, age in self.frames().values():
            grid = Grid(data)
            cell = grid.index(point)
            if age < 3 and cell >= 0 and grid.grid[cell] == '1':
                label = {'name': name, 'point': point, 'radius': 1.2, 'source': 'operator_map_label'}
                self.labels[name] = label
                atomic_text(self.bridge/'regions.json', json.dumps(list(self.labels.values()), ensure_ascii=False))
                return label
        raise Rejected('label_requires_observed_free_cell')

    def evaluate(self, spec, fixed_target=None):
        keys = {'action', 'robot', 'region', 'point', 'skill', 'task_id'}
        if set(spec) - keys or spec.get('action') not in ACTIONS:
            raise Rejected('invalid_action')
        action, name = spec['action'], spec.get('robot', 'auto')
        if not self.live or (self.directory/'report.json').is_file():
            raise Rejected('simulation_ended')
        if type(name) is not str or (name != 'auto' and name not in self.names):
            raise Rejected('unknown_robot')
        required = {'navigate': {'region', 'point'}, 'search': {'region', 'point'},
                    'prioritize': {'region', 'point'}, 'cancel': {'task_id'}, 'resume': set(), 'skill': {'skill'}}[action]
        parameters = set(spec)-{'action', 'robot'}
        if not parameters <= required or len(parameters) != bool(required):
            raise Rejected('invalid_task_arguments')
        if action == 'cancel':
            target_id = spec['task_id']
            if not isinstance(target_id, str) or not ID.fullmatch(target_id):
                raise Rejected('invalid_task_id')
            parent = self.proposals.get(target_id)
            if not parent or self.status(parent)['state'] != 'running':
                raise Rejected('task_not_active')
            if name not in ('auto', parent['robot']):
                raise Rejected('task_robot_mismatch')
            return {'robot': parent['robot'], 'task_id': target_id}
        frames = self.frames()
        if action == 'resume':
            if name == 'auto':
                raise Rejected('resume_requires_robot')
            if name not in frames or frames[name][1] >= 3:
                raise Rejected('controller_stale')
            return {'robot': name}
        candidates = []
        point = None
        radius = 1.2
        if action == 'skill':
            if spec['skill'] != 'paw':
                raise Rejected('skill_not_allowlisted')
        elif 'point' in spec:
            point = self.point(spec['point'])
        else:
            region = spec['region']
            if not isinstance(region, str):
                raise Rejected('unknown_region')
            region = DIRECTIONS.get(region.strip().casefold(), region.strip().casefold())
            match = next((r for r in self.regions(frames) if r['name'] == region), None)
            if not match:
                raise Rejected('unknown_region')
            point, radius = match['point'], match['radius']
        reasons = []
        for robot in (name,) if name != 'auto' else self.names:
            data, age = frames.get(robot, ({}, math.inf))
            if age >= 3:
                reasons.append('controller_stale')
                continue
            if not data['operator']['link']:
                reasons.append('peer_radio_stale')
                continue
            if data['state'] in BLOCKED or '__stop' in data['state']:
                reasons.append('controller_unavailable')
                continue
            if self.active(robot) or (action=='prioritize' and self.active(robot, priority=True)):
                reasons.append('robot_busy')
                continue
            grid = Grid(data)
            kind = self.kind(robot, data)
            current = grid.index(data['pose'][:2])
            busy = 12 if data['rescue']['active'] else 0
            if action == 'skill':
                if not data['operator']['paw_enabled']:
                    reasons.append('skill_unavailable')
                    continue
                candidates.append({'robot': robot, 'skill': 'paw', 'score': busy, 'preflight': 'controller_checks_support_and_clearance'})
                continue
            costs = grid.costs(current)
            if fixed_target is not None:
                cells = [grid.index(fixed_target)]
            elif action == 'navigate' and 'point' in spec:
                cells = [grid.index(point)]
            else:
                cells = [c for c in costs if math.dist(grid.centre(c), point) <= radius]
            cells = [c for c in cells if grid.free(c) and c in costs]
            if action == 'search':
                limit = .32 if kind == 'wheeled' else .50
                # Prefer uninspected viewpoints, then include the explicit area centre.
                cells.sort(key=lambda c: (c in grid.covered, math.dist(grid.centre(c), point)+.2*costs[c]))
                cells = [c for c in cells[:120] if grid.turn_clearance(c, limit)]
            else:
                cells.sort(key=lambda c: (math.dist(grid.centre(c), point), costs[c]))
            if not cells:
                reasons.append('no_observed_route')
                continue
            goal = cells[0]
            speed = .42 if kind == 'wheeled' else .20
            target = [round(v, 3) for v in grid.centre(goal)]
            score = costs[goal]/speed + busy + 3*math.dist(target, point)
            if action == 'search' and goal in grid.covered:
                score += 6
            candidates.append({'robot': robot, 'target': target, 'radius': radius, 'score': round(score, 3),
                               'path_cost_m': round(costs[goal], 3), 'type': kind,
                               'busy_penalty_s': busy, 'region': spec.get('region')})
        if not candidates:
            raise Rejected(reasons[0] if name != 'auto' or len(set(reasons))==1 else 'no_eligible_robot')
        candidates.sort(key=lambda r: (r['score'], r['robot']))
        return {**candidates[0], 'candidates': candidates}

    def propose(self, spec):
        selection = self.evaluate(spec)
        proposal = {'id': secrets.token_hex(12), 'state': 'proposed', 'action': spec['action'],
                    'spec': spec, **selection, 'confirm_by': time.time()+90}
        return proposal

    def confirm(self, task):
        proposal = self.proposals.get(task)
        if not proposal or self.status(proposal)['state'] != 'proposed' or not self.live:
            raise Rejected('proposal_not_pending')
        # Keep the selected robot and previewed goal; changed feasibility requires a new proposal.
        self.evaluate({**proposal['spec'], 'robot': proposal['robot']}, proposal.get('target'))
        name = proposal['robot']
        for previous in self.proposals.values():
            if previous['robot'] == name and self.status(previous)['state'] == 'queued':
                raise Rejected('awaiting_controller_receipt')
        x, y = proposal.get('target', (0, 0))
        reference = proposal.get('task_id', proposal.get('skill', '-'))
        action = proposal['action']
        proposal.update(state='queued', queued_at=time.time())
        expires = proposal['queued_at']+5
        try:
            atomic_text(self.bridge/name/'request',
                        f'{task} {action} {x} {y} {proposal.get("radius", 1.2)} {reference} {expires:.4f}\n')
        except OSError:
            proposal.update(state='failed', reason='bridge_write_failed')
            proposal.pop('queued_at')
            raise Rejected('bridge_write_failed') from None
        with (self.bridge/'dispatch.jsonl').open('a') as log:
            log.write(json.dumps({k:proposal.get(k) for k in ('id', 'robot', 'action', 'target', 'task_id', 'queued_at')})+'\n')
        return self.status(proposal)

    def cancel(self, task):
        proposal = self.proposals.get(task)
        if not proposal:
            raise Rejected('unknown_task')
        if self.status(proposal)['state'] == 'proposed':
            proposal.update(state='cancelled', reason='proposal_discarded')
            return proposal
        cancellation = self.propose({'action': 'cancel', 'task_id': task})
        self.proposals[cancellation['id']] = cancellation
        return self.confirm(cancellation['id'])

    def reset_chat(self):
        if not self.chat_lock.acquire(blocking=False):
            raise Rejected('model_busy')
        try:
            self.history.clear()
            return {'reset': True}
        finally:
            self.chat_lock.release()

    def model_log(self, request, event, **detail):
        if self.backend=='mock':
            return
        record={'time':time.time(),'request':request,'event':event,'model':model_identity(self.backend),**detail}
        try:
            with (self.bridge/'model-events.jsonl').open('a') as stream:
                stream.write(json.dumps(record,ensure_ascii=False)+'\n')
        except OSError:
            # Operator commands and autonomous control do not depend on diagnostics.
            pass

    def chat(self, message):
        if not isinstance(message, str) or not 0 < len(message.strip()) <= 1200:
            raise Rejected('invalid_message')
        if not self.chat_lock.acquire(blocking=False):
            raise Rejected('model_busy')
        pending, errors, used = [], [], set()
        trace=secrets.token_hex(6)
        started=time.monotonic()
        try:
            def call(name, args):
                if not isinstance(args, dict):
                    raise Rejected('invalid_tool_arguments')
                with self.lock:
                    if name == 'get_state' and not args:
                        result=self.state()
                        for robot in result['robots']:
                            robot['state_label']=STATUS.get(robot['state'],'请结合事件和控制器回执核对')
                            for peer in robot['peers']:
                                peer['state_label']=STATUS.get(peer['state'],'请结合事件核对') if peer['fresh'] else '通信过期'
                        return result
                    if name == 'get_events' and set(args) <= {'robot'}:
                        return [dict(event,label=EVENTS.get(event['event'],'控制器事件'))
                                for event in self.events(args.get('robot'))]
                    if name == 'propose_task' and not pending:
                        proposed = self.propose(args)
                        pending.append(proposed)
                        return proposed
                    raise Rejected('unknown_tool_or_multiple_proposals')

            def tool(name, args):
                used.add(name)
                try:
                    return call(name, args)
                except Rejected as error:
                    errors.append(str(error))
                    return {'error': str(error)}

            try:
                reply=complete(self.backend,message,self.history,tool,
                               lambda event,**detail:self.model_log(trace,event,**detail))
            except ModelError as error:
                error.request_id=trace
                self.model_log(trace,'failed',reason=str(error),status=error.status)
                raise
            with self.lock:
                for proposal in pending:
                    self.proposals[proposal['id']] = proposal
            self.history=(self.history+[reply.turn])[-6:]
            while self.history and len(json.dumps(self.history,ensure_ascii=False))>110000:
                self.history.pop(0)
            kind=('error' if errors and not pending else
                  'suggestion' if pending or any(word in message.casefold() for word in ('建议','策略','recommend')) else
                  'status' if used & {'get_state','get_events'} and
                  (self.backend!='mock' or any(word in message.casefold() for word in
                   ('状态','覆盖','victim','停车','让行','机器人','为什么','status'))) else 'chat')
            self.model_log(trace,'completed',elapsed_ms=round((time.monotonic()-started)*1000))
            return {'reply':reply.text,'kind':kind,'validation':errors,'proposals':pending,
                    'model':model_identity(self.backend)}
        finally:
            self.chat_lock.release()
