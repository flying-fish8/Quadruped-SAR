"""Read-only team presentation from the robots' published navigation frames."""
from dataclasses import dataclass, field
import json
import math
from threading import Lock


# The controller already uses this radius to associate clues. Use a fixed anchor
# per group so that one intervening observation cannot chain distant targets.
ASSOCIATION_RADIUS = .60
RECENT_SIGHTING_S = 20.


@dataclass
class TargetGroup:
    anchor: dict
    tracks: list = field(default_factory=list)


class TeamTargets:
    def __init__(self):
        self.ids = {}
        self.next_id = 1

    def update(self, frames, now):
        tracks = []
        for name, frame in frames.items():
            for track in frame.get('rescue', {}).get('victims', []):
                # A radio copy can outlive the observation that produced it.
                # Only the original RGB observations can establish a team track.
                if not track.get('remote_only'):
                    tracks.append((name, track))
        tracks.sort(key=lambda item: (
            not item[1]['confirmed'],
            item[1].get('confirmed_at', 0) if item[1]['confirmed'] else -item[1].get('last_seen', 0),
            item[0], item[1]['id'],
        ))
        groups = []
        for name, track in tracks:
            group = min(groups, key=lambda g: distance(track, g.anchor), default=None)
            if group is None or distance(track, group.anchor) >= ASSOCIATION_RADIUS:
                group = TargetGroup(track)
                groups.append(group)
            group.tracks.append((name, track))

        # Confirmed anchors retain their IDs if a pending observation drifts away.
        # Allocate only once, and keep the oldest available ID when groups merge.
        used, bindings, markers = set(), {}, []
        for group in groups:
            keys = [(name, track['id']) for name, track in group.tracks]
            inherited = [self.ids[key] for key in keys if key in self.ids and self.ids[key] not in used]
            confirmed_ids = [self.ids[name, track['id']] for name, track in group.tracks
                             if track['confirmed'] and (name, track['id']) in self.ids
                             and self.ids[name, track['id']] not in used]
            number = min(confirmed_ids or inherited, default=self.next_id)
            if number == self.next_id:
                self.next_id += 1
            used.add(number)
            bindings.update(dict.fromkeys(keys, number))
            confirmed_by = sorted({name for name, track in group.tracks if track['confirmed']})
            current = any(not track.get('reacquiring') and now-track.get('last_seen', now) <= RECENT_SIGHTING_S
                          for _, track in group.tracks)
            markers.append(dict(id=number, x=group.anchor['x'], y=group.anchor['y'],
                                status='confirmed' if confirmed_by else 'suspected' if current else 'review',
                                confirmed_by=confirmed_by,
                                observed_by=sorted({name for name, _ in group.tracks})))
        self.ids = bindings

        active = {}
        for name, frame in frames.items():
            rescue = frame.get('rescue', {})
            track = next((v for v in rescue.get('victims', []) if v['id'] == rescue.get('active')), None)
            if track is None:
                continue
            number = self.ids.get((name, track['id']))
            if number is None:
                near = min(markers, key=lambda marker: distance(marker, track), default=None)
                if near is not None and distance(near, track) < ASSOCIATION_RADIUS:
                    number = near['id']
            active[name] = number
        return dict(marks=sorted(markers, key=lambda marker: marker['id']), active=active)


def distance(a, b):
    return math.hypot(a['x']-b['x'], a['y']-b['y'])


def overview(frames, now):
    # The raster is for display only. Occupied evidence takes precedence, and
    # coverage is combined by set union on the shared ENU grid.
    latest = max(frames.values(), key=lambda frame: frame['time'])
    base = latest['map']
    dimensions = ('nx', 'ny', 'xmin', 'ymin', 'resolution')
    compatible = [frame for frame in frames.values()
                  if all(frame['map'][key] == base[key] for key in dimensions)]
    priority = '0312'  # unknown, tentative, free, occupied
    grid = ''.join(max(values, key=priority.index)
                   for values in zip(*(frame['map']['grid'] for frame in compatible)))
    rescues = [frame.get('rescue', {}) for frame in compatible]
    covered = set().union(*(rescue.get('covered', []) for rescue in rescues))
    reachable = set().union(*(rescue.get('reachable_cells', []) for rescue in rescues))
    reachable = {cell for cell in reachable if grid[cell] == '1'}
    robots = {name: dict(pose=frame['pose'], state=frame['state'], trajectory=frame['trajectory'],
                         type=frame['team'].get('type', 'legged'), skill=frame.get('skill'),
                         claim=frame['team'].get('claim'), fresh=now-frame['time'] <= 1.5)
              for name, frame in frames.items()}
    return dict(schema=1, overview=True, time=now, frame=latest['frame'], state='team_overview',
                cooperative=any(frame['team'].get('cooperative', False) for frame in frames.values()),
                map={**base, 'grid': grid}, robots=robots,
                terrain=sorted(set().union(*(frame.get('terrain', []) for frame in compatible))),
                rescue=dict(covered=sorted(covered), searched=len(covered & reachable), reachable=len(reachable)))


class TeamDashboard:
    def __init__(self, results, members):
        self.paths = {name: results/name/'live.json' for name in members}
        self.lock = Lock()
        self.stamps, self.frames = {}, {}
        self.registry = TeamTargets()
        self.targets = dict(marks=[], active={})
        self.version, self.clock = 0, 0.
        self.overview = None

    def read(self, selected):
        with self.lock:
            changed = False
            for name, path in self.paths.items():
                try:
                    stamp = path.stat().st_mtime_ns
                    if self.stamps.get(name) == stamp:
                        continue
                    frame = json.loads(path.read_text())
                except (OSError, ValueError):
                    continue
                if (not isinstance(frame, dict) or frame.get('team', {}).get('id') != name
                    or frame.get('schema') != 1 or not frame.get('map') or 'time' not in frame):
                    continue
                self.stamps[name] = stamp
                self.frames[name] = frame
                changed = True
            if changed:
                now = max(frame['time'] for frame in self.frames.values())
                if now+.4 < self.clock:
                    self.registry = TeamTargets()
                self.clock = now
                self.targets = self.registry.update(self.frames, now)
                self.version += 1
                self.overview = None
            if selected == 'team':
                if self.overview is None and self.frames:
                    self.overview = overview(self.frames, self.clock)
                frame = self.overview
            else:
                frame = self.frames.get(selected)
            return dict(version=self.version, frame=frame, targets=self.targets)
