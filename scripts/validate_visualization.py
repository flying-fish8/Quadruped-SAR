#!/usr/bin/env python3
"""Real Webots visualization acceptance; --check-existing rechecks a prior suite."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CASES = [
    ('showcase-on', ['--map', 'showcase', '--visualize'], 0),
    ('showcase-off', ['--map', 'showcase', '--no-visualize'], 0),
    ('showcase-fault', ['--map', 'showcase', '--lidar-fault-at', '8'], 1),
    ('m1-regression', ['--map', 'm1'], 0),
]


def verify(summary, base=ROOT):
    records = {r['case']: r for r in summary}
    reports = {}
    for name, _, expected in CASES:
        record = records[name]
        assert record['returncode'] == expected, name
        folder = base / record['results']
        report = json.loads((folder / 'report.json').read_text())
        assert report['passed'] is (expected == 0), name
        run = json.loads((folder / 'run.json').read_text())
        assert run['status'] == 'finished' and run['returncode'] == expected, name
        reports[name] = report
    on = base / records['showcase-on']['results']
    off = base / records['showcase-off']['results']
    assert reports['showcase-on'] == reports['showcase-off'], 'Display changed physics metrics'
    assert (on / 'pose.csv').read_bytes() == (off / 'pose.csv').read_bytes(), 'Display changed actual poses'
    assert not (off / 'live.json').exists(), 'Visualization was not disabled'
    snapshots = [json.loads((on / f'view-{stage}.json').read_text())
                 for stage in ('early', 'middle', 'late')]
    truth = list(csv.DictReader((on / 'pose.csv').open()))
    errors = []
    for stage, view in zip(('early', 'middle', 'late'), snapshots):
        m = view['map']
        assert len(m['grid']) == m['nx'] * m['ny'] and set(m['grid']) <= set('0123')
        assert all(0 <= c < len(m['grid']) for c in view['expanded'] + view['inflated'])
        assert view['schema'] == 1 and view['scan'] and view['path'] and view['expanded']
        assert (on / f'view-{stage}.png').read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
        nearest = min(truth, key=lambda row: abs(float(row['t']) - view['time']))
        assert abs(float(nearest['t']) - view['time']) < .01
        error = math.dist(view['pose'][:3], [float(nearest[k]) for k in ('x', 'y', 'z')])
        assert error < .03, (stage, error)
        errors.append(error)
    for key in ('frame', 'time', 'known', 'scans', 'plans'):
        assert all(a[key] < b[key] for a, b in zip(snapshots, snapshots[1:])), key
    assert len(snapshots[0]['trajectory']) < len(snapshots[-1]['trajectory'])
    fault = json.loads((base / records['showcase-fault']['results'] / 'view-middle.json').read_text())
    assert fault['state'] == 'sensor_stop' and fault['command'] == [0, 0, 0]
    assert fault['scan'] == [] and fault['recoveries'] == 0
    result = dict(passed=True, physics_on_off_identical=True,
                  max_display_truth_error_m=max(errors), fault_display='sensor_stop',
                  snapshots=[dict(time=v['time'], known=v['known'], plans=v['plans'],
                                  path_points=len(v['path']), trail_points=len(v['trajectory']))
                             for v in snapshots])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-existing', type=Path, help='summary.json from a completed suite')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--output', type=Path, default=ROOT / 'results/visual-benchmark')
    args = parser.parse_args()
    output = args.check_existing.parent if args.check_existing else args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if args.check_existing:
        summary = json.loads(args.check_existing.read_text())
    else:
        summary = []
        for name, options, expected in CASES:
            print('Running ' + name, flush=True)
            command = [sys.executable, '-u', str(ROOT / 'scripts/run.py'), *options,
                       '--mode', 'autonomous', '--timeout', '300']
            if args.headless:
                command.append('--headless')
            run = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=320)
            (output / (name + '.log')).write_text(run.stdout + run.stderr)
            location = next((line[9:] for line in run.stdout.splitlines() if line.startswith('Results: ')), None)
            summary.append(dict(case=name, returncode=run.returncode,
                                passed=run.returncode == expected, results=location))
            (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    result = verify(summary, output)
    (output / 'verification.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
