#!/usr/bin/env python3
"""Run matched Webots trials without changing the independent acceptance thresholds."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

from evaluate_m23 import MODES

ROOT = Path(__file__).resolve().parents[1]
DISASTER = {
    'disaster': ('full', 'distance-bids', 'step-reference', 'low-reference'),
    'disaster-recovery': ('full', 'stop-on-fall'),
    'disaster-rough': ('full', 'no-local-search'),
}


@dataclass(frozen=True)
class Trial:
    fixture: str
    variant: str
    seed: int
    swapped: bool = False

    @property
    def key(self):
        pose = '-swapped' if self.swapped else ''
        return f'{self.fixture}-{self.seed}{pose}-{self.variant}'

    def command(self, output, timeout):
        if self.fixture == 'coordination':
            map_name, mode = MODES[self.variant]
            fixture = ['--full-search']
            if self.swapped:
                fixture.append('--swap-starts')
        else:
            map_name, mode = 'team', 'coop'
            fixture = ['--fleet', self.fixture]
            if self.variant != 'full':
                fixture += ['--ablation', self.variant]
        return [sys.executable, '-u', str(ROOT / 'scripts/run.py'), '--map', map_name, '--mode', mode,
                '--headless', '--no-visualize', '--seed', str(self.seed),
                '--timeout', str(timeout), '--results', str(output), *fixture]


def write_json(path, data):
    staged = path.with_suffix('.tmp')
    staged.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    staged.replace(path)


def provenance():
    paths = subprocess.check_output(
        ['git', 'ls-files', '-z', '--', 'common', 'controllers/mission_supervisor', 'controllers/sduog_rl',
         'protos', 'scripts', 'worlds/SAR_small_team.wbt'], cwd=ROOT).decode().strip('\0').split('\0')
    paths += ['controllers/sduog_rl/sduog_rl', 'scripts/evaluate_m52.py',
              'training/artifacts/active-step-m3r2.onnx', 'training/artifacts/low-gait-m3r11.onnx']
    webots = Path(os.environ['WEBOTS_HOME']) / 'webots' if os.environ.get('WEBOTS_HOME') else Path(shutil.which('webots'))
    version = webots.resolve().parent / 'resources' / 'version.txt'
    return {
        'git_head': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
        'webots_version': version.read_text().strip() if version.is_file() else None,
        'sha256': {p: sha256((ROOT / p).read_bytes()).hexdigest() for p in sorted(set(paths))
                   if (ROOT / p).is_file()},
    }


def run(trial, batch, timeout):
    output = batch / trial.key
    output.mkdir()
    start = time.monotonic()
    command = trial.command(output, timeout)
    with (output / 'launcher.log').open('w') as f:
        process = subprocess.run(command, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT, check=False)
    runs = list(output.glob('*/run.json'))
    directory = runs[0].parent if len(runs) == 1 else None
    report = directory / 'report.json' if directory is not None else None
    result = dict(**asdict(trial), command=command, launcher_returncode=process.returncode,
                  directory=directory.name if directory is not None else None,
                  has_report=report is not None and report.is_file(),
                  wall_time_s=round(time.monotonic() - start, 3))
    write_json(output / 'trial.json', result)
    print(trial.key, 'physical report' if result['has_report'] else 'MISSING physical report',
          f"(launcher exit {process.returncode})", flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New raw result directory')
    parser.add_argument('--group', choices=('disaster', 'coordination'), default='disaster')
    parser.add_argument('--seed', type=int, action='append', help='Default 42 and 43 for disaster, 44 for coordination')
    parser.add_argument('--jobs', choices=(1, 2, 3), type=int, default=2)
    parser.add_argument('--timeout', type=int, default=2100, help='Wall seconds per simulator process')
    parser.add_argument('--swap-starts', action='store_true', help='Swap the coordination starts within each matched block')
    parser.add_argument('--variant', action='append', help='Run only selected treatments, for individual replays')
    args = parser.parse_args()
    if args.group=='disaster' and args.swap_starts:
        parser.error('Disaster fixtures vary start poses through existing odd/even seed layout')
    if args.timeout <= 0 or any(not 0 <= s <= 2147483647 for s in args.seed or []):
        parser.error('Use a positive timeout and valid Webots seeds')
    fixtures = DISASTER if args.group == 'disaster' else {'coordination': tuple(MODES)}
    known = {variant for variants in fixtures.values() for variant in variants}
    if args.variant and not set(args.variant) <= known:
        parser.error('Available variants in this group: ' + ', '.join(sorted(known)))
    seeds = list(dict.fromkeys(args.seed or ([42, 43] if args.group == 'disaster' else [44])))
    trials = [Trial(fixture, variant, seed, args.swap_starts)
              for fixture, variants in fixtures.items() for seed in seeds for variant in variants
              if not args.variant or variant in args.variant]
    output = args.output.resolve()
    output.mkdir(parents=True)
    write_json(output / 'benchmark.json', {'provenance': provenance(), 'trials': [asdict(t) for t in trials]})
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futures = [pool.submit(run, trial, output, args.timeout) for trial in trials]
        completed = [future.result() for future in futures]
    return 0 if all(row['has_report'] for row in completed) else 1


if __name__ == '__main__':
    raise SystemExit(main())
