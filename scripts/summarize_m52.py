#!/usr/bin/env python3
"""Archive physical benchmark runs and compute shared-grid, paired metrics."""
import argparse
from collections import Counter, defaultdict
import csv
import gzip
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
from statistics import median
import tarfile

from evaluate_m52 import MODES, ROOT, Trial, write_json

COORDINATION_ARCHIVE = ROOT / 'benchmarks/coordination'
HISTORY = {42: False, 43: True}
TRACE_FILES = ('controller.csv', 'navigation.csv', 'pose.csv', 'occupancy.csv', 'rescue.json',
               'rescue-events.csv', 'terrain-skill.csv', 'step-skill.csv', 'local-motion.csv')
EVENTS = {'confirmed', 'active_step_policy', 'step_motion_timeout', 'active_step_passed',
          'learned_low_gait', 'terrain_passed', 'terrain_no_progress_or_exit', 'skill_fall_assessment',
          'skill_self_righting', 'skill_unavailable', 'skill_gait', 'wall_local_rejoin',
          'wall_local_replan', 'frontier_approach_exhausted', 'wall_route_abandoned',
          'yield_clue_corridor'}
SCENE_START = re.compile(r'DEF (SDUOG_[AB]|ROSBOT_C) \w+\s*\{\s*translation ([^\n]+)\s*rotation ([^\n]+)')


def read_json(path):
    return json.loads(path.read_text())


def archive(raw, bundle):
    """Keep exact reports and fixture text, plus compressed robot traces."""
    matrix = raw / 'benchmark.json'
    bundle.mkdir(parents=True)
    shutil.copyfile(matrix, bundle / matrix.name)
    for config in read_json(matrix)['trials']:
        trial = Trial(**config)
        src = raw / trial.key
        out = bundle / trial.key
        out.mkdir()
        for filename in ('trial.json', 'launcher.log'):
            if (src / filename).is_file():
                shutil.copyfile(src / filename, out / filename)
        matches = list(src.glob('*/run.json'))
        if len(matches) > 1:
            raise ValueError(f'Multiple process records for {trial.key}')
        if not matches:
            continue
        directory = matches[0].parent
        for filename in ('run.json', 'report.json', 'scene.wbt.txt', 'webots.log'):
            p = directory / filename
            if p.is_file():
                shutil.copyfile(p, out / filename)
        files = sorted(
            p for name in TRACE_FILES for p in (*directory.glob(f'*/{name}'), directory / name) if p.is_file())
        if files:
            with (out / 'traces.tar.gz').open('wb') as stream:
                with gzip.GzipFile(filename='', fileobj=stream, mode='wb', mtime=0) as packed:
                    with tarfile.open(fileobj=packed, mode='w|') as archive_file:
                        for path in files:
                            archive_file.add(path, arcname=path.relative_to(directory).as_posix(), recursive=False)


def read_artifacts(folder, names, solo=False):
    masks, events = [], {}
    packed = folder / 'traces.tar.gz'
    archive_file = tarfile.open(packed, 'r:gz') if packed.is_file() else None
    try:
        for robot in names:
            prefix = Path() if solo else Path(robot)
            def read(name):
                relative = prefix / name
                path = folder / relative
                if archive_file:
                    try:
                        with archive_file.extractfile(relative.as_posix()) as f:
                            return f.read().decode()
                    except KeyError:
                        return None
                if path.is_file():
                    return path.read_text()
                path = path.with_suffix(path.suffix + '.gz')
                if path.is_file():
                    with gzip.open(path, 'rt') as f:
                        return f.read()
                return None
            if (state := read('rescue.json')) is not None:
                masks.append(set(json.loads(state)['local_covered']))
            if (log := read('rescue-events.csv')) is not None:
                events[robot] = [{'event': e['event'], 't': float(e['time'])}
                                 for e in csv.DictReader(log.splitlines()) if e['event'] in EVENTS]
    finally:
        if archive_file:
            archive_file.close()
    return (masks if len(masks) == len(names) else None), events


def normalize_scene(scene, coordination):
    if coordination:
        # The single-machine arm omits only the second robot. Match all other nodes.
        lo, hi = scene.find('DEF SDUOG_B '), scene.find('Robot { name "M2.3 observer"')
        if lo >= 0 and hi > lo:
            scene = scene[:lo] + scene[hi:]
    return sha256(scene.encode()).hexdigest()


def describe_scene(scene, coordination):
    return dict(seed_pose_match=normalize_scene(scene, coordination),
                scene_sha256=sha256(scene.encode()).hexdigest(),
                starts={name: {'xyz': xyz.split(), 'axis_yaw': rotation.split()}
                        for name, xyz, rotation in SCENE_START.findall(scene)})


def load_scene_metadata(folder, coordination):
    snapshot = folder / 'scene.wbt.txt'
    if snapshot.is_file():
        return describe_scene(snapshot.read_bytes().decode(), coordination)
    metadata = folder / 'scene-fingerprint.json'
    if metadata.is_file():
        return read_json(metadata)
    return {}


def load_trial(trial, folder, cohort, binary_sha256=None):
    receipt = folder / 'trial.json'
    config = folder / 'run.json'
    score = folder / 'report.json'
    recorded = read_json(config) if config.is_file() else {}
    receipt = read_json(receipt) if receipt.is_file() else {}
    report = read_json(score) if score.is_file() else {}
    scene = load_scene_metadata(folder, trial.fixture == 'coordination')
    if recorded:
        expected_mode = MODES[trial.variant][1] if trial.fixture == 'coordination' else 'coop'
        expected_variant = trial.variant if trial.fixture != 'coordination' and trial.variant != 'full' else None
        expected_fleet = None if trial.fixture == 'coordination' else trial.fixture
        if (recorded.get('seed'), recorded.get('swap_starts'), recorded.get('ablation'), recorded.get('fleet'),
            recorded.get('mode')) != (trial.seed, trial.swapped, expected_variant, expected_fleet, expected_mode):
            raise ValueError(f'Process metadata does not match the planned arm in {folder}')
    finished = recorded.get('status') == 'finished'
    evaluated = finished and bool(report) and 'passed' in report and recorded.get('returncode') in (0, 1)
    if evaluated and (recorded['returncode'] == 0) != report['passed']:
        raise ValueError(f'Physical report and process return code disagree in {folder}')
    robots = report.get('robots', {})
    masks, events = read_artifacts(folder, robots, trial.variant == 'solo')
    covered = set(report.get('covered_cells', []))
    if evaluated and masks is not None and set().union(*masks) != covered:
        raise ValueError(f'Robot coverage masks differ from the last scored frame in {folder}')
    terrain = report.get('disaster', {}).get('robots', {})
    recoveries = report.get('recovery', {}).get('events', [])
    recover_at = next((float(row['time']) for row in recoveries if row['event'] == 'skill_gait'), None)
    row = dict(**trial.__dict__, cohort=cohort, key=trial.key,
               evidence=folder.relative_to(ROOT).as_posix() if folder.is_relative_to(ROOT) else str(folder),
               binary_sha256=binary_sha256,
               status='scored' if evaluated else recorded.get('status', 'unscored'),
               exit_code=recorded.get('returncode'), launcher_exit=receipt.get('launcher_returncode'),
               wall_time_s=receipt.get('wall_time_s'),
               seed_pose_match=scene.get('seed_pose_match'),
               scene_sha256=scene.get('scene_sha256'),
               starts=scene.get('starts', {}),
               passed=report.get('passed') if evaluated else None,
               errors=report.get('errors', []) if evaluated else [],
               ended_s=report.get('simulation_time_s'),
               terminal=report.get('terminal'),
               accepted_time_s=report.get('simulation_time_s') if evaluated and report['passed'] else None,
               all_confirmed_s=report.get('all_confirmed_at'),
               confirmed=report.get('confirmed_unique'),
               targets=report.get('victims_total'),
               duplicate_confirmations=report.get('duplicate_confirmations'),
               online_coverage=report.get('joint_online_coverage'),
               online_overlap_m2=report.get('overlap_m2'),
               distance_m=report.get('total_distance_m'),
               min_separation_m=report.get('min_separation_m'),
               high_contact_count=sum(m['high_contacts'] for m in robots.values()) if robots else None,
               max_tilt_rad=max((m['max_tilt_rad'] for m in robots.values()), default=None),
               unsafe_pose_or_contact_robots=sum('high obstacle contact or unsafe physical pose' in e for e in report.get('errors', []))
               if evaluated else None,
               roof_contact_count=sum(m['ceiling_contacts'] for m in terrain.values()) if terrain else None,
               roof_overlap_count=sum(m['roof_overlap'] for m in terrain.values()) if terrain else None,
               step_crossings=sum(len(m['step']) for m in terrain.values()) if terrain else None,
               low_crossings=sum(len(m['passage']) for m in terrain.values()) if terrain else None,
               ridge_crossed=any(m['rib_crossed'] for m in terrain.values()) if terrain else None,
               fall_detected=any(e['event'] == 'skill_fall_assessment' for e in recoveries) if recoveries else None,
               recovered_gait_s=recover_at, handoff_completed=report.get('handoff_completed'),
               confirmations_by_robot=dict(Counter(c['robot'] for c in report.get('confirmations', []) if c['valid'])),
               distance_by_robot_m={name: values['distance_m'] for name, values in robots.items()},
               events=events, common_ref_cells=None, common_coverage=None, common_overlap_m2=None, target_rate=None)
    if row['targets']:
        row['target_rate'] = row['confirmed'] / row['targets']
    return row, set(report.get('reachable_cells', [])), covered, masks


def paired_metrics(block):
    rows = [r for r, *_ in block]
    variants = [r['variant'] for r in rows]
    if len(set(variants)) != len(variants):
        raise ValueError(f'Duplicate variant in matched block {rows[0]["key"]}')
    signatures = {r['seed_pose_match'] for r in rows if r['seed_pose_match']}
    if len(signatures) > 1:
        raise ValueError(f'Start positions or scenario nodes differ in {rows[0]["key"]}')
    shared_roster = {r['scene_sha256'] for r in rows if r['variant'] != 'solo' and r['scene_sha256']}
    if len(shared_roster) > 1:
        raise ValueError(f'Full world differs among arms with the same roster in {rows[0]["key"]}')
    if len({r['binary_sha256'] for r in rows}) > 1:
        raise ValueError(f'Controller build differs in {rows[0]["key"]}')
    complete = all(r['passed'] is not None and r['seed_pose_match'] for r in rows)
    reference = set().union(*(reach for _, reach, *_ in block)) if complete else set()
    for row, _, covered, masks in block:
        if not reference:
            continue
        row['common_ref_cells'] = len(reference)
        row['common_coverage'] = len(covered & reference) / len(reference)
        if masks is not None:
            prior, overlap = set(), set()
            for mask in masks:
                overlap |= prior & mask
                prior |= mask
            row['common_overlap_m2'] = len(overlap & reference) * .01
    return rows


PAIRED_FIELDS = ('passed', 'target_rate', 'ended_s', 'accepted_time_s', 'all_confirmed_s', 'common_coverage',
                 'common_overlap_m2', 'distance_m', 'min_separation_m', 'high_contact_count',
                 'step_crossings', 'low_crossings')


def contrasts(block, anchor):
    reference = next((row for row in block if row['variant'] == anchor), None)
    if reference is None or reference['passed'] is None:
        return []
    result = []
    for row in block:
        if row['variant'] == anchor or row['passed'] is None:
            continue
        result.append(dict(cohort=row['cohort'], fixture=row['fixture'], seed=row['seed'],
                           swapped=row['swapped'], reference=anchor, treatment=row['variant'],
                           deltas={k: row[k] - reference[k] for k in PAIRED_FIELDS
                                   if row[k] is not None and reference[k] is not None}))
    return result


def aggregate(rows):
    variants = defaultdict(list)
    for row in rows:
        variants[row['cohort'], row['fixture'], row['variant']].append(row)
    summary = []
    for (cohort, fixture, variant), group in variants.items():
        scored = [row for row in group if row['passed'] is not None]
        passed = sum(row['passed'] for row in scored)
        totals = {field: sum(row[field] or 0 for row in scored) for field in ('targets', 'confirmed')}
        medians = {}
        for field in PAIRED_FIELDS[2:]:
            observed = [row[field] for row in scored if row[field] is not None]
            if observed:
                medians[field] = dict(median=median(observed), count=len(observed),
                                      minimum=min(observed), maximum=max(observed))
        summary.append(dict(cohort=cohort, fixture=fixture, variant=variant, planned=len(group),
                            scored=len(scored), passed=passed, timed_out_in_sim=sum(not r['terminal'] for r in scored),
                            mission_success_rate=passed / len(scored) if scored else None,
                            target_rate=totals['confirmed'] / totals['targets'] if totals['targets'] else None,
                            **totals, distributions=medians))
    return summary


def summarize(bundles, output):
    blocks = defaultdict(list)
    for seed, swapped in HISTORY.items():
        for mode in MODES:
            trial = Trial('coordination', mode, seed, swapped)
            blocks['historical-m23', 'coordination', seed, swapped].append(
                load_trial(trial, COORDINATION_ARCHIVE / f'seed-{seed}' / mode, 'historical-m23'))
    for bundle in bundles:
        manifest = read_json(bundle / 'benchmark.json')
        binary = manifest['provenance']['sha256']['controllers/sduog_rl/sduog_rl']
        for config in manifest['trials']:
            trial = Trial(**config)
            blocks['m52', trial.fixture, trial.seed, trial.swapped].append(
                load_trial(trial, bundle / trial.key, 'm52', binary))
    rows, differences = [], []
    for key, block in blocks.items():
        group = paired_metrics(block)
        rows += group
        differences += contrasts(group, 'independent' if key[1] == 'coordination' else 'full')
    output.mkdir(parents=True, exist_ok=True)
    write_json(output / 'metrics.json', rows)
    write_json(output / 'paired-deltas.json', differences)
    write_json(output / 'aggregate.json', aggregate(rows))
    csv_rows = [{k: v for k, v in row.items() if k not in ('events', 'starts', 'errors',
                'confirmations_by_robot', 'distance_by_robot_m')} | {'errors': ' | '.join(row['errors'])} for row in rows]
    with (output / 'metrics.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(csv_rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(csv_rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest='action', required=True)
    pack = subparsers.add_parser('archive')
    pack.add_argument('raw', type=Path)
    table = subparsers.add_parser('summary')
    table.add_argument('--bundle', action='append', type=Path, default=[], help='An archive directory from this tool')
    for sub in (pack, table):
        sub.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.action == 'archive':
        archive(args.raw.resolve(), args.output.resolve())
    else:
        summarize([bundle.resolve() for bundle in args.bundle], args.output.resolve())


if __name__ == '__main__':
    main()
