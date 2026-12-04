#!/usr/bin/env python3
"""Create shareable figures from M5.2's recorded physics metrics (Matplotlib)."""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
matplotlib.rcParams['svg.hashsalt'] = 'quadruped-sar-m52'
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

MODES = ('solo', 'independent', 'cooperative')
LABELS = ('Solo', 'Independent pair', 'Cooperative pair')
TREATMENTS = (
    ('disaster', 'distance-bids', 'Distance bids'),
    ('disaster', 'step-reference', 'Step reference gait'),
    ('disaster', 'low-reference', 'Low-passage reference gait'),
    ('disaster-rough', 'no-local-search', 'Local pose search disabled'),
    ('disaster-recovery', 'stop-on-fall', 'Stop after fall assessment'),
)
COLORS = ('#17637d', '#c25a2d', '#526245', '#6d5680')


def stylize(axis):
    axis.spines[['top', 'right']].set_visible(False)
    axis.grid(axis='y', alpha=.22)
    axis.set_axisbelow(True)


def series(axis, group, labels, field, index, color):
    data = [(i + (index % 3 - .5) * .065, row[field], row['passed'])
            for i, row in enumerate(group) if row and row['passed'] is not None and row[field] is not None]
    if not data:
        return
    axis.plot([x for x, _, _ in data], [y for _, y, _ in data], color=color, alpha=.5, linewidth=1.3)
    for x, y, passed in data:
        marker = 'o' if passed else 'x'
        axis.plot(x, y, marker=marker, linestyle='none', color=color, markersize=6)
    if field == 'target_rate':
        axis.set_ylim(-.04, 1.08)
        axis.set_yticks([0., .5, 1.], ['0%', '50%', '100%'])
    axis.set_xticks(range(len(labels)), labels)


def legends(keys):
    return [Line2D([], [], color=COLORS[i % len(COLORS)], label=label, linewidth=2)
            for i, label in enumerate(keys)] + [
        Line2D([], [], marker='o', color='#30363d', linestyle='none', label='Physical acceptance passed'),
        Line2D([], [], marker='x', color='#30363d', linestyle='none', label='Physical acceptance failed'),
    ]


def save(fig, output, stem):
    vector = output / (stem + '.svg')
    fig.savefig(vector, facecolor='white', metadata={'Date': None})
    vector.write_text('\n'.join(line.rstrip() for line in vector.read_text().splitlines()) + '\n')
    fig.savefig(output / (stem + '.png'), dpi=150, facecolor='white')
    plt.close(fig)


def coordination(rows, output):
    cohorts = defaultdict(dict)
    for row in rows:
        if row['fixture'] == 'coordination':
            cohorts[row['cohort'], row['seed'], row['swapped']][row['variant']] = row
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.2))
    panels = (
        ('all_confirmed_s', 'All targets first confirmed (s)'),
        ('common_overlap_m2', 'Overlap of local search coverage (m²)'),
        ('distance_m', 'Total travel (m)'),
        ('common_coverage', 'Common-grid coverage (%)'),
    )
    labels = []
    for i, ((cohort, seed, swap), entries) in enumerate(cohorts.items()):
        layout = 'swapped starts' if swap else 'original starts'
        labels.append(f'{cohort} · seed {seed} · {layout}')
        for (field, title), axis in zip(panels, axes.flat):
            group = [entries.get(mode) for mode in MODES]
            if field == 'common_coverage':
                group = [{**row, field: 100*row[field]} if row and row[field] is not None else row for row in group]
            series(axis, group, LABELS, field, i, COLORS[i % len(COLORS)])
            stylize(axis)
            axis.set_title(title, loc='left', fontsize=11)
    fig.suptitle('Matched search modes on the Small fixture', x=.08, ha='left', fontsize=16)
    fig.legend(handles=legends(labels), loc='lower center', ncol=2, fontsize=8, frameon=False, bbox_to_anchor=(.5, .01))
    fig.tight_layout(rect=(.025, .12, .99, .92), h_pad=2)
    save(fig, output, 'coordination')


def ablations(rows, output):
    lookup = {(row['fixture'], row['variant'], row['seed']): row for row in rows if row['cohort'] == 'm52'}
    seeds = sorted({seed for (fixture, _, seed) in lookup if fixture != 'coordination'})
    if not seeds:
        return
    separations = [row['min_separation_m'] for row in lookup.values() if row['min_separation_m'] is not None]
    min_limit = min(.75, min(separations, default=.9) - .05)
    max_limit = max(2., max(separations, default=2.) + .1)
    fig, axes = plt.subplots(len(TREATMENTS), 3, sharex=True, figsize=(13., 12))
    for y, (fixture, treatment, title) in enumerate(TREATMENTS):
        for x, (field, panel) in enumerate((('target_rate', 'Fraction of targets confirmed'),
                                            ('ended_s', 'Observation duration (s)'),
                                            ('min_separation_m', 'Minimum robot spacing (m)'))):
            axis = axes[y, x]
            stylize(axis)
            for i, seed in enumerate(seeds):
                pair = [lookup.get((fixture, variant, seed)) for variant in ('full', treatment)]
                series(axis, pair, ('Full', 'Ablated'), field, i, COLORS[i % len(COLORS)])
            if y == 0:
                axis.set_title(panel, loc='left', fontsize=11)
            if x == 0:
                axis.set_ylabel(title, fontsize=9)
            elif field == 'ended_s':
                axis.set_ylim(0, 385)
                axis.axhline(360, linewidth=1, color='#a4a9b1', linestyle='--')
            else:
                axis.set_ylim(min_limit, max_limit)
                axis.axhline(.90, linewidth=1, color='#a4a9b1', linestyle='--')
    fig.suptitle('Matched integrated-disaster ablations', x=.11, ha='left', fontsize=16)
    fig.text(.11, .943, 'Each line shares the same world, starts and scoring. Dashed lines show the existing limits.',
             fontsize=9, color='#373a44')
    fig.legend(handles=legends([f'Seed {s}' for s in seeds]), loc='lower center', fontsize=9,
               frameon=False, ncol=2, bbox_to_anchor=(.5, .015))
    fig.tight_layout(rect=(.06, .08, .99, .925), h_pad=1.3)
    save(fig, output, 'disaster-ablations')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('metrics', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = json.loads(args.metrics.read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    coordination(rows, args.output)
    ablations(rows, args.output)


if __name__ == '__main__':
    main()
