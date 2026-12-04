#!/usr/bin/env python3
"""Maintainer command: record final checked-in runtime assets after an intentional update."""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--keep-recorded',action='append',default=[],help='Retain a shipped checksum when a local world has personal edits')
    args=parser.parse_args()
    previous=json.loads((ROOT/'docs/asset-manifest.json').read_text())
    recorded={f['path']:f for f in previous['files']}
    lock = json.loads((ROOT / 'docs/webots-assets-lock.json').read_text())
    origins = {f['path']: f for f in lock['files']}
    paths = sorted({p for parent in ('vendor', 'protos', 'worlds', 'controllers/sduog_rl/models')
                    for p in (ROOT / parent).rglob('*') if p.is_file() and not p.name.startswith('.') and p.suffix not in ('.wbproj','.pyc') and '__pycache__' not in p.parts})
    files = []
    for p in paths:
        relative = p.relative_to(ROOT).as_posix()
        if relative in args.keep_recorded:
            files.append(recorded[relative]);continue
        item = dict(path=relative, sha256=hashlib.sha256(p.read_bytes()).hexdigest(), bytes=p.stat().st_size)
        if relative.startswith('vendor/webots/'):
            original = origins[p.relative_to(ROOT / 'vendor/webots').as_posix()]
            item['origin'] = 'generated-neutral-texture' if 'neutral_rgb' in original else 'webots-R2025a'
            item['upstream_git_sha'] = original['sha']
        elif relative.endswith('policy.onnx'):
            item['origin'] = 'SDUog course RL_controller/models/policy.onnx'
        files.append(item)
    document = dict(schema=1, ieee_commit='ea41783fceac35277164ffd99f7102469f53a4ad',
                    webots_commit=lock['commit'], files=files)
    (ROOT / 'docs/asset-manifest.json').write_text(json.dumps(document, indent=2) + '\n')
    print(f'Recorded {len(files)} runtime assets.')
