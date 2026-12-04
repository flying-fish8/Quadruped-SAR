#!/usr/bin/env python3
"""Restore the locked Webots assets; normal users already have these files.

Maintainers can restore from a Webots URL-hashed asset cache, an upstream
directory, or HTTPS. Original Git blob hashes are checked before URI rewriting.
Seven neutral decorative textures are generated explicitly (requires Pillow).
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
BASE = 'https://raw.githubusercontent.com/cyberbotics/webots/'


def normalize(data):
    return re.sub(rb'https://raw.githubusercontent.com/cyberbotics/webots/[^/]+/', b'webots://', data)


def git_sha(data):
    return hashlib.sha1(b'blob ' + str(len(data)).encode() + b'\0' + data).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir', type=Path)
    parser.add_argument('--cache', type=Path, default=Path.home() / '.cache/Cyberbotics/Webots/assets')
    parser.add_argument('--download', action='store_true', help='Download files unavailable locally')
    args = parser.parse_args()
    lock = json.loads((ROOT / 'docs/webots-assets-lock.json').read_text())
    destination = ROOT / 'vendor/webots'
    mapping = {f['path']: f for f in lock['files']}
    for item in lock['files']:
        path = item['path']
        output = destination / path
        output.parent.mkdir(parents=True, exist_ok=True)
        if 'neutral_rgb' in item:
            from PIL import Image
            image = Image.new('RGB', (8, 8), tuple(item['neutral_rgb']))
            image.save(output, quality=100, subsampling=0) if output.suffix == '.jpg' else image.save(output)
            continue
        candidates = []
        if args.source_dir:
            candidates.append(args.source_dir / path)
        for ref in (lock['ref'], lock['commit']):
            key = hashlib.sha1((BASE + ref + '/' + path).encode()).hexdigest()
            candidates.append(args.cache / key)
        # Existing transformed PROTOs are handled by the manifest checker instead.
        data = None
        for candidate in candidates:
            if candidate.is_file():
                blob = candidate.read_bytes()
                if path.endswith('.proto'):
                    blob = normalize(blob)
                if git_sha(blob) == item['sha']:
                    data = blob
                    break
        if data is None and args.download:
            with urllib.request.urlopen(BASE + lock['commit'] + '/' + path, timeout=30) as response:
                data = response.read()
        if data is None:
            raise RuntimeError('Missing upstream asset: ' + path + '; use --download or --source-dir')
        if git_sha(data) != item['sha']:
            raise RuntimeError('Upstream hash mismatch: ' + path)
        if path.endswith('.proto'):
            text = data.decode()
            # Convert all Webots asset URLs, including URLs inside JS templates.
            def replace(match):
                target = match[1]
                if target not in mapping:
                    raise RuntimeError('Asset lock lacks ' + target)
                return os.path.relpath(destination / target, output.parent).replace(os.sep, '/')
            text = re.sub(r'webots://([^\s"\'<>]+\.(?:proto|jpg|jpeg|png|hdr|obj|stl|dae))', replace, text)
            data = text.encode()
        output.write_bytes(data)
    print(f"Restored {len(lock['files'])} Webots resources; 7 explicitly neutral decorative textures.")


if __name__ == '__main__':
    main()
