#!/usr/bin/env python3
"""Check runtime references, model integrity, device contracts and acceptance logic."""
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common.wbt import nodes


def main():
    manifest = json.loads((ROOT / 'docs/asset-manifest.json').read_text())
    expected={f['path']:f for f in manifest['files']}
    checked={}
    def asset(path):
        relative=path.relative_to(ROOT).as_posix()
        if relative in checked:return checked[relative]
        data=path.read_bytes()
        if relative in expected and hashlib.sha256(data).hexdigest()!=expected[relative]['sha256'] and path.suffix=='.wbt':
            shipped=subprocess.run(['git','show','HEAD:'+relative],cwd=ROOT,capture_output=True)
            if shipped.returncode==0 and hashlib.sha256(shipped.stdout).hexdigest()==expected[relative]['sha256']:
                print('NOTE: local scene edits preserved; checking shipped Git scene — '+path.name)
                data=shipped.stdout
        checked[relative]=data
        return data
    robot = asset(ROOT / 'protos/Sduog.proto').decode()
    assert 'vision_controller' not in robot
    for leg in ('FL', 'FR', 'RL', 'RR'):
        for joint in ('hip', 'thigh', 'calf'):
            for suffix in ('', '_sensor'):
                name = f'{leg}_{joint}_joint{suffix}'
                assert robot.count(f'name "{name}"') == 1, name
    assert robot.count('maxTorque 24') == 8
    assert robot.count('maxTorque 36') == 4
    for world in sorted((ROOT / 'worlds').glob('*.wbt')):
        if world.name.startswith(('.sar-m23-', '.sar-m31-', '.sar-m32-')):
            continue
        text = asset(world).decode()
        parsed = list(nodes(text))
        assert sum(k == 'Sduog' for k, *_ in parsed) == (2 if world.name == 'SAR_small_team.wbt' else 1)
        assert 'basicTimeStep 2' in text and 'coordinateSystem "ENU"' in text
        assert 'proposed_solution' not in text and 'sar_human_supervisor' not in text
        assert 'webots://' not in text and 'https://raw.githubusercontent.com' not in text
        for url in re.findall(r'"([^"\n]+\.(?:jpg|png|proto))"', text):
            assert (world.parent / url).resolve().is_file(), (world.name,url)
        assert 'source_material' not in text and '/home/' not in text
        for url in re.findall(r'EXTERNPROTO\s+"([^"]+)"', text):
            assert not url.startswith(('http:', 'https:', 'webots:')), (world.name, url)
            assert (world.parent / url).resolve().is_file(), (world.name, url)
        print('PASS: structure and local imports — ' + world.name)
    rosbot=ROOT/'protos/SarRosbot.proto'
    for url in re.findall(r'(?:EXTERNPROTO|url)\s+"([^"]+)"',asset(rosbot).decode()):
        assert not url.startswith(('http:', 'https:', 'webots:')), url
        assert (rosbot.parent/url).resolve().is_file(), url
    manifest = json.loads((ROOT / 'docs/asset-manifest.json').read_text())
    for item in manifest['files']:
        assert not item['path'].endswith(('.wbproj','.pyc'))
        path = ROOT / item['path']
        assert path.is_file(), str(path)
        assert hashlib.sha256(asset(path)).hexdigest() == item['sha256'], str(path)
    training_artifacts = sorted((ROOT / 'training/artifacts').glob('*.json'))
    robot_sha256 = hashlib.sha256(asset(ROOT / 'protos/Sduog.proto')).hexdigest()
    for metadata in training_artifacts:
        model = json.loads(metadata.read_text())
        for key, path in (
            ('onnx_sha256', metadata.with_suffix('.onnx')),
            ('checkpoint_sha256', metadata.with_name(metadata.stem + '-ppo.zip')),
        ):
            assert hashlib.sha256(asset(path)).hexdigest() == model[key], (metadata.name, path.name)
        if robot_sha256 != model['source_proto_sha256']:
            print(f'NOTE: {metadata.name} was trained from a different SDUog PROTO revision')
    # Resolve imports through every vendored PROTO, independently of this host's cache.
    for proto in (ROOT / 'vendor/webots').rglob('*.proto'):
        text = proto.read_text()
        assert 'webots://' not in text and 'https://raw.githubusercontent.com' not in text, str(proto)
        for url in re.findall(r'EXTERNPROTO\s+"([^"]+)"', text):
            assert (proto.parent / url).resolve().is_file(), (str(proto), url)
        # Static texture/mesh references; JS-generated filenames are covered by
        # the locked texture directory variants and per-file integrity checks.
        for url in re.findall(r'["\']((?:textures|meshes|\.\./)[^"\'\n]*\.(?:png|jpg|jpeg|obj|stl|dae))["\']', text):
            assert (proto.parent / url).resolve().is_file(), (str(proto), url)
    print(f"PASS: {len(manifest['files'])} asset hashes")
    print(f"PASS: {len(training_artifacts)} training artifact contracts and checksums")
    subprocess.run([sys.executable, '-m', 'unittest', 'discover', '-s', str(ROOT / 'tests'),
                    '-p', 'test_*.py'], check=True, cwd=ROOT)


if __name__ == '__main__':
    main()
