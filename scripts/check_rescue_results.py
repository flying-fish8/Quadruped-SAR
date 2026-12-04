#!/usr/bin/env python3
"""Recheck raw/archived search evidence without launching Webots."""
import argparse
import csv
import gzip
import json
import math
from pathlib import Path


def csv_rows(folder,name):
    path=folder/name
    stream=path.open() if path.exists() else gzip.open(str(path)+'.gz','rt')
    with stream:return list(csv.DictReader(stream))


def verify(folder):
    report=json.loads((folder/'report.json').read_text())
    run=json.loads((folder/'run.json').read_text())
    assert run['status']=='finished' and run['returncode']==0
    assert report['passed'] and not report['errors'] and report['metrics']['high_contacts']==0
    mission=json.loads((folder/'rescue.json').read_text())
    assert mission['finished'] and mission['state']=='search_complete'
    assert mission['searched']/mission['reachable']>=.90
    events=csv_rows(folder,'rescue-events.csv')
    poses=csv_rows(folder,'pose.csv')
    found={row['id']:float(row['time']) for row in events if row['event']=='discovered'}
    matches=set()
    for identifier,confirmation in report['confirmations'].items():
        assert identifier in found and confirmation['time']-found[identifier]>2
        assert confirmation['truth'] not in matches
        matches.add(confirmation['truth'])
        truth=report['truth'][confirmation['truth']]['position']
        assert math.dist(confirmation['estimate'],truth)<.45
        pose=min(poses,key=lambda p:abs(float(p['t'])-confirmation['time']))
        assert abs(float(pose['t'])-confirmation['time'])<.01
        distance=math.dist([float(pose['x']),float(pose['y'])],truth)
        assert .55<distance<1.55
        assert abs(distance-confirmation['physical_range_m'])<1e-6
        window=[p for p in poses if confirmation['time']-1.5<float(p['t'])<=confirmation['time']]
        drift=max(math.hypot(float(p['x'])-float(window[0]['x']),float(p['y'])-float(window[0]['y'])) for p in window)
        assert drift<.08
        image=(folder/f'victim-{identifier}-camera.jpg').read_bytes()
        assert len(image)>500 and image[:2]==b'\xff\xd8'
    assert len(matches)==len(report['truth'])==len(report['confirmations'])
    assert len(found)==len(report['truth']), 'Unexpected discovered marker'
    complete=json.loads((folder/'view-complete.json').read_text())
    assert sum(v['confirmed'] for v in complete['rescue']['victims'])==len(matches)
    assert (folder/'view-complete.png').read_bytes()[:8]==b'\x89PNG\r\n\x1a\n'
    assert events[-1]['event']=='search_complete'
    return dict(world=report['world'],passed=True,metrics=report['metrics'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders',type=Path,nargs='+')
    args=parser.parse_args()
    print(json.dumps([verify(folder) for folder in args.folders],indent=2))


if __name__=='__main__':main()
