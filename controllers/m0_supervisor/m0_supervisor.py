"""Observe the robot's physical pose; never set pose, velocity or motor commands."""
import csv
import json
import math
import os
from pathlib import Path
import sys

from controller import Supervisor

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from common.acceptance import evaluate


def main():
    observer = Supervisor()
    step = int(observer.getBasicTimeStep())
    if os.environ.get('QUADRUPED_VALIDATE') != '1':
        while observer.step(step) != -1:
            pass
        return
    output = Path(os.environ['QUADRUPED_RESULTS'])
    output.mkdir(parents=True, exist_ok=True)
    with (ROOT / 'common/m0_sequence.csv').open() as file:
        phases = list(csv.DictReader(file))
    robot = observer.getFromDef('SDUOG')
    if robot is None:
        raise RuntimeError('Missing DEF SDUOG')
    samples = []
    previous_yaw = None
    unwrapped_yaw = 0.
    tick = 0
    while observer.step(step) != -1:
        if tick % 10 == 0:
            x, y, z = robot.getPosition()
            r = robot.getOrientation()  # body-to-world 3x3, row-major
            roll = math.atan2(r[7], r[8])
            pitch = math.asin(max(-1., min(1., -r[6])))
            yaw = math.atan2(r[3], r[0])
            if previous_yaw is None:
                unwrapped_yaw = yaw
            else:
                unwrapped_yaw += math.atan2(math.sin(yaw - previous_yaw), math.cos(yaw - previous_yaw))
            previous_yaw = yaw
            samples.append(dict(t=observer.getTime(), x=x, y=y, z=z,
                                roll=roll, pitch=pitch, yaw=unwrapped_yaw))
        tick += 1
        if observer.getTime() >= float(phases[-1]['end_s']):
            report = evaluate(samples, phases)
            version_file = Path(os.environ.get('WEBOTS_HOME', '')) / 'resources/version.txt'
            report.update(world=Path(observer.getWorldPath()).name,
                          webots_version=version_file.read_text().strip() if version_file.is_file() else 'unknown',
                          simulation_time_s=observer.getTime(), seed=42)
            with (output / 'pose.csv').open('w', newline='') as file:
                writer = csv.DictWriter(file, fieldnames=list(samples[0]))
                writer.writeheader()
                writer.writerows(samples)
            (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
            print('[M0] ' + ('PASS' if report['passed'] else 'FAIL') + ': ' + str(output / 'report.json'), flush=True)
            if os.environ.get('QUADRUPED_HOLD_VIEW') == '1':
                observer.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
                while observer.step(step) != -1:
                    pass
            else:
                observer.simulationQuit(0 if report['passed'] else 1)
            return


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        print('[M0] Observer failed: ' + str(error), file=sys.stderr, flush=True)
        # The outer runner also requires a valid report, so a crash cannot pass.
        raise
