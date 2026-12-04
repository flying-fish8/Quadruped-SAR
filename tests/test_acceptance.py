import csv
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common.acceptance import evaluate


class AcceptanceTest(unittest.TestCase):
    def setUp(self):
        with (ROOT / 'common/m0_sequence.csv').open() as f:
            self.phases = list(csv.DictReader(f))
        self.samples = []
        for tick in range(1401):
            t = tick * .02
            x = min(max(t - 5, 0), 4) * .2
            yaw = min(max(t - 12, 0), 4) * .35 - min(max(t - 19, 0), 4) * .35
            self.samples.append(dict(t=t, x=x, y=0., z=.3, roll=0., pitch=0., yaw=yaw))

    def test_known_good_motion(self):
        self.assertTrue(evaluate(self.samples, self.phases)['passed'])

    def test_immobile_robot_cannot_pass(self):
        for s in self.samples:
            s.update(x=0, yaw=0)
        result = evaluate(self.samples, self.phases)
        self.assertFalse(result['passed'])
        self.assertTrue(any('Forward' in e for e in result['errors']))

    def test_fall_is_rejected(self):
        self.samples[400]['roll'] = 1.2
        self.samples[400]['z'] = .1
        self.assertFalse(evaluate(self.samples, self.phases)['passed'])

    def test_stop_drift_is_rejected(self):
        for s in self.samples:
            if s['t'] > 24:
                s['x'] += (s['t'] - 24) * .2
        self.assertFalse(evaluate(self.samples, self.phases)['passed'])

    def test_wrong_turn_direction_is_rejected(self):
        for s in self.samples:
            s['yaw'] *= -1
        self.assertFalse(evaluate(self.samples, self.phases)['passed'])

    def test_missing_or_short_run_cannot_pass(self):
        self.assertFalse(evaluate([], self.phases)['passed'])
        self.assertFalse(evaluate(self.samples[:100], self.phases)['passed'])

    def test_nan_is_rejected(self):
        self.samples[10]['x'] = float('nan')
        self.assertFalse(evaluate(self.samples, self.phases)['passed'])


if __name__ == '__main__':
    unittest.main()
