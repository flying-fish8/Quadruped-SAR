import json
from pathlib import Path
import sys
import tempfile
import unittest
from urllib.error import HTTPError
from urllib.request import urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from live_navigation import start_server
from team_view import TeamTargets


def track(number, x, *, seen=2, confirmed=False, remote=False, reacquiring=False):
    return dict(id=number, x=x, y=0., last_seen=seen, confirmed=confirmed, confirmed_at=seen,
                remote_only=remote, reacquiring=reacquiring)


def frame(name, tracks, *, time=2, active=0, grid='0112', covered=()):
    return dict(schema=1, frame=int(time*5), time=time, pose=[0., 0., .3, 0.],
                map=dict(nx=4, ny=1, xmin=0, ymin=0, resolution=.1, grid=grid),
                rescue=dict(victims=tracks, active=active, covered=covered, reachable_cells=[1, 2, 3]),
                team=dict(id=name, type='legged'), trajectory=[], terrain=[], state='exploring')


class TeamTargetsTest(unittest.TestCase):
    def test_shared_ids_and_actual_confirmers(self):
        registry = TeamTargets()
        frames = {
            'a': frame('a', [track(3, .1)], active=3),
            'b': frame('b', [track(7, .2, remote=True), track(6, 2.1, remote=True)], active=7),
        }
        first = registry.update(frames, 2)
        number = first['marks'][0]['id']
        self.assertEqual(first['active'], {'a': number, 'b': number})
        self.assertEqual(first['marks'][0]['status'], 'suspected')
        self.assertEqual(first['marks'][0]['observed_by'], ['a'])
        frames['b']['rescue']['active'] = 6
        self.assertIsNone(registry.update(frames, 2)['active']['b'])
        frames['b'] = frame('b', [track(7, .2, confirmed=True)], time=5)
        confirmed, = registry.update(frames, 5)['marks']
        self.assertEqual(confirmed['id'], number)
        self.assertEqual(confirmed['status'], 'confirmed')
        self.assertEqual(confirmed['confirmed_by'], ['b'])
        self.assertEqual(confirmed['observed_by'], ['a', 'b'])

    def test_review_has_no_confirmers_and_targets_are_not_capped(self):
        tracks = [track(1, 0., reacquiring=True), track(2, 1., seen=1)]
        tracks += [track(n, n*1., seen=30) for n in range(3, 10)]
        marks = TeamTargets().update({'a': frame('a', tracks)}, 30)['marks']
        self.assertEqual(len(marks), 9)
        self.assertEqual(sum(m['status']=='review' for m in marks), 2)
        self.assertEqual(sum(m['status']=='suspected' for m in marks), 7)
        self.assertTrue(all(not m['confirmed_by'] for m in marks))

    def test_intermediate_clue_cannot_chain_distinct_confirmations(self):
        tracks = [track(1, 0., confirmed=True), track(2, 1., confirmed=True), track(3, .5)]
        marks = TeamTargets().update({'a': frame('a', tracks)}, 2)['marks']
        self.assertEqual([(m['x'], m['status']) for m in marks], [(0., 'confirmed'), (1., 'confirmed')])


class TeamServerTest(unittest.TestCase):
    def test_shared_updates_and_local_frame_selection(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for robot in ('a', 'b', 'c'):
                (root/robot).mkdir()

            def publish(name, data):
                path = root/name/'live.json'
                temp = path.with_suffix('.tmp')
                temp.write_text(json.dumps(data))
                temp.replace(path)

            publish('a', frame('a', [track(2, .1)], grid='0330', covered=[1]))
            publish('b', frame('b', [track(4, .2, remote=True)], grid='0121', covered=[2, 3]))
            server = start_server(root, team=True, members=('a', 'b', 'c'))
            try:
                def get(path):
                    with urlopen(f'http://127.0.0.1:{server.server_port}{path}', timeout=2) as response:
                        return json.load(response)

                overview = get('/team-view.json')
                self.assertEqual(overview['frame']['map']['grid'], '0121')
                self.assertFalse(overview['frame']['cooperative'])
                self.assertEqual(overview['frame']['rescue']['searched'], 2)
                self.assertEqual(overview['frame']['rescue']['reachable'], 2)
                for robot in ('a', 'b', 'c'):
                    selected = get('/team-view.json?view='+robot)
                    self.assertEqual(selected['targets'], overview['targets'])
                    if robot == 'c':
                        self.assertIsNone(selected['frame'])
                    else:
                        self.assertEqual(selected['frame']['team']['id'], robot)
                publish('c', frame('c', [track(11, .15, seen=7, confirmed=True)], time=7))
                updated = get('/team-view.json?view=a')
                self.assertGreater(updated['version'], overview['version'])
                confirmed, = updated['targets']['marks']
                self.assertEqual(confirmed['id'], overview['targets']['marks'][0]['id'])
                self.assertEqual(confirmed['confirmed_by'], ['c'])
                self.assertEqual(get('/a/live.json')['rescue']['victims'][0]['id'], 2)
                with self.assertRaises(HTTPError) as error:
                    get('/team-view.json?view=../report.json')
                self.assertEqual(error.exception.code, 404)
            finally:
                server.shutdown()
                server.server_close()
