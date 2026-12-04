"""A simulator process exit alone must never count as physical acceptance."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from common.wbt import nodes
from ai_model import ModelError
from demo import configure_api
from m24_scenes import scene as fleet_scene
from showcase_scene import scene as research_station
from webots_overlays import configure


class RunnerTest(unittest.TestCase):
    def test_quake_fixture_keeps_its_robot_and_skill_geometry(self):
        rough = fleet_scene('disaster-rough', 42)
        quake = fleet_scene('disaster-quake', 42)
        physical = re.sub(r'DEF SHOWCASE_SENSOR_\d+ ', '', quake)
        original = list(nodes(rough))
        expanded = list(nodes(physical))
        for name in ('SDUOG_A', 'SDUOG_B', 'ROSBOT_C', 'DISASTER_DECK', 'DISASTER_ROOF'):
            self.assertEqual(
                next(body for _, _, _, body in original if body.startswith(f'DEF {name} ')),
                next(body for _, _, _, body in expanded if body.startswith(f'DEF {name} ')),
            )
        for name in ('85 mm ridge eased entry', '85 mm ridge central rib', '85 mm ridge side wall 0'):
            self.assertEqual(
                next(body for _, _, _, body in original if f'name "{name}"' in body),
                next(body for _, _, _, body in expanded if f'name "{name}"' in body),
            )
        north_rail = next(body for _, _, _, body in expanded if 'name "85 mm ridge side wall 1"' in body)
        self.assertIn('translation 0.795 1.085 0.4', north_rail)
        self.assertIn('size 0.79 0.08 0.8', north_rail)
        self.assertIn('name "ridge north taper"', physical)
        self.assertEqual(sum(kind == 'Victim' for kind, _, _, _ in expanded), 6)
        self.assertIn('name "ridge room marker" translation 2.71 0.77 0.85', physical)
        self.assertIn('DEF SHOWCASE_DECOR EarthquakeStationDecor', quake)

    def test_showcase_decoration_leaves_the_physical_fixture_intact(self):
        def physical_nodes(world):
            for kind, _, _, body in nodes(world):
                if kind == 'Viewpoint' or body.startswith('DEF SHOWCASE_DECOR ') or 'controller "showcase_view"' in body:
                    continue
                yield re.sub(r'DEF SHOWCASE_SENSOR_\d+ ', '', body)

        for seed in (42, 43):
            with self.subTest(seed=seed):
                classic = research_station(seed, classic_look=True)
                decorated = research_station(seed)
                self.assertNotIn('SHOWCASE_DECOR', classic)
                self.assertEqual(decorated.count('DEF SHOWCASE_SENSOR_'), 9)
                self.assertEqual(list(physical_nodes(decorated)), list(physical_nodes(classic)))

    def test_overlay_activation_preserves_layout_and_hides_unused_display(self):
        with tempfile.TemporaryDirectory() as folder:
            world=Path(folder)/'demo.wbt'
            project=world.with_name('.demo.wbproj')
            project.write_text('Webots Project File version R2025a\n'
                               'windowLayout: preserved\n'
                               'renderingDevicePerspectives: SDUog:display;1;1;0;0\n'
                               'renderingDevicePerspectives: SDUog:navigation display;1;0.54;0.1;0.2\n')
            configure(world,('SDUog',))
            self.assertIn('SDUog:display;0;',project.read_text())
            self.assertIn('SDUog:navigation display;0;0.54;0.1;0.2',project.read_text())
            configure(world,('SDUog',),navigation=True,open_navigation=True)
            self.assertIn('SDUog:navigation display;1;0.54;0.1;0.2',project.read_text())
            self.assertIn('windowLayout: preserved',project.read_text())

    def test_camera_layout_independent_of_navigation(self):
        robots=('sduog-a','sduog-b','rosbot-c')
        with tempfile.TemporaryDirectory() as folder:
            world=Path(folder)/'test.wbt'
            for mode, visible in (('primary', robots[:1]), ('all', robots), ('off', ())):
                with self.subTest(mode=mode):
                    project=configure(world,robots,navigation=True,camera=True,camera_mode=mode)
                    content=project.read_text()
                    self.assertIn('sduog-a:navigation display;1;',content)
                    for robot in robots:
                        self.assertIn(f'{robot}:search camera;{int(robot in visible)};',content)

    def test_demo_defaults_to_deepseek_before_prompting_for_key(self):
        with patch.dict(os.environ,{},clear=True), patch('demo.sys.stdin.isatty',return_value=True), \
                patch('demo.getpass',return_value='  fixture-key\n'):
            base,model,key,_,extras,_=configure_api(None)
        self.assertEqual((base,model,key),('https://api.deepseek.com','deepseek-flash','fixture-key'))
        self.assertEqual(extras['thinking'],{'type':'disabled'})

    def test_demo_selects_custom_api_profile_and_cli_model(self):
        with tempfile.TemporaryDirectory() as folder:
            profile=Path(folder)/'profile.json'
            profile.write_text('{"base_url":"http://localhost:8180/v1","model":"file-model",'
                               '"api_key_env":"CUSTOM_TEST_KEY"}')
            with patch.dict(os.environ,{'CUSTOM_TEST_KEY':'fixture-key','QUADRUPED_AI_MODEL':'env-model'},clear=True):
                base,model,key,_,extras,_=configure_api(profile,model='cli-model')
                self.assertNotIn('CUSTOM_TEST_KEY',os.environ)
        self.assertEqual((base,model,key),('http://localhost:8180/v1','cli-model','fixture-key'))
        self.assertEqual(extras,{})

    def test_demo_reports_missing_model_before_prompt_without_echoing_config(self):
        env={'QUADRUPED_AI_BASE_URL':'https://fixture.invalid/v1','DEEPSEEK_API_KEY':'fixture-secret'}
        with patch.dict(os.environ,env,clear=True), patch('demo.getpass') as prompt:
            with self.assertRaises(ModelError) as result:
                configure_api(None)
            self.assertIn('QUADRUPED_AI_MODEL',result.exception.detail)
            self.assertNotIn('fixture-secret',result.exception.detail)
            prompt.assert_not_called()

    def run_fake(self, body):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            simulator = base / 'webots'
            simulator.write_text('#!' + sys.executable + '\n' + body)
            simulator.chmod(0o755)
            env = os.environ.copy()
            env['WEBOTS_HOME'] = folder
            result = subprocess.run([sys.executable, str(ROOT / 'scripts/run.py'),
                                     '--mode', 'validate', '--results', str(base / 'results')],
                                    env=env, text=True, capture_output=True, timeout=10)
            return result

    def test_success_exit_without_report_is_failure(self):
        result = self.run_fake('raise SystemExit(0)\n')
        self.assertEqual(result.returncode, 1)
        self.assertIn('no physical acceptance report', result.stderr)

    def test_failed_process_cannot_pass_with_report(self):
        result = self.run_fake('import os, pathlib\n'
                              'p=pathlib.Path(os.environ["QUADRUPED_RESULTS"])/"report.json"\n'
                              'p.write_text(\'{"passed":true}\')\n'
                              'raise SystemExit(1)\n')
        self.assertEqual(result.returncode, 1)
        self.assertIn('FAIL:', result.stdout)


if __name__ == '__main__':
    unittest.main()
