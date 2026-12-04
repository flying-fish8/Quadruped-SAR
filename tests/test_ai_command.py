import json
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from ai_command import CommandDesk, Rejected
from ai_model import ModelError
from live_navigation import start_server


def frame(x, *, blocked=(), link=True):
    return {'map': {'nx': 20, 'ny': 20, 'xmin': 0, 'ymin': 0, 'resolution': .1, 'grid': '1'*400},
            'pose': [x, 1.05, .32, 0], 'state': 'exploring', 'time': 4,
            'command': [.2, 0, 0], 'inflated': list(blocked),
            'operator': {'link': link, 'paw_enabled': False},
            'rescue': {'active': 0,'searched': 30,'reachable': 400, 'covered': [12],
                       'survey_reason':'frontier', 'victims': []}}


class CommandDeskTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.robots = ('sduog-a','rosbot-c')
        self.desk = CommandDesk(self.root,self.robots,'mock')
        self.addCleanup(self.desk.close)
        for name in self.robots:
            (self.root/name).mkdir()
        self.frame('sduog-a',frame(.55))
        self.frame('rosbot-c',frame(.65))

    def frame(self, name, data):
        (self.root/name/'live.json').write_text(json.dumps(data))

    def test_preview_and_confirm_are_distinct_and_revalidated(self):
        original = self.desk.chat('派机器人前往 (1.55, 1.05)')['proposals'][0]
        self.assertEqual(original['robot'],'rosbot-c')
        self.assertEqual(len(original['candidates']),2)
        request = self.root/'ai'/'rosbot-c'/'request'
        self.assertFalse(request.exists())
        self.frame('rosbot-c',frame(.65,blocked=[y*20+10 for y in range(20)]))
        with self.assertRaisesRegex(Rejected,'no_observed_route'):
            self.desk.confirm(original['id'])
        self.assertFalse(request.exists())
        self.frame('rosbot-c',frame(.65))
        self.assertEqual(self.desk.confirm(original['id'])['state'],'queued')
        self.assertEqual(request.read_text().split()[:6],[original['id'],'navigate','1.55','1.05','1.2','-'])
        with self.assertRaisesRegex(Rejected,'proposal_not_pending'):
            self.desk.confirm(original['id'])
        later = self.desk.chat('让 rosbot-c 恢复自主搜救')['proposals'][0]
        with self.assertRaisesRegex(Rejected,'awaiting_controller_receipt'):
            self.desk.confirm(later['id'])

    def test_unreachable_skills_and_stale_link_are_rejected(self):
        self.frame('rosbot-c',frame(.65,link=False))
        for message, reason in [('让 rosbot-c 前往 (1.5, 1)', 'peer_radio_stale'),
                                ('让 sduog-a 翻滚','skill_not_allowlisted'),
                                ('让 sduog-a 抬腿','skill_unavailable'),
                                ('让 sduog-a 前往 (15, 12)','no_observed_route')]:
            with self.subTest(message=message):
                self.assertEqual(self.desk.chat(message)['validation'],[reason])
        self.assertEqual(list(self.desk.bridge.glob('*/request')),[])

    def test_http_requires_loopback_origin_and_session(self):
        server = start_server(self.root, ai=self.desk)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        address = f'http://127.0.0.1:{server.server_port}'
        request = urllib.request.Request(address+'/ai/chat', b'{"message":"status"}', {
            'Content-Type':'application/json', 'X-SAR-Session':self.desk.token, 'Origin':'https://invalid.example'})
        with self.assertRaises(urllib.error.HTTPError) as response:
            urllib.request.urlopen(request,timeout=2)
        self.assertEqual(response.exception.code,403)
        request.remove_header('Origin')
        with urllib.request.urlopen(request,timeout=2) as response:
            self.assertIn('reply',json.load(response))
        self.assertFalse(list(self.desk.bridge.glob('*/request')))

    def test_compatible_api_tools_and_failed_reply_never_dispatch(self):
        desk = self.desk
        desk.backend = 'api'
        requests = []

        class Endpoint(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_POST(self):
                requests.append((self.path, self.headers['Authorization'],
                                 json.loads(self.rfile.read(int(self.headers['Content-Length'])))))
                output = ({'content':None, 'tool_calls':[{'id':'test', 'type':'function','function':{
                    'name':'propose_task','arguments':'{"action":"navigate","robot":"auto","point":[1.55,1.05]}'}}]}
                          if len(requests) in (1,3) else {'content':'请确认。'} if len(requests)==2 else None)
                body = json.dumps({'choices':[{'message':output}]}).encode()
                self.send_response(200)
                self.send_header('Content-Length',str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        with ThreadingHTTPServer(('127.0.0.1',0),Endpoint) as server:
            thread = threading.Thread(target=server.serve_forever,daemon=True)
            thread.start()
            try:
                with patch.dict(os.environ,{
                    'QUADRUPED_AI_BASE_URL':f'http://127.0.0.1:{server.server_port}/v1',
                    'QUADRUPED_AI_API_KEY':'fake-local-test-key','QUADRUPED_AI_MODEL':'test-model'}):
                    result=desk.chat('前往标注点')
                    self.assertEqual(result['reply'],'请确认。')
                    self.assertEqual(result['proposals'][0]['robot'],'rosbot-c')
                    with self.assertRaisesRegex(ModelError,'model_invalid_response'):
                        desk.chat('前往第二个标注点')
            finally:
                server.shutdown()
                thread.join()
        path, auth, request = requests[0]
        self.assertEqual((path,auth,request['model']),('/v1/chat/completions','Bearer fake-local-test-key','test-model'))
        self.assertEqual(requests[1][2]['messages'][-1]['tool_call_id'],'test')
        self.assertEqual(len(desk.proposals),1)
        self.assertFalse(list(desk.bridge.glob('*/request')))
        with patch.dict(os.environ,{
            'QUADRUPED_AI_BASE_URL':f'http://127.0.0.1:{server.server_port}/v1',
            'QUADRUPED_AI_API_KEY':'fake-local-test-key','QUADRUPED_AI_MODEL':'test-model'}):
            with self.assertRaisesRegex(ModelError,'model_network_error'):
                desk.chat('查看状态')
        self.assertEqual(len(desk.state()['robots']),2)
        self.assertFalse(list(desk.bridge.glob('*/request')))


if __name__ == '__main__':
    unittest.main()
