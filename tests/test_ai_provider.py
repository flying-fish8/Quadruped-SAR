from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from test_ai_command import frame
from ai_command import CommandDesk
from ai_model import ModelError

FAKE_KEY='provider-fixture-only-key'
REASON='private vendor reasoning token'


def completion(text=None, *, reason=None, arguments=None):
    msg={'content':text}
    if reason is not None:
        msg['reasoning_content']=reason
    if arguments is not None:
        msg['tool_calls']=[{'id':'call-fixture','type':'function','function':{
            'name':'propose_task','arguments':json.dumps(arguments)}}]
    return 200,{'choices':[{'message':msg}]}


@contextmanager
def provider(reply, **overrides):
    incoming=[]
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def do_POST(self):
            body=json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            incoming.append(body)
            code,result=reply(len(incoming),body)
            payload=json.dumps(result).encode()
            self.send_response(code)
            self.send_header('Content-Length',str(len(payload)))
            self.send_header('Retry-After','0')
            self.end_headers()
            try:
                self.wfile.write(payload)
            except OSError:
                pass  # The timed-out client has already disconnected.

    with ThreadingHTTPServer(('127.0.0.1',0),Handler) as server:
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        env={'QUADRUPED_AI_BASE_URL':f'http://127.0.0.1:{server.server_port}/v1',
             'QUADRUPED_AI_MODEL':'local-chat-protocol','QUADRUPED_AI_API_KEY':FAKE_KEY,
             'QUADRUPED_AI_PROVIDER':'generic',**overrides}
        try:
            with patch.dict(os.environ,env,clear=True):
                yield incoming
        finally:
            server.shutdown()
            thread.join()


class VendorProtocolTest(unittest.TestCase):
    def setUp(self):
        folder=tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root=Path(folder.name)
        self.desk=CommandDesk(self.root,('solo',),'api')
        self.addCleanup(self.desk.close)
        (self.root/'live.json').write_text(json.dumps(frame(.65)))

    def test_deepseek_tool_and_final_reasoning_survive_next_turn_and_reset(self):
        def respond(step, body):
            if step==1:
                return completion(reason=REASON,arguments={'action':'navigate','point':[1.55,1.05]})
            if step==2:
                self.assertEqual(body['messages'][-2]['reasoning_content'],REASON)
                self.assertEqual(body['messages'][-1]['tool_call_id'],'call-fixture')
                return completion('**等待确认**',reason=REASON+' final')
            if step==3:
                assistants=[entry for entry in body['messages'] if entry['role']=='assistant']
                self.assertEqual([entry['reasoning_content'] for entry in assistants],[REASON,REASON+' final'])
            return completion('任务尚未确认。',reason='another private token')
        options={'QUADRUPED_AI_PROVIDER':'deepseek',
                 'QUADRUPED_AI_EXTRA_BODY':'{"thinking":{"type":"enabled"},"reasoning_effort":"low"}'}
        with provider(respond,**options) as incoming:
            first=self.desk.chat('前往目标')
            self.assertEqual(first['kind'],'suggestion')
            self.assertEqual(first['model'],'local-chat-protocol')
            self.assertNotIn(REASON,json.dumps(first))
            self.assertFalse(list(self.desk.bridge.glob('*/request')))
            self.desk.confirm(first['proposals'][0]['id'])
            with self.assertRaises(ValueError):
                self.desk.confirm(first['proposals'][0]['id'])
            self.desk.chat('后续状态')
            self.desk.reset_chat()
            self.desk.chat('重新查询')
            self.assertEqual([m['role'] for m in incoming[-1]['messages']],['system','user'])
            self.assertEqual(incoming[0]['thinking']['type'],'enabled')
            self.assertEqual(len((self.desk.bridge/'dispatch.jsonl').read_text().splitlines()),1)
        diagnostics=(self.desk.bridge/'model-events.jsonl').read_text()
        self.assertNotIn(REASON,diagnostics)
        self.assertNotIn(FAKE_KEY,diagnostics)

    def test_default_non_thinking_only_on_deepseek(self):
        for profile,expected in [('generic',None),('deepseek',{'type':'disabled'})]:
            with self.subTest(profile=profile):
                with provider(lambda *_:completion('在线'),QUADRUPED_AI_PROVIDER=profile) as requests:
                    self.desk.chat('状态')
                    self.assertEqual(requests[0].get('thinking'),expected)

    def test_status_classification_bounded_retry_and_no_diagnostics_leak(self):
        for status,code,expected,attempts in [
            (402,'','model_insufficient_balance',1),
            (429,'insufficient_quota','model_insufficient_balance',1),
            (429,'','model_rate_limited',3),
            (401,'','model_authentication',1),
            (422,'','model_request_format',1),
            (400,'reasoning_content','model_reasoning_history',1),
            (503,'','model_server_error',3),
            (504,'','model_timeout',3),
        ]:
            with self.subTest(status=status,code=code):
                error={'error':{'code':code,'message':code+' '+FAKE_KEY}}
                with provider(lambda *_:(status,error)) as requests:
                    with self.assertRaisesRegex(ModelError,expected) as result:
                        self.desk.chat('status')
                    self.assertEqual(result.exception.status,status)
                    self.assertEqual(len(requests),attempts)
        logs=[json.loads(line) for line in (self.desk.bridge/'model-events.jsonl').read_text().splitlines()]
        self.assertNotIn(FAKE_KEY,json.dumps(logs))
        self.assertEqual(sum(row.get('retry',False) for row in logs),6)
        self.assertFalse(self.desk.proposals)
        self.assertFalse(list(self.desk.bridge.glob('*/request')))

    def test_retry_after_tool_does_not_duplicate_proposal(self):
        def respond(step, _):
            if step==1:
                return completion(arguments={'action':'navigate','point':[1.55,1.05]})
            if step==2:
                return 503,{}
            return completion('可人工确认。')
        with provider(respond) as requests:
            result=self.desk.chat('前往目标')
        self.assertEqual(requests[1],requests[2])
        self.assertEqual(len(result['proposals']),1)
        self.assertEqual(len(self.desk.proposals),1)
        self.assertFalse(list(self.desk.bridge.glob('*/request')))

    def test_real_local_read_timeout_is_classified(self):
        def slow(*_):
            time.sleep(1.15)
            return completion('late')
        with provider(slow,QUADRUPED_AI_TIMEOUT='1') as requests:
            with self.assertRaisesRegex(ModelError,'model_timeout'):
                self.desk.chat('状态')
            self.assertEqual(len(requests),3)
        self.assertFalse(self.desk.proposals)
