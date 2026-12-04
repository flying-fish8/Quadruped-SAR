import json,sys,tempfile,threading,urllib.request,urllib.error,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from live_navigation import start_server
class LiveServerTest(unittest.TestCase):
 def setUp(self):
  self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name);self.server=start_server(self.root)
  self.base='http://127.0.0.1:'+str(self.server.server_port)
 def tearDown(self):
  self.server.shutdown();self.server.server_close();self.temp.cleanup()
 def get(self,path):return urllib.request.urlopen(self.base+path,timeout=2).read()
 def test_initialization_and_live_replacement(self):
  with self.assertRaises(urllib.error.HTTPError) as error:self.get('/live.json')
  self.assertEqual(error.exception.code,404)
  first={'schema':1,'frame':1,'state':'tracking'};(self.root/'live.json').write_text(json.dumps(first))
  self.assertEqual(json.loads(self.get('/live.json')),first)
  (self.root/'next.json').write_text(json.dumps(dict(first,frame=2)));(self.root/'next.json').replace(self.root/'live.json')
  self.assertEqual(json.loads(self.get('/live.json'))['frame'],2)
 def test_bootstrap_escaping_and_no_arbitrary_files(self):
  (self.root/'live.json').write_text(json.dumps({'state':'</script><script>bad()</script>'}))
  html=self.get('/').decode();self.assertIn('window.NAV_INITIAL',html);self.assertNotIn('<script>bad()',html)
  for path in ['/navigation.js','/navigation.css']:self.assertTrue(len(self.get(path))>100)
  for path in ['/../README.md','/controller.csv','/command']:
   with self.assertRaises(urllib.error.HTTPError):self.get(path)
  with self.assertRaises(urllib.error.HTTPError) as error:urllib.request.urlopen(urllib.request.Request(self.base+'/command',data=b'stop'))
  self.assertEqual(error.exception.code,501)
 def test_score_only_run_provides_context_without_robot_frames(self):
  context={'title':'Motion </script><script>bad()</script>','kind':'physical','telemetry':False}
  (self.root/'run.json').write_text(json.dumps({'acceptance':context}))
  (self.root/'report.json').write_text(json.dumps({'passed':True,'simulation_time_s':28.}))
  server=start_server(self.root)
  try:
   base=f'http://127.0.0.1:{server.server_port}'
   with urllib.request.urlopen(base,timeout=2) as response:html=response.read().decode()
   self.assertIn('window.NAV_ACCEPTANCE',html)
   self.assertNotIn('<script>bad()',html)
   with urllib.request.urlopen(base+'/report.json',timeout=2) as response:
    self.assertTrue(json.load(response)['passed'])
  finally:
   server.shutdown();server.server_close()
