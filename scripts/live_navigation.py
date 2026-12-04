"""Loopback navigation dashboard with an optional operator command desk."""
import json,threading
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs

from team_view import TeamDashboard

ASSETS=Path(__file__).resolve().parents[1]/'plugins/robot_windows/navigation'

TEAM_IDS = ('sduog-a', 'sduog-b')


def start_server(results,port=0,*,team=False,members=None,ai=None,scenario=None):
 results=Path(results)
 detected=tuple(p.parent.name for p in sorted(results.glob('*/live.json')))
 members=tuple(members or detected or TEAM_IDS)
 team=team or len(detected)>1
 dashboard=TeamDashboard(results,members) if team else None
 try:
  metadata=json.loads((results/'run.json').read_text())
  acceptance=metadata.get('acceptance') if isinstance(metadata,dict) else None
 except (OSError,ValueError):acceptance=None
 class Handler(BaseHTTPRequestHandler):
  def log_message(self,*args):pass
  def json_response(self,value,status=200):
   body=json.dumps(value,ensure_ascii=False).encode()
   self.send_response(status)
   self.send_header('Content-Type','application/json; charset=utf-8')
   self.send_header('Content-Length',str(len(body)))
   self.send_header('Cache-Control','no-store')
   self.end_headers()
   self.wfile.write(body)
  def ai_host(self):
   return self.headers.get('Host') == f'127.0.0.1:{self.server.server_port}'
  def do_POST(self):
   if not ai:
    self.send_error(501);return
   if self.path not in ('/ai/chat','/ai/reset','/ai/confirm','/ai/cancel','/ai/label'):
    self.send_error(404);return
   import secrets
   from ai_command import Rejected
   from ai_model import ModelError
   origin='http://'+f'127.0.0.1:{self.server.server_port}'
   if (not self.ai_host() or self.headers.get('Origin',origin)!=origin or
       not secrets.compare_digest(self.headers.get('X-SAR-Session','').encode(),ai.token.encode())):
    self.json_response({'error':'invalid_session'},403);return
   if self.headers.get_content_type()!='application/json':
    self.json_response({'error':'expected_json'},415);return
   try:
    length=int(self.headers.get('Content-Length','0'))
    if not 0<length<=8192:
     self.json_response({'error':'invalid_request_size'},413);return
    self.connection.settimeout(5)
    data=json.loads(self.rfile.read(length))
    if not isinstance(data,dict):raise Rejected('invalid_request')
    if self.path=='/ai/chat' and set(data)=={'message'}:
     result=ai.chat(data['message'])
    elif self.path=='/ai/reset' and not data:
     result=ai.reset_chat()
    else:
     with ai.lock:
      if self.path=='/ai/label':
       result=ai.label(data)
      elif set(data)=={'id'} and isinstance(data['id'],str):
       result=ai.confirm(data['id']) if self.path=='/ai/confirm' else ai.cancel(data['id'])
      else:raise Rejected('invalid_request')
   except ModelError as error:
    self.json_response({'error':str(error),'upstream_status':error.status,'request_id':error.request_id},502);return
   except Rejected as error:
    self.json_response({'error':str(error)},422);return
   except (ValueError, TimeoutError):
    self.json_response({'error':'invalid_json'},400);return
   except OSError:
    self.json_response({'error':'command_service_io_error'},503);return
   self.json_response(result)
  def do_GET(self):
   path=self.path.split('?',1)[0]
   if ai and path in ('/ai/state','/ai/session'):
    if not self.ai_host():
     self.json_response({'error':'invalid_host'},403);return
    with ai.lock:
     if path=='/ai/session':
      from ai_model import model_identity
      result={'token':ai.token,'backend':ai.backend,'model':model_identity(ai.backend)}
     else:
      result=ai.state()
      result['tasks']=[ai.status(task) for task in list(ai.proposals.values())[-30:]]
    self.json_response(result);return
   if path in ('/','/navigation.html'):
    data=(ASSETS/'navigation.html').read_text()
    try:initial=json.loads((results/'live.json').read_text())
    except (OSError,ValueError):initial=None
    if team:
     setup='window.NAV_TEAM=true;window.NAV_MEMBERS='+json.dumps(members).replace('<','\\u003c')+';'
     if scenario:setup+='window.NAV_SCENE='+json.dumps(scenario).replace('<','\\u003c')+';'
     data=data.replace('<script src="navigation.js">','<script>'+setup+'</script><script src="navigation.js">')
    if initial is not None:data=data.replace('<script src="navigation.js">','<script>window.NAV_INITIAL='+json.dumps(initial).replace('<','\\u003c')+';</script><script src="navigation.js">')
    if isinstance(acceptance,dict):
     data=data.replace('<script src="navigation.js">','<script>window.NAV_ACCEPTANCE='+json.dumps(acceptance).replace('<','\\u003c')+';</script><script src="navigation.js">')
    if ai:data=data.replace('</body>','<script src="ai.js"></script></body>')
    body=data.encode();mime='text/html; charset=utf-8'
   elif path in ('/navigation.js','/navigation.css') or (ai and path=='/ai.js'):
    body=(ASSETS/path[1:]).read_bytes();mime='text/javascript' if path.endswith('.js') else 'text/css'
   elif dashboard and path=='/team-view.json':
    selected=parse_qs(self.path.partition('?')[2]).get('view',['team'])[0]
    if selected!='team' and selected not in members:
     self.send_error(404);return
    self.json_response(dashboard.read(selected));return
   elif path in ('/live.json','/report.json'):
    try:body=(results/path[1:]).read_bytes()
    except OSError:self.send_error(404);return
    mime='application/json'
   elif team and path in tuple(f'/{name}/live.json' for name in members):
    try:body=(results/path[1:]).read_bytes()
    except OSError:self.send_error(404);return
    mime='application/json'
   else:self.send_error(404);return
   self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(body)
 server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
 thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
 return server

if __name__=='__main__':
 import argparse,webbrowser
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('results',type=Path)
 parser.add_argument('--port',type=int,default=8765)
 parser.add_argument('--open',action='store_true')
 args=parser.parse_args()
 try:metadata=json.loads((args.results/'run.json').read_text())
 except (OSError,ValueError):metadata={}
 if not isinstance(metadata,dict):metadata={}
 has_frames=(args.results/'live.json').is_file() or any(args.results.glob('*/live.json'))
 if not has_frames and not (metadata.get('acceptance') and (args.results/'report.json').is_file()):
  parser.error('The directory has no navigation data or completed acceptance report')
 server=start_server(args.results,args.port,scenario=metadata.get('fleet'))
 url='http://127.0.0.1:'+str(server.server_port)+'/'
 print(url,flush=True)
 if args.open:webbrowser.open(url)
 try:threading.Event().wait()
 except KeyboardInterrupt:server.shutdown();server.server_close()
