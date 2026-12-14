"""Build or serve a closed, read-only G1 console replay. Python 3.10+, stdlib only."""
import argparse
from base64 import b64encode
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import re

BASE = Path(__file__).resolve().parent
WEB = BASE.parents[1] / 'app/web/console'
DATA = BASE / 'sample'

# Applied only to the exported replay page. Every response lives in memory.
ADAPTER = """
(() => {
  window.voiceInput = {isActive:()=>false};
  const fixture = JSON.parse(new TextDecoder().decode(bytes('STATE_B64')));
  const routes = {
    '/course/state': fixture.state, '/api/district/state':fixture.district,
    '/api/district/locations':fixture.locations, '/api/oracle/robot_state':fixture.robot,
    '/api/oracle/map':fixture.map, '/api/oracle/locations':fixture.local,
    '/pose/status':{ready:false}, '/chat/state':{phase:'idle',messages:[]}
  };
  function bytes(encoded) {return Uint8Array.from(atob(encoded), x=>x.charCodeAt(0))}
  const map = new Blob([bytes('MAP_B64')],{type:'image/png'});
  window.fetch = async (path,opts={}) => {
    if ((opts.method || 'GET').toUpperCase()!=='GET') return new Response('{}',{status:405});
    if (path==='/chat/map.png') return new Response(map);
    if (!Object.hasOwn(routes,path)) return new Response('{}',{status:404});
    return new Response(JSON.stringify(routes[path]),{headers:{'Content-Type':'application/json'}});
  };
  const frozen = '#legs,#npc-mode,[data-stop],#go,#showAction,#chat-form,#chat-stop,'+
    '#cams,#arm-view,#recenter,#zoom-in,#zoom-out,#portals,[data-recovery],#overhead';
  for(const el of document.querySelectorAll(frozen)) {
    el.inert=true;
    el.setAttribute('aria-disabled','true');
  }
  document.addEventListener('click',event=>{
    if (event.target.closest(frozen)) { event.preventDefault(); event.stopImmediatePropagation() }
  },true);
  document.addEventListener('submit',event=>{
    event.preventDefault(); event.stopImmediatePropagation();
  },true);
  document.addEventListener('DOMContentLoaded',async()=>{
    const sample=fixture.detector;
    for(const [id,status,seq] of [['overhead','os','checkout'],['cam','cs',sample.id]]){
      const image=document.getElementById(id);
      if (id==='cam') image.src='data:image/png;base64,HEAD_B64';
      await image.decode();
      image.dataset.frameSequence=seq;
      image.dataset.stale='false';
      document.getElementById(status).textContent=image.naturalWidth+'×'+image.naturalHeight+' · 定格';
      document.getElementById(id==='cam'?'head-status':'scene-status').hidden=true;
      if (id==='cam') {
        image.dataset.simTime=String(sample.stamp_s);
        window.g1HeadVision.frame(sample.header,{replay:true});
      }
    }
  });
})();
"""


def encoded(content):
    return b64encode(content).decode('ascii')


def build():
    data = (DATA/'state.json').read_bytes()
    head = (DATA/'head.png').read_bytes()
    if json.loads(data)['detector']['result_sha256'] != sha256(head).hexdigest():
        raise ValueError('Detection metadata belongs to another frame')
    script = ADAPTER.replace('STATE_B64',encoded(data)).replace('MAP_B64',encoded(
        (DATA/'map.png').read_bytes())).replace('HEAD_B64',encoded(head))
    html = (WEB/'index.html').read_text(encoding='utf-8')
    policy = ("default-src 'none'; img-src data: blob:; script-src 'unsafe-inline'; "
              "style-src 'unsafe-inline'; connect-src 'none'; base-uri 'none'; form-action 'none'")
    html = html.replace('<head>', '<head><meta http-equiv="Content-Security-Policy" content="'+policy+'">')
    html = html.replace('CAMERA_ELEMENT','<img id="overhead" alt="收银单历史画面" src="data:image/jpeg;base64,'+
                        encoded((DATA/'overhead.jpg').read_bytes())+'">').replace('RTC_SCRIPT','')
    html = re.sub(r'<h3>历史验收与回放</h3>.*?ARM_ACCEPTANCE',
                  '<p>历史取货外景、DET-01 单帧识别和固定地图分别采集，任务与位置仅供界面测试。</p>',html,flags=re.S)
    html = html.replace('G1 · 智慧商超','只读回放 · G1 智慧商超').replace('<h1>智慧商超</h1>','<h1>只读回放</h1>')
    html = html.replace('</head>',"""<style>
      [inert][aria-disabled=true]:not(img){opacity:.55;cursor:not-allowed}
      #connection{color:#803910!important}#connection i{background:#d38814!important}
      #chat-form,#portals{pointer-events:none}
    </style></head>""")
    html = html.replace('<div id="chat-feed"', '<p>离线样例，不连接对话或控制服务。</p><div id="chat-feed"')

    def embed(match):
        name = match[1]
        if name == 'camera-http.js':
            return '<script>'+script+'</script>'
        if name in ('verify.js','chat.js'):
            return ''
        source = (WEB/name).read_text(encoding='utf-8')
        if name.endswith('.css'):
            return '<style>'+source+'</style>'
        if name == 'scene.js':
            # Do not run a live-frame watchdog on a deliberately frozen image.
            source = re.sub(r"^  watch\((image|get\('cam'\)).*?;$",'',source,flags=re.M)
        if name == 'tasks.js':
            source = source.replace("get('chat-form').inert = !online || operating;","get('chat-form').inert = true;")
            source = source.replace('Gazebo 已连接','离线 · 只读')
        return '<script>'+source.replace('</script>',r'<\/script>')+'</script>'
    html = re.sub(r'(?:<script src="|<link rel="stylesheet" href=")/(?:console/)?([\w.-]+)"\s*>(?:</script>)?',embed,html)
    if re.search(r'(?:href|src)="/', html):
        raise RuntimeError('Unresolved external asset in console template')
    return html.encode('utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8765)
    parser.add_argument('--build',type=Path,help='Write standalone HTML and exit without listening')
    args = parser.parse_args()
    page = build()
    if args.build:
        args.build.write_bytes(page)
        return

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path not in ('/','/index.html'):
                return self.send_error(404)
            self.send_response(200)
            self.send_header('Content-Type','text/html; charset=utf-8')
            self.send_header('Content-Length',str(len(page)))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(page)

        def do_POST(self):
            self.send_error(405)

    with HTTPServer(('127.0.0.1',args.port),Handler) as server:
        print('只读回放', 'http://127.0.0.1:%d/' % server.server_port, flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
