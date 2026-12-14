"""Prefer authenticated independent TLS signaling; preserve SSH as fallback."""
from pathlib import Path
import json,ssl,urllib.request
ROOT=Path(__file__).resolve().parents[1]
def signaling(endpoint,body=None,observer_base=None):
    if endpoint not in ('offer','status','config'):raise ValueError('unknown media endpoint')
    path=ROOT/'runtime/media/relay-client.json'
    raw=json.dumps(body).encode() if body is not None else None
    if path.exists():
        cfg=json.loads(path.read_text())
        if cfg.get('enabled'):
            try:
                ctx=ssl.create_default_context(cafile=str(path.parent/cfg['ca_file']))
                req=urllib.request.Request(cfg['url']+'/'+endpoint,data=raw,
                    headers={'Content-Type':'application/json','Authorization':'Bearer '+cfg['token']})
                opener=urllib.request.build_opener(urllib.request.ProxyHandler({}),urllib.request.HTTPSHandler(context=ctx))
                with opener.open(req,timeout=28 if body else 4) as response:
                    return json.load(response)
            except Exception:
                if not cfg.get('ssh_fallback',True):raise
    if observer_base is None:raise RuntimeError('no signaling route available')
    req=urllib.request.Request(observer_base+'/rtc/'+endpoint,data=raw,headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=28 if body else 8) as response:return json.load(response)
