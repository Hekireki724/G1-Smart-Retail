"""Authenticated TLS signaling broker. Does not carry video or robot commands."""
import asyncio,json,secrets,ssl,time
from pathlib import Path
from aiohttp import web,WSMsgType

class Relay:
    def __init__(self,config):
        self.config=config;self.agent=None;self.pending={};self.status={};self.media_config={};self.updated=0.
    def auth(self,request,role):
        value=request.headers.get('Authorization','')
        if not secrets.compare_digest(value,'Bearer '+self.config[role+'_token']):raise web.HTTPUnauthorized()
    async def agent_ws(self,request):
        self.auth(request,'agent')
        if self.agent is not None and not self.agent.closed:raise web.HTTPConflict(text='B agent already connected')
        ws=web.WebSocketResponse(heartbeat=15,max_msg_size=120000);await ws.prepare(request);self.agent=ws
        try:
            async for item in ws:
                if item.type!=WSMsgType.TEXT:continue
                msg=json.loads(item.data)
                if msg.get('type')=='status':
                    self.status=msg.get('status',{});self.media_config=msg.get('config',{});self.updated=time.monotonic()
                elif msg.get('type')=='answer':
                    future=self.pending.get(msg.get('id'))
                    if future and not future.done():future.set_result(msg)
        finally:
            if self.agent is ws:self.agent=None
            for f in list(self.pending.values()):
                if not f.done():f.set_exception(ConnectionError('B agent disconnected'))
        return ws
    async def offer(self,request):
        self.auth(request,'client')
        if not self.agent or self.agent.closed:raise web.HTTPServiceUnavailable(text='B agent offline')
        if len(self.pending)>=4:raise web.HTTPTooManyRequests()
        body=await request.json()
        if body.get('type')!='offer' or len(body.get('sdp',''))>100000:raise web.HTTPBadRequest()
        key=secrets.token_hex(16);future=asyncio.get_running_loop().create_future();self.pending[key]=future
        try:
            await self.agent.send_json(dict(type='offer',id=key,body=body))
            response=await asyncio.wait_for(future,25)
            if response.get('error'):raise web.HTTPBadGateway(text='B negotiation failed')
            return web.json_response(response['body'])
        except (TimeoutError,ConnectionError):raise web.HTTPServiceUnavailable(text='B agent unavailable')
        finally:self.pending.pop(key,None)
    async def status_handler(self,request):
        self.auth(request,'client')
        return web.json_response(dict(agent_connected=bool(self.agent and not self.agent.closed),
            status_age=time.monotonic()-self.updated if self.updated else None,**self.status))
    async def config_handler(self,request):
        self.auth(request,'client')
        if not self.media_config or self.agent is None or self.agent.closed or time.monotonic()-self.updated>10:
            raise web.HTTPServiceUnavailable(text='B agent offline')
        return web.json_response(self.media_config)
    def app(self):
        app=web.Application(client_max_size=120000)
        app.router.add_get('/agent',self.agent_ws);app.router.add_post('/offer',self.offer)
        app.router.add_get('/config',self.config_handler);app.router.add_get('/status',self.status_handler)
        return app

if __name__=='__main__':
    root=Path(__file__).resolve().parent;cfg=json.loads((root/'relay.json').read_text())
    ctx=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(root/'relay-cert.pem',root/'relay-key.pem')
    web.run_app(Relay(cfg).app(),host='0.0.0.0',port=29443,ssl_context=ctx,access_log=None)
