"""B observer WebRTC: newest-frame video and lossy latest-state camera control."""
from pathlib import Path
import sys,os
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'runtime/media/python'))
import asyncio,json,time,threading,math
from collections import deque
from fractions import Fraction
import numpy as np
from codex_g1.camera_profiles import media_profile
from camera_pose_queue import normalize_pose as valid_pose
from aiohttp import web
from aiortc import RTCPeerConnection,RTCSessionDescription,RTCConfiguration,RTCIceServer,VideoStreamTrack
from av import VideoFrame
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
import urllib.request

class FrameHub:
    def __init__(self):
        self.lock=threading.Lock();self.raw=None;self.seq=0;self.stamp=0.;self.times=deque(maxlen=180)
    def on_image(self,msg):
        stamp=msg.header.stamp
        sim_ns=stamp.sec*1_000_000_000+stamp.nsec
        with self.lock:
            if getattr(self,'sim_ns',None)==sim_ns:return
            self.sim_ns=sim_ns;self.raw=msg;self.seq+=1
            self.stamp=time.monotonic();self.times.append(self.stamp)
    def clear(self):
        with self.lock:
            self.raw=None;self.stamp=0.;self.times.clear();self.sim_ns=None
    def latest(self):
        with self.lock:return self.raw,self.seq,self.stamp
    def status(self):
        with self.lock:
            times=list(self.times)
            return dict(source_fps=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0.,
                age_s=time.monotonic()-self.stamp if self.stamp else None,sequence=self.seq)

class LatestVideo(VideoStreamTrack):
    def __init__(self,hub):
        super().__init__();self.hub=hub;self.last=-1;self.started=time.monotonic();self.last_sent=0.
    async def recv(self):
        while True:
            raw,seq,stamp=self.hub.latest()
            if raw is not None and seq!=self.last and time.monotonic()-stamp<2.:
                break
            await asyncio.sleep(.008)
        await asyncio.sleep(max(0.,1/24-(time.monotonic()-self.last_sent)))
        raw,seq,stamp=self.hub.latest();self.last=seq;self.last_sent=time.monotonic()
        channels=raw.step//raw.width
        data=np.frombuffer(raw.data,np.uint8).reshape(raw.height,raw.step)
        pixels=data[:,:raw.width*channels].reshape(raw.height,raw.width,channels)
        frame=VideoFrame.from_ndarray(pixels,format='rgba' if channels==4 else 'rgb24')
        frame.pts=int((self.last_sent-self.started)*90000);frame.time_base=Fraction(1,90000)
        return frame

class CameraMailbox:
    """Only the newest complete view is executed; duplicate packets can be acknowledged."""
    def __init__(self):self.pending=None
    def accept(self,channel,seq,view):
        seq=int(seq)
        if seq<0 or seq>2**53:raise ValueError('invalid sequence')
        pose=valid_pose(view)
        last=getattr(channel,'g1_pose_seq',-1)
        if seq<=last:
            if seq==last and getattr(channel,'g1_pose_applied',-1)>=seq and channel.readyState=='open':
                channel.send(json.dumps(dict(type='pose_ack',seq=seq)))
            return False
        channel.g1_pose_seq=seq;self.pending=(channel,seq,pose);return True
    def take(self):
        pending,self.pending=self.pending,None;return pending

class MediaAgent:
    def __init__(self):
        self.hub=FrameHub();self.pcs=set();self.mailbox=CameraMailbox();self.pose_seq=0
        self.last_pose=None;self.pose_applied=0;self.pose_error=''
        self.config=json.loads((ROOT/'config/media_defaults.json').read_text())
        private=ROOT/'runtime/media/ice.json'
        if private.exists():self.config.update(json.loads(private.read_text()))
        _, settings=media_profile()
        from aiortc.codecs import h264,vpx
        for codec in (h264,vpx):
            codec.DEFAULT_BITRATE=settings['rtc_initial_bps']
            codec.MAX_BITRATE=settings['rtc_max_bps']
        self.node=Node();self.subscribed=False
    def update_capture(self):
        if self.pcs and not self.subscribed:
            result=self.node.subscribe(Image,'/g1_observer/image',self.hub.on_image)
            self.subscribed=result is not False
        elif not self.pcs and self.subscribed:
            self.node.unsubscribe('/g1_observer/image')
            self.subscribed=False;self.hub.clear()
    async def source_status(self):
        if self.subscribed:return self.hub.status()
        # Preserve the existing source-health API without a second dormant RGB subscriber.
        try:
            def observe():
                with urllib.request.urlopen('http://127.0.0.1:9281/frames/status',timeout=1.) as response:
                    return json.load(response)['observer']
            return await asyncio.to_thread(observe)
        except (OSError,ValueError,KeyError):
            return self.hub.status()
    async def pose_worker(self):
        while True:
            pending=self.mailbox.take()
            if pending:
                channel,seq,pose=pending
                try:
                    def apply():
                        req=urllib.request.Request('http://127.0.0.1:9281/pose',data=json.dumps(pose).encode(),
                            headers={'Content-Type':'application/json'})
                        with urllib.request.urlopen(req,timeout=3) as response:return json.load(response)
                    result=await asyncio.to_thread(apply)
                    receipt=result['seq']
                    def read_status():
                        with urllib.request.urlopen('http://127.0.0.1:9281/pose/status',timeout=2) as response:
                            return json.load(response)
                    while self.mailbox.pending is None and channel.readyState=='open':
                        state=await asyncio.to_thread(read_status)
                        if state['requested_seq']!=receipt:
                            channel.send(json.dumps(dict(type='pose_superseded',seq=seq)))
                            break
                        if state['failed_seq']==receipt:raise RuntimeError(state['error'])
                        if state['applied_seq']==receipt:
                            self.pose_applied=seq;channel.g1_pose_applied=seq;self.last_pose=pose;self.pose_error=''
                            channel.send(json.dumps(dict(type='pose_ack',seq=seq)))
                            break
                        await asyncio.sleep(.15)
                except Exception as exc:
                    self.pose_error=str(exc)
                    if channel.readyState=='open':
                        channel.send(json.dumps(dict(type='pose_failed',seq=seq,error=self.pose_error)))
            await asyncio.sleep(.025)
    async def telemetry(self,pc,channel):
        try:
            while pc.connectionState not in ('closed','failed'):
                if channel.readyState=='open':
                    channel.send(json.dumps(dict(type='status',**self.hub.status(),
                        pose_applied=self.pose_applied,pose_error=self.pose_error)))
                await asyncio.sleep(1.)
        except (asyncio.CancelledError,Exception):pass
    async def offer(self,request):
        return web.json_response(await self.build_offer(await request.json()))
    async def build_offer(self,body):
        if len(self.pcs)>=4:raise web.HTTPTooManyRequests(text='observer viewer limit reached')
        if body.get('type')!='offer' or len(body.get('sdp',''))>100000:raise web.HTTPBadRequest()
        ice=[RTCIceServer(**s) for s in self.config['iceServers']]
        pc=RTCPeerConnection(RTCConfiguration(iceServers=ice));self.pcs.add(pc);self.update_capture()
        @pc.on('connectionstatechange')
        async def changed():
            if pc.connectionState in ('failed','closed'):
                self.pcs.discard(pc);self.update_capture();await pc.close()
        @pc.on('datachannel')
        def datachannel(channel):
            if channel.label!='camera':return
            asyncio.create_task(self.telemetry(pc,channel))
            @channel.on('message')
            def message(raw):
                try:
                    if not isinstance(raw,str) or len(raw)>2048:return
                    data=json.loads(raw)
                    if data.get('type')=='pose':
                        self.mailbox.accept(channel,data['seq'],data['view'])
                    elif data.get('type')=='ping':
                        channel.send(json.dumps(dict(type='pong',sent=data['sent'])))
                except (ValueError,KeyError,TypeError):pass
        try:
            await pc.setRemoteDescription(RTCSessionDescription(sdp=body['sdp'],type='offer'))
            pc.addTrack(LatestVideo(self.hub))
            await pc.setLocalDescription(await pc.createAnswer())
            return dict(sdp=pc.localDescription.sdp,type=pc.localDescription.type)
        except Exception:
            self.pcs.discard(pc);self.update_capture();await pc.close();raise
    async def status(self,request):
        return web.json_response(dict(**await self.source_status(),viewers=len(self.pcs),
            states=[pc.connectionState for pc in self.pcs],last_pose=self.last_pose,
            pose_applied=self.pose_applied,pose_error=self.pose_error))
    async def config_handler(self,request):
        return web.json_response({'iceServers':self.config['iceServers']})
    async def relay_loop(self):
        import ssl,aiohttp
        path=ROOT/'runtime/media/relay-agent.json'
        while True:
            try:
                if not path.exists():await asyncio.sleep(5);continue
                cfg=json.loads(path.read_text())
                ctx=ssl.create_default_context(cafile=str(path.parent/cfg['ca_file']))
                async with aiohttp.ClientSession(headers={'Authorization':'Bearer '+cfg['token']},
                        timeout=aiohttp.ClientTimeout(total=None,sock_connect=5)) as session:
                    async with session.ws_connect(cfg['url']+'/agent',ssl=ctx,heartbeat=15,receive_timeout=45) as ws:
                        async def heartbeat():
                            while not ws.closed:
                                await ws.send_json(dict(type='status',status=await self.source_status(),config={'iceServers':self.config['iceServers']}))
                                await asyncio.sleep(2)
                        beat=asyncio.create_task(heartbeat())
                        tasks=set()
                        async def answer(msg):
                            try:result=await self.build_offer(msg['body']);await ws.send_json(dict(type='answer',id=msg['id'],body=result))
                            except Exception as exc:await ws.send_json(dict(type='answer',id=msg['id'],error=str(exc)))
                        try:
                            async for msg in ws:
                                if msg.type==aiohttp.WSMsgType.TEXT:
                                    data=json.loads(msg.data)
                                    if data.get('type')=='offer':
                                        task=asyncio.create_task(answer(data));tasks.add(task);task.add_done_callback(tasks.discard)
                        finally:
                            beat.cancel()
                            for task in tasks:task.cancel()
            except asyncio.CancelledError:raise
            except Exception:pass
            await asyncio.sleep(3)
    async def startup(self,app):
        self.worker=asyncio.create_task(self.pose_worker());self.relay=asyncio.create_task(self.relay_loop())
    async def cleanup(self,app):
        self.worker.cancel();self.relay.cancel()
        await asyncio.gather(*(pc.close() for pc in list(self.pcs)))
    def app(self):
        app=web.Application(client_max_size=120000)
        app.router.add_post('/rtc/offer',self.offer);app.router.add_get('/rtc/status',self.status)
        app.router.add_get('/rtc/config',self.config_handler)
        app.on_startup.append(self.startup);app.on_cleanup.append(self.cleanup);return app

if __name__=='__main__':
    if os.environ.get('GZ_PARTITION')!='g1_course_acceptance_216':raise RuntimeError('B partition required')
    from single_instance import acquire
    acquire('media')
    web.run_app(MediaAgent().app(),host='127.0.0.1',port=9283,access_log=None)
