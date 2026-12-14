/* Real-time observer video; media and latest camera state use WebRTC directly. */
(()=>{
'use strict';
let pc=null,dc=null,connecting=false,retry=null,seq=0,latestPose=null,pending=false,lastSend=0;
let lastAck=0,lastReceived=0,lastFrame=0,lastStats=null,source={},closed=false,poseError='';
const label=()=>document.querySelector('#os');
const video=()=>document.querySelector('#overhead');
function say(text){const el=label();if(el)el.textContent=text;}
function setPose(view){latestPose=JSON.parse(JSON.stringify(view));seq++;pending=true;poseError='';}
window.g1Media={setPose,get status(){return {state:pc?.connectionState,channel:dc?.readyState,lastAck,seq,source};},
 reconnect(){restart();}};
function restart(){
 if(closed)return;
 if(retry)return;
 if(pc){const old=pc;pc=null;dc=null;old.close();}
 say('画面连接中断，正在自动重连…');
 retry=setTimeout(()=>{retry=null;connect();},1800);
}
async function connect(){
 if(connecting||closed)return;connecting=true;
 let current;
 try{
  say('正在建立视频直连…');
  const response=await fetch('/media/config',{signal:AbortSignal.timeout(12000)});
  if(!response.ok)throw Error('视频服务尚未就绪');
  const config=await response.json();
  current=new RTCPeerConnection(config);pc=current;
  const channel=current.createDataChannel('camera',{ordered:false,maxRetransmits:0});dc=channel;
  channel.onopen=()=>{lastReceived=performance.now();if(latestPose)pending=true;};
  channel.onmessage=e=>{
   try{let msg=JSON.parse(e.data);lastReceived=performance.now();
    if(msg.type==='pose_ack'){lastAck=Math.max(lastAck,msg.seq);if(lastAck>=seq)pending=false;}
    if(msg.seq===seq && (msg.type==='pose_failed'||msg.type==='pose_superseded')){
      pending=false;if(msg.type==='pose_failed')poseError='视角未更新 · '+msg.error;
    }
    if(msg.type==='status')source=msg;
   }catch{}
  };
  current.ontrack=e=>{
   const im=video();im.srcObject=e.streams[0]||new MediaStream([e.track]);im.play().catch(()=>{});
   const tick=()=>{lastFrame=performance.now();if(pc===current&&!closed)im.requestVideoFrameCallback(tick);};
   im.requestVideoFrameCallback(tick);
  };
  current.onconnectionstatechange=()=>{
   if(pc!==current)return;
   if(current.connectionState==='failed'||current.connectionState==='closed')restart();
   else if(current.connectionState==='disconnected')setTimeout(()=>{if(pc===current&&current.connectionState==='disconnected')restart();},4000);
  };
  current.addTransceiver('video',{direction:'recvonly'});
  await current.setLocalDescription(await current.createOffer());
  await new Promise(resolve=>{
   if(current.iceGatheringState==='complete')return resolve();
   const ready=()=>{if(current.iceGatheringState==='complete'){current.removeEventListener('icegatheringstatechange',ready);resolve();}};
   current.addEventListener('icegatheringstatechange',ready);setTimeout(()=>{current.removeEventListener('icegatheringstatechange',ready);resolve();},7000);
  });
  const answer=await fetch('/media/offer',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify(current.localDescription),signal:AbortSignal.timeout(25000)});
  if(!answer.ok)throw Error('视频协商失败');
  await current.setRemoteDescription(await answer.json());
  setTimeout(()=>{if(pc===current&&current.connectionState!=='connected')restart();},20000);
 }catch(e){say(e.message+'，正在重试…');restart();}
 finally{connecting=false;}
}
setInterval(()=>{
 if(dc?.readyState!=='open'||!pending||dc.bufferedAmount>4096)return;
 const now=performance.now();
 if(now-lastSend<(lastAck>=seq?1000:80))return;
 try{dc.send(JSON.stringify({type:'pose',seq,view:latestPose}));lastSend=now;}catch{restart();}
},40);
setInterval(async()=>{
 const current=pc;
 if(current?.connectionState!=='connected')return;
 try{
  let inbound=null,pair=null,relay=false;
  const stats=await current.getStats();
  stats.forEach(s=>{if(s.type==='inbound-rtp'&&s.kind==='video')inbound=s;
   if(s.type==='candidate-pair'&&s.state==='succeeded'&&s.nominated)pair=s;});
  if(pair)relay=[stats.get(pair.localCandidateId),stats.get(pair.remoteCandidateId)].some(s=>s?.candidateType==='relay');
  const now=performance.now();let fps=inbound?.framesPerSecond;
  if(fps==null&&inbound&&lastStats)fps=(inbound.framesDecoded-lastStats.frames)/(inbound.timestamp-lastStats.time)*1000;
  if(inbound)lastStats={frames:inbound.framesDecoded,time:inbound.timestamp};
  const rtt=pair?.currentRoundTripTime;
  if(poseError)say(poseError);
  else if(lastFrame&&now-lastFrame>2500)say('视频已连接，等待仿真新画面…');
  else say('WebRTC '+(relay?'中继':'直连')+' · '+(fps??0).toFixed(1)+' 帧/秒'+(rtt!=null?' · 往返 '+Math.round(rtt*1000)+' ms':''));
  if(dc?.readyState==='open')dc.send(JSON.stringify({type:'ping',sent:Date.now()}));
 }catch{}
},1000);
window.addEventListener('pagehide',()=>{closed=true;if(retry)clearTimeout(retry);pc?.close();});
if(document.readyState==='loading')document.addEventListener('DOMContentLoaded',connect);else connect();
})();
