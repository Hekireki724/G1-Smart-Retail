const chatStyle=document.createElement('style');
chatStyle.textContent=`main{grid-template-columns:minmax(0,1fr) 420px;align-items:start}#cam{max-height:240px}.chat-panel{display:flex;flex-direction:column}#chat-feed{height:380px;overflow:auto;padding:0 16px 14px;scroll-behavior:smooth}.msg{white-space:pre-wrap;overflow-wrap:anywhere;margin:10px 0;padding:10px 12px;border-radius:9px;line-height:1.65}.msg.user{background:#214a61;margin-left:32px}.msg.assistant{background:#1d3040;margin-right:12px}.msg.system{color:#e2ba83;font-size:12px;background:#302c24}.msg.tool{color:#8db5c5;font-size:12px;padding:5px 10px;border-left:2px solid #35576b;border-radius:0}.who{display:block;font-size:11px;opacity:.6;margin-bottom:3px}#chat-form{padding:0 16px 14px}#chat-input{width:100%;resize:vertical;min-height:78px;background:#0e1925;color:#edf4fa;border:1px solid #466176;border-radius:8px;padding:10px;font:14px system-ui}.chat-actions{display:flex;justify-content:space-between;align-items:center;margin-top:9px}.chat-actions small{font-size:11px}#chat-send{background:#26705d}#chat-stop{background:#843c46}#chat-status{color:#7cd1b6;font-size:12px}.chat-note{padding:0 16px 12px;color:#8daabb;font-size:11px}.map-toggle{padding:12px 16px;cursor:pointer}#mini-map{width:100%;max-height:280px;object-fit:contain;background:#0b1018}@media(max-width:1000px){main{grid-template-columns:1fr}#chat-feed{height:330px}}`;
chatStyle.textContent += "\n.voice-input{margin-top:10px;padding:10px;background:#102332;border:1px solid #345267;border-radius:8px}.voice-controls{display:flex;align-items:center;gap:10px}.voice-controls button{display:inline-flex;align-items:center;gap:6px;flex-shrink:0;margin:0}.voice-controls button[aria-pressed=true]{background:#803b4b;border-color:#d77889}.voice-controls button:disabled{cursor:default;opacity:.65}#voice-status{font-size:12px;color:#9ed6c6;line-height:1.55}#voice-status.voice-error{color:#f2bc86}#voice-preview{margin-top:8px;color:#c4d8e5;font-size:13px;overflow-wrap:anywhere}.voice-help{display:block;margin-top:7px;font-size:11px;color:#8daabb}#chat-send:disabled{opacity:.55;cursor:default}\n";
chatStyle.textContent += '.voice-controls{flex-wrap:wrap}.voice-meter{height:3px;background:#243b50;margin-top:9px;overflow:hidden;border-radius:2px}#voice-level{display:block;width:0;height:100%;background:#7cd1b6;transition:width .1s}';
document.head.append(chatStyle);
document.querySelector('aside').insertAdjacentHTML('afterbegin',`<section class="panel chat-panel"><div class="bar"><strong>与 Astra 对话</strong><span id="chat-status">连接中…</span></div><div id="chat-feed" role="log" aria-live="polite"></div><form id="chat-form"><textarea id="chat-input" aria-label="导航指令" placeholder="例如：用地图算法导航去收银台前。"></textarea><div class="chat-actions"><small>Enter 发送 · Shift+Enter 换行</small><span><button id="chat-stop" type="button">停止</button><button id="chat-send">发送</button></span></div></form><div class="chat-note">执行中发送新消息会先暂停当前任务，再按你的新指令继续。可用地图算法导航去收银台、货架分区或商品位置，也可按指定坐标保存新地点。</div></section><section class="panel"><details id="map-details"><summary class="map-toggle">实时二维地图 · 命名停靠点</summary><img id="mini-map" alt="展开后加载实时地图"><div style="padding:8px 16px;font-size:12px;color:#b7cadd">地图算法导航 · 紫色数字对应下表<br>坐标系：Gazebo 世界坐标，单位：米。坐标位于通道内。<table id="location-table" style="width:100%;margin-top:10px;border-spacing:0 8px"><thead><tr><th>编号</th><th>位置</th><th>X</th><th>Y</th></tr></thead><tbody></tbody></table></div></details></section>`);
let activeJob=false,lastMessage=0,polling=false;
const feed=document.querySelector('#chat-feed'),input=document.querySelector('#chat-input');
const voiceInput=createVoiceInputWidget(input,document.querySelector('#chat-form'),document.querySelector('#chat-send'));
const phaseNames={idle:'等待指令',thinking:'Astra 正在思考',tool:'正在使用工具',connecting:'连接 / 切换任务中',stopping:'正在停车',error:'需要处理'};
const toolNames={observe:'查看相机',get_live_map:'查看实时地图',search_products:'查询商品',get_product_location:'查询商品位置',navigate_to_product:'地图算法导航',search_locations:'查询位置',get_location:'读取位置坐标',set_map_location:'保存地图位置',navigate_to_location:'地图算法导航',navigation_status:'检查导航进度',get_robot_state:'查看机器人状态',stop:'停车',step:'移动 / 转向'};
async function chatRequest(path,body,signal){const r=await fetch(path,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal});const d=await r.json();if(!r.ok)throw Error(d.error||'请求失败');return d}
function appendMessage(m){const nearBottom=feed.scrollHeight-feed.scrollTop-feed.clientHeight<100;const bubble=document.createElement('div');bubble.className='msg '+m.role;const who=document.createElement('span');who.className='who';who.textContent=({user:'你',assistant:'Astra',system:'系统',tool:'工具'})[m.role]||m.role;bubble.append(who);let text=m.text;if(m.role==='tool'&&m.tool){text=(toolNames[m.tool]||m.tool)+(m.status?' · '+(['navigate_to_product','navigate_to_location','step'].includes(m.tool)&&m.status==='completed'?'已提交':({completed:'完成',failed:'失败'}[m.status]||m.status)):m.result?' · '+(m.result.kind==='actions'&&m.result.status==='completed'?'整组动作完成':m.result.status==='success'?'已到达，误差 '+(m.result.distance_to_goal_m*100).toFixed(2)+' 厘米':(m.result.error||m.result.status)):'…');if(m.arguments?.query)text+=' '+m.arguments.query}bubble.append(document.createTextNode(text));feed.append(bubble);if(nearBottom||m.role==='user')feed.scrollTop=feed.scrollHeight}
async function pollChat(){if(polling)return;polling=true;try{const d=await chatRequest('/chat/state');activeJob=d.navigation.status==='running';document.querySelector('#chat-status').textContent=phaseNames[d.phase]||d.phase;for(const m of d.messages){if(m.id>lastMessage){appendMessage(m);lastMessage=m.id}}if(!d.messages.length&&!feed.children.length){const hint=document.createElement('p');hint.id='welcome';hint.className='hint';hint.textContent='可以告诉我去哪，也可以询问当前位置、查看地图，或随时修改任务。';feed.append(hint)}if(d.messages.length)document.querySelector('#welcome')?.remove()}catch(e){document.querySelector('#chat-status').textContent='连接中，将自动重试'}finally{polling=false;setTimeout(pollChat,700)}}
document.querySelector('#chat-form').onsubmit=async e=>{e.preventDefault();const text=input.value.trim();if(!text)return;const button=document.querySelector('#chat-send');button.disabled=true;try{await chatRequest('/chat/message',{text});input.value='';input.focus()}catch(e){appendMessage({role:'system',text:e.message})}finally{button.disabled=false}};
input.addEventListener('keydown',e=>{if(e.key==='Enter'&&!e.shiftKey&&!e.isComposing){e.preventDefault();document.querySelector('#chat-form').requestSubmit()}});
document.querySelector('#chat-stop').onclick=async()=>{voiceInput.cancel();try{await chatRequest('/chat/stop',{})}catch(e){appendMessage({role:'system',text:'停止请求失败：'+e.message})}};
async function mapFrames(){if(document.querySelector('#map-details').open){try{const r=await fetch('/chat/map.png');if(!r.ok)throw Error();const im=document.querySelector('#mini-map'),old=im.src;im.src=URL.createObjectURL(await r.blob());if(old.startsWith('blob:'))URL.revokeObjectURL(old)}catch(e){}}setTimeout(mapFrames,1500)}
pollChat();mapFrames();

async function loadLocations(){
  if(document.querySelector('#map-details').open){
    try{
      const data=await chatRequest('/api/oracle/locations');
      const body=document.querySelector('#location-table tbody');body.replaceChildren();
      data.locations.forEach((loc,index)=>{
        const row=document.createElement('tr');
        [index+1,loc.name,...loc.position.map(v=>v.toFixed(2))].forEach(value=>{
          const cell=document.createElement('td');cell.textContent=value;row.append(cell);
        });body.append(row);
      });
    }catch(e){document.querySelector('#location-table tbody').textContent='位置列表连接失败，正在重试';}
  }
}
document.querySelector('#map-details').addEventListener('toggle',loadLocations);
setInterval(loadLocations,5000);


function createVoiceInputWidget(input, form) {
  const SILENCE_MS = 1300;
  const row = document.createElement('div');
  row.className = 'voice-input';
  row.innerHTML = '<div class="voice-controls"><button type="button" id="voice-toggle" aria-pressed="false" aria-describedby="voice-status"><svg aria-hidden="true" width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8"><rect x="9" y="2" width="6" height="13" rx="3"/><path d="M5 10v2a7 7 0 0 0 14 0v-2M12 19v3M8 22h8"/></svg><span>开启语音模式</span></button><button type="button" id="voice-send" disabled>发送语音</button><span id="voice-status" role="status" aria-live="polite">已关闭</span></div><div class="voice-meter" aria-hidden="true"><span id="voice-level"></span></div><div id="voice-preview" aria-live="off" hidden></div><small class="voice-help">开启后直接说话 · 停顿约 1.3 秒自动发送 · 也可点击“发送语音”结束本句 · 持续聆听<br>中文识别服务可能需要联网</small>';
  form.querySelector('.chat-actions').before(row);
  const button = row.querySelector('#voice-toggle'), label = button.querySelector('span');
  const status = row.querySelector('#voice-status'), preview = row.querySelector('#voice-preview');
  const level = row.querySelector('#voice-level');
  const sendButton = row.querySelector('#voice-send');
  const Recognition = window.SpeechRecognition || window.webkitSpeechRecognition;
  const Audio = window.AudioContext || window.webkitAudioContext;
  let enabled = false, generation = 0, current = null, stream = null, context = null;
  let source = null, meterTimer = null, restartTimer = null;
  let finalText = '', lastActivity = 0, loudFrames = 0, noiseFloor = 0.002, networkErrors = 0;
  let queue = [], sending = false;

  function announce(text, error = false) {
    status.textContent = text;
    status.classList.toggle('voice-error', error);
  }
  function join(a, b) {
    a = a.trim(); b = b.trim();
    return a + (/[A-Za-z0-9]$/.test(a) && /^[A-Za-z0-9]/.test(b) ? ' ' : '') + b;
  }
  function showPreview() {
    preview.textContent = join(finalText, current?.interim || '');
    preview.hidden = !preview.textContent;
    sendButton.disabled = !enabled || !!current?.ending || !/[\p{L}\p{N}]/u.test(preview.textContent);
  }
  function reportUnsent(text, reason) {
    appendMessage({role:'system', text:reason + (text ? '\n语音内容：' + text : '')});
  }
  function clearUtterance() {
    finalText = '';
    lastActivity = Date.now();
    showPreview();
  }
  function cancel(message = '已关闭 · 未发送的话语已丢弃', error = false) {
    enabled = false;
    generation++;
    queue = [];
    clearInterval(meterTimer);
    clearTimeout(restartTimer);
    const old = current;
    current = null;
    if (old) {
      clearTimeout(old.finishTimer);
      try { old.engine.abort(); } catch (_) {}
    }
    if (source) { try { source.disconnect(); } catch (_) {} source = null; }
    if (stream) { stream.getTracks().forEach(track => track.stop()); stream = null; }
    if (context) { context.close().catch(() => {}); context = null; }
    finalText = '';
    showPreview();
    level.style.width = '0%';
    button.setAttribute('aria-pressed', 'false');
    label.textContent = '开启语音模式';
    announce(message, error);
  }
  async function drain() {
    if (sending || !enabled || !queue.length) return;
    sending = true;
    const item = queue.shift();
    announce('正在提交…可以继续说话');
    try {
      await chatRequest('/chat/message', {text:item.text}, AbortSignal.timeout(10000));
      if (enabled && generation === item.generation) announce('已发送 · 继续聆听中');
    } catch (_) {
      if (generation === item.generation) {
        const waiting = queue.map(value => value.text);
        cancel('提交结果未确认，语音模式已关闭', true);
        reportUnsent([item.text,...waiting].join('\n'),
          '语音提交未确认。请先检查对话记录，避免重复下达；没有自动重试。');
      }
    } finally {
      sending = false;
      if (enabled) void drain();
    }
  }
  function submitUtterance() {
    const text = finalText.trim();
    clearUtterance();
    if (!enabled || !/[\p{L}\p{N}]/u.test(text)) return;
    if (text.length > 4000 || queue.length >= 3) {
      const waiting = queue.map(value => value.text);
      cancel('语音消息积压，已关闭，请稍后再开启', true);
      reportUnsent([...waiting,text].join('\n'), '以下话语尚未提交。');
      return;
    }
    queue.push({text,generation});
    void drain();
  }
  function restart(delay = 120) {
    clearTimeout(restartTimer);
    if (enabled) restartTimer = setTimeout(startRecognizer, delay);
  }
  function closeRecognizer(rec, delay = 120) {
    if (current !== rec) return;
    clearTimeout(rec.finishTimer);
    current = null;
    if (rec.interim.trim()) {
      reportUnsent(join(finalText,rec.interim), '未取得完整转写，本句未提交，请再说一次。');
      clearUtterance();
    } else if (rec.ending && finalText) {
      submitUtterance();
    }
    showPreview();
    restart(delay);
  }
  function finishRecognizer() {
    const rec = current;
    if (!rec || rec.ending) return;
    rec.ending = true;
    announce('正在确认这句话…');
    showPreview();
    rec.finishTimer = setTimeout(() => {
      if (current !== rec) return;
      closeRecognizer(rec);
      try { rec.engine.abort(); } catch (_) {}
    }, 3000);
    try { rec.engine.stop(); }
    catch (_) { closeRecognizer(rec); }
  }
  function startRecognizer() {
    if (!enabled || current) return;
    let engine;
    try { engine = new Recognition(); }
    catch (_) { cancel('浏览器无法启动语音识别，请检查语音服务', true); return; }
    const rec = {engine, committed:new Set(), interim:'', ending:false, finishTimer:null};
    current = rec;
    engine.lang = 'zh-CN';
    engine.continuous = true;
    engine.interimResults = true;
    engine.maxAlternatives = 1;
    engine.onstart = () => {
      if (current === rec && !rec.ending) announce('聆听中 · 说完停顿即可');
    };
    engine.onresult = event => {
      if (current !== rec || !enabled) return;
      let fresh = '', interim = '';
      for (let i = 0; i < event.results.length; i++) {
        const result = event.results[i], text = result[0]?.transcript || '';
        if (result.isFinal) {
          if (!rec.committed.has(i)) {
            rec.committed.add(i);
            fresh = join(fresh,text);
          }
        } else interim = join(interim,text);
      }
      if (fresh || interim !== rec.interim) {
        lastActivity = Date.now();
        networkErrors = 0;
      }
      rec.interim = interim;
      finalText = join(finalText,fresh);
      showPreview();
      if (finalText.length + interim.length > 4000) {
        const text = join(finalText,interim);
        cancel('本句话语过长，语音模式已关闭', true);
        reportUnsent(text,'话语超过 4000 字，本句未提交。');
      }
    };
    engine.onend = () => closeRecognizer(rec);
    engine.onerror = event => {
      if (current !== rec || !enabled) return;
      const errors = {
        'not-allowed':'麦克风权限未开启，请在地址栏允许麦克风',
        'service-not-allowed':'浏览器语音服务不可用，请检查设置或更换浏览器',
        'audio-capture':'无法使用麦克风，请检查设备连接',
        'language-not-supported':'当前语音服务不支持中文'
      };
      if (errors[event.error]) {
        cancel(errors[event.error],true);
        return;
      }
      const text = join(finalText,rec.interim);
      rec.interim = '';
      clearUtterance();
      if (text) reportUnsent(text,'识别中断，本句未提交，请再说一次。');
      if (event.error === 'network' && ++networkErrors > 3) {
        cancel('语音服务连接失败，请检查网络后重新开启',true);
        return;
      }
      closeRecognizer(rec, event.error === 'network' ? 1000 * 2 ** (networkErrors - 1) : 300);
      try { engine.abort(); } catch (_) {}
      if (event.error === 'network') announce('语音服务重连中…',true);
    };
    try { engine.start(); }
    catch (_) { cancel('无法开始语音识别，请检查麦克风或浏览器权限',true); }
  }
  async function enable() {
    if (enabled || !Recognition || !Audio) return;
    enabled = true;
    const token = ++generation;
    button.setAttribute('aria-pressed','true');
    label.textContent = '关闭语音模式';
    announce('正在开启麦克风…');
    networkErrors = 0;
    noiseFloor = 0.002;
    loudFrames = 0;
    let audio;
    try {
      audio = new Audio();
      context = audio;
      // Resume inside the button gesture; permission may resolve much later.
      const resumed = audio.resume().then(() => true, () => false);
      const acquired = await navigator.mediaDevices.getUserMedia({
        audio:{echoCancellation:true,noiseSuppression:true,autoGainControl:true},video:false
      });
      if (!enabled || token !== generation) {
        acquired.getTracks().forEach(track => track.stop());
        await audio.close().catch(() => {});
        return;
      }
      stream = acquired;
      const running = await resumed;
      if (!enabled || token !== generation) return;
      if (!running || audio.state !== 'running') throw new Error('Audio context unavailable');
      const analyser = audio.createAnalyser();
      analyser.fftSize = 1024;
      source = audio.createMediaStreamSource(stream);
      source.connect(analyser);
      const samples = new Float32Array(analyser.fftSize);
      stream.getTracks().forEach(track => track.addEventListener('ended', () => {
        if (enabled && token === generation) cancel('麦克风已断开，语音模式已关闭',true);
      }));
      meterTimer = setInterval(() => {
        if (!enabled || token !== generation || audio.state !== 'running') return;
        analyser.getFloatTimeDomainData(samples);
        const rms = Math.sqrt(samples.reduce((sum,value) => sum + value*value,0)/samples.length);
        level.style.width = Math.min(100,rms*1500) + '%';
        const voiced = rms > Math.max(0.012,noiseFloor*3);
        if (voiced) {
          if (++loudFrames >= 2) lastActivity = Date.now();
        } else {
          loudFrames = 0;
          noiseFloor = noiseFloor*0.98 + Math.min(rms,0.01)*0.02;
        }
        if ((finalText || current?.interim) && Date.now()-lastActivity >= SILENCE_MS) {
          if (current?.ending) return;
          if (current?.interim) finishRecognizer();
          else submitUtterance();
        }
      },50);
      startRecognizer();
    } catch (error) {
      if (enabled && token === generation) cancel(
        error.name === 'NotAllowedError' ? '麦克风权限未开启，请允许后重新开启语音模式'
          : '无法读取麦克风，请检查设备后重试',true);
    }
  }
  sendButton.addEventListener('click', () => {
    if (!enabled || current?.ending) return;
    if (!/[\p{L}\p{N}]/u.test(join(finalText, current?.interim || ''))) return;
    // Stop this recognition session, await its final result, then resume listening.
    if (current) finishRecognizer();
    else submitUtterance();
  });
  button.addEventListener('click', () => enabled ? cancel() : void enable());
  input.addEventListener('keydown', event => {
    if (event.key === 'Escape' && enabled) { event.preventDefault(); cancel(); }
  });
  window.addEventListener('pagehide', () => cancel());
  if (!Recognition || !Audio || !navigator.mediaDevices?.getUserMedia || window.isSecureContext === false) {
    button.disabled = true;
    announce('当前环境不支持语音模式，请使用本机 Chrome / Edge 打开；仍可文字输入',true);
  }
  return {isActive:() => enabled,cancel};
}
