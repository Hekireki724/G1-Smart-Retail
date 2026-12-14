/* Preserve the course chat protocol and hands-free voice widget. The console owns the map. */
let lastMessage = 0;
const feed=document.querySelector('#chat-feed'),input=document.querySelector('#chat-input');
const voiceInput=createVoiceInputWidget(input,document.querySelector('#chat-form'),document.querySelector('#chat-send'));
const phaseNames={idle:'等待指令',thinking:'Astra 正在思考',tool:'正在使用工具',connecting:'连接 / 切换任务中',stopping:'正在停车',error:'需要处理'};
const toolNames={course_catalog:'查询可取商品',fetch_product:'购物取货与住宅配送',navigate:'地图算法导航',get_scene:'查看场景与电梯',observe:'查看相机',get_live_map:'查看实时地图',search_products:'查询商品',get_product_location:'查询商品位置',navigate_to_product:'地图算法导航',search_locations:'查询位置',get_location:'读取位置坐标',set_map_location:'保存地图位置',navigate_to_location:'地图算法导航',navigation_status:'检查导航进度',get_robot_state:'查看机器人状态',stop:'停车',step:'移动 / 转向'};
async function chatRequest(path,body,signal){const r=await fetch(path,body===undefined?{signal}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal});const d=await r.json();if(!r.ok)throw Error(d.error||'请求失败');return d}
function toolSummary(m) {
  const name = toolNames[m.tool] || m.tool;
  let info = '…';
  if (m.status === 'completed') {
    // The tool transport can complete even when a mission fails or is cancelled.
    if (['navigate','fetch_product'].includes(m.tool)) info = '工具已返回，请核对任务状态';
    else if (['navigate_to_product','navigate_to_location','step'].includes(m.tool)) info = '已提交';
    else info = '完成';
  } else if (m.status) info = m.status === 'failed' ? '调用失败' : m.status;
  else if (m.result) {
    const result = m.result;
    if (result.kind === 'actions' && result.status === 'completed') info = '整组动作完成';
    else if (result.status === 'success' && Number.isFinite(result.distance_to_goal_m)) {
      info = '已到达，误差 '+(result.distance_to_goal_m*100).toFixed(2)+' 厘米';
    } else info = result.error || result.status;
  } else if (m.stage) info = m.text;
  return [name, info, m.arguments?.query].filter(Boolean).join(' · ');
}
function appendMessage(m) {
  const nearBottom = feed.scrollHeight-feed.scrollTop-feed.clientHeight < 100;
  const bubble = document.createElement('div');
  bubble.className = 'msg '+m.role;
  const who = document.createElement('span');
  who.className = 'who';
  who.textContent = ({user:'你',assistant:'Astra',system:'系统',tool:'工具'})[m.role] || m.role;
  bubble.append(who, m.role === 'tool' && m.tool ? toolSummary(m) : m.text);
  feed.append(bubble);
  if (nearBottom || m.role === 'user') feed.scrollTop = feed.scrollHeight;
}
async function pollChat() {
  try {
    const d = await chatRequest('/chat/state', undefined, AbortSignal.timeout(6000));
    document.querySelector('#chat-status').textContent = phaseNames[d.phase] || d.phase;
    for (const m of d.messages) {
      if (m.id <= lastMessage) continue;
      appendMessage(m);
      lastMessage = m.id;
    }
    if (!d.messages.length && !feed.children.length) {
      const hint = document.createElement('p');
      hint.id = 'welcome';
      hint.className = 'hint';
      hint.textContent = '可以告诉我去哪，也可以询问当前位置或查看地图。执行期间发送新消息可能中止当前任务。';
      feed.append(hint);
    }
    if (d.messages.length) document.querySelector('#welcome')?.remove();
  } catch {
    document.querySelector('#chat-status').textContent = '连接中，将自动重试';
  } finally {
    setTimeout(pollChat,700);
  }
}
document.querySelector('#chat-form').onsubmit = async e => {
  e.preventDefault();
  const text = input.value.trim();
  const button = document.querySelector('#chat-send');
  if (!text || button.disabled || button.form.inert) return;
  button.disabled = true;
  try {
    await chatRequest('/chat/message',{text});
    if (input.value.trim() === text) input.value = '';
    if (document.getElementById('chat-drawer').open) input.focus();
  } catch (e) {
    appendMessage({role:'system',text:e.message});
  } finally { button.disabled = false; }
};
input.addEventListener('keydown',e=>{
  if (e.key === 'Enter' && !e.shiftKey && !e.isComposing) {
    e.preventDefault();
    document.querySelector('#chat-form').requestSubmit();
  }
});
document.querySelector('#chat-stop').onclick = async event => {
  const button = event.currentTarget;
  button.disabled = true;
  voiceInput.cancel();
  try { await chatRequest('/chat/stop',{},AbortSignal.timeout(10000)); }
  catch (e) { appendMessage({role:'system',text:'停止请求未确认，'+e.message}); }
  finally { button.disabled = false; }
};
pollChat();
document.getElementById('chat-drawer').addEventListener('close', () => {
  if (voiceInput.isActive()) voiceInput.cancel();
});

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
