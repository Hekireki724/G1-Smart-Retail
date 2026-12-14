/* A textual companion to the already annotated JPEG, never a second set of boxes.
 * Both the image and its report are delivered in one HTTP response. No extra requests.
 */
(() => {
  'use strict';
  const panel = document.getElementById('miniEye');
  const camera = document.getElementById('cam');
  if (!panel || !camera) return;
  const top = panel.querySelector('.floatTop');
  const badge = document.createElement('span');
  badge.className = 'vision-badge';
  top.insertBefore(badge, top.lastElementChild);
  const strip = document.createElement('div');
  strip.className = 'vision-strip';
  strip.setAttribute('role', 'group');
  strip.setAttribute('aria-label', '同帧目标识别');
  strip.tabIndex = 0;
  panel.append(strip);
  const messages = {
    waiting: ['等待', '等待头机图像'],
    offline: ['断流', '相机输入中断，等待新帧'],
    service: ['异常', '相机服务异常，正在重新连接'],
    error: ['异常', '识别服务异常，本帧没有可靠结果'],
    missing: ['—', '本帧无结构化识别数据，请查看图像内的标注'],
    stale: ['过期', '已停止显示过期结果，等待新帧'],
    mismatch: ['失配', '结果与当前画面不一致，已忽略'],
  };
  let expiry;
  function state(key) {
    clearTimeout(expiry);
    const [short, detail] = messages[key];
    panel.dataset.vision = key;
    badge.textContent = short;
    badge.title = strip.textContent = detail;
  }
  function part(text, kind) {
    const tag = document.createElement('span');
    tag.className = kind;
    tag.textContent = text;
    return tag;
  }
  function frame(header, {age = 0, replay = false} = {}) {
    clearTimeout(expiry);
    if (!header) return state('missing');
    if (!replay && (!Number.isFinite(age) || age < 0 || age >= 5000)) return state('stale');
    try {
      const info = JSON.parse(header);
      const sequence = camera.dataset.frameSequence;
      if (!sequence || info.frame !== sequence) return state('mismatch');
      if (info.error) return state('error');
      const [w, h] = info.size;
      // Economy JPEG heights can be rounded by one pixel.
      if (!(w > 0 && h > 0 && camera.naturalWidth > 0) ||
          Math.abs(camera.naturalWidth * h / w - camera.naturalHeight) > 1) return state('mismatch');
      const entries = [];
      for (const item of info.products) {
        const score = Number.isFinite(item.quality) ? 'Q ' + item.quality.toFixed(2) : 'Q —';
        const xyz = item.center_camera_m;
        const distance = Array.isArray(xyz) && xyz.length === 3 && xyz.every(Number.isFinite)
          ? ' · ' + Math.hypot(...xyz).toFixed(2) + ' m' : '';
        entries.push({x:item.bbox[0], label:(item.name || '商品') + '  ' + score + distance, kind:'product'});
      }
      for (const item of info.people) {
        entries.push({x:item.bbox[0], label:'行人  置信度 ' +
          (Number.isFinite(item.confidence) ? item.confidence.toFixed(2) : '—'), kind:'person'});
      }
      if (!Number.isInteger(info.total) || info.total < entries.length || (info.total && !entries.length))
        return state('error');
      entries.sort((a,b) => a.x - b.x);
      panel.dataset.vision = info.total ? 'found' : 'empty';
      badge.textContent = info.total ? '识别 ' + info.total : '无目标';
      const timestamp = camera.dataset.simTime;
      const stamp = timestamp && Number.isFinite(+timestamp)
        ? '仿真 ' + (+timestamp).toFixed(3) + ' s' : '帧 ' + sequence;
      const meta = (replay ? '回放 · ' : '') + stamp;
      const tags = entries.map(item => part(item.label, item.kind));
      if (!tags.length) tags.push(part('未检出商品或行人', 'empty'));
      if (info.total > entries.length) tags.push(part('其余目标见图像', 'extra'));
      badge.title = [meta,...tags.map(t=>t.textContent)].join(' / ');
      strip.replaceChildren(part(meta, 'vision-time'), ...tags);
      if (!replay) expiry = setTimeout(() => state('stale'), 5000 - age);
    } catch {
      state('error');
    }
  }
  function keepPanel(event) { event.stopPropagation(); }
  strip.addEventListener('click', keepPanel);
  window.g1HeadVision = {frame, state};
  state('waiting');
  window.addEventListener('pagehide', () => {
    clearTimeout(expiry);
    strip.removeEventListener('click', keepPanel);
    delete window.g1HeadVision;
  }, {once:true});
})();
