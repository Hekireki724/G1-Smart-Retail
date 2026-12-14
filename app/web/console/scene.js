/* Share the existing Gazebo observer, head camera and district across layouts. */
(() => {
  'use strict';
  const ui = window.consoleUI;
  const {get, notify} = ui;
  const image = get('overhead');
  const npc = get('npc-mode');
  const portals = get('portals');
  const feedback = get('scene-action');
  const flags = document.body.dataset;
  const lifetime = new AbortController();
  flags.sceneOnline = flags.robotOnline = 'false';
  ui.mission = null;

  // Reading the district default never moves the shared observer. Only an
  // explicit camera gesture or a selected follow mode enters the pose queue.
  let home = {az:-Math.PI / 2, el:1.08, radius:25, target:[0, 0, 0]};
  let view = null, robot = null, follow = null, sample = null, drag = null;
  let dirty = false, resetRemaining = 0, nextPoseAt = 0;
  const markCamera = ui.segment('cams', null, choose);
  const trackingButtons = ui.all('#cams [data-key="hands"], #cams [data-key="robot"], #arm-view');
  for (const button of trackingButtons) button.disabled = true;
  // Adopt the real pose for the first drag if the observer has already applied
  // a view. Never replace a gesture while waiting for this read-only snapshot.
  fetch('/pose/status', {cache:'no-store',signal:AbortSignal.timeout(4000)})
    .then(r=>r.ok ? r.json() : null).then(state=>{
      const pose = state?.ready ? state.applied_pose : state?.initial_pose;
      if (view || !Array.isArray(pose?.target) || pose.target.length !== 3 ||
          ![pose.az,pose.el,pose.radius,...pose.target].every(Number.isFinite)) return;
      view = pose;
    }).catch(()=>{ /* A new observer may have no applied pose yet. */ });
  function track() {
    const {position:[x, y, z], yaw} = robot;
    if (sample && Math.hypot(x - sample[0], y - sample[1]) < .07 && Math.abs(yaw - sample[2]) < .12) return;
    sample = [x, y, yaw];
    view = follow === 'hands'
      ? {az:yaw - .9, el:.98, radius:2, target:[x + .20 * Math.cos(yaw), y + .20 * Math.sin(yaw), z + .24]}
      : {az:-Math.PI / 2, el:.65, radius:4.5, target:[x, y, .9]};
    dirty = true;
  }
  function choose(key) {
    release();
    follow = key === 'robot' || key === 'hands' ? key : null;
    sample = null;
    resetRemaining = nextPoseAt = 0;
    markCamera(key);
    if (follow) track();
    else {
      view = structuredClone(home);
      if (key === 'top') view.el = 1.56;
      dirty = true;
    }
  }
  function reset() {
    choose('overview');
    resetRemaining = 3;
    notify('正在恢复默认视角…');
  }
  get('recenter').onclick = reset;
  get('arm-view').onclick = () => choose('hands');
  const poseTimer = setInterval(() => {
    if (!dirty || performance.now() < nextPoseAt || !window.g1Media) return;
    window.g1Media.setPose(view);
    dirty = false;
    // Preserve the observer's three explicit Home requests, spaced by 500 ms.
    if (resetRemaining && --resetRemaining) {
      nextPoseAt = performance.now() + 500;
      dirty = true;
    }
  }, 80);
  function manual() {
    view ||= structuredClone(home);
    follow = null;
    resetRemaining = nextPoseAt = 0;
    markCamera(null);
    dirty = true;
  }
  function move(dx, dy, pan) {
    manual();
    if (!pan) {
      view.az -= dx * .006;
      view.el = Math.max(.15, Math.min(1.56, view.el + dy * .006));
    } else {
      const s = view.radius * .0018;
      view.target[0] += s * (dx * Math.sin(view.az) - dy * Math.cos(view.az));
      view.target[1] += s * (-dx * Math.cos(view.az) - dy * Math.sin(view.az));
    }
  }
  function zoom(factor) {
    manual();
    view.radius = Math.max(2, Math.min(35, view.radius * factor));
  }
  get('zoom-in').onclick = () => zoom(.9);
  get('zoom-out').onclick = () => zoom(1.1);
  image.tabIndex = 0;
  image.setAttribute('aria-label', 'Gazebo 场景，方向键旋转，Shift 加方向键平移，加减号缩放');
  image.oncontextmenu = e => e.preventDefault();
  image.onpointerdown = e => {
    if (drag || ![0, 2].includes(e.button)) return;
    e.preventDefault();
    image.focus({preventScroll:true});
    drag = {id:e.pointerId, x:e.clientX, y:e.clientY, pan:e.button === 2 || e.shiftKey};
    image.setPointerCapture(e.pointerId);
    image.style.cursor = 'grabbing';
  };
  image.onpointermove = e => {
    if (!drag || e.pointerId !== drag.id) return;
    move(e.clientX - drag.x, e.clientY - drag.y, drag.pan);
    drag.x = e.clientX;
    drag.y = e.clientY;
  };
  function release(e) {
    if (e && e.pointerId !== drag?.id) return;
    drag = null;
    image.style.cursor = '';
  }
  image.onpointerup = image.onpointercancel = image.onlostpointercapture = release;
  image.addEventListener('wheel', e => {
    if (e.ctrlKey || e.metaKey) return;
    e.preventDefault();
    zoom(Math.exp(e.deltaY * .001));
  }, {passive:false});
  document.addEventListener('keydown', e => {
    if (e.defaultPrevented || e.isComposing || e.ctrlKey || e.metaKey || e.altKey ||
        e.target.isContentEditable || e.target.matches('input, textarea, select') ||
        document.querySelector('dialog[open]:not(#district), .float.expanded, .layerMenu:not([hidden])')) return;
    if (e.code === 'KeyE' && !e.repeat && !e.shiftKey && !locked()) {
      const portal = district.portals.find(p => p.available);
      if (portal) { e.preventDefault(); interact(portal); }
    }
    if (get('district').open) return;
    if (e.key === 'Home') {
      e.preventDefault();
      if (!e.repeat) reset();
    } else if (e.target === image) {
      const v = {ArrowUp:[0, 10], ArrowDown:[0, -10], ArrowLeft:[10, 0], ArrowRight:[-10, 0]}[e.key];
      if (v) move(...v, e.shiftKey);
      else if (['+', '=', '-'].includes(e.key)) zoom(e.key === '-' ? 1.1 : .9);
      else return;
      e.preventDefault();
    }
  });

  // Observe decoded frames, never create a second media client. A repeated
  // sequence (or 304) is not a fresh frame, even when the HTTP link is healthy.
  function watch(media, label, alert) {
    let last, sequence;
    const video = media instanceof HTMLVideoElement;
    if (video) {
      const resolution = document.createElement('em');
      label.before(resolution);
      media.addEventListener('resize', () => {
        resolution.textContent = media.videoWidth ? media.videoWidth + '×' + media.videoHeight : '';
      });
    }
    function update() {
      const seq = video ? media.getVideoPlaybackQuality().totalVideoFrames : media.dataset.frameSequence;
      if (seq !== sequence && seq) {
        sequence = seq;
        last = performance.now();
      }
      const failed = /重连|重试/.test(label.textContent);
      const stale = failed || last === undefined || performance.now() - last > 5000;
      const message = last === undefined ? (failed ? '画面不可用，正在重连…' : '等待相机画面…')
        : failed ? '画面已过期，正在重连…' : '画面已过期，等待新帧…';
      if (stale && alert.textContent !== message) alert.textContent = message;
      if (alert.hidden === stale) alert.hidden = !stale;
      if (media.dataset.stale !== String(stale)) media.dataset.stale = String(stale);
    }
    const observer = new MutationObserver(update);
    observer.observe(label, {childList:true});
    const timer = setInterval(update, 500);
    update();
    lifetime.signal.addEventListener('abort', () => { observer.disconnect(); clearInterval(timer); });
  }
  watch(image, get('os'), get('scene-status'));
  watch(get('cam'), get('cs'), get('head-status'));

  let district = null, posting = false, revision = 0, waiting = false;
  const stages = {planning:'规划路线', walking_to_portal:'走向入口或电梯', switching_scene:'切换场景',
    walking_to_destination:'前往目的地', arrived:'已到达', lease_expired:'连接中断，正在停车'};
  function locked() {
    return !district || posting || waiting || district.transitioning || flags.courseBusy === 'true' ||
      ui.mission?.status === 'running' || ui.mission?.stage === 'scene_fault';
  }
  function controls() {
    npc.disabled = locked();
    for (const button of portals.children) {
      const portal = district?.portals.find(p => p.portal_id === button.dataset.portal);
      button.disabled = locked() || !portal?.available;
    }
  }
  document.addEventListener('coursechange', controls);
  async function command(path, body, name) {
    if (locked()) return;
    posting = true;
    controls();
    feedback.textContent = '正在' + name + '…';
    try {
      const response = await fetch(path, {method:'POST', headers:{'Content-Type':'application/json'},
        body:JSON.stringify(body), signal:AbortSignal.timeout(95000)});
      const result = await response.json();
      if (!response.ok || result.error) throw Error(result.error || '交互失败');
      feedback.textContent = result.scene_name ? '已切换至' + result.scene_name : '已收到场景操作回执';
    } catch (error) {
      npc.checked = Boolean(district?.npcs_enabled);
      feedback.textContent = error.name === 'Error' ? error.message : '未收到操作回执，请核对场景状态';
      notify(feedback.textContent);
    } finally {
      // A GET started before the receipt must not re-enable the previous portal.
      revision++;
      posting = false;
      waiting = true;
      controls();
    }
  }
  function interact(portal) {
    if (portal?.available) command('/district/interact', {portal_id:portal.portal_id}, portal.name);
  }
  npc.onchange = () => command('/district/npcs', {enabled:npc.checked}, '更新场景');
  function renderDistrict(state) {
    if (!state?.scene_id || !state.scene_name || !Number.isFinite(state.speed_limit) ||
        !Array.isArray(state.npcs) || !Array.isArray(state.portals) ||
        typeof state.npcs_enabled !== 'boolean') state = null;
    const previous = ui.mission;
    district = state;
    waiting = false;
    flags.sceneOnline = String(Boolean(state));
    ui.mission = state?.mission || null;
    const floor = {store_f1:'1F', store_f2:'2F', outdoor:'室外'}[state?.scene_id];
    for (const tag of ui.all('[data-floor]')) tag.textContent = floor || '—';
    get('scene-title').textContent = state?.scene_name.split(' · ')[0] || '场景离线';
    window.consoleMap.updateScene(state);
    if (!state) {
      portals.replaceChildren();
      get('scene-detail').textContent = '场景连接中断，正在重试…';
      feedback.textContent = '';
      get('npc-count').textContent = '—';
      npc.indeterminate = true;
      controls();
      return;
    }
    if (state.camera && !state.transitioning) home = state.camera;
    const cars = state.npcs.filter(p => p.kind === 'vehicle').length;
    const counts = (state.npcs.length - cars) + ' 人' + (cars ? ' · ' + cars + ' 车' : '');
    get('npc-count').textContent = counts;
    get('npc-label').textContent = state.scene_id === 'outdoor' ? '行人与车辆' : '行人模拟';
    npc.indeterminate = false;
    if (!posting) npc.checked = state.npcs_enabled;
    get('scene-detail').textContent = state.scene_name + ' · 速度上限 ' + state.speed_limit.toFixed(1) +
      ' m/s · ' + counts + (state.transitioning ? ' · 正在切换…' : '');
    if (state.portals.some((p, i) => p.portal_id !== portals.children[i]?.dataset.portal) ||
        portals.childElementCount !== state.portals.length) {
      portals.replaceChildren(...state.portals.map(p => {
        const b = document.createElement('button');
        b.className = 'rowChoice';
        b.dataset.portal = p.portal_id;
        b.onclick = () => interact(district.portals.find(item => item.portal_id === b.dataset.portal));
        return b;
      }));
    }
    state.portals.forEach((p, i) => {
      portals.children[i].textContent = p.name + (p.available ? '（E）' : ' · ' + (p.distance_m ?? '—') + ' m');
    });
    controls();
    const mission = ui.mission;
    if (posting || !mission) return;
    if (mission.stage === 'scene_fault') {
      feedback.textContent = mission.detail || '场景切换失败，运动已锁定';
    } else if (mission.status === 'running') {
      feedback.textContent = [stages[mission.stage] || mission.stage, mission.detail || mission.destination?.name]
        .filter(Boolean).join(' · ');
    } else if (mission.id !== previous?.id || mission.status !== previous?.status) {
      feedback.textContent = mission.status === 'success' ? '已到达 · ' + (mission.destination?.name || state.scene_name) :
        mission.status === 'cancelled' ? '任务已停止' : mission.error || '';
    }
  }
  function renderRobot(state) {
    if (!Array.isArray(state?.position) || state.position.length < 3 || !state.position.every(Number.isFinite) ||
        !Number.isFinite(state.yaw) || !Array.isArray(state.linear_velocity) || state.linear_velocity.length < 2 ||
        !state.linear_velocity.every(Number.isFinite)) state = null;
    flags.robotOnline = String(Boolean(state));
    get('pos').textContent = state ? state.position.slice(0, 2).map(v => v.toFixed(2)).join(', ') + ' m' : '—';
    get('vel').textContent = state ? Math.hypot(...state.linear_velocity.slice(0, 2)).toFixed(2) + ' m/s' : '—';
    for (const button of trackingButtons) button.disabled = !state;
    if (state?.locomotion_fault && !robot?.locomotion_fault) notify('运动控制器报告异常，请检查机器人状态');
    // On reconnect, rebase tracking without issuing a pose for missed motion.
    if (follow && !robot && state) sample = [state.position[0], state.position[1], state.yaw];
    robot = state;
    if (follow && robot) track();
  }
  async function poll(path, render, delay) {
    if (lifetime.signal.aborted) return;
    const version = revision;
    let data = null;
    try {
      const response = await fetch(path, {cache:'no-store',
        signal:AbortSignal.any([lifetime.signal, AbortSignal.timeout(5500)])});
      if (response.ok) data = await response.json();
    } catch { /* Mark only the affected telemetry source unavailable. */ }
    if (lifetime.signal.aborted) return;
    if (render === renderDistrict && version !== revision) return poll(path, render, delay);
    render(data?.error || data?.available === false ? null : data);
    setTimeout(() => poll(path, render, delay), delay);
  }
  poll('/api/oracle/robot_state', renderRobot, 1000);
  poll('/api/district/state', renderDistrict, 1200);
  window.addEventListener('pagehide', () => {
    lifetime.abort();
    clearInterval(poseTimer);
  });
})();
