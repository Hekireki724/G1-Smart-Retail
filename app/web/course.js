/* One simulator owns the live feed, task queue and arm commands in all tabs. */
(() => {
  Object.assign(toolNames,{course_catalog:'查询可取商品',fetch_product:'购物取货与住宅配送'});
  const sidebar = document.querySelector('aside');
  const district = sidebar.querySelector('.district-panel');
  const wide = window.matchMedia('(min-width: 1100px)');
  function placeDistrict() {
    (wide.matches ? document.querySelector('.views') : sidebar).append(district);
  }
  placeDistrict();
  wide.addEventListener('change',placeDistrict);
  const map = document.querySelector('#map-details');
  document.querySelector('#map-slot').append(map.closest('.panel'));
  map.open = true;
  const stops = map.querySelector('#location-table')?.parentElement;
  if (stops) {
    const locations = document.createElement('details');
    locations.className = 'locations-drawer';
    const toggle = document.createElement('summary');
    toggle.textContent = '查看停靠点坐标';
    stops.before(locations);
    locations.append(toggle, stops);
  }
  let expandedPanel = null;
  function exitExpanded() {
    if (!expandedPanel) return;
    expandedPanel.classList.remove('is-expanded');
    document.body.classList.remove('expanded-view');
    const button = expandedPanel.querySelector('.expand-view');
    button.textContent = button.dataset.label;
    button.setAttribute('aria-pressed','false');
    button.focus({preventScroll:true});
    expandedPanel = null;
  }
  document.addEventListener('keydown', event => {
    if (event.key === 'Escape') exitExpanded();
  });
  function fullscreen(buttonHost, frame, label) {
    if (!buttonHost || !frame) return;
    const button = document.createElement('button');
    button.className = 'expand-view';
    button.type = 'button';
    button.setAttribute('aria-pressed','false');
    button.textContent = label;
    button.dataset.label = label;
    function update() {
      const expanded = document.fullscreenElement === frame || expandedPanel === frame;
      button.textContent = expanded ? '还原' : label;
      button.setAttribute('aria-pressed', String(expanded));
    }
    document.addEventListener('fullscreenchange', update);
    button.addEventListener('click', async event => {
      event.preventDefault();
      if (document.fullscreenElement === frame) {
        await document.exitFullscreen();
      } else if (expandedPanel === frame) {
        exitExpanded();
      } else {
        exitExpanded();
        if (frame.contains(map)) map.open = true;
        if (document.fullscreenEnabled && frame.requestFullscreen) {
          try {
            await frame.requestFullscreen();
            update();
            return;
          } catch {
            // Embedded browsers may expose Fullscreen API and decline the request.
          }
        }
        expandedPanel = frame;
        frame.classList.add('is-expanded');
        document.body.classList.add('expanded-view');
      }
      update();
    });
    buttonHost.append(button);
  }
  fullscreen(document.querySelector('.views .bar span'),document.querySelector('.views > .panel'),'全屏');
  const firstPerson = document.getElementById('cam').closest('.panel');
  fullscreen(firstPerson.querySelector('.bar'),firstPerson,'放大画面');
  fullscreen(map.querySelector('summary'),map.closest('.panel'),'放大地图');
  const chat = document.querySelector('.chat-panel');
  const chatDrawer = document.createElement('section');
  chatDrawer.id = 'chat-drawer';
  chatDrawer.className = 'panel drawer';
  chatDrawer.setAttribute('aria-label','Codex 对话导航');
  chatDrawer.hidden = true;
  chat.before(chatDrawer);
  chatDrawer.append(chat);
  const panel = document.createElement('section');
  panel.className = 'panel course-panel';
  panel.id = 'course-console';
  panel.setAttribute('aria-label','机器人任务');
  panel.innerHTML = `
    <div class="bar"><strong>任务控制</strong><span id="course-phase" role="status">连接中</span></div>
    <div class="course-controls">
      <div class="course-tabs" role="group" aria-label="控制模式">
        <button type="button" data-tab="pick" aria-pressed="true">购物取货</button>
        <button type="button" data-tab="nav" aria-pressed="false">独立导航</button>
        <button type="button" data-tab="arm" aria-pressed="false">手动双臂</button>
      </div>
      <form data-section="pick">
        <label>购物任务<select id="course-fulfilment"><option value="fetch">货架取货 → 收银台</option><option value="delivery">模拟结账 → 住宅配送</option></select></label>
        <label>商品<select id="course-product" required></select></label>
        <label id="course-drop-label">交付位置<select id="course-destination" required></select></label>
        <label id="course-address-label" hidden>配送住宅<select id="course-address" disabled></select></label>
        <small id="course-stock"></small>
        <button type="submit" class="primary">开始购物取货</button>
      </form>
      <form data-section="nav" hidden>
        <label>目的地<select id="course-target" required><option value="">正在读取地点…</option></select></label>
        <label id="course-custom-label" hidden>地点名称<input id="course-custom" maxlength="120" placeholder="例如：二楼咖啡休息区"></label>
        <button type="submit" class="primary">开始导航</button>
      </form>
      <form data-section="arm" hidden>
        <label>双臂动作<select id="course-action" required></select></label>
        <label id="course-restock-label" hidden><span id="course-arm-product-label"></span><select id="course-restock-product" disabled></select></label>
        <div id="course-manual" hidden>
          <label>关节<select id="course-joint"></select></label>
          <label>目标角度（rad）<input id="course-angle" type="number" step="0.01"></label>
          <small id="course-angle-state"></small>
        </div>
        <button type="submit" class="primary">执行动作</button>
      </form>
      <div class="course-feedback" aria-live="polite"><span id="course-detail">等待任务服务…</span><small id="course-observation"></small><small id="course-message"></small></div>
      <button type="button" id="course-stop">停止任务</button>
      <details class="measurements"><summary>仿真测量与任务记录</summary><pre id="course-data">等待状态…</pre></details>
    </div>`;
  const evidenceLinks = document.getElementById('arm-acceptance');
  if (evidenceLinks?.content.firstElementChild) panel.querySelector('.course-controls').append(evidenceLinks.content.cloneNode(true));
  sidebar.prepend(panel);
  const get = (id) => document.getElementById(id);
  const forms = Array.from(panel.querySelectorAll('form'));
  const live = new Set(['queued','accepted','running','stopping','cancelling']);
  const phases = {idle:'空闲',ready:'就绪',queued:'排队中',running:'执行中',accepted:'已受理',
    stopping:'正在停止',cancelling:'正在停止',cancelled:'已取消',success:'已完成',completed:'已完成',
    failed:'未完成',error:'错误',interrupted:'已中断',stopped:'已停止',needs_clarification:'需要明确目的地'};
  let lastJoint = '';
  let state = null, online = false, pending = false, stopping = false, staleRequest = null;
  const optionKey = new WeakMap();

  const chatButton = get('toggle-chat');
  if (chatButton) {
    const closeChat = document.createElement('button');
    closeChat.type = 'button';
    closeChat.textContent = '返回任务';
    chat.querySelector('.bar').append(closeChat);
    function showChat(open) {
      if (!open && voiceInput.isActive()) voiceInput.cancel();
      chatDrawer.hidden = !open;
      panel.hidden = open;
      chatButton.setAttribute('aria-expanded',String(open));
      if (open) {
        chatDrawer.scrollIntoView({block:'nearest'});
        get('chat-input').focus({preventScroll:true});
      } else {
        chatButton.focus({preventScroll:true});
      }
    }
    chatButton.onclick = () => showChat(chatDrawer.hidden);
    closeChat.onclick = () => showChat(false);
    document.querySelector('.task-jump').onclick = () => showChat(false);
  } else {
    // An already-running web process may still serve the previous page during deployment.
    chatDrawer.hidden = false;
  }

  const modeNames = {articulated:'腿部可动',locked:'腿部锁定'};
  const recoveryNames = {spawn:'返回出生点',posture:'原地姿态与关节复位',unstick:'脱困'};
  const modeButtons = [...document.querySelectorAll('[data-mode]')];
  const recoveryButtons = [...document.querySelectorAll('[data-recovery]')];
  const recoveryEffects = {
    spawn:'机器人将释放持物，直接回到一楼出生点。',
    posture:'机器人将留在当前位置，恢复标准站姿并释放持物。',
    unstick:'找到附近安全落点后，机器人将释放持物并移到该处。若找不到可达位置，机器人会留在原地，可再选择返回出生点。'
  };
  let motionPosting = false, motionEpoch = 0, needsFreshState = false;
  let motionNotice = '', noticeFor = null;

  function renderMotion() {
    const motion = online && state?.motion;
    const mode = modeNames[motion?.mode];
    const operating = Boolean(motion?.busy || motion?.status === 'running');
    const unavailable = !motion || motion.available === false;
    const disabled = unavailable || operating || motionPosting || needsFreshState;
    if (get('motion-actual')) {
      const actual = mode ? '当前 · '+mode : (online && !unavailable ? '等待控制器确认' : '控制器未连接');
      if (get('motion-actual').textContent !== actual) get('motion-actual').textContent = actual;
      for (const b of modeButtons) {
        const active = Boolean(mode && b.dataset.mode === motion.mode);
        b.setAttribute('aria-pressed', String(active));
        b.disabled = disabled || active || !mode;
      }
      for (const b of recoveryButtons) b.disabled = disabled;
      const name = recoveryNames[motion?.operation] || modeNames[motion?.operation] || '控制操作';
      const feedback = get('motion-feedback');
      let message = motionNotice;
      if (!message && motion) {
        if (operating) message = name+'进行中…';
        else if (motion.status === 'failed') message = motion.error || name+'失败，请查看机器人状态。';
        else if (motion.status === 'success') message = name+'已完成';
      }
      if (feedback.textContent !== message) feedback.textContent = message;
      feedback.classList.toggle('operation-error', Boolean(motion?.error || motionNotice && !motionPosting));
    }
    return motion?.available === false || operating || motionPosting || needsFreshState;
  }

  async function motionCommand(key, modeChange) {
    if (!online || !state?.motion || motionPosting || needsFreshState || state.motion.busy) return;
    const name = modeChange ? '切换至'+modeNames[key] : recoveryNames[key];
    const effect = modeChange ? '课程仿真将重新启动，机器人回到一楼，商品重新备货。' : recoveryEffects[key];
    if (!window.confirm(name+'？\n'+effect+'当前任务和运动指令将被中止。')) return;
    if (voiceInput.isActive()) voiceInput.cancel();
    motionPosting = true;
    motionNotice = '正在提交'+name+'…';
    render();
    try {
      const response = await fetch(modeChange ? '/course/mode' : '/course/recover',{
        method:'POST', headers:{'Content-Type':'application/json'},
        body: JSON.stringify(modeChange ? {mode:key} : {action:key}),
        signal: AbortSignal.timeout(25000)
      });
      const result = await response.json();
      if (!response.ok || result.error) throw Error(result.error || '请求失败');
      motionNotice = '';
      // The gateway receipt contains an operation ID. Only telemetry may select a mode.
      state.motion = {...state.motion, id:result.id,operation:result.operation,status:result.status,busy:result.status === 'running',error:null};
    } catch (error) {
      motionNotice = /Timeout|Abort|TypeError/.test(error.name) ? '未收到操作回执，正在重新读取控制器状态。' : error.message;
      noticeFor = state.motion.id;
    } finally {
      motionEpoch++;
      motionPosting = false;
      needsFreshState = true;
      render();
    }
  }
  for (const b of modeButtons) b.onclick = () => motionCommand(b.dataset.mode,true);
  for (const b of recoveryButtons) b.onclick = () => motionCommand(b.dataset.recovery,false);

  for (const tab of panel.querySelectorAll('[data-tab]')) {
    tab.onclick = () => {
      panel.querySelectorAll('[data-tab]').forEach(b => b.setAttribute('aria-pressed',String(b === tab)));
      forms.forEach(form => { form.hidden = form.dataset.section !== tab.dataset.tab; });
    };
  }
  function populate(select, entries) {
    const rows = (entries || []).map(row => typeof row === 'string' ? {id:row,name:row} : row);
    const key = JSON.stringify(rows.map(({id,name,floor,shelf,in_stock})=>[id,name,floor,shelf,in_stock]));
    if (optionKey.get(select) === key) return;
    optionKey.set(select,key);
    const previous = select.value;
    select.replaceChildren();
    const shelves = new Map();
    for (const row of rows) {
      const name = row.name || row.id;
      const floor = ({store_f1:'一层',store_f2:'二层',outdoor:'室外'})[row.floor] || row.floor;
      const label = floor ? name + ' · ' + floor : name;
      if (row.shelf) {
        if (!shelves.has(row.shelf)) {
          const group = document.createElement('optgroup');
          group.label = row.shelf;
          shelves.set(row.shelf, group);
          select.append(group);
        }
        const availability = row.in_stock === false ? ' · 缺货' : '';
        const option = new Option(name + availability, row.id);
        option.dataset.kind = row.kind || '';
        shelves.get(row.shelf).append(option);
      } else {
        select.add(new Option(label,row.id));
      }
    }
    if (rows.some(row=>row.id === previous)) select.value = previous;
    if (!rows.length) {
      const empty = new Option('暂无可用项目','');
      empty.disabled = true;
      select.add(empty);
    }
  }
  function updateJoint() {
    const action = get('course-action').value;
    const manual = action === 'manual';
    const needsProduct = action === 'restock' || action === 'pick';
    get('course-arm-product-label').textContent = action === 'pick' ? '取货商品' : '归位商品';
    get('course-restock-label').hidden = !needsProduct;
    get('course-restock-product').disabled = !needsProduct;
    get('course-restock-product').required = needsProduct;
    get('course-manual').hidden = !manual;
    const joints = state?.arm?.joints || {};
    const names = Object.keys(joints);
    const jointSelect = get('course-joint');
    const parts = {shoulder_pitch:'肩俯仰',shoulder_roll:'肩横滚',shoulder_yaw:'肩偏航',
      elbow:'肘',wrist_pitch:'腕俯仰',wrist_roll:'腕横滚',wrist_yaw:'腕偏航'};
    populate(jointSelect,names.map(id => {
      const [side,...joint] = id.replace(/_joint$/,'').split('_');
      return {id,name:(({left:'左',right:'右'})[side] || '') + (parts[joint.join('_')] || id)};
    }));
    const value = joints[jointSelect.value];
    get('course-angle-state').textContent = Number.isFinite(value) ? '实测角度 '+value.toFixed(3)+' rad' : '';
    const input = get('course-angle');
    if (jointSelect.value !== lastJoint) {
      input.value = Number.isFinite(value) ? value.toFixed(2) : '';
      lastJoint = jointSelect.value;
    }
    input.required = manual;
    return !manual || Boolean(jointSelect.value && Number.isFinite(input.valueAsNumber));
  }
  function navDestination() {
    const selected = get('course-target').value;
    return selected === 'custom' ? get('course-custom').value.trim() : selected;
  }
  function renderShopping(locked) {
    const delivery = get('course-fulfilment').value === 'delivery';
    const target = delivery ? get('course-address') : get('course-destination');
    get('course-address-label').hidden = !delivery;
    get('course-drop-label').hidden = delivery;
    get('course-address').disabled = !delivery || locked;
    get('course-address').required = delivery;
    get('course-destination').disabled = delivery || locked;
    get('course-fulfilment').disabled = locked;
    get('course-product').disabled = locked;
    const start = forms[0].querySelector('button');
    start.textContent = delivery ? '开始住宅配送' : '开始购物取货';
    const product = state?.products?.find(row => row.id === get('course-product').value);
    const stock = product?.in_stock;
    get('course-stock').textContent = product ? [product.shelf,stock === false ? '缺货 · 如需重新演示，可在一楼手动补货' : stock === true ? '在架' : '到货架核验库存'].filter(Boolean).join(' · ') : '';
    start.disabled = locked || !product || stock === false || !target.value;
  }
  get('course-fulfilment').addEventListener('change', render);

  function render() {
    const task = state?.task || {};
    const busy = live.has(task.status) || Boolean(state?.busy);
    const operating = renderMotion();
    const locked = !online || operating || busy || pending || stopping;
    if (operating && voiceInput.isActive()) voiceInput.cancel();
    chat.querySelector('#chat-form').inert = !online || operating;
    district.inert = !online || operating;
    renderShopping(locked);
    forms[1].querySelector('button').disabled = locked || !navDestination();
    const manualReady = updateJoint();
    forms[2].querySelector('button').disabled = locked || !get('course-action').value || !manualReady;
    // Buttons on the original chat, keyboard and portal panels share the backend motion lock.
    get('course-stop').disabled = stopping || !online || operating;
    document.body.dataset.courseBusy = String(!online || busy || operating);
    const phase = task.status || 'idle';
    get('course-phase').textContent = online ? phases[phase] || phase : '离线';
    get('course-phase').dataset.state = online ? phase : 'offline';
    const stages = {starting:'准备执行',planning:'规划路径',walking_to_destination:'前往目的地',
      stabilizing:'持货姿态稳定中',walking_to_portal:'前往楼层入口',switching_scene:'切换楼层或街区',restock:'商品归位',
      manual:'执行关节目标',symmetric_raise:'双臂抬起',wrist_scan:'转腕观察',locating:'定位商品',walking_to_pickup:'前往取货位',
      checkout_scanned:'收银台模拟扫码完成',leaving_checkout:'持货退出收银区',to_exit:'持货前往超市出口',to_exit_arrived:'已到出口',at_exit:'已在门内停稳',crossing_exit:'通过超市门',outside_with_order:'已携货到达室外',street_delivery:'前往所选住宅',street_delivery_arrived:'到达住宅门前',doorstep_docking:'靠近收货架',at_residence:'到达收货架',doorstep_placing:'双臂放货',doorstep_released:'住宅交付已落稳',settling_at_delivery:'收银台前双足站稳',settling_at_pickup:'取货前双足站稳',at_pickup:'到达取货位',picking:'双掌取货',grasped:'已持货',carrying:'搬运商品',at_delivery:'到达收银台',
      placing:'正在放置',placed:'已放置',arrived:'已到达',completed:'动作完成',rest:'正在收臂',
      reach:'双臂前伸',carry:'搬运姿态',pick:'正在取货',place:'正在放置'};
    const destination = task.mode === 'navigate' && task.destination
      ? Array.from(get('course-target').options).find(o=>o.value === task.destination)?.text || task.destination : '';
    const details = [destination, stages[task.stage] || task.stage, task.detail, task.error].filter(x=>typeof x==='string' && x);
    get('course-detail').textContent = online ? (details.join(' · ') || (busy?'正在执行':'等待指令')) : '任务服务连接中…';
    const arm = state?.arm;
    const position = arm?.product_position;
    get('course-observation').textContent = arm?.available && online ? [
      arm.phase==='hold_stop' ? '夹持已停止，商品离架未确认' : arm.phase==='lift' ? '正在验证商品离架' : arm.held ? '双臂持货' : '双臂空载',
      arm.action==='pick' && arm.status==='running' && arm.evidence?.attempt
        ? '本轮第 '+arm.evidence.attempt+' 次取货' : '',
      arm.phase==='withdraw_pick' ? '张掌并撤离货架' : arm.phase==='reacquire' ? '调整相机重新定位' : '',
      arm.action==='pick' && arm.evidence?.failures?.length ? arm.evidence.failures.at(-1).reason : '',
      Array.isArray(position) ? '商品 XYZ '+position.map(v=>Number(v).toFixed(2)).join(', ')+' m' : ''
    ].filter(Boolean).join(' · ') : '';
    if (state && panel.querySelector('.measurements').open) get('course-data').textContent = JSON.stringify({task,arm:state.arm},null,2);
  }
  async function refresh() {
    const epoch = motionEpoch;
    try {
      const response = await fetch('/course/state',{cache:'no-store',signal:AbortSignal.timeout(6000)});
      if (!response.ok) throw Error('任务服务连接中');
      const next = await response.json();
      if (next.error) throw Error(next.error);
      if (epoch !== motionEpoch) {
        setTimeout(refresh,0);
        return;
      }
      if (!motionPosting && next.motion?.id !== noticeFor) motionNotice = '';
      needsFreshState = false;
      state = next; online = true;
      if (staleRequest && next.task?.request_id === staleRequest.id) staleRequest = null;
      populate(get('course-product'),state.products);
      populate(get('course-restock-product'),state.products);
      populate(get('course-destination'),state.destinations);
      populate(get('course-address'),state.residences);
      populate(get('course-action'),state.arm_actions);
    } catch { online = false; }
    render();
    setTimeout(refresh, 800);
  }
  async function submit(path, input) {
    if (pending || !online || stopping || state?.busy || live.has(state?.task?.status) || renderMotion()) return;
    const signature = JSON.stringify([path,input]);
    // Reuse the ID after a lost response, so a retry cannot start a second mission.
    const request_id = staleRequest?.signature === signature ? staleRequest.id : crypto.randomUUID();
    pending = true; render();
    get('course-message').textContent = '正在提交…';
    try {
      const response = await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({...input,request_id}),signal:AbortSignal.timeout(25000)});
      const result = await response.json();
      staleRequest = response.status >= 500 ? {signature,id:request_id} : null;
      if (!response.ok || result.error) {
        get('course-message').textContent = result.error || '请求失败';
      } else {
        if (result.id && result.status) state = {...state,task:result};
        get('course-message').textContent = '指令已提交';
      }
    } catch {
      staleRequest = {signature,id:request_id};
      get('course-message').textContent = '尚未收到回执，请查看任务状态。可重试同一指令。';
    } finally {
      motionEpoch++;
      pending = false; render();
    }
  }
  forms[0].onsubmit = e => {
    e.preventDefault();
    const mode = get('course-fulfilment').value;
    const destination = get(mode === 'delivery' ? 'course-address' : 'course-destination').value;
    submit('/course/task',{mode,product:get('course-product').value,destination});
  };
  forms[1].onsubmit = e => {
    e.preventDefault();
    const destination = navDestination();
    if (destination) submit('/course/task',{mode:'navigate',destination});
  };
  get('course-target').onchange = () => {
    const custom = get('course-target').value === 'custom';
    get('course-custom-label').hidden = !custom;
    get('course-custom').required = custom;
    render();
  };
  get('course-custom').oninput = render;
  forms[2].onsubmit = e => {
    e.preventDefault();
    const action = get('course-action').value;
    const input = {action};
    if (action === 'restock' || action === 'pick') input.product = get('course-restock-product').value;
    if (action === 'manual') input.joints = {[get('course-joint').value]:get('course-angle').valueAsNumber};
    submit('/course/arm',input);
  };
  get('course-action').onchange = render;
  get('course-product').onchange = render;
  get('course-joint').onchange = render;
  get('course-angle').oninput = render;
  get('course-stop').onclick = async () => {
    if (stopping) return;
    stopping = true; render();
    try {
      const response = await fetch('/course/cancel',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify(live.has(state?.task?.status) && state.task.id ? {task_id:state.task.id} : {}),signal:AbortSignal.timeout(10000)});
      const result = await response.json();
      get('course-message').textContent = response.ok ? '已提交停止请求' : result.error || '停车失败';
    } catch { get('course-message').textContent = '未收到停车回执，请检查任务状态'; }
    finally { stopping = false; render(); }
  };
  async function locations() {
    try {
      const response = await fetch('/api/district/locations',{signal:AbortSignal.timeout(5000)});
      if (!response.ok) throw Error();
      const data = await response.json();
      const select = get('course-target');
      const previous = select.value;
      const placeholder = new Option('选择地点','');
      placeholder.disabled = true;
      const groups = new Map();
      for (const loc of data.locations) {
        if (!groups.has(loc.scene_id)) {
          const group = document.createElement('optgroup');
          group.label = loc.scene_name;
          groups.set(loc.scene_id,group);
        }
        const floor = ({store_f1:'一楼',store_f2:'二楼',outdoor:'室外'})[loc.scene_id] || loc.scene_id;
        const option = new Option(floor+' · '+loc.name,loc.location_id);
        option.disabled = loc.reachable === false;
        groups.get(loc.scene_id).append(option);
      }
      select.replaceChildren(placeholder,...groups.values(),new Option('输入地点名称…','custom'));
      select.value = previous;
      render();
    } catch { setTimeout(locations,5000); }
  }
  render(); refresh(); locations();
})();

// The fragment works through the existing Windows SSH entry and never reaches the server.
(() => {
  let panel;
  function display() {
    if (location.hash !== '#verify-windows') {
      panel?.remove();
      panel = null;
      return;
    }
    if (panel) return;
    panel = document.createElement('section');
    panel.id = 'windows-verification';
    panel.className = 'panel';
    panel.innerHTML = `
      <div class="bar"><strong>Windows 浏览器现场验收</strong><a href="#">返回课程页面</a></div>
      <div class="verify-controls">
        <p role="status"></p>
        <button type="button" data-recheck>重新检测</button>
        <button type="button" data-save disabled>保存本机 JSON</button>
      </div>`;
    document.querySelector('main').before(panel);
    const currentPanel = panel;
    const status = panel.querySelector('p');
    const recheck = panel.querySelector('[data-recheck]');
    const save = panel.querySelector('[data-save]');
    const pause = ms => new Promise(resolve=>setTimeout(resolve,ms));
    let report = null;

    async function frame(id) {
      const img = document.getElementById(id);
      if (!(img instanceof HTMLImageElement) || !img.complete || !img.naturalWidth ||
          !img.dataset.frameSequence || !img.currentSrc.startsWith('blob:')) return null;
      const sequence = img.dataset.frameSequence;
      const simTime = img.dataset.simTime;
      const src = img.currentSrc;
      const canvas = document.createElement('canvas');
      canvas.width = 192;
      canvas.height = 144;
      const context = canvas.getContext('2d');
      context.drawImage(img,0,0,canvas.width,canvas.height);
      const pixels = context.getImageData(0,0,canvas.width,canvas.height).data;
      const digest = await crypto.subtle.digest('SHA-256',pixels);
      if (img.currentSrc !== src || img.dataset.frameSequence !== sequence) return null;
      const hash = Array.from(new Uint8Array(digest),v=>v.toString(16).padStart(2,'0')).join('');
      return {sequence,sim_time:simTime,width:img.naturalWidth,height:img.naturalHeight,pixel_sha256:hash};
    }
    function inspectControls() {
      const options = id => Array.from(document.getElementById(id)?.options || [],
        option=>({id:option.value,label:option.textContent})).filter(row=>row.id);
      const skus = options('course-product'), homes = options('course-address');
      const locations = options('course-target').filter(row=>row.id !== 'custom');
      const floors = new Set(locations.map(row=>row.id.split(':')[0]));
      const ids = new Set(locations.map(row=>row.id));
      const modes = options('course-fulfilment').map(row=>row.id);
      const stockOptions = Array.from(document.querySelectorAll('#course-product option'));
      const kinds = new Set(stockOptions.map(o=>o.dataset.kind).filter(Boolean));
      const catalogReady = kinds.size >= 26 && skus.length >= 2*kinds.size &&
        new Set(skus.map(p=>p.id)).size === skus.length &&
        document.querySelectorAll('#course-product optgroup').length >= 4 &&
        homes.length === 7 && homes.every(row=>/^outdoor:house_-?1_[0-3]$/.test(row.id)) &&
        new Set(homes.map(row=>row.id)).size === 7 && locations.length === ids.size &&
        ['store_f1','store_f2','outdoor'].every(key=>floors.has(key)) &&
        ['fetch','delivery'].every(mode=>modes.includes(mode)) &&
        document.querySelector('#course-target') instanceof HTMLSelectElement;
      return {ready:catalogReady,product_kinds:kinds.size,products:skus,residences:homes,navigation:locations,shopping_modes:modes};
    }
    async function measure() {
      report = null;
      save.disabled = recheck.disabled = true;
      status.textContent = '正在核对任务选项并采集两路画面的帧号与像素…';
      const platform = navigator.userAgentData?.platform || navigator.platform || '';
      const windows = /^win/i.test(platform) || (!platform && /Windows NT/.test(navigator.userAgent));
      const data = {
        tested_at:new Date().toISOString(), browser:navigator.userAgent, platform, windows,
        viewport:[innerWidth,innerHeight], sample_pixels:[192,144],
        cameras:{overhead:{},cam:{}}, controls:inspectControls()
      };
      try {
        const deadline = performance.now()+25000;
        do {
          if (!currentPanel.isConnected) return;
          data.controls = inspectControls();
          await Promise.all(Object.keys(data.cameras).map(async id=>{
            const channel = data.cameras[id];
            if (channel.pixels_changed) return;
            const sample = await frame(id);
            if (!sample) return;
            if (!channel.first) channel.first=sample;
            if (sample.sequence !== channel.first.sequence) {
              channel.last=sample;
              channel.sequence_advanced=true;
              channel.pixels_changed=sample.pixel_sha256 !== channel.first.pixel_sha256;
            }
          }));
          if (data.controls.ready && Object.values(data.cameras).every(c=>c.pixels_changed)) break;
          await pause(360);
        } while (performance.now()<deadline);
      } catch (error) {
        data.error=String(error.message || error);
      }
      if (!currentPanel.isConnected) return;
      data.browser_checks_passed = data.controls.ready && Object.values(data.cameras).every(c=>c.pixels_changed===true);
      data.windows_verified = data.windows && data.browser_checks_passed;
      const cameraText = (id,name)=>{
        const sample=data.cameras[id];
        return name+' '+(sample.first ? sample.first.width+'×'+sample.first.height : '未解码')+
          (sample.pixels_changed ? '，帧号与像素均已变化' :
           sample.sequence_advanced ? '，帧号已推进，画面像素待复核' : '，等待连续帧');
      };
      status.textContent=[
        data.windows_verified ? 'Windows 浏览器检查通过' : (data.windows ? 'Windows 浏览器有待复核项' : '当前浏览器平台为 '+(platform||'未知')),
        data.controls.product_kinds+' 种商品、'+data.controls.products.length+' 个货位，'+data.controls.residences.length+' 个住宅地址，'+data.controls.navigation.length+' 个导航地点',
        cameraText('overhead','场景相机'),cameraText('cam','头部相机'),
        data.error, '可将结果保存到这台电脑。'
      ].filter(Boolean).join('。');
      report=data;
      save.disabled = recheck.disabled = false;
    }
    recheck.onclick = measure;
    save.onclick = () => {
      if (!report) return;
      const url=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)+'\n'],{type:'application/json'}));
      const link=document.createElement('a');
      link.href=url;
      link.download='G1-browser-'+report.tested_at.replace(/[:.]/g,'-')+'.json';
      link.click();
      setTimeout(()=>URL.revokeObjectURL(url),1000);
    };
    measure();
  }
  window.addEventListener('hashchange',display);
  display();
})();
