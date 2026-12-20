/* One task controller for debug, presentation, full screen and expanded sensors. */
(() => {
  'use strict';
  const ui = window.consoleUI;
  const {get, all, segment} = ui;
  const forms = all('form[data-section]');
  const productSelect = get('course-product');
  const targetSelect = get('course-target');
  const optionKey = new WeakMap();
  const locations = new Map();
  const retired = new Set();
  const unconfirmed = new Map();
  let state = null, online = false, pending = null, stopping = false, epoch = 0;
  let locked = true, activeTab = 'pick', lastJoint = '', message = '', beam;
  let motionPosting = false, waitMotion = false, motionNotice = '', noticeFor;
  let expectedMotion = null, idleSamples = 0;
  const live = new Set(['queued','accepted','running','paused','stopping','cancelling']);
  const phases = {idle:'空闲',ready:'就绪',queued:'排队中',running:'执行中',paused:'已暂停',accepted:'已受理',
    stopping:'正在停止',cancelling:'正在停止',cancelled:'已取消',success:'已完成',completed:'已完成',
    failed:'未完成',error:'错误',interrupted:'已中断',stopped:'已停止',needs_clarification:'需要明确目的地'};
  const modeNames = {articulated:'腿部可动',locked:'腿部锁定'};
  const recoveryNames = {spawn:'返回出生点',posture:'原地姿态与关节复位',unstick:'脱困'};
  const modeButtons = [...document.querySelectorAll('[data-mode]')];
  const recoveryButtons = [...document.querySelectorAll('[data-recovery]')];
  const recoveryEffects = {
    spawn:'机器人将释放持物，直接回到一楼出生点。',
    posture:'机器人将留在当前位置，恢复标准站姿并释放持物。',
    unstick:'找到附近安全落点后，机器人将释放持物并移到该处。若找不到可达位置，机器人会留在原地，可再选择返回出生点。'
  };
  const stages = {starting:'准备执行',planning:'规划路径',walking_to_destination:'前往目的地',
      stabilizing:'持货姿态稳定中',walking_to_portal:'前往楼层入口',switching_scene:'切换楼层或街区',restock:'商品归位',
      manual:'执行关节目标',symmetric_raise:'双臂抬起',wrist_scan:'转腕观察',locating:'定位商品',walking_to_pickup:'前往取货位',
      checkout_scanned:'收银台模拟扫码完成',leaving_checkout:'持货退出收银区',to_exit:'持货前往超市出口',to_exit_arrived:'已到出口',at_exit:'已在门内停稳',crossing_exit:'通过超市门',outside_with_order:'已携货到达室外',street_delivery:'前往所选住宅',street_delivery_arrived:'到达住宅门前',doorstep_docking:'靠近收货架',at_residence:'到达收货架',doorstep_placing:'双臂放货',doorstep_released:'住宅交付已落稳',settling_at_delivery:'收银台前双足站稳',settling_at_pickup:'取货前双足站稳',at_pickup:'到达取货位',picking:'双掌取货',grasped:'已持货',carrying:'搬运商品',at_delivery:'到达收银台',
      placing:'正在放置',placed:'已放置',arrived:'已到达',completed:'动作完成',rest:'正在收臂',
      reach:'双臂前伸',carry:'搬运姿态',pick:'正在取货',place:'正在放置'};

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
    get('course-restock-product').disabled = !needsProduct || locked;
    get('course-restock-product').required = needsProduct;
    get('course-manual').hidden = !manual;
    const joints = online && state?.arm?.available ? state.arm.joints || {} : {};
    const names = Object.keys(joints);
    const jointSelect = get('course-joint');
    const parts = {shoulder_pitch:'肩俯仰',shoulder_roll:'肩横滚',shoulder_yaw:'肩偏航',
      elbow:'肘',wrist_pitch:'腕俯仰',wrist_roll:'腕横滚',wrist_yaw:'腕偏航'};
    if (names.length) populate(jointSelect,names.map(id => {
      const [side,...joint] = id.replace(/_joint$/,'').split('_');
      return {id,name:(({left:'左',right:'右'})[side] || '') + (parts[joint.join('_')] || id)};
    }));
    const value = joints[jointSelect.value];
    get('course-angle-state').textContent = Number.isFinite(value) ? '实测角度 '+value.toFixed(3)+' rad' : '';
    const input = get('course-angle');
    if (Number.isFinite(value) && jointSelect.value !== lastJoint) {
      input.value = Number.isFinite(value) ? value.toFixed(2) : '';
      lastJoint = jointSelect.value;
    }
    input.required = manual;
    input.disabled = !manual || locked;
    return !manual || Boolean(Number.isFinite(value) && jointSelect.value && Number.isFinite(input.valueAsNumber));
  }
  function navDestination() {
    const selected = get('course-target').value;
    return selected === 'custom' ? get('course-custom').value.trim() : selected;
  }

  const markTab = segment('tasks', activeTab, key => {
    // Changing the editor needs no new telemetry or media work.
    activeTab = key;
    markTab(key);
    for (const form of forms) form.hidden = form.id !== key;
    const selected = renderForms();
    renderSelection(selected);
  });
  const markLeg = segment('legs', null, key => {
    // A click opens a confirmation. Only a fresh controller sample selects a mode.
    markLeg(state?.motion?.mode);
    motionCommand(key, true);
  });
  for (const b of recoveryButtons) b.onclick = () => motionCommand(b.dataset.recovery, false);

  // Clock changes use their own request lifecycle. They never take the motion
  // lock or invalidate a task receipt, even while a delivery is running.
  const speedButtons = all('#simulation-speed button');
  const markSpeed = get('simulation-speed') && segment('simulation-speed', null, changeSpeed);
  let simulation = null, speedPending = false, speedRevision = 0, speedAvailable = false;
  function renderSpeed() {
    if (!markSpeed) return;
    const target = speedAvailable && simulation?.target;
    const known = target === 1 || target === 3;
    markSpeed(known ? String(target) : null);
    for (const button of speedButtons) button.disabled = !known || speedPending;
    const measured = simulation?.measured;
    get('speed-measured').textContent = speedPending ? '切换中…' :
      known && Number.isFinite(measured) && measured >= 0 ? '实测 '+measured.toFixed(2)+'×' : '实测 —';
  }
  async function changeSpeed(key) {
    const factor = Number(key);
    // Keep the last acknowledged target selected until Gazebo responds.
    if (!speedAvailable || speedPending || (factor !== 1 && factor !== 3) || simulation?.target === factor) return;
    speedPending = true;
    renderSpeed();
    try {
      const {response,result} = await post('/course/speed', {factor}, 10000);
      if (!response.ok || result.error || result.simulation?.target !== factor) {
        throw Error(result.error || '未确认仿真倍速，请核对控制器状态');
      }
      simulation = result.simulation;
    } catch (error) {
      simulation = null;
      ui.notify(error.name === 'Error' ? error.message : '未收到倍速回执，正在重新读取仿真状态');
    } finally {
      speedRevision++;
      speedPending = false;
      renderSpeed();
    }
  }

  function renderMotion() {
    const motion = online && state?.motion;
    const current = modeNames[motion?.mode];
    const operating = motion?.busy || motion?.status === 'running';
    const guarded = !motion || motion.available === false || operating || motionPosting || waitMotion;
    markLeg(current ? motion.mode : null);
    get('motion-actual').textContent = current ? current.slice(2) : '未连接';
    for (const b of modeButtons) b.disabled = guarded || !current || b.dataset.mode === motion.mode;
    for (const b of recoveryButtons) b.disabled = guarded;
    const name = modeNames[motion?.operation] || recoveryNames[motion?.operation] || '控制操作';
    const feedback = motionNotice || (operating ? name + '进行中…' :
      motion?.status === 'failed' ? motion.error || name+'失败' :
      motion?.status === 'success' ? name+'已完成' : !current ? '等待控制器确认' : '');
    get('motion-feedback').textContent = get('recover-note').textContent = feedback;
    return guarded;
  }

  async function motionCommand(key, modeChange) {
    if (renderMotion() || (modeChange && (!modeNames[state.motion.mode] || key === state.motion.mode))) return;
    const name = modeChange ? '切换至'+modeNames[key] : recoveryNames[key];
    const effect = modeChange ? '课程仿真将重新启动，机器人回到一楼，商品重新备货。' : recoveryEffects[key];
    if (!window.confirm(name+'？\n'+effect+'当前任务和运动指令将被中止。')) return;
    if (voiceInput.isActive()) voiceInput.cancel();
    ui.closeDialog();
    motionPosting = true;
    motionNotice = '正在提交'+name+'…';
    noticeFor = state.motion.id;
    epoch++;
    render();
    try {
      const {response, result} = await post(modeChange ? '/course/mode' : '/course/recover',
        modeChange ? {mode:key} : {action:key});
      if (!response.ok || result.error) throw Error(result.error || '请求失败');
      if (!result.id) throw Error('操作回执缺少编号，请核对控制器状态。');
      expectedMotion = result;
      motionNotice = '已提交，等候控制器确认';
    } catch (error) {
      motionNotice = /Timeout|Abort|TypeError/.test(error.name) ?
        '未收到操作回执，正在重新读取控制器状态。' : error.message;
    } finally {
      epoch++;
      motionPosting = false;
      waitMotion = true;
      render();
    }
  }

  const lookup = (rows, key) => rows?.find(item => item.id === key);
  const stockText = p => [p.shelf, p.in_stock === true ? '在架' :
    p.in_stock === false ? '缺货' : '到货架核验库存'].filter(Boolean).join(' · ');

  // Packaging illustrations from the kit. Product identity and stock always come from /course/state.

  function pack(kind) {
    const bottle = /water|bottle|soap|detergent|shampoo|sauce/.test(kind);
    const c = /soap|tea|sparkling/.test(kind) ? '#159b84' : bottle ? '#287cc8' : '#667f9c';
   return '<span class="pack"><svg viewBox="0 0 38 50" aria-hidden="true"><ellipse cx="19" cy="46" rx="12" ry="2" fill="#d7dce0"/>'+
   (bottle?'<path d="M15 8v3c0 3-6 4-6 10v21q0 4 10 4t10-4V21c0-6-6-7-6-10V8" fill="#cde4f5" stroke="#8faebf"/><rect x="14" y="3" width="10" height="6" rx="1.3" fill="'+c+'"/><path d="M10 21h18M10 39h18M10 36h18" stroke="#95b3cc"/><rect x="9" y="24" width="20" height="10" rx="1" fill="'+c+'"/><path d="M10 32l7-6 3 3 2-2 6 5" fill="#f7faff"/><path d="M13 18v24" stroke="#fff" stroke-width="2" opacity=".57"/>':
   '<path d="M4 13l8-7h22l-6 7" fill="#e1dacf"/><path d="M28 13l6-7v32l-6 7" fill="#a8adb2"/><rect x="4" y="13" width="24" height="32" rx="2" fill="'+c+'"/><path d="M9 21h14m-14 4h10m-10 13h14" stroke="white" stroke-width="2"/>')+'</svg></span>';
  }

  function renderProducts() {
    const list = get('product-list');
    const filter = get('product-filter').value.trim().toLowerCase();
    list.replaceChildren();
    for (const product of state?.products || []) {
      if (!(product.name + product.shelf + product.id).toLowerCase().includes(filter)) continue;
      const choice = document.createElement('button');
      choice.className = 'rowChoice' + (product.id === productSelect.value ? ' picked' : '');
      choice.dataset.product = product.id;
      choice.innerHTML = pack(product.kind) + '<span><strong></strong><small></small></span>';
      choice.querySelector('strong').textContent = product.name;
      choice.querySelector('small').textContent = stockText(product);
      choice.onclick = () => {
        if (locked) return;
        productSelect.value = product.id;
        ui.closeDialog();
        render();
      };
      list.append(choice);
    }
    if (!list.childElementCount) list.textContent = '没有匹配的货位';
  }
  get('product-filter').oninput = renderProducts;
  get('products').addEventListener('opened', () => {
    get('product-filter').value = '';
    renderProducts();
    get('product-list').scrollTop = 0;
  });

  function renderForms() {
    const delivery = get('course-fulfilment').value === 'delivery';
    const drop = get('course-destination'), address = get('course-address');
    const destination = delivery ? address : drop;
    get('course-address-label').hidden = !delivery;
    get('course-drop-label').hidden = delivery;
    address.disabled = !delivery || locked;
    address.required = delivery;
    drop.disabled = delivery || locked;
    const product = lookup(state?.products, productSelect.value);
    const choose = document.querySelector('.choose');
    choose.disabled = locked || !state?.products?.length;
    if (choose.dataset.product !== (product?.id || '')) {
      choose.dataset.product = product?.id || '';
      choose.querySelector('.pack').outerHTML = pack(product?.kind);
    }
    get('product-name').textContent = product?.name || '暂无商品';
    get('course-stock').textContent = product && online ? stockText(product) : '库存不可用';
    get('product-list').inert = locked;
    for (const el of all('#course-action, #course-joint, #course-fulfilment, #course-product, #course-target, #course-custom')) el.disabled = locked;
    const custom = targetSelect.value === 'custom';
    get('course-custom-label').hidden = !custom;
    get('course-custom').required = custom;
    const position = locations.get(targetSelect.value)?.position;
    get('nav-position').textContent = position ? position.slice(0,2).map(n=>n.toFixed(2)).join(', ')+' m' : '—';
    get('nav-info').hidden = custom;
    const action = get('course-action').value;
    const manualReady = updateJoint();
    const arm = online && state?.arm;
    const armNote = !arm?.available ? '双臂反馈不可用' :
      action === 'restock' && (state.scene_id !== 'store_f1' || arm.held) ? '请回到一楼并放下持物后补货' :
      arm.held && !['place','carry'].includes(action) ? '持货期间仅可放置或切换到搬运姿态' : '';
    get('arm-note').textContent = armNote || armStatus(arm);
    const armProduct = get('course-restock-product');
    const ready = {
      pick: product && product.in_stock !== false && destination.value,
      nav: navDestination() && !targetSelect.selectedOptions[0]?.disabled,
      arm: action && manualReady && !armNote && (armProduct.disabled || armProduct.value)
    };
    const label = {pick: delivery ? '开始住宅配送' : '开始购物取货', nav:'开始导航', arm:'执行动作'}[activeTab];
    get('go').setAttribute('form', activeTab);
    get('go').querySelector('span').textContent = get('showAction').textContent = label;
    get('go').disabled = get('showAction').disabled = locked || !ready[activeTab];
    return {
      pick: [product?.name, destination.selectedOptions[0]?.text].filter(Boolean).join(' → '),
      nav: custom ? navDestination() : targetSelect.selectedOptions[0]?.text,
      arm: [get('course-action').selectedOptions[0]?.text,
        action === 'manual' ? get('course-joint').selectedOptions[0]?.text+' '+get('course-angle').value+' rad' :
        !get('course-restock-label').hidden ? armProduct.selectedOptions[0]?.text : ''].filter(Boolean).join(' · ')
    }[activeTab];
  }

  function renderSelection(selected) {
    const summary = get('showInfo').dataset.summary;
    const tabName = document.querySelector('[data-tab="'+activeTab+'"]').textContent;
    get('showTitle').textContent = summary && selected ? selected : tabName;
    get('showInfo').textContent = summary || selected || tabName;
    get('showInfo').title = get('showInfo').textContent;
  }

  function armStatus(arm) {
    if (!online || !arm?.available) return '双臂反馈不可用';
    return [
      arm.posture_fault, arm.phase === 'hold_stop' ? '夹持已停止，商品离架未确认' :
        arm.phase === 'lift' ? '正在验证商品离架' : arm.held ? '双臂持货' : '双臂空载',
      arm.action === 'pick' && arm.status === 'running' && arm.evidence?.attempt ?
        '本轮第 '+arm.evidence.attempt+' 次取货' : '',
      arm.phase === 'withdraw_pick' ? '张掌并撤离货架' : arm.phase === 'reacquire' ? '调整相机重新定位' : '',
      arm.action === 'pick' ? arm.evidence?.failures?.at(-1)?.reason : '',
      Array.isArray(arm.product_position) ? '商品 XYZ '+arm.product_position.map(n=>Number(n).toFixed(2)).join(', ')+' m' : ''
    ].filter(Boolean).join(' · ');
  }
  function taskTitle(task) {
    const product = lookup(state?.products,task.product)?.name || task.product;
    const destination = locations.get(task.destination)?.name || task.destination?.name ||
      lookup(state?.residences,task.destination)?.name || lookup(state?.destinations,task.destination)?.name ||
      task.navigation_target?.name || task.destination;
    const action = lookup(state?.arm_actions,task.action)?.name || task.action;
    return [action, product, destination].filter(Boolean).join(' → ') || '控制任务';
  }

  // Ordinal milestones, never a time estimate. A retry can return to an earlier stage.
  function milestones(task, running) {
    const steps = [];
    if (running && ['fetch','delivery'].includes(task.mode)) {
      steps.push(['前往取货位','starting locating walking_to_portal switching_scene walking_to_pickup settling_at_pickup'],
        ['双臂取货','at_pickup picking'], ['前往收银台','grasped stabilizing carrying settling_at_delivery']);
      if (task.mode === 'delivery') {
        steps.push(['模拟结账','at_delivery checkout_scanned'],['前往住宅','leaving_checkout to_exit to_exit_arrived at_exit crossing_exit outside_with_order street_delivery street_delivery_arrived'],
          ['住宅交付','doorstep_docking at_residence doorstep_placing doorstep_released']);
      } else steps.push(['收银台交付','at_delivery placing placed']);
    }
    const index = steps.findIndex(([,keys]) => keys.split(' ').includes(task.stage));
    const list = document.querySelector('.stageList');
    const key = task.mode + '/' + index;
    if (list.dataset.steps !== key) {
      list.dataset.steps = key;
      list.replaceChildren();
      if (index >= 0) steps.forEach(([name], i) => {
        const item = document.createElement('li');
        const number = document.createElement('i');
        number.textContent = i+1;
        item.append(number, name);
        item.className = i < index ? 'done' : i === index ? 'active' : '';
        list.append(item);
      });
    }
    const ruler = document.querySelector('.ruler i');
    if (ruler) ruler.style.width = (index < 0 ? 0 : (index+1)/steps.length*100)+'%';
    for (const track of all('.track')) {
      track.hidden = index < 0;
      if (index >= 0) {
        track.title = '当前阶段 '+(index+1)+' / '+steps.length;
        track.firstElementChild.style.width = ((index+1)/steps.length*100)+'%';
      }
    }
  }

  // Use the controller's own wall-time domain. Read only on accepted samples,
  // never advance an offline / paused / historical view with a browser timer.
  let sampleTime, sampledTask;
  function showTime(task, active) {
    const timer = get('elapsed');
    if (!timer) return;
    if (online && !active && task.status !== 'idle' && task.id && !task.finished_at &&
        timer.dataset.task === task.id && !timer.textContent.includes('--')) return;
    timer.dataset.task = task.id || '';
    const latest = task.measurements?.at(-1)?.wall_time;
    const end = task.finished_at ?? (active && sampledTask === task.id && Number.isFinite(sampleTime)
      ? Math.max(sampleTime, latest ?? 0) : latest);
    const idle = task.status === 'idle' || task.status === 'ready';
    const seconds = !online ? NaN : idle ? 0 :
      Number.isFinite(task.started_at) && Number.isFinite(end)
      ? Math.max(0, Math.floor(end - task.started_at)) : NaN;
    const parts = Number.isFinite(seconds)
      ? [Math.floor(seconds / 3600), Math.floor(seconds / 60) % 60, seconds % 60]
          .map(n => String(n).padStart(2,'0')) : ['--','--','--'];
    if (timer.textContent === parts.join(':')) return;
    const colon = document.createElement('span');
    colon.textContent = ':';
    timer.replaceChildren(parts[0],colon,parts[1],colon.cloneNode(true),parts[2]);
  }

  function render() {
    const task = state?.task || {};
    const arm = state?.arm;
    const running = live.has(task.status);
    const operating = renderMotion();
    const busy = running || Boolean(state?.busy);
    const awaiting = pending && pending !== task.request_id && !running;
    const external = !running && state?.busy && !operating && !awaiting;
    locked = !online || busy || operating || Boolean(pending) || stopping;
    document.body.dataset.courseBusy = String(locked);
    if (operating && voiceInput.isActive()) voiceInput.cancel();
    get('chat-form').inert = !online || operating;
    const connected = online && document.body.dataset.robotOnline === 'true' && document.body.dataset.sceneOnline === 'true';
    speedAvailable = connected && !operating && !get('legs').inert;
    renderSpeed();
    const connection = get('connection');
    connection.dataset.online = String(connected);
    connection.lastElementChild.textContent = connected ? 'Gazebo 已连接' : online ? '遥测等待中' : '任务离线';
    const selected = renderForms();
    const showJob = Boolean(running || awaiting || external);
    forms.forEach(form => form.hidden = showJob || form.id !== activeTab);
    const tab = running && task.mode ? ({navigate:'nav',arm:'arm'}[task.mode] || 'pick') : activeTab;
    markTab(tab);
    for (const button of all('[data-tab]')) button.disabled = showJob;
    get('running').hidden = get('inspect').hidden = !showJob;
    get('go').hidden = get('showAction').hidden = showJob;
    for (const stop of all('[data-stop]')) stop.disabled = stopping || !online || operating;
    document.body.classList.toggle('working', showJob);
    document.body.classList.toggle('stopping', stopping);
    const phase = !online ? 'offline' : stopping ? 'stopping' : awaiting ? 'posting' :
      operating ? 'motion' : external ? 'busy' :
      task.status === 'running' && task.paused ? 'paused' : task.status || 'idle';
    const label = ({posting:'请求中',motion:'控制器忙',busy:'控制占用',offline:'离线'})[phase] || phases[phase] || phase;
    const chip = get('course-phase');
    chip.textContent = label;
    chip.dataset.state = phase;
    chip.classList.toggle('busy', locked);
    const title = taskTitle(task);
    const executing = online && task.status === 'running' && !task.paused && !stopping &&
      !operating && !message.startsWith('已提交停止请求');
    // The task stays in its placement stage until the arm and product have settled.
    const settling = executing && ['placing','doorstep_placing','place'].includes(task.stage) &&
      arm?.available && arm.phase === 'settle' && arm.held === false && !arm.posture_fault;
    const stage = settling ? '已松手，正在收臂' : stages[task.stage] || task.stage || label;
    const districtJob = ui.mission?.status === 'running' ? ui.mission : null;
    const jobTitle = awaiting ? selected : external ? (districtJob ? taskTitle(districtJob) : '其他控制操作') : title;
    const jobStage = !online || stopping || awaiting || phase === 'paused' ? label : external ?
      (stages[districtJob?.stage] || districtJob?.detail || '控制器已占用') : stage;
    get('job-title').textContent = jobTitle;
    get('job-stage').textContent = jobStage;
    get('job-id').textContent = running ? '#'+(task.id || '').slice(0,8) : '';
    milestones(task, online && running);
    showTime(task, executing);
    if (executing && !beam) {
      beam = MotionKit.beam(get('job'), {color:'#ffbbb3',trail:'#e63830',width:1.6,duration:2300});
    } else if (!executing && beam) {
      beam.destroy();
      beam = null;
    }
    const observation = armStatus(arm);
    const held = lookup(state?.products, arm?.product_id);
    get('grip').textContent = !online || !arm?.available ? '不可用' : arm.phase === 'hold_stop' ? '离架未确认' :
      arm.held ? held?.name || '持货' : '空载';
    get('course-observation').textContent = observation;
    const issue = arm?.posture_fault || arm?.phase === 'hold_stop';
    const terminal = task.id && !running && !awaiting && !external && !operating;
    // Older servers and saved jobs only reported that the checkout was occupied.
    const failure = task.error === '该商品的结账区域已被占用，请先清台'
      ? '收银台已被占用。请在一楼的「手动双臂」中选择「商品归位」，将台上的商品放回货架后再下单。'
      : task.error;
    const result = terminal ? [title,label,failure || (phase === 'failed' ? stage : '')].filter(Boolean).join(' · ') : '';
    const taskDetail = settling ? '已松手，正在确认商品是否放稳并收回双臂。' : task.detail;
    const detail = !online ? '任务状态不可用，正在重新连接…' :
      issue ? observation : running ? [taskDetail, task.error, arm?.action === 'pick' && arm.status === 'running' ? observation : ''].filter(Boolean).join(' · ') :
      result || (activeTab === 'pick' && lookup(state?.products,productSelect.value)?.in_stock === false ? '缺货，可在一楼手动双臂中选择商品归位。' : '');
    get('course-detail').textContent = detail;
    get('course-message').textContent = message;
    get('notice').hidden = !message && !detail;
    const motionError = state?.motion?.status === 'failed' && !running;
    const problem = !online ? detail : operating || motionError ? get('motion-feedback').textContent :
      message || (issue ? observation : '') || (ui.mission?.stage === 'scene_fault' ? '场景切换失败，运动已锁定' : '');
    const previous = result && '上一单 · '+result;
    const summary = problem || (showJob ? jobStage : previous);
    get('showInfo').dataset.summary = summary || '';
    if (showJob) {
      get('showTitle').textContent = jobTitle;
      get('showInfo').textContent = get('showInfo').title = summary || label;
    } else renderSelection(selected);
    get('showInfo').classList.toggle('exception', Boolean(problem || (terminal && task.error)));
    get('record-title').textContent = task.id ? title : '暂无任务记录';
    get('record-status').textContent = !online ? '离线 · 上次读取' :
      [phases[task.status] || task.status, task.stage && stage, failure, task.id].filter(Boolean).join(' · ');
    get('export').disabled = !online || !state;
    updateMeasurements();
    document.dispatchEvent(new Event('coursechange'));
  }

  function measurements() {
    return JSON.stringify({task:state?.task, arm:state?.arm, motion:state?.motion}, null, 2);
  }
  function updateMeasurements() {
    if (get('records').open && get('course-data').closest('details').open) {
      get('course-data').textContent = state ? measurements() : '等待状态…';
    }
  }
  get('course-data').closest('details').ontoggle = updateMeasurements;
  get('records').addEventListener('opened', updateMeasurements);
  get('export').onclick = () => {
    const link = document.createElement('a');
    link.href = URL.createObjectURL(new Blob([measurements()], {type:'application/json'}));
    link.download = 'G1-'+(state.task?.id || 'measurements')+'.json';
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  };

  // An older poll, a late POST or a deduplicated historical response must not
  // roll a newer task back. Within one ID only the sequential state poll advances it.
  function obsolete(next, previous) {
    if (!next.id || !previous) return false;
    if (next.id === previous.id) {
      return (!live.has(previous.status) && live.has(next.status)) ||
        (previous.finished_at && !next.finished_at) ||
        (next.measurements && previous.measurements && next.measurements.length < previous.measurements.length);
    }
    return retired.has(next.id) || (next.started_at && previous.started_at && next.started_at < previous.started_at);
  }
  function accept(next) {
    const prior = state?.task;
    const motion = next.motion;
    // A receipt identifies the operation but does not confirm its physical mode.
    if (expectedMotion && (motion?.id === expectedMotion.id ||
        motion?.started_at > expectedMotion.started_at)) expectedMotion = null;
    if (!motionPosting && !expectedMotion && motion?.id !== noticeFor) motionNotice = '';
    waitMotion = Boolean(expectedMotion);
    if (obsolete(next.task, prior)) return false;
    // A placeholder is also used during controller restarts. Preserve the active
    // ID and the stop target until reset is confirmed or idle repeats.
    if (live.has(prior?.status) && next.task.status === 'idle' && !next.task.id &&
        !(motion?.status === 'success' && motion.id !== state.motion?.id)) {
      if (motion?.available === false || ++idleSamples < 2) {
        state = {...state, motion};
        return true;
      }
    } else idleSamples = 0;
    if (prior?.id && prior.id !== next.task.id) retired.add(prior.id);
    if ((next.task.status === 'idle' && message.startsWith('已提交停止请求')) || prior?.id !== next.task.id || (live.has(prior?.status) && !live.has(next.task.status))) message = '';
    if (next.task.request_id) {
      for (const [signature, id] of unconfirmed) if (next.task.request_id === id) {
        unconfirmed.delete(signature);
        message = '';
      }
    }
    state = next;
    // The gateway sends an empty, unavailable catalog while restarting.
    if (motion?.available !== false) {
      const priorCatalog = optionKey.get(productSelect);
      populate(productSelect,state.products);
      populate(get('course-restock-product'),state.products);
      populate(get('course-destination'),state.destinations);
      populate(get('course-address'),state.residences);
      populate(get('course-action'),state.arm_actions);
      if (get('products').open && priorCatalog !== optionKey.get(productSelect)) renderProducts();
    }
    return true;
  }

  async function refresh() {
    const started = epoch;
    const revision = speedRevision;
    try {
      const response = await fetch('/course/state',{cache:'no-store',signal:AbortSignal.timeout(6000)});
      if (!response.ok) throw Error();
      const next = await response.json();
      if (next.error || !next.task?.status || (live.has(next.task.status) && !next.task.id) ||
          typeof next.busy !== 'boolean' || !next.motion || !Array.isArray(next.products) ||
          !Array.isArray(next.destinations) || !Array.isArray(next.arm_actions)) throw Error();
      if (started === epoch && accept(next)) {
        // A poll started before a clock switch must not undo its newer response.
        if (!speedPending && revision === speedRevision) simulation = next.simulation;
        online = true;
        sampledTask = next.task.id;
        sampleTime = Date.parse(response.headers.get('Date')) / 1000;
      }
    } catch {
      if (started === epoch) online = false;
    }
    render();
    setTimeout(refresh, started === epoch ? 800 : 0);
  }

  async function post(path, input, timeout = 25000) {
    const response = await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify(input),signal:AbortSignal.timeout(timeout)});
    return {response, result:await response.json()};
  }

  async function submit(path, input) {
    if (locked || get('go').disabled) return;
    const signature = JSON.stringify([path,input]);
    const request_id = unconfirmed.get(signature) || crypto.randomUUID();
    const previous = state.task.id;
    const generation = ++epoch;
    pending = request_id;
    message = '';
    render();
    try {
      const {response,result} = await post(path, {...input, request_id});
      if (state.task.request_id === request_id) return;
      if (response.status >= 500) unconfirmed.set(signature,request_id);
      else unconfirmed.delete(signature);
      if (generation !== epoch || previous !== state.task.id) return;
      if (!response.ok || result.error) {
        message = result.error || '指令被拒绝';
      } else if (result.id && live.has(result.status) && !obsolete(result,state.task) &&
          (!result.request_id || result.request_id === request_id)) {
        accept({...state,task:result});
      } else if (result.id && result.request_id === request_id && result.status && !live.has(result.status)) {
        message = '收到历史任务回执，本次未新建任务。请核对任务记录。';
      } else {
        // Never interpret a malformed or unrelated receipt as task success.
        unconfirmed.set(signature,request_id);
        message = '等待任务状态确认，请核对任务记录。';
      }
    } catch {
      if (state.task.request_id !== request_id) {
        unconfirmed.set(signature,request_id);
        if (generation === epoch && previous === state.task.id) message = '未收到回执，请核对状态。可重试同一指令。';
      }
    } finally {
      epoch++;
      pending = null;
      render();
    }
  }

  async function stop() {
    if (stopping || !online || renderMotion()) return;
    const task = state.task;
    const input = live.has(task.status) && task.id ? {task_id:task.id} : {};
    const generation = ++epoch;
    if (voiceInput.isActive()) voiceInput.cancel();
    stopping = true;
    message = '';
    render();
    try {
      const {response,result} = await post('/course/cancel', input, 10000);
      if (generation === epoch && task.id === state.task.id && task.status === state.task.status) {
        message = response.ok && !result.error ? '已提交停止请求，等待状态确认' : result.error || '停车失败';
      }
    } catch {
      if (generation === epoch && task.id === state.task.id) message = '未收到停车回执，请检查任务状态';
    } finally {
      stopping = false;
      render();
    }
  }
  for (const b of all('[data-stop]')) b.onclick = stop;
  get('showAction').onclick = () => get('go').click();
  for (const form of forms) {
    form.addEventListener('change', render);
    form.addEventListener('submit', event => {
      event.preventDefault();
      if (locked || form.id !== activeTab) return;
      if (form.id === 'pick') {
        const mode = get('course-fulfilment').value;
        const destination = get(mode === 'delivery' ? 'course-address' : 'course-destination').value;
        submit('/course/task',{mode, product:productSelect.value, destination});
      } else if (form.id === 'nav') {
        submit('/course/task',{mode:'navigate',destination:navDestination()});
      } else {
        const action = get('course-action').value;
        const input = {action};
        if (action === 'restock' || action === 'pick') input.product = get('course-restock-product').value;
        if (action === 'manual') input.joints = {[get('course-joint').value]:get('course-angle').valueAsNumber};
        submit('/course/arm',input);
      }
    });
  }
  get('course-custom').oninput = get('course-angle').oninput = render;
  ui.canSelectLocation = fullId => !locked && locations.has(fullId) && locations.get(fullId).reachable !== false;
  ui.selectLocation = fullId => {
    if (!ui.canSelectLocation(fullId)) return false;
    targetSelect.value = fullId;
    activeTab = 'nav';
    ui.closeDialog();
    ui.leaveFullscreen();
    ui.setMode('dev');
    render();
    targetSelect.focus();
    return true;
  };
  let loadingLocations = false;
  async function loadLocations() {
    if (loadingLocations) return;
    loadingLocations = true;
    try {
      const response = await fetch('/api/district/locations',{signal:AbortSignal.timeout(5000)});
      if (!response.ok) throw Error();
      const data = await response.json();
      const placeholder = new Option('选择地点','');
      placeholder.disabled = true;
      const groups = new Map();
      const selected = targetSelect.value;
      locations.clear();
      for (const loc of data.locations) {
        locations.set(loc.location_id, loc);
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
      targetSelect.replaceChildren(placeholder,...groups.values(),new Option('输入地点名称…','custom'));
      targetSelect.value = selected === 'custom' || locations.has(selected) ? selected : '';
      render();
    } catch { setTimeout(loadLocations,5000); }
    finally { loadingLocations = false; }
  }
  ui.checkLocations = info => {
    // Codex can add or move a named point without a scene transition.
    if (info.named_locations.some(point => {
      const saved = locations.get(info.scene_id+':'+point.location_id);
      return !saved || saved.name !== point.name || saved.reachable !== point.reachable ||
        saved.position?.[0] !== point.position[0] || saved.position?.[1] !== point.position[1];
    })) loadLocations();
  };
  window.addEventListener('pagehide', () => beam?.destroy());
  render();
  refresh();
  loadLocations();
})();
