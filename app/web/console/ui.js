/* Working mode, dialogs and sensor windows have no controller side effects. */
(() => {
  'use strict';
  const get = id => document.getElementById(id);
  const all = selector => Array.from(document.querySelectorAll(selector));
  const instances = [];
  const lifetime = new AbortController();
  const {signal} = lifetime;
  let expanded, toastTimer;

  function notify(message) {
    const toast = get('toast');
    toast.hidden = false;
    toast.textContent = message;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => toast.hidden = true, 2800);
  }
  function segment(id, initial, choose) {
    const root = get(id);
    const indicator = MotionKit.indicator(root, {active:initial, onSelect:({id}) => choose(id)});
    instances.push(indicator);
    // Arrow keys move focus. Only Enter / Space or an actual click can change a
    // controller mode or enqueue a camera pose.
    root.addEventListener('keydown', event => {
      if (!['ArrowLeft','ArrowRight'].includes(event.key) || event.ctrlKey ||
          event.shiftKey || event.altKey || event.metaKey) return;
      const buttons = [...root.querySelectorAll('button:enabled:not([hidden])')];
      const i = buttons.indexOf(event.target);
      if (i < 0) return;
      event.preventDefault();
      event.stopPropagation();
      const delta = event.key === 'ArrowLeft' ? -1 : 1;
      buttons[(i + delta + buttons.length) % buttons.length].focus();
    }, {signal});
    function show(key) {
      root.classList.toggle('unselected', !key);
      root.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.key === key)));
      if (key) indicator.select(key, false);
    }
    show(initial);
    return show;
  }
  function layers(open) {
    document.querySelector('.layerMenu').hidden = !open;
    get('layers').setAttribute('aria-expanded', String(open));
  }
  function collapse() {
    layers(false);
    if (!expanded) return;
    expanded.classList.remove('expanded');
    const button = expanded.querySelector('button');
    button.setAttribute('aria-expanded', 'false');
    button.focus({preventScroll:true});
    expanded = null;
    get('overlay').hidden = true;
  }
  for (const panel of all('.float')) {
    panel.addEventListener('click', e => {
      if (e.target.closest('.coords')) return;
      const same = expanded === panel;
      collapse();
      if (same) return;
      expanded = panel;
      panel.classList.add('expanded');
      panel.querySelector('button').setAttribute('aria-expanded','true');
      get('overlay').hidden = false;
    });
  }
  get('overlay').onclick = collapse;
  get('layers').onclick = () => layers(document.querySelector('.layerMenu').hidden);
  document.addEventListener('click', e => {
    if (!e.target.closest('#layers,.layerMenu')) layers(false);
    const trigger = e.target.closest('[data-open]');
    if (trigger && !trigger.disabled) openDialog(trigger.dataset.open);
  });
  document.addEventListener('change', e => {
    const flag = e.target.dataset.flag;
    if (!flag) return;
    if (expanded === get(flag)) collapse();
    get(flag).hidden = !e.target.checked;
    for (const check of all('[data-flag]')) if (check.dataset.flag === flag) check.checked = e.target.checked;
  });
  get('reduce').onchange = e => document.body.toggleAttribute('data-reduce', e.target.checked);
  // Appearance settings are purely local. Never reconnect a camera or issue
  // requests on initial load, on system appearance changes or on user choice.
  // A running gateway may still hold the previous page template in memory.
  if (get('finish')) {
    const contrast = matchMedia('(prefers-reduced-transparency: reduce), (prefers-contrast: more), (forced-colors: active)');
    const supportsGlass = CSS.supports('backdrop-filter', 'blur(1px)') ||
                          CSS.supports('-webkit-backdrop-filter', 'blur(1px)');
    const fallback = () => contrast.matches || !supportsGlass;
    const preferred = () => fallback() ? 'solid' : 'clear';
    const markFinish = segment('finish',preferred(),finish);
    function finish(key) {
      const actual = fallback() ? 'solid' : key;
      document.body.dataset.finish = actual;
      markFinish(actual);
      for (const button of get('finish').querySelectorAll('button')) {
        button.disabled = fallback() && button.dataset.key !== 'solid';
      }
    }
    finish(preferred());
    contrast.addEventListener('change', () => finish(preferred()), {signal});
    for (const input of all('[data-fit]')) {
      input.addEventListener('change', () => {
        document.body.toggleAttribute('data-fit',input.checked);
        for (const other of all('input[data-fit]')) other.checked = input.checked;
      }, {signal});
    }
  }
  const markMode = segment('mode','dev',setMode);
  function setMode(key) {
    collapse();
    document.body.classList.toggle('show', key === 'show');
    markMode(key);
  }
  function full(on) {
    collapse();
    document.body.classList.toggle('full', on);
    const button = get('full');
    button.title = on ? '退出全屏（Esc）' : '全屏场景';
    button.setAttribute('aria-label', button.title);
    button.setAttribute('aria-pressed', String(on));
  }
  function leaveFullscreen() {
    full(false);
    if (document.fullscreenElement) document.exitFullscreen().catch(() => {});
  }
  get('full').onclick = () => {
    if (document.body.classList.contains('full')) return leaveFullscreen();
    full(true);
    // Keep the in-page full view if a browser declines native fullscreen.
    if (document.fullscreenEnabled) document.documentElement.requestFullscreen().catch(() => {});
  };
  document.addEventListener('fullscreenchange', () => {
    if (!document.fullscreenElement) full(false);
  });
  document.addEventListener('keydown', e => {
    if (e.key !== 'Escape' || e.defaultPrevented || document.querySelector('dialog[open]')) return;
    if (expanded || !document.querySelector('.layerMenu').hidden) collapse();
    else if (document.body.classList.contains('full')) leaveFullscreen();
  });

  function closeDialog() {
    document.querySelector('dialog[open]')?.close();
  }
  function openDialog(id) {
    const dialog = get(id);
    if (dialog.open) return;
    closeDialog();
    dialog.showModal();
    dialog.scrollTop = 0;
    dialog.dispatchEvent(new Event('opened'));
  }
  for (const dialog of all('dialog')) {
    const close = document.createElement('button');
    close.setAttribute('aria-label', '关闭');
    close.innerHTML = '<i data-lucide="x"></i>';
    close.onclick = closeDialog;
    dialog.querySelector('.heading').append(close);
    const stop = document.createElement('button');
    stop.className = 'stop dialog-stop';
    stop.dataset.stop = '';
    stop.disabled = true;
    stop.innerHTML = '<i data-lucide="square"></i>停止任务';
    dialog.append(stop);
    dialog.onclick = event => {
      if (event.target !== dialog) return;
      const box = dialog.getBoundingClientRect();
      if (event.clientX < box.left || event.clientX > box.right ||
          event.clientY < box.top || event.clientY > box.bottom) closeDialog();
    };
  }
  lucide.createIcons();
  instances.push(MotionKit.spotlight(document.querySelector('.choose'), {tilt:0}));
  window.addEventListener('pagehide', () => {
    lifetime.abort();
    clearTimeout(toastTimer);
    instances.splice(0).forEach(instance => instance.destroy());
  }, {once:true});
  window.consoleUI = {get, all, segment, notify, openDialog, closeDialog, collapse, setMode, leaveFullscreen};
})();
