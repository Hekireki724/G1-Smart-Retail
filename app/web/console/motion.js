/* G1 UI Design Kit v1 · MotionKit indicator, beam and spotlight */
/* Motion Kit · Orbit a fine light around an existing rounded element. */
(() => {
  'use strict';
  // A standalone file can be loaded in either order. The last overlay restores positioning.
  function anchorOverlay(root) {
    const key = Symbol.for('MotionKit.anchor');
    if (!root[key]) {
      if (getComputedStyle(root).position !== 'static') return () => {};
      const original = root.getAttribute('style');
      const position = root.style.position;
      const priority = root.style.getPropertyPriority('position');
      root.style.position = 'relative';
      root[key] = {count:0, original, position, priority, anchored:root.getAttribute('style')};
    }
    const state = root[key];
    state.count++;
    return () => {
      if (--state.count) return;
      delete root[key];
      if (root.style.position !== 'relative') return;
      if (state.anchored !== root.getAttribute('style')) root.style.setProperty('position', state.position, state.priority);
      else if (state.original == null) root.removeAttribute('style');
      else root.setAttribute('style', state.original);
    };
  }
  function beam(root, {duration = 2500, width = 1.6, color = '#fff', trail = '#9e9aff',
    reverse = false, paused = false} = {}) {
    const layer = document.createElement('span');
    layer.className = 'mk-beam';
    layer.setAttribute('aria-hidden','true');
    const style = layer.style;
    style.setProperty('--mk-line', Math.max(.5, width) + 'px');
    style.setProperty('--mk-core', color);
    style.setProperty('--mk-trail', trail);
    const release = anchorOverlay(root);
    const rotor = document.createElement('span');
    rotor.className = 'mk-beam-rotor';
    layer.append(rotor);
    root.append(layer);
    const fit = new ResizeObserver(([{contentRect:{width:w,height:h}}]) => {
      const diameter = Math.ceil(Math.hypot(w,h) + 4 * width + 4);
      rotor.style.width = rotor.style.height = diameter + 'px';
    });
    fit.observe(layer);

    const animation = rotor.animate([
      {transform:'rotate(-38deg)'}, {transform:'rotate(322deg)'}
    ], {duration: Math.max(100, duration), iterations:Infinity, direction:reverse?'reverse':'normal'});
    const media = matchMedia('(prefers-reduced-motion: reduce)');
    let visible = true, disposed = false;
    function sync() {
      if (disposed) return;
      const rate = root.closest('[data-slow]') ? .4 : 1;
      if (rate !== animation.playbackRate) animation.updatePlaybackRate(rate);
      const reduced = media.matches || root.closest('[data-reduce]');
      if (paused || reduced || !visible || document.hidden) animation.pause();
      else animation.play();
    }
    // Keep the phase when changing speed or leaving the viewport.
    const observer = new IntersectionObserver(([entry]) => {
      visible = entry.isIntersecting;
      sync();
    });
    observer.observe(root);
    const flags = new MutationObserver(sync);
    for (let el = root; el; el = el.parentElement)
      flags.observe(el, {attributes:true, attributeFilter:['data-slow','data-reduce']});
    media.addEventListener('change',sync);
    document.addEventListener('visibilitychange', sync);
    sync();
    return {
      pause() { paused = true; sync(); },
      play() { paused = false; sync(); },
      destroy() {
        if (disposed) return;
        disposed = true;
        animation.cancel();
        flags.disconnect();
        fit.disconnect();
        observer.disconnect();
        media.removeEventListener('change', sync);
        document.removeEventListener('visibilitychange', sync);
        layer.remove();
        release();
      }
    };
  }
  (window.MotionKit ||= {}).beam = beam;
})();
(() => {
  'use strict';
  // Each axis is a pair of edges. The leading edge flows first. The rear
  // stays pinned, then catches up with a small overshoot. Interrupts always
  // start from the current edges, including reversals in the middle of a move.
  function liquidEdges(stage, target, paint) {
    const media = matchMedia('(prefers-reduced-motion: reduce)');
    const reduced = () => media.matches || !!stage.closest('[data-reduce]');
    const spring = u => u < 0 ? 0 : 1 - Math.exp(-15 * u) * (Math.cos(14 * u) + 15/14 * Math.sin(14 * u));
    let raf = 0, flight, edges;
    function draw(now) {
      raf = 0;
      const goal = target();
      if (!goal || reduced()) flight = null;
      if (flight) {
        flight.elapsed += Math.max(0, now - flight.last) / (stage.closest('[data-slow]') ? 2500 : 1000);
        flight.last = now;
        const { from, delays, elapsed } = flight;
        edges = goal.map((v, i) => from[i] + (v - from[i]) * spring(elapsed - delays[i]));
        if (elapsed > Math.max(...delays) + .42) flight = null;
        else raf = requestAnimationFrame(draw);
      }
      if (!flight) edges = goal;
      paint(edges);
    }
    function sync(animated = false) {
      cancelAnimationFrame(raf);
      const goal = target();
      flight = null;
      if (animated && goal && edges && !reduced()) {
        const delays = [];
        for (let i = 0; i < edges.length; i += 2) {
          const a = goal[i] - edges[i], b = goal[i + 1] - edges[i + 1];
          // Cap the extension across many rows. If one edge has already
          // arrived (or the pill is only changing size), skip its wait.
          const lag = a * b <= 0 ? 0 :
            .19 * Math.min(1, 68 / Math.max(Math.abs(a), Math.abs(b)), Math.abs(a) / 23, Math.abs(b) / 23);
          delays.push(a + b > 0 ? lag : 0, a + b > 0 ? 0 : lag);
        }
        if (goal.some((v, i) => Math.abs(v - edges[i]) >= 1)) {
          flight = { from: edges, delays, elapsed: 0, last: performance.now() };
        }
      }
      draw(performance.now());
    }
    return {
      sync, reduced,
      layout() { if (!raf) draw(performance.now()); },
      destroy() { cancelAnimationFrame(raf); }
    };
  }

  const kit = window.MotionKit ||= {};
  // Decorate an existing menu. Its children, links, focus model and routing
  // stay under the host's control. Native keyboard activation also fires click.
  kit.indicator = function indicator(root, { selector = '[data-key]', active, onSelect } = {}) {
    const pill = document.createElement('span');
    pill.className = 'mk-indicator-pill';
    pill.setAttribute('aria-hidden', 'true');
    const hadClass = root.hasAttribute('class');
    const added = ['mk-indicator'];
    if (getComputedStyle(root).position === 'static') added.push('mk-indicator-static');
    const classes = added.filter(c => !root.classList.contains(c));
    let items = [], current, disposed = false;
    const getId = item => item.getAttribute('data-key') ?? (item.id || String(items.indexOf(item)));
    const available = item => !item.matches(':disabled,[disabled],[aria-disabled=true],[hidden],[inert]');
    const motion = liquidEdges(root, () => {
      if (!current || !current.offsetWidth || !current.offsetHeight) return null;
      const { offsetLeft: x, offsetTop: y, offsetWidth: w, offsetHeight: h } = current;
      return [x, x + w, y, y + h];
    }, edges => {
      pill.hidden = !edges;
      if (!edges) return;
      const [x, right, y, bottom] = edges;
      pill.style.transform = `translate(${x}px,${y}px)`;
      pill.style.width = Math.max(1, right - x) + 'px';
      pill.style.height = Math.max(1, bottom - y) + 'px';
    });
    const observer = new ResizeObserver(motion.layout);
    function refresh() {
      if (disposed) return;
      if (current) active = getId(current);
      items = [...root.children].filter(item => item !== pill && item.matches(selector));
      root.classList.add(...classes);
      if (pill.parentNode !== root) root.append(pill);
      observer.disconnect();
      observer.observe(root);
      items.forEach(item => observer.observe(item));
      const choices = items.filter(available);
      current = choices.find(item => active != null && getId(item) === String(active))
        || choices.find(item => item.matches('[aria-current]:not([aria-current=false]),[aria-selected=true]'))
        || choices[0];
      motion.sync();
    }
    function select(id, notify = true) {
      if (disposed) return;
      const item = items.find(el => getId(el) === String(id));
      if (!item || (notify && !available(item))) return; // Telemetry can select a disabled control.
      if (item !== current) {
        current = item;
        motion.sync(true);
      }
      if (notify) {
        const detail = { effect: 'indicator', id: getId(item), label: item.getAttribute('aria-label') || item.textContent.trim() };
        root.dispatchEvent(new CustomEvent('mk:select', { detail, bubbles: true }));
        onSelect?.(detail);
      }
    }
    function click(event) {
      const item = items.find(el => el.contains(event.target));
      if (item) select(getId(item));
    }
    refresh();
    root.addEventListener('click', click);
    return {
      select, refresh,
      destroy() {
        if (disposed) return;
        disposed = true;
        root.removeEventListener('click', click);
        observer.disconnect();
        motion.destroy();
        pill.remove();
        root.classList.remove(...classes);
        if (!hadClass && !root.className) root.removeAttribute('class');
      }
    };
  };

  function make(parent, tag, cls, text) {
    const el = document.createElement(tag);
    el.className = 'mk-prism' + (cls ? '-' + cls : '');
    if (text != null) el.textContent = text;
    if (tag === 'button') el.type = 'button';
    parent.append(el);
    return el;
  }
  const lights = new WeakMap();
  // A standalone file can be loaded in either order. The last overlay restores positioning.
  function anchorOverlay(root) {
    const key = Symbol.for('MotionKit.anchor');
    if (!root[key]) {
      if (getComputedStyle(root).position !== 'static') return () => {};
      const original = root.getAttribute('style');
      const position = root.style.position;
      const priority = root.style.getPropertyPriority('position');
      root.style.position = 'relative';
      root[key] = {count:0, original, position, priority, anchored:root.getAttribute('style')};
    }
    const state = root[key];
    state.count++;
    return () => {
      if (--state.count) return;
      delete root[key];
      if (root.style.position !== 'relative') return;
      if (state.anchored !== root.getAttribute('style')) root.style.setProperty('position', state.position, state.priority);
      else if (state.original == null) root.removeAttribute('style');
      else root.setAttribute('style', state.original);
    };
  }
  function spotlight(root, {tilt = 3.5} = {}) {
    lights.get(root)?.destroy();
    const release = anchorOverlay(root);
    const light = make(root, 'span', 'light');
    light.setAttribute('aria-hidden', 'true');
    const events = new AbortController();
    const {signal} = events;
    const angle = Number.isFinite(tilt) ? tilt : 3.5;

    // Composite on top of any transform supplied by the caller (including hover
    // transitions), without writing to its style or changing the transform origin.
    let turn;
    function rotate(x, y) {
      if (!angle || (!x && !y)) {
        turn?.cancel();
        turn = null;
        return;
      }
      const transform = 'perspective(95em) rotateX(' + (-y * angle) + 'deg) rotateY(' + (x * angle) + 'deg)';
      const frames = [{transform}, {transform}];
      if (!turn) {
        const effect = new KeyframeEffect(root, frames, {duration: 1, composite: 'add'});
        turn = new Animation(effect, root.ownerDocument.timeline);
        turn.currentTime = 0;
      } else turn.effect.setKeyframes(frames);
    }

    // Keep the highlight under the pointer while the glass lags slightly behind.
    // Decay is specified in elapsed time, so the response is the same at 60 and 120 Hz.
    const reduce = matchMedia('(prefers-reduced-motion: reduce)');
    const clamp = n => Math.max(-1, Math.min(1, n));
    let x = 0, z = 0, tx = 0, tz = 0, frame = 0, last = 0, over = false;
    function paint(time) {
      const slow = root.closest('[data-slow]') ? .4 : 1;
      const instant = reduce.matches || root.closest('[data-reduce]');
      const dt = Math.max(0, Math.min(64, time - last)) * slow;
      last = time;
      const alpha = instant ? 1 : 1 - Math.exp(-dt / (over ? 65 : 112));
      x += (tx - x) * alpha;
      z += (tz - z) * alpha;
      const settled = Math.abs(tx - x) + Math.abs(tz - z) < .001;
      if (settled) { x = tx; z = tz; }
      if (over) {
        light.style.setProperty('--mk-x', (x + 1) * 50 + '%');
        light.style.setProperty('--mk-y', (z + 1) * 50 + '%');
      }
      rotate(instant ? 0 : x, instant ? 0 : z);
      frame = settled ? 0 : requestAnimationFrame(paint);
      if (settled && !over) modes.disconnect();
    }
    function update() {
      if (frame || signal.aborted) return;
      last = performance.now() - 12;
      frame = requestAnimationFrame(paint);
    }
    const modes = new MutationObserver(update);
    function track(e) {
      const r = root.getBoundingClientRect();
      if (!r.width || !r.height) return;
      tx = clamp(2 * (e.clientX - r.left) / r.width - 1);
      tz = clamp(2 * (e.clientY - r.top) / r.height - 1);
      if (!over) {
        over = true;
        light.setAttribute('data-lit', '');
        for (let node = root; node; node = node.parentElement) {
          modes.observe(node, {attributeFilter: ['data-reduce', 'data-slow']});
        }
      }
      update();
    }
    function reset() {
      if (!over) return;
      over = false;
      light.removeAttribute('data-lit');
      tx = tz = 0;
      update();
    }
    root.addEventListener('pointerenter', track, {signal});
    root.addEventListener('pointermove', track, {signal});
    root.addEventListener('pointerleave', reset, {signal});
    root.addEventListener('pointercancel', reset, {signal});
    root.addEventListener('pointerup', e => { if (e.pointerType === 'touch') reset(); }, {signal});
    window.addEventListener('blur', reset, {signal});
    reduce.addEventListener('change', update, {signal});
    const api = {
      destroy() {
        if (signal.aborted) return;
        events.abort();
        modes.disconnect();
        cancelAnimationFrame(frame);
        turn?.cancel();
        light.remove();
        lights.delete(root);
        release();
      }
    };
    lights.set(root, api);
    return api;
  }
  kit.spotlight = spotlight;
})();
