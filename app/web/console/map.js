/* The same server-rendered map is used in the monitor and enlarged views. */
(() => {
  'use strict';
  const image = document.getElementById('mini-map');
  const status = document.getElementById('map-status');
  const places = document.getElementById('places');
  const note = document.getElementById('place-note');
  const table = document.querySelector('#location-table tbody');
  const filter = document.createElement('input');
  filter.id = 'place-filter';
  filter.type = 'search';
  filter.placeholder = '按名称或编号筛选停靠点';
  filter.setAttribute('aria-label', filter.placeholder);
  note.after(filter);
  let scene = null, info = null, frameURL = '';

  function mapStatus(message) {
    status.hidden = !message;
    status.textContent = message;
    image.dataset.stale = String(Boolean(message));
  }

  function updateButtons() {
    for (const row of table.rows) {
      const button = row.querySelector('button');
      button.disabled = !info.named_locations[row.sectionRowIndex].reachable ||
        !window.consoleUI.canSelectLocation(row.dataset.id);
    }
  }

  function clearSelection() {
    const query = filter.value.trim();
    for (const row of table.rows) {
      row.removeAttribute('aria-current');
      row.hidden = row.cells[0].textContent !== query && !row.cells[1].textContent.includes(query);
    }
    if (info) note.textContent = info.scene_name + ' · Gazebo 世界坐标（米）。设为目标后，点击“开始导航”才会移动。';
  }
  filter.oninput = clearSelection;
  places.addEventListener('opened', updateButtons);
  places.addEventListener('close', () => {
    filter.value = '';
    clearSelection();
  });

  function setPlaces(data, message) {
    // Keep focus on the same row across telemetry polls.
    if (info && data && JSON.stringify(info.named_locations) === JSON.stringify(data.named_locations)) {
      info = data;
      updateButtons();
      return;
    }
    info = data;
    table.replaceChildren();
    if (!info) {
      note.textContent = message;
      return;
    }
    window.consoleUI.checkLocations(info);
    info.named_locations.forEach((point, index) => {
      const row = table.insertRow();
      row.dataset.id = info.scene_id + ':' + point.location_id;
      for (const text of [index + 1, point.name, ...point.position.map(n => n.toFixed(2))]) {
        row.insertCell().textContent = text;
      }
      const button = document.createElement('button');
      button.className = 'textAction';
      button.type = 'button';
      button.textContent = point.reachable ? '设为目标' : '不可达';
      button.setAttribute('aria-label', point.name + ' · ' + button.textContent);
      button.onclick = () => {
        if (!window.consoleUI.selectLocation(row.dataset.id)) updateButtons();
      };
      row.insertCell().append(button);
    });
    clearSelection();
    updateButtons();
  }

  image.addEventListener('click', event => {
    if (!image.closest('#miniMap.expanded')) return;
    event.stopPropagation();
    if (!status.hidden || !info || !image.naturalWidth) return;
    // Invert object-fit: contain, then g1_map.render_live_map's 58/48 px header/footer.
    const box = image.getBoundingClientRect();
    const w = image.naturalWidth, h = image.naturalHeight;
    const scale = Math.min(box.width / w, box.height / h);
    const x = (event.clientX - box.left - (box.width - scale * w) / 2) / scale;
    const y = (event.clientY - box.top - (box.height - scale * h) / 2) / scale - 58;
    const height = h - 58 - 48;
    if (x < 0 || x > w || y < 0 || y > height) return;
    const b = info.bounds_m;
    let nearest = -1, radius = Math.max(12, 14 / scale);
    info.named_locations.forEach((point, index) => {
      if (!point.reachable) return;
      const [px, py] = point.position;
      const dx = x - w * (px - b.min_x) / (b.max_x - b.min_x);
      const dy = y - height * (b.max_y - py) / (b.max_y - b.min_y);
      const distance = Math.hypot(dx, dy);
      if (distance < radius) { nearest = index; radius = distance; }
    });
    if (nearest < 0) return;
    const point = info.named_locations[nearest], row = table.rows[nearest];
    // Several independent checkout targets can share one docking coordinate.
    const samePosition = info.named_locations.filter(p => p.reachable &&
      p.position[0] === point.position[0] && p.position[1] === point.position[1]);
    const multiple = samePosition.length > 1;
    const label = multiple ? '此位置有 ' + samePosition.length + ' 个停靠点，请选择目标' : point.name;
    note.textContent = label + ' · ' + point.position.map(n => n.toFixed(2)).join(', ') + ' m';
    if (multiple) {
      for (const item of table.rows) item.hidden = !samePosition.includes(info.named_locations[item.sectionRowIndex]);
    } else {
      row.setAttribute('aria-current', 'true');
    }
    updateButtons();
    window.consoleUI.openDialog('places');
    row.scrollIntoView({block:'nearest'});
    if (!multiple) row.querySelector('button').focus({preventScroll:true});
  });

  async function poll(current, isImage) {
    if (current !== scene) return;
    try {
      const response = await fetch(isImage ? '/chat/map.png' : '/api/oracle/map', {
        cache:'no-store', signal:AbortSignal.any([current.abort.signal, AbortSignal.timeout(5500)])
      });
      if (!response.ok) throw Error();
      if (isImage) {
        const blob = await response.blob();
        if (current !== scene) return;
        const old = frameURL;
        image.src = frameURL = URL.createObjectURL(blob);
        if (old) URL.revokeObjectURL(old);
        await image.decode();
        if (current === scene) mapStatus('');
      } else {
        const data = await response.json();
        if (current !== scene) return;
        if (data.scene_id !== current.id || !Array.isArray(data.named_locations) || !data.bounds_m) throw Error();
        setPlaces(data);
      }
    } catch {
      if (current !== scene) return;
      if (isImage) mapStatus('地图已过期，正在重连…');
      else setPlaces(null, '停靠点坐标不可用，正在重试…');
    }
    if (current === scene) setTimeout(() => poll(current, isImage), isImage ? 1500 : 5000);
  }

  function updateScene(state) {
    const id = !state?.transitioning && state?.scene_id;
    if (scene && scene.id === id && scene.epoch === state.epoch) {
      updateButtons();
      return;
    }
    scene?.abort.abort();
    scene = null;
    if (frameURL) URL.revokeObjectURL(frameURL);
    frameURL = '';
    image.removeAttribute('src');
    const message = id ? '正在读取地图…' : state?.transitioning ? '场景切换中…' : '等待场景连接…';
    mapStatus(message);
    setPlaces(null, message);
    if (!id) return;
    scene = {id, epoch:state.epoch, abort:new AbortController()};
    poll(scene, true);
    poll(scene, false);
  }

  updateScene(null);
  window.consoleMap = {updateScene};
  window.addEventListener('pagehide', () => updateScene(null));
})();
