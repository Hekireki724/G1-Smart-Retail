/* Long-poll the newest displayed Gazebo sensor frame through the existing SSH tunnel. */
(() => {
  const observer = document.querySelector('#overhead');
  let closed = false;
  let pending = null;
  let sending = false;
  let poseError = '';
  let receipt = 0;
  let acceptedPose = 0;
  let checkingPose = false;

  async function checkPose() {
    if (checkingPose) return;
    checkingPose = true;
    while (receipt && !closed) {
      const expected = receipt;
      try {
        const response = await fetch('/pose/status', {cache:'no-store',signal:AbortSignal.timeout(4000)});
        if (!response.ok) throw Error('相机状态暂不可用');
        const state = await response.json();
        if (receipt !== expected) continue;
        if (state.applied_seq === expected && state.ready) {
          poseError = '';
          receipt = 0;
        } else if (state.requested_seq > expected) {
          receipt = 0;
        } else if (state.failed_seq === expected) {
          poseError = '视角未更新 · ' + state.error;
          receipt = 0;
        }
      } catch (error) {
        if (receipt === expected) poseError = error.message;
      }
      if (receipt) await new Promise(resolve => setTimeout(resolve,300));
    }
    checkingPose = false;
  }

  async function sendPose() {
    sending = true;
    while (pending && !closed) {
      const pose = pending;
      pending = null;
      acceptedPose = receipt = 0;
      try {
        const response = await fetch('/pose', {
          method: 'POST', headers: {'Content-Type': 'application/json'},
          body: JSON.stringify(pose), signal: AbortSignal.timeout(6000)
        });
        const result = await response.json();
        if (!response.ok || result.error) throw Error(result.error || '视角未更新');
        poseError = '';
        if (result.seq) {
          acceptedPose = receipt = result.seq;
          checkPose();
        }
      } catch (error) {
        poseError = '视角未更新 · ' + error.message;
      }
    }
    sending = false;
  }

  async function watch(image, status, path) {
    const vision = path === '/camera' ? window.g1HeadVision : null;
    const arrivals = [];
    const budget = path === '/overhead' ? 120 : 175;
    let previous = '', current = '', lastSequence = '';
    let tier = 'full', slow = 0, fast = 0, changed = 0, nativeBytes = 0;
    while (!closed) {
      if (document.hidden) {
        await new Promise(resolve => setTimeout(resolve, 600));
        continue;
      }
      let visionFailure = 'offline';
      try {
        const urlPath = tier === 'economy' ? path + '?tier=economy' : path;
        const started = performance.now();
        const response = await fetch(urlPath, {
          headers: previous ? {'If-None-Match': previous} : {},
          signal: AbortSignal.timeout(6500), cache: 'no-store'
        });
        if (response.status === 304) {
          status.textContent = '等待相机新帧';
          continue;
        }
        if (!response.ok) {
          if (response.status !== 503) visionFailure = 'service';
          if (path === '/camera' && response.status === 503) {
            image.style.visibility = 'hidden';
            previous = '';
            arrivals.length = 0;
            throw Error('等待 G1 头机定位');
          }
          throw Error('等待 Gazebo 相机');
        }
        const headersAt = performance.now();
        const blob = await response.blob();
        const received = performance.now();
        const sequence = response.headers.get('X-Frame-Sequence') || '';
        if (vision) {
          // Counters restart only when the observer session changes.
          const prior = /^(.*)-(\d+)$/.exec(lastSequence);
          const next = /^(.*)-(\d+)$/.exec(sequence);
          if (prior && next && prior[1] === next[1] && Number(next[2]) < Number(prior[2])) {
            vision.state('mismatch');
            await new Promise(resolve => setTimeout(resolve, 200));
            continue;
          }
        }
        const timing = performance.getEntriesByName(new URL(urlPath, location.href).href,'resource').at(-1);
        // The server may wait for a new sensor sample. Count only real payload delivery.
        const bodyMs = timing && timing.startTime >= started-2 && timing.responseEnd >= timing.responseStart
          ? timing.responseEnd-timing.responseStart : received-headersAt;
        const url = URL.createObjectURL(blob);
        image.src = url;
        try {
          await image.decode();
        } catch (error) {
          URL.revokeObjectURL(url);
          throw error;
        }
        if (current) URL.revokeObjectURL(current);
        current = url;
        image.style.visibility = 'visible';
        previous = response.headers.get('ETag') || '';
        image.dataset.frameSequence = sequence;
        const applied = Number(response.headers.get('X-Observer-Pose-Seq'));
        if (path === '/overhead') {
          image.dataset.poseSequence = applied ? String(applied) : '';
          if (acceptedPose && applied >= acceptedPose) poseError = '';
        } else {
          image.dataset.trackingEntity = response.headers.get('X-Head-Tracking-Entity') || '';
        }
        image.dataset.simTime = response.headers.get('X-Gazebo-Sim-Time') || '';
        if (vision && (!sequence || sequence !== lastSequence)) {
          const age = Number(response.headers.get('X-Frame-Age'))*1000 + performance.now() - headersAt;
          vision.frame(response.headers.get('X-G1-Detection'), {age});
        }
        const displayedTier = response.headers.get('X-Frame-Tier') || 'full';
        image.dataset.transferTier = displayedTier;
        image.dataset.downloadMs = bodyMs.toFixed(1);
        const now = performance.now();
        if (!sequence || sequence !== lastSequence) arrivals.push(now);
        lastSequence = sequence;
        while (arrivals.length > 1 && arrivals[0] < now - 3000) arrivals.shift();
        const fps = arrivals.length > 1 ? ((arrivals.length-1)*1000/(now-arrivals[0])).toFixed(1) : '—';
        status.textContent = (path === '/overhead' && poseError) ||
          `${image.naturalWidth}×${image.naturalHeight} · ${fps} 帧/秒${displayedTier === 'economy' ? ' · 省流' : ''}`;
        if (displayedTier === 'native') {
          // Local profiles retain the native sensor dimensions even during a decode spike.
          tier = 'full'; slow = fast = 0;
        } else if (tier === 'full') {
          nativeBytes = nativeBytes ? .75*nativeBytes+.25*blob.size : blob.size;
          slow = bodyMs > budget ? slow+1 : 0;
          if (slow >= 3) {
            tier = 'economy'; slow = 0; fast = 0; changed = now;
          }
        } else {
          const estimatedFullMs = bodyMs * nativeBytes / Math.max(1,blob.size);
          fast = estimatedFullMs < .7*budget ? fast+1 : 0;
          if (fast >= 6 && now-changed >= 8000) {
            tier = 'full'; slow = 0; fast = 0; changed = now;
          }
        }
        if (!previous) await new Promise(resolve => setTimeout(resolve, 230));
      } catch (error) {
        vision?.state(visionFailure);
        status.textContent = error.message + '，正在重连…';
        await new Promise(resolve => setTimeout(resolve, 750));
      }
    }
    if (current) URL.revokeObjectURL(current);
  }

  if (observer instanceof HTMLImageElement) {
    window.g1Media = {setPose(pose) {
      pending = structuredClone(pose);
      if (!sending) sendPose();
    }};
    watch(observer, document.querySelector('#os'), '/overhead');
  }
  const head = document.querySelector('#cam');
  if (head) watch(head, document.querySelector('#cs'), '/camera');
  window.addEventListener('pagehide', () => { closed = true; });
})();
