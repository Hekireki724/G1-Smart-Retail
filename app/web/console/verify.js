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
