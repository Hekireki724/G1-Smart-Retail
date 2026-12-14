// Run with a directory of replay_detection.py samples (or its merged showcase manifest).
// All camera and API calls are intercepted, including failure and old-frame injections.
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const {launch, createFixture} = require('./g1_console_fixture.cjs');
const directory = process.argv[2];
const samples = JSON.parse(fs.readFileSync(path.join(directory, 'manifest.json'))).samples;
const multi = samples.find(x => x.products.length >= 2);
const person = samples.find(x => x.people.length);
const empty = samples.find(x => !x.products.length && !x.people.length);
assert(multi && person && empty, 'Expected multi-product, person and empty samples');

async function audit(browser) {
  const f = await createFixture(browser, {width:1920, height:1080});
  const p = f.page, results = {states:[], layouts:[]};
  const pending = [];
  f.routes['/camera'] = route=>pending.push(route);
  const wait = async state => {
    await p.waitForFunction(s=>document.getElementById('miniEye').dataset.vision === s,state);
    results.states.push(state);
  };
  async function next(sample, n, opts={}) {
    for (let i=0; !pending.length && i<400; ++i) await p.waitForTimeout(10);
    assert(pending.length);
    const route = pending.shift();
    if (opts.status) return route.fulfill({status:opts.status, body:'unavailable'});
    const frame = 'probe-' + n;
    const report = {...JSON.parse(sample.header), frame, ...opts.patch};
    const headers = {'X-Frame-Sequence':frame, ETag:'"'+frame+'"', 'X-Frame-Age':String(opts.age||0)};
    if (sample.stamp_s) headers['X-Gazebo-Sim-Time']=String(sample.stamp_s);
    if (!opts.omit) headers['X-G1-Detection']=JSON.stringify(report).replace(/[^\x00-\x7f]/g,
      c=>'\\u'+c.charCodeAt(0).toString(16).padStart(4,'0'));
    const bytes = fs.readFileSync(path.join(directory,opts.patch?.error? sample.raw:sample.result));
    await route.fulfill({contentType:'image/png', body:bytes, headers});
  }
  async function checkLayout(sample, mode='contain') {
    const rect = await p.locator('#cam').evaluate((image, {mode, sample})=>{
      const style = getComputedStyle(image);
      const {width,height}=image.getBoundingClientRect();
      const canvas = document.createElement('canvas');
      canvas.width = image.naturalWidth;
      canvas.height = image.naturalHeight;
      const ctx=canvas.getContext('2d',{willReadFrequently:true});
      ctx.drawImage(image,0,0);
      const boxes=[...sample.products,...sample.people];
      const corners=boxes.map(({bbox:[x,y,x2,y2]})=>Array.from(ctx.getImageData(x,y2,1,1).data));
      const scale = Math[mode==='cover'?'max':'min'](width/canvas.width,height/canvas.height);
      const offsets = [(width-scale*canvas.width)/2,(height-scale*canvas.height)/2];
      return {mode:style.objectFit, size:[canvas.width,canvas.height], width,height,offsets,corners,
        duplicated:document.querySelectorAll('#miniEye .floatBody canvas,#miniEye .floatBody svg').length,
        overflow:document.documentElement.scrollWidth-innerWidth};
    },{mode,sample});
    assert.deepEqual(rect.size,sample.size);
    assert.equal(rect.mode,mode);
    assert.equal(rect.duplicated,0);
    assert(rect.width>0 && rect.height>0 && rect.overflow<=0,JSON.stringify(rect));
    for (const [r,g,b,a] of rect.corners)
      assert(a===255 && (r===82&&g===255&&b===121 || r===255&&g===189&&b===54),JSON.stringify(rect));
    results.layouts.push(rect);
  }
  try {
    await f.open();
    await next(multi,1);
    await wait('found');
    const label = p.locator('.vision-badge'), strip = p.locator('.vision-strip');
    assert.equal(await label.innerText(),'识别 '+multi.products.length);
    await checkLayout(multi);
    await p.click('#miniEye .floatTop');
    await strip.waitFor();
    assert.match(await strip.innerText(), /Q [01]\.\d{2} · [\d.]+ m/);
    await checkLayout(multi);
    await p.locator('#cam').evaluate(image=>image.style.objectFit='cover');
    await checkLayout(multi,'cover');
    await p.locator('#cam').evaluate(image=>image.style.removeProperty('object-fit'));
    await p.setViewportSize({width:390,height:844});
    await checkLayout(multi);
    await next(person,2);
    await p.waitForFunction(()=>document.querySelector('.vision-strip').textContent.includes('行人'));
    await checkLayout(person);
    if(process.env.G1_OPTICS_SHOTS) {
      await p.screenshot({path:path.join(process.env.G1_OPTICS_SHOTS,'small.png')});
    }
    await p.setViewportSize({width:1440,height:900});
    await next(empty,3);
    await wait('empty');
    assert.match(await strip.innerText(),/未检出/);
    await next(multi,4,{patch:{frame:'probe-3'}});
    await wait('mismatch');
    await next(multi,5,{patch:{error:true}});
    await wait('error');
    await next(multi,6,{omit:true});
    await wait('missing');
    await next(multi,7,{status:503});
    await wait('offline');
    await next(multi,8,{status:502});
    await wait('service');
    await next(multi,9);
    await wait('found');
    await next(person,8);
    await wait('mismatch');
    assert.equal(await p.locator('#cam').getAttribute('data-frame-sequence'),'probe-9');
    await next(multi,10,{age:5.4});
    await wait('stale');
    await next(multi,11);
    await wait('found');
    if(process.env.G1_OPTICS_SHOTS) {
      await p.screenshot({path:path.join(process.env.G1_OPTICS_SHOTS,'large.png')});
    }
    await wait('stale');
    assert.equal(await strip.locator('.product').count(),0);
    await next(person,12);
    await wait('found');
    assert.deepEqual(f.errors,[]);
    assert.deepEqual(f.posts,[]);
    results.posts=f.posts;
    results.errors=f.errors;
    console.log(JSON.stringify(results,null,2));
  } finally { await f.close(); }
}

(async()=>{
  const browser = await launch();
  try { await audit(browser); } finally { await browser.close(); }
})().catch(error=>{ console.error(error);process.exitCode=1; });

