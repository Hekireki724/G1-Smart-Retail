// Replay static Gazebo images in the real web client. No HTTP server or robot connections.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {pathToFileURL} = require('node:url');
const {launch,createFixture} = require('./g1_console_fixture.cjs');
const dir = path.resolve(__dirname, '../../evidence/market-v2');
const get = name => fs.readFileSync(path.join(dir,name));
const initial = JSON.parse(get('native/local/initial_pose.json'));

async function gallery(browser) {
  const page = await browser.newPage({viewport:{width:1440,height:960}});
  const errors = [];
  page.on('pageerror',e=>errors.push(String(e)));
  await page.route('**/*',route=>route.request().url().startsWith(pathToFileURL(dir).href+'/')
    ? route.continue() : route.abort());
  await page.goto(pathToFileURL(path.join(dir,'index.html')).href);
  const list = await page.evaluate(()=>views.map(v=>v.key));
  assert.equal(list.length,18);
  for(const name of list) for(const side of ['before','after'])
    assert(fs.statSync(path.join(dir,side,name+'.png')).size>0);
  await page.locator('[data-split="0"]').click();
  assert(await page.locator('#seam').isHidden());
  await page.locator('[data-split="50"]').click();
  assert(await page.locator('#seam').isVisible());
  await page.locator('#prev').click();
  await page.evaluate(()=>Promise.all([...document.images].map(i=>i.decode())));
  assert.equal(await page.locator('#fresh').getAttribute('src'),'after/district.png');
  await page.locator('#next').click();
  await page.evaluate(()=>Promise.all([...document.images].map(i=>i.decode())));
  await page.screenshot({path:path.join(dir,'comparison.png')});
  await page.setViewportSize({width:390,height:844});
  assert(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
  assert.deepEqual(errors,[]);
  await page.close();
  return {pairs:list.length, mobile_width:390, split:true, wrap:true, errors};
}

async function replay(browser) {
  const f = await createFixture(browser,{width:1920,height:1200});
  const p = f.page, tiers = [];
  f.routes['/pose/status'] = route=>route.fulfill({json:f.poseSeq
    ? {ready:true,requested_seq:f.poseSeq,applied_seq:f.poseSeq}
    : {ready:false,requested_seq:0,initial_pose:initial}});
  for(const [key,file] of [['/overhead','native/local/display.jpg'],['/camera','after/course_detergent.jpg']]){
    const raw = get(file);
    f.routes[key] = async route=>{
      const n = f.counts[key];
      tiers.push(new URL(route.request().url()).searchParams.get('tier'));
      if(n>1) await new Promise(resolve=>setTimeout(resolve,500));
      if(p.isClosed()) return;
      return route.fulfill({contentType:'image/jpeg',body:raw,headers:{
        'X-Frame-Tier':'native','X-Frame-Sequence':'fixture-'+n,
        'ETag':'"fixture-'+n+'"','X-Observer-Pose-Seq':String(f.poseSeq)}});
    };
  }
  await f.open();
  await p.waitForFunction(()=>['overhead','cam','mini-map'].every(id=>document.getElementById(id)?.naturalWidth>0)
    && document.querySelectorAll('#course-product option').length===52);
  await p.evaluate(()=>document.fonts.ready);
  const shapes = await p.evaluate(()=>['overhead','cam','mini-map'].map(id=>{
    const img=document.getElementById(id);
    return [id,img.naturalWidth,img.naturalHeight,img.dataset.transferTier||null];
  }));
  assert.deepEqual(shapes.slice(0,2),[['overhead',2304,1728,'native'],['cam',1280,960,'native']]);
  assert.deepEqual(f.posts,[]);
  await p.evaluate(()=>{
    const label=document.createElement('span');
    label.textContent='离线回放  ·  独立机位样本  /  任务、地图状态与帧率仅供界面检查';
    label.style.cssText='position:fixed;bottom:6px;left:50%;transform:translateX(-50%);padding:4px 12px;background:#16313dfa;color:white;font:14px sans-serif;z-index:99999;border-radius:6px';
    document.body.append(label);
  });
  await p.screenshot({path:path.join(dir,'console-replay.png')});
  const post = p.waitForRequest(r=>r.method()==='POST' && new URL(r.url()).pathname==='/pose');
  await p.locator('#zoom-in').evaluate(b=>b.click());
  const view = (await post).postDataJSON();
  assert.deepEqual(view.target,initial.target);
  assert(Math.abs(view.radius-initial.radius*.9)<1e-8);
  assert.equal(view.el,initial.el);
  assert.equal(view.az,initial.az);
  assert(!tiers.includes('economy'));
  assert.deepEqual(f.posts.filter(r=>r.path!=='/pose'),[]);
  assert.deepEqual(f.errors,[]);
  await f.close();
  return {mode:'Local still replay. Mock telemetry, independently captured images. No live service.',shapes,
    full_inventory:52,first_zoom:view,unexpected_posts:0,errors:f.errors};
}
(async()=>{
  const browser = await launch();
  try {
    const data={browser:browser.version(),gpu_disabled:true,gallery:await gallery(browser),web:await replay(browser)};
    fs.writeFileSync(path.join(dir,'web-check.json'),JSON.stringify(data,null,2)+'\n');
    console.log(data);
  } finally {await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
