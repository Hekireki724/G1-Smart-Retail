/* Run with Node + Playwright. No sockets to ROS, Gazebo, the web gateway or Codex. */
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {launch, createFixture} = require('./g1_console_fixture.cjs');

const out = process.env.G1_UI_EVIDENCE;
const results = [];
const metrics = [];
let browser;
const delay = ms => new Promise(resolve=>setTimeout(resolve,ms));
async function until(check) {
  for (let n=0;n<160;n++) {
    if (check()) return;
    await delay(40);
  }
  assert.ok(check(), String(check));
}
function count(f, path) { return f.posts.filter(r=>r.path === path).length; }
async function ready(f) {
  await f.page.waitForFunction(() => document.getElementById('connection').dataset.online==='true' &&
    ['overhead','cam','mini-map'].every(id=>document.getElementById(id).dataset.stale === 'false') &&
    document.querySelectorAll('#course-product option').length === 52 &&
    document.querySelectorAll('#location-table tbody tr').length > 0);
}
async function screenshot(page, name, fullPage=false) {
  if (!out) return;
  await page.evaluate(()=>document.fonts.ready);
  await page.waitForTimeout(720);
  await page.screenshot({path:path.join(out,name+'.png'), fullPage});
}
async function check(name, test, options={}) {
  const f = await createFixture(browser,options);
  const p = f.page;
  try {
    await f.open(options.route || '/');
    if (!options.route) await ready(f);
    await test(f,p);
    assert.deepEqual(f.errors,[]);
    console.log('PASS',name);
    results.push({name,posts:f.posts.map(r=>r.path)});
  } catch (error) {
    console.error('FAIL',name,f.errors,f.posts.map(r=>r.path),await p.locator('body').innerText().catch(()=>null));
    throw error;
  } finally { await f.close(); }
}
const atStatus = (p,status) => p.waitForSelector('#course-phase[data-state="'+status+'"]',{state:'attached'});
const atText = (p,selector,text) => p.waitForFunction(([s,t])=>document.querySelector(s)?.textContent.includes(t),[selector,text]);
const running = {id:'order0001',request_id:'request1',product:'course_dish_soap',destination:'course_delivery',
  mode:'fetch',status:'running',stage:'picking',started_at:100,measurements:[],detail:'核实相机定位、双掌夹持和商品离架'};

async function layouts() {
  for (const [width,height] of [[1366,768],[1920,1080],[390,844],[960,720],[526,760],[320,650]]) {
    await check('layout '+width+'x'+height,async(f,p)=>{
      const capture = [1366,1920,390].includes(width);
      const suffix = '-'+width+'x'+height;
      const measure = async () => {
        const data = await p.evaluate(()=>{
          const bounds = s=>document.querySelector(s).getBoundingClientRect();
          const image = bounds('#overhead'), cam = bounds('#miniEye'), map = bounds('#miniMap');
          const clock = bounds('.simClock');
          const clockClear = ['.telemetry','#miniEye','#miniMap','.views','.utility','.zoom','.presentBar'].every(s=>{
            const r = bounds(s);
            return !r.width || clock.left >= r.right || clock.right <= r.left || clock.top >= r.bottom || clock.bottom <= r.top;
          });
          const w = Math.min(image.width, image.height * 4/3);
          return {width:innerWidth,overflow:document.documentElement.scrollWidth-innerWidth,
            clockClear:clockClear && clock.width>0 && clock.right<=innerWidth && clock.top>=0,
            main_frame_width:Math.round(w),sensors_separate:cam.right<=map.left || cam.bottom<=map.top,sidebar_overflow:
              document.querySelector('aside').scrollHeight-document.querySelector('aside').clientHeight};
        });
        assert.equal(data.overflow,0);
        assert.ok(data.clockClear);
        assert.ok(data.sensors_separate);
        return data;
      };
      const debug = await measure();
      if (width>=1366) assert.equal(debug.sidebar_overflow,0);
      if (capture) {
        await screenshot(p,'debug'+suffix);
        if (width===390) await screenshot(p,'debug'+suffix+'-full',true);
      }
      await p.click('[data-key=show]');
      assert.ok(await p.isHidden('aside'));
      assert.ok(await p.isVisible('.presentBar [data-stop]'));
      const show = await measure();
      assert.ok(show.main_frame_width>=debug.main_frame_width);
      if (capture) await screenshot(p,'show'+suffix);
      metrics.push({debug,show});
      await p.click('[data-key=dev]');
      assert.deepEqual(f.posts,[]);
    },{width,height});
  }
}
async function simulationSpeed() {
  const one = '#simulation-speed [data-key="1"]', three = '#simulation-speed [data-key="3"]';
  await check('simulation target and measured speed stay independent during a running order',async(f,p)=>{
    // Older gateways and offline replays have no simulation field.
    assert.equal(await p.locator('#simulation-speed button:disabled').count(),2);
    f.state.simulation = {target:1,measured:.82};
    f.state.task = {...running};
    f.state.busy = true;
    await atStatus(p,'running');
    await atText(p,'#speed-measured','实测 0.82×');
    await p.click(one);
    await p.keyboard.press('ArrowRight');
    assert.ok(await p.locator(three).evaluate(el=>el===document.activeElement));
    assert.deepEqual(f.posts,[]);
    let pending;
    f.routes['/course/speed'] = route=>{pending=route};
    await p.keyboard.press('Enter');
    await until(()=>pending);
    assert.equal(await p.locator('#simulation-speed button:disabled').count(),2);
    assert.equal(await p.getAttribute(one,'aria-pressed'),'true');
    assert.ok(await p.isEnabled('#course-stop'));
    let stale;
    f.routes['/course/state'] = route=>{stale=route};
    await until(()=>stale);
    f.state.task.stage = 'carrying';
    const previous = structuredClone(f.state);
    f.state.simulation = {target:3,measured:null};
    await pending.fulfill({json:{simulation:f.state.simulation}});
    await p.waitForSelector(three+'[aria-pressed=true]');
    assert.equal(await p.textContent('#speed-measured'),'实测 —');
    delete f.routes['/course/state'];
    await stale.fulfill({json:previous});
    await atText(p,'#job-stage','搬运商品');
    assert.equal(await p.getAttribute(three,'aria-pressed'),'true');
    f.state.simulation.measured = 1.05;
    await atText(p,'#speed-measured','实测 1.05×');
    await p.click('#mode [data-key=show]');
    assert.ok(await p.isVisible('.presentBar [data-stop]:enabled'));
    assert.equal(await p.getAttribute(three,'aria-pressed'),'true');
    f.routes['/course/speed'] = route=>{
      f.state.simulation={target:1,measured:.96};
      return route.fulfill({json:{simulation:f.state.simulation}});
    };
    await p.click(one);
    await p.waitForSelector(one+'[aria-pressed=true]');
    assert.deepEqual(f.posts,[3,1].map(factor=>({path:'/course/speed',body:{factor}})));
  });
  await check('simulation clock refuses unavailable data and does not retry failed requests',async(f,p)=>{
    f.state.simulation = {target:1,measured:1};
    await p.waitForSelector(one+'[aria-pressed=true]');
    f.routes['/course/speed'] = route=>route.fulfill({status:409,json:{error:'暂不可切换'}});
    await p.click(three);
    await atText(p,'#toast','暂不可切换');
    await p.waitForSelector(one+'[aria-pressed=true]');
    f.routes['/course/state'] = route=>route.fulfill({status:503,json:{}});
    await atStatus(p,'offline');
    assert.equal(await p.locator('#simulation-speed button:disabled').count(),2);
    assert.equal(await p.textContent('#speed-measured'),'实测 —');
    assert.deepEqual(f.posts,[{path:'/course/speed',body:{factor:3}}]);
  });
}
async function views() {
  await check('single media nodes, mode switching, layers, fullscreen and Esc',async(f,p)=>{
    await p.evaluate(()=>{
      window.originalViews = ['overhead','cam','mini-map'].map(id=>document.getElementById(id));
      for (let i=0;i<20;i++) {
        document.querySelector('[data-key=show]').click();
        document.querySelector('[data-key=dev]').click();
      }
    });
    await p.click('#layers');
    await p.click('.layerMenu [data-flag=miniEye]');
    assert.ok(await p.isHidden('#miniEye'));
    await p.click('.layerMenu [data-flag=miniEye]');
    await p.keyboard.press('Escape');
    await p.click('#full');
    await p.waitForSelector('body.full');
    await p.click('#miniEye .floatTop');
    await p.waitForSelector('#miniEye.expanded');
    await screenshot(p,'head-fullscreen');
    await p.keyboard.press('Escape');
    assert.ok(await p.isVisible('body.full'));
    assert.equal(await p.locator('.expanded').count(),0);
    await p.keyboard.press('Escape');
    await p.waitForSelector('body:not(.full)');
    assert.equal(await p.locator('.mk-indicator-pill').count(),6);
    assert.equal(await p.locator('.mk-prism-light').count(),1);
    assert.ok(await p.evaluate(()=>originalViews.every(el=>el===document.getElementById(el.id))));
    assert.deepEqual(f.posts,[]);
    // Hold exactly one request per feed through another layout change.
    const held = [];
    for (const key of ['/overhead','/camera','/chat/map.png']) f.routes[key]=r=>held.push(r);
    await until(()=>held.length>=3);
    await p.click('[data-key=show]');
    await p.waitForTimeout(1700);
    assert.equal(held.length,3);
    assert.equal(new Set(held.map(r=>new URL(r.request().url()).pathname)).size,3);
    assert.deepEqual(f.posts,[]);
  });
  await check('camera gestures, follow and Home with the original pose queue',async(f,p)=>{
    const pose = async action=>{
      const n=f.posts.length;
      await action();
      await until(()=>f.posts.length>n);
      assert.equal(f.posts.at(-1).path,'/pose');
      return f.posts.at(-1).body;
    };
    assert.equal((await pose(()=>p.click('[data-key=robot]'))).radius,4.5);
    assert.equal((await pose(()=>p.click('[data-key=hands]'))).radius,2);
    assert.equal((await pose(()=>p.click('[data-key=top]'))).el,1.56);
    assert.deepEqual((await pose(()=>p.click('[data-key=overview]'))).target,f.district.camera.target);
    await p.focus('#overhead');
    const rotated=await pose(()=>p.keyboard.press('ArrowRight'));
    const moved=await pose(()=>p.keyboard.press('Shift+ArrowRight'));
    assert.notDeepEqual(rotated.target,moved.target);
    assert.equal(rotated.az,moved.az);
    const scaled=await pose(()=>p.keyboard.press('+'));
    assert.ok(scaled.radius<moved.radius);
    await p.mouse.move(390,250);
    await pose(()=>p.mouse.wheel(0,90));
    await p.mouse.down();
    await pose(()=>p.mouse.move(460,280));
    await p.mouse.up();
    const n=f.posts.length;
    await p.keyboard.press('Home');
    await until(()=>f.posts.length===n+3);
    assert.deepEqual(f.posts.at(-1).body,f.district.camera);
    assert.equal(f.posts.length,count(f,'/pose'));
  });
  await check('map click and overlapping coordinates only populate named navigation',async(f,p)=>{
    assert.equal(f.locations.locations.length,await p.locator('#course-target optgroup option').count());
    await p.click('#mini-map');
    await screenshot(p,'map');
    const points=f.map.named_locations.filter(x=>x.reachable);
    const cluster=points.filter(x=>x.position.join()===points.find(y=>points.filter(z=>z.position.join()===y.position.join()).length>1).position.join());
    const [x,y]=cluster[0].position,b=f.map.bounds_m;
    const pixel=await p.locator('#mini-map').evaluate((img,{x,y,b})=>{
      const r=img.getBoundingClientRect(),w=img.naturalWidth,h=img.naturalHeight,k=Math.min(r.width/w,r.height/h);
      return {x:r.left+(r.width-w*k)/2+w*k*(x-b.min_x)/(b.max_x-b.min_x),
        y:r.top+(r.height-h*k)/2+k*(58+(h-106)*(b.max_y-y)/(b.max_y-b.min_y))};
    },{x,y,b});
    await p.mouse.click(pixel.x,pixel.y);
    await p.waitForSelector('#places[open]');
    assert.equal(await p.locator('#location-table tbody tr:visible').count(),cluster.length);
    const choice=p.locator('#location-table tbody tr:visible').first();
    const id=await choice.getAttribute('data-id');
    await choice.locator('button').click();
    assert.equal(await p.inputValue('#course-target'),id);
    assert.ok(await p.isVisible('#nav'));
    assert.deepEqual(f.posts,[]);
    await p.click('#go');
    await until(()=>f.posts.length===1);
    assert.equal(f.posts[0].body.destination,id);
    assert.equal(f.posts[0].body.mode,'navigate');
    await atText(p,'#course-message','拦截');
  },{reducedMotion:'reduce'});
}

async function orders() {
  await check('shelf stock, checkout, running stage and immediate stop by task ID',async(f,p)=>{
    assert.equal(await p.locator('#course-product optgroup').count(),4);
    assert.equal(await p.locator('#course-address option').count(),7);
    await p.click('.choose');
    await p.fill('#product-filter','洗洁精');
    assert.equal(await p.locator('#product-list button').count(),2);
    await p.click('[data-product="course_dish_soap_2"]');
    const product=f.state.products.find(x=>x.id==='course_dish_soap_2');
    product.in_stock=false;
    await atText(p,'#course-stock','缺货');
    assert.ok(await p.isDisabled('#go'));
    product.in_stock=true;
    await p.waitForSelector('#go:enabled');
    let ack;
    f.routes['/course/task']=(route,{body})=>{
      f.state.task={...running,product:body.product,request_id:body.request_id};
      f.state.busy=true;
      ack=()=>route.fulfill({status:202,json:{...f.state.task,stage:'starting'}});
    };
    await p.evaluate(()=>{document.querySelector('#go').click();document.querySelector('#go').click()});
    await atStatus(p,'posting');
    await until(()=>ack);
    assert.equal(f.posts.length,1);
    const body=f.posts[0].body;
    assert.ok(body.request_id);
    assert.deepEqual(body,{mode:'fetch',product:product.id,destination:'course_delivery',request_id:body.request_id});
    await atText(p,'#job-stage','双掌取货');
    await ack();
    assert.equal(await p.innerText('#job-stage'),'双掌取货');
    assert.ok(await p.isDisabled('#npc-mode'));
    assert.equal(await p.locator('.mk-beam').count(),1);
    assert.ok(await p.locator('aside').evaluate(el=>el.scrollHeight===el.clientHeight));
    await screenshot(p,'running');
    await p.click('[data-key=show]');
    await screenshot(p,'show-running');
    assert.equal(f.posts.length,1);
    assert.match(await p.innerText('#showTitle'),/洗洁精.*2号货位/);
    assert.match(await p.innerText('#showInfo'),/双掌取货/);
    f.routes['/course/cancel']=route=>route.fulfill({json:{status:'stopping'}});
    await p.click('.presentBar [data-stop]');
    await until(()=>f.posts.length===2);
    assert.deepEqual(f.posts.at(-1),{path:'/course/cancel',body:{task_id:running.id}});
    await atText(p,'#showInfo','停止');
    assert.doesNotMatch(await p.innerText('#showInfo'),/已完成/);
    f.state.busy=false;
    f.state.task={...f.state.task,status:'cancelled',error:'任务已停止'};
    await atStatus(p,'cancelled');
    await p.click('[data-key=dev]');
    assert.equal(await p.inputValue('#course-product'),product.id);
    assert.equal(await p.locator('.mk-beam').count(),0);
    assert.equal(f.posts.length,2);
  });
  await check('delivery selection, lost response, idempotency and a rejected request',async(f,p)=>{
    await p.selectOption('#course-fulfilment','delivery');
    const home=f.state.residences.at(-1);
    await p.selectOption('#course-address',home.id);
    await p.click('[data-key=show]');
    assert.ok((await p.innerText('.presentBar')).includes(home.name));
    f.routes['/course/task']=route=>route.abort();
    await p.click('#showAction');
    await atText(p,'#showInfo','未收到回执');
    assert.equal(f.posts.length,1);
    assert.equal(f.posts[0].body.mode,'delivery');
    assert.equal(f.posts[0].body.destination,home.id);
    delete f.routes['/course/task'];
    await p.click('#showAction');
    await atText(p,'#showInfo','拦截');
    assert.equal(f.posts.length,2);
    assert.deepEqual(f.posts[1],f.posts[0]);
    await p.click('[data-key=dev]');
    assert.equal(await p.inputValue('#course-address'),home.id);
  });
  await check('late acknowledgements, terminal states and superseded orders',async(f,p)=>{
    let resolve;
    f.routes['/course/task']=(route,{body})=>{
      resolve=()=>route.fulfill({json:{...running,request_id:body.request_id}});
    };
    await p.click('#go');
    await until(()=>resolve);
    const newer={...running,id:'newer123',request_id:'other',started_at:200,mode:'delivery',
      destination:f.state.residences[0].id,stage:'street_delivery'};
    f.state.task=newer;
    await atText(p,'#job-id','newer');
    await resolve();
    await atText(p,'#job-stage','住宅');
    assert.equal(await p.innerText('#job-id'),'#newer123');
    f.state.task={...running,status:'success'};
    const n=f.counts['/course/state'];
    await until(()=>f.counts['/course/state']>=n+2);
    assert.equal(await p.innerText('#job-id'),'#newer123');
    f.state.task={...newer,status:'failed',error:'持货反馈丢失'};
    await atStatus(p,'failed');
    await atText(p,'#course-detail','持货反馈丢失');
    await p.click('[data-key=show]');
    await atText(p,'.presentBar','持货反馈丢失');
    f.state.task=newer;
    const m=f.counts['/course/state'];
    await until(()=>f.counts['/course/state']>=m+2);
    assert.equal(await p.innerText('#course-phase'),'未完成');
    assert.equal(f.posts.length,1);
  });
  await check('release and retraction are visible before checkout and doorstep completion',async(f,p)=>{
    for (const [mode,stage,placing,terminal] of [
      ['fetch','placing','正在放置','cancelled'],
      ['delivery','doorstep_placing','双臂放货','success']
    ]) {
      f.state.task={...running,id:mode,mode,stage,detail:'双臂对准放置区域',
        destination:mode==='fetch' ? running.destination : f.state.residences[0].id};
      Object.assign(f.state.arm,{available:true,action:'place',status:'running',phase:'place',held:true});
      await atStatus(p,'running');
      await atText(p,'#job-stage',placing);
      f.state.arm.phase='settle';
      f.state.arm.held=false;
      await atText(p,'#job-stage','已松手');
      await atText(p,'#course-detail','确认商品是否放稳');
      await atText(p,'#showInfo','正在收臂');
      await atText(p,'#record-status','正在收臂');
      assert.equal(await p.innerText('#course-phase'),'执行中');
      assert.ok(await p.isEnabled('#course-stop'));
      f.state.task.status=terminal;
      if (terminal==='success') f.state.task.stage='doorstep_released';
      await atStatus(p,terminal);
      assert.doesNotMatch(await p.textContent('#record-status'),/正在收臂/);
      assert.doesNotMatch(await p.textContent('#course-detail'),/已松手/);
    }
    assert.deepEqual(f.posts,[]);
  });
  await check('success belongs to the completed order, next destination stays visible',async(f,p)=>{
    f.state.task={...running,status:'success',stage:'placed'};
    await atStatus(p,'success');
    await p.click('[data-key=nav]');
    await p.selectOption('#course-target','custom');
    await p.fill('#course-custom','二楼咖啡休息区');
    await p.click('[data-key=show]');
    assert.match(await p.innerText('.presentBar'),/二楼咖啡休息区/);
    await p.click('#showAction');
    await until(()=>f.posts.length===1);
    assert.equal(f.posts[0].body.destination,'二楼咖啡休息区');
  });
  await check('arm joint feedback, payload, recovery confirmation and restock',async(f,p)=>{
    await p.click('[data-key=arm]');
    await p.selectOption('#course-action','manual');
    const joint='right_elbow_joint';
    await p.selectOption('#course-joint',joint);
    await atText(p,'#course-angle-state','实测');
    await p.fill('#course-angle','0.15');
    assert.deepEqual(f.posts,[]);
    assert.ok(await p.locator('aside').evaluate(el=>el.scrollHeight===el.clientHeight));
    await screenshot(p,'arm');
    await p.click('#go');
    await atText(p,'#course-message','拦截');
    assert.deepEqual(f.posts[0].body.joints,{[joint]:.15});
    assert.equal(f.posts[0].path,'/course/arm');
    await p.selectOption('#course-action','restock');
    await p.selectOption('#course-restock-product','course_milk_2');
    await p.click('#go');
    await until(()=>f.posts.length===2);
    assert.equal(f.posts[1].body.product,'course_milk_2');
    assert.equal(f.posts[1].body.action,'restock');
    await p.click('[data-open=recovery]');
    for (const action of ['spawn','posture','unstick']) {
      p.once('dialog',d=>d.dismiss());
      await p.click('[data-recovery='+action+']');
    }
    assert.equal(f.posts.length,2);
    p.once('dialog',d=>d.accept());
    await p.click('[data-recovery=posture]');
    await until(()=>f.posts.length===3);
    assert.deepEqual(f.posts[2],{path:'/course/recover',body:{action:'posture'}});
    await p.waitForSelector('[data-mode=locked]:enabled');
    p.once('dialog',d=>d.dismiss());
    await p.click('[data-mode=locked]');
    assert.ok(await p.isVisible('[data-mode=articulated][aria-pressed=true]'));
    assert.equal(f.posts.length,3);
    f.routes['/course/mode']=r=>r.fulfill({json:{id:'switch',operation:'locked',status:'running'}});
    p.once('dialog',d=>d.accept());
    await p.click('[data-mode=locked]');
    await until(()=>f.posts.length===4);
    assert.deepEqual(f.posts[3],{path:'/course/mode',body:{mode:'locked'}});
    assert.ok(await p.isVisible('[data-mode=articulated][aria-pressed=true]'));
    const prior=f.counts['/course/state'];
    await until(()=>f.counts['/course/state']>=prior+2);
    assert.ok(await p.isDisabled('[data-mode=locked]'));
    assert.ok(await p.isDisabled('[data-recovery=spawn]'));
    f.state.motion={id:'switch',operation:'locked',status:'running',available:false,busy:true};
    await atStatus(p,'motion');
    assert.ok(await p.isDisabled('#course-stop'));
    f.state.motion={id:'switch',operation:'locked',mode:'locked',busy:false,status:'success'};
    await p.waitForSelector('[data-mode=locked][aria-pressed=true]');
    await p.click('[data-key=pick]');
    assert.ok(await p.isEnabled('#go'));
    assert.equal(f.posts.length,4);
  });
}

async function linksAndRecovery() {
  await check('historical receipt does not complete or silently reissue a lost order',async(f,p)=>{
    f.routes['/course/task']=r=>r.abort();
    await p.click('#go');
    await atText(p,'#course-message','未收到回执');
    f.routes['/course/task']=(r,{body})=>r.fulfill({status:202,json:{...running,request_id:body.request_id,status:'success'}});
    await p.click('#go');
    await atText(p,'#course-message','历史任务');
    assert.equal(f.posts.length,2);
    assert.equal(f.posts[0].body.request_id,f.posts[1].body.request_id);
    assert.equal(await p.innerText('#course-phase'),'空闲');
    await p.click('#go');
    await until(()=>f.posts.length===3);
    assert.notEqual(f.posts[2].body.request_id,f.posts[0].body.request_id);
  });
  await check('202 receipt, retries and delivery stages use telemetry, not elapsed time',async(f,p)=>{
    const home=f.state.residences[0];
    await p.selectOption('#course-fulfilment','delivery');
    await p.selectOption('#course-address',home.id);
    f.routes['/course/task']=(r,{body})=>{
      f.state.task={...running,...body,stage:'starting'};
      return r.fulfill({status:202,json:f.state.task});
    };
    await p.click('#go');
    await atStatus(p,'running');
    await atText(p,'#job-stage','准备执行');
    f.state.arm.action='pick';
    f.state.arm.status='running';
    f.state.arm.phase='reacquire';
    f.state.arm.evidence={attempt:2};
    f.state.task.stage='picking';
    await atText(p,'#course-detail','第 2 次取货');
    await atText(p,'#course-detail','重新定位');
    f.state.arm.action='carry';
    f.state.arm.held=true;
    f.state.arm.product_id=f.state.task.product;
    f.state.task.stage='street_delivery';
    f.state.task.detail=home.name;
    await atText(p,'#job-stage','前往所选住宅');
    assert.equal(await p.locator('.stageList li').count(),6);
    assert.ok((await p.innerText('#grip')).includes(f.state.products[0].name));
    await screenshot(p,'delivery');
    await p.waitForTimeout(950);
    assert.equal(await p.innerText('#job-stage'),'前往所选住宅');
    await p.click('#inspect');
    assert.ok(await p.isVisible('dialog[open] [data-stop]'));
    await p.keyboard.press('Escape');
    f.state.task.status='success';
    f.state.task.stage='doorstep_released';
    f.state.arm.held=false;
    await atStatus(p,'success');
    assert.equal(f.posts.length,1);
  });
  await check('recovery actions have independent payloads and do not relabel the mode',async(f,p)=>{
    f.routes['/course/recover']=(r,{body})=>{
      f.state.motion={id:body.action,operation:body.action,mode:'articulated',busy:false,status:'success'};
      return r.fulfill({status:202,json:f.state.motion});
    };
    for (const action of ['spawn','posture','unstick']) {
      await p.click('[data-open=recovery]');
      p.once('dialog',d=>d.accept());
      await p.click('[data-recovery='+action+']');
      await p.waitForSelector('#recovery:not([open])',{state:'attached'});
      await p.waitForSelector('[data-mode=locked]:enabled');
    }
    assert.deepEqual(f.posts,['spawn','posture','unstick'].map(action=>({path:'/course/recover',body:{action}})));
  });
  await check('disconnect, blocked controls, fresh frames, no command on reconnect',async(f,p)=>{
    f.state.task={...running};
    await atStatus(p,'running');
    const unavailable=r=>r.fulfill({status:503,json:{error:'test offline'}});
    f.routes['/course/state']=f.routes['/camera']=f.routes['/overhead']=f.routes['/chat/map.png']=unavailable;
    await atStatus(p,'offline');
    await p.waitForSelector('#scene-status:visible');
    await p.waitForSelector('#head-status:visible');
    await p.waitForSelector('#map-status:visible');
    assert.ok(await p.isDisabled('#course-stop'));
    assert.ok(await p.isDisabled('#go'));
    assert.ok(await p.isDisabled('[data-recovery=posture]'));
    assert.equal(await p.locator('.mk-beam').count(),0);
    f.routes={};
    await ready(f);
    await atStatus(p,'running');
    assert.ok(await p.isEnabled('#course-stop'));
    for (const id of ['cam','overhead']) assert.equal(await p.locator('#'+id).count(),1);
    assert.deepEqual(f.posts,[]);
  });
  await check('stale idle cannot remove the current stop target',async(f,p)=>{
    f.state.task={...running};
    await atStatus(p,'running');
    let sent=0;
    f.routes['/course/state']=r=>r.fulfill({json:sent++?f.state:{...f.state,task:{status:'idle'}}});
    await until(()=>sent===1);
    await delay(160);
    await p.click('#course-stop');
    await until(()=>f.posts.length===1);
    assert.deepEqual(f.posts[0].body,{task_id:running.id});
    await until(()=>sent>=2);
    await atStatus(p,'running');
    assert.equal(f.posts.length,1);
  });
  await check('scene control lock, vehicle count, portal shortcut and NPC toggle',async(f,p)=>{
    f.district.npcs.push({kind:'vehicle'});
    f.district.portals[0].available=true;
    f.state.busy=true;
    await atText(p,'#npc-count','5 人 · 1 车');
    await atStatus(p,'busy');
    await p.keyboard.press('e');
    assert.deepEqual(f.posts,[]);
    assert.ok(await p.isDisabled('#npc-mode'));
    f.state.busy=false;
    await atStatus(p,'idle');
    await p.click('[data-open=district]');
    await p.keyboard.press('e');
    await until(()=>f.posts.length===1);
    assert.deepEqual(f.posts[0],{path:'/district/interact',body:{portal_id:f.district.portals[0].portal_id}});
    await p.keyboard.press('Escape');
    await p.click('#npc-mode');
    await until(()=>f.posts.length===2);
    assert.deepEqual(f.posts[1],{path:'/district/npcs',body:{enabled:false}});
  });
  await check('Codex, measurements, JSON, archived replay and image resources',async(f,p)=>{
    f.routes['/chat/message']=f.routes['/chat/stop']=r=>r.fulfill({json:{accepted:true}});
    f.chat.messages=[{role:'tool',tool:'fetch_product',status:'completed',id:1}];
    await p.click('#toggle-chat');
    await atText(p,'#chat-feed','工具已返回');
    await p.fill('#chat-input','查看机器人位置');
    await p.press('#chat-input','Enter');
    await until(()=>f.posts.length===1);
    await p.click('#chat-stop');
    await until(()=>f.posts.length===2);
    assert.deepEqual(f.posts,[{path:'/chat/message',body:{text:'查看机器人位置'}},{path:'/chat/stop',body:{}}]);
    await p.keyboard.press('Escape');
    await p.click('[data-open=records]');
    await p.click('#records details:first-of-type summary');
    await atText(p,'#course-data','product_position');
    const downloaded=p.waitForEvent('download');
    await p.click('#export');
    const file=await downloaded;
    assert.equal(JSON.parse(fs.readFileSync(await file.path())).task.status,'idle');
    const urls=await p.locator('#records a').evaluateAll(els=>els.map(a=>a.getAttribute('href')));
    assert.deepEqual(urls.sort(),['/acceptance/replay.mp4','/acceptance/result.json',
      '/acceptance/arms/articulated.jpg','/acceptance/arms/locked.jpg',
      ...['grasp.jpg','checkout.json','doorstep.jpg','delivery.json'].map(v=>'/acceptance/shopping/'+v)].sort());
    for (const url of urls) assert.ok(await p.evaluate(async u=>(await fetch(u,{method:'HEAD'})).ok,url));
  });
  await check('two changing decoded streams and original Windows verification fragment on Linux',async(f,p)=>{
    f.alternate=true;
    await p.evaluate(()=>location.hash='#verify-windows');
    await p.waitForSelector('[data-save]:enabled',{timeout:30000});
    const downloaded=p.waitForEvent('download');
    await p.click('[data-save]');
    const report=JSON.parse(fs.readFileSync(await (await downloaded).path()));
    assert.ok(report.browser_checks_passed);
    assert.equal(report.windows_verified,false);
    assert.equal(report.controls.product_kinds,26);
    if (out) fs.writeFileSync(path.join(out,'fixture-frames.json'),JSON.stringify(report,null,2)+'\n');
    assert.deepEqual(f.posts,[]);
  });
  await check('WebRTC page uses video with a single independent HTTP head stream',async(f,p)=>{
    await until(()=>f.counts['/media/config'] && f.counts['/camera']>1);
    assert.equal(await p.locator('video#overhead').count(),1);
    assert.equal(f.counts['/overhead'],undefined);
    assert.deepEqual(f.posts,[]);
  },{route:'/?video=webrtc'});
  await check('phone retains stop after scrolling and overlay changes',async(f,p)=>{
    f.state.task={...running};
    await atStatus(p,'running');
    await p.evaluate(()=>scrollTo(0,document.body.scrollHeight));
    const rect=await p.locator('.popStop').boundingBox();
    assert.ok(rect.y>=0 && rect.y+rect.height<=844);
    await p.click('.popStop');
    await until(()=>f.posts.length===1);
    assert.deepEqual(f.posts[0].body,{task_id:running.id});
  },{width:390,height:844});
}

(async()=>{
  if (out) fs.mkdirSync(out,{recursive:true});
  browser=await launch();
  try {
    await layouts();
    await simulationSpeed();
    await views();
    await orders();
    await linksAndRecovery();
    if (out) fs.writeFileSync(path.join(out,'browser.json'),JSON.stringify({
      browser:browser.version(),source:'offline browser fixtures, all requests intercepted',
      passed:results.length,checks:results,metrics
    },null,2)+'\n');
    console.log(results.length+' isolated browser checks passed');
  } finally { await browser.close(); }
})().catch(error=>{console.error(error);process.exitCode=1});
