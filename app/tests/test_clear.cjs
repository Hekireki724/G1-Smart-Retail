/* Offline production UI regression. Only the fixture can receive requests. */
'use strict';
const assert = require('node:assert/strict');
const {launch,createFixture} = require('./g1_console_fixture.cjs');
const fs=require('node:fs');
const path=require('node:path');
const sampleRoot=path.join(__dirname,'../../tools/readonly/sample');
const samples=JSON.parse(fs.readFileSync(path.join(sampleRoot,'state.json')));
const out=process.env.G1_CLEAR_CAPTURE;
const reports=[];
let browser;
async function check(name,run,options={}){
  const f=await createFixture(browser,{width:1920,height:1080,...options}), p=f.page;
  p.setDefaultTimeout(9000);
  try{
    await f.open();
    await p.waitForFunction(()=>document.querySelectorAll('#course-product option').length===52 &&
      document.querySelector('#connection').dataset.online==='true' &&
      document.querySelector('#mini-map').naturalWidth>0);
    await run(f,p);
    assert.deepEqual(f.errors,[]);
    assert.deepEqual(f.posts,[]);
    reports.push(name);
    console.log('PASS',name);
  }finally{await f.close()}
}
async function regress(){
  await check('finish and mode changes preserve state, media nodes and keyboard focus',async(f,p)=>{
    assert.equal(await p.getAttribute('body','data-finish'),'clear');
    await p.selectOption('#course-fulfilment','delivery');
    await p.selectOption('#course-address',f.state.residences.at(-1).id);
    await p.click('.choose');await p.click('[data-product="course_biscuit_box"]');
    await p.evaluate(()=>{window.mediaNodes=['cam','mini-map','overhead'].map(id=>document.getElementById(id))});
    await p.focus('#finish [data-key=clear]');await p.keyboard.press('ArrowLeft');
    assert.equal(await p.getAttribute('body','data-finish'),'clear');
    await p.keyboard.press('Enter');
    assert.equal(await p.getAttribute('body','data-finish'),'mist');
    await p.evaluate(()=>{
      for(let i=0;i<12;i++)for(const key of ['solid','show','mist','dev','clear'])
        document.querySelector('[data-key='+key+']').click();
    });
    assert.equal(await p.getAttribute('body','data-finish'),'clear');
    assert.equal(await p.inputValue('#course-product'),'course_biscuit_box');
    assert.equal(await p.inputValue('#course-address'),f.state.residences.at(-1).id);
    assert(await p.evaluate(()=>mediaNodes.every(n=>n===document.getElementById(n.id))));
    assert.equal(await p.locator('.mk-indicator-pill').count(),5);
    await p.click('#layers');await p.click('.layerMenu [data-fit]');
    assert(await p.isChecked('#settings [data-fit]'));
  });
  await check('contrast and reduced-motion preferences',async(f,p)=>{
    assert.equal(await p.getAttribute('body','data-finish'),'solid');
    assert(await p.isDisabled('#finish [data-key=clear]'));
    await p.click('#mode [data-key=show]');
    assert(await p.isVisible('.presentBar [data-stop]'));
  },{forcedColors:'active',reducedMotion:'reduce'});
  await check('server telemetry, pause stops the beam, no timer drift',async(f,p)=>{
    f.state.busy=true;
    f.state.task={mode:'fetch',status:'running',stage:'picking',started_at:100,id:'order-P',product:'course_biscuit_box',measurements:[{wall_time:106}]};
    f.routes['/course/state']=r=>r.fulfill({json:f.state,headers:{Date:new Date(106000).toUTCString()}});
    await p.waitForSelector('.mk-beam',{state:'attached'});
    await p.waitForFunction(()=>document.querySelector('#elapsed').textContent==='00:00:06');
    await p.click('#finish [data-key=mist]');await p.click('#mode [data-key=show]');
    f.state.task.paused=true;
    await p.waitForSelector('.mk-beam',{state:'detached'});
    assert(await p.isEnabled('.presentBar [data-stop]'));
    await p.waitForTimeout(1200);
    assert.equal(await p.textContent('#elapsed'),'00:00:06');
  });
}
async function capture(){
  const folder=path.resolve(out);
  fs.mkdirSync(folder,{recursive:true});
  const inputs=process.env.G1_DETECTION_DIR||path.join(__dirname,'../../evidence/clear/detection');
  const detections=JSON.parse(fs.readFileSync(path.join(inputs,'manifest.json'))).samples;
  const archived=path.join(__dirname,'../../evidence');
  const pictures=[];
  async function session(run,opts={}){
    const {data=detections[0],view,order,...settings}=opts;
    const f=await createFixture(browser,{width:1920,height:1080,...settings}),p=f.page;
    p.setDefaultTimeout(10000);
    const paths=[];
    try{
      if(order){
        const record=JSON.parse(fs.readFileSync(path.join(archived,'5a6c1d33a3104507a70e28193cd62352/result.json')));
        const capture=record.measurements.find(x=>x.stage==='grasped');
        f.state.task={id:record.id,status:'running',stage:'grasped',mode:record.mode,
          destination:record.destination,product:record.product,started_at:record.started_at,
          measurements:[{wall_time:capture.wall_time,stage:capture.stage}]};
        f.state.arm.held=capture.arm.held;f.state.arm.product_id=record.product;f.state.busy=true;f.state.motion.mode='locked';
        f.routes['/course/state']=r=>r.fulfill({json:f.state,headers:{Date:new Date(capture.wall_time*1000).toUTCString()}});
      }
      // One immutable camera response. No invented frame counter, simulated FPS or time.
      for(const [routeName,filename] of [['/overhead',view?path.join(archived,view):path.join(sampleRoot,'overhead.jpg')],['/camera',path.join(inputs,data.result)]]){
        const body=fs.readFileSync(filename);
        const seq=routeName==='/camera'?data.id:'replay-still';
        const headers={'X-Frame-Sequence':seq,'ETag':'"'+seq+'"','X-Frame-Tier':'native','X-Frame-Age':'0'};
        if(routeName==='/camera'){
          headers['X-G1-Detection']=data.header;
          if(data.stamp_s!=null)headers['X-Gazebo-Sim-Time']=String(data.stamp_s);
        }
        f.routes[routeName]=async route=>{
          if(f.counts[routeName]>1)return;
          return route.fulfill({contentType:filename.endsWith('.png')?'image/png':'image/jpeg',body,headers});
        };
      }
      await f.open();
      await p.waitForFunction(()=>['overhead','cam','mini-map'].every(id=>document.getElementById(id).naturalWidth>0)
        && document.querySelectorAll('#course-product option').length===52 &&
        document.querySelector('#connection').dataset.online==='true');
      await p.evaluate(()=>document.fonts.ready);
      // Clearly mark the browser fixture. Never modify camera pixels or detected results.
      await p.addStyleTag({content:'#connection span{font-size:0!important} #connection span:after{content:"离线回放";font-size:12px} #connection i{background:#ba6606!important}'});
      const shoot=async(name,fullPage=false)=>{
        await p.mouse.move(1,1);await p.waitForTimeout(380);
        const fields=await p.evaluate(()=>({stale:['cam','overhead','mini-map'].filter(id=>document.getElementById(id).dataset.stale==='true'),
          mode:document.body.classList.contains('show')?'show':'dev',material:document.body.dataset.finish,
          camera:document.getElementById('cam').dataset.frameSequence,vision:document.getElementById('miniEye').dataset.vision}));
        assert.deepEqual(fields.stale,[],name);
        if(!settings.web){
          assert.equal(fields.camera,data.id);
          assert.equal(fields.vision,(data.products.length+data.people.length)?'found':'empty');
        }
        await p.screenshot({path:path.join(folder,name+'.png'),fullPage});
        pictures.push({name,...fields,view:view||'shopping-20261130/shelf-grasp.jpg'});paths.push(name);
      };
      await run(p,shoot,f);
      assert.deepEqual(f.posts,[]);assert.deepEqual(f.errors,[]);
      console.log('CAPTURE',paths.join(' '));
    }finally{await f.close()}
  }
  if(process.env.G1_PREVIOUS_WEB) await session(async(p,shot)=>shot('before'),{web:process.env.G1_PREVIOUS_WEB});
  await session(async(p,shot)=>{
    await shot('clear');await p.click('#finish [data-key=mist]');await shot('mist');
    await p.click('#finish [data-key=solid]');await shot('solid');
  });
  await session(async(p,shot)=>{
    await p.click('#mode [data-key=show]');await shot('show');
    await p.click('#layers');await shot('layers');
  },{view:'market-v2/native/local/local.png'});
  await session(async(p,shot)=>{
    await p.click('#miniMap .floatTop');await shot('map');
    await p.click('.coords');await p.fill('#place-filter','电梯');await shot('places');
  });
  await session(async(p,shot,f)=>{
    await p.click('.choose');await shot('products');await p.click('[data-product=course_detergent]');
    await p.selectOption('#course-fulfilment','delivery');await p.selectOption('#course-address',f.state.residences.at(-1).id);
    await shot('delivery');
  });
  await session(async(p,shot,f)=>{
    await p.click('[data-tab=nav]');const x=f.locations.locations.find(x=>x.name.includes('咖啡')&&x.reachable);
    if(x)await p.selectOption('#course-target',x.location_id);
    await shot('nav');await p.click('[data-tab=arm]');await p.selectOption('#course-action','manual');await shot('arm');
  });
  for(const dialog of ['district','settings','recovery','chat-drawer'])
    await session(async(p,shot)=>{await p.click('[data-open="'+dialog+'"]');await shot(dialog)});
  await session(async(p,shot)=>{
    await shot('progress');await p.click('#inspect');await shot('records');await p.keyboard.press('Escape');
    await p.click('[data-key=show]');await shot('show-running');
  },{order:true,view:'arm-posture-review/5a6c1d33a3104507a70e28193cd62352/lift.jpg'});
  await session(async(p,shot)=>{await shot('phone',true);await p.click('#miniEye .floatTop');await shot('phone-head')},{width:390,height:844});
  for(const data of detections) await session(async(p,shot)=>{
    if(data.products.length){
      await p.click('.choose');await p.click('[data-product="'+data.products.find(x=>!x.id.endsWith('_2')).id+'"]');
    }
    await shot(data.id+'-ui');await p.click('#miniEye .floatTop');await shot(data.id+'-detail');
  },{data,view:data.id==='DET-03'?'street-traffic/outdoor.jpg':'market-v2/native/local/local.png'});
  fs.writeFileSync(path.join(folder,'shots.json'),JSON.stringify({pictures,errors:[],posts:[],type:'Offline UI fixture; independently recorded Gazebo samples'},null,2));
}
(async()=>{
  browser=await launch();
  try{
    if(out)await capture();
    else await regress();
  }finally{await browser.close()}
})().catch(error=>{console.error(error);process.exitCode=1});
