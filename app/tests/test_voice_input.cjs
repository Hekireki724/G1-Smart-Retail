// Browser tests simulate microphone samples and recognition; all commands are intercepted.
const assert = require('node:assert/strict');
const fs = require('node:fs'), path = require('node:path');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || 'playwright');
const root = path.resolve(__dirname,'..');
const legacy = process.env.G1_VOICE_LEGACY === '1';
const source = fs.readFileSync(path.join(root, legacy ? 'web/g1_chat_ui.js' : 'web/console/chat.js'),'utf8');
const chat = legacy ? '<main><aside></aside></main>' :
  fs.readFileSync(path.join(root,'web/console/index.html'),'utf8')
    .match(/<dialog id="chat-drawer"[\s\S]*?<\/dialog>/)[0]
    .replace('<dialog ', '<dialog open ').replace(' inert>', '>');
const artifacts = process.env.G1_VOICE_RESULTS || path.join(root,'runtime/verification/handsfree-voice');
fs.mkdirSync(artifacts,{recursive:true});
const until = async fn => {
  for (let i=0;i<200;i++) { if (fn()) return; await new Promise(resolve=>setTimeout(resolve,10)); }
  assert.ok(fn(),'Expected asynchronous request was not observed');
};
(async () => {
  const browser = await chromium.launch({headless:true,executablePath:process.env.PLAYWRIGHT_EXECUTABLE || undefined});
  let passed = 0;
  async function setup(options={}) {
    const page = await browser.newPage();
    const posts = [], held = [];
    await page.route('**/*',async route=>{
      const req=route.request(), url=new URL(req.url());
      if(url.pathname==='/') return route.fulfill({contentType:'text/html',body:chat});
      if(req.method()==='POST') {
        posts.push({path:url.pathname,body:req.postDataJSON()});
        if(options.hold && url.pathname==='/chat/message') { held.push(route); return; }
        if(options.fail && url.pathname==='/chat/message') return route.fulfill({status:503,contentType:'application/json',body:'{"error":"offline"}'});
      }
      return route.fulfill({contentType:'application/json',body:JSON.stringify(url.pathname==='/chat/state'
        ? {phase:'thinking',navigation:{status:'running'},messages:[]} : {accepted:true})});
    });
    await page.goto('http://localhost/');
    await page.clock.install();
    await page.evaluate(options=>{
      window.__speech=[];window.__tracks=[];window.__contexts=[];
      window.__rms=0;window.__micCalls=0;window.__constraints=null;
      class Speech {
        constructor(){window.__speech.push(this)}
        start(){this.onstart?.()}
        stop(){this.stopped=true}
        abort(){this.aborted=true;this.onend?.()}
      }
      class Audio {
        constructor(){this.state='running';window.__contexts.push(this)}
        resume(){this.state='running';return Promise.resolve()}
        close(){this.state='closed';return Promise.resolve()}
        createAnalyser(){return {fftSize:1024,getFloatTimeDomainData:data=>data.fill(window.__rms)}}
        createMediaStreamSource(){return {connect(){},disconnect(){}}}
      }
      Object.defineProperty(window,'SpeechRecognition',{configurable:true,value:options.unsupported?undefined:Speech});
      Object.defineProperty(window,'webkitSpeechRecognition',{configurable:true,value:undefined});
      Object.defineProperty(window,'AudioContext',{configurable:true,value:Audio});
      const getUserMedia=async constraints=>{
        window.__micCalls++;window.__constraints=constraints;
        if(options.denied) throw new DOMException('denied','NotAllowedError');
        if(options.delayed) await new Promise(resolve=>window.__grant=resolve);
        const track={stopped:false,stop(){this.stopped=true},addEventListener(name,fn){this[name]=fn}};
        window.__tracks.push(track);
        return {getTracks:()=>[track]};
      };
      Object.defineProperty(navigator,'mediaDevices',{configurable:true,value:{getUserMedia}});
      window.__result=(parts,index=window.__speech.length-1)=>{
        const results=parts.map(([text,final])=>Object.assign([{transcript:text}],{isFinal:final}));
        window.__speech[index].onresult?.({results});
      };
      window.__end=(index=window.__speech.length-1)=>window.__speech[index].onend?.();
      window.__error=error=>window.__speech.at(-1).onerror?.({error});
    },options);
    await page.addScriptTag({content:source});
    const start=async()=>{
      await page.locator('#voice-toggle').click();
      if(!options.denied&&!options.unsupported&&!options.delayed) await page.waitForFunction(()=>window.__speech.length>0);
    };
    const result=parts=>page.evaluate(parts=>window.__result(parts),parts);
    const rms=value=>page.evaluate(value=>window.__rms=value,value);
    return {page,posts,held,start,result,rms,tick:ms=>page.clock.runFor(ms)};
  }
  async function check(name,body) { await body();passed++;console.log('PASS '+name); }
  try {
    await check('Manual send ends a sentence despite continuous noise and keeps listening',async()=>{
      const {page,posts,start,result,rms,tick}=await setup();
      assert.equal(await page.locator('#voice-send').isDisabled(),true);
      await start();await result([['去收银台',true]]);
      await rms(.08);await tick(2500);assert.equal(posts.length,0);
      await page.locator('#voice-send').click();
      assert.equal(await page.evaluate(()=>window.__speech[0].stopped),true);
      assert.equal(await page.locator('#voice-send').isDisabled(),true);
      await page.evaluate(()=>window.__end());
      await until(()=>posts.length===1);
      await tick(3500);assert.equal(posts.length,1);
      assert.equal(posts[0].body.text,'去收银台');
      assert.equal(await page.locator('#voice-toggle').getAttribute('aria-pressed'),'true');
      assert.equal(await page.locator('#voice-send').isDisabled(),true);
      await page.close();
    });
    await check('Manual send waits for final recognition without duplicate sends',async()=>{
      const {page,posts,start,result,tick}=await setup();
      await start();await result([['去乳品',false]]);
      await page.locator('#voice-send').click();
      assert.equal(posts.length,0);
      await result([['去乳品区',true]]);
      await page.evaluate(()=>window.__end());await until(()=>posts.length===1);
      await tick(3500);assert.equal(posts.length,1);
      assert.equal(posts[0].body.text,'去乳品区');
      await page.close();
    });
    await check('On/off mode automatically sends separate sentences and preserves typed drafts',async()=>{
      const {page,posts,start,result,tick}=await setup();
      assert.equal(await page.evaluate(()=>window.__micCalls),0);
      await page.locator('#chat-input').fill('尚未发送的键盘草稿');
      await start();
      assert.equal(await page.evaluate(()=>window.__constraints.audio.echoCancellation),true);
      await result([['去收银台',true]]);
      await tick(1250);assert.equal(posts.length,0);
      await tick(100);await until(()=>posts.length===1);
      assert.deepEqual(posts[0],{path:'/chat/message',body:{text:'去收银台'}});
      assert.equal(await page.locator('#chat-input').inputValue(),'尚未发送的键盘草稿');
      assert.equal(await page.locator('#voice-toggle').getAttribute('aria-pressed'),'true');
      await result([['去收银台',true],['改去乳品区',true]]);
      await tick(1400);await until(()=>posts.length===2);
      assert.equal(posts[1].body.text,'改去乳品区');
      assert.equal(await page.evaluate(()=>window.__micCalls),1);
      await page.close();
    });
    await check('Microphone activity and short pauses keep a sentence together',async()=>{
      const {page,posts,start,result,rms,tick}=await setup();
      await start();await result([['先去饮品区',true]]);
      await rms(.08);await tick(2500);assert.equal(posts.length,0);
      await rms(0);await tick(700);assert.equal(posts.length,0);
      await result([['先去饮品区',true],['然后去收银台',true]]);
      await tick(1200);assert.equal(posts.length,0);
      await tick(150);await until(()=>posts.length===1);
      assert.equal(posts[0].body.text,'先去饮品区然后去收银台');
      await page.close();
    });
    await check('Silence finalizes interim results automatically before submission',async()=>{
      const {page,posts,start,result,tick}=await setup();
      await start();await result([['去收银',false]]);
      await tick(1400);
      assert.equal(await page.evaluate(()=>window.__speech[0].stopped),true);
      assert.equal(posts.length,0);
      await result([['去收银台前',true]]);
      await page.evaluate(()=>window.__end());
      await until(()=>posts.length===1);
      assert.equal(posts[0].body.text,'去收银台前');
      await tick(200);
      assert.equal(await page.evaluate(()=>window.__speech.length),2);
      await page.close();
    });
    await check('Unconfirmed interim text is not executed if recognition stalls',async()=>{
      const {page,posts,start,result,tick}=await setup();
      await start();await result([['先去',true],['收银',false]]);
      await tick(4500);
      assert.equal(posts.length,0);
      assert.ok((await page.locator('#chat-feed').innerText()).includes('本句未提交'));
      assert.equal(await page.locator('#voice-toggle').getAttribute('aria-pressed'),'true');
      await page.close();
    });
    await check('Browser session end reconnects without splitting a short pause',async()=>{
      const {page,posts,start,result,tick}=await setup();
      await start();await result([['去乳品区',true]]);
      await tick(500);await page.evaluate(()=>window.__end());
      await tick(200);
      assert.equal(await page.evaluate(()=>window.__speech.length),2);
      await result([['买牛奶',true]]);
      await tick(1400);await until(()=>posts.length===1);
      assert.equal(posts[0].body.text,'去乳品区买牛奶');
      await page.evaluate(()=>window.__result([['过期会话',true]],0));
      await tick(2000);assert.equal(posts.length,1);
      await page.close();
    });
    await check('Repeated recognition callbacks deduplicate; deliberate repeated sentences remain valid',async()=>{
      const {page,posts,start,result,tick}=await setup();
      await start();await result([['停一下',true]]);
      await tick(700);await result([['停一下',true]]);
      await tick(700);await until(()=>posts.length===1);
      await result([['停一下',true],['停一下',true]]);
      await tick(1400);await until(()=>posts.length===2);
      assert.deepEqual(posts.map(p=>p.body.text),['停一下','停一下']);
      await page.close();
    });
    await check('Closing mode discards pending speech, releases microphone and ignores callbacks',async()=>{
      const {page,posts,start,result,tick}=await setup();
      await start();await result([['未完成指令',true]]);
      await page.locator('#voice-toggle').click();
      await page.evaluate(()=>window.__result([['关闭后的旧指令',true]],0));
      await tick(70000);
      assert.equal(posts.length,0);
      assert.equal(await page.evaluate(()=>window.__tracks.every(t=>t.stopped)&&window.__contexts.every(c=>c.state==='closed')),true);
      assert.equal(await page.locator('#voice-toggle').getAttribute('aria-pressed'),'false');
      await page.close();
    });
    await check('Robot Stop closes voice mode and does not allow queued commands to restart motion',async()=>{
      const {page,posts,start,result,tick}=await setup();
      await start();await result([['去货架',true]]);
      await page.locator('#chat-stop').click();await until(()=>posts.length===1);
      await tick(3000);
      assert.deepEqual(posts,[{path:'/chat/stop',body:{}}]);
      assert.equal(await page.locator('#voice-toggle').getAttribute('aria-pressed'),'false');
      await page.close();
    });
    await check('Submission failure is surfaced and never blindly retried',async()=>{
      const {page,posts,start,result,tick}=await setup({fail:true});
      await start();await result([['去收银台',true]]);
      await tick(1400);await until(()=>posts.length===1);
      await page.waitForFunction(()=>document.querySelector('#voice-toggle').getAttribute('aria-pressed')==='false');
      await tick(10000);assert.equal(posts.length,1);
      assert.ok((await page.locator('#chat-feed').innerText()).includes('避免重复下达'));
      await page.close();
    });
    await check('Slow HTTP submissions are serialized; turning off discards unsent queue',async()=>{
      const {page,posts,held,start,result,tick}=await setup({hold:true});
      await start();await result([['第一句',true]]);await tick(1400);await until(()=>held.length===1);
      await result([['第一句',true],['第二句',true]]);await tick(1400);
      assert.equal(posts.length,1);
      await page.locator('#voice-toggle').click();
      await held[0].fulfill({contentType:'application/json',body:'{"accepted":true}'});
      await tick(5000);assert.equal(posts.length,1);
      await page.close();
    });
    await check('Idle recognition errors reconnect automatically without a 60-second mode limit',async()=>{
      const {page,posts,start,tick}=await setup();
      await start();await tick(61000);
      assert.equal(await page.locator('#voice-toggle').getAttribute('aria-pressed'),'true');
      await page.evaluate(()=>window.__error('no-speech'));await tick(400);
      assert.equal(await page.evaluate(()=>window.__speech.length),2);
      assert.equal(posts.length,0);
      await page.close();
    });
    await check('Network retry is bounded and permission failure does not loop',async()=>{
      const {page,posts,start,tick}=await setup();
      await start();
      for(const delay of [1100,2100,4100,100]) {
        await page.evaluate(()=>window.__error('network'));
        await tick(delay);
      }
      assert.equal(await page.locator('#voice-toggle').getAttribute('aria-pressed'),'false');
      assert.equal(posts.length,0);
      await page.close();
      const denied=await setup({denied:true});
      await denied.start();
      await denied.page.waitForFunction(()=>document.querySelector('#voice-toggle').getAttribute('aria-pressed')==='false');
      assert.equal(await denied.page.evaluate(()=>window.__speech.length),0);
      assert.equal(await denied.page.locator('#chat-send').isEnabled(),true);
      await denied.page.close();
    });
    await check('Turning off during the permission prompt cleans up a late microphone grant',async()=>{
      const {page,posts,start,tick}=await setup({delayed:true});
      await start();await page.locator('#voice-toggle').click();
      await page.evaluate(()=>window.__grant());
      await tick(100);
      assert.equal(await page.evaluate(()=>window.__tracks.every(t=>t.stopped)),true);
      assert.equal(await page.evaluate(()=>window.__speech.length),0);
      assert.equal(posts.length,0);
      await page.close();
    });
    await check('Typed commands still work while voice mode is on and on unsupported browsers',async()=>{
      for(const unsupported of [false,true]) {
        const {page,posts,start}=await setup({unsupported});
        if(unsupported) assert.equal(await page.locator('#voice-toggle').isDisabled(),true);
        else await start();
        await page.locator('#chat-input').fill('键盘任务');
        await page.locator('#chat-input').press('Enter');
        await until(()=>posts.length===1);
        assert.equal(posts[0].body.text,'键盘任务');
        await page.close();
      }
    });
    fs.writeFileSync(path.join(artifacts,'test_results.json'),JSON.stringify({
      passed,silence_ms:1300,microphone_samples:'simulated',speech_recognition:'simulated',
      robot_commands:'intercepted',real_microphone_tested:false
    },null,2));
    console.log(passed+' hands-free voice interaction tests passed; no robot commands sent.');
  } finally { await browser.close(); }
})().catch(error=>{console.error(error);process.exitCode=1});
