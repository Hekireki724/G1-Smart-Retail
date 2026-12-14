/* Same-machine comparison with fixed delivery intervals. Measures browser work
 * inside a Playwright fixture, not the Gazebo sensor rate or SSH throughput. */
'use strict';
const {launch,createFixture}=require('./g1_console_fixture.cjs');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');

async function measure(browser,web) {
  const f=await createFixture(browser,{web});
  f.alternate=true;
  try {
    await f.open();
    const p=f.page;
    await p.waitForFunction(()=>['overhead','cam'].every(id=>document.getElementById(id).dataset.frameSequence)
      && document.querySelectorAll('#course-product option').length===52);
    await p.waitForTimeout(1500);
    const results=await p.evaluate(async()=>{
      const frames={overhead:[],cam:[]}, timings=[];
      const observers=Object.entries(frames).map(([key,samples])=>{
        const observer=new MutationObserver(()=>samples.push(performance.now()));
        observer.observe(document.getElementById(key),{attributeFilter:['data-frame-sequence']});
        return observer;
      });
      const wait=ms=>new Promise(resolve=>setTimeout(resolve,ms));
      const start=performance.now();
      for (let i=0;i<30;i++) {
        await wait(185);
        const tab=['nav','arm','pick'][i%3];
        const before=performance.now();
        document.querySelector('[data-tab="'+tab+'"]').click();
        if (document.querySelector('[data-section="'+tab+'"]').hidden) throw Error('tab failed');
        await new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve)));
        timings.push(performance.now()-before);
      }
      const seconds=(performance.now()-start)/1000;
      for (const observer of observers) observer.disconnect();
      const rate=samples=>({decoded:samples.length, fps:(samples.length-1)*1000/(samples.at(-1)-samples[0])});
      timings.sort((a,b)=>a-b);
      return {seconds,overhead:rate(frames.overhead),head:rate(frames.cam),
        switches:timings.length,two_frames_ms:{median:timings[15],p95:timings[28],max:timings[29]}};
    });
    assert.deepEqual(f.errors,[]);
    assert.deepEqual(f.posts.filter(e=>e.path!=='/pose'),[]);
    results.intercepted_poses=f.posts.length;
    return results;
  } finally { await f.close(); }
}
(async()=>{
  assert(process.argv[2],'Pass the directory containing the pre-change web files');
  const browser=await launch();
  try {
    const report={browser:browser.version(),viewport:'1366x768',source:'offline replay, intercepted browser requests',
      fixture_delays_ms:{overhead:140,head:200},before:await measure(browser,path.resolve(process.argv[2])),
      after:await measure(browser,path.resolve(__dirname,'../web'))};
    console.log(JSON.stringify(report,null,2));
    if (process.env.G1_UI_EVIDENCE) fs.writeFileSync(path.join(process.env.G1_UI_EVIDENCE,'comparison.json'),JSON.stringify(report,null,2)+'\n');
  } finally { await browser.close(); }
})().catch(error=>{console.error(error);process.exitCode=1});
