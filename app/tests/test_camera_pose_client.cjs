const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const test = require('node:test');
const script = fs.readFileSync(path.join(__dirname, '../web/camera-http.js'), 'utf8');

async function until(check) {
  for (let i=0; i<150; i++) {
    if (check()) return;
    await new Promise(resolve=>setTimeout(resolve,5));
  }
  assert.ok(check(), 'expected camera event');
}

test('a confirmed pose clears a transient status error after the image decodes', async () => {
  const status = {textContent:''};
  class Image {
    constructor() { this.style={}; this.dataset={}; this.naturalWidth=1920; this.naturalHeight=1440; }
    async decode() {}
  }
  const image = new Image();
  let frame, statusCalls=0, pagehide;
  const window = {addEventListener: (name,fn)=>{if(name==='pagehide') pagehide=fn;}};
  const fetch = async resource=>{
    if(resource==='/pose') return {ok:true,json:async()=>({seq:8})};
    if(resource==='/pose/status') {
      statusCalls++;
      if(statusCalls===1) throw Error('temporary status timeout');
      return {ok:true,json:async()=>({applied_seq:8,requested_seq:8,ready:true})};
    }
    assert.equal(resource,'/overhead');
    return new Promise(resolve=>{frame=resolve;});
  };
  function deliver(sequence, pose) {
    const headers=new Headers({'X-Frame-Sequence':String(sequence)});
    if(pose) headers.set('X-Observer-Pose-Seq',String(pose));
    const resolve=frame;
    frame=null;
    resolve({ok:true,status:200,headers,blob:async()=>new Blob(['sample'])});
  }
  vm.runInNewContext(script,{window,HTMLImageElement:Image,
    document:{querySelector:s=>({'#overhead':image,'#os':status})[s] || null},
    fetch,URL,performance,structuredClone,location:{href:'http://unconnected.test/'},AbortSignal,setTimeout});
  window.g1Media.setPose({});
  await until(()=>frame && statusCalls===1);
  deliver(1);
  await until(()=>status.textContent==='temporary status timeout');
  await until(()=>statusCalls>=2 && frame);
  deliver(2);
  await until(()=>status.textContent.includes('帧/秒') && frame);
  deliver(3,8);
  await until(()=>image.dataset.frameSequence==='3');
  assert.equal(image.dataset.poseSequence,'8');
  assert.equal(image.dataset.frameSequence,'3');
  pagehide();
});
