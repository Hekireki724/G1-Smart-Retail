/* Scene controls share the existing page and media connection. */
(() => {
  toolNames.navigate='地图算法导航';toolNames.get_scene='查看场景与电梯';
  document.querySelector('#chat-input').placeholder='例如：去二楼咖啡休息区，然后出门去中央斑马线。';
  const panel=document.createElement('section');panel.className='panel district-panel';
  panel.innerHTML='<div class="bar"><strong>场景与交互</strong><label><input id="npc-mode" type="checkbox" checked> 行人</label></div><div id="scene-detail" class="hint">连接场景…</div><div id="portals" class="hint"></div><div id="scene-action" class="hint"></div>';
  document.querySelector('aside').prepend(panel);
  const detail=panel.querySelector('#scene-detail'),portals=panel.querySelector('#portals'),notice=panel.querySelector('#scene-action');
  let epoch=null,state=null,busy=false,lastMissionResult=null;
  const courseBusy=()=>document.body.dataset.courseBusy==='true';
  const stages={planning:'规划路线',walking_to_portal:'走向入口 / 电梯',switching_scene:'切换场景',walking_to_destination:'前往目的地',arrived:'已到达',lease_expired:'连接中断，正在停车'};
  async function post(path,data){const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});const result=await r.json();if(!r.ok||result.error)throw Error(result.error||'交互失败');return result;}
  async function interact(p){if(busy||courseBusy())return;busy=true;notice.textContent='正在'+p.name+'，请稍候…';try{await post('/district/interact',{portal_id:p.portal_id});notice.textContent='切换完成';}catch(e){notice.textContent=e.message;}finally{busy=false;}}
  panel.querySelector('#npc-mode').onchange=async e=>{try{await post('/district/npcs',{enabled:e.target.checked});}catch(err){notice.textContent=err.message;e.target.checked=!e.target.checked;}};
  document.addEventListener('keydown',e=>{if(e.code==='KeyE'&&!['INPUT','TEXTAREA','SELECT'].includes(e.target.tagName)){const p=state?.portals.find(p=>p.available);if(p){e.preventDefault();interact(p);}}});
  async function refresh(){
    try{
      const response=await fetch('/api/district/state');if(!response.ok)throw Error('场景服务连接中…');state=await response.json();
      document.querySelector('#scene-title').textContent=state.scene_name;
      detail.textContent=state.scene_name+' · 速度上限 '+state.speed_limit.toFixed(1)+' m/s · 行人 '+state.npcs.length+' 名'+(state.transitioning?' · 正在切换…':'');
      panel.querySelector('#npc-mode').disabled=courseBusy();
      panel.querySelector('#npc-mode').checked=state.npcs_enabled;
      portals.replaceChildren();
      for(const p of state.portals){const b=document.createElement('button');b.textContent=p.name+(p.available?'（E）':' · '+(p.distance_m??'—')+' m');b.disabled=busy||courseBusy()||!p.available||state.mission.status==='running';b.style.cssText='margin:4px 4px 4px 0;opacity:'+(b.disabled?'.5':'1');b.onclick=()=>interact(p);portals.append(b);}
      if(state.mission.status==='running'){lastMissionResult=null;notice.textContent=(stages[state.mission.stage]||state.mission.stage)+' · '+(state.mission.detail||state.mission.destination?.name||'');}
      else if(!busy&&state.mission.id&&lastMissionResult!==state.mission.id+state.mission.status){lastMissionResult=state.mission.id+state.mission.status;notice.textContent=state.mission.status==='success'?'已到达 · '+state.mission.destination.name:state.mission.status==='cancelled'?'任务已停止':'导航未完成 · '+(state.mission.error||state.mission.status);}
      if(!state.transitioning&&epoch!==state.epoch){epoch=state.epoch;window.g1SceneCamera=state.camera;resetView();}
    }catch(e){detail.textContent=e.message;}
    setTimeout(refresh,1200);
  }
  refresh();
})();
