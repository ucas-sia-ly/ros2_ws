import {worldToScreen,screenToWorld,fit,dragPose} from './geometry.js';
const $=id=>document.getElementById(id);
const uid=()=>crypto.randomUUID ? crypto.randomUUID() : 'browser_'+Date.now()+'_'+Math.random().toString(36).slice(2);
const owner=uid();
let token='', state=null, maps=[], page='navigation', tool='view', draft=null, draftKind='goal', online=false, selected='', image=null, meta=null, imageKey='', fitKey='', drag=null, lastJob='', logTimer=0, toastTimer=0;
let view={x:0,y:0,scale:65,width:600,height:520};
const canvas=$('map-canvas'), ctx=canvas.getContext('2d');
const text=(id,value)=>{$(id).textContent=value};
const num=(v,d=2)=>typeof v==='number'&&Number.isFinite(v)?v.toFixed(d):'—';
const jobNames={plan:'路径规划',navigate:'目标导航',pose:'初始定位',session:'会话操作',save:'保存地图'};
function toast(message,error=false){clearTimeout(toastTimer);text('toast',message);$('toast').classList.toggle('error',error);$('toast').hidden=false;toastTimer=setTimeout(()=>{$('toast').hidden=true},6000)}
async function api(path,data,quiet=false){
  const abort=new AbortController(), timer=setTimeout(()=>abort.abort(),8000);
  try{
    const options={signal:abort.signal};
    if(data!==undefined){options.method='POST';options.headers={'Content-Type':'application/json','X-Console-Token':token};options.body=JSON.stringify({...data,owner})}
    const r=await fetch(path,options), result=await r.json(); if(!r.ok)throw Error(result.error||'请求失败');return result;
  }catch(e){if(!quiet)toast(e.name==='AbortError'?'连接超时，请检查小车网络':e.message,true);throw e}finally{clearTimeout(timer)}
}
function bind(id,fn){$(id).addEventListener('click',()=>Promise.resolve().then(fn).catch(()=>{}))}
async function refreshMaps(){maps=(await api('/api/maps')).maps;const previous=selected;const select=$('map-select');select.replaceChildren();
  if(state?.sessions.map.running){const o=document.createElement('option');o.value='live';o.textContent='实时建图';select.append(o)}
  for(const map of maps){const o=document.createElement('option');o.value=map.name;o.textContent=map.name;select.append(o)}
  const choices=[...select.options].map(o=>o.value);selected=choices.includes(previous)?previous:(state?.active_map&&choices.includes(state.active_map)?state.active_map:(choices.includes('room02')?'room02':choices[0]||''));select.value=selected;updateMap();renderControls();
}
function updateMap(){
  const next=selected==='live'?state?.map:maps.find(m=>m.name===selected);if(!next){meta=null;image=null;$('map-empty').hidden=false;draw();return}
  const key=selected+':'+next.version;if(key===imageKey)return;imageKey=key;
  const nextImage=new Image();nextImage.onload=()=>{if(key!==imageKey)return;image=nextImage;meta=next;$('map-empty').hidden=true;const fk=selected+':'+meta.width+':'+meta.height;if(fk!==fitKey){fitKey=fk;view=fit(meta,view)}text('map-name',selected==='live'?'实时建图':selected);text('map-summary',`${meta.width} × ${meta.height} 格 · ${num(meta.resolution,2)} 米 / 格`);draw()};nextImage.onerror=()=>{if(key===imageKey){imageKey='';toast('地图图片暂不可用',true)}};nextImage.src='/api/map.png?name='+encodeURIComponent(selected)+'&v='+encodeURIComponent(next.version);
}
function setTool(value){tool=value;for(const b of document.querySelectorAll('[data-tool]'))b.classList.toggle('active',b.dataset.tool===tool);text('tool-hint',value==='view'?'拖动平移 · 滚轮缩放':'按住并拖动，箭头方向为车头朝向');canvas.style.cursor=tool==='view'?'grab':'crosshair';if(value!=='view'){draftKind=value;draft=null;['point-x','point-y','point-yaw'].forEach(id=>$(id).value='')}text('point-title',draftKind==='pose'?'设置当前位置':'设置导航目标');text('point-help',draftKind==='pose'?'在真实位置按住拖出车头朝向，再核对激光与地图。':'在地图上拖出目标朝向。先规划，再显式执行。');renderControls();draw()}
function writeDraft(value){draft=value;text('point-title',draftKind==='pose'?'设置当前位置':'设置导航目标');$('point-x').value=num(value[0]);$('point-y').value=num(value[1]);$('point-yaw').value=num(value[2]*180/Math.PI,1);renderControls();draw()}
function mapMatches(){return selected&&selected===state?.active_map}
function renderControls(){
  const busy=!!state?.job?.running, permitted=state?.control_owner===owner&&state?.motion_enabled===true;
  const navRunning=!!state?.sessions.nav.running, mapRunning=!!state?.sessions.map.running;
  $('start-nav').disabled=!online||busy||!selected||selected==='live'||mapRunning;
  $('stop-nav').disabled=!online||busy||!navRunning;
  $('start-map').disabled=!online||busy||mapRunning||navRunning;
  $('save-map').disabled=!online||busy||!mapRunning;
  $('stop-map').disabled=!online||busy||!mapRunning;
  $('send-pose').disabled=!online||busy||!draft||draftKind!=='pose'||!mapMatches()||state?.lifecycle.amcl!=='active';
  $('plan').disabled=!online||busy||!draft||draftKind!=='goal'||!state?.ready||!mapMatches();
  $('navigate').disabled=$('plan').disabled||!permitted;
  $('enable').disabled=!online||busy||permitted||!$('acknowledged').checked||!state?.sensors.scan.healthy||!state?.sensors.odom.healthy;
  text('enable',permitted?'已允许运动 · 心跳保护中':'允许运动');
  $('start-hardware').disabled=!online||busy||!!state?.sessions.hardware.running;
  $('stop-hardware').disabled=!online||busy;
  for(const button of document.querySelectorAll('[data-drive]'))button.disabled=!online||busy||!permitted;
  text('motion-badge',permitted?'运动输出已允许':state?.motion_enabled?'运动已允许 · 其他会话':'运动输出关闭');$('motion-badge').classList.toggle('enabled',!!state?.motion_enabled);
}
function render(){
  if(!state)return;
  $('demo-banner').hidden=!state.demo;text('mode-label',state.demo?'DEMO · 无实车连接':'FOXY · 实车');
  $('connection').classList.toggle('online',online);$('connection').lastChild.textContent=online?'控制台已连接':'控制台失联';
  for(const key of ['scan','odom']){$(key+'-dot').className='dot '+(state.sensors[key].healthy?'good':'bad');$(key+'-hz').replaceChildren(document.createTextNode(num(state.sensors[key].hz,1)));const small=document.createElement('small');small.textContent=' Hz';$(key+'-hz').append(small)}
  text('scan-detail',state.sensors.scan.healthy?`${state.valid_points} 个有效点 · 最近回波 ${num(state.nearest)} 米`:'无新鲜扫描，请检查雷达状态');
  text('odom-detail',state.sensors.odom.healthy?(state.demo?'演示反馈':'真实底盘反馈')+' · 延迟 '+num(state.sensors.odom.age,3)+' 秒':'反馈缺失或故障已锁定');
  text('pose-state',state.pose?'已定位':'尚未定位');$('pose-dot').className='dot '+(state.pose?'good':'bad');text('pose-detail',state.pose?`X ${num(state.pose[0])}  Y ${num(state.pose[1])}  朝向 ${num(state.pose[2]*180/Math.PI,1)}°`:'在所选地图上设置真实位置');
  $('velocity').replaceChildren(document.createTextNode(num(Math.hypot(...state.velocity.slice(0,2)),3)));const small=document.createElement('small');small.textContent=' m/s';$('velocity').append(small);
  const mode=state.gate.mode; text('gate-detail',mode==='nav'?'导航控制中':mode==='manual'?'手动控制中':mode==='disarmed'?'门控已解除 · 无运动租约':'等待门控');$('gate-dot').className='dot '+(mode==='disarmed'?'good':mode?'bad':'');
  let reasons=state.blockers.slice();if(page==='mapping'){reasons=[];if(!state.sensors.scan.healthy)reasons.push('雷达扫描缺失或过期');if(!state.sensors.odom.healthy)reasons.push('底盘反馈缺失或过期');if(!state.sessions.map.running)reasons.push('开始建图后，地图会随实际移动更新')}
  if(selected&&selected!=='live'&&state.active_map&&selected!==state.active_map)reasons.unshift(`正在显示 ${selected}，当前导航使用 ${state.active_map}；请先启动所选地图`);
  $('issues').className='issues '+(reasons.length?'warning':'ready');text('issue-title',reasons.length?'等待检查完成':page==='mapping'?'建图数据已就绪':'定位与导航数据已就绪');text('issue-text',reasons.length?reasons[0]:(state.motion_enabled?'运动已允许，执行前请核对现场与地图。':'运动输出仍关闭。仅规划不会驱动车轮。'));
  $('issue-more').hidden=reasons.length<2;$('blockers').replaceChildren(...reasons.slice(1).map(v=>{const li=document.createElement('li');li.textContent=v;return li}));
  const j=state.job;text('job-label',j?(jobNames[j.kind]||j.kind)+(j.running?' · 进行中':j.error?' · 未完成':' · 已结束'):'尚无任务');
  if(j&&!j.running&&lastJob!==j.id){lastJob=j.id;toast(j.error||j.result?.message||j.result?.result||'任务完成',!!j.error);refreshMaps().catch(()=>{})}
  $('activity-items').replaceChildren(...state.events.slice(-5).reverse().map(v=>{const row=document.createElement('div');row.className='event';const t=document.createElement('time');t.textContent=new Date(v.time*1000).toLocaleTimeString('zh-CN',{hour12:false});const m=document.createElement('span');m.textContent=v.message;row.append(t,m);return row}));
  if(!state.events.length){const p=document.createElement('span');p.className='empty-activity';p.textContent='操作与故障记录会显示在这里。';$('activity-items').append(p)}
  const labels={hardware:'硬件驱动',map:'SLAM 建图',nav:'地图导航'};$('sessions').replaceChildren(...Object.entries(state.sessions).map(([k,v])=>{const row=document.createElement('div');row.className='session-row'+(v.running?' on':'');const a=document.createElement('span');a.textContent=labels[k];const b=document.createElement('span');b.textContent=v.running?'运行中':'未运行';row.append(a,b);return row}));
  $('lifecycle').replaceChildren(...Object.entries(state.lifecycle).map(([k,v])=>{const row=document.createElement('div');row.className='life-row'+(v==='active'?' on':'');const a=document.createElement('span');a.textContent=k;const b=document.createElement('span');b.textContent=v;row.append(a,b);return row}));text('base-status',state.base||'等待底盘反馈');
  renderControls();updateMap();draw();
}
function resize(){const r=canvas.getBoundingClientRect();if(!r.width||!r.height)return;const dpr=devicePixelRatio||1;canvas.width=Math.round(r.width*dpr);canvas.height=Math.round(r.height*dpr);view.width=r.width;view.height=r.height;if(meta)view=fit(meta,view);draw()}
function draw(){
  const dpr=devicePixelRatio||1;ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,view.width,view.height);ctx.fillStyle='#e8edf3';ctx.fillRect(0,0,view.width,view.height);
  if(image&&meta){ctx.save();ctx.translate(view.width/2,view.height/2);ctx.scale(view.scale,-view.scale);ctx.translate(-view.x,-view.y);ctx.translate(meta.origin[0],meta.origin[1]);ctx.rotate(meta.origin[2]);ctx.scale(meta.resolution,-meta.resolution);ctx.imageSmoothingEnabled=false;ctx.drawImage(image,0,-meta.height);ctx.restore()}
  const to=p=>worldToScreen(p,view);const match=selected==='live'||mapMatches();
  if(state&&match){
    const path=state.path;if(path.length>1){ctx.beginPath();path.forEach((p,i)=>{const q=to(p);i?ctx.lineTo(...q):ctx.moveTo(...q)});ctx.strokeStyle='#568fea';ctx.lineWidth=2.5;ctx.stroke()}
    ctx.fillStyle='#e89548b0';for(const p of state.laser){const q=to(p);ctx.fillRect(q[0]-1,q[1]-1,2,2)}
    if(state.pose){const [x,y,a]=state.pose;const outline=state.footprint||[[-.28,-.2],[-.28,.2],[.3,.2],[.3,-.2]];ctx.beginPath();outline.forEach(([px,py],i)=>{const p=to([x+px*Math.cos(a)-py*Math.sin(a),y+px*Math.sin(a)+py*Math.cos(a)]);i?ctx.lineTo(...p):ctx.moveTo(...p)});ctx.closePath();ctx.fillStyle='#3173dc25';ctx.fill();ctx.strokeStyle='#3c7ae3';ctx.lineWidth=1.5;ctx.stroke();arrow(state.pose,'#2d6ddb');}
  }
  if(draft)arrow(draft,draftKind==='pose'?'#ba7f32':'#2d9c82',true);
}
function arrow(p,color,dashed=false){const a=worldToScreen(p,view), end=worldToScreen([p[0]+.43*Math.cos(p[2]),p[1]+.43*Math.sin(p[2])],view);ctx.save();ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2;if(dashed)ctx.setLineDash([4,3]);ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...end);ctx.stroke();ctx.setLineDash([]);const t=Math.atan2(end[1]-a[1],end[0]-a[0]);ctx.beginPath();ctx.moveTo(...end);ctx.lineTo(end[0]-9*Math.cos(t-.45),end[1]-9*Math.sin(t-.45));ctx.lineTo(end[0]-9*Math.cos(t+.45),end[1]-9*Math.sin(t+.45));ctx.closePath();ctx.fill();ctx.beginPath();ctx.arc(a[0],a[1],5,0,2*Math.PI);ctx.fill();ctx.strokeStyle='white';ctx.lineWidth=2;ctx.stroke();ctx.restore()}
function pos(e){const r=canvas.getBoundingClientRect();return[e.clientX-r.left,e.clientY-r.top]}
canvas.addEventListener('pointerdown',e=>{if(!meta)return;canvas.setPointerCapture(e.pointerId);drag={pixel:pos(e),world:screenToWorld(pos(e),view),x:view.x,y:view.y};if(tool!=='view'){draftKind=tool;writeDraft([...drag.world,state?.pose?.[2]||0])}});
canvas.addEventListener('pointermove',e=>{const p=pos(e),w=screenToWorld(p,view);text('map-coordinate',`map · X ${num(w[0])}  Y ${num(w[1])} 米`);if(!drag)return;if(tool==='view'){view.x=drag.x-(p[0]-drag.pixel[0])/view.scale;view.y=drag.y+(p[1]-drag.pixel[1])/view.scale;draw()}else writeDraft(dragPose(drag.world,w,state?.pose?.[2]||0))});
canvas.addEventListener('pointerup',()=>{drag=null});canvas.addEventListener('pointercancel',()=>{drag=null});
canvas.addEventListener('wheel',e=>{e.preventDefault();const p=pos(e),before=screenToWorld(p,view);view.scale=Math.max(5,Math.min(1500,view.scale*(e.deltaY<0?1.13:1/1.13)));const after=screenToWorld(p,view);view.x+=before[0]-after[0];view.y+=before[1]-after[1];draw()},{passive:false});
bind('zoom-in',()=>{view.scale=Math.min(1500,view.scale*1.25);draw()});bind('zoom-out',()=>{view.scale=Math.max(5,view.scale/1.25);draw()});bind('fit-map',()=>{if(meta)view=fit(meta,view);draw()});
for(const b of document.querySelectorAll('[data-tool]'))b.addEventListener('click',()=>setTool(b.dataset.tool));
for(const id of ['point-x','point-y','point-yaw'])$(id).addEventListener('input',()=>{const values=['point-x','point-y','point-yaw'].map(k=>$(k).value);draft=values.every(v=>v.trim()!==''&&Number.isFinite(Number(v)))?[Number(values[0]),Number(values[1]),Number(values[2])*Math.PI/180]:null;renderControls();draw()});
$('acknowledged').addEventListener('change',renderControls);$('map-select').addEventListener('change',e=>{selected=e.target.value;draft=null;imageKey='';updateMap();renderControls()});
for(const b of document.querySelectorAll('[data-page]'))b.addEventListener('click',()=>{page=b.dataset.page;for(const n of document.querySelectorAll('[data-page]'))n.classList.toggle('selected',n===b);const labels={navigation:['定位与导航','核对位置，规划路径，再执行近距离目标。'],mapping:['地图构建','从实时扫描构建地图，确认后保存到地图库。'],monitor:['系统与日志','查看硬件、导航节点和最近的运行记录。']};text('page-title',labels[page][0]);text('breadcrumb',labels[page][0]);text('page-description',labels[page][1]);$('map-workspace').hidden=page==='monitor';$('monitor-workspace').hidden=page!=='monitor';document.querySelectorAll('.nav-controls').forEach(e=>e.hidden=page==='mapping');document.querySelectorAll('.mapping-controls').forEach(e=>e.hidden=page!=='mapping');if(page==='mapping'&&state?.sessions.map.running){selected='live';refreshMaps().catch(()=>{})}if(page==='monitor')loadLog();else requestAnimationFrame(resize);render()});
const job=(kind,data)=>api('/api/'+kind,data).then(()=>{toast('任务已提交');poll()});
bind('refresh-maps',refreshMaps);bind('start-nav',()=>job('session',{action:'start',name:'nav',map:selected}));bind('stop-nav',()=>job('session',{action:'stop',name:'nav'}));
bind('start-map',async()=>{await job('session',{action:'start',name:'map'});selected='live';imageKey=''});bind('stop-map',()=>job('session',{action:'stop',name:'map'}));bind('save-map',()=>job('save',{name:$('save-name').value}));
bind('start-hardware',()=>job('session',{action:'start',name:'hardware'}));bind('stop-hardware',()=>job('session',{action:'stop',name:'hardware'}));
bind('send-pose',()=>job('pose',{map:selected,pose:draft}));bind('plan',()=>job('plan',{map:selected,pose:draft}));bind('navigate',()=>job('navigate',{map:selected,pose:draft}));
bind('enable',()=>api('/api/enable',{acknowledged:$('acknowledged').checked}).then(()=>{toast('运动已允许；仍需显式执行目标或按住方向按钮');poll()}));
bind('stop',()=>api('/api/stop',{}).then(r=>{toast(r.errors?.length?'已请求停车；请检查：'+r.errors.join('；'):'已禁止运动并解除门控',!!r.errors?.length);poll()}));
async function loadLog(){try{text('log-content',(await api('/api/logs?name='+$('log-select').value)).text)}catch{}}
bind('refresh-log',loadLog);$('log-select').addEventListener('change',loadLog);
let hold=null,holdTimer=0,manualSending=false;
function release(){const old=hold;hold=null;clearInterval(holdTimer);document.querySelectorAll('[data-drive]').forEach(b=>b.classList.remove('held'));if(old)api('/api/manual',{action:'stop'},true).catch(()=>{})}
for(const b of document.querySelectorAll('[data-drive]')){b.addEventListener('pointerdown',async e=>{if(b.disabled)return;e.preventDefault();b.setPointerCapture(e.pointerId);release();const id=uid();hold={id,velocity:b.dataset.drive.split(',').map(Number)};b.classList.add('held');try{await api('/api/manual',{action:'start'});if(hold?.id!==id){api('/api/manual',{action:'stop'},true).catch(()=>{});return}const send=async()=>{if(!hold||manualSending)return;manualSending=true;try{await api('/api/manual',{action:'command',velocity:hold.velocity},true)}catch(e){release();toast(e.message,true)}finally{manualSending=false}};send();holdTimer=setInterval(send,100)}catch{release()}});b.addEventListener('pointerup',release);b.addEventListener('pointercancel',release);b.addEventListener('lostpointercapture',release)}
function leave(){release();if(token)fetch('/api/stop',{method:'POST',headers:{'Content-Type':'application/json','X-Console-Token':token},body:JSON.stringify({owner}),keepalive:true}).catch(()=>{})}
window.addEventListener('pagehide',leave);document.addEventListener('visibilitychange',()=>{if(document.hidden&&state?.control_owner===owner)leave()});window.addEventListener('blur',release);
let polling=false;
async function poll(){if(polling)return;polling=true;try{state=await api('/api/status',undefined,true);online=true;render()}catch{online=false;$('connection').classList.remove('online');$('connection').lastChild.textContent='控制台失联';text('issue-title','控制台连接中断');text('issue-text','请检查网络；运动许可不会自动恢复。');$('issues').className='issues warning';renderControls()}finally{polling=false}}
try{const b=await api('/api/bootstrap');token=b.token;await api('/api/heartbeat',{});await poll();await refreshMaps();setInterval(()=>api('/api/heartbeat',{},true).catch(()=>{}),500);setInterval(poll,500);setInterval(()=>{if(page==='monitor')loadLog()},3000)}catch{}
new ResizeObserver(resize).observe(canvas);renderControls();
