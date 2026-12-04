// ZH: 仅从同源只读 API 读取数据，不创建机器人控制接口。
// EN: Read the same-origin API only; expose no robot-control interface.
import {worldToScreen,screenToWorld,mapImageMatrix,fitView} from './geometry.mjs';

const $=id=>document.getElementById(id);
const translations={
  zh:{title:'搜救任务监控',demo:'合成演示 · 非实时机器人',eyebrow:'局域网监控台 / LOCAL OPERATIONS',heading:'现场态势',readonly:'只读监控',mission:'任务状态',waitingMission:'等待任务管理器消息',stopConfirmed:'停车已确认',recordConfirmed:'记录已确认',holdNote:'发现并停车不等于搜救任务全部完成。',target:'救援目标',notFound:'未报告',found:'已报告',targetCoords:'目标地图坐标',frameNote:'map 是 SLAM 坐标系，并非 Gazebo 世界真值；Z 是视觉测量位置的高度。',confirmedAt:'确认时刻 / ROS s',observationAge:'确认距今 / ROS s',copy:'复制坐标',export:'导出当前报告 JSON',robot:'机器人位姿',headingAngle:'朝向 / °',linear:'线速度',angular:'角速度',mapTitle:'实时地图',waitingMap:'等待 /map',fit:'适配地图',follow:'跟随小车',grid:'网格',path:'路径',emptyHint:'启动 Gazebo、SLAM 和网页服务后，地图会在这里显示。',plan:'规划路径',mapHelp:'拖动平移 · 滚轮缩放 · 北方朝上',clock:'仿真时钟 / s',mapResolution:'地图分辨率',poseAge:'TF 数据年龄 / ROS s',httpAge:'网页刷新 / 真实秒',events:'最近事件',sessionOnly:'仅当前服务会话',noEvents:'等待任务事件',footer:'Ubuntu 提供 ROS 数据 · Windows / macOS / Linux 浏览器访问',connecting:'连接中',online:'已连接',offline:'连接中断',waitingROS:'ROS 等待中',yes:'是',no:'否',tfOk:'TF 可用',tfOld:'TF 不可用',copied:'坐标已复制',copyFallback:'浏览器不允许自动复制，请复制下面的文本。',disconnected:'与网页服务的连接已中断。画面为上次缓存，不代表当前小车状态；正在重连。',noROS:'ROS 数据线程未就绪。请检查 Ubuntu 中的网页服务终端。',clockPaused:'仿真时间未推进：可能暂停，或未收到 /clock。',tfMissing:'地图已收到，但机器人 TF 尚不可用或过旧。',demoHint:'离线界面预览：地图、位置和告警全部为合成数据，不代表真实任务。',noAlert:'未知',pose:'位姿',awaiting:'等待数据',copyPrompt:'目标地图坐标',mapped:'栅格',cached:'缓存'},
  en:{title:'Rescue monitor',demo:'SYNTHETIC DEMO · NO LIVE ROBOT',eyebrow:'LOCAL OPERATIONS / GROUP 7',heading:'Situational overview',readonly:'Read-only',mission:'Mission status',waitingMission:'Waiting for the mission manager',stopConfirmed:'Stop confirmed',recordConfirmed:'Recording acknowledged',holdNote:'A detected target and a stopped robot do not mean the full rescue is complete.',target:'Rescue target',notFound:'Not reported',found:'Reported',targetCoords:'Target map coordinates',frameNote:'map is the SLAM frame, not Gazebo world ground truth. Z is the height of the visual measurement.',confirmedAt:'Confirmed at / ROS s',observationAge:'Since confirmation / ROS s',copy:'Copy coordinates',export:'Export current report JSON',robot:'Robot pose',headingAngle:'Heading / °',linear:'Linear speed',angular:'Angular speed',mapTitle:'Live map',waitingMap:'Waiting for /map',fit:'Fit map',follow:'Follow robot',grid:'Grid',path:'Path',emptyHint:'Start Gazebo, SLAM and the web service to display the map here.',plan:'Planned path',mapHelp:'Drag to pan · Scroll to zoom · North up',clock:'Simulation clock / s',mapResolution:'Map resolution',poseAge:'TF age / ROS s',httpAge:'Web refresh / wall s',events:'Recent events',sessionOnly:'Current service session only',noEvents:'Waiting for mission events',footer:'ROS data from Ubuntu · Browser access on Windows / macOS / Linux',connecting:'Connecting',online:'Connected',offline:'Disconnected',waitingROS:'Waiting for ROS',yes:'Yes',no:'No',tfOk:'TF available',tfOld:'TF unavailable',copied:'Coordinates copied',copyFallback:'Automatic copying is unavailable. Copy the text below.',disconnected:'Connection to the web service was lost. The view is cached and does not show the current robot state. Reconnecting.',noROS:'The ROS data worker is not ready. Check the web service terminal on Ubuntu.',clockPaused:'Simulation time is not advancing: the simulation may be paused, or /clock is missing.',tfMissing:'Map received, but the robot TF is missing or stale.',demoHint:'Offline interface preview: all map, position and alert data are synthetic.',noAlert:'Unknown',pose:'Pose',awaiting:'Waiting for data',copyPrompt:'Target map coordinates',mapped:'cells',cached:'cached'}
};
let language='zh';
try{language=localStorage.getItem('g7-monitor-language')||'zh';}catch{}
if(!translations[language])language='zh';
const t=key=>translations[language][key]||key;
let state=null,connected=false,lastSuccess=0,mapImage=null,imageMeta=null,loadingRevision=null;
let view={x:0,y:0,scale:25,width:900,height:600},follow=false,grid=true,showPath=true,drag=null,lastSession=null,lastInstance=null;
const canvas=$('map-canvas'),ctx=canvas.getContext('2d');
const fmt=(value,digits=3)=>Number.isFinite(value)?value.toFixed(digits):'—';
const text=(id,value)=>{$(id).textContent=value;};
const flag=value=>typeof value==='boolean'?(value?t('yes'):t('no')):'—';

function applyLanguage(){
  document.documentElement.lang=language==='zh'?'zh-CN':'en';
  document.querySelectorAll('[data-i18n]').forEach(el=>el.textContent=t(el.dataset.i18n));
  text('language',language==='zh'?'EN':'中文');
  renderPanels();draw();
}
$('language').addEventListener('click',()=>{language=language==='zh'?'en':'zh';try{localStorage.setItem('g7-monitor-language',language);}catch{}applyLanguage();});

function renderPanels(){
  const status=$('connection');
  status.className='connection '+(!connected?'offline':state?.ros_alive?'live':'wait');
  status.textContent=connected?(state?.ros_alive?t('online'):t('waitingROS')):(lastSuccess?t('offline'):t('connecting'));
  if(!state)return;
  $('demo-badge').hidden=state.mode!=='demo';
  text('frame-label',state.frame_id);text('target-frame',state.frame_id+' / m');
  text('mission-state',state.mission?.state||'UNKNOWN');
  text('mission-detail',state.mission?.detail||t('waitingMission'));
  text('stop-confirmed',flag(state.alert?.stop_confirmed));
  text('record-confirmed',flag(state.alert?.recording_acknowledged));
  const target=state.target,robot=state.robot,odom=state.odometry;
  for(const axis of ['x','y','z'])text('target-'+axis,fmt(target?.[axis]));
  text('target-stamp',target?fmt(target.stamp.sec+target.stamp.nanosec/1e9,3):'—');
  text('target-age',fmt(target?.measurement_age_ros_s,1));
  const targetBadge=$('target-badge');targetBadge.textContent=target?t('found'):t('notFound');targetBadge.className='badge '+(target?'found':'neutral');
  $('copy-target').disabled=!target;$('export').disabled=!state;
  text('robot-x',fmt(robot?.x));text('robot-y',fmt(robot?.y));text('robot-yaw',fmt(robot?.yaw*180/Math.PI,1));
  const poseValid=connected&&robot?.available&&state.ros_alive;
  $('pose-health').className='badge '+(poseValid?'healthy':'bad');text('pose-health',poseValid?t('tfOk'):t('tfOld'));
  const speedFresh=connected&&odom&&odom.receipt_age_wall_s<8&&odom.measurement_age_ros_s>=-.2&&odom.measurement_age_ros_s<2;
  text('linear-v',speedFresh?fmt(odom.v):'—');text('angular-v',speedFresh?fmt(odom.w):'—');
  text('ros-clock',fmt(state.ros_time_s,1));text('tf-age',fmt(robot?.measurement_age_ros_s,2));
  text('resolution',state.map?fmt(state.map.resolution,3)+' m / px':'—');
  text('map-info',state.map?`${state.frame_id} · ${state.map.width} × ${state.map.height} ${t('mapped')}`:t('waitingMap'));
  text('map-revision',imageMeta?'REV '+imageMeta.revision:'REV —');
  let notice='';
  if(!connected)notice=t('disconnected');
  else if(state.error)notice=t('noROS')+' '+state.error;
  else if(!state.ros_alive)notice=t('noROS');
  else if(!state.clock_advancing)notice=t('clockPaused');
  else if(state.map&&!robot?.available)notice=t('tfMissing');
  else if(state.mode==='demo')notice=t('demoHint');
  $('banner').hidden=!notice;text('banner',notice);
  const list=$('events');list.replaceChildren();
  for(const event of (state.events||[]).slice(0,10)){
    const li=document.createElement('li');
    for(const [value,cls] of [[new Date(event.received_unix*1000).toLocaleTimeString(language==='zh'?'zh-CN':'en-GB',{hour12:false}),'event-time'],[event.kind,'event-kind'],[event.detail,'event-detail']]){
      const span=document.createElement('span');span.className=cls;span.textContent=value;li.append(span);
    }list.append(li);
  }
  if(!list.children.length){const li=document.createElement('li');li.className='no-events';li.textContent=t('noEvents');list.append(li);}
}

async function fetchMap(metadata){
  if(!metadata||imageMeta?.revision===metadata.revision||loadingRevision===metadata.revision)return;
  loadingRevision=metadata.revision;
  try{
    const response=await fetch('/api/map.png?revision='+metadata.revision,{cache:'no-store',signal:AbortSignal.timeout(6000)});
    if(!response.ok)throw new Error('Map unavailable');
    const blob=await response.blob(),url=URL.createObjectURL(blob),img=new Image();
    try{img.src=url;await img.decode();}finally{URL.revokeObjectURL(url);}
    if(state?.map?.revision!==metadata.revision)return;
    mapImage=img;imageMeta=metadata;
    if(!view.fitted){fit();view.fitted=true;}
    text('map-revision','REV '+imageMeta.revision);draw();
  }catch{/* ZH: 地图更新竞争时下一轮重试。 EN: Retry next poll if the map revision changed. */}
  finally{loadingRevision=null;}
}

async function poll(){
  try{
    const response=await fetch('/api/state',{cache:'no-store',signal:AbortSignal.timeout(4000)});
    if(!response.ok)throw new Error('HTTP '+response.status);
    const next=await response.json();
    if(lastSession!==null&&(lastInstance!==next.instance||lastSession!==next.session)){mapImage=null;imageMeta=null;view.fitted=false;}
    lastSession=next.session;lastInstance=next.instance;state=next;connected=true;lastSuccess=performance.now();
    if(!state.map){mapImage=null;imageMeta=null;}
    renderPanels();draw();
    await fetchMap(state.map);
  }catch{connected=false;renderPanels();draw();}
  finally{setTimeout(poll,500);}
}

function resize(){const rect=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;view.width=rect.width;view.height=rect.height;canvas.width=Math.round(rect.width*dpr);canvas.height=Math.round(rect.height*dpr);if(imageMeta&&!view.fitted){fit();view.fitted=true;}draw();}
function fit(){if(imageMeta){view={...fitView(imageMeta,view.width,view.height),fitted:true};follow=false;setToggle('follow',false);draw();}}
function setToggle(id,value){$(id).classList.toggle('active',value);$(id).setAttribute('aria-pressed',String(value));}
function line(points,color,width,dashed=false){if(!points.length)return;ctx.beginPath();points.forEach(([x,y],i)=>{const p=worldToScreen(x,y,view);if(i)ctx.lineTo(p.x,p.y);else ctx.moveTo(p.x,p.y);});ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dashed?[5,5]:[]);ctx.stroke();ctx.setLineDash([]);}
function markerLabel(value,p,color){ctx.font='12px system-ui';const w=ctx.measureText(value).width+16;ctx.fillStyle='#fffffff2';ctx.fillRect(p.x+17,p.y-21,w,24);ctx.fillStyle=color;ctx.fillText(value,p.x+25,p.y-5);}

function draw(){
  if(!ctx)return;
  const dpr=window.devicePixelRatio||1;ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,view.width,view.height);ctx.fillStyle='#e4e9eb';ctx.fillRect(0,0,view.width,view.height);
  const robot=state?.robot,target=state?.target;
  if(follow&&robot?.available){view.x=robot.x;view.y=robot.y;}
  $('map-empty').hidden=!!mapImage;
  if(mapImage&&imageMeta){ctx.save();const m=mapImageMatrix(imageMeta,view);ctx.transform(...m);ctx.imageSmoothingEnabled=false;ctx.drawImage(mapImage,0,0);ctx.restore();}
  if(grid){const step=view.scale>55?1:view.scale>24?2:5,tl=screenToWorld(0,0,view),br=screenToWorld(view.width,view.height,view);ctx.strokeStyle='#43666b1c';ctx.lineWidth=1;ctx.beginPath();for(let x=Math.ceil(tl.x/step)*step;x<=br.x;x+=step){const p=worldToScreen(x,0,view);ctx.moveTo(p.x,0);ctx.lineTo(p.x,view.height);}for(let y=Math.ceil(br.y/step)*step;y<=tl.y;y+=step){const p=worldToScreen(0,y,view);ctx.moveTo(0,p.y);ctx.lineTo(view.width,p.y);}ctx.stroke();}
  const origin=worldToScreen(0,0,view);ctx.strokeStyle='#68878b77';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(origin.x-6,origin.y);ctx.lineTo(origin.x+6,origin.y);ctx.moveTo(origin.x,origin.y-6);ctx.lineTo(origin.x,origin.y+6);ctx.stroke();
  if(showPath&&state?.path&&state.path.measurement_age_ros_s>=-.2&&state.path.measurement_age_ros_s<15)line(state.path.points,'#1c9b9c',2.5,!connected);
  if(target){const p=worldToScreen(target.x,target.y,view);ctx.save();ctx.translate(p.x,p.y);ctx.strokeStyle='#bd5a25';ctx.fillStyle='#fff8f1';ctx.lineWidth=2;ctx.beginPath();ctx.arc(0,0,15,0,2*Math.PI);ctx.stroke();ctx.rotate(Math.PI/4);ctx.fillRect(-6,-6,12,12);ctx.strokeRect(-6,-6,12,12);ctx.restore();markerLabel(t('target'),p,'#a84b1d');}
  if(robot){const p=worldToScreen(robot.x,robot.y,view),available=connected&&robot.available&&state.ros_alive;ctx.save();ctx.translate(p.x,p.y);ctx.fillStyle=available?'#07837e22':'#81939933';ctx.beginPath();ctx.arc(0,0,23,0,Math.PI*2);ctx.fill();ctx.rotate(-robot.yaw);ctx.fillStyle=available?'#087b78':'#7b8f96';ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(15,0);ctx.lineTo(-10,-10);ctx.lineTo(-6,0);ctx.lineTo(-10,10);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();markerLabel(available?'TurtleBot4':'TurtleBot4 · '+t('cached'),p,available?'#086c67':'#657a81');}
  ctx.fillStyle='#44676e';ctx.font='600 13px system-ui';ctx.fillText('N',view.width-28,32);ctx.strokeStyle='#44676e';ctx.lineWidth=1.4;ctx.beginPath();ctx.moveTo(view.width-24,61);ctx.lineTo(view.width-24,40);ctx.lineTo(view.width-28,47);ctx.moveTo(view.width-24,40);ctx.lineTo(view.width-20,47);ctx.stroke();
  const length=view.scale>60?1:view.scale>25?2:5;text('scale',length+' m  ━');
  ctx.strokeStyle='#496a71';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(view.width-25-length*view.scale,view.height-52);ctx.lineTo(view.width-25,view.height-52);ctx.stroke();
}

$('fit').addEventListener('click',fit);
$('follow').addEventListener('click',()=>{follow=!follow;setToggle('follow',follow);draw();});
$('grid').addEventListener('click',()=>{grid=!grid;setToggle('grid',grid);draw();});
$('path-toggle').addEventListener('click',()=>{showPath=!showPath;setToggle('path-toggle',showPath);draw();});
canvas.addEventListener('pointerdown',e=>{if(e.button!==0)return;canvas.setPointerCapture(e.pointerId);drag={x:e.offsetX,y:e.offsetY,viewX:view.x,viewY:view.y};follow=false;setToggle('follow',false);});
canvas.addEventListener('pointermove',e=>{const p=screenToWorld(e.offsetX,e.offsetY,view);text('cursor-position',`${state?.frame_id||'map'}  X ${fmt(p.x,2)}  Y ${fmt(p.y,2)} m`);if(drag){view.x=drag.viewX-(e.offsetX-drag.x)/view.scale;view.y=drag.viewY+(e.offsetY-drag.y)/view.scale;draw();}});
canvas.addEventListener('pointerup',()=>{drag=null;});canvas.addEventListener('pointercancel',()=>{drag=null;});
canvas.addEventListener('wheel',e=>{e.preventDefault();const before=screenToWorld(e.offsetX,e.offsetY,view);view.scale=Math.min(1000,Math.max(3,view.scale*Math.exp(-e.deltaY*.001)));const after=screenToWorld(e.offsetX,e.offsetY,view);view.x+=before.x-after.x;view.y+=before.y-after.y;follow=false;setToggle('follow',false);draw();},{passive:false});

function coordinateText(){const p=state.target;return `frame_id: ${p.frame_id}\nx: ${p.x.toFixed(6)} m\ny: ${p.y.toFixed(6)} m\nz: ${p.z.toFixed(6)} m\nstamp: ${p.stamp.sec}.${String(p.stamp.nanosec).padStart(9,'0')} (ROS)\nmode: ${state.mode}`;}
$('copy-target').addEventListener('click',async()=>{if(!state?.target)return;const value=coordinateText();try{if(!navigator.clipboard)throw new Error('Clipboard unavailable');await navigator.clipboard.writeText(value);text('copy-status',t('copied'));}catch{window.prompt(t('copyFallback'),value);}});
$('export').addEventListener('click',()=>{if(!state)return;const report={...state,exported_at:new Date().toISOString(),web_connected:connected,notice:'Read-only snapshot; map frame is not Gazebo world ground truth. / 只读快照，map 不等于 Gazebo 世界真值。'};const url=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download='group7-report-'+new Date().toISOString().replaceAll(':','-')+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);});
new ResizeObserver(resize).observe($('stage'));
setInterval(()=>{text('http-age',lastSuccess?fmt((performance.now()-lastSuccess)/1000,1):'—');},250);
applyLanguage();resize();poll();
