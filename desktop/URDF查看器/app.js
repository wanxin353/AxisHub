import { solvePosition } from './gradient-ik.js';
import { toolPositionMm } from './live-tcp.js';
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import URDFLoader from './node_modules/urdf-loader/src/URDFLoader.js';
const $=id=>document.getElementById(id),view=$('view'),scene=new THREE.Scene();scene.background=new THREE.Color('#101820');
const camera=new THREE.PerspectiveCamera(40,1,.001,1000);camera.up.set(0,0,1);
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));view.prepend(renderer.domElement);
const controls=new OrbitControls(camera,renderer.domElement);controls.enableDamping=true;
scene.add(new THREE.HemisphereLight(0xffffff,0x607080,2.5));const light=new THREE.DirectionalLight(0xffffff,3);light.position.set(2,-3,4);scene.add(light);
const grid=new THREE.GridHelper(2,20,0x456474,0x243541);grid.rotation.x=Math.PI/2;scene.add(grid);
let hardware=null;let motion=null;let robot,helpers=[],generation=0;const sliders=[];
function fit(){if(!robot)return;const box=new THREE.Box3().setFromObject(robot),center=box.getCenter(new THREE.Vector3()),size=box.getSize(new THREE.Vector3()).length()||1;controls.target.copy(center);camera.position.copy(center).add(new THREE.Vector3(1,-1,.8).normalize().multiplyScalar(size*1.9));camera.near=size/1000;camera.far=size*100;camera.updateProjectionMatrix();grid.position.z=box.min.z-.001;grid.scale.setScalar(size);controls.update();}
function dispose(){stopMotion();helpers=[];if(robot){scene.remove(robot);robot.traverse(o=>{o.geometry?.dispose();if(o.material){for(const m of Array.isArray(o.material)?o.material:[o.material])m.dispose();}});robot=null;}}
async function load(url, localFiles=null){const id=++generation;dispose();sliders.length=0;$('joints').replaceChildren();$('status').textContent='正在加载模型与网格…';let errors=[];const manager=new THREE.LoadingManager();manager.onError=u=>errors.push(u);const blobs=[];
if(localFiles)manager.setURLModifier(u=>{const key=decodeURIComponent(u).replace(/^\//,'');let file=localFiles.get(key);if(!file){const matches=[...localFiles].filter(([k])=>k.endsWith('/'+key));if(matches.length===1)file=matches[0][1];}if(file){const b=URL.createObjectURL(file);blobs.push(b);return b;}return u;});
const loader=new URDFLoader(manager);loader.load(url,r=>{if(id!==generation)return;robot=r;scene.add(r);for(const link of Object.values(r.links)){const h=new THREE.AxesHelper(.035);h.visible=$('axes').checked;link.add(h);helpers.push(h);}for(const [name,j]of Object.entries(r.joints)){if(!['revolute','continuous','prismatic'].includes(j.jointType)||j.mimicJoint)continue;const row=document.createElement('div');row.className='joint';const label=document.createElement('label'),title=document.createElement('span'),value=document.createElement('span');title.textContent=name;label.append(title,value);const input=document.createElement('input');input.type='range';input.min=j.jointType==='continuous'?-Math.PI:j.limit.lower;input.max=j.jointType==='continuous'?Math.PI:j.limit.upper;input.step='any';input.value=0;input.setAttribute('aria-label',name);const update=()=>{const v=Number(input.value);r.setJointValue(name,v);value.textContent=j.jointType==='prismatic'?v.toFixed(3)+' m':(v*180/Math.PI).toFixed(1)+'°';};input.oninput=update;update();sliders.push({input,update,name,j,row,originalLower:j.limit.lower,originalUpper:j.limit.upper});row.append(label,input);$('joints').append(row);}setupIK();applyConfig();if(!sliders.length)$('joints').textContent='此模型没有可调关节';},undefined,e=>{$('status').textContent='加载失败：'+e;});manager.onLoad=()=>{blobs.forEach(URL.revokeObjectURL);if(id!==generation)return;fit();wire();$('status').textContent=errors.length?'部分网格加载失败：'+errors.join(', '):`${Object.keys(robot?.links||{}).length} 个连杆 · ${sliders.length} 个可调关节 · 加载完成`;};}
function wire(){robot?.traverse(o=>{if(o.isMesh){for(const m of Array.isArray(o.material)?o.material:[o.material])m.wireframe=$('wire').checked;}});}
$('fit').onclick=fit;$('wire').onchange=wire;$('axes').onchange=()=>helpers.forEach(h=>h.visible=$('axes').checked);$('reset').onclick=()=>sliders.forEach(({input,update})=>{input.value=0;update();});
new ResizeObserver(()=>{const w=view.clientWidth,h=view.clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}).observe(view);
let toolOffsetMm;
let liveMessage = '正在读取工具偏移…';
fetch('./gripper_tcp.json', {cache:'no-store'}).then(response => response.json()).then(config => {
  if (!Array.isArray(config.offset_mm) || config.offset_mm.length !== 3 ||
      !config.offset_mm.every(Number.isFinite)) throw Error('工具偏移无效');
  toolOffsetMm = config.offset_mm;
}).catch(() => { liveMessage = '无法读取工具偏移，请检查 gripper_tcp.json'; });

const tcpMarker = document.createElement('div');
tcpMarker.className = 'tcp-marker';
tcpMarker.hidden = true;
tcpMarker.innerHTML = '<span>夹爪位置</span>';
view.append(tcpMarker);
const projectedTcp = new THREE.Vector3();

function updateLiveTcp() {
  const base = robot?.links.base_link;
  const flange = robot?.links.J6;
  let message = liveMessage;
  tcpMarker.hidden = true;
  if (toolOffsetMm && base && flange) {
    const point = toolPositionMm(base, flange, toolOffsetMm);
    projectedTcp.copy(point).multiplyScalar(0.001);
    base.localToWorld(projectedTcp).project(camera);
    if (Math.abs(projectedTcp.x) <= 1 && Math.abs(projectedTcp.y) <= 1 && Math.abs(projectedTcp.z) <= 1) {
      tcpMarker.style.left = (50 + 50 * projectedTcp.x) + '%';
      tcpMarker.style.top = (50 - 50 * projectedTcp.y) + '%';
      tcpMarker.hidden = false;
    }
    message = ['x','y','z'].map(axis => axis.toUpperCase()+' '+point[axis].toFixed(2)).join('    ');
  } else if (toolOffsetMm) {
    message = robot ? '当前模型缺少 base_link 或 J6' : '等待加载模型';
  }
  const display = $('liveTcp');
  if (display.textContent !== message) display.textContent = message;
}
renderer.setAnimationLoop(()=>{tickMotion();controls.update();renderer.render(scene,camera);updateLiveTcp();});
try{const res=await fetch('/api/models');if(!res.ok)throw Error(res.status);const models=await res.json();for(const m of models){const o=document.createElement('option');o.value=m.url;o.textContent=m.name;$('models').append(o);}$('models').onchange=()=>load($('models').value);if(models.length)load(models[0].url);else $('status').textContent='建模/urdf 目录中未找到 URDF 文件';}catch(e){$('status').textContent='读取模型列表失败：'+e;}

$('pickFolder').onclick=()=>$('folderInput').click();
$('folderInput').onchange=()=>{const files=new Map([...$('folderInput').files].map(f=>[f.webkitRelativePath,f]));const urdfs=[...files.keys()].filter(k=>k.toLowerCase().endsWith('.urdf'));if(!urdfs.length){$('status').textContent='所选文件夹中没有 .urdf 文件，请重新选择';return;}$('models').replaceChildren();for(const path of urdfs){const option=document.createElement('option');option.value=path;option.textContent=path;$('models').append(option);}$('models').onchange=()=>load($('models').value,files);load(urdfs[0],files);$('folderInput').value='';};

function validateConfig(c){if(!Array.isArray(c.axes)||!c.axes.length)throw Error('缺少 axes');const names=new Set();for(const a of c.axes){if(typeof a.name!=='string'||names.has(a.name))throw Error('轴名称无效或重复');names.add(a.name);for(const k of ['ratio','direction','zero_motor_deg','min_deg','max_deg','max_speed_deg_s','max_accel_deg_s2','max_motor_rpm'])if(!Number.isFinite(a[k]))throw Error(a.name+' 参数无效：'+k);if(a.ratio<=0||![1,-1].includes(a.direction)||a.min_deg>=a.max_deg||a.max_speed_deg_s<=0||a.max_accel_deg_s2<=0||a.max_motor_rpm<=0)throw Error(a.name+' 参数范围无效');}return c;}
function applyConfig(){stopMotion();for(const s of sliders){s.row.querySelector('.mapping')?.remove();const panel=document.createElement('div');panel.className='mapping';const select=document.createElement('select');select.setAttribute('aria-label',s.name+' 实机轴映射');const empty=document.createElement('option');empty.value='';empty.textContent='未映射 · 使用 URDF 限位';select.append(empty);for(const a of hardware?.axes||[]){const o=document.createElement('option');o.value=a.name;o.textContent=a.name+' · '+a.ratio+':1';select.append(o);}if(hardware?.axes.some(a=>(a.urdf_joint||a.name+'_joint').toLowerCase()===s.name.toLowerCase()||a.name.toLowerCase()===s.name.toLowerCase())&&s.j.jointType!=='prismatic')select.value=hardware.axes.find(a=>(a.urdf_joint||a.name+'_joint').toLowerCase()===s.name.toLowerCase()||a.name.toLowerCase()===s.name.toLowerCase()).name;select.disabled=s.j.jointType==='prismatic';const info=document.createElement('small');panel.append(select,info);s.row.append(panel);s.mapping=select;const refresh=()=>{const a=hardware?.axes.find(a=>a.name===select.value);const originalMin=s.j.jointType==='continuous'?-Math.PI:s.originalLower,originalMax=s.j.jointType==='continuous'?Math.PI:s.originalUpper;s.input.min=a?a.min_deg*Math.PI/180:originalMin;s.input.max=a?a.max_deg*Math.PI/180:originalMax;if(s.j.jointType==='revolute'){s.j.limit.lower=Number(s.input.min);s.j.limit.upper=Number(s.input.max);}const duplicate=!!a&&sliders.some(t=>t!==s&&t.mapping?.value===a.name);s.input.disabled=Number(s.input.min)>Number(s.input.max)||duplicate;if(s.input.disabled){info.textContent=duplicate?'映射重复，请选择其他轴':'实机与模型限位没有交集';return;}s.input.value=Math.max(Number(s.input.min),Math.min(Number(s.input.max),Number(s.input.value)));s.update();const deg=Number(s.input.value)*180/Math.PI;info.textContent=a?`电机角度 ${(a.zero_motor_deg+a.direction*deg*a.ratio).toFixed(1)}° · 地址 ${a.address} · 方向 ${a.direction} · 速度上限 ${a.max_speed_deg_s}°/s · 加速度 ${a.max_accel_deg_s2}°/s² · 电机上限 ${a.max_motor_rpm} RPM`:'请按实际关节对应关系选择轴';};s.configRefresh=refresh;select.onchange=()=>{stopMotion();sliders.forEach(t=>t.configRefresh?.());buildTargets();};s.input.oninput=()=>{stopMotion();refresh();};refresh();}sliders.forEach(s=>s.configRefresh?.());buildTargets();}
function acceptConfig(c){hardware=validateConfig(c);$('configStatus').textContent=hardware.axes.length+' 轴配置已载入；已映射关节使用配置限位';$('configInfo').textContent=(hardware.buses||[]).map(b=>`${b.name}: ${b.port} / ${b.baudrate}`).join(' · ')+'（仅展示，未连接）';applyConfig();}
$('reloadConfig').onclick=async()=>{try{const r=await fetch('/api/config',{cache:'no-store'});if(!r.ok)throw Error('请重新启动查看器或手动选择 JSON');acceptConfig(await r.json());}catch(e){$('configStatus').textContent='读取失败：'+e.message;}};
$('pickConfig').onclick=()=>$('configFile').click();$('configFile').onchange=async()=>{try{const f=$('configFile').files[0];if(f)acceptConfig(JSON.parse(await f.text()));}catch(e){$('configStatus').textContent='配置无效：'+e.message;}$('configFile').value='';};
$('reset').onclick=()=>{stopMotion();sliders.forEach(s=>{s.input.value=0;if(s.configRefresh)s.configRefresh();else s.update();});};


function stopMotion(){if(motion){motion=null;$('syncStatus').textContent='已停止，保持当前角度';}}
function buildTargets(){const container=$('syncTargets');container.replaceChildren();for(const s of sliders){s.target=null;if(!s.mapping?.value||s.input.disabled)continue;const label=document.createElement('label');label.style.display='block';label.textContent=s.mapping.value+' → '+s.name+' ';const input=document.createElement('input');input.type='number';input.step='0.1';input.min=Number(s.input.min)*180/Math.PI;input.max=Number(s.input.max)*180/Math.PI;input.value=(Number(s.input.value)*180/Math.PI).toFixed(2);input.style.width='85px';input.setAttribute('aria-label',s.mapping.value+' 目标角度');label.append(input,document.createTextNode(' °'));container.append(label);s.target=input;}if(!container.children.length)container.textContent='请先加载模型，并在下方将关节映射到 J1–J6。';}
function tickMotion(){if(!motion)return;const u=Math.min(1,(performance.now()-motion.start)/1000/motion.duration),q=u*u*(3-2*u);for(const x of motion.axes){x.s.input.value=(x.from+(x.to-x.from)*q)*Math.PI/180;x.s.configRefresh();}$('syncStatus').textContent='同步移动 '+Math.round(u*100)+'% · 总时长 '+motion.duration.toFixed(2)+' 秒';if(u===1){motion=null;$('syncStatus').textContent='已同步到达全部目标';}}
$('syncStop').onclick=stopMotion;
$('syncCurrent').onclick=()=>{stopMotion();buildTargets();};
$('syncStart').onclick=()=>{stopMotion();try{const axes=[];let duration=0;for(const s of sliders){if(!s.target)continue;const to=Number(s.target.value);if(!s.target.value.trim()||!Number.isFinite(to)||to<Number(s.target.min)-1e-8||to>Number(s.target.max)+1e-8)throw Error(s.mapping.value+' 目标超出允许范围 '+Number(s.target.min).toFixed(1)+' 至 '+Number(s.target.max).toFixed(1)+'°');const a=hardware.axes.find(a=>a.name===s.mapping.value),from=Number(s.input.value)*180/Math.PI,d=Math.abs(to-from),v=Math.min(a.max_speed_deg_s,a.max_motor_rpm*6/a.ratio);duration=Math.max(duration,1.5*d/v,Math.sqrt(6*d/a.max_accel_deg_s2));axes.push({s,from,to});}if(!axes.length)throw Error('请先完成关节映射');if(duration<1e-6){$('syncStatus').textContent='已经位于目标角度';return;}motion={axes,duration,start:performance.now()};}catch(e){$('syncStatus').textContent=e.message;}};
$('screenshotConfig').onclick=async()=>{try{const r=await fetch('./preview-config.json');if(!r.ok)throw Error('无法读取截图参数');acceptConfig(await r.json());$('configStatus').textContent+=' · 来源：预设参数（含最新关节范围）';}catch(e){$('configStatus').textContent=e.message;}};
$('screenshotConfig').click();

for(const [prefix,label]of [['goal','目标'],['offset','工具偏移']]){const row=document.createElement('div');row.textContent=label+' (mm)';for(const axis of ['X','Y','Z']){const l=document.createElement('label');l.textContent=axis;const i=document.createElement('input');i.id=prefix+axis;i.type='number';i.step='1';i.value='0';i.style.width='70px';i.setAttribute('aria-label',label+axis);l.append(i);row.append(l);}$('ikFields').append(row);}
function setupIK(){const select=$('tipLink');select.replaceChildren();for(const name of Object.keys(robot.links)){const o=document.createElement('option');o.value=name;o.textContent=name;select.append(o);}select.selectedIndex=select.options.length-1;}
function ikVector(prefix){const values=['X','Y','Z'].map(k=>{const raw=$(prefix+k).value;if(!raw.trim()||!Number.isFinite(Number(raw)))throw Error('请输入有效坐标');return Number(raw)/1000;});return new THREE.Vector3(...values);}
function tipPosition(offset){const tip=robot?.links[$('tipLink').value];if(!tip)throw Error('请先选择末端连杆');return robot.worldToLocal(tip.localToWorld(offset.clone()));}
$('ikRead').onclick=()=>{try{const v=tipPosition(ikVector('offset'));['X','Y','Z'].forEach((k,i)=>$( 'goal'+k).value=(v.getComponent(i)*1000).toFixed(2));$('ikStatus').textContent='已读取当前末端位置';}catch(e){$('ikStatus').textContent=e.message;}};
$('ikMove').onclick=()=>{stopMotion();let active=[],original=[];try{if(!robot)throw Error('请先加载模型');const target=ikVector('goal'),offset=ikVector('offset');active=sliders.filter(s=>s.target&&!s.input.disabled);if(!active.length)throw Error('请先完成关节映射');original=active.map(s=>Number(s.input.value));const bounds = active.map(s => [Number(s.input.min), Number(s.input.max)]);
const position = angles => {
  active.forEach((s,i) => robot.setJointValue(s.name,angles[i]));
  return tipPosition(offset);
};
const {angles:q, distance:error} = solvePosition(original,bounds,target,position);
active.forEach((s,i)=>robot.setJointValue(s.name,original[i]));robot.updateMatrixWorld(true);if(error>0.0005)throw Error('梯度下降未收敛到目标，残差 '+(error*1000).toFixed(2)+' mm；请调整目标或末端连杆');active.forEach((s,i)=>s.target.value=q[i]*180/Math.PI);$('syncStart').click();$('ikStatus').textContent='梯度下降已收敛，预计终点误差 '+(error*1000).toFixed(2)+' mm；正在执行关节同步移动';}catch(e){active.forEach((s,i)=>{if(original[i]!==undefined)robot.setJointValue(s.name,original[i]);});$('ikStatus').textContent=e.message;}};


let serialSession=null;
const modelDirection = name => ['J2', 'J4'].includes(name) ? -1 : 1;
$('sendModelPose').onclick=async()=>{
  const status=$('sendPoseStatus');
  const button=$('sendModelPose');
  if(!robot||motion||serialSession){
    status.textContent='请先停止同步或动画，并调整模型姿态。';
    return;
  }
  button.disabled=true;
  try {
    const targets=Array.from({length:6},(_,index)=>{
      const name='J'+(index+1);
      const matches=sliders.filter(slider=>slider.mapping?.value===name);
      const radians=matches[0]?.j.jointValue[0];
      if(matches.length!==1||!Number.isFinite(radians))throw Error('请检查 '+name+' 的关节映射');
      return radians*180/Math.PI*modelDirection(name);
    });
    if(!window.confirm('执行六轴目标（°）？\n'+targets.map((value,index)=>'J'+(index+1)+' '+value.toFixed(2)).join(' · ')))return;
    const reply=await fetch('/api/controller-move',{
      method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(targets)
    });
    if(reply.status===409)throw Error('请确认六轴在线、已使能并标零，且控制器空闲。');
    if(reply.status===400)throw Error('目标角度或速度超出控制器限制。');
    if(!reply.ok)throw Error('请通过「启动控制器和查看器」打开页面。');
    status.textContent='目标已提交，请在控制器查看执行结果。';
  }catch(error){status.textContent=error.message;}
  finally{button.disabled=!!serialSession;}
};

function serialLock(locked){
  document.querySelectorAll('aside button,aside input,aside select').forEach(el=>{
    if(el.id==='serialDisconnect')return;
    if(locked){el.dataset.wasDisabled=String(el.disabled);el.disabled=true;}
    else if(el.dataset.wasDisabled!==undefined){
      el.disabled=el.dataset.wasDisabled==='true';
      delete el.dataset.wasDisabled;
    }
  });
}
function disconnectSerial(){
  if(!serialSession)return;
  serialSession=null;
  serialLock(false);
  buildTargets();
  $('serialStatus').textContent='已停止同步，保留最后姿态';
}
$('serialDisconnect').onclick=disconnectSerial;
$('serialConnect').onclick=async()=>{
  if(serialSession)return;
  if(!robot){$('serialStatus').textContent='请先加载 URDF 模型';return;}
  const session={};
  serialSession=session;
  stopMotion();
  serialLock(true);
  while(serialSession===session){
    try {
      const response=await fetch('/api/controller-feedback',{cache:'no-store',signal:AbortSignal.timeout(2000)});
      if(!response.ok)throw Error('请通过「启动控制器和查看器」打开网页');
      const state=await response.json();
      if(serialSession!==session)return;
      $('serialStatus').textContent=!state.connected?'等待控制器连接':!state.referenced?'等待控制器标零':state.simulation?'正在同步控制器 · 仿真':'正在同步控制器 · 实机';
      $('serialAxes').replaceChildren();
      if(state.connected&&state.referenced){
        for(const axis of state.axes){
          const row=document.createElement('p');
          const slider=sliders.find(item=>item.mapping?.value===axis.name);
          if(axis.online&&Number.isFinite(axis.joint_deg)){
            const degrees=axis.joint_deg;
            row.textContent=axis.name+'：关节 '+degrees.toFixed(2)+'° · 电机 '+axis.motor_deg.toFixed(1)+'°';
            if(slider){
              const previous=slider.j.ignoreLimits;
              slider.j.ignoreLimits=true;
              const modelRadians=(modelDirection(axis.name)*degrees)*Math.PI/180;
              try{robot.setJointValue(slider.name,modelRadians);}
              finally{slider.j.ignoreLimits=previous;}
              slider.input.value=modelRadians;
              slider.row.querySelector('label span:last-child').textContent=(modelRadians*180/Math.PI).toFixed(2)+'°';
            }
          }else row.textContent=axis.name+'：离线';
          $('serialAxes').append(row);
        }
      }
    }catch(error){
      if(serialSession!==session)return;
      $('serialAxes').replaceChildren();
      $('serialStatus').textContent=error.message;
    }
    await new Promise(resolve=>setTimeout(resolve,150));
  }
};



// Step from the measured model TCP, in base_link coordinates.
$('jogPad').onclick = event => {
  const button = event.target.closest('button[data-axis]');
  if (!button || serialSession) return;
  try {
    const base = robot?.links.base_link;
    const flange = robot?.links.J6;
    if (!base || !flange || !toolOffsetMm) throw Error('请先加载带有 J6 的模型及工具偏移。');
    if (motion) throw Error('正在移动，请等本步完成，或点击停止。');
    const point = toolPositionMm(base, flange, toolOffsetMm).clone();
    const stepMm = $('jogStep').valueAsNumber;
    if (!Number.isFinite(stepMm) || stepMm < 1 || stepMm > 300) throw Error('请输入 1 至 300 mm 的移动步长。');
    point[button.dataset.axis] += Number(button.dataset.sign) * stepMm;
    // The existing IK fields use the robot root frame and millimetres.
    const goal = robot.worldToLocal(base.localToWorld(point.multiplyScalar(0.001))).multiplyScalar(1000);
    $('tipLink').value = 'J6';
    ['X','Y','Z'].forEach((axis, i) => {
      $('offset'+axis).value = toolOffsetMm[i];
      $('goal'+axis).value = goal.getComponent(i).toFixed(5);
    });
    $('ikMove').click();
    $('jogStatus').textContent = $('ikStatus').textContent;
  } catch (error) {
    $('jogStatus').textContent = error.message;
  }
};
