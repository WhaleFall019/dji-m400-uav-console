import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';

const $=id=>document.getElementById(id);
let state,selected='A01',health={qwen:false},polling=false,busy=false;
const cars=new Map(),pickable=[];
const viewport=$('viewport');
const scene=new THREE.Scene();scene.background=new THREE.Color('#e8eef7');scene.fog=new THREE.Fog('#e8eef7',120,230);
const camera=new THREE.PerspectiveCamera(43,1,.1,300);camera.position.set(36,68,78);
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));
renderer.shadowMap.enabled=true;renderer.shadowMap.type=THREE.PCFSoftShadowMap;renderer.outputColorSpace=THREE.SRGBColorSpace;
renderer.toneMapping=THREE.ACESFilmicToneMapping;renderer.toneMappingExposure=1.22;
viewport.append(renderer.domElement);renderer.domElement.setAttribute('aria-label','两个匚形停车场，每个上侧3辆、左侧4辆、下侧3辆，四角无车。');renderer.domElement.tabIndex=0;
const controls=new OrbitControls(camera,renderer.domElement);controls.target.set(2,0,0);controls.enableDamping=true;controls.dampingFactor=.07;controls.maxPolarAngle=Math.PI/2-.04;controls.minDistance=18;controls.maxDistance=155;
scene.add(new THREE.HemisphereLight(0xdbeaff,0xb5c1d0,2.4));
const sun=new THREE.DirectionalLight(0xffffff,3.5);sun.position.set(-30,65,35);sun.castShadow=true;sun.shadow.mapSize.set(2048,2048);Object.assign(sun.shadow.camera,{left:-75,right:75,top:60,bottom:-60,near:1,far:150});sun.shadow.normalBias=.04;scene.add(sun);
const ground=new THREE.Mesh(new THREE.PlaneGeometry(220,170),new THREE.MeshStandardMaterial({color:0xdce5ed,roughness:.98}));ground.rotation.x=-Math.PI/2;ground.position.y=-.1;ground.receiveShadow=true;scene.add(ground);
const mat=(color,roughness=.65,metalness=.05)=>new THREE.MeshStandardMaterial({color,roughness,metalness});
const white=mat(0xf7f9fc),black=mat(0x1a2432),glass=mat(0x254358,.22,.35),rubber=mat(0x151d28),alloy=mat(0x94a5b8,.3,.7);
function box(w,h,d,material,x=0,y=0,z=0){const m=new THREE.Mesh(new THREE.BoxGeometry(w,h,d),material);m.position.set(x,y,z);m.castShadow=true;m.receiveShadow=true;return m;}
function label(text,{color='#355378',background='transparent',width=512,height=128,size=48,worldWidth=5}={}){
  const canvas=document.createElement('canvas');canvas.width=width;canvas.height=height;const c=canvas.getContext('2d');
  c.clearRect(0,0,width,height);if(background!=='transparent'){c.fillStyle=background;c.beginPath();c.roundRect(0,0,width,height,18);c.fill();}
  c.fillStyle=color;c.textAlign='center';c.textBaseline='middle';c.font=`600 ${size}px -apple-system, "PingFang SC", sans-serif`;c.fillText(text,width/2,height/2);
  const texture=new THREE.CanvasTexture(canvas);texture.colorSpace=THREE.SRGBColorSpace;
  const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:texture,depthTest:true,transparent:true}));sprite.scale.set(worldWidth,worldWidth*height/width,1);return sprite;
}
function line(points,color=0xe6edf4,dashed=false){const g=new THREE.BufferGeometry().setFromPoints(points.map(p=>new THREE.Vector3(...p)));const m=dashed?new THREE.LineDashedMaterial({color,dashSize:.5,gapSize:.3}):new THREE.LineBasicMaterial({color});const object=new THREE.Line(g,m);if(dashed)object.computeLineDistances();return object;}
function parkingLot(lot){
  const g=new THREE.Group();g.position.x=lot.x;
  const pad=box(33,.15,34,mat(0x344859),13,-.03,0);pad.receiveShadow=true;g.add(pad);
  g.add(line([[0,.065,-15.8],[26,.065,-15.8]],0xb9cbd7));g.add(line([[-3,.065,-15.8],[-3,.065,15.8]],0xb9cbd7));g.add(line([[0,.065,15.8],[26,.065,15.8]],0xb9cbd7));
  for(const z of [-12,12])for(const x of [0,26]){
    g.add(line([[x-1.6,.07,z-1.8],[x+1.6,.07,z-1.8],[x+1.6,.07,z+1.8],[x-1.6,.07,z+1.8],[x-1.6,.07,z-1.8]],0xd9aa5a,true));
    const empty=label('留空',{color:'#deb879',size:54,worldWidth:2.3});empty.position.set(x,.35,z);empty.material.depthTest=false;g.add(empty);
  }
  const title=label(`停车场 ${lot.id}`,{color:'#28466c',background:'#ffffff',worldWidth:12,size:53});title.position.set(13,1,-20);g.add(title);
  const open=label('右侧开口',{color:'#54718b',size:44,worldWidth:7});open.position.set(30,.6,0);g.add(open);
  const inside=label('通道',{color:'#9caebb',size:52,worldWidth:5});inside.position.set(13,.2,0);g.add(inside);
  g.add(line([[26,.08,-3],[24,.08,0],[26,.08,3]],0x8fa5b7));scene.add(g);
}
function plateMesh(text){
  const canvas=document.createElement('canvas');canvas.width=512;canvas.height=128;const c=canvas.getContext('2d');c.fillStyle='#1c5bc7';c.fillRect(0,0,512,128);c.strokeStyle='#e3efff';c.lineWidth=5;c.strokeRect(8,8,496,112);c.font='600 66px "PingFang SC",sans-serif';c.fillStyle='#fff';c.textAlign='center';c.textBaseline='middle';c.fillText(text,256,67);const t=new THREE.CanvasTexture(canvas);t.colorSpace=THREE.SRGBColorSpace;return new THREE.MeshBasicMaterial({map:t});
}
function makeCar(car,index){
  const g=new THREE.Group();g.position.set(car.x,.1,car.z);g.rotation.y=car.side==='left'?Math.PI/2:car.side==='bottom'?Math.PI:0;g.userData.vehicleId=car.id;
  const colors=[0x476988,0xf2f4f7,0x7b93a8,0x344c66,0x7f8d82,0xb88b6d,0xc3c9d1,0x5e7584,0xe6e8e8,0x5979a2];
  const body=mat(colors[index%colors.length],.33,.3);g.add(box(1.95,.66,4.25,body,0,.74,0));g.add(box(1.67,.61,2.12,body,0,1.25,-.18));
  g.add(box(1.7,.4,.07,glass,0,1.27,.87));g.add(box(1.7,.37,.07,glass,0,1.26,-1.23));g.add(box(.04,.38,1.65,glass,.85,1.26,-.18));g.add(box(.04,.38,1.65,glass,-.85,1.26,-.18));
  for(const x of [-1.01,1.01])for(const z of [-1.35,1.35]){const w=new THREE.Mesh(new THREE.CylinderGeometry(.42,.42,.21,18),rubber);w.rotation.z=Math.PI/2;w.position.set(x,.43,z);g.add(w);const hub=new THREE.Mesh(new THREE.CylinderGeometry(.23,.23,.225,12),alloy);hub.rotation.z=Math.PI/2;hub.position.copy(w.position);g.add(hub);}
  for(const x of [-.63,.63]){g.add(box(.39,.15,.06,mat(0xffefc0),x,.83,2.15));g.add(box(.39,.15,.06,mat(0xb53e3e),x,.83,-2.15));}
  const plateMaterial=plateMesh(car.plate);const front=new THREE.Mesh(new THREE.PlaneGeometry(1.1,.275),plateMaterial);front.position.set(0,.64,2.16);g.add(front);const rear=front.clone();rear.rotation.y=Math.PI;rear.position.z=-2.16;g.add(rear);
  const roof=new THREE.Mesh(new THREE.PlaneGeometry(1.6,.4),plateMaterial);roof.rotation.x=-Math.PI/2;roof.position.set(0,1.57,-.15);g.add(roof);
  const id=label(car.id,{color:'#f4f8ff',background:'#243e57',worldWidth:2.8,size:62});id.position.set(0,2.25,0);g.add(id);
  const outline=new THREE.Mesh(new THREE.RingGeometry(1.65,1.78,48),new THREE.MeshBasicMaterial({color:0x4285f4,transparent:true,opacity:.9,side:THREE.DoubleSide}));outline.rotation.x=-Math.PI/2;outline.position.y=.09;g.add(outline);
  const bay=new THREE.Group();bay.position.set(car.x,.1,car.z);bay.rotation.y=g.rotation.y;bay.add(line([[-1.5,0,-2.65],[-1.5,0,2.65],[1.5,0,2.65],[1.5,0,-2.65]],0xe0e8ee));scene.add(bay,g);
  const point=car.side==='top'?[car.x,car.z+4.5]:car.side==='left'?[car.x+4.5,car.z]:[car.x,car.z-4.5];
  const hover=new THREE.Mesh(new THREE.RingGeometry(.65,.75,40),new THREE.MeshBasicMaterial({color:0x63c9be,transparent:true,opacity:.6,side:THREE.DoubleSide}));hover.rotation.x=-Math.PI/2;hover.position.set(point[0],.13,point[1]);scene.add(hover);
  g.traverse(o=>{if(o.isMesh)pickable.push(o);});cars.set(car.id,{group:g,ring:outline,plateMaterial,plates:[front,rear,roof],plate:car.plate,hover});
}
function makeDrone(){
  const g=new THREE.Group();g.add(box(1.15,.35,.85,black,0,0,0));g.add(box(.7,.2,.48,mat(0x63778c),0,.22,0));
  const rotors=[];for(const x of [-.95,.95])for(const z of [-.85,.85]){
    const arm=box(Math.hypot(x,z),.12,.13,black,x/2,0,z/2);arm.rotation.y=-Math.atan2(z,x);g.add(arm);
    const motor=new THREE.Mesh(new THREE.CylinderGeometry(.13,.13,.22,16),alloy);motor.position.set(x,.1,z);g.add(motor);
    const rotor=new THREE.Group();rotor.position.set(x,.24,z);rotor.add(box(1.2,.025,.1,black),box(.1,.025,1.2,black));g.add(rotor);rotors.push(rotor);
    const disk=new THREE.Mesh(new THREE.CircleGeometry(.66,32),new THREE.MeshBasicMaterial({color:0x62788e,transparent:true,opacity:.09,side:THREE.DoubleSide}));disk.rotation.x=-Math.PI/2;disk.position.copy(rotor.position);g.add(disk);
    g.add(box(.06,.65,.06,alloy,x*.62,-.38,z*.6));
  }
  g.add(box(.22,.18,.22,black,0,-.35,.48));const marker=label('无人机',{color:'#fff',background:'#2465df',worldWidth:4,size:54});marker.position.y=1.7;g.add(marker);scene.add(g);return {group:g,rotors};
}
const drone=makeDrone();const trail=new THREE.Line(new THREE.BufferGeometry(),new THREE.LineBasicMaterial({color:0x2b78ef,transparent:true,opacity:.8}));scene.add(trail);
let initialized=false,trailLength=-1,trailEnd='';
let decisionHistoryKey='';
function renderDecisions(generation, decisions){
  const key=`${generation}:${decisions.length}`;
  if(key===decisionHistoryKey)return;
  decisionHistoryKey=key;
  $('decisionCount').textContent=`已记录 ${decisions.length} 轮模型决策`;
  const history=$('decisions');
  if(!decisions.length){
    const empty=document.createElement('p');
    empty.className='small';
    empty.textContent='尚无模型决策。';
    history.replaceChildren(empty);
    return;
  }
  history.replaceChildren(...decisions.toReversed().map(d=>{
    const card=document.createElement('div');
    card.className='decision';
    const title=document.createElement('strong');
    title.textContent=d.decision?`第 ${d.round} 轮 · ${d.decision.action} ${d.decision.vehicle_id||''}`:`第 ${d.round} 轮 · 无效决策`;
    const time=document.createElement('time');
    time.textContent=`${d.seconds.toFixed(2)} 秒`;
    const reason=document.createElement('p');
    reason.textContent=d.error||d.decision?.reason||'';
    card.append(time,title,reason);
    if(d.raw){
      const raw=document.createElement('pre');
      raw.textContent=d.raw;
      raw.style.cssText='font-size:.75rem;white-space:pre-wrap;overflow-wrap:anywhere';
      card.append(raw);
    }
    return card;
  }));
}
function renderState(next){
  state=next;
  if(!initialized){for(const lot of state.lots)parkingLot(lot);state.cars.forEach(makeCar);$('vehicle').replaceChildren(...state.cars.map(c=>{const o=document.createElement('option');o.value=c.id;o.textContent=`${c.lot} 停车场 · ${c.id}`;return o;}));initialized=true;$('loading').remove();drone.group.position.set(state.pose.x,state.pose.y,state.pose.z);}
  const observed=new Map(state.observed.map(o=>[o.id,o]));
  $('shuffle').textContent=state.seed===null?'打乱场内车牌':'恢复默认车牌';
  for(const car of state.cars){const view=cars.get(car.id);if(view.plate!==car.plate){view.plateMaterial.map.dispose();view.plateMaterial.dispose();view.plateMaterial=plateMesh(car.plate);view.plates.forEach(p=>p.material=view.plateMaterial);view.plate=car.plate;}view.ring.visible=selected===car.id||observed.has(car.id);view.ring.material.color.set(selected===car.id?0x4a90ff:0x35b887);view.hover.material.opacity=selected===car.id ? .9 : .16;}
  $('vehicle').value=selected;
  const coverage=`${state.observed.length} / ${state.cars.length}`;
  $('position').textContent=`${state.pose.x.toFixed(1)}, ${state.pose.z.toFixed(1)} 米`;$('height').textContent=`${state.pose.y.toFixed(1)} 米`;$('seen').textContent=coverage;$('distance').textContent=`${state.metrics.distance_m.toFixed(1)} 米`;
  const phases={idle:'待开始',running:state.mode==='qwen'?'Qwen 执行中':'场景调试中',stopped:'已停止',succeeded:'验收通过',error:'任务中断',not_found:'目标不存在'};$('phase').textContent=phases[state.phase]||state.phase;$('phase').className='badge '+(state.phase==='succeeded'?'success':state.phase==='error'?'error':'muted');
  $('taskFeedback').textContent=state.feedback;$('taskFeedback').className='feedback'+(state.phase==='succeeded'?' success':'');
  $('sceneStatus').textContent=state.motion?`${state.motion.action==='move'?'飞往':'车旁悬停'} ${state.motion.vehicle_id}`:state.hold?`稳定悬停确认 ${state.hold_seconds.toFixed(1)} / 3 秒`:`${state.phase==='succeeded'?'已找到目标 · ':''}本地高度 ${state.pose.y.toFixed(1)} 米`;
  const info=observed.get(selected);$('selectedInfo').textContent=info?`${selected} 已获得车牌：${info.plate}`:`${selected} 尚未经过，进入观测范围后会记录车牌。`;
  const autonomous=state.mode==='qwen'&&state.phase==='running';$('move').disabled=busy||autonomous;$('hover').disabled=busy||autonomous||!info;$('agent').disabled=busy||!health.qwen||autonomous;
  $('observationCount').textContent=`${coverage} 辆`;
  $('observations').replaceChildren(...state.observed.map(o=>{const row=document.createElement('tr');if(o.plate===state.target)row.className='target-row';for(const value of [o.lot+' 停车场',o.id,o.plate,`${o.x.toFixed(1)}, ${o.z.toFixed(1)}`,`${o.seconds.toFixed(1)} 秒`]){const td=document.createElement('td');td.textContent=value;row.append(td);}return row;}));
  const lastTrail=JSON.stringify(state.trail.at(-1));
  if(trailLength!==state.trail.length||lastTrail!==trailEnd){trail.geometry.dispose();trail.geometry=new THREE.BufferGeometry().setFromPoints(state.trail.map(p=>new THREE.Vector3(...p)));trailLength=state.trail.length;trailEnd=lastTrail;}
  renderDecisions(state.generation,state.decisions);
}
async function api(path,body){const r=await fetch(path,{method:body===undefined?'GET':'POST',headers:body===undefined?{}:{'Content-Type':'application/json'},body:body===undefined?undefined:JSON.stringify(body),cache:'no-store'});const result=await r.json();if(!r.ok)throw Error(result.error||'请求失败。');return result;}
let toastTimer;function showError(error){$('error').textContent=error.message||String(error);$('error').hidden=false;clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('error').hidden=true,7000);}
async function run(operation){if(busy)return;busy=true;try{await operation();}catch(e){showError(e);}finally{busy=false;if(state)renderState(state);}}
async function ensureTask(){if(state.phase!=='running'||state.target!==$('target').value.trim().toUpperCase())renderState(await api('/api/target',{target:$('target').value}));}
$('targetForm').onsubmit=e=>{e.preventDefault();run(async()=>renderState(await api('/api/target',{target:$('target').value})));};
$('vehicle').onchange=()=>{selected=$('vehicle').value;renderState(state);};
$('move').onclick=()=>run(async()=>{await ensureTask();renderState(await api('/api/move',{action:'move',vehicle_id:selected}));});
$('hover').onclick=()=>run(async()=>{await ensureTask();renderState(await api('/api/move',{action:'hover',vehicle_id:selected}));});
$('stop').onclick=async()=>{try{renderState(await api('/api/stop',{}));}catch(e){showError(e);}};
$('reset').onclick=()=>run(async()=>{renderState(await api('/api/reset',{seed:state.seed}));$('target').value=state.target;selected='A01';trailLength=-1;});
$('shuffle').onclick=()=>run(async()=>{renderState(await api('/api/reset',{seed:state.seed===null?Math.floor(Math.random()*1000000):null}));$('target').value=state.target;selected='A01';trailLength=-1;});
$('speed').oninput=()=>$('speedValue').textContent=`${$('speed').value} 米/秒`;$('speed').onchange=()=>api('/api/settings',{speed:Number($('speed').value)}).catch(showError);
$('agent').onclick=()=>run(async()=>renderState(await api('/api/qwen/start',{target:$('target').value})));
$('export').onclick=async()=>{try{const report=await api('/api/report');const url=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download='parking-scene-report.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}catch(e){showError(e);}};
$('topView').onclick=()=>{camera.position.set(2,92,.01);controls.target.set(2,0,0);controls.update();};$('perspective').onclick=()=>{camera.position.set(36,68,78);controls.target.set(2,0,0);controls.update();};
let pointerStart;renderer.domElement.addEventListener('pointerdown',e=>{pointerStart=[e.clientX,e.clientY];});renderer.domElement.addEventListener('pointerup',e=>{if(!pointerStart||Math.hypot(e.clientX-pointerStart[0],e.clientY-pointerStart[1])>5)return;const rect=renderer.domElement.getBoundingClientRect();const pointer=new THREE.Vector2((e.clientX-rect.left)/rect.width*2-1,-(e.clientY-rect.top)/rect.height*2+1);const ray=new THREE.Raycaster();ray.setFromCamera(pointer,camera);const hit=ray.intersectObjects(pickable,false)[0];if(hit){let o=hit.object;while(o&&!o.userData.vehicleId)o=o.parent;if(o){selected=o.userData.vehicleId;renderState(state);}}});
new ResizeObserver(()=>{const w=viewport.clientWidth,h=viewport.clientHeight;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}).observe(viewport);
let last=performance.now();function animate(now){const dt=Math.min(.1,(now-last)/1000);last=now;if(state){drone.group.position.lerp(new THREE.Vector3(state.pose.x,state.pose.y,state.pose.z),1-Math.exp(-dt*13));const diff=Math.atan2(Math.sin(state.pose.yaw-drone.group.rotation.y),Math.cos(state.pose.yaw-drone.group.rotation.y));drone.group.rotation.y+=diff*Math.min(1,dt*8);drone.rotors.forEach((r,i)=>r.rotation.y+=(i%2?-1:1)*dt*28);}controls.update();renderer.render(scene,camera);requestAnimationFrame(animate);}requestAnimationFrame(animate);
async function poll(){if(polling)return;polling=true;try{renderState(await api('/api/state'));}catch(e){showError(e);}finally{polling=false;}}
async function checkHealth(){try{health=await api('/api/health');const label=health.model_label||'Qwen';$('modelStatus').textContent=label+(health.qwen?' 已连接':' 未连接');$('modelStatus').className='badge '+(health.qwen?'success':'muted');$('modelHint').textContent=health.qwen?`${health.model} · ${health.thinking ? "思考模式已开启" : "思考模式已关闭"}。程序按完整车牌确认目标车位，模型根据确认结果和待搜索车位决定行动。`:`本地场景可以独立操作。${label} 尚未连接，未启动模型任务。`;if(state)renderState(state);}catch(e){$('modelStatus').textContent='连接检查失败';}}
poll();checkHealth();setInterval(poll,120);setInterval(checkHealth,5000);
window.parkingDebug={getState:()=>state,select:id=>{selected=id;renderState(state);}};
