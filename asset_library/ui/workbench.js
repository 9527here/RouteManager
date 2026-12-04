import {shownJoint,showContactText} from './robot-joints.js';
import {WorkbenchViewer} from './viewer.js';
import {identify, JointMap, limits, previewPoses} from './joint-map.js';

const $ = id => document.getElementById(id);
const query = new URLSearchParams(location.search);
const assetId = query.get('asset');
const search = document.querySelector('.nav-search input');
search.value = query.get('q') || '';
document.addEventListener('keydown',e=>{
  if(e.key==='/' && !['INPUT','TEXTAREA','SELECT'].includes(document.activeElement.tagName)){
    e.preventDefault();search.focus();
  }
});
const catalogQuery = new URLSearchParams(query);
catalogQuery.delete('tab');
const listQuery = new URLSearchParams(catalogQuery);
listQuery.delete('asset');
for (const id of ['back','library','backToList']) $(id).href = listQuery.size ? '/?' + listQuery : '/';
catalogQuery.set('tab','info');
$('details').href = '/?' + catalogQuery;
const kindName = {revolute:'旋转关节',prismatic:'直线关节',fixed:'固定关节',spherical:'球关节',distance:'距离约束'};
const fmt = new Intl.NumberFormat('zh-CN',{maximumFractionDigits:2});
const coordinate = (j,v) => j.kind==='prismatic' ? v*1000 : v;
const units = (j,v) => fmt.format(Math.abs(coordinate(j,v))<.005?0:coordinate(j,v)) + (j.kind==='prismatic'?' mm':'°');
const clamp = (v,a,b) => Math.max(a, Math.min(b,v));
const fraction = (v,[a,b]) => b>a ? clamp((v-a)/(b-a),0,1) : 0;
const pause = ms => new Promise(resolve=>setTimeout(resolve,ms));
let viewer,rig,names,map,poses=[],selected=-1,activePose=0,playFrame=0,playing=false,noticeTimer;
const keys = new Map(), displayed = new Map();

async function get(path) {
  const response = await fetch(path);
  const payload = await response.json();
  if (!response.ok) throw new Error(payload.error || '请求失败');
  return payload;
}
async function ready(path) {
  for(let i=0;i<120;i++) {
    const response=await get(path);
    if(response.state==='ready') return response;
    if(!['loading','building','queued','pending'].includes(response.state)) throw new Error(response.error || '此资产暂不可用');
    await pause(800);
  }
  throw new Error('读取超时，请刷新页面重试');
}
function notice(message) {
  clearTimeout(noticeTimer);
  $('notice').textContent=message;$('notice').hidden=false;
  noticeTimer=setTimeout(()=>{$('notice').hidden=true;},4200);
}
function stop() {
  playing=false;
  cancelAnimationFrame(playFrame);
  $('play').textContent='▶ 播放动作';$('play').setAttribute('aria-pressed','false');
}
function markPose(index) {
  activePose=index;
  Array.from($('poses').children).forEach((button,i)=>button.setAttribute('aria-pressed',String(i===index)));
}
function select(index) {
  if(playing) stop();
  selected=index;viewer.selectJoint(index);
  const j=rig.joints[index], n=names[index];
  $('jointName').textContent=n.group===n.label?n.label:n.group+' · '+n.label;
  $('rawName').textContent=j.name;
  $('axis').textContent=['revolute','prismatic'].includes(j.kind)?j.axis_name+' 轴':kindName[j.kind]||'约束';
  const [lo,hi]=limits(j,viewer.size);
  $('position').min=coordinate(j,lo);$('position').max=coordinate(j,hi);
  $('position').disabled=!j.movable;$('home').disabled=!j.movable;
  $('limits').textContent=j.movable
    ? (j.lower==null||j.upper==null?'预览范围 ':'限位 ')+units(j,lo)+' ～ '+units(j,hi)+'　·　初始 '+units(j,j.rest)
    : j.gripper_side?'此预览没有可动指片几何':j.closed_loop?'闭环约束 · 位置只读':!j.enabled?'USD 中已禁用':'固定或受约束 · 位置只读';
  const drive=j.drives.find(d=>d.axis===(j.kind==='prismatic'?'linear':'angular')) || j.drives[0];
  const effort=drive?.max_force, power=j.kind==='prismatic'?1:2;
  const effortText=Number.isFinite(effort)
    ? fmt.format(effort*rig.kilograms_per_unit*rig.meters_per_unit**power)+(power===1?' N':' N·m')
    : effort === '+∞' ? '无限制' : '未声明';
  const val=v=>v==null?'未声明':typeof v==='number'?fmt.format(v):v;
  const driveName=drive ? ({force:'力驱动',acceleration:'加速度驱动'}[drive.type] || (drive.axis==='linear'?'线性驱动':'角驱动')) : '未声明';
  const params=[['关节类型',kindName[j.kind]||j.kind],['子连杆质量',j.child_mass_kg==null?'未声明':fmt.format(j.child_mass_kg)+' kg'],
    ['驱动',driveName],...(drive?[['刚度 / 阻尼（源值）',val(drive.stiffness)+' / '+val(drive.damping)]]:[]),[power===1?'最大驱动力':'最大驱动力矩',effortText]];
  $('params').replaceChildren(...params.map(([key,value])=>{
    const row=document.createElement('div'),dt=document.createElement('dt'),dd=document.createElement('dd');
    dt.textContent=key;dd.textContent=value;row.append(dt,dd);return row;
  }));
  refresh();
  const button=keys.get(index)?.button, list=$('groups').parentElement;
  if(button && list.scrollHeight>list.clientHeight && !matchMedia('(max-width:750px)').matches) {
    const details=button.closest('details');
    if(details) details.open=true;
    const box=button.getBoundingClientRect(), bounds=list.getBoundingClientRect();
    if(box.bottom>bounds.bottom || box.top<bounds.top) list.scrollTop+=box.top-bounds.top-35;
  }
}
function refresh() {
  const values=viewer.rig.values;
  rig.joints.forEach((j,i)=>{
    if (!shownJoint(j,i)) return;
    const active=i===selected,value=values[i],last=displayed.get(i);
    if(last?.value===value && last.active===active)return;
    displayed.set(i,{value,active});
    const text=j.movable?units(j,value):'只读',range=limits(j,viewer.size),t=fraction(value,range);
    const key=keys.get(i);key.button.setAttribute('aria-pressed',active);
    key.button.style.setProperty('--amount',(t*100)+'%');key.output.textContent=text;
    map.update(i,active,coordinate(j,value),range.map(v=>coordinate(j,v)),text);
  });
  const j=rig.joints[selected],value=values[selected],t=fraction(value,limits(j,viewer.size));
  const label=j.movable?units(j,value):'只读';
  $('value').textContent=label;$('position').value=coordinate(j,value);$('position').setAttribute('aria-valuetext',label);
  $('gaugeHand').style.transform='rotate('+(-126+t*252)+'deg)';
  $('gaugeFill').style.strokeDasharray=(t*100)+' 100';
  $('pinLabel').textContent=$('jointName').textContent+'　'+label;
  viewer.requestRender();
}
function write(index,value) {
  if(!rig.joints[index].movable)return;
  if(playing) stop();
  markPose(-1);viewer.setJointValue(index,value);viewer.poseChanged();refresh();
}
function buildGroups() {
  const grouped = new Map();
  rig.joints.forEach((j,i)=>{
    if (!shownJoint(j,i)) return;
    const key=j.movable || j.gripper_side ? names[i].group :'固定与约束';
    if(!grouped.has(key)) grouped.set(key,[]);
    grouped.get(key).push(i);
  });
  const order=['右臂','左臂','躯干','头颈','左夹爪','右夹爪','底盘','相机','固定与约束'];
  const rank=key=>key==='固定与约束'?99:order.includes(key)?order.indexOf(key):80;
  for(const [group,indices] of [...grouped].sort((a,b)=>rank(a[0])-rank(b[0]))) {
    const fixed=group==='固定与约束',section=document.createElement(fixed?'details':'section');
    section.className='joint-group';
    const head=document.createElement(fixed?'summary':'h3'),count=document.createElement('small');
    head.textContent=group;count.textContent=indices.length;head.append(count);
    const grid=document.createElement('div');grid.className='joint-grid';
    for(const i of indices) {
      const j=rig.joints[i],button=document.createElement('button'),name=document.createElement('span');
      const output=document.createElement('b');
      button.className='joint-key';button.title=j.name;button.setAttribute('aria-label',(fixed?'约束':names[i].group)+' '+names[i].label+' '+j.name);
      name.textContent=names[i].label;button.append(name,output);
      if(j.movable) button.append(document.createElement('i'));
      button.addEventListener('click',()=>select(i));
      button.addEventListener('pointerenter',()=>viewer.hoverJoint(i));
      button.addEventListener('pointerleave',()=>viewer.hoverJoint(-1));
      grid.append(button);keys.set(i,{button,output});
    }
    section.append(head,grid);$('groups').append(section);
  }
}
function setPose(index) {
  stop();const pair=viewer.rig.setPose(poses[index].values);viewer.poseChanged();markPose(pair?-1:index);refresh();
}
function play() {
  if(playing){stop();return;}
  const start=viewer.rig.values.slice();
  const sequence=[start,...poses.slice(1).map(p=>p.values),poses[0].values];
  playing=true;markPose(-1);$('play').setAttribute('aria-pressed','true');$('play').textContent='Ⅱ 暂停动作';
  const started=performance.now(),segment=1600;
  let last=0;
  function tick(now) {
    if(!playing)return;
    const elapsed=(now-started)/segment, index=Math.floor(elapsed);
    if(index>=sequence.length-1){setPose(0);return;}
    if(now-last>=32) {
      last=now;
      const t=elapsed-index,ease=t*t*(3-2*t);
      const pair=viewer.rig.setPose(sequence[index].map((v,i)=>v+(sequence[index+1][i]-v)*ease));
      viewer.poseChanged();refresh();
      if(pair){stop();return;}
    }
    playFrame=requestAnimationFrame(tick);
  }
  playFrame=requestAnimationFrame(tick);
}
async function toggleColliders() {
  const button=$('colliders');
  button.disabled=true;
  try{
    if(!viewer.colliderRoot){
      button.textContent='读取碰撞体…';
      const result=await ready('/api/colliders/'+assetId);
      await viewer.loadColliders(result.url);
      viewer.colliderRoot.visible=false;
    }
    const visible=!viewer.colliderRoot.visible;
    viewer.colliderRoot.visible=visible;button.setAttribute('aria-pressed',visible);
    if(visible)notice('青色叠加显示 USD 碰撞源几何，随连杆运动。');
    viewer.requestRender();
  }catch(error){notice(error.message);}
  finally{button.textContent='碰撞体';button.disabled=false;}
}
async function init() {
  if(!assetId)throw new Error('请从资产列表选择机器人');
  const asset=await get('/api/assets/'+encodeURIComponent(assetId));
  $('assetName').textContent=asset.name;$('filename').textContent=asset.filename;document.title=asset.name+' · 关节工作台';
  if(asset.category!=='机器人'||asset.availability!=='local')throw new Error('此工作台需要本机机器人模型');
  viewer=new WorkbenchViewer($('model'));
  const preview=await ready('/api/preview/'+assetId);
  $('loading').textContent='正在加载三维几何与关节…';
  const [,result]=await Promise.all([viewer.load(preview.model_url),ready('/api/articulation/'+assetId)]);
  rig=result.rig;names=rig.joints.map(identify);
  const movable=rig.joints.filter((j,i)=>j.movable && shownJoint(j,i)).length;
  $('rigInfo').textContent=rig.body_count+' 个刚体　/　'+rig.joints.length+' 个关节';
  if(!rig.joints.length){
    $('loading').hidden=true;document.querySelector('aside').hidden=true;
    document.querySelector('main').classList.add('static-model');
    document.querySelector('.stage-hint').textContent='静态外观 · 拖背景旋转 · 滚轮缩放';
    $('rigInfo').textContent='静态外观 · USD 未声明关节';
    return;
  }
  $('loading').textContent='正在准备防穿模检测…';
  const guard=await viewer.prepareGuard(assetId);
  viewer.setRig(rig,guard);
  const status=$('collisionStatus');
  status.textContent='防穿模已启用'+(guard.approximate?' · 含近似凸包':'');
  status.hidden=false;
  viewer.onContact=labels=>{
    status.classList.toggle('blocked',Boolean(labels));
    if(labels)showContactText(status,'已阻挡',labels);
    else status.textContent='防穿模已启用'+(guard.approximate?' · 含近似凸包':'');
  };
  viewer.onJointPick=select;viewer.onDirectChange=write;
  viewer.jointLabel=i=>names[i].group+' · '+names[i].label+'　'+(rig.joints[i].movable?units(rig.joints[i],viewer.rig.values[i]):'只读');
  buildGroups();
  map=new JointMap($('bodyMap'),rig,select,(i,delta)=>{
    const [lo,hi]=limits(rig.joints[i],viewer.size);
    write(i,clamp(viewer.rig.values[i]+(hi-lo)*delta,lo,hi));
  });
  $('mapPanel').hidden=!movable;
  if(matchMedia('(max-width:750px)').matches)$('mapPanel').open=false;
  poses=previewPoses(rig,names,viewer.size);
  poses.forEach((p,i)=>{
    const button=document.createElement('button');button.textContent=p.label;
    button.addEventListener('click',()=>setPose(i));$('poses').append(button);
  });
  $('play').disabled=poses.length<2;$('colliders').disabled=!rig.collision_count;
  $('jointCount').textContent=movable+' 个独立控件';
  $('tools').hidden=false;$('loading').hidden=true;markPose(0);
  let first=names.findIndex((n,i)=>n.armIndex===1 && n.side==='右' && rig.joints[i].movable);
  if(first<0)first=Math.max(0,rig.joints.findIndex((j,i)=>j.movable && shownJoint(j,i)));
  select(first);
  $('position').addEventListener('input',()=>write(selected,Number($('position').value)/(rig.joints[selected].kind==='prismatic'?1000:1)));
  $('home').addEventListener('click',()=>{
    stop();markPose(-1);
    const values=viewer.rig.values.slice();values[selected]=rig.joints[selected].rest;viewer.rig.setPose(values);viewer.poseChanged();refresh();
  });
  $('play').addEventListener('click',play);
  $('camera').addEventListener('click',()=>viewer.reset());
  $('colliders').addEventListener('click',toggleColliders);
  $('pins').addEventListener('click',()=>{
    const visible=!viewer.rig.group.visible;
    viewer.showJointMarkers(visible);$('pins').setAttribute('aria-pressed',visible);
  });
  document.addEventListener('visibilitychange',()=>{if(document.hidden && playing)stop();});
}
init().catch(error=>{$('loading').hidden=false;$('loading').textContent='工作台暂不可用 · '+error.message;});
