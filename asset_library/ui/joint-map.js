import * as THREE from 'three';
import {shownJoint} from './robot-joints.js';

const sides = {l:'左',r:'右',left:'左',right:'右'};
const terms = {
  pitch:'俯仰', yaw:'偏航', roll:'横滚', lift:'升降', torso:'躯干', head:'头部', chest:'胸部',
  camera:'相机', neck:'颈部', wheel:'车轮', caster:'转向', front:'前', rear:'后', base:'基座',
  inner:'内指', outer:'外指', pad:'指垫', slip:'滑块', closure:'闭环', support:'支撑',
  main:'主杆', center:'中部', in:'内杆', end:'末端', body:'躯干', chassis:'底盘',
};
export function identify(joint) {
  if (joint.gripper_side) {
    const side = joint.gripper_side === 'left' ? '左' : '右';
    return {group:side+'夹爪', label:'开合', side};
  }
  const name = joint.name.toLowerCase().replace(/^idx\d+_/, '');
  const parts = name.split('_');
  const side = sides[parts.find(p => p in sides)] || '';
  let group = '其他';
  if (/wheel|caster|chassis/.test(name)) group = '底盘';
  else if (/gripper|finger|^ee_/.test(name)) group = side+'夹爪';
  else if (/arm|shoulder|elbow|wrist/.test(name)) group = side+'臂';
  else if (/head|neck/.test(name)) group = '头颈';
  else if (/leg|hip|knee|ankle/.test(name)) group = side+'腿';
  else if (/camera/.test(name)) group = '相机';
  else if (/torso|body|lift|waist/.test(name)) group = '躯干';
  const match = name.match(/(?:arm_(?:[lr]_)?joint|(?:left|right)_arm_)(\d+)/);
  if (match) return {group, label:'J'+match[1], armIndex:Number(match[1]), side};
  const label = parts.flatMap((p,i) => {
    if ((i === 0 || i === 1) && sides[p] && group !== '底盘') return [];
    if (/^(arm|gripper|joint|to)$/.test(p)) return [];
    const wheel = p.match(/^([lr])wheel$/);
    if (wheel) return [sides[wheel[1]]+'轮'];
    const jointNumber = p.match(/^joint(\d+)$/);
    if (jointNumber) return ['J'+jointNumber[1]];
    return [terms[p] || sides[p] || p];
  }).join(' ');
  return {group, label:label || group+'驱动', side};
}

export function limits(j,size) {
  const amplitude = j.kind === 'prismatic' ? Math.min(1,Math.max(.03,size/2)) : 180;
  return [j.lower ?? j.rest-amplitude,j.upper ?? j.rest+amplitude];
}

// 用源关节框架计算两个展示姿态。目标是让腕端沿侧向或竖直方向伸展。
export function previewPoses(data, names, size) {
  const rest = data.joints.map(j => j.rest);
  const poses = [{label:'初始姿态',values:rest}];
  const arms = ['左','右'].map(side => names.map((n,i) => ({...n,i}))
    .filter(n => n.side === side && n.armIndex && data.joints[n.i].movable)
    .sort((a,b) => a.armIndex-b.armIndex)).filter(arm => arm.length >= 3);
  for (const [label,sideways] of [['垂臂预览',false],['侧展预览',true]]) {
    if (!arms.length) break;
    const values = rest.slice();
    for (const arm of arms) {
      const pivots = arm.map(n => new THREE.Vector3(...data.joints[n.i].pivot));
      const direction = sideways ? new THREE.Vector3(0,0,arm[0].side === '左' ? -1 : 1) : new THREE.Vector3(0,-1,0);
      const chain = arm.slice(0,-1);
      const score = () => {
        const matrix = new THREE.Matrix4();
        let sum = 0;
        chain.forEach((n,k) => {
          const joint = data.joints[n.i], p = pivots[k];
          const angle = THREE.MathUtils.degToRad(values[n.i]-joint.rest);
          matrix.multiply(new THREE.Matrix4().makeTranslation(p.x,p.y,p.z))
            .multiply(new THREE.Matrix4().makeRotationAxis(new THREE.Vector3(...joint.axis),angle))
            .multiply(new THREE.Matrix4().makeTranslation(-p.x,-p.y,-p.z));
          const point = pivots[k+1].clone().applyMatrix4(matrix).sub(pivots[0]);
          sum += point.dot(direction) * (k === chain.length-1 ? 3 : 1);
        });
        return sum;
      };
      for (const step of [40,20,10,5]) {
        for (let pass=0;pass<4;pass++) {
          let changed = false;
          for (const n of chain) {
            const joint = data.joints[n.i], old = values[n.i];
            let best = old, highest = score();
            const [min,max] = limits(joint,size);
            for (const sign of [-1,1]) {
              values[n.i] = THREE.MathUtils.clamp(old+sign*step,min,max);
              const trial = score();
              if (trial > highest+1e-5) {highest=trial; best=values[n.i];}
            }
            values[n.i] = best;
            changed ||= best !== old;
          }
          if (!changed) break;
        }
      }
    }
    poses.push({label,values});
  }
  const lift = data.joints.findIndex((j,i) => j.movable && j.kind==='prismatic' && names[i].group==='躯干');
  if (lift >= 0 || poses.length === 1) {
    const i = lift >= 0 ? lift : data.joints.findIndex((j,i) => j.movable && shownJoint(j,i));
    if (i >= 0) {
      const j = data.joints[i], values = rest.slice(), [lo,hi] = limits(j,size);
      const far = Math.abs(lo-j.rest) > Math.abs(hi-j.rest) ? lo : hi;
      values[i] += Math.sign(far-j.rest)*Math.min(Math.abs(far-j.rest)*.55,j.kind==='prismatic' ? size*.25 : 65);
      poses.push({label:lift>=0?'升降预览':'行程示例',values});
    }
  }
  return poses;
}

const makeSvg = type => document.createElementNS('http://www.w3.org/2000/svg',type);
export class JointMap {
  constructor(svg, data, select, adjust) {
    this.dots = new Map();
    const entries = data.joints.map((j,i) => ({i,x:-j.pivot[2],y:-j.pivot[1]})).filter(p=>data.joints[p.i].movable && shownJoint(data.joints[p.i],p.i));
    if (!entries.length) return;
    const ext = key => [Math.min(...entries.map(p=>p[key])),Math.max(...entries.map(p=>p[key]))];
    const [left,right]=ext('x'), [top,bottom]=ext('y');
    const scale = Math.min(193/Math.max(.001,right-left),123/Math.max(.001,bottom-top));
    const byIndex = new Map(), incoming = new Map(data.edges.map(edge=>[edge.child,edge]));
    entries.forEach(p => {p.x=115+(p.x-(left+right)/2)*scale;p.y=78+(p.y-(top+bottom)/2)*scale;byIndex.set(p.i,p);});
    // 同轴关节的正面投影会重合，以小间距错开，仍保留真实连杆连接。
    for (let round=0;round<65;round++) for(let a=0;a<entries.length;a++) for(let b=a+1;b<entries.length;b++) {
      const p=entries[a],q=entries[b],dx=q.x-p.x,dy=q.y-p.y,d=Math.hypot(dx,dy);
      if (d>=10.5) continue;
      const angle=d>.001?Math.atan2(dy,dx):(a*2.4+b*1.1);
      const n=(10.5-d)*.48;
      p.x=THREE.MathUtils.clamp(p.x-Math.cos(angle)*n,7,223);q.x=THREE.MathUtils.clamp(q.x+Math.cos(angle)*n,7,223);
      p.y=THREE.MathUtils.clamp(p.y-Math.sin(angle)*n,7,149);q.y=THREE.MathUtils.clamp(q.y+Math.sin(angle)*n,7,149);
    }
    for (const edge of data.edges) {
      const child=byIndex.get(edge.joint);
      if (!child) continue;
      let prev=incoming.get(edge.parent);
      while(prev && !byIndex.has(prev.joint)) prev=incoming.get(prev.parent);
      if (!prev) continue;
      const parent=byIndex.get(prev.joint), line=makeSvg('line');
      for (const [key,value] of Object.entries({x1:parent.x,y1:parent.y,x2:child.x,y2:child.y})) line.setAttribute(key,value);
      svg.append(line);
    }
    entries.forEach(p => {
      const dot=makeSvg('circle'), title=makeSvg('title'), joint=data.joints[p.i];
      dot.setAttribute('cx',p.x);dot.setAttribute('cy',p.y);dot.setAttribute('r',4);
      dot.setAttribute('tabindex','0');dot.setAttribute('role','slider');dot.setAttribute('aria-label',joint.name);
      title.textContent=joint.name;dot.append(title);svg.append(dot);this.dots.set(p.i,dot);
      dot.addEventListener('focus',()=>select(p.i));
      let pointer;
      dot.addEventListener('pointerdown',e=>{
        if(e.button!==0)return;
        e.preventDefault();select(p.i);dot.setPointerCapture(e.pointerId);pointer={id:e.pointerId,x:e.clientX,y:e.clientY};
      });
      dot.addEventListener('pointermove',e=>{
        if(!pointer||pointer.id!==e.pointerId)return;
        const delta=(e.clientX-pointer.x)-(e.clientY-pointer.y)*.6;
        pointer.x=e.clientX;pointer.y=e.clientY;adjust(p.i,delta/155);
      });
      for (const event of ['pointerup','pointercancel','lostpointercapture']) dot.addEventListener(event,()=>{pointer=null});
      dot.addEventListener('keydown',e=>{
        const delta={ArrowRight:.01,ArrowUp:.01,ArrowLeft:-.01,ArrowDown:-.01,Home:-Infinity,End:Infinity}[e.key];
        if(delta!==undefined){e.preventDefault();select(p.i);adjust(p.i,delta);}
      });
    });
  }
  update(i,active,value,range,text) {
    const dot=this.dots.get(i);
    if(!dot)return;
    dot.classList.toggle('active',active);dot.setAttribute('r',active?5.5:4);
    dot.setAttribute('aria-valuemin',range[0]);dot.setAttribute('aria-valuemax',range[1]);
    dot.setAttribute('aria-valuenow',value);dot.setAttribute('aria-valuetext',text);
  }
}
