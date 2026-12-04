import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import RAPIER from '/vendor/rapier-0.17.3/rapier.es.js';

// 世界坐标为米。留出 0.2 mm 预览间隙，源姿态已接触的配对允许退离。
const GAP = .0002, EPS = .00001;
// 碰撞核以厘米工作，避免其单精度凸包容差把毫米级指片退化为平面。
const CM = 100;
const IDENTITY = new THREE.Matrix4();
const delay = ms => new Promise(resolve=>setTimeout(resolve,ms));
let initialized;
export async function loadGuard(assetId, floorY, size) {
  initialized ??= RAPIER.init();
  let result;
  for (let i=0;i<120;i++) {
    const response=await fetch('/api/guard/'+encodeURIComponent(assetId));
    result=await response.json();
    if(!response.ok || !['ready','loading'].includes(result.state)) throw new Error(result.error || '未能读取碰撞几何');
    if(result.state==='ready') break;
    await delay(750);
  }
  if(!result.url) throw new Error('碰撞几何准备超时');
  const [gltf]=await Promise.all([new GLTFLoader().loadAsync(result.url),initialized]);
  const meta=gltf.parser.json.scenes[0].extras.guard, entries=[];
  gltf.scene.traverse(node=>{
    if(!node.isMesh)return;
    const index=gltf.parser.associations.get(node)?.nodes;
    const [body,group]=meta.parts[gltf.parser.json.nodes[index].name];
    const positions=node.geometry.getAttribute('position');
    entries.push({body,group,points:positions.array});
    node.geometry.dispose();node.material.dispose();
  });
  return new CollisionGuard(entries,meta,floorY,size);
}

function sameMotion(a,b) {
  const x=a.elements,y=b.elements;
  for(let i=0;i<16;i++) if(Math.abs(x[i]-y[i])>1e-10)return false;
  return true;
}
function bodyName(path) {
  const name=path.split('/').pop();
  const arm=name.match(/^(left|right)_arm_(\d+)_link$/);
  if(arm)return (arm[1]==='right'?'右臂':'左臂')+'第 '+arm[2]+' 连杆';
  return {__floor__:'地面',__world__:'场景',torso_link:'躯干',base_link:'基座',head_link:'头部'}[name] || name;
}

export class CollisionGuard {
  constructor(entries,meta,floorY,size) {
    this.world=new RAPIER.World({x:0,y:0,z:0});
    this.size=size;
    this.bodies=new Map();this.groups=[];this.parts=[];
    this.allowance=new Map();
    this.approximate=meta.fallbackBodies>0 || meta.convexApproximations>0;
    try {
      for(const entry of entries) {
        const box=new THREE.Box3().setFromArray(entry.points);
        const center=box.getCenter(new THREE.Vector3()), half=box.getSize(new THREE.Vector3()).multiplyScalar(.5);
        const points=new Float32Array(entry.points);
        for(let i=0;i<points.length;i+=3){
          points[i]=(points[i]-center.x)*CM;points[i+1]=(points[i+1]-center.y)*CM;points[i+2]=(points[i+2]-center.z)*CM;
        }
        const desc=RAPIER.ColliderDesc.convexHull(points);
        if(!desc) throw new Error('无法建立连杆凸包');
        this.addPart(entry.body,entry.group,center,half,desc);
      }
      const floorGroup=this.groups.length;
      const ground=new RAPIER.ColliderDesc(new RAPIER.HalfSpace({x:0,y:1,z:0}));
      this.addPart('__floor__',floorGroup,new THREE.Vector3(0,floorY,0),new THREE.Vector3(),ground);
      const pairs=[...meta.allowed,...Array.from({length:floorGroup},(_,i)=>[i,floorGroup])];
      this.pairs=pairs.map(([a,b])=>[this.groups[a],this.groups[b]]);
      this.update(new Map(),0);
      this.evaluate(true,true);
      this.commit();
    }catch(error){this.dispose();throw error;}
  }
  addPart(path,index,center,half,desc) {
    let body=this.bodies.get(path);
    if(!body){
      body={path,previous:new THREE.Matrix4(),current:new THREE.Matrix4(),delta:new THREE.Matrix4(),
        rotation:new THREE.Quaternion(),orientation:new THREE.Quaternion()};
      this.bodies.set(path,body);
    }
    const group=this.groups[index]??={body,parts:[],bounds:new THREE.Box3()};
    const part={id:this.parts.length,center,half,radius:half.length(),body,
      here:center.clone(),before:center.clone(),velocity:new THREE.Vector3(),castVelocity:new THREE.Vector3(),bounds:new THREE.Box3(),
      lastBounds:new THREE.Box3(),swept:new THREE.Box3(),collider:this.world.createCollider(desc)};
    this.parts.push(part);group.parts.push(part);
  }
  update(matrices,arc) {
    for(const body of this.bodies.values()){
      body.current.copy(matrices.get(body.path) || IDENTITY);
      body.rotation.setFromRotationMatrix(body.current);
      body.delta.copy(body.previous).invert().premultiply(body.current);
      body.angle=body.rotation.angleTo(body.orientation);
      body.moved=!sameMotion(body.delta,IDENTITY);
    }
    for(const group of this.groups){
      group.bounds.makeEmpty();
      for(const p of group.parts){
        const b=p.body,e=b.current.elements,h=p.half,c=p.here.copy(p.center).applyMatrix4(b.current);
        // 源姿态 AABB 的旋转外包盒只作粗筛，最终按独立凸包查接触。
        const x=Math.abs(e[0])*h.x+Math.abs(e[4])*h.y+Math.abs(e[8])*h.z;
        const y=Math.abs(e[1])*h.x+Math.abs(e[5])*h.y+Math.abs(e[9])*h.z;
        const z=Math.abs(e[2])*h.x+Math.abs(e[6])*h.y+Math.abs(e[10])*h.z;
        p.bounds.min.set(c.x-x,c.y-y,c.z-z);p.bounds.max.set(c.x+x,c.y+y,c.z+z);
        if(b.path==='__floor__'){
          p.bounds.min.set(-Infinity,-Infinity,-Infinity);
          p.bounds.max.set(Infinity,c.y,Infinity);
        }
        p.velocity.copy(p.before).sub(c);
        p.castVelocity.copy(p.velocity).multiplyScalar(CM);
        p.turn=b.moved ? b.angle*p.radius+arc : 0;
        p.swept.copy(p.bounds).union(p.lastBounds).expandByScalar(GAP+p.turn);
        group.bounds.union(p.swept);
        p.collider.setTranslation({x:c.x*CM,y:c.y*CM,z:c.z*CM});p.collider.setRotation(b.rotation);
      }
    }
  }
  evaluate(initial, fine) {
    this.changes=[];
    for(const [g,h] of this.pairs){
      if(!initial && sameMotion(g.body.delta,h.body.delta))continue;
      if(!g.bounds.intersectsBox(h.bounds))continue;
      for(const a of g.parts)for(const b of h.parts){
        if(!a.swept.intersectsBox(b.swept))continue;
        const key=Math.min(a.id,b.id)*this.parts.length+Math.max(a.id,b.id);
        const prior=this.allowance.get(key) ?? GAP;
        const rotation=a.turn+b.turn;
        const travel=a.velocity.distanceTo(b.velocity)+rotation;
        const contact=a.collider.contactCollider(b.collider,CM*(GAP+travel+EPS));
        const distance=contact ? contact.distance/CM : Infinity;
        let blocked=!initial && distance<prior-EPS;
        if(!blocked && !initial && prior===GAP && distance<=GAP+travel+EPS && !(fine && distance>travel+EPS)) {
          // 从候选姿态向上一步反向扫掠，可辨认起点和终点都在薄障碍外的跨越。
          // 旋转在大步上膨胀查询距离，接近障碍时细分弧线再决定是否停下。
          const padding=fine ? 0 : rotation;
          const hit=a.collider.castCollider(a.castVelocity,b.collider,b.castVelocity,CM*Math.max(0,GAP-EPS+padding),1,false);
          blocked=Boolean(hit) || (!fine && rotation>EPS && distance<GAP+rotation);
        }
        if(blocked)return [a,b];
        if(initial || prior<GAP) this.changes.push([key,Math.min(GAP,initial?distance:Math.max(prior,distance))]);
      }
    }
    return null;
  }
  commit() {
    for(const [key,distance] of this.changes){
      if(distance>=GAP)this.allowance.delete(key);
      else this.allowance.set(key,distance);
    }
    for(const body of this.bodies.values()){
      body.previous.copy(body.current);body.orientation.copy(body.rotation);
    }
    for(const part of this.parts){
      part.before.copy(part.here);part.lastBounds.copy(part.bounds);
    }
  }
  // 各次采样使用完整运动学，包括夹爪从动轴。只提交已通过窄相的前缀。
  advance(rig,target) {
    const start=rig.values.slice();
    const changed=rig.data.joints.flatMap((j,i)=>(j.gripper_control==null||j.gripper_control===i) &&
      j.movable && Math.abs(start[i]-target[i])>1e-10 ? [i]:[]);
    if(!changed.length)return null;
    let degrees=0,meters=0;
    for(const i of changed) {
      const delta=Math.abs(target[i]-start[i]);
      if(rig.data.joints[i].kind==='prismatic')meters+=delta;
      else degrees+=delta;
    }
    const steps=Math.max(1,Math.ceil(degrees/3),Math.ceil(meters/.006));
    let accepted=0;
    const apply=(t,updateMeshes=false)=>{
      rig.values=start.slice();
      for(const i of changed)rig.values[i]=start[i]+t*(target[i]-start[i]);
      rig.move(updateMeshes);
    };
    const attempt=(end,depth)=>{
      const span=end-accepted;
      apply(end);
      const angle=THREE.MathUtils.degToRad(degrees*span);
      const arc=this.size*angle*angle*.5+meters*span*angle;
      const fine=depth>=8 || (degrees*span<.018 && meters*span<.00002);
      this.update(rig.bodyMatrices,arc);
      const contact=this.evaluate(false,fine);
      if(!contact){this.commit();accepted=end;return null;}
      if(fine)return contact;
      return attempt(accepted+span/2,depth+1) || attempt(end,depth+1);
    };
    let contact=null;
    for(let k=1;k<=steps && !contact;k++)contact=attempt(k/steps,0);
    apply(accepted,true);
    if(contact)this.update(rig.bodyMatrices,0);
    this.blockingParts=contact;
    this.blockingLabels=contact?.map(part=>bodyName(part.body.path)) ?? null;
    return this.blockingLabels;
  }
  // 没有可见外壳时显示实际挡住运动的检测凸包。地面只标出靠近该部件的一小块。
  highlightPosition(part,other) {
    if(part.body.path==='__floor__'){
      const closest=part.collider.contactCollider(other.collider,CM*this.size);
      const position=closest ? new THREE.Vector3().copy(closest.point1).multiplyScalar(1/CM) : other.here.clone();
      position.y=part.here.y;
      return position;
    }
    return part.here;
  }
  highlightGeometry(part,other) {
    if(part.body.path==='__floor__'){
      const radius=THREE.MathUtils.clamp(other.radius,this.size*.045,this.size*.13);
      return new THREE.CircleGeometry(radius,48).rotateX(-Math.PI/2);
    }
    const vertices=part.collider.vertices(),indices=part.collider.indices();
    const geometry=new THREE.BufferGeometry();
    geometry.setAttribute('position',new THREE.Float32BufferAttribute(vertices.map(value=>value/CM),3));
    geometry.setIndex(new THREE.BufferAttribute(indices,1));
    return geometry;
  }
  dispose(){this.world.free();}
}
