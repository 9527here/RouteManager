// 运行 node tests/test_asset_collision_guard.mjs（Node 22.15+，先准备网站本机依赖）。
import assert from 'node:assert/strict';
import {registerHooks} from 'node:module';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';

const project=new URL('../',import.meta.url), vendor=new URL('.asset_library/vendor/',project);
registerHooks({
  resolve(specifier,context,next) {
    let file;
    if(specifier==='three') file='build/three.module.js';
    else if(specifier.startsWith('three/addons/')) file='examples/jsm/'+specifier.slice('three/addons/'.length);
    else if(specifier.startsWith('/vendor/')) file=specifier.slice('/vendor/'.length);
    return file ? {url:new URL(file,vendor).href,shortCircuit:true} : next(specifier,context);
  },
  load(url,context,next) {
    if(url.startsWith(vendor.href) || url.startsWith(new URL('asset_library/ui/',project).href))
      return {format:'module',source:readFileSync(new URL(url),'utf8'),shortCircuit:true};
    return next(url,context);
  },
});
const T=await import('three');
const {default:R}=await import('/vendor/rapier-0.17.3/rapier.es.js');
const {CollisionGuard}=await import('../asset_library/ui/collision-guard.js');
const {RobotRig}=await import('../asset_library/ui/robot-joints.js');
await R.init();

function part(body,group,x,width) {
  const geo=new T.BoxGeometry(width,.01,.01);
  geo.translate(x,0,0);
  return {body,group,points:geo.getAttribute('position').array};
}
function slide(start,width,wall,axis=[1,0,0],floor=-1) {
  const joint={name:'slide',movable:true,kind:'prismatic',bodies:['wall','tip'],axis,pivot:[0,0,0],
    lower:-1,upper:1,rest:0};
  const rig=new RobotRig(new T.Group(),new Map(),{joints:[joint],edges:[{joint:0,parent:'wall',child:'tip',sign:1}],meshes:{}},1);
  rig.guard=new CollisionGuard([part('tip',0,start,width),part('wall',1,wall,width)],
    {allowed:[[0,1]]},floor,1);
  return rig;
}
test('单次跳过薄板时钳位、重复拖动无爬行、反向可退开',()=>{
  const rig=slide(0,.0005,.003);
  try{
    assert.ok(rig.setValue(0,.06)); // 第一次 6 mm 子步两端均未与薄板相交。
    const stop=rig.values[0];
    assert.ok(stop>.002 && stop<.0025);
    for(let i=0;i<8;i++)rig.setValue(0,.06);
    assert.ok(Math.abs(stop-rig.values[0])<.00002);
    assert.equal(rig.reset(),null);assert.equal(rig.values[0],0);
  }finally{rig.dispose();}
});
test('已重叠的初始装配可退出，退出后再进入会阻挡',()=>{
  const rig=slide(0,.01,.007);
  try{
    assert.ok(rig.setPose([.0015]));
    assert.equal(rig.setPose([-.015]),null);
    assert.ok(rig.setPose([.03]));
    assert.ok(rig.values[0]<-.003);
  }finally{rig.dispose();}
});
test('地面参与运动检查',()=>{
  const rig=slide(0,.01,3,[0,1,0],-.02);
  try {
    assert.ok(rig.setValue(0,-.2).includes('地面'));
    assert.ok(rig.values[0]>-.015 && rig.values[0]<-.014);
    assert.equal(rig.reset(),null);
  }finally{rig.dispose();}
});

const {AssetViewer,ContactHighlights}=await import('../asset_library/ui/viewer.js');

test('同名连杆按完整路径高亮，模型共享材质原样保留，退离和切换均释放叠加层',()=>{
  const a='/A/cap',b='/B/cap',c='/C/cap';
  const mesh=new T.BoxGeometry(.001,.01,.01),material=new T.MeshStandardMaterial();
  const model=new T.Group(),nodeIndex=new Map();
  let disposed=0;
  mesh.addEventListener('dispose',()=>disposed++);
  for(const [i,x] of [0,.003,.3].entries()){
    const node=new T.Mesh(mesh,material);node.position.x=x;
    model.add(node);nodeIndex.set(i,node);
  }
  const viewer=Object.assign(Object.create(AssetViewer.prototype),{
    scene:new T.Scene(),object:model,nodeIndex,size:1,requestRender(){},
  });
  viewer.scene.add(model);
  const data={joints:[{name:'move',kind:'prismatic',axis:[1,0,0],bodies:[b,a],pivot:[0,0,0],rest:0,
    lower:0,upper:1,movable:true}],edges:[{parent:b,child:a,joint:0,sign:1}],meshes:{[a]:[0],[b]:[1],[c]:[2]}};
  const guard=new CollisionGuard([part(a,0,0,.001),part(b,1,.003,.001),part(c,2,.3,.001)],
    {allowed:[[0,1],[0,2]]},-1,1);
  viewer.setRig(data,guard);
  const highlights=viewer.contactHighlights;
  try{
    assert.deepEqual(viewer.setJointValue(0,.1),['cap','cap']);
    assert.deepEqual(highlights.parts.map(p=>p.body.path),[a,b]);
    assert.deepEqual(highlights.layers.map(x=>x.source),[nodeIndex.get(0),nodeIndex.get(1)]);
    assert.notEqual(highlights.layers[0].layer.children[1].material,highlights.layers[1].layer.children[1].material);
    assert.equal(highlights.layers[0].layer.matrix.elements[12],viewer.jointValue(0));
    for(const node of nodeIndex.values())assert.equal(node.material,material);
    viewer.setJointValue(0,viewer.jointValue(0));
    assert.equal(highlights.group.children.length,2);
    viewer.resetJoints();
    assert.equal(highlights.group.children.length,0);
    viewer.setJointValue(0,.1);
  }finally{
    viewer.clearRig();
    assert.equal(highlights.group.parent,null);
    assert.equal(disposed,0);
    mesh.dispose();material.dispose();
  }
});

test('无显示网格时高亮实际阻挡的凸包及其下方地面',()=>{
  const rig=slide(0,.01,3,[0,1,0],-.02);
  const highlights=new ContactHighlights(new T.Scene());
  try{
    rig.setValue(0,-.2);
    highlights.show(rig,rig.guard.blockingParts);
    assert.deepEqual(highlights.layers.map(x=>x.part.body.path),['tip','__floor__']);
    const [tip,ground]=highlights.layers;
    assert.ok(tip.geometry.index.count>0);
    tip.geometry.computeBoundingBox();
    assert.ok(Math.abs(tip.geometry.boundingBox.max.y-.005)<1e-6);
    assert.equal(ground.geometry.type,'CircleGeometry');
    assert.equal(ground.layer.matrix.elements[13],-.02);
    let disposed=0;
    for(const {geometry} of highlights.layers)geometry.addEventListener('dispose',()=>disposed++);
    rig.reset();highlights.show(rig,rig.guard.blockingParts);
    assert.equal(disposed,2);
  }finally{highlights.dispose();rig.dispose();}
});
