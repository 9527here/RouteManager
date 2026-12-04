import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { CONTACT_COLORS, RobotRig } from './robot-joints.js';

// 两个图层共享原件的几何，不改 GLB 材质。遮挡处用淡色透视，外表面保留高饱和色。
export class ContactHighlights {
  constructor(scene) {
    this.group=new THREE.Group();
    this.group.name='阻挡部件';
    this.group.renderOrder=6;
    scene.add(this.group);
    this.parts=null;
    this.layers=[];
    this.materials=CONTACT_COLORS.map(color=>[
      new THREE.MeshBasicMaterial({color,transparent:true,opacity:.19,depthFunc:THREE.GreaterDepth,
        depthWrite:false,toneMapped:false}),
      new THREE.MeshBasicMaterial({color,transparent:true,opacity:.80,depthWrite:false,
        polygonOffset:true,polygonOffsetFactor:-2,polygonOffsetUnits:-2,toneMapped:false}),
    ]);
  }
  addSurface(geometry,side) {
    const layer=new THREE.Group();
    layer.matrixAutoUpdate=false;
    layer.renderOrder=6;
    for(const [i,material] of this.materials[side].entries()){
      const mesh=new THREE.Mesh(geometry,material);
      mesh.renderOrder=6+i;
      layer.add(mesh);
    }
    this.group.add(layer);
    return layer;
  }
  show(rig,parts) {
    if(!parts?.length){
      if(this.parts)this.clear();
      return;
    }
    if(!this.parts || !parts.every((part,i)=>part===this.parts[i])){
      this.clear();
      this.parts=parts;
      parts.forEach((part,side)=>{
        const body=part.body.path,visuals=new Set();
        for(const {object} of rig.nodes.get(body) || []){
          let visible=true;
          object.traverseAncestors(parent=>{if(!parent.visible)visible=false;});
          if(!visible)continue;
          object.traverseVisible(node=>{
            if(!node.isMesh || rig.bodyForMesh(node)!==body)return;
            const materials=Array.isArray(node.material)?node.material:[node.material];
            if(materials.some(m=>m?.visible && m.opacity>0))visuals.add(node);
          });
        }
        for(const source of visuals){
          this.layers.push({source,layer:this.addSurface(source.geometry,side)});
        }
        if(visuals.size)return;
        const other=parts[1-side],geometry=rig.guard.highlightGeometry(part,other);
        this.layers.push({part,other,geometry,layer:this.addSurface(geometry,side)});
      });
    }
    // 边界上可继续运动，同一对部件也应跟随最新接受的姿态。
    for(const {source,part,other,layer} of this.layers){
      if(source){
        source.updateWorldMatrix(true,false);
        layer.matrix.copy(source.matrixWorld);
      }else{
        layer.matrix.makeRotationFromQuaternion(part.body.rotation).setPosition(rig.guard.highlightPosition(part,other));
      }
      layer.matrixWorldNeedsUpdate=true;
    }
  }
  clear() {
    this.group.clear();
    for(const {geometry} of this.layers)geometry?.dispose();
    this.layers=[];this.parts=null;
  }
  dispose() {
    this.clear();
    this.group.removeFromParent();
    for(const materials of this.materials) for(const material of materials) material.dispose();
  }
}

export class AssetViewer {
  constructor(canvas) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({canvas, antialias:true, alpha:true});
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 1.7));
    this.renderer.setClearColor(0xf3f4ef);
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.3;
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(38, 1, .001, 10000);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = .08;
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8a947d, 2.4));
    [[3,5,4,3.4],[-3,2,-2,1.5]].forEach(([x,y,z,power])=>{const light=new THREE.DirectionalLight(0xffffff,power);light.position.set(x,y,z);this.scene.add(light)});
    this.grid = new THREE.GridHelper(2,20,0xc6cebb,0xdce1d4);
    this.grid.material.transparent = true;this.grid.material.opacity=.55;
    this.scene.add(this.grid);
    this.generation = 0;
    this.rig = null;
    this.nodeIndex = new Map();
    this.raycaster = new THREE.Raycaster();
    let down;
    canvas.addEventListener('pointerdown', event => { down = [event.clientX, event.clientY]; });
    canvas.addEventListener('pointerup', event => {
      if (event.button || !down || Math.hypot(event.clientX - down[0], event.clientY - down[1]) > 5) return;
      if (!this.rig?.group.visible) return;
      const rect = canvas.getBoundingClientRect();
      this.raycaster.setFromCamera(new THREE.Vector2(
        2 * (event.clientX - rect.left) / rect.width - 1, 1 - 2 * (event.clientY - rect.top) / rect.height,
      ), this.camera);
      const hit = this.raycaster.intersectObjects(this.rig.markers.filter(marker => marker.visible), false)[0];
      if (hit) this.onJointPick?.(hit.object.userData.joint);
    });
    this.animationFrame = null;
    this.visible = false;
    this.controls.addEventListener('change', () => this.requestRender());
    document.addEventListener('visibilitychange', () => this.requestRender());
    this.visibilityObserver = new IntersectionObserver(([entry]) => {
      this.visible = entry.isIntersecting;
      this.requestRender();
    });
    this.visibilityObserver.observe(canvas);
    this.resizeObserver = new ResizeObserver(()=>this.resize());
    this.resizeObserver.observe(canvas.parentElement);
    this.resize();
  }
  requestRender() {
    if (!this.visible || document.hidden || this.animationFrame !== null) return;
    this.animationFrame = requestAnimationFrame(() => {
      this.animationFrame = null;
      if (!this.visible || document.hidden || !this.canvas.isConnected) return;
      // 阻尼和自动旋转会继续触发 change，普通静止模型只绘制一次。
      this.controls.update();
      if (this.rig?.group.visible) this.rig.sizeMarkers(this.camera, this.canvas.clientHeight);
      this.beforeRender?.();
      this.renderer.render(this.scene, this.camera);
    });
  }
  resize() {
    const {width, height} = this.canvas.parentElement.getBoundingClientRect();
    if (!width || !height) return;
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.requestRender();
  }
  disposeObject(object){object.traverse(node=>{node.geometry?.dispose();const materials=Array.isArray(node.material)?node.material:[node.material];materials.filter(Boolean).forEach(m=>{Object.values(m).filter(v=>v?.isTexture).forEach(t=>t.dispose());m.dispose()})})}
  clearModel() {
    // 切换资产后，在途的 GLB 即使迟到也不能再安装到画布。
    this.generation++;
    this.clearRig();
    this.setRotate(false);
    if (this.object) {
      this.scene.remove(this.object);
      this.disposeObject(this.object);
      this.object=null;
    }
    this.nodeIndex.clear();
    this.center=null;
    this.requestRender();
  }
  async load(url){
    const generation=++this.generation;
    const gltf=await new GLTFLoader().loadAsync(url);
    if(generation!==this.generation){this.disposeObject(gltf.scene);return false}
    this.clearRig();
    if(this.object){this.scene.remove(this.object);this.disposeObject(this.object)}
    this.object=gltf.scene;this.scene.add(this.object);
    this.nodeIndex.clear();
    this.object.traverse(node => {
      const index = gltf.parser.associations.get(node)?.nodes;
      if (Number.isInteger(index)) this.nodeIndex.set(index, node);
    });
    const bounds=new THREE.Box3().setFromObject(this.object),size=bounds.getSize(new THREE.Vector3()),center=bounds.getCenter(new THREE.Vector3());
    this.bounds=bounds;this.center=center;this.size=Math.max(size.x,size.y,size.z,.01);
    this.grid.position.set(center.x,bounds.min.y-.002*this.size,center.z);this.grid.scale.setScalar(this.size*.9);
    this.reset();this.setWireframe(false);return true;
  }
  reset(){if(!this.center)return;const distance=this.size*2.05;this.controls.target.copy(this.center);this.camera.position.copy(this.center).add(new THREE.Vector3(distance*.8,distance*.5,distance));this.camera.near=Math.max(.0001,this.size/10000);this.camera.far=this.size*1000;this.camera.updateProjectionMatrix();this.controls.minDistance=this.size*.15;this.controls.maxDistance=this.size*15;this.controls.update()}
  setWireframe(value) {
    this.object?.traverse(node => {
      const materials = Array.isArray(node.material) ? node.material : [node.material];
      for (const material of materials.filter(Boolean)) material.wireframe = value;
    });
    this.requestRender();
  }
  setRotate(value) {
    this.controls.autoRotate = value;
    this.controls.autoRotateSpeed = 1.2;
    this.requestRender();
  }
  async prepareGuard(id) {
    const {loadGuard}=await import('./collision-guard.js');
    return loadGuard(id,this.grid.position.y,this.size);
  }
  setRig(data,guard) {
    this.clearRig();
    if (!this.object) return;
    this.rig = new RobotRig(this.object, this.nodeIndex, data, this.size);
    this.rig.guard=guard;
    this.contactHighlights=new ContactHighlights(this.scene);
    this.rig.onContact=(labels,parts)=>{
      this.contactHighlights.show(this.rig,parts);
      this.onContact?.(labels);
      this.requestRender();
    };
    this.scene.add(this.rig.group);
    this.requestRender();
  }
  clearRig() {
    if (!this.rig) return;
    this.contactHighlights?.dispose();
    this.contactHighlights=null;
    this.onContact=null;
    this.rig.dispose();
    this.rig = null;
    this.requestRender();
  }
  selectJoint(index) {
    this.rig?.select(index);
    this.requestRender();
  }
  setJointValue(index, value) {
    const contact=this.rig?.setValue(index, value);
    this.requestRender();
    return contact;
  }
  jointValue(index) { return this.rig?.values[index]; }
  showJointMarkers(visible) {
    if (this.rig) this.rig.group.visible = visible;
    this.requestRender();
  }
  resetJoints() {
    this.rig?.reset();
    this.requestRender();
  }
}

// 大视图沿用资产库的 GLB 加载、网格所有权和按需渲染。
export class WorkbenchViewer extends AssetViewer {
  constructor(canvas) {
    super(canvas);
    this.renderer.setClearColor(0x000000, 0);
    this.grid.removeFromParent();
    this.grid.geometry.dispose();
    this.grid.material.dispose();
    this.grid = new THREE.GridHelper(8, 80, 0x748694, 0x85929d);
    this.grid.material.transparent = true;
    this.grid.material.opacity = .29;
    this.scene.add(this.grid);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.shadowMap.autoUpdate = false;
    this.keyLight = this.scene.children.find(node => node.isDirectionalLight);
    this.keyLight.castShadow = true;
    this.keyLight.shadow.mapSize.set(1024,1024);
    this.keyLight.shadow.normalBias = .001;
    this.scene.add(this.keyLight.target);
    this.floor = new THREE.Mesh(new THREE.PlaneGeometry(1,1),new THREE.ShadowMaterial({opacity:.26}));
    this.floor.rotation.x = -Math.PI/2;
    this.floor.receiveShadow = true;
    this.scene.add(this.floor);
    this.tag = document.getElementById('pinLabel');
    this.hoverTag = document.getElementById('hoverLabel');
    this.hovered = -1;
    canvas.addEventListener('pointerleave', () => this.hoverJoint(-1));
    this.scratch = new THREE.Vector3();
    this.drag = null;
    for (const type of ['pointerdown','pointermove','pointerup','pointercancel','lostpointercapture']) {
      canvas.addEventListener(type, e => this.handlePointer(e), {capture:true});
    }
  }
  reset() {
    if (!this.bounds) return;
    const half = this.bounds.getSize(new THREE.Vector3()).multiplyScalar(.5);
    const direction = new THREE.Vector3(1, .33, .57).normalize();
    const right = new THREE.Vector3().crossVectors(this.camera.up, direction).normalize();
    const up = new THREE.Vector3().crossVectors(direction, right);
    const halfFov = Math.tan(THREE.MathUtils.degToRad(this.camera.fov / 2));
    let distance = 0;
    for (const x of [-half.x,half.x]) for (const y of [-half.y,half.y]) for (const z of [-half.z,half.z]) {
      const point = new THREE.Vector3(x,y,z);
      const desired = Math.max(Math.abs(point.dot(up)), Math.abs(point.dot(right)) / this.camera.aspect) / halfFov;
      distance = Math.max(distance, point.dot(direction) + desired * 1.11);
    }
    this.controls.target.copy(this.center);
    this.camera.position.copy(this.center).addScaledVector(direction,distance);
    this.camera.near = this.size / 1000;
    this.camera.far = this.size * 100;
    this.controls.minDistance = this.size * .14;
    this.controls.maxDistance = this.size * 12;
    this.camera.updateProjectionMatrix();
    this.controls.update();
    this.requestRender();
  }
  async load(url) {
    const loaded = await super.load(url);
    if (!loaded) return false;
    this.object.traverse(node => { if(node.isMesh) node.castShadow = true; });
    this.floor.position.copy(this.grid.position);
    this.floor.scale.setScalar(this.size*10);
    const light = this.keyLight, extent = this.size*1.9;
    light.target.position.copy(this.center);
    light.position.copy(this.center).addScaledVector(new THREE.Vector3(2,3,-1.4),this.size);
    Object.assign(light.shadow.camera,{left:-extent,right:extent,top:extent,bottom:-extent,near:this.size*.2,far:this.size*9});
    light.shadow.camera.updateProjectionMatrix();
    this.renderer.shadowMap.needsUpdate = true;
    this.requestRender();
    return true;
  }
  poseChanged() {
    this.renderer.shadowMap.needsUpdate = true;
    this.requestRender();
  }
  project(point, rect) {
    const result = point.clone().project(this.camera);
    return new THREE.Vector2((1+result.x)*rect.width/2, (1-result.y)*rect.height/2);
  }
  pinAt(event, rect) {
    const mouse = new THREE.Vector2(event.clientX - rect.left, event.clientY - rect.top);
    let nearest, distance = event.pointerType === 'touch' ? 15 : 9;
    if (this.rig.group.visible) {
      for (const marker of this.rig.markers) {
        const index = marker.userData.joint;
        if (!marker.visible || !this.rig.data.joints[index].movable) continue;
        const projected = this.project(marker.position,rect);
        const d = projected.distanceTo(mouse);
        if (d < distance) {
          distance = d;
          nearest = {index, point:marker.position.clone()};
        }
      }
    }
    return nearest;
  }
  hoverJoint(index) {
    if (index === this.hovered) return;
    this.hovered = index;
    this.requestRender();
  }
  pick(event, rect) {
    const pin = this.pinAt(event,rect);
    if (pin) return pin;
    const mouse = new THREE.Vector2(event.clientX - rect.left, event.clientY - rect.top);
    this.raycaster.setFromCamera(new THREE.Vector2(mouse.x*2/rect.width-1, 1-mouse.y*2/rect.height),this.camera);
    this.object.updateWorldMatrix(true, true);
    const hit = this.raycaster.intersectObject(this.object, true)[0];
    if (!hit) return null;
    const index = this.rig.jointForMesh(hit.object);
    return index === undefined ? null : {index, point:hit.point, body:this.rig.bodyForMesh(hit.object)};
  }
  handlePointer(event) {
    if (event.type === 'pointermove' && !event.buttons && !this.drag && this.rig) {
      const pin = this.pinAt(event,this.canvas.getBoundingClientRect());
      this.hoverJoint(pin?.index ?? -1);
      return;
    }
    if (event.type === 'pointerdown') {
      if (event.button !== 0 || !event.isPrimary || !this.rig) return;
      const rect = this.canvas.getBoundingClientRect();
      const hit = this.pick(event, rect);
      if (!hit) return;
      event.stopImmediatePropagation();
      this.onJointPick?.(hit.index);
      const joint = this.rig.data.joints[hit.index];
      const pivot = this.rig.markers[hit.index].position;
      const axis = new THREE.Vector3(...joint.axis);
      const matrix = this.rig.bodyMatrices.get(joint.bodies[0]);
      if (matrix) axis.transformDirection(matrix);
      // 用投影的运动切线决定拖动方向。直接拖轴心时使用屏幕水平方向。
      let tangent = joint.kind === 'prismatic' ? axis :
        axis.cross(hit.point.clone().sub(pivot)).multiplyScalar(Math.PI / 180);
      const sign = this.rig.incoming.get(joint.bodies[1])?.joint === hit.index ? 1 : -1;
      tangent.multiplyScalar(sign);
      if (joint.gripper_side && hit.body) {
        tangent = this.rig.gripperTangent(hit.index,hit.body,hit.point) || tangent;
      }
      const slope = this.project(hit.point.clone().add(tangent), rect).sub(this.project(hit.point,rect));
      const unitsPerPixel = joint.kind === 'prismatic' ? this.size / Math.max(rect.height,240) : .55;
      const sensitivity = slope.length() < (joint.kind === 'prismatic' ? 5 : .22)
        ? new THREE.Vector2(unitsPerPixel, -unitsPerPixel * .35)
        : slope.clone().normalize().multiplyScalar(Math.min(1/slope.length(), unitsPerPixel*3));
      this.drag = {id:event.pointerId, x:event.clientX, y:event.clientY, index:hit.index,
                   start:this.rig.values[hit.index], sensitivity};
      this.controls.enabled = false;
      this.canvas.setPointerCapture(event.pointerId);
      this.canvas.classList.add('posing');
      return;
    }
    const drag = this.drag;
    if (!drag || drag.id !== event.pointerId) return;
    event.stopImmediatePropagation();
    if (event.type === 'pointermove') {
      const delta = new THREE.Vector2(event.clientX-drag.x, event.clientY-drag.y);
      if (delta.length() >= 2) this.onDirectChange?.(drag.index, drag.start+delta.dot(drag.sensitivity));
      return;
    }
    this.drag = null;
    this.controls.enabled = true;
    this.canvas.classList.remove('posing');
    if (this.canvas.hasPointerCapture(event.pointerId)) this.canvas.releasePointerCapture(event.pointerId);
  }
  async loadColliders(url) {
    if (this.colliderRoot) return;
    const gltf = await new GLTFLoader().loadAsync(url);
    const root = gltf.scene;
    const fill = new THREE.MeshBasicMaterial({color:0x35e5d1, transparent:true, opacity:.26,
      side:THREE.DoubleSide, depthTest:false, depthWrite:false});
    const edgeMaterial = new THREE.LineBasicMaterial({color:0x0b736e, transparent:true, opacity:.85, depthTest:false, depthWrite:false});
    const meshes = [];
    root.traverse(node => { if (node.isMesh) meshes.push(node); });
    this.colliderNodes = meshes.map(node => {
      const index = gltf.parser.associations.get(node)?.nodes;
      const body = gltf.parser.json.nodes[index]?.name;
      node.material.dispose();
      node.material = fill;
      node.renderOrder = 4;
      const outline = new THREE.LineSegments(new THREE.EdgesGeometry(node.geometry, 27),edgeMaterial);
      outline.renderOrder = 5;
      node.add(outline);
      node.matrixAutoUpdate = false;
      return {node, body, base:node.matrix.clone()};
    });
    this.colliderRoot = root;
    this.scene.add(root);
  }
  beforeRender() {
    if (this.colliderRoot?.visible) {
      for (const {node,body,base} of this.colliderNodes) {
        const delta = this.rig.bodyMatrices.get(body);
        node.matrix.copy(base);
        if (delta) node.matrix.premultiply(delta);
        node.matrixWorldNeedsUpdate = true;
      }
    }
    this.positionLabel(this.tag,this.rig?.selected);
    const hoverIndex = this.hovered === this.rig?.selected ? -1 : this.hovered;
    if (hoverIndex >= 0 && this.jointLabel) this.hoverTag.textContent = this.jointLabel(hoverIndex);
    this.positionLabel(this.hoverTag,hoverIndex);
  }
  positionLabel(label,index) {
    const marker = this.rig?.markers[index];
    if (!marker || !label || !this.rig.group.visible) {
      if (label) label.hidden = true;
      return;
    }
    const point = this.scratch.copy(marker.position).project(this.camera);
    const x = (.5 + point.x*.5) * this.canvas.clientWidth;
    const y = (.5 - point.y*.5) * this.canvas.clientHeight;
    label.hidden = Math.abs(point.x) > 1 || Math.abs(point.y) > 1 || Math.abs(point.z) > 1;
    label.style.left = Math.max(4, Math.min(this.canvas.clientWidth-label.offsetWidth-5,x+12)) + 'px';
    label.style.top = Math.max(4, y-12) + 'px';
  }
}
