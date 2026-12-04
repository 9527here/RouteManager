import * as THREE from 'three';

const TYPE = {revolute:'旋转', prismatic:'直线', fixed:'固定', spherical:'球形', distance:'距离'};
const IDENTITY = new THREE.Matrix4();
const PRECISION = new Intl.NumberFormat('zh-CN', {maximumFractionDigits: 3});
export const CONTACT_COLORS = ['#f63b61','#435cff'];

export function showContactText(element, description, labels) {
  element.replaceChildren(document.createTextNode(description));
  labels.forEach((label,i)=>{
    element.append(i===0?' · ':' / ');
    const swatch=document.createElement('span');
    swatch.setAttribute('aria-hidden','true');
    swatch.style.color=CONTACT_COLORS[i];
    swatch.textContent='● ';
    element.append(swatch,label);
  });
}

export function shownJoint(joint, index) {
  return joint.gripper_control == null || joint.gripper_control === index;
}

function passivePosition(curve, value) {
  let lo = 0, hi = curve.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (value < curve[mid][0]) hi = mid;
    else lo = mid;
  }
  const [x,y] = curve[lo], [end,z] = curve[hi];
  return THREE.MathUtils.lerp(y,z,THREE.MathUtils.clamp((value-x)/(end-x),0,1));
}

export class RobotRig {
  constructor(model, nodeIndex, data, markerSize) {
    this.data = data;
    this.values = data.joints.map(joint => joint.rest);
    this.selected = -1;
    this.followers = data.joints.flatMap((j,i) => shownJoint(j,i) ? [] : [i]);
    this.group = new THREE.Group();
    this.group.name = 'Robot joint markers';
    this.bodyMatrices = new Map();
    this.geometry = new THREE.SphereGeometry(1, 14, 10);
    this.colors = [0x197390, 0xa3a593, 0xf19d30].map(color =>
      new THREE.MeshBasicMaterial({color, depthTest:false, depthWrite:false}));
    this.markerSize = markerSize;
    this.markers = data.joints.map((joint, index) => {
      const marker = new THREE.Mesh(this.geometry, this.colors[joint.movable ? 0 : 1]);
      marker.userData.joint = index;
      marker.visible = shownJoint(joint,index);
      marker.renderOrder = 8;
      this.group.add(marker);
      return marker;
    });
    this.axis = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 1, 0xff952c);
    this.axis.visible = false;
    this.axis.traverse(item => {
      if (item.material) {
        item.material.depthTest = false;
        item.material.depthWrite = false;
        item.renderOrder = 9;
      }
    });
    this.group.add(this.axis);

    model.updateWorldMatrix(true, true);
    this.nodes = new Map();
    this.nodeBodies = new Map();
    this.incoming = new Map(data.edges.map(edge => [edge.child, edge]));
    for (const [body, indices] of Object.entries(data.meshes)) {
      const nodes = indices.map(index => nodeIndex.get(index)).filter(Boolean);
      for (const node of nodes) this.nodeBodies.set(node, body);
      if (nodes.length) this.nodes.set(body, nodes.map(node => ({
        object: node, baseline: node.matrixWorld.clone(),
        parentInverse: node.parent.matrixWorld.clone().invert(),
        autoUpdate: node.matrixAutoUpdate
      })));
    }
    this.move();
  }

  move(updateMeshes = true) {
    for (const i of this.followers) {
      const j = this.data.joints[i], leader = j.gripper_control;
      const value = this.values[leader], delta = value - this.data.joints[leader].rest;
      let position = j.rest;
      if (delta && j.gripper_curve) position = passivePosition(j.gripper_curve,value);
      else if (delta && j.gripper_ratio != null) position += j.gripper_ratio * delta;
      this.values[i] = delta ? THREE.MathUtils.clamp(position,j.lower ?? -Infinity,j.upper ?? Infinity) : j.rest;
    }
    const basis = this.bodyMatrices;
    basis.clear();
    for (const edge of this.data.edges) {
      const joint = this.data.joints[edge.joint];
      const parent = basis.get(edge.parent) || IDENTITY;
      const amount = (this.values[edge.joint] - joint.rest) * edge.sign;
      const moved = new THREE.Matrix4().copy(parent);
      if (joint.movable && amount) {
        const axis = new THREE.Vector3(...joint.axis).normalize();
        if (joint.kind === 'prismatic') {
          moved.multiply(new THREE.Matrix4().makeTranslation(axis.x * amount, axis.y * amount, axis.z * amount));
        } else {
          const [x, y, z] = joint.pivot;
          moved.multiply(new THREE.Matrix4().makeTranslation(x, y, z))
            .multiply(new THREE.Matrix4().makeRotationAxis(axis, THREE.MathUtils.degToRad(amount)))
            .multiply(new THREE.Matrix4().makeTranslation(-x, -y, -z));
        }
      }
      basis.set(edge.child, moved);
    }
    if (!updateMeshes) return;
    for (const [body, nodes] of this.nodes) {
      const delta = basis.get(body) || IDENTITY;
      for (const node of nodes) {
        node.object.matrixAutoUpdate = false;
        node.object.matrix.copy(node.parentInverse).multiply(delta).multiply(node.baseline);
        node.object.matrixWorldNeedsUpdate = true;
      }
    }
    this.data.joints.forEach((joint, index) => {
      // 位置以 body0 的世界坐标计算，包含父链转动和本关节的直线位移。
      const matrix = basis.get(joint.bodies[0]) || IDENTITY;
      const marker = this.markers[index];
      marker.position.fromArray(joint.pivot).applyMatrix4(matrix);
      if (joint.kind === 'prismatic' && joint.movable) {
        const direction = new THREE.Vector3(...joint.axis).transformDirection(matrix);
        marker.position.addScaledVector(direction, this.values[index] - joint.rest);
      }
      if (this.selected === index) {
        this.axis.position.copy(marker.position);
        this.axis.setDirection(new THREE.Vector3(...joint.axis).transformDirection(matrix));
      }
    });
  }

  setValue(index, value) {
    const joint = this.data.joints[index];
    if (!joint?.movable || !shownJoint(joint,index) || !Number.isFinite(value)) return;
    const values=this.values.slice();
    values[index]=value;
    return this.setPose(values);
  }

  bodyForMesh(object) {
    while (object && !this.nodeBodies.has(object)) object = object.parent;
    return this.nodeBodies.get(object);
  }

  jointForMesh(object) {
    let edge = this.incoming.get(this.bodyForMesh(object));
    while (edge) {
      const control = this.data.joints[edge.joint].gripper_control ?? edge.joint;
      if (this.data.joints[control].movable) return control;
      edge = this.incoming.get(edge.parent);
    }
  }

  // 两指的实际拖动方向相反。通过所属连杆在主动轴上的微小位移计算屏幕切线。
  gripperTangent(index, body, point) {
    const joint = this.data.joints[index], start = this.values[index];
    const step = joint.kind === 'prismatic' ? .0001 : .1;
    const next = start < joint.upper - step ? start + step : start - step;
    if (!body || Math.abs(next-start) < 1e-9) return null;
    const local = point.clone().applyMatrix4((this.bodyMatrices.get(body) || IDENTITY).clone().invert());
    this.values[index] = THREE.MathUtils.clamp(next,joint.lower ?? -Infinity,joint.upper ?? Infinity);
    this.move(false);
    const delta = this.values[index] - start;
    const moved = local.applyMatrix4(this.bodyMatrices.get(body) || IDENTITY);
    this.values[index] = start;
    this.move();
    return Math.abs(delta) > 1e-12 ? moved.sub(point).multiplyScalar(1/delta) : null;
  }

  setPose(values) {
    const target = this.data.joints.map((joint, i) => {
      if (!joint.movable || !Number.isFinite(values[i]) || values[i] === joint.rest) return joint.rest;
      return THREE.MathUtils.clamp(values[i], joint.lower ?? -Infinity, joint.upper ?? Infinity);
    });
    if(this.guard){
      const pair=this.guard.advance(this,target);
      this.onContact?.(this.guard.blockingLabels,this.guard.blockingParts);
      return pair;
    }
    this.values=target;
    this.move();
  }

  select(index) {
    this.selected = index;
    this.markers.forEach((marker, i) => {
      marker.material = this.colors[index === i ? 2 : this.data.joints[i].movable ? 0 : 1];
    });
    this.axis.visible = Boolean(this.data.joints[index]?.movable);
    this.move();
  }

  sizeMarkers(camera, height) {
    const px = 2 * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)) / Math.max(height, 1);
    this.markers.forEach((marker, index) =>
      marker.scale.setScalar(px * camera.position.distanceTo(marker.position) * (index === this.selected ? 7 : 4)));
    if (this.selected >= 0) {
      const size = Math.max(this.markerSize * 0.07, this.markers[this.selected].scale.x * 5);
      this.axis.setLength(size, size * 0.23, size * 0.14);
    }
  }

  reset() {
    return this.setPose(this.data.joints.map(joint => joint.rest));
  }

  dispose() {
    this.guard?.dispose();
    this.guard=null;
    this.reset();
    for (const nodes of this.nodes.values()) {
      for (const node of nodes) node.object.matrixAutoUpdate = node.autoUpdate;
    }
    this.geometry.dispose();
    this.colors.forEach(material => material.dispose());
    this.axis.dispose();
    this.group.removeFromParent();
  }
}

export class JointControls {
  constructor(panel, viewer, request) {
    this.panel = panel;
    this.viewer = viewer;
    this.request = request;
    this.status = panel.querySelector('[role=status]');
    this.fields = panel.querySelector('#jointFields');
    this.pick = panel.querySelector('#jointPick');
    this.range = panel.querySelector('#jointRange');
    this.value = panel.querySelector('#jointValue');
    this.rangeText = panel.querySelector('#jointLimitText');
    this.toggle = panel.querySelector('#jointMarkers');
    this.generation = 0;
    this.asset = null;

    this.pick.addEventListener('change', () => this.choose(Number(this.pick.value)));
    this.range.addEventListener('input', () => {
      const index = Number(this.pick.value);
      this.viewer.setJointValue(index, Number(this.range.value) / this.scale);
      this.showValue(index);
    });
    panel.querySelector('#jointReset').addEventListener('click', () => {
      this.viewer.resetJoints();
      this.choose(Number(this.pick.value));
    });
    this.toggle.addEventListener('change', () => this.viewer.showJointMarkers(this.toggle.checked));
    if (this.viewer) this.viewer.onJointPick = index => this.choose(index);
  }

  selectAsset(asset) {
    this.generation++;
    this.asset = asset;
    this.viewer?.clearRig();
    this.fields.hidden = true;
    this.panel.hidden = asset?.category !== '机器人';
    this.panel.closest('#previewTab')?.classList.toggle('has-joints', !this.panel.hidden && asset.availability === 'local');
    this.toggle.checked = true;
    if (!asset) { this.status.textContent=''; return; }
    this.status.textContent = asset.availability === 'online' ? '下载原始 USD 后可读取关节。'
      : this.viewer ? '正在载入模型关节…' : '浏览器无法启用三维预览。';
  }

  showError(message) {
    this.status.textContent = message;
  }

  async load(asset) {
    if (this.panel.hidden || !this.viewer || this.asset?.id !== asset.id) return;
    const generation = ++this.generation;
    try {
      for (let attempt = 0; attempt < 30; attempt++) {
        const result = await this.request('/api/articulation/' + asset.id);
        if (generation !== this.generation) return;
        if (result.state === 'ready') {
          if (result.rig.joints.length) this.status.textContent='正在准备防穿模检测…';
          const guard=result.rig.joints.length ? await this.viewer.prepareGuard(asset.id) : null;
          if (generation !== this.generation) { guard?.dispose(); return; }
          this.render(result.rig,guard);
          return;
        }
        if (result.state !== 'loading') {
          this.showError(result.error || '此模型未提供可读的 USD 关节。');
          return;
        }
        await new Promise(resolve => setTimeout(resolve, 900));
        if (generation !== this.generation) return;
      }
      this.showError('关节数据读取超时。');
    } catch (error) {
      if (generation === this.generation) this.showError(error.message);
    }
  }

  render(data,guard) {
    if (!data.joints.length) {
      this.showError('此模型为静态外观，原始 USD 没有连杆关节。');
      return;
    }
    this.viewer.setRig(data,guard);
    this.joints = data.joints;
    const options = [document.createElement('optgroup'), document.createElement('optgroup')];
    options[0].label = '可动';
    options[1].label = '固定与约束';
    this.joints.forEach((joint, index) => {
      if (!shownJoint(joint,index)) return;
      const suffix = TYPE[joint.kind] || joint.kind;
      const name = joint.gripper_side ? (joint.gripper_side === 'left' ? '左夹爪' : '右夹爪')+' · 开合' : joint.name;
      options[joint.movable ? 0 : 1].append(new Option(name + ' · ' + suffix, String(index)));
    });
    this.pick.replaceChildren(...options.filter(group => group.children.length));
    this.fields.hidden = false;
    const count = this.joints.filter((joint,i) => joint.movable && shownJoint(joint,i)).length;
    const normal=`USD 共 ${this.joints.length} 个关节，${count} 个独立控件。防穿模已启用。`;
    this.status.textContent=normal;
    this.viewer.onContact=labels=>{
      if(labels) showContactText(this.status,'已停在接触前',labels);
      else this.status.textContent=normal;
    };
    const arm = this.joints.findIndex(joint => joint.movable && joint.name === 'right_arm_1_joint');
    this.choose(arm >= 0 ? arm : Math.max(0, this.joints.findIndex((j,i) => j.movable && shownJoint(j,i))));
  }

  choose(index) {
    const joint = this.joints?.[index];
    if (!joint) return;
    this.pick.value = String(index);
    this.viewer.selectJoint(index);
    this.range.disabled = !joint.movable;
    this.range.hidden = !joint.movable;
    this.scale = joint.kind === 'prismatic' ? 1000 : 1;
    this.unit = joint.kind === 'prismatic' ? 'mm' : '°';
    const fallback = joint.kind === 'prismatic' ? Math.min(1, Math.max(0.03, this.viewer.size / 2)) : 180;
    const lower = joint.lower ?? joint.rest - fallback;
    const upper = joint.upper ?? joint.rest + fallback;
    this.range.min = String(lower * this.scale);
    this.range.max = String(upper * this.scale);
    this.range.step = 'any';
    const axis = ['revolute', 'prismatic'].includes(joint.kind) ? joint.axis_name + ' 轴 · ' : '';
    this.rangeText.textContent = joint.movable
      ? axis + (joint.lower == null || joint.upper == null ? '预览范围 ' : '限位 ') +
        PRECISION.format(lower * this.scale) + ' 至 ' + PRECISION.format(upper * this.scale) + ' ' + this.unit
      : joint.closed_loop ? '闭环约束' : !joint.enabled ? 'USD 中已禁用' : joint.kind === 'fixed' ? '固定关节' : '此关节仅显示位置';
    this.showValue(index);
  }

  showValue(index) {
    const joint = this.joints[index];
    const value = this.viewer.jointValue(index) * this.scale;
    this.range.value = String(value);
    this.value.textContent = joint.movable ? PRECISION.format(value) + ' ' + this.unit : '';
    if (joint.movable) this.range.setAttribute('aria-valuetext', this.value.textContent);
  }
}
