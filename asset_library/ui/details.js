const html = value => String(value ?? '').replace(/[&<>"']/g, x => ({
  '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'
}[x]));
const label = {
  prims: 'USD 节点', meshes: '网格', faces: '多边形面', materials: '材质', cameras: '相机',
  rigid_bodies: '刚体', kinematic_bodies: '运动学刚体', colliders: '碰撞体',
  active_colliders: '启用的碰撞体', articulations: '关节系统', joints: '关节', nodes: '节点',
  animations: '动画', skins: '蒙皮', images: '贴图'
};
const jointTypes = {
  PhysicsRevoluteJoint: '旋转', PhysicsPrismaticJoint: '直线',
  PhysicsFixedJoint: '固定', PhysicsSphericalJoint: '球形', PhysicsDistanceJoint: '距离'
};
const origins = {
  local_usd: '本机原始 USD · 当前组合',
  local_glb: '本机 GLB 文件',
  local_geometry: '本机几何文件',
  nvidia_index: 'NVIDIA 官方索引 · 同一修订',
  nvidia_usd_metadata: 'NVIDIA 官方 USD 入口层 · 同一修订'
};
const format = new Intl.NumberFormat('zh-CN', {maximumSignificantDigits: 7});
const present = value => value != null && value !== '';
const printable = value => typeof value === 'number' ? format.format(value) : String(value);
const quantity = (value, unit) => present(value) ? printable(value) + (unit ? ' ' + unit : '') : null;
const xyz = (values, unit) => Array.isArray(values) && values.every(present)
  ? values.map(printable).join(' × ') + ' ' + unit : null;

function rows(values) {
  return '<dl>' + values.filter(([, value]) => present(value)).map(([key, value]) =>
    `<div class="property-row"><dt>${html(key)}</dt><dd>${html(printable(value))}</dd></div>`
  ).join('') + '</dl>';
}

function section(title, values) {
  return values.some(([, value]) => present(value))
    ? `<section class="detail-section"><h3>${html(title)}</h3>${rows(values)}</section>` : '';
}

function disclosure(title, body) {
  return `<details class="tech-disclosure"><summary>${html(title)}</summary>${body}</details>`;
}

function jointRow(joint) {
  const type = jointTypes[joint.kind] || joint.kind;
  const heading = [joint.name, type, joint.axis, joint.enabled ? null : '已禁用'].filter(Boolean).join(' · ');
  const data = rows([
    ['路径', joint.path],
    ['下限', quantity(joint.lower, joint.limit_unit)],
    ['上限', quantity(joint.upper, joint.limit_unit)],
    ['刚体 0', joint.bodies[0].join(', ') || '世界'],
    ['刚体 1', joint.bodies[1].join(', ') || '世界']
  ]);
  const drives = joint.drives.map(drive => rows([
    ['驱动通道', drive.axis], ['模式', drive.type], ['刚度', drive.stiffness], ['阻尼', drive.damping],
    ['最大力／力矩', drive.max_force], ['位置目标', drive.target_position], ['速度目标', drive.target_velocity]
  ])).join('');
  return disclosure(heading, data + (drives ? '<p class="tech-note">驱动值沿用原始 USD 单位。</p>' + drives : ''));
}

function massRow(item) {
  return disclosure(item.name + (present(item.mass_kg) ? ' · ' + quantity(item.mass_kg, 'kg') : ''),
    rows([['路径', item.path], ['声明质量', quantity(item.mass_kg, 'kg')],
      ['声明密度', quantity(item.density_kg_m3, 'kg/m³')], ['局部质心', xyz(item.center_m, 'm')],
      ['对角惯量', xyz(item.inertia_kg_m2, 'kg·m²')]]));
}

function modelSections(data) {
  const unit = data.units || {};
  const simready = data.simready || {};
  const features = simready.features || [];
  const checks = features.length
    ? disclosure('官方检查 · ' + features.filter(item => item.passed).length + ' / ' + features.length + ' 通过',
      rows(features.map(item => [item.name, (item.passed ? '通过' : '未通过') + ' · ' + item.date]))) : '';
  const physical = data.joints?.length
    ? `<section class="detail-section"><h3>关节与驱动 · ${data.joints.length}</h3>${data.joints.map(jointRow).join('')}</section>` : '';
  const masses = (data.masses || []).filter(item =>
    [item.mass_kg, item.density_kg_m3, item.center_m, item.inertia_kg_m2].some(present));
  const massList = masses.length
    ? `<section class="detail-section"><h3>逐部件质量与惯量 · ${masses.length}</h3>${masses.map(massRow).join('')}</section>` : '';
  const variants = (data.variants || []).map(variant => [
    variant.name, (variant.selection || '未选择') + ' · 可选 ' + variant.options.join(' / ')
  ]);
  const physicsMaterials = (data.physics_materials || []).map(item =>
    disclosure(item.path, rows([['静摩擦', item.static_friction], ['动摩擦', item.dynamic_friction], ['恢复系数', item.restitution]])));
  const refs = data.references;
  const references = refs ? `<section class="detail-section"><h3>USD 层与材质依赖</h3>${rows([
    ['USD 层', refs.layer_count], ['材质资源引用', refs.material_asset_count], ['组合警告', refs.warnings.length || null]
  ])}${refs.layers.length ? disclosure('查看已加载 USD 层', listing(refs.layers)) : ''}
  ${refs.material_assets.length ? disclosure('查看材质资源引用', listing(refs.material_assets)) : ''}
  ${refs.warnings.length ? disclosure('查看组合警告', listing(refs.warnings)) : ''}</section>` : '';
  return section('几何与单位', [
    ['尺寸 XYZ', xyz(data.dimensions_m, 'm')], ['每 USD 单位', quantity(unit.meters, 'm')],
    ['每 USD 质量单位', present(unit.kilograms) ? quantity(unit.kilograms, 'kg') + (unit.kilograms_authored === false ? ' · 默认' : '') : null],
    ['向上轴', unit.up_axis], ['默认节点', data.default_prim], ['检查范围', data.scope], ['GLB 导出工具', data.generator],
    ...Object.entries(data.counts || {}).filter(([key]) => !['rigid_bodies', 'kinematic_bodies', 'colliders', 'active_colliders', 'articulations', 'joints'].includes(key))
      .map(([key, value]) => [key === 'faces' && data.origin === 'nvidia_index' ? '索引多边形面' : label[key], value])
  ]) + section('物理结构', [
    ...['rigid_bodies', 'kinematic_bodies', 'colliders', 'active_colliders', 'articulations', 'joints'].map(key => [label[key], data.counts?.[key]]),
    ['刚体显式质量合计', present(data.explicit_rigid_mass_kg) ?
      quantity(data.explicit_rigid_mass_kg, 'kg') + ' · ' + data.explicit_mass_bodies + ' / ' + data.counts.rigid_bodies + ' 个刚体' : null],
    ['官方登记质量', quantity(simready.mass_kg, 'kg')], ['官方登记刚体', simready.rigid_bodies], ...variants
  ]) + section('SimReady 元数据', [
    ['Profile', simready.profile], ['Profile 版本', simready.profile_version], ['官方类别', simready.category],
    ['资产类型', simready.asset_type], ['Wikidata', simready.qcode], ['发布方', simready.author], ['生成时间', simready.generated],
    ['登记物理后端', simready.engines?.join(' / ')], ['入口文件字节', data.entry_bytes]
  ]) + (checks ? `<section class="detail-section"><h3>发布方验证</h3>${checks}</section>` : '') + physical + massList
    + (physicsMaterials.length ? `<section class="detail-section"><h3>物理材质</h3>${physicsMaterials.join('')}</section>` : '') + references;
}

function listing(values) {
  return `<ul class="tech-paths">${values.map(value => `<li>${html(value)}</li>`).join('')}</ul>`;
}

export class AssetParameters {
  constructor(target, request) {
    this.target = target;
    this.request = request;
    this.generation = 0;
    this.current = null;
  }

  reset() {
    this.generation++;
    this.current = null;
    this.target.replaceChildren();
  }

  note(message) {
    this.target.innerHTML = `<p class="tech-status" role="status">${html(message)}</p>`;
  }

  async open(asset) {
    const key = asset.id + ':' + asset.version;
    if (this.current === key) return;
    this.current = key;
    const generation = ++this.generation;
    this.note(asset.availability === 'online' ? '正在核对官方版本参数…' : '正在读取原始模型参数…');
    try {
      for (let attempt = 0; attempt < 30; attempt++) {
        const result = await this.request('/api/details/' + asset.id);
        if (generation !== this.generation) return;
        if (result.state === 'error') throw new Error(result.error);
        if (result.state === 'ready') {
          const data = result.details;
          if (data.origin === 'online_missing') {
            this.note('官方索引暂无该修订的详情。下载后可读取本机 USD 参数。');
            return;
          }
          const content = modelSections(data);
          if (!content) {
            this.note('此文件仅提供几何预览。');
            return;
          }
          this.target.innerHTML = `<p class="tech-status">${html(origins[data.origin])}</p>` + content;
          return;
        }
        await new Promise(resolve => setTimeout(resolve, 1000));
        if (generation !== this.generation) return;
      }
      throw new Error('参数读取超时，可切换资产后重试。');
    } catch (error) {
      if (generation !== this.generation) return;
      this.current = null;
      this.note(error.message);
    }
  }
}
