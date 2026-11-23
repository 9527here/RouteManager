# Genie Docker 与现有接触数采集成（2026-11-06）

## 接入范围

- 用户要求实际复用本机 Docker 中 Genie 的随机化和 LLM 场景生成，并明确改用 Codex。新增 `genie_bridge.py`、`genie_worker.py`、`genie_runtime.py`、`genie_ui.py`；中文工作站提供设置窗、生成/应用/恢复及每回合选项，CLI 同样支持种子和随机化范围。
- `geniesim3` 的 bind mounts 定位源码与资产；源码3.2、HEAD `6ca11c7593ecf6b7dae58c28fd19f4a789a0dd46` 含本地修改。派生 `routemanager-genie-worker:local` CPU 镜像补编译依赖，源码和资产只读挂载；原容器保持 exited，不运行其5.1 Kit，宿主保持6.2。
- 实际调用 `geniesim_assets.ASSETS_INDEX`（本机1245项）、`LayoutGenerator` SAMPLE、Scene Language DSL/helper 和原 USD serializer。布局器内部毫米矩阵经原 `update_obj_info` 返回米，四元数显式 wxyz/xyzw 适配。每回合视觉扰动用宿主独立 RNG，不污染其它模块；亮度比例在 Genie 方案基础上增加2倍参考上限。
- Codex CLI 0.165 已有 ChatGPT 登录；通过非交互、只读、ephemeral、JSON Schema 返回候选资产编号。真实调用选出一个纸箱和两个饮料瓶，模型输出不作为 Python 执行。CLI 仍调用在线模型，不是本地模型权重推理。

## 发现与修正

1. Docker 离线 usd-core 未注册 Physx schema，`GetAppliedSchemas`/`RemoveAPI(str)` 会漏掉已著录的未知 API。Flatten 后必须合并 `apiSchemas` 元数据列表并显式剥离物理项；6.2 消费端再检查所有物理、相机、灯光及实际网格包络。
2. USD SessionLayer 的子层顺序决定强度。把新层追加在旧恢复层之后会使 Set 成功但实际值仍是旧值。管理层置于子层首位，并对实际亮度、色温、位置和四元数读回校验；原生状态/控制参数逐项保持。Kit 视口 LightRig 由渲染器管理，排除于随机化，只使用已有场景光源。
3. 仅查三维隔离会把背景放在视野外。现在逐物体连续 yaw 圆柱包络+抖动裕量检查机器人/机构/巡检区，且要求中心进入已有相机视锥；这不保证所有物体无遮挡，也不代表未来完整轨迹认证。
4. Kit 首次旋转视口新建 `omni:kit:centerOfInterest` 时发 property resync，原阀门 SceneGuard 把它当物理拓扑变化。仅放行已知无物理相机的该属性；prim、新碰撞、其它区域属性仍中止，补故障注入回归。

## 6.2 验证

- 实际 app update 触发生成、应用、开始采集 Widget 回调，回调中 World.play 调用均为0。生成和 Codex 位于外部进程，现有主线程执行 USD 修改和接触动作。
- 同一已应用方案、同一种子实际参数相同；换种子改变光照和背景布局。关节q/qd、根位姿/速度、位置/速度目标、刚度/阻尼、力/速度上限、限位、质量、惯量逐项不变，96形状保留。
- 阀门1正转89.711°，200状态/200 RGB；换种子反转−89.834°，168状态/168 RGB，均实际接触反馈通过。回合新增 `randomization.json`，元数据含资产、索引/hash、来源、实际值。正转 HDF5 读回与原数组及 Genie 元数据一致。
- 背景显隐只渲染不推进物理，图像中纸箱/瓶子可见；差异3986像素超过10灰度，原生状态逐项相同。该统计包含渲染差异，不作语义分割/曝光同步证明。
- 证据 `outputs/genie/acceptance/`、`outputs/genie/generated/`、`outputs/genie/episodes/20261106_171107_67738a9a9795`、`20261106_171654_d1046a34ecf0`。完整离线回归304项通过；补CLI选项范围测试后，最终针对性回归49项通过。

## 仍需区分

当前为已有资产组合与静态视觉背景/光照随机化。没有生成新的可操作机构，没有随机化现有机器人/目标物理参数；同事 Isaac Lab 接触任务源码未提供，尚未接入其并行执行器。正式训练格式、相机标定、曝光同步和大批吞吐仍待验收。切换工作站会销毁会话背景层，需重新应用生成方案。
