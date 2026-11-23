# Isaac Sim 6.2 烟雾资产与效果核对（2026-11-20）

## 问题

确认当前 Isaac Sim 是否提供烟雾资产，供后续工厂/电气柜冒烟场景选型。

## 核对结论

- NVIDIA Flow 提供实时稀疏体素流体及烟火效果；烟雾属于运行时效果，需要相应扩展和渲染设置。
- 本机 `/home/jy/micromamba/envs/isaacsim6.0/lib/python3.12/site-packages/isaacsim/extscache/` 已有 `omni.flowusd-110.0.4+110.0.0.lx64.r.cp312.u7f4`。`config/extension.toml` 标题为 `Flow USD`，关键词包含 fire/smoke；`docs/Overview.md` 明确描述实时烟火模拟。
- 该扩展 `omni/flowusd/scripts/common.py` 列出 Fire、Smoke、Steam、Dust 预设分类；本机实际附带 `data/presets/Fire/Fire.usda` 及烟火测试场景。不能仅凭分类断言所有预设文件均已本地缓存。
- 本机还存在 `isaacsim.replicator.incident.core-0.11.12+110.4.0.lx64`，包含 `data/warehouse_fire_settings.usda` 和 `pyro_demon/` 实现。Isaac Sim 6.2 官方文档明确该扩展使用 Flow/PhysX 构建带烟火灾事件。
- Omniverse 官方可下载资源中，Particle Systems Asset Pack（文档标注 159 MB）包括烟雾/火焰等预设；Extensions Samples Asset Pack（900 MB）包括 Flow 示例。这里只核对了资源目录，未下载或验证旧示例与当前 Kit 的兼容性。

## 验证范围

只读检查本机扩展文件及官方文档；未启动/修改仿真，未验证扩展当前是否启用、相机出图、性能、深度/分割或传感器响应。后续接入应在 Isaac Sim 6.2 实测，不能把视觉烟雾效果当作已经验收的消防 CFD 或传感器散射模型。

## 加载预设的源码核对

- 旧官方教程的 UI 路径为 `Window > Simulation > Presets`，拖入场景可添加效果，双击则会打开原始预设文件。当前本机 Flow 核心扩展的 `scripts/extension.py` 只注册命令及图节点模板，未注册预设浏览窗口；本机扩展文件搜索亦未发现 Flow 预设 UI 包。不能承诺启用核心后必然出现该菜单。
- 没有预设 UI 时可在已运行的 Isaac Sim Script Editor 中使用 `omni.kit.commands.execute("FlowCreatePresets", preset_name="Fire", paths=[目标Xform路径], create_copy=True)`，并启用 `/rtx/flow/enabled`，随后手动 Play。命令签名来自 `scripts/commands.py` 的 `FlowCreatePresetsCommand`，本机 `tests/test_commands.py::test_preset_command` 与 PhysX 的 `scenes/ForceDemo.py` 也采用此命令；本次未实际执行。
- `Smoke` 在分类列表中不代表本地存在 `data/presets/Smoke/Smoke.usda`。下载其他预设后，创建命令的 `url` 参数接受实际预设 USD 路径，`preset_name` 须与其结构匹配。

## 后续下载与原生 GUI 验证

用户随后要求下载并加载，且在初查无运行中实例后明确授权“你直接打开就行”。本机 Isaac Sim 6.2 原生 GUI 已在 DISPLAY=:1 启动，Python Server 8226 可连接；未启动第二个仿真进程。最近旧日志为匿名 World0 + Fire 演示，未查到可恢复的已保存文件，因此当前新启动的默认场景中单独加入烟雾。

- 证据目录：`outputs/flow_smoke_20261120_6wf6b4s7/`；下载清单 `download_manifest.json`。
- 真正的 Flow Smoke 预设位于官方 `Extensions_Samples_NVD%4010010.zip` 的 `Assets/Extensions/Samples/Flow/presets/Smoke/`，名称为 `DarkSmoke.usda`、`DenseSmoke.usda`，并没有通用 `Smoke.usda`。已提取两份原始预设、缩略图和包许可；HTTP Range 实际提取 132851 bytes，ZIP CRC 校验通过，原始 USDA 均无外部资产引用。
- 当前加载 `/World/SmokeDemo`，基于官方 DarkSmoke 原始副本。源层 `metersPerUnit=0.01`、Y-up，当前场景 `metersPerUnit=1`、Z-up。官方复制命令会处理速度/重力轴向，但并非所有属性都自动换算单位；本次显式设置半径 0.05 m、密度体素 0.01 m、向上速度 4 m/s，吸收系数按长度单位反比换算。
- 原始 DarkSmoke 虽为灰黑配色，内部仍启用燃烧及燃料；当前副本将 `fuel=0`、`burn=0`、`combustionEnabled=false`，直接发射 `smoke=10`，原始下载文件未修改。
- 保存场景：`outputs/flow_smoke_20261120_6wf6b4s7/纯烟雾_DarkSmoke.usda`，20800 bytes，无外部资产引用，另有 `load_report.json`、`final_runtime_report.json`、`final_validation.json`。
- `smoke_final_a.png` 与 `smoke_final_b.png` 为实际视口 RGB 1280×720、仿真时刻约 2.50/4.02 s；最终图平均 RGB 94.04，393580 bytes，连续画面 17173 像素变化超过 10 灰阶。视觉确认黑烟翻滚、无火焰；当前 timeline 持续播放，Flow 开启，GPU 总占用约 3.9/24 GB。
- Native `save_as_stage_async` 在本次会停止 timeline，并可能把编辑器相机的矩阵操作改写为平移/旋转等操作。保存后应重新确认并恢复用户期望的播放状态；改相机时用 `MakeMatrixXform` 或按实际 op 类型写入，不能假定第一个 xformOp 接受矩阵。

这里只验收纯烟雾视觉加载、动态帧与场景保存；不包含 CFD 或传感器散射验收。

## 阀门1与工厂弥漫扩展

用户明确选择阀门1，要求分闸冒烟、合闸渐消，并进一步要求工厂环境和弥漫烟层；已在同一6.2 GUI完成。

- 持久代码：`scripts/valve_smoke_demo.py`。UI只排队，更新事件读取`valve_feedback._joint_info`的PhysX实际转角，映射烟量并低通；演示端点0°合闸、90°分闸。副本增加演示驱动，源被动阀门不改。
- 原资产为`/home/jy/datasets/vla_data/L2_仿真运行/场景/操作台_piper_table_v2/asserts/valve/valve_1/valve_asset.usd`，SHA-256前后相同：`e4cebeed3e810ab9d08c4573f1a6a35bd265811d33c53816b95945398e40f844`。
- 实际Widget回调在app更新事件调用并验收：分闸89.9377°、出烟99.88%；合闸0.0612°、停源后旧烟自然消散。中途停止保持37.7873°，重开面板不改变目标或烟量。证据`valve_smoke_validation.json`、`valve_final_report.json`。
- 工厂使用缓存NVIDIA静态模块，43实例、14种资产；包含厂房、货架、工作台、输送、配电箱。真实桌面三角面查询高度0.994051m，阀门出烟锚点Z=1.119482m；背景无新增物理对象，相机复用现有视口。
- 主源维持阀口烟；独立Flow层提供近处／周围／车间三级延迟发射域，传播滞后0.8/1.4/2.5s，最大域半尺寸3.8×3.6×1.15m，体素0.06m。属于视觉扩散近似，不代表CFD标定。
- 工厂分闸约13s后三层强度99.9998%／99.9261%／96.6037%；合闸4s后最远层仍82.2%，再过18s三层归零。全程不隐藏/reset烟层。`factory_smoke_validation.json`保存状态。
- 远处货架／右设备ROI的冒烟变化均值27.20／23.93灰阶，合闸消散后误差0.56／0.24；左侧ROI也变化，证明不限阀口。见`factory_spread_visual_validation.json`。GPU约5.1/24GB。
- 最终场景：`outputs/flow_smoke_20261120_6wf6b4s7/工厂阀门1_分闸弥漫烟雾_合闸消散.usda`。重开后先启用Flow及Python Server，运行`python3 scripts/valve_smoke_demo.py`恢复面板；USD自身不保存Python回调。
- Kit热更新若`importlib.reload`仍读旧源码，已验在模块自己的命名空间显式compile/exec当前磁盘文件。重接保留已有控制目标和烟量，并显式unsubscribe旧事件。

## 一次完整演示（2026-11-20）

用户再次要求演示完整分闸到消散。初查旧GUI已关闭；已恢复单个6.2 GUI并打开保存场景，未重建资产。为“整个车间”将本次副本最远烟层覆盖扩大为10.8×12.8×5.2m的作业空间。

- 本次证据：`outputs/valve_smoke_demo_20261120_i8vpdjp2/`；场景副本`工厂阀门1_完整演示.usda`，原保存场景保留。
- 原生Widget完整顺序：清晰合闸 → 分闸89.9377° → 等待弥漫并保持 → 合闸0.0612° → 原烟层自然耗散；仿真时刻48.73s完成，最终主源及三层扩散强度全零，继续保持合闸播放。
- `01`至`05`五张实际RGB保存阶段；大ROI冒烟与初始差异14.46灰阶，消散后1.56；末图平均RGB80.80、1.25MB。详见`demonstration_report.json`、`physical_feedback.json`和`image_validation.json`。
- 本次原生GUI启动隔离ROS污染后，显式使用Isaac自带humble库路径和`ROS_DISTRO=humble`，ROS2 Bridge也正常加载；不改变项目配置。

## 正式扩展与脚本清理（2026-11-20，当前入口）

用户要求免终端脚本的原生扩展，并清理scripts。代码已迁入`exts/routemanager.valve_smoke`，菜单 **仿真工具 → 工厂阀门烟雾** 一键打开`data/factory_valve_smoke.usda`、开始播放并显示中文面板。扩展ID `routemanager.valve_smoke`，版本0.1.0。旧`scripts/valve_smoke_demo.py`已移除，前述手动脚本方式被此入口取代。

- 本机在6.2包的`extsUser/routemanager.valve_smoke`创建指向仓库扩展的链接；通过扩展管理器的autoload控制设置持久启用。不带阀门扩展`--enable`参数的重启确认自动启用，菜单在新匿名场景成功打开打包场景与控制面板。
- 运行不依赖Python Server或scripts目录；控制器独立PhysX四元数twist反馈与既有`valve_feedback`算法在0/42.23/89.94/0.06°逐项一致，分合闸和烟层渐消通过；禁用释放订阅、销毁窗口、移除菜单并停源。启用本身不换场景；切换前备份未保存层，RouteManager持有World的会话拒绝外部替换。
- 场景根层15个资产引用已重写成相对路径；原网格、纹理与阀门库不移动，清单`data/assets_manifest.json`。保留原先所有场景/验收输出。
- 证据目录：`outputs/valve_smoke_extension_20261120_q2h9o7a5/`；`native_validation.json`记录原生回归，`restart_launch.json`记录重启参数，`unittest.log`记录390项完成且1项跳过。
- 清理前保存Git状态和二进制diff。经活动Python/JSON/shell配置引用审计，移除9个迁移或过时实验脚本；287个字节码缓存清理。可恢复备份`/home/jy/data/repo-backups/RouteManager/scripts-cleanup-20261120_juy35t_1/`，逐文件hash与原因见`manifest.json`，完整清单在证据目录`cleanup_manifest.json`。
- `scripts/README.md`新增功能入口索引；现行控制、采集、验收工具与`arm_calib.json`保留。根README与目录管理记录已更新。

## 官方来源链接

- https://docs.omniverse.nvidia.com/extensions/latest/ext_fluid-dynamics.html
- https://docs.omniverse.nvidia.com/extensions/latest/ext_fluid-dynamics/using.html
- https://docs.omniverse.nvidia.com/usd/latest/usd_content_samples/downloadable_packs.html
- https://docs.isaacsim.omniverse.nvidia.com/6.2.0/action_and_event_data_generation/index.html
