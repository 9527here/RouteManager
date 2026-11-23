# 已验证人形阀门迁入4环境Lab批采（2026-11-09）

## 用户范围

用户指出旧Lab批采只有机构，没有人形，明确要求把已验人形阀门动作迁入4环境，每套机器人+阀门、真实接触、实时显示。本轮选择已验阀门1正转90°，保持世界固定台架；没有把机构直接施力重标为人形，也没有引入阀门驱动或夹爪/阀门焊接。

## 实现

- `scripts/collect_humanoid_valve_isaaclab.sh/.py`：Isaac Sim6.2/Lab3，CPU PhysX/TGS/CCD，240Hz共享物理时钟；InteractiveScene克隆4套完整RM65双臂/CTAG2F120/阀门。首版1～4环境、每环境1回合。
- `humanoid_valve_lab_assets.py`：独立CPU USD控制器从`outputs/unified_workcell_20261103/bench.usdc`提取/重定位机器人和阀门1，保留物理与96碰撞体；初始化使用已通过的`valve_1/20261106_173500/snapshot.json`、geometry/snapshot.json和plan.roll=271.68782594°。原始源文件不改，副本在每批assets/。URDF和运行参数hash校验。
- `humanoid_valve_lab_adapter.py`：每环境单独的NumPy原生Tensor视图，复用RobotManager关节/夹爪语义；用greenlet3.2.4在同一主线程协作运行原`valve_runtime.run`。所有控制器提交本物理步意图后只推进一次共享Sim；没有多线程碰PhysX，也没有4个独立模拟器。greenlet隔离安装到`outputs/dependencies/humanoid_valve_py312`，不覆盖Isaac已有包。
- 原已验状态机和阈值全部保留：全开接近/下降、到位闭爪、实际双指正法向冲量/机械停稳、被动轮轴转角/滑移/全身碰撞、全开停稳且双指脱离后退出。仅新增逐环境物理反馈/安全策略路径入口，以及同名指垫/背板的当前robot_root筛选；其余环境仍进入碰撞几何检查。
- `assets/humanoid_valve_lab/runtime_parameters.json`来自桌面只读native采样，50DOF/96形状，包含增益/力和速度上限/限位/质量惯量及URDF hash。增益/力与旧state.npz逐项差0，限位与已验snapshot差0；机械臂native速度cap3.14、夹爪4rad/s。不是实物标定。
- `humanoid_valve_lab_recorder.py`：240Hz pre-q/qd/action targets → post-q/qd、TCP/root、轮轴实转、接触Ns、阶段；RGB30Hz，rgb_state_index/rgb_time对齐post；相机K和Gf行向量世界矩阵、URDF关节单位。每120物理步刷新partial HDF5，正常结束原子改名。预览4Hz与保存RGB独立，只保留最近3张监看图。
- `humanoid_valve_lab_ui.py`：顶部菜单“仿真工具→人形阀门批量采集”，独立中文入口，固定4环境×1回合，默认RGB+实时预览；复用进度/图像逻辑，不读写桌面World，不依赖当前L3工位。旧机构批采标题明确“无机器人接触”。

## 迁移踩坑与修复

1. Lab会在base_link补ArticulationRootAPI，和源BenchWorldFixedJoint形成两个USD根候选。必须给ArticulationCfg显式`articulation_root_prim_path='/BenchWorldFixedJoint'`；原生逐环境视图也必须匹配这个根，不能只传Robot父路径。每个原生视图count=1、50DOF/96形状。
2. Lab使用显式stage_id，不能`create_simulation_view('numpy')`默认-1。用UsdUtils StageCache的实际ID。通用PhysX刚体查询也改用该stage的原生RigidBodyView，按共享tick缓存；已有桌面路径仍用原接口。
3. 世界FixedJoint.localPos0不随env Xform移动。克隆后、reset前逐env加env_origins；root真实误差8.38e-8米。机器人初态/PD目标、mimic、阀门base/wheel/Mount均从已验快照恢复，仅发生在回合初始化。
4. 全场景有4套同名指垫/背板，旧`_contact_pairs/_tool_backing_clearances`全局按叶名找会歧义；改为当前`model.data['robot_root']`下唯一匹配，不能删掉其它机器人几何或扩大接触许可。
5. Lab最小Kit不含`isaacsim.core.simulation_manager`模块。FeedbackReader仅在没有显式`executor._physics_sim_view`时延迟导入桌面SimulationManager；不能为了兼容创建另一个World。
6. **Lab的PhysxManager默认把`/physics/disableContactProcessing`设为True**。早期夹爪已被阀门挡住（实际position894）却所有事件/原生接触视图都是0，严格8秒超时；不是可以降低承载阈值的理由。正确做法是场景声明官方`ContactSensorCfg`绑定wheel_link，构造器自动开启contact processing。此后原来的ContactData.normal/impulse事件流直接给出真实双指载荷，控制阈值不用改。低层备用接触读取实验已移除，失败目录保留。
7. 无GUI RTX须`ensure_isaac_rtx_render_update(force=True)`同步Fabric，禁止用静帧冒充实时；继承上一轮固定4路Replicator经验。人形第三人称eye=(1.05,-2.65,1.85)、target=(-.2,-.95,.9)，相对env_origins；Dome450使白色机器人细节可见。
8. 最后一次强制预览如果恰好落在RGB采样步，会重复保存终帧。生产者按rgb_state_index去重，独立校验器要求RGB时间/索引严格递增。旧首轮GUI有每环境1张重复终帧，作为旧试验保留；最终批次已修复。

## 验收

**最终以`datasets.json`中的accepted_training_batch为准：** `corrected_runs/人形阀门_20261109_183508_364174/`。旧18:13批次的物理/接触和时间戳通过，但机械臂在RGB中停在初始姿态，已被新校验拒绝并加`DO_NOT_USE_RGB.json`。JPEG hash变化来自其它画面变化，不能证明机器人视觉在动。`render_probe_*`为明确标记的直接置位诊断，不能冒充真实接触数据。

**视觉同步最终修复：** 原生Fabric在嵌套人形URDF上保留初始世界覆盖；物理TCP按K/world_matrix投影从v176移到v198，旧图手指仍在v176。删额外RootAPI和单独更新Hierarchy均未解决，生产不采用。新增`humanoid_valve_render.NativeVisualPoseBridge`：从本Lab stage的实际原生RigidBodyView读全部刚体位姿，仅向USDRT可视层发布`_worldPosition/_worldOrientation/_worldScale`；成像时关闭隐式物理及旧Fabric变换覆盖，结束恢复设置。每帧校验机器人q/qd/root/targets及全部刚体pose、共享tick完全不变。没有写物理状态或USD，没有重建Hydra。RGB另存可视指垫位置，独立与物理指垫对齐；并按固定相机的旧手指区域检查下降前后像素变化，排除轮盘运动/渲染噪声。旧冻结图变化率约1.45%，新图约55%，参考门槛10%。

总证据`outputs/humanoid_valve_lab_20261109/`，原桌面PID894792持续运行，无重启/换场景。

- 初次完整无训练RGB：`contact_05/`，4/4，实转89.896413/89.898984/89.896413/89.898984°，每环境1064状态、333步转动双指承载、base drift0，独立validation通过。
- **旧GUI物理试验，RGB已拒绝**：`final_runs/人形阀门_20261109_181312_673280/`，4/4实转约89.9°，4256状态/532RGB时序正确，但机械臂图像冻结。新校验会失败；保留`stale_rgb_rejection.json`，不得把该批当训练图像。
- `final_stream_observations.json`虽有168帧/168个不同hash，仍未证明机械臂视觉移动；该旧组机械臂冻结。正确图像只看`corrected_evidence/`，不能再引用旧`final_evidence/`作真实接触画面。
- **真实GUI停止**：`stop_runs/人形阀门_20261109_181107_160750/`，接近时点击实时窗口停止Widget，4回合中断，各91状态/11RGB，共364/44；--allow-interrupted完整性通过，success=false/cancelled=true，没有自动重启。STOP文件和失败/停止产物保留。
- 原桌面真实app更新事件中点击菜单/开始/停止，UI内World.play=0、13组原生状态/回调期间物理时间保持；`gui_launch.json/final_launch.json/stop_ui.json`。新增菜单不重置场景。
- 原阀门108项回归通过；新增命名空间、逐环境部分目标、共享时钟、GUI路由和RGB终帧去重等回归另见batch_regression.log。

### 修复后最终验收

- `corrected_runs/人形阀门_20261109_183508_364174/`：4/4，实际转角90.142654/90.134370/90.142654/90.134370°；每环境1064状态/133RGB、332步转动双指承载，合计4256/532；最大base漂移5.20e-7米，渲染/物理指垫误差0，手部下降图像变化率54.8%～55.7%。157.75秒。强校验`validation.json`全pass。
- `corrected_evidence/turn.jpg/json`等为真正机械臂接触轮盘的画面和同帧正载荷。旧冻结批次加DO_NOT_USE_RGB.json，目录归类见datasets.json。
- `corrected_stop_runs/人形阀门_20261109_184038_722683/`：真实窗口停止，4个中断回合各88状态/11RGB，合计352/44；可视/物理位置误差0、严格图像时间对齐，--allow-interrupted通过；success=false/cancelled=true且没有自动恢复。
- 新默认路径和GUI继续保持4环境、RGB/预览开启；最终展示已验收成功批次的最后一帧，不能把内部停止验收误当为成功回合。

## 边界

固定台架的阀门1、每环境1回合已通过；移动驻车、阀门2/3与其它人形动作、连续回合重置和更大规模吞吐仍待验证。没有训练RL、没有真机验收。当前Python控制/几何检查按环境协作，尚未宣称GPU控制器吞吐提升。代码本机未提交；README为日常入口，TODO的DATA-03记录已验范围，DATA-01继续保留后续任务。
