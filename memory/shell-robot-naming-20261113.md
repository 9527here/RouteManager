# 外壳人形按实际部位命名（2026-11-13）

## 用户要求与范围

用户要求按命名规范修改关节和link，进一步说明“根据机器人实际的部位来改名字”。指定的`outputs/deliver_humanoid_20261112/命名规范.txt`实际为旧交付说明；同目录下`humanoid_shell_usd_20261112/使用说明.txt`才是小写/下划线/左右臂序号规范。沿用当前服务先看、不导出的约定，旧USD/URDF交付与原CAD均保留。

## 当前命名

当前18765会话`/World/H012Preview`，灰色机身、对称双臂、白腕壳/相机、黑两指，原始刚体58、物理关节58、可动DOF49，名称全局唯一。原有116个link/joint条目中61个改名：

- `SJ → lift_top_link`，关节`lift_joint`。
- `XB → torso_link`，关节`torso_pitch_joint`。已实读其世界旋转轴近-Y，不能误称yaw。
- `TB → head_yaw_link`、`TBFY → head_link`；关节`head_yaw_joint/head_pitch_joint`。
- `XBXJ → chest_camera_link`、`chest_camera_pitch_joint`。
- `YB/Y1..6 → right_arm_base_link/right_arm_1..6_link`，Z对应left；六轴关节`right_arm_1..6_joint/left_arm_1..6_joint`。
- 双臂实际固定在躯干，固定关节`torso_to_left_arm_joint/torso_to_right_arm_joint`；未按示例虚构lift直连或新chassis刚体。
- 夹爪基体`left_gripper_link/right_gripper_link`，主动轴`left_gripper_joint/right_gripper_joint`；原细分从动连杆/关节已小写且区分机构，保留。每侧11从动轴的倍率与旧命名一致。
- 轮组根据实测位置（前+X、左+Y）确定：1前左、2后左、3前右、4后右。ZX为`caster_<位置>_link/joint`，CL为`<位置>_wheel_link/joint`。
- 根`base_link`保留；固定世界关节`world_to_base_joint`。

完整清单`outputs/humanoid_named_20261113/name_mapping.json`及`名称对照表.md/csv`，另有对应新名字的默认关节姿态、软件mimic、相机挂载JSON。没有导出新USD/URDF/ZIP。后续导出整机/单臂须同步这些名称和控制配置，不能继续交旧文件冒充改名版本。

## 现象、根因与修法

实现`scripts/rename_shell_robot.py`。USD25.11的`Usd.NamespaceEditor`在当前SessionLayer编辑引用内prim时会作者化relocates，并迁移已有相机子节点/关系目标。按深层到浅层逐一改，原磁盘层保持未脏且文件hash未变。不要只改displayName，也不能直接改原引用文件。改名前后几何、关节参数、惯量、材质、镜头光学和关系路径归一化核对一致。

物理停止会恢复动态xform和速度/关节state；比较停机前快照时须明确区分这些动态状态与静态装配参数。完整静态验证散列包含9494项属性/关系，运行状态另外用原生反馈验证。

6.2旧`isaacsim.core.prims.Articulation`在`initialize()`重新建view时，`_is_initialized=True`会保留旧`dof_names/body_names`缓存，即使`_physics_view.shared_metatype`已是新名称。须从Scene注册表**registry_only=True**移除旧包装器，再包装同一根prim；不能重载第二台机器人。完成显式重建后用`scripts.physics_view_guard.acknowledge_rebuilt_view`解除原视图失效锁存，保持暂停。

相机RenderProduct关系会随NamespaceEditor重定向，但原CameraSensor/Hydra包装器在命名迁移和物理重置后未能产生新帧。只替换authoring_object不足。必须先销毁旧sensor运行资源/旧camera_params annotator，再为现有Camera prim重建CameraSensor，立即停用产品；保留相机本地矩阵及所有实测/标称光学属性。**传感器重建放在最终物理view重建之前**，否则拓扑通知会使view失效。顺序见`refresh_sensors.py`、`rebuild_after_sensors.py`；最终按需CPU取图已成功，无CUDA错误。

`robot_manager.py`兜底mimic和主动关节查找兼容新`*_gripper_joint`及旧`*_gripper_right_2_joint`。当前实例显式保存新mimic表和leader名字，只重建索引，没有再次调驱动增益。相机挂载配置和动态检查脚本已支持当前名称映射；旧验收文件保留原名，不追溯改写历史证据。

## 验证

- `rename_validation.json`：原生49DOF、58links、唯一关节根；全小写唯一名、关节body关系有效，静态装配/物理/材质/光学散列一致、原源文件未修改。
- `motion_validation.json`、`motion_feedback.npz`：改名后PhysX 240Hz、正常重力、固定底座空载，2016步/8.4秒；双臂六轴逐一镜像±2°、头偏航+5°/下俯+2°、夹爪0→0.7→0，完成。最大臂跟踪约0.146°，最终臂待机误差约0.0584°；非全范围/真机验收。底盘8DOF未写位置目标。
- `mimic_compatibility.json`：新旧命名的索引映射完全一致，两侧各11从动轴，倍率不变。
- `camera_validation.json`、`renamed_wrist_check.jpg`：改名后双腕按需RGB均见两指/两指垫，左指像素8655/8745、右15080/14952；右腕640×480实测K/D保留。此为待机静态复验，前次动态左右环视遮挡4.1%/14.1%的结论没有被撤销。
- 最终暂停、整机总览、10个sensor产品全部停用；保持30FPS轻量预览。HTTP关节列表/反馈、夹爪两侧反馈和相机规格需以后以当前原生状态读回，不能只看旧JSON。
