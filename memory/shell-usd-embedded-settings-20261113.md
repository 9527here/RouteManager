# 外壳人形USD内嵌默认姿态、原生夹爪联动及相机（2026-11-13）

## 用户目标与当前状态

用户要求默认姿态、夹爪联动和相机直接在USD里生效，不再单独读取`default_joint_positions.json/gripper_mimic.json/camera_mounts.json`。已在18765当前灰色/新部位命名会话实现；沿用“先不导出”，没有新USD/URDF/ZIP交付。源码`scripts/embed_shell_robot_settings.py`，证据`outputs/humanoid_usd_embedded_20261113/`。默认姿态和相机可直接显示；夹爪在PhysX播放时只控制主动关节即可原生跟随；不会自动启动机器人动作或七路持续渲染。

## 默认姿态与相机

默认姿态同时写入刚体FK烘焙变换、`PhysicsJointStateAPI`（角度以度存、线性米）、驱动初始目标；根上的类型化`routeManager:homeJointNames/homeJointPositions`方便程序查阅，真正初态不依赖程序读取元数据。删除旧命名的历史symmetricHome关节字典。

相机仍是对应刚体下的11个原生USD Camera prim（7逻辑路），保存相对变换、原镜头API参数/实测或标称光学、裁剪范围；新增类型化role/rigId/stream/model/resolution/calibrated属性及mountBody关系，根上有cameras关系。右腕D435 RGB仍640×480实测K/D，其余标称近似。默认按需渲染，10个当前运行时Sensor产品全部停用；**以后导出机器人时应只保存Camera和光学配置，排除/Render及运行时OmniGraph/RenderProduct，避免重新打开时全路渲染**。理想深度和实际Min-Z/噪声的原限制不变。

## 原生联动为何这次可行

旧故障是导入器的NewtonMimicAPI、每个从动轴的位置驱动及软件联动并存，曾发散到63rad；不能据此断言全部原生PhysX约束不可用。

本次使用**PhysxMimicJointAPI:rotX/Y/Z**，22个从动轴各引用同侧主动关节；`q_follower + gearing*q_leader + offset = 0`，故gearing为旧软件倍率的负号，offset亦取负。本机选择硬约束naturalFrequency=0/dampingRatio=0。必须移除从动轴`DriveAPI:angular`和其drive属性，剥旧NewtonMimic/休眠元数据；保留原几何、惯量、碰撞、关节帧/限位与主动轴驱动。此配置属于Isaac Sim6.2/PhysX实现，不代表其它引擎支持。

当前仍49原生DOF/58links，夹爪两个主动轴、22个原生跟随轴。`robot_manager.py`新增`_native_mimic_map_from_stage`，从实际native DOF路径和USD约束关系识别从动轴；`_build_mimic_map`用于接口隐藏的映射可包含native，但`_apply_software_mimic`跳过native从动轴，`_tune_gripper_drives`不再给它们补驱动力上限。旧软件联动资产兼容保留。当前只热替换相关内部方法，未全量热重载RobotManager其它未提交研发代码。

## 验证数据与范围

- `scripts/probe_shell_native_mimic.py`独立无渲染Isaac6.2进程：原对称右单臂6.2秒/1488步、11约束；整机6.2秒、22约束。正常重力、240Hz、固定底座空载，两次全开闭；**从未调用软件mimic，从未给从动轴下指令**。右单臂最大关系误差5.96e-5rad，整机8.09e-5rad。源USD未改，无额外渲染产品。
- 当前新命名/新相机服务，`live_native/motion_validation.json`：2016步/8.4秒，双臂六轴逐一±2°、头部+5°偏航/+2°下俯和双夹爪全开闭；仅指令19个非底盘非从动控制轴，22native约束最大关系误差8.09e-5rad，无发散。
- `embedded_settings_validation.json`：先匿名副本作者化，再USD文本序列化到匿名层回读，49默认关节、22原生约束、11Camera/7逻辑相机均保留。没有用自定义JSON字符串伪装原生功能。
- `default_pose_validation.json`：从Scene移除原Articulation包装器后重新建立物理，直接读取USD初始化状态；没有调用set_joint_positions，也没有读取外部JSON。默认位置最大误差见该JSON（约单步重力误差），低于0.002rad/m阈值。
- `camera_validation.json`：改动后双腕CPU按需取图，双指/两片指垫可见，右RGB640×480实测标定保留。没有重做头部全范围遮挡验收；原左右环视转头4.1%/14.1%边缘遮挡问题仍存在。
- 软件兼容离线检查：native从动轴零软件写入；旧资产的正/反倍率写入正确。最终仍须检查健康、原生名称/反馈、暂停与0活动Sensor产品。

## 后续交付与恢复

旧`export_shell_humanoid_usd.py`假设旧CAD名称且强制软件mimic，不能直接拿来导出这个新会话。后续导出整机/独立臂须适配新名称、原生Mimic关系、默认FK/状态、相机和材质依赖，并在新进程重新打开验证；不要把旧交付文件当新版本。

同会话恢复顺序：旧灰色新命名状态→`embed_live.py`（包含匿名回读、作者化、重建Sensor、重建PhysX包装器和解除失效锁存）→检查。`check_default_from_usd.py`可在不依赖JSON/不写瞬时关节位置的情况下重新初始化并验证默认姿态。运行时Sensor重建仍应早于最终物理view重建。旧三个JSON保留作构建输入与核对记录，无需删除历史证据。
