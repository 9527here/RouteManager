# H012整机＋单右臂ROS2交付（2026-11-17）

用户要求取消humanoid_dual_arms入口，改成单右臂且保留ROS2 Graph。当前交付只有humanoid_robot.usd与rm65_right_arm_gripper.usd；整机二进制/8个依赖组件不变，单臂包含右RM65、CTAG2F120、D435与内嵌ROS2设备桥v2，22刚体/18DOF/11原生mimic，基座位于世界原点并保持原安装旋转。质量与此前官方臂段＋CAD附件口径完全相同，右8.311468kg，J6 .5461383268kg；机械/光学属性签名未变。

scripts/build_h012_right_ros2.py从已验独立右臂USD与旧设备桥图构建；右侧路径、targetPrim、脚本反馈主题与home DOF重新映射，移除左臂节点。h012_pose_feedback_embedded.py根据topicsJson keys选择实际侧，不再硬编码两侧；新USD保存脚本文本，旧交付未改。

发现与修复：正确固定基座的ArticulationRootAPI在世界FixedJoint上，但IsaacComputeTransformTree对该关节prim不会展开刚体链，只得到right_fixed_base_joint→world。不能为TF把根改到刚体而破坏fixed_base。最终按physics:body0/body1分父组，为每组创建原生ComputeTransformTree（显式parentPrim与targetPrims）＋ROS2PublishTransformTree，60Hz状态门触发；22刚体加光学/法兰/标定TCP共25条边、26frame，无固定关节假frame。129节点图只保留右侧接口。

验证outputs/h012_right_ros2_20261117/work：实际ROS命令/反馈、J4/J6移动、50mm夹爪反馈.050000027m、原生mimic误差约1.8e-6rad、实际PhysX法兰/TCP误差约1.2e-7m；固定基座、Stop/Play通过。TF完整含所有22刚体，在home/腕运动/restored/StopPlay与实测PhysX逐项对照。腕RGB默认关、开启出图/关闭停发、K/D及frame不变，其后关节控制正常；四角渲染和含空格目录重开通过。启动器主包--model right与独立包默认右臂均完成真实180帧启动，使用仅替换DDS域的测试副本隔离228；正式仍强制58。全套最终日志无Error/Traceback。第一次测试自带无用cmd_vel发布器、以及早期未展开TF版本均留证未交付。

当前L2/H012_RM65/20261117_full_right_ros2，当前版本链接已更新；旧版本保留。整机＋单右臂主包16文件（2USD、8组件、run/README和4文档），另单右臂ROS2包3文件（独立USD、默认右臂run、说明）。run --model full/right，RGB按需；直接GUI打开需Bridge＋ScriptNode＋Play。主包与单臂同namespace不得同域同时运行。旧训练/服务预设未自动切换，用户现有GUI未操作。

型号、相机标定、夹爪86.38mm模型行程、真实雷达物性等边界沿用此前物性版。

## 交付约定与历史清理

用户后续明确仅保留一个整机＋单右臂完整ZIP，不再单独打包单右臂。历史独立包及旧版已移出日常目录；当前模型不变，见[h012-library-cleanup-20261117.md](h012-library-cleanup-20261117.md)。
