# H012话题规范v2对照与底盘驱动性能细分（2026-11-17）

用户在卡顿定位过程中提供正式话题规范：https://sv-agent.yuque.com/hzxtq9/oro1s3/nsq6xb8rv15q4p40 ，标题《ROS2消息定义规范-v2》，页面声明ROS2 Humble、按2026-11-10源码核对。普通web连接器无法访问，使用现有已登录IAB浏览器只读取得正文，未编辑网页或发送消息。代码块未在可见DOM里暴露，不能编造完整自定义.msg字段；权威实现仍是TopicContract与robot_interfaces源码。

## 规范与当前包差异

机器可读对照`outputs/h012_ros2_contract_v2_20261117/contract_comparison.json`，当前包仍未修改。

- 公共结构为robot/role/subject，仿真用sim。关节control与feedback的JointState按name映射、角度rad；夹爪是物理宽度m。当前canonical臂/头/腰/lift主干匹配，但还有单独gripper subject与旧robot/sim直接控制入口，正式部署需明确模式/收敛控制路径。
- 相机话题按camera_role，不按品牌/型号/序列号；USD内部相机prim仍可保留用户要求的实际型号+安装位置英文名。当前以right_wrist_d435_rgb_camera等构造ROS路径不符，应映射到right_hand_camera等role；额外三路头部环视role以profile为准，不能据文档四个常见例子假装已有完整七路枚举。
- 规范夹爪反馈是A/feedback/gripper_joint_state，sensor_msgs/JointState，position以m表达。当前A/feedback/gripper_opening为Float64且无header，不匹配。基于实测仿真关节换算宽度可用，但应标明来源，不能目标回显；原厂家模型约86.38mm饱和边界保留，不伪装120mm。
- 底盘应R/chassis/cmd_vel、R/chassis/odom，当前全局/cmd_vel、/odom不匹配。
- 规范有基座表达的feedback/flange_pose和feedback/tcp_pose（PoseStamped）。当前只保存法兰/标定TCP的TF，没有这两路PoseStamped端点，应从实际PhysX变换生成，声明坐标系/参考点；不能伪造未知抓取TCP。
- 默认QoS：控制RELIABLE/VOLATILE/depth1，设备反馈和相机BEST_EFFORT/VOLATILE/depth1，心跳/门禁/模式RELIABLE/TRANSIENT_LOCAL/depth1；具体节点允许显式队列深度选择。当前sim臂反馈曾实际观测为RELIABLE，其他多处依赖SDK默认，应对照实际profile而非只改字符串。
- control是仲裁后的最终软件目标，应由仲裁器唯一写入。USD作为设备仿真桥订阅control是正确层级；上层算法应走policy/Program上下文协议及唯一operation_manager。不能把ProgramJointCommand直接remap成裸JointState，也不应仅为“话题齐全”在USD补假Action Server、operation_status或control_ready。
- Frame不是namespace；公共TF需唯一frame或隔离TF图。规范同时要求真实状态、时间新鲜度、use_sim_time及停止/断流语义。应保持用户RGB-only、域58、J4/J6官方语义；不能因规范列出可选depth/wrench就擅自加深度或全零Wrench/点云。
- 正文没有规定每路Topic固定Hz。物理240Hz/状态20Hz等是当前实现选择，不可借降低频率宣称符合规范或完成性能优化。

## 性能已进一步缩小到两个底盘驱动共同触发的路径

原约160ms基线测量时用户GUI同时运行。用户关闭GUI后的新副本约88ms；这是负载条件差异，不是正式包已优化。相同新副本内每case100次update/400物理步/1.666667模拟秒、240Hz、无视口渲染、RGB全部关。

`outputs/h012_performance_20261117/graph_group_profile.json`，私有域210：

| 禁用分组 | 平均ms/update |
|---|---:|
| 基线 |87.65|
| 16个ROS订阅节点 |84.57|
| 48个ROS发布节点 |89.25|
| 全17个ArticulationController |12.42|
| 仅SteeringDrive |88.04|
| 仅RollingDrive |91.65|
| 恢复基线 |92.56|

`controller_group_profile.json`，私有域211：

| 禁用分组 | 平均ms/update |
|---|---:|
| 基线 |87.43|
| SteeringDrive+RollingDrive两者 |12.17|
| 其余15个机械臂/夹爪/本体控制节点 |87.45|
| 5个LegacyDrive |87.68|
| 恢复基线 |88.51|

主要触发路径已从“整图”进一步确定为两个底盘驱动：保留全部ROS接口，仅同时停两底盘驱动即可大幅下降，单停一个仍慢。不能再把主要原因简单归为597个节点或相机/TF/Publisher数量，也不能把禁底盘驱动作为交付修复。仍需区分重复目标写入、实验Articulation API开销与保持整个物理树唤醒的成本；未证明某个单独C++函数。

代码scripts/h012_mobile_authoring.py将DriveController.execOut同时连两驱动，60Hz，即使无速度输入也输出舵角/零轮速；scripts/h012_swerve_embedded.py的stopped分支仍每轮返回目标。已读idle-jitter-wake-lock与11-02四舵轮记录：可参考去掉无效持续目标写入，但不能把旧根因直接套本轮；唤醒也不能用高层set_joint_velocities污染全身速度目标，禁止运行中补Articulation API。

本轮没有改正式USD、run.sh或压缩包，最终ZIP beaffa552b5c8aac1f71f49a26083c08778ad817518001c19ab65aec92ceaef2核对不变。所有禁用/恢复只发生在独立副本Session，程序均正常退出；没有重开用户已经关闭的GUI或发送/real控制。
