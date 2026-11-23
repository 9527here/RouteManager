# URDF20261116四雷达安装提取与完整TF树

用户提供`/home/jy/文档/xwechat_files/wxid_540qzhvsbtnu22_115d/msg/file/2026-11/URDF20261116/URDF/`，要求提取单独拆出的雷达，做整体TF树。仅提取资料/树，不自动重导当前整机或启用点云仿真。

## 来源与固定安装

`urdf/URDF.urdf`经check_urdf通过，32links/31joints，相对11-12版本只增LD1～LD4四个link和fixed joint；共同joint origin最大数值差5.0973e-6m，主要为导出小数精度。四个parent均base_link、RPY均0：

- LD1，CSV组件“激光避障总成-1”：`right_obstacle_laser_mount_frame`，xyz=(0.00010683,-0.22713,0.14562)m。
- LD2，组件`mid-360s_fov-1`：`front_lidar_mount_frame`，xyz=(0.30795,-0.00021766,0.03571)m。
- LD3，组件“激光避障总成-2”：`left_obstacle_laser_mount_frame`，xyz=(0.0011068,0.2271,0.14562)m。
- LD4，组件`mid-360s_fov-4`：`rear_lidar_mount_frame`，xyz=(-0.37926,0.00028206,0.11709)m。

不能继续根据旧参考包称其为XT32。组件名只证明CAD标识；安装坐标不等同光心/点云测量坐标。前后物体方向可能已烘焙STL，不能把RPY=0解释成前后测量方向相同。后续点云对齐需正式型号、安装frame到measurement frame的原点/轴向或TF；当前未推定。

旧base_link.STL533939三角、新base410959，差122980，恰等于LD1/3各20910、LD2/4各40580之和。当前交付USD仍来自旧底盘，未来加传感器不得直接重复叠加同一外观。新CADbase质量29.648，原29.887；本次未将这些物性/原始大限位写回已修正的USD。

## 交付

`outputs/h012_tf_tree_20261116/deliver/`：整机TF树.svg、整机TF树.txt、整体TF表.csv、雷达安装坐标.csv、lidar_mounts.urdf、meshes/LD1～LD4.STL、说明.txt。
ZIP `outputs/h012_tf_tree_20261116/H012_整体TF树与雷达安装提取_20261116.zip`，2,027,526字节，10文件，SHA256 `2498c7712e24cedc4f818a4ffee5ccbd071f1dd0ba2b2d958e7cbd90c5af24c7`。

完整树基于当前英文简版`humanoid_robot.usd`（SHA76cbfaada...），保留实际已发布72条关系：58刚体+7光学frame+7旧光学别名，加odom根，再加4CAD安装frame。共77frame、76edge，26固定/50运动关系（含odom），没有环或重复父帧。原新URDF只有32frame，不含当前夹爪和光学TF，不能直接把原树冒称当前完整整机。

CSV动态数值是USD保存的默认q姿态参考，不是实时TF/机械零位；固定项常量。odom→base起始单位矩阵，不使用模型在世界中的离地高度.332m冒充odom值。相机直接取当前ROS RawTransformTree静态值，已含USD相机到ROS光学约定转换和右腕手眼应用；不虚构未发布/未知TCP帧。物理joint默认相对T使用A*motion(q)*inverse(B)，A/B来自USD localPos/Rot0/1，q来自home元数据；与保存几何姿态最大位置差2.50e-16m/旋转差4.94e-8rad。

当前USD与运行GUI未修改，橙色新安装frame不声称已进入当前运行TF。提取URDF采用英文mount帧、原CAD link/视觉/碰撞/物性，网格引用改相对路径，动力学未核定。说明含ROS Domain58的robot_state_publisher命令，可在现有整机树上额外发布四个安装frame，不发布点云。

## 验证与实现坑

work/tf_data.json记录源URDF/USD SHA和全部数据；existing父子关系与已运行验证的72条TF逐项一致。四新frame xyz/rpy直接来自joint origin。提取URDF通过check_urdf，四STL字节与源一致；SVG XML检查77个node/76个edge，CSV76行/quat单位范数，ZIP CRC及逐文件字节一致。
work/mount_tf_runtime_validation.json：系统ROS2独立进程robot_state_publisher在私有Domain200发布，独立rclpy订阅/tf_static，四frame全部收到且数值误差<1e-12；发布进程随后正常退出，未触碰现有Domain58。当前原模型未改，尚未启用雷达仿真。

原生USD Graph的rotation属性读回为Gf.Quatd，不可list()，须GetImaginary()+GetReal()转xyzw。动态q出现欧拉奇异时RPY不唯一，保留四元数/矩阵。SimulationApp.close在finally可能令未捕获异常最终进程退出0，故必须保存异常并要求成功报告/数值断言，不能只看exit0；本次最终提取/发布/交付报告均通过。生成与验证脚本仅留work目录，不增加运行包复杂度。
