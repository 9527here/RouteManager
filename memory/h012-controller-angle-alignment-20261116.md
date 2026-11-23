# H012控制器关节方向统一版（2026-11-16，前序来源）

> 后续：2026-11-17已由[官方RM65组件装配版](h012-official-modular-assembly-20261117.md)替代。新版重建官方六轴几何与惯性、独立挂载夹爪/相机，并接入四雷达CAD安装模型/TF。本记录保留为前序来源证据；角度已同为官方语义，不需再次反号。

用户追问CAD里为何反，并要求检查能否解决。新交付`outputs/h012_controller_angles_20261116/deliver/`仍只有整机USD、双臂USD、run.sh、短说明4文件，脚本与域58策略不变。ZIP为同级`H012_整机与双臂_USD_关节方向统一版_20261116.zip`，31,359,055字节，SHA256 `8997795adc4561eac3dcc11eae4eb4f0c86b6fae58204405544cf06382c89790`。
整机最终SHA `a60413580707a3230f39ffe282b2ff58ef71e26f1b3574c50036794437c3cc51`；双臂SHA `beeafcf1c427cdc1c4f17c77736aaa6e2333d1c5745d4fb8ae1d66efe721b052`。旧版和原厂家URDF未覆盖，当前GUI未重载；切换时应关闭旧实例后开新版。

## 根因与左右依据

CAD几何轴线没有天然正向，导出采用所选基准轴/坐标系；与控制器编码器约定需显式统一。源CSV：Y4/Y6使用基准轴15/17，axis=(0,1,0)；Z4/Z6使用基准轴21/23，axis=(0,-1,0)。对齐各侧基座/法兰后，它们与官方正轴相反。文件不能还原当时具体勾选了哪个CAD导出选项，不要编造操作原因。

此前右臂手眼audit已发现CAD←MDH符号[+,+,+,-,+,-]，但交付控制Graph直接接position，遗漏了语义归一化。左臂源零位几何和轴线整体相对右臂Rx(pi)，在各自基座与法兰框架下复算101姿态也得到同一符号映射；不是套用镜像演示规则。真实右臂JSON20组关节/TCP支撑官方MDH定义；左臂没有独立真实采样，本次没有操控真机。

## 解法：在模型关节定义内重参数化

左右J4/J6取q_new=-q_old。不是在ROS外层再加乘号：命令、反馈、GUI关节控制与物理坐标原生统一为官方角度约定。
USD负轴不能写成axis=-Y，因此将两侧joint参考旋转同时右乘垂直轴180°：A'=A*C，B'=B*C；A'R(q_new)B'^-1=A*R(-q_new)*B^-1。关节零位相对变换不动，所有body/mesh/camera框架保持原样。用Hamilton四元数乘法保留符号，防止J6在±pi初始化分支跳变。

同步四joint的angular state/velocity、drive目标、homePosition、符号反向后的上下限；root homeJointPositions；底盘DriveController.configJson及root.mobileConfig的transport_arm_home。增益/最大力矩、质量/惯量、几何/材质、碰撞、22Mimic、相机K/D及手眼局部矩阵/ROS连接未改。
默认外观姿态不变，但右J4从+90°改为-90°、右J6从+180°改为-180°；左J4从-90°改为+90°，左J6约0°。新版直接收控制器语义rad角度，不能额外反J4/J6；旧CAD角度轨迹需转换一次，旧FK/IK和手动反号桥接需同步。
另存`work/URDF_controller_direction.urdf`作结构对照，仅改新厂商URDF的Y4/Y6/Z4/Z6四axis和对应限位，check_urdf通过。该原始结构副本仍有源CAD物性/大限位，不代替当前运行USD，不塞进简版ZIP。

## 验证

work/build_report.json：排除明确允许的坐标/默认值字段后，其余全部属性/关系哈希一致。work/aligned_fk_validation.json：每侧102个姿态，旧模型(S*q)与新模型(q)各link位姿完全相同（本数值计算误差0，不是真机精度）。六轴正向对齐后cos都>.9999997。官方URDF几何残差仍右1.3199mm/.0740°、左1.3336mm/.0774°，没有为凑数改CAD几何。

- native_dual/native_axes_validation.json、native_full/native_axes_validation.json：独立6.2/PhysX进程直接打开USD+Play、不设置初始q；两臂J4/J6各发+0.06rad，实际body旋转在官方正轴投影约+0.06，方向cos>.999997；canonical和legacy反馈均与实际q一致。测试没有软件符号映射。右J6初始负pi分支通过，没有绕整圈。
- core_dual：右J6目标-3.26159rad（跨负pi）跟随通过；双腕、夹爪30/50mm真实网格间距、100mm饱和约86.38mm、22Mimic、CameraInfo/TF回归通过。
- mobile_smoke_validation.json：新运输姿态互锁可放行，.03m/s真实前进.060231m并停车，末段XY跨度<.257mm；49DOF、7英文相机、K保持。
- dual_rgb：2腕RGB640×480/K/D/frame、关闭停止发布、切换后关节仍可控通过。

最终整机在上述测试后只同步了root.routeManager:mobileConfig里运输home的元数据，使其与实际已测试的Graph config一致。metadata_sync_validation.json证明除此1属性外，所有运行Graph/物理/状态/几何属性哈希不变；测试整机SHA为f33e62ed...，最终a6041358...，不要把此哈希差异误认成未验证的物理改动。build脚本已纳入这处同步，后续重建会同时更新。
最终ZIP CRC、4文件与SHA逐项通过，报告work/final_delivery_validation.json。所有验证在私有ROS域201～205，无/real控制发送；交付run.sh仍固定58。旧TF拓扑/默认实体变换不变，但q_default四项需更新，work/TF_default_pose_controller_angles.csv已另存。雷达提取资料独立，未借此启用点云或重挂雷达。

这次是模型侧控制器语义修复，不等于真机逐轴低速联调或几何标定。保留约86mm夹爪/左腕派生/头部标称/胸外参CAD/底盘参考物性等原边界。仍不承诺任意组合运动安全。
