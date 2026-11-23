# 用户本地官方包比对、真正指示灯孔与装配钟向校正（2026-11-13）

## 官方包比对

用户新指定`/home/jy/下载/changingtek-master/`，比对对象为其中`crt_ctag2f120_gripper_visualization`。其15个STL、原始URDF、两份Xacro和CSV与当前几何来源资产库逐个SHA256完全相同，19/19一致。报告`outputs/ctag_orientation_audit_20261113/downloaded_master_comparison.json`。所以基础本体/手指几何确为同一官方包；当前USD仍有本地装配、命名、驱动/限位、默认姿态、原生Mimic、相机和格兰头补件适配，不能说整份USD是厂家原件。

## 用户澄清的孔

用户明确回答目标是**“出线格兰头正对面的孔”**。它不是上轮检查的靠法兰Ø9.2/Ø4.3阶梯沉孔；之前针对该沉孔的判断不适用于用户这个孔。

完整厂商CAD在格兰头相对的壳体B面有Ø3.1mm小孔，后方组件明确名为“外接指示灯电路板”。CAD孔轴沿Z、中心X=0/Y=46.1，孔面位于Z约-37.5；板包络Y34.96~50.24/Z-32.0~-31.58，直接对应。该孔为**状态指示灯的透光/安装位置**。现简化几何没有完整灯珠/透光件或发光控制，故画面呈小孔。没有据操作手册核定颜色/报警码，不猜红绿含义。

原ROS STL沿轴向射线核对，灯孔位于夹爪局部**+Y侧，Z约54~57mm**。完整STEP的灯孔在CAD-Z，格兰头在CAD+Z，因而旧ROS与新CAD正确映射应为：CAD X→ROS X、CAD Y→ROS Z、CAD Z→ROS -Y。参见`confirmed_indicator_hole.json`、`opposite_face_scan.json`、`indicator_and_holes.json`。

## 发现并修正先前钟向错误

上轮补件时把“格兰头向CAD+Z”直接映射成ROS+Y以实现世界下出线，没有把原ROS已有灯孔面对应起来，导致拼接的格兰头与原灯孔落在同一面。用户本轮澄清后发现此问题，不能继续声称之前完整装配方向已核对无误。

已在**服务预览**校正：

1. CAD到ROS改为`[[1,0,0],[0,0,-1],[0,1,0]]`（det=+1，毫米→米和法兰基准Z+5.4mm保留，不镜像零件）。格兰头为ROS-Y、灯孔为ROS+Y。
2. 两条`left/right_arm_to_gripper_joint`的固定安装角各补偿绕夹爪局部Z旋转180°，同步按所有关节框架重新烘焙默认FK。这样本体灯孔面朝世界上方、与腕相机同侧，出线侧继续朝下、背离相机。新增格兰头/短线的世界位置与之前基本保持。
3. 基础15个STL没有改顶点；腕部和机械臂默认关节角不变，49DOF/58links、22 native mimic保持。固定安装变换确有改变，不再说所有物理关节框架未改。工具坐标系相对转角须以后随新USD交付；旧数据未迁移。
4. 根自定义标记`routeManager:indicatorClockingCorrected=true`用于防止重复补偿。`scripts/add_ctag_glands.py`新增`correct_factory_clocking`，`author_geometry`要求先校正；`placement.json/gland_geometry.npz`已更新，旧数据留在`before_indicator_clocking_correction/`。

## 当前服务、复验与交付范围

最终用更新后的`bootstrap_clean_preview.py`在**新6.2服务进程、物理和Sensor初始化前**完成钟向校正与补件。当前启动exec会话**87262**应保持运行，日志`outputs/ctag_gland_preview_20261113/service_indicator_corrected.log`。此前52552会话已结束。仍是18765服务，Sensor产品0持续更新，暂停在**右夹爪状态灯孔近景**。中文面板增加“查看出线口对面的状态灯孔”按钮。

最终通过结果读`indicator_final_verified_motion/summary.json`：20.4秒/4896步，240Hz正常重力/固定基座空载，腕6±30°、腕5±8°及夹爪闭合/半开/全开；左右各153图像样本，双指/双垫丢失0。左最小指7332、垫110像素，右12612、垫193。渲染相机跟随误差≤约0.204mm/0.047°。该目录为当前新进程真结果，不用旧的`indicator_corrected_motion/`热修改结果（该次显示缓存/视口状态未可靠同步）。

`indicator_corrected_clearance.json`每侧234样本，加入翻转后的本体与相机/其它外壳检查，新增格兰头/线段最小净空仍约24.889mm。`indicator_corrected_outlet_down.png`实际确认下出线；`indicator_hole_verified.png`实际确认上侧灯孔、格兰头在另一面。`indicator_corrected_final_state.json`为最新方向/健康/旧文件SHA状态。

用户仍要求先在服务看：**四个旧导出USD和ZIP未更新**。其几何/装配尚无本轮正确钟向及补件，不能当作新预览版本。后续用户要求导出时须使用当前会话/新钟向标记，不沿用旧成品。

## 缓存/视口注意

热修改已有Mesh点和固定关节后，USD树可显示新值，而旧渲染缓存/视口操作状态不可靠；曾出现格兰头画在上方的失败截图`indicator_hole_corrected_preview.png`，不是最终结果。重新建进程并在初始化前完成几何/装配修正后正确。

活动腕相机的local矩阵曾在视口切换/导航后偏离批准外参，具体触发未完全定位。最终先切外部ReviewCamera、等待视口更新，再恢复11个Camera的批准本地矩阵；最后核对出线/相机径向点积<-0.999。不要在离开活动腕相机之前就写审阅相机/恢复挂载，避免视口控制状态串扰。当前留外部审阅相机查看小孔，腕相机内参和批准外参均保留。
