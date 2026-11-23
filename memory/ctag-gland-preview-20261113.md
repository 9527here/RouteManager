# CTAG完整CAD格兰头与下出线服务预览（2026-11-13）

> 后续重要修正：用户指认格兰头对面的状态灯孔后，发现本文最初CAD→ROS的正反映射未对应旧STL灯孔面。现已改CAD Z→ROS-Y，并对夹爪固定安装补偿180°，仍下出线、灯孔朝上且与相机同侧。当前服务会话87262、日志service_indicator_corrected.log，最终复验用indicator_final_verified_motion；本文原映射/旧153帧数据仅历史，见[最新核对](ctag-master-indicator-hole-20261113.md)。

## 用户授权与当前状态

用户要求按厂家完整CAD补齐左右夹爪格兰头和出线，重新核对方向，保持出线口背离腕相机、相机看两指，**先在服务看，不导出**。用户同时明确：**真机线缆朝下**。因此默认下出线是实际安装参考，不按厂家CAD的初始Z向上摆放强行翻转机器人。

当前18765 GUI已完成预览，暂停在**右夹爪出线近景**。窗口“夹爪格兰头与下出线”提供右/左出线近景、双臂整体按钮，左侧相机面板仍能切左右腕相机。主机灰、腕/相机白、双指黑保持；格兰头浅灰，短线深灰材质为预览初配。0个Sensor产品持续更新，仅当前视口30FPS预算。新服务日志`outputs/ctag_gland_preview_20261113/service_rebuilt.log`，启动exec会话52552应保持运行。

**之前导出的4个USD和ZIP未更新**（4个USD SHA256逐项复核未变）；这些旧文件仍无格兰头。当前仅SessionLayer外观补件，不新增刚体/关节/碰撞/质量，不做柔性线束动力学。源码`scripts/add_ctag_glands.py`，证据`outputs/ctag_gland_preview_20261113/`。

## CAD提取与坐标依据

完整厂家STEP仍是`outputs/ctag_orientation_audit_20261113/CTAG2F120_manufacturer_model.step`，SHA256 `1442e4cae213e6062da5c80e88e4a2adf9f5a8f860d97b086ed08d8bcb18433c`。

FreeCAD独立headless仅提取明确的两个实体，避免使用之前无效/重复的全装配STL：

- `Part__Feature012`：M10格兰头主体，6344顶点/12684三角，体积约2298.7mm³。
- `Part__Feature013`：短出线，1446顶点/2888三角，体积约535.4mm³。

原CAD轴向是Y，格兰头向Z+。将CAD X→夹爪-X、CAD Y→夹爪Z、CAD Z→夹爪Y，以正旋转矩阵`[[-1,0,0],[0,0,1],[0,1,0]]`转换（det=+1，无镜像/缩放螺纹）；CAD连接法兰最靠后的外径75mm平面Y=-5.4mm对齐原STL的安装底面Z=0，故平移夹爪Z+5.4mm。该平面由FreeCAD实读face41包络/法向，见`flange_datum.json`，非估计尺寸。

几何以毫米→米一次转换后直接作者化在各自`left/right_gripper_link/electrical_outlet`下：`m10_cable_gland`及`short_cable`。挂载在已有刚体内自动随腕，不每帧读JSON或写世界坐标。仅格兰头螺纹设计埋入本体的一段为装配接触；新增可视外形与其它机构单独做完整三角网格净空。

默认姿态左右出线世界方向与-Z点积均>0.999999，出线轴与相机径向方向点积<-0.999999，确认**朝下且背离上方相机**。指爪固定安装和相机相对位姿/实测K/D保留，没有再旋转腕轴去改变相机与夹爪相对方向。

## 已完成验证

- `clearance_three_openings.json`：每侧234个FK角度样本，包含腕6±30°、腕5±8°及夹爪0/0.35/0.7rad三种开口。新增格兰头/短线与非装配接触机构最小三角网格净空左24.8888mm、右24.8891mm。
- `motion_check_final/summary.json`：新6.2服务真实PhysX 240Hz、正常重力/固定基座空载，20.4秒/4896步；双腕6±30°、5±8°及各侧夹爪闭合/半开/全开，原生Mimic接管22跟随轴，无软件重复下发。
- 15Hz图像检查，**左右各153帧，两指与两垫丢失均0**。左最少指7333像素、垫110；右12613、垫193。两侧腕相机中新增出线外形像素均0，未侵入本次双指画面；这不等于任意姿态/长线束无影响。
- 真实渲染相机旋转跨度左右约60°；最大native挂载到渲染位姿差约0.142/0.109mm，旋转0.059/0.052°。
- `right_gland_preview.png`、`left_gland_preview.png`已实际检查，四个新增外形在近景均可见。`left/right_wrist_initial.png`为补件后恢复待机的HTTP按需实图。
- `final_state.json`：49DOF/58links/22native followers、物理view健康、暂停、Sensor产品0，旧4个USD未改。

结论只涵盖CAD短出线外形及指定转腕/开口范围。下出线本身不作为安装错误；真机整条线束余量、弯曲半径和拉扯/固定点尚未模拟，不能以此断言完整线束实机验收通过。

## 预览重建与显示故障证据

旧长期热修改会话中，新增Mesh在USD树存在但Hydra画面不显示；直接尝试局部匿名flatten/resync还导致旧材质/姿态显示不一致，具体渲染缓存机制未完全定位。不要用`resync_preview.py`或早期热加载截图当作成功证据。不能因为树有节点就声称可见。

已结束旧PID3797971并按原6.2 GUI命令重建服务。在全新会话中：引用已验`outputs/humanoid_folded_20261113/export/humanoid_folded.usd`到`/World/H012Preview` → **在初始化所有物理view与Sensor前**调用`author_geometry` → 包装文件内既有11个Camera/10个Sensor并保持停更 → `world.reset`（无旧Articulation）→ 新建Articulation → 恢复面板/按需捕获。实际4个补件随后可见。

恢复入口`bootstrap_clean_preview.py`只可在空服务执行一次；构建输入`runtime_restore.json`和`preview_helpers_cache.usda`为内部预览恢复缓存，后者仅灯光/地面/审阅相机，不是新机器人交付。仍保留源USD内默认姿态和相机参数，构建输入不是用户运行模型必须携带的JSON。

审阅相机经过多轮视口操作后，不宜继续在混合xformOp上用TransformPrimCommand叠变换。近景切换直接清op顺序、写`Gf.SetLookAt(...).GetInverse()*parent_inverse`，同步camera-local COI；实际眼位已核对，避免近景偏离。

新产品的CameraParams第一次可给全零占位矩阵；`check_wrist_camera_follow.py`现跳过非16项/非有限/奇异矩阵，等待有效新帧。首个失败0.066秒尝试保留在`motion_check/`；使用`motion_check_final/`的完整通过结果，不要读错文件。
