# 灰色机身与七路CAD相机挂载（2026-11-12）

## 用户要求与资料

用户取消机身红色涂装，要求机身统一灰色，并按结构安装位挂载相机。腕部明确为D435；其它配置来自`https://sv-agent.yuque.com/hzxtq9/oro1s3/fe4v6yuy535h6i4c`《相机安装需求文档》。该页命令行匿名请求跳登录，但本次IAB会话可读，无需用户另发资料。网页列7路：ZED X主视角；左/右/后各ZED X One S鱼眼；胸部Gemini335L；文档腕部Gemini305由用户当前D435说明覆盖。

## 当前服务与文件

Isaac6.2 GUI服务继续在18765运行，python_server8226开启。窗口内有“灰色机身与七路相机”面板，可切换7路彩色视角、左右腕深度视场和整机总览。模型以`/World/H012Preview`引用已验对称白腕版，编辑均在SessionLayer；保持白腕壳/腕相机、黑双指。**本次未导出USD/ZIP**，已有红灰交付文件不代表当前灰色会话。

证据与配置在`outputs/humanoid_cameras_20261112/`：`camera_config.json`、`mount_manifest.json`、`sensor_validation.json`、`occlusion_diagnostics.json`、`mount_follow_validation.json`、`ui_validation.json`、`http_camera_specs.json`、`images/`及服务截图。复现步骤：启动`run.sh`后，经`call_service.py`执行`bootstrap_gray.py`（引用模型、灰色材质、预览灯光）；导入现代相机扩展（`probe_camera_api.py`）；执行`mount_cameras.py`、`install_access.py`、`update_panel.py`。源码`scripts/mount_shell_cameras.py`。

## 安装与光学范围

CAD相机/前窗几何在TBFY、XBXJ、Y6、Z6。主ZED X左右镜头CAD间距约120mm；主视角采用左眼，右眼也作者化但未创建常开渲染产品。总计7个逻辑相机、11个Camera prim、10个预览CameraSensor渲染产品（7彩色主视角及胸部/双腕独立深度视场）。所有相机均挂在对应刚体下，随变换继承，不用每帧重设世界位姿。

初轮位置采用CAD可见镜头/前窗面中心，加0.5mm出窗裕量；**不等于真实入口瞳/光心标定**。随后用户已授权调整头部四路避障，当前位置见文末更新。头部/胸部初轮按文档Yaw/Pitch，腕部以工具前向为0、向指爪下俯15°。文档Pitch正值上仰，与标准右手Y轴正旋转的直觉不同，使用显式前向/上向向量构造USD的-Z前向矩阵，避免直接套Euler。

D435初轮彩色/深度标称视场分别69×42°、87×58°，参考RealSense官方产品页及2025-08 D400数据手册。左右腕RGB/深度光心均暂用CAD前窗中心；内部RGB-Depth外参尚未标定，不能宣称对齐。胸部按CAD中央RGB与左深度镜头分别设位置。头部环视按204×137°、对角218°使用`OmniLensDistortionFthetaAPI`单调三阶标称拟合，非逐台标定，也不是针孔套超180°视场。初轮预览640×400，腕部640×360；后续右腕RGB已根据用户确认改为640×480实测K/D，见文末。手眼外参仍未套用。

深度使用RTX理想几何AOV，不模拟原厂双目匹配、Min-Z、无效点或噪声。尤其D435官方最大分辨率Min-Z约28cm，不能以本次近距离理想深度证明实机可用。

## 初轮验证与实际遮挡（后续已修正头部安装位）

- 10个预览产品均取得有效RGB；4个支持深度的逻辑相机得到数值深度。左右D435闭合态两指分别约8655～8745像素，指垫153～193像素。未将该检查写成新的动态机械臂/全开合验收。
- 4228项原几何/物理属性散列保持。暂停状态下对TBFY/XBXJ/Y6/Z6作临时连杆平移扰动后立即恢复，11相机层级跟随误差约1e-16m，恢复差0；默认世界矩阵差约6.2e-8。此是层级检查，不是动态物理验收。
- 头部视场**未通过无遮挡验收**：前主视角近25cm内自身几何约40.0%；左右鱼眼分别约63.2%/63.5%；后环视约34.7%。后相机中心射线约11.9mm即命中底座立柱网格；左右/前视有头壳/镜头周边遮挡。保留实际CAD相机位和遮挡图，未为了画面好看隐藏整块头壳或把后相机挪到柱后。需要后续按用户决定调整开窗/安装位置。
- UI10个按钮在app更新事件调用实际Widget回调检查通过，最终回整机总览；抓图HTTP别名`left_hand_camera`及`get_camera_specs`返回成功，抓图不启动World。`install_service_access`只对当前实例绑定相机方法，未改RobotManager源码。

## API坑与运行边界

现代接口`RtxCamera`+`CameraSensor`；`get_data`返回`(Warp数组, info)`，需`.numpy()`。CameraSensor构造会将相机矩阵拆成translate/orient/scale，不可把第一个XformOp当Matrix；切视角恢复挂载时清空相机op顺序并写Matrix，不能给translate属性喂GfMatrix4d。物理连杆不受影响。

在旧预览Kit进程内分析相机稀疏连通件时服务崩溃，根因未确定。新会话仅复制几何数组，连通分析放独立CPU进程，挂载/成像完成。原会话未保存的配色丢失后按脚本重建，不修改原资产。不得把这次外观/传感器预览当作机器人控制/ROS/移动底盘或真机标定已验收。

## 用户授权头部避障与确认右腕内参（同日后续，当前状态）

用户要求头部四路调整位置/角度避开外壳、立柱，腕部保持双指可见，服务中预览，先不导出。通过实际RTX图像、实例ID及距离AOV筛选候选，保留所有头部内参、视场和裁剪面，不隐藏壳体或柱子。当前世界坐标（米，以CAD初始整机为参考）：

| 相机 | x,y,z | Yaw / Pitch |
|---|---|---|
| CAM-01 左眼主视角 | 0.28018491, 0.07043352, 0.99998099 | 0° / -8° |
| CAM-02 左环视 | 0.18427987, 0.16964595, 1.020 | +75° / -8° |
| CAM-03 右环视 | 0.18427987, -0.14874005, 1.020 | -75° / -8° |
| CAM-04 后环视 | -0.185, 0.0105, 1.220 | 180° / -8° |

主视角双眼同步平移，保留CAD120mm基线。四路仍为原头部连杆子相机；这里只改虚拟相机外参，CAD壳体/实际支架没有改建。后相机建议位到柱顶后上方，侧相机明显外移，**实际需要配套支架**；此为当前待机姿态的安装位预览，尚未验证完整转头扫掠/实体支架碰撞。

当前帧像素级头壳及近距离立柱遮挡均为0；左/右画面保留对应手臂，后向画面保留周边环境。验证不是靠缩小视场或增大近裁剪面：头部所有光学/裁剪属性前后一致；腕部世界安装矩阵也保持完全相同。候选、前后图和清单在`outputs/humanoid_cameras_20261112/head_adjustment/`，包含`optimize_head.py`、`head_adjustment.json`、`adjusted_mount_manifest.json`、`head_before_after.jpg`及`attempt1/`失败候选证据。

用户进一步**明确确认**`/home/jy/下载/瑞尔曼侧装1.23毫米误差.json`对应这台**右腕D435，图像640×480**。因此已仅为CAM-07/RGB应用其真实采集标定K与5项OpenCV畸变：fx607.5989783、fy607.6571937、cx317.9192316、cy247.7580413；D=[0.0484872069,0.6111390876,0.0027035561,-0.0052292860,-2.1723900224]。未套用手眼X，也未复制给左腕；其它RGB及所有深度内参仍为标称近似。

函数`apply_confirmed_right_intrinsics`在既有RGB渲染产品写`UsdRender.Product.resolution=(640,480)`并同步当前6.2 CameraSensor的`_resolution=(480,640)`；原RGB相机外参不变，深度产品仍640×360。相机API设置`OmniLensDistortionOpenCvPinholeAPI`的fx/fy/cx/cy/k1/k2/p1/p2/k3，未换用鱼眼。有效输出实际为480×640 RGB，右腕双指约15080/14952像素、两片指垫301/260像素；左腕仍8655/8745、指垫153/193。仅覆盖当前闭合态视觉复查，不冒充新动力学开合验收。

`get_camera_specs`现对右腕RGB返回`rgb_calibrated=true`、640×480及实测K/D，其余RGB为false，深度各路`depth_calibrated=false`。HTTP右腕JPEG实测640×480。服务面板标明“右腕RGB实测，其他标称”，提供“查看头部相机安装位”；11个实际Widget按钮在app更新事件中检查通过。最终保持暂停、整机总览，**未导出USD或ZIP**。

恢复当前预览：按前文重建灰色/7路基线，执行`head_adjustment/optimize_head.py`（python_server支持顶层await，不能用普通py_compile检查）、经`/python`执行`head_adjustment/apply_right_calibration.py`，再执行`head_adjustment/finalize_preview.py`；JSON中的640×480设备确认不能再次当作未知重问用户。相机内参确认不等于TCP/法兰/手眼外参已完成核对。

## 动态检查与渲染减负（同日后续，最新结果）

用户要求在服务真实执行头部、双臂、夹爪检查，仍不导出，随后反馈“相机都在渲染，十分的卡”。当前必须默认按需预览，不能再十路常开。

- 注册当前模型Articulation，沿用原质量/惯量/驱动，PhysX CPU、9.81m/s²、240Hz、固定基座空载。底盘8DOF未下发位置目标。真实写位置目标并读取原生反馈，不是Xform动画或旧轨迹回放。
- 头壳/立柱三角面预检选择偏航关节+30°/-21°、下俯+10°/上仰-1°，所选路径最小预检净空约3.25mm；未改原关节限位。双臂六轴镜像约10°往返，夹爪0→0.35→0.7→0，最后头臂/夹爪联合动作并回待机。不能写成头部全范围验收。
- 检查分两段：20.2333秒/4856步覆盖头部及双臂1～3轴，第四轴开始时为渲染重配置中断；重建后从待机续测4～6轴、开合、联合动作17.95秒/4308步。总计38.1833秒/9164物理步，并非无中断轨迹。末段臂待机误差约0.0584°，动态最大跟踪误差约0.321°；头部最大跟踪误差约0.018°，反馈均有限值。
- **动态仍有遮挡**：左环视CAM-02、右环视CAM-03转头边缘最差约4.066%/14.085%，中心未挡；头前、后环视、胸部在本轮采样中未检出安装遮挡。静态通过不能代替动态验收。
- 左右腕RGB各1145采样时刻均见两指/两片指垫，丢失帧0。左最小指像素7331、垫111；右12586、垫197。右腕仍640×480实测K/D，其余标称；只覆盖本轮采样，不保证任意轨迹或实机Min-Z。
- 首段七路30Hz；续段双腕30Hz，其余只停稳关键帧（头/胸各13帧，总计620帧/路）。深度产品只在首段检查。续段渲染CameraParams与同刻反馈最大位置差约4.28mm，若用于训练需另处理时序对齐，不能把QA录像直接当同步数据。

证据`outputs/humanoid_cameras_20261112/dynamic_check/`：`combined_result.json`、两段`native_motion.npz`/`frame_checks.json`、`head_preflight.json`、`dynamic_visibility_result.jpg`、`camera_motion_check.mp4`；第二段在`continuation/`。代码`scripts/check_shell_camera_motion.py`仅主线程步进，GUI停止只排队。当前服务暂停待机，面板标明动态左右环视仍挡，**未导出USD/ZIP**。

### 卡顿与停用产品缓存

初始10产品+视口常开，GPU近满载、显存约11GB。关停后读旧CameraSensor GPU输出导致Warp CUDA700；保存第一段CPU数据再重建服务，不能继续使用坏CUDA上下文。不要对停用产品的旧`get_data()`结果`.numpy()`，非空也可能是已释放指针。

`mount(...,start_rendering=False)`现默认产品停止更新；`install_preview_budget`暂停预览显式30FPS节流/960×540，传感器分辨率及内参不改。开合检查只双腕持续，其余停稳关键帧短暂开启，结束后10个产品全停。单点观察显存约4.9～5.2GB、GPU约11～19%，不是长期基准。

`capture_sensor_cpu`先启用产品并复位`_data_ready`、等待新帧，再以annotator `get_data(device='cpu')`复制自有CPU数组，之后停用。**暂停时间轴仅World.render不一定推进SyntheticData图**，CPU get_data内部仍可能读旧CUDA指针并报错误1；因此暂停时先做两次Replicator零时间步捕获，再至少三次app更新确认新帧。连续双腕在共同World.render后可读CPU副本，但不能读停用产品缓存。HTTP按需右腕640×480JPEG已验证恢复，取图后产品仍停用、物理仍暂停。
