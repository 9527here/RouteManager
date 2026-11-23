# 左腕按右腕标定镜像设置（2026-11-13）

**后续用户已删除所有深度和额外右眼，保留7主RGB；当前服务exec73667，以[seven-rgb-only-20261113.md](seven-rgb-only-20261113.md)为准。下文Depth和7580是此前状态，左腕RGB镜像仍保留。**

## 授权与结果

用户在了解右腕实测/左腕标称造成视角不同后，明确要求**“左腕按照右腕的来，对称结构”**。这授权左侧复用右侧数据作对称推定，不再为本轮要求索取左腕独立标定。已完成服务预览，未导出。

左右RGB统一640×480，K与全部OpenCV畸变系数逐项相同（右腕实测K/D）。左腕挂载以右腕局部矩阵镜像：列向量`pL=S*pR`，`RL=S*RR*C`，其中`S=diag(1,-1,1)`为CAD腕局部Y反射，`C=diag(-1,1,1)`恢复相机右手系。新旋转det=+1，没有把负缩放当相机旋转，也不只是对平移取反。

左腕局部位置[-0.0809273960,+0.0419964921,+0.0336744216]m。当前待机世界位姿相对镜像右腕误差约0.01599mm/0.00100°，来自原CAD微小不对称。两侧取景范围一致、指爪布局呈镜像；仍用相同K/D，未做逐像素图像翻转，不要求灰度/背景或像素完全相同。

## 数据来源与接口

源码`scripts/mirror_left_wrist_camera.py`。只修改现有CAM-06/RGB局部挂载、光学及原Sensor产品分辨率；其余10个Camera挂载保持，左右Depth仍640×360标称，胸口RGB实测K/D及保留的CAD外参不变。

左侧明确标记：optics.measured=false、derived=true，model=opencvPinhole_mirrored_reference，extrinsics.applied=true/derived_from_right=true；USD routeManager:calibrated=false、calibrationInherited=true、handEyeApplied=true，源类型为右腕镜像参考。**这不是左腕实测标定**。右侧原内参重投影RMS只保存在左侧source_right_reprojection_rms_px，不冒充左侧RMS。服务get_camera_specs添加calibration_inherited/calibration_source，中文面板显示“左腕RGB：右腕参数镜像参考640×480”。

bootstrap_clean_preview.py已在右腕手眼/胸口内参作者化之后加入镜像入口。Camera属性和变换都可随USD保存，不是打开模型后必须读外置JSON。完整模型的左Camera增加指向右Camera的calibrationSourceCamera元数据关系；未来导出**左单臂**时须检查/prune这条跨侧来源关系或改为源名称字符串，不要留下悬空关系。源K/D与局部矩阵必须保留。

## 验证与当前服务

`outputs/left_wrist_mirror_20261113/`保存before.json、application.json、static_check.json、左右RGB、final_state.json、camera_specs.json及motion/。

原生PhysX固定基座空载9.2秒/2208步240Hz，仅左腕第6轴±25°与夹爪0/0.35/0.7rad开合。138图像样本两指/两垫丢失0，最小机构10407像素、指垫83像素；实际渲染旋转跨度50.0000°，跟随误差≤0.1086mm/0.07237°。构图沿用右实测，所以两指贴近下沿、部分轮廓仍裁切，不称全指完整或全运动范围通过。

18765/exec7580继续运行，最终暂停在左腕RGB视角；Sensor常更0、原生view健康；保留用户RenderScale和腕筒石墨黑/腕相机支架银色。面板新增状态行后，格兰头窗口按相机窗口底部动态下移，避免遮挡。四个旧导出USD SHA未变，本轮未导出。
