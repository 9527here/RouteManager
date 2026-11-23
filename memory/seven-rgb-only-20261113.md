# 用户决定仅保留七路彩色相机（2026-11-13）

## 最新范围和解释

用户明确要求“深度相机也删掉，只保留彩色相机”，并问为何有八个。删除前实际机器人内11个Camera：7个主RGB、ZED X额外右眼RightRGB，以及胸口/双腕3个独立Depth。软件场景另有自建ReviewCamera和Kit内建Perspective/Front/Top/Right观察视角。八个彩色传感节点中的额外一个是ZED X右眼。

已真正移除额外右眼、3个Depth节点及深度AOV通道；也移除自建ReviewCamera，所有审阅/总览/格兰头/材质近景改用Kit内建`/OmniverseKit_Persp`。机器人模型/七路接口中**恰好7个Camera、7个RGB产品**：头前ZED X、头左/右/后ZED X One S、胸口Gemini335L、左右腕D435。头前节点简化为`head_front_zed_x_rgb_camera`。Perspective/Front/Top/Right为软件观察视角，不是机器人传感器，不纳入7路，也不随机器人导出。

## 源码与恢复

`scripts/seven_rgb_only.py`在初始化前将旧交付USD和Studio缓存分别Flatten到匿名内存副本，从副本删除Prim，再引用到当前Stage；**没有覆盖旧交付或源文件，也不是只隐藏旧深度节点**。副本层保存在executor._shell_rgb_source_layer/_shell_rgb_helper_layer以保持生命周期。原文件仍是旧版本，未来交付须用当前Stage扁平导出，不应只Save引用匿名层的根。

`bootstrap_clean_preview.py`已接该入口，先删节点/作者化命名、材质、K/D、手眼及镜像，再构造Sensor/Articulation。当前仅RGB annotator，双腕保留内部实例ID以便可见性检查，没有distance/depth annotator。没有增加新相机。

`mount_shell_cameras.py`的初次挂载同样只建7主RGB，面板已删左右深度按钮和旧深度提示。get_camera_specs返回7路、available_streams=['RGB']、depth_enabled=false；旧depth_prim/depth_calibrated保留null作接口兼容，旧Depth/RightRGB取图别名返回不存在。胸口/左镜像/右内参作者函数兼容没有Depth记录，不再回填深度配置。

## 缓存教训

Studio缓存的World/Studio祖先是over，子节点Camera有def但IsDefined=false。默认Usd.Stage.Traverse会跳过整棵树，导致第一轮清理漏掉ReviewCamera。已改用TraverseAll。当前预览曾在构造完Sensor/Articulation后补删这个匿名helper层节点：先注销旧Articulation并stop、删helper副本中的ReviewCamera、刷新后reset并最后重建Articulation/清除失效锁存；没有复用旧Tensor view。之后七路逐路取图和原生view均通过。未来新进程bootstrap已在初始化前正确删除，无需此补救步骤。

## 证据与当前服务

目录`outputs/seven_rgb_only_20261113/`：before.json、source_pruning.json、validation.json、camera_specs.json、images/七幅RGB、overview_rgb_only.png及service_rgb_only.log。

已验证机器人Camera=7、Depth=0、额外右眼=0、RGB产品=7，旧4个Depth/RightRGB接口无法取图。七路RGB实际输出有效，保留所有原RGB的K/D/局部安装矩阵：头部640×400；胸口和双腕640×480。胸口实测内参/保留CAD外参、右腕实测手眼、左腕镜像推定、石墨黑腕筒/银色腕相机支架均保留。

当前新6.2服务PID**1046843**，exec会话**73667**，18765，日志`outputs/seven_rgb_only_20261113/service_rgb_only.log`，应保持运行。旧7580/PID919371已停止。最终暂停整机总览，软件Perspective、视口基础1920×1080/当前RenderScale50%实际960×540；Sensor常更0、49DOF/58刚体/22原生mimic原生view健康。四个旧导出USD SHA未变，**没有导出新USD**。
