# Memory Index

- [H012 真机升降与腰部俯仰 R5](h012-lift-limits-fix-20261113.md#r5-真机行程与正方向) — 用户确认升降向上 0–650 mm、腰部前俯 0–90°；已核对 Inspector 和 PhysX、ROS 指令反馈及越限。

- [GGD D1、D2 实拍外观模型](ggd-d1-d2-photo-models-20261203.md) — 两份独立 USDZ，分别含 56、58 件面板元件。四扇门均用 D3 原始喷粉贴图和米制平铺比例，柜壳沿用 D3 原漆。

- [D1、D2 交互柜和 D2 铭牌核对](ggd-d1-d2-photo-models-20261203.md#d1d2-交互版与-d2-铭牌逐牌核对) — 每柜 39 个可动关节和 1 个固定关节，D3 参考供电、按钮、漏保和急停联动已在 Isaac Sim 6.2 验收。D2 的 56 块功能铭牌逐项与原 DXF、排字及渲染一致。

- [D1、D2、D3 两联与三联断路器](ggd-d1-d2-photo-models-20261203.md#2026-12-04-三柜普通断路器) — 18 只普通断路器按实拍重建，三只总输入漏保沿用原件。D3 五种供电工况、六只横柄的分合与拾取均已通过原生验收。

- [礼嘉升降、相机调度与真机 TF 对齐](lijia-control-render-trial-20261203.md) — 正式 18804 使用 GPU2 单卡独立渲染与 `base_link` 根 TF，动态 TF 为 Reliable、Volatile。关节、右腕与 TF 同戳通过，地图底盘姿态由 HTTP 真值接口提供。六次升降回零 J5 摆幅最大 0.009°。

- [机器人网页关节预览](asset-library-robot-joints-20261203.md) — 中文大视图支持拖动、姿态播放与碰撞叠加。夹爪每侧只保留一个开合控件，按 USD mimic 和闭环联动，H012 双侧约 120 mm 行程已验证。网页自碰撞会在接触前停止并允许退离，H012 右臂 J3 与躯干已实测。

- [资产库局域网入口](asset-library-lan-20261202.md) — 本机服务已启用，18790 同时提供回环操作与 10.20.1.0/24、10.20.2.0/24 只读浏览，正式入口 10.20.1.51:18790。

- [资产网站技术参数页](asset-library-technical-details-20261202.md) — 本机只读 USD 与同版本官方规格，含关节限位、驱动、质量、碰撞、Profile 和依赖。验证 H012、D3、阀门和 NVIDIA 输送机，15 项测试通过。

- [资产网站的官方目录和本机漏项](asset-library-sources-20261202.md) — 2,902 项 NVIDIA 官方固定版本目录和同版本图片，27 项已在本机。网站共 4,404 项，补齐 72 Genie 背景与场景、37 工厂模块和 12 SimPeople 人物等，按需下载熔断器已实测。

- [工业资产库扩充与部署实测](asset-library-industrial-20261202.md) — NVIDIA 固定版本 20 项全部有真实 PNG 和 GLB，网站共 1,405 项。CPU 生成预览中位 2.07 秒，网站搜索 8 并发本机 p95 15.11 ms。记录依赖、缓存和显卡分工。

- [服务器只保留 D3 1201 的 18804 工位](lijia-d3-single-gpu-20261202.md) — 服务器 2 号 A6000、域 181、TCP 18805、网页 18806；七路原比例 1080p，ROS 同戳实收。左右臂与夹爪开放独立控制，隔离动作及正式订阅已验。

- [评测工作台 720p 右腕图](wrist-preview-720p-20261202.md) — 按钮初态、D3 初态和终态原生 1280×720；临时切换双列图集与读回，按钮和封存 D3 各实测一回合通过。

- [中文资产库网站与 Isaac 导入](asset-library-web-20261201.md) — 搜索与导入对象同步、目录先加载真实缩略图、阻挡部件双色高亮已上线。网页已下架截图中的 3 件 Oxford 机构与 5 件 USD001 外观件。后续将截图中的 15 套 L3 机构和同源 GLB 移到桌面回收站，30 个旧条目均已下架。D3 修订合并，缩略图采用亮灰棚拍；记录全局 OOM 与限额单任务修复。 SimReady 风格三栏、1,385 项现有资产、中文组合检索、真实网页 3D、原生主线程引用导入；11 项回归和阀门实际导入通过，模型原件不改。

- [SimReady Central 资产库架构调查](simready-central-architecture-20261201.md) — 已核实 RTX PRO 6000、SigLIP2/Triton 检索、浏览器 USD/WASM、离线 RTX 媒体和固定版本包登记；记录适合 L0–L3 与中文搜索插件的分阶段方案，尚未实施。

- [礼嘉 D3 的底盘运动与驻车性能](d3-base-motion-20261201.md) — 同卡实走，关网页、无相机时标准版 0.29 倍实时、快速版 1.31 倍；仅双雷达和 TF 约 1.02 倍。驻车命令去重保留看门狗，已上线快速版。

- [D3 服务器快速工位与接触复验](d3-fast-station-20261201.md) — GPU1 与 NUMA0，HTTP 18808、DDS 182；同机运动实收约 9.1 组/秒，原动力柜 Btn05 两次真实接触通过，D3 026 联动在三个步频下均待修。

- [服务器 D3 运动时的显示帧率](d3-motion-display-fps-20261130.md) — 同卡独立副本连续关节运动，仅观看原生新帧约12FPS，双路RGB-D和观看时约2.4FPS，网页约1.2FPS；仿真仅0.10–0.12倍实时。

- [D3 双路取图的实际调用瓶颈](d3-camera-runtime-cause-20261130.md) — 原生 GPU 帧计时、Kit 多次刷新、240 Hz 物理、TF 和百兆传输的独立证据。直接减少刷新曾读到旧视角，4 线程对照没有明显收益。

- [礼嘉 D3 11 月 30 日版的 ROS 按需观测](lijia-raw-h012-20261127.md#新版-d3-操作柜的按需观测) — 独立域 181，真实柜体、头部与右腕同戳收图、26 关节反馈、退订停绘和柜前旁观视口。

- [礼嘉头部前视与右腕的持续和关键帧评测](lijia-raw-h012-20261127.md#头部前视与右腕的四轮正式评测) — 同机共享内存、按源时间戳拼成四张图，开关网页的动作耗时、机载首帧等待和退出后真正停渲的验证。

- [礼嘉 Mesh 零机载相机时的运动卡顿与旁观视口](lijia-raw-h012-20261127.md#关闭机载相机后的运动与旁观视口) — 真实双按的 PhysX、USD 回写、视口与浏览器分项，以及提前判断静止画面并复用纹理的服务器验证。

- [礼嘉按需工位实收帧率与首帧等待](lijia-raw-h012-20261127.md#按需工位实收帧率与首帧等待) — 驻车状态下共享内存单腕和七路观测，在打开与关闭网页时的实收频率，以及重新订阅后取第一组的耗时。

- [礼嘉 Mesh 按需相机与三工位入口](lijia-raw-h012-20261127.md#礼嘉-mesh-按订阅渲染) — 独立域 180，ROS 图像订阅、相机内参和网页视口各自的唤醒条件，附同机与跨机 Agent 选路、双按及退订验收。

- [礼嘉 Mesh 的服务器共享内存收图](lijia-raw-h012-20261127.md#2026-11-30-agent-同机共享内存与百兆-tcp) — 11 个图像 writer 的实际传输类型、双按吞吐和网页帧率、正式收图端与工位恢复。

- [礼嘉可编辑工厂帧率与五路 RGB-D 吞吐](lijia-raw-h012-20261127.md#2026-11-30-礼嘉可编辑工厂与五路吞吐) — 同卡双按的网页、局域网同帧观测、渲染等待及五个虚拟针孔视点的 GPU 独立测试，附首轮回弹超时证据。

- [礼嘉高斯背景显隐及服务器恢复](lijia-raw-h012-20261127.md#2026-11-30-高斯背景显隐与独立渲染验证) — 七相机固定姿态和真实双按的渲染计时、独立鱼眼渲染的误差，以及用时钟、新帧和 ROS 同帧观测核对服务恢复。

- [礼嘉原始 3DGS、双柜与统一接口](lijia-raw-h012-20261127.md) — 实景工位、D3 根原点、度量深度、收包双按和 A6000 单实例七路渲染实测，可编辑工厂独立接口、双按帧率、七路同帧验收、异步发布的服务器进程配置与网口 PHY 对端百兆诊断，以及三路 RGB-D 图集与集中读回对照。

- [工厂布局、双柜和场景切换](factory-asset-layouts-20261126.md) — 11 个现场布局入口和 2 个独立设计，原始扫描单独对照，默认进入独立可编辑资产场景。

- [历史工位的嘉利合柜列与飞华管廊](factory-scan-aisle-20261126.md) — 两排 14 台柜、横向入口、内外部资产来源、H012 机载视角和新版栅格。

- [H012 R4 右腕读取 D3 柜铭牌](d3-wrist-nameplate-distance-20261126.md) — 驻车后由右臂携原机位从 40 cm 连续正拍，86.4 和 120 mm 开口分别到 27.60 和 25.99 cm，双视角同步录像已验。另有八档独立正拍与下方斜拍对照。
- [D3 设计图与实拍版铭牌外形](d3-wrist-nameplate-distance-20261126.md#设计图与实拍版铭牌外形) — PDF 中 53 个矩形铭牌按比例约 30 × 10 mm，实拍第 20 版 USD 采用 50 × 15 mm。

- [H012 现场演示、标牌和官方滚筒线](factory-gui-conveyor-20261126.md) — 独立 GUI 外部指令和连续 IK、真实视口帧率、双面正字、A08/A05 锚点与八脚接地校验。

- [H012 统一 ROS/HTTP 接口与外部按压](unified-sim-btn05-20261126.md) — 固定种子 42、外部右臂指令、Btn05 两次按压与保持式灯态、七路有时间戳图像、双雷达和双实例隔离。

- [原动力柜工厂导航与前后状态](factory-power-nav-20261126.md) — 36 × 24 m 场景、H012 R4 四舵轮、5 cm ROS 栅格、Btn05 接触、按钮自身按一次亮再按灭，以及手动前后状态面板。

- [H012 终端启动和原生 Play 闪退修复](h012-native-play-ros-abi-20261118.md#11-25-终端-isaacsim-启动) — 终端函数前置 Isaac 自带的 ROS 消息库，R4 在正式域 58 完整窗口三轮播放及实际双腕反馈通过。交付包精简至 24 个文件。

- [H012 胸部与右腕的默认取图](h012-gemini305g-wrist-20261125.md#胸部与右腕的默认取图) — 直接播放整机出胸部和右腕 RGB/深度，独立单右臂出右腕；显式相机列表按所选角色发布。

- [H012 R4 原生对齐深度](h012-gemini305g-wrist-20261125.md#r4-原生对齐深度) — 整机四路、独立右腕一路，外部 ROS 2 已验同帧 RGB 和两档光轴距离。

- [H012 R4 七路相机安装角](h012-gemini305g-wrist-20261125.md#r4-七路相机安装角) — 头部俯视 10°，左右环视 ±90°，胸部支架 −5° 保留手眼，双腕 −15°。已核对七路实际 ROS2 图像、TF、关节与夹爪。

- [H012 R3 法兰与 J6 物性](h012-gemini305g-wrist-20261125.md#r3-法兰与-j6-物性) — 整机双腕和独立右臂使用 428.11 g 模型，CT119 单件 121.37 g。PhysX 质量、质心、惯量、ROS2 和原生滑块均已复验。

- [H012 的 FreeCAD 测量工程](h012-gemini305g-wrist-20261125.md#freecad-测量工程) — CT119 法兰材料已确认为 6061，按 2.70 g/cm³ 计算单件为 121.37 g，已保存右腕坐标下的质心和质心惯量。R2 两件支架支持直径试改和发布基准回读。

- [按 11 月 16 日基准核算 J6 换件差量](h012-gemini305g-wrist-20261125.md#以-11-月-16-日文件按换件差量更新) — 可用旧拆件合重作差，也可用全部保留件合重加 162.4 g。截图中公开 URDF 的末连杆为 144.34 g，三代手册 6F 栏另列 248 g，旧定制整组约 401.798 g。

- [H012 R2 支架及 J6 取数](h012-gemini305g-wrist-20261125.md#r2-图纸修订) — 整机左右腕、独立单臂均已按二维图更新 RMV01016 的 Ø3.40 mm 通孔与 21.0 g、RMV01017 的 Ø3.97 mm 凸台与 25.4 g。已复验网格截面、PhysX 质量与支架接触、原生滑块和解压后 ROS 运行。

- [305g 腕部 J6 分件图与相机取景角](h012-gemini305g-wrist-20261125.md#j6-连杆的范围与腕部取景角度) — 当前 USD 的第六连杆包含原腕部和客户七件，夹爪单独计重。640 × 480 彩色相机正对 50 cm 处平面时，标称覆盖约 87 × 67 cm。

- [305g 两件支架的几何质心](h012-gemini305g-wrist-20261125.md#step-支架质心) — 已核算原始 STEP 和右腕法兰坐标下的体积中心，单件按均匀材质使用。换装后 J6 总成的质量属性仍待确认。

- [305g 腕部支架料号对照与厂家回复](h012-gemini305g-wrist-20261125.md#腕部支架料号对照) — 两件均以新版二维图登记。上支架 RMV01016 对应 STEP 旧号 RMV01011，外侧下固定支架 RMV01017 对应 STEP 旧号 RMV01010。
- [305g 支架二维标注与 STEP 几何](h012-gemini305g-wrist-20261125.md#图纸标注与-step-几何) — 两件共核对 8 个正投影视图。上支架折弯面两孔的图纸标注为 Ø3.4，模型为 Ø3.50。下支架凸台模型为 Ø4.00，图纸允许 Ø3.95–3.99 mm。

- [H012 双腕改用 Gemini 305g](h012-gemini305g-wrist-20261125.md) — 客户七件 STEP 装配、双腕 CAD 光心、12 碰撞体和 ROS 成像/TF 已实测。L2 当前版本指向 305g 整机与独立单右臂，新腕逐台手眼和 J6 新总成物性仍待实测。

- [SimReady 电控面板、示波器和柜体](simready-controls-20261124.md) — 官方面板三枚按钮行程约 0.436 mm，Isaac Sim 6.2 临时驱动实测三枚各移动 0.3998 mm。示波器 A 的 21 枚按钮和 6 枚旋钮已核对 USD 声明。中文搜索插件已验拼音选词、语义检索和智元机器人跨库导入。

- [H012 整机与 D3 储能旋钮](d3-knob-20261122.md) — 封存 026 工位的参考、静止和外部 ROS ACT 在域 186 同种子验收。ACT 264 条动作与同戳观测一致，真实达到 86°、018 亮，独立 PhysX 复跑三组一致。此前 100/100 条轨迹及 200 路视频已复核。

- [Isaac Sim 6.2 工厂阀门烟雾扩展](isaacsim62-smoke-assets-20261120.md) — 当前入口为仿真工具→工厂阀门烟雾，exts/routemanager.valve_smoke自动加载/重启/真实分合闸/弥漫渐消均验；旧终端脚本移除，9个过时脚本备份清理、390离线回归完成1跳过；非CFD标定。

- [H012 电力操作评测的按钮安装与成像复核](power-eval-h012-buttons-20261120.md) — 实心背板曾将按钮顶偏约 11 mm，带孔面板、PhysX 帽面回读及动态双路 RGB 已通过原生台架验收。11 月 24 日选定任务库首页，旧书签跳转和批次异步定位已复验。

- [礼嘉胸部图中的实际姿态与两组预测目标](lijia-xl21-lighting-20261119.md#照片姿态与两组绝对关节目标) — 原光照样例用静态腕姿；截图两行 J1–J6 是开灯与旋钮的首步绝对目标，已用完整 H012 几何和标定胸部相机分别复现，法兰相距 53.92 mm。

- [礼嘉标定胸部相机的灯光对照](lijia-xl21-lighting-20261119.md#标定胸部机位下的灯光对照) — 同机位、同材质的真机及三种仿真照明全幅和局部图；新照明腕盖 42 对真机 42，铭牌反光减弱，表框贴边暗带仍浅，十区误差上版 7.81、本次 8.26。

- [H012 胸部 RGB 实测手眼](h012-chest-rgb-eye-to-hand-20261119.md) — 用户确认俯仰 −5°，yaw/roll 为零；24 组复算，经侧装右臂基座登记换算至可动支架。整机原生 RGB、CameraInfo、TF 和四次关节读回通过，另有礼嘉标定视图。

- [礼嘉随机柜位的真机光照对照](lijia-xl21-lighting-20261119.md) — 原生 RTX 固定工位面光源及独立腕部表面层。柜门亮部从 221 对齐到 166，原手臂投影对比从约 82 降到约 1，表框下缘阴影仍偏浅。两个柜位已实采。

- [H012 整机/单右臂交付复核](h012-arm-self-collision-and-ros-domain-20261118.md#11-月-19-日交付复核) — 32 个 ZIP 文件、关节与物性清单、官方臂限位和两模型 ROS2 控制/反馈实测通过。整机改挂父级时应同步修改底盘控制和位姿反馈的 articulationPath。

- [人形轨迹 5.0.0 迁移与实跑](robot-collection-hdf5-v5-lerobot-v3-20261118.md#2026-11-19-人形源轨迹实现与实跑) — 工作站、VR 和 Lab 双后端共用源封存，旧版按原时钟回放。桌面 196 张 RGB、CPU 双环境各 133 张、GPU 双环境几何复核通过。最终夹爪米制目标缺失，实跑回合训练帧为 0。

- [机器人采集规范：HDF5 5.0.0 与 LeRobot 3.0](robot-collection-hdf5-v5-lerobot-v3-20261118.md) — 用户要求以后采集遵守三份语雀规范；源轨迹以 5.0.0 封存、训练导出遵循项目 LeRobot v3.0。记载完整来源、时间对齐、有效性、视频、训练切段和验收要点；旧格式不能仅改版本号。开始新采集前先检查代码实际符合情况，未迁移须先适配并验证。

- [H012 同臂折叠穿模与 ROS2 域号恢复](h012-arm-self-collision-and-ros-domain-20261118.md) — 截图右臂第2连杆与第5、腕部交叠，旧过滤排除自碰撞；整机新增1141对，同一目标下净空6.92/2.44mm，左右折叠、跨臂、指垫120mm与升降回归。原162隔离诊断窗口切回58。

- [H012 完整 GUI 点 Play 的 ROS2 ABI 崩溃](h012-native-play-ros-abi-20261118.md) — 原生 CLI 对照复现 SIGABRT，Python 3.12 的内置 rclpy 调到系统 Humble 的 Python 消息库，参数事件转换断言退出。内置 lib 前置且保留默认 RTX 设置，3 次 Play/Stop 和 49 DOF 读回通过。

- [完整 GUI 导入 H012 后拖升降](h012-full-gui-inspector-lift-20261118.md) — 解压件与正式包一致。停止态原生驱动升高240mm使底盘下沉约83mm，Fix Articulation Base在该整机上无效。原生Joint States Position实测100/240/480mm及回零时底盘位移小于0.001mm。Play快速切换单次横移峰值约6mm；使用说明与验收记录已更新。

- [CTAG2F120 标称重量与碰撞修正正式交付](ctag120-official-stroke-audit-20261117.md#11-18-标称质量版正式交付) — 用户指定按1.5kg/只。原厂14个指端刚体约0.14573kg，本体1.35427kg，沿用本体COM、主轴，惯量乘2.45962。整机84.099429kg、单右臂8.970798kg，240Hz预测式CCD复测穿入0.989mm。两入口及唯一ZIP已更新。

- [H012双臂/夹爪对躯干与立柱碰撞（当前）](h012-arm-pillar-collision-20261118.md) — 用户右臂-58/-130/-26.6穿后立柱，旧规则排除非头部互碰。开放84对、躯干10分件、过滤统一为互斥碰撞组，保留头部专用包络；64/4迭代。原生驱动滑块实际被挡、可退回，用户姿态立柱接触验证，升降/物性/120mm闭环/底盘回归通过；--inspect默认Play+驱动，直接状态摆姿态不提供避碰。
- [H012 J6整体CAD物性与FB组成](h012-j6-aggregate-mass-reconciliation-20261118.md) — 用户指定401.798g，正式整机＋单右臂采用Y6/Z6整组质量和法兰系质心/惯量。PhysX读回82.492088/8.167128kg；夹爪/升降/原生滑块通过。单右臂ROS反馈独立复测未收到，截图姿态被立柱挡住但瞬时3.8mm超过2mm阈值，见本版验收。FB未展开实物BOM。

- [H012原生Inspector碰撞修复（当前）](h012-inspector-collision-repair-20261118.md) — 43对接触中41对本被FilteredPairs排除，改等价CollisionGroups；底盘总凸包填空隙，按CAD271分件修正。停止态原生位置滑块100/240/480mm、GUI渲染Commit/Discard/PlayStop及Play驱动通过；质量/120mm闭环/ROS底盘回归通过，独立面板移除，run.sh --inspect原生入口。
- [H012升降Inspector预览调查（11-17历史）](h012-lift-inspector-runtime-control-20261117.md) — 当时以独立运行时面板绕行；用户11-18要求保留原生滑块后已用资产修复替代，当前结论见上一条。

- [CTAG2F120官网120mm与原生闭环修复（当前交付）](ctag120-official-stroke-audit-20261117.md) — master .7rad/旧线性mimic导致86mm；官方关联仓库develop有正确双圆闭环。每侧7线性mimic+2被动原生闭合铰链、R2≤1.067118，实测119.999mm，重点实体零交集、2064帧/ROS/TF/7RGB/底盘/物性/换目录通过；L2当前20261117_ctag120_native、唯一完整ZIP。旧右臂GUI仍运行未热替换；官网1.5kg与源.69633kg及力速仍待实机数据。
- [CTAG2F120装配计重和原姿态碰撞复测](ctag120-official-stroke-audit-20261117.md#11-18-cad计重和原姿态复测) — 公开STEP外形装配、ROS导出清单缺803.67g的分件物性。独立候选240Hz启用预测式CCD，原姿态3.801→1.065mm，两种名义1.5kg分布约0.99mm；等厂家完整质量属性后才能完成夹爪物性更新。


- [H012目录清理与单包交付约定](h012-library-cleanup-20261117.md) — 用户明确仅一个整机＋单右臂完整ZIP，不再单独打右臂包；L2/H012_RM65仅当前版本实际目录、当前链接、完整ZIP及README。11项旧版/重复/单臂包归到外部历史目录，逐文件SHA+inode验证、活动cwd连续，当前资产不变；恢复记录见文档。

- [RM65-6F-V官方URDF检索与源文件比较](rm65-public-urdf-variant-compare-20261117.md) — 官方模型库/ROS1/ROS2三分支未找到独立6F-V；找到非视觉6F，与6FB-V前五轴及基座～link5网格相同，J6偏移172.5/184.48mm、FK恒差11.98mm；臂段inertial重复使用，不能据此认定实物物性等价。官方6F-V案例ZIP访问403，三代真机精确匹配仍待厂家资料。

- [H012整机＋单右臂ROS2（当前交付）](h012-right-ros2-delivery-20261117.md) — 取消双臂入口；单右臂独立USD内含129节点设备桥、18DOF/11联动/1RGB，继承官方＋CAD物性8.311468kg。FixedJoint根的TF不展开已按显式父子原生节点修复；25边及运动位姿、ROS/RGB/换目录/两个启动器均通过；L2当前20261117_full_right_ros2。

- [H012官方臂段＋11-16末端附件物性（当前交付）](h012-official-arm-cad-attachments-mass-20261117.md) — 按用户最终口径base/J1～5官方、J6=.14434+CAD附件≈.546138kg，夹爪独立、官方camera_*不二次计重；单臂含夹爪8.311468kg，整机82.780768kg。四USD真实PhysX物性/运动/7RGB/13渲染/换目录通过；L2当前版本20261117_official_mass，雷达FOV物性及真机型号边界保留。

- [腕部质量来源与11-16版本差异](h012-wrist-mass-provenance-20261117.md) — 0.20976kg来自11-12源URDF Y6/Z6，非agent估算；只换COM/惯性坐标。官方裸link6=.14434kg。新11-16 Y6/Z6已约.401798kg，当前包仍旧值；旧值包含哪些腕壳/相机/法兰未获BOM确认，不能确定写成聚合组成或用差值当相机实重。物性更新待结构核对。

- [H012左右单臂＋夹爪独立USD](h012-single-arms-20261117.md) — outputs/h012_single_arm_20261117，左右各单文件USD＋README，5.23MiB ZIP；六轴/18DOF/11原生mimic/腕D435保留，独立物理与四角渲染通过，无ROS图。固定基座根API放世界FixedJoint并断言fixed_base；源6FB-V对真机三代6F-V适配仍待核定。用户催促时优先发文件。

- [H012真机型号核定：三代RM65-6F-V](h012-rm65-variant-identity-20261117.md) — 用户确认三代6F-V，源资产6FB-V；不能套四代1.0.6改名规则认定硬件等价。20组JSON以d6=184mm复算max0.03874mm，当前184.48mm为0.50571mm，支持视觉版运动学接近；精确末端/法兰/TCP配置待核定。不翻J4/J6，不改USD；README与16文件说明版ZIP标注，旧包保留。

- [H012设备桥v2修复与资产库整理（当前交付）](h012-v2-repair-library-20261117.md) — 相机role/米制夹爪JointState/PoseStamped/chassis路径/QoS/隔离TF对齐设备桥子集；CPU PhysX240Hz+直接Tensor去重复目标，待机15.43/行驶23.58ms，Stop/Play、7RGB与换目录/启动验收通过。当前包入vla_data/L2的H012_RM65，8项归位/18目录历史归档并保留旧路径；不删原件、不改旧训练预设，完整Runtime仍外部。

- [H012话题规范v2与底盘驱动性能细分](h012-ros2-v2-contract-review-20261117.md) — 前序只读诊断记录，修复结果见首条新交付；已读用户语雀v2正文，当时相机型号路径/夹爪Float64反馈/全局底盘路径/缺PoseStamped及QoS等需对齐；USD只做设备桥，不伪造Runtime/Action。新分项：无渲染基线87ms，保留ROS但同时停SteeringDrive+RollingDrive降12ms，停其余15驱动或发布/订阅无效；单停一个底盘驱动也无效。已定位到双底盘驱动共同触发路径，仍需分离目标写入与物理唤醒成本，正式包未改。

- [H012无RGB仍卡与ROS域诊断](h012-performance-domain-diagnosis-20261117.md) — 活跃新版域58实际收到Clock/六轴反馈；用户rg缺失导致BrokenPipe，查询改grep。旧robot Context默认读环境/缺省0，新run自动58但其他终端需各自export。副本无渲染、RGB关仍约160ms/update；关597节点整图约21ms，单停TF/CameraInfo/状态门均无效，瓶颈为Graph相关路径，尚未细分订阅/驱动/物理唤醒；功能通过不代表实时性能达标。未改交付或用户窗口。

- [H012官方RM65组件装配版（v2来源基线）](h012-official-modular-assembly-20261117.md) — 官方六轴链/零位/轴正向为准，肩部独立安装，夹爪和D435独立USD；整机/双臂均通过202姿态每侧FK、26条原生法兰/正向/组合运动、夹爪/RGB/底盘与相对引用验证。新URDF四雷达模型/碰撞/CAD安装TF已接入，81帧树；无测量系/点云。outputs/h012_modular_rm65_20261116的20261117 ZIP为15文件简洁入口+components，域58，默认RGB关；保留原包/服务，未动真机。

- [H012控制器关节方向统一（前序来源）](h012-controller-angle-alignment-20261116.md) — outputs/h012_controller_angles_20261116保持四文件简版，两侧J4/J6在USD内重参数化为RM65官方正向，命令/反馈/GUI一致，不再额外反号。同步初值/目标/限位和两处底盘运输home，外观姿态/相机/夹爪与其余物性不变。每侧102姿态旧新FK等价、实际+0.06rad物理方向与官方cos>.999997，负pi分支/夹爪/RGB/底盘回归通过；源URDF修正对照留work，未动真机。旧CAD轨迹/手动反号/FK需迁移，左侧无独立真实样本，CAD几何残差仍约1.3mm。

- [新URDF四雷达安装与整体TF树](h012-new-lidar-tf-tree-20261116.md) — URDF20261116新增LD1～4固定base_link；CSV显示左右激光避障、前后mid-360s_fov组件，不可继续称XT32。安装xyz/rpy已提取，合当前整机为77帧76边，SVG/CSV/提取URDF+STL在outputs/h012_tf_tree_20261116；四静态TF在私有200跨进程验证通过。CAD安装系不是已核定点云测量系；当前USD/GUI未改、雷达仿真未启用，未来避免与旧底盘网格重复外观。

- [H012英文节点与四文件简版（前序来源版本）](h012-english-simple-delivery-20261116.md) — 用户要求相机菜单/全部节点英文，并强调参考旧robot包“不要整复杂”。outputs/h012_english_names_20261116的ZIP只含整机USD、双臂USD、run.sh和短说明；整机含地面/240Hz场景，两USD独立无外部依赖、域58。Y5/Y6等CAD可视/碰撞代码已清理，归一化逐属性哈希证明几何/物理/标定未改；ROS控制/Mimic/双腕RGB/整机移动停车/独立启动通过，开发与验收记录留工作目录。继承约86mm夹爪、左腕派生、头部标称等边界。

- [H012 ROS2与四舵轮移动版（前序来源版本）](h012-ros2-mobile-delivery-20261116.md) — outputs/h012_mobile_complete_20261116当前ZIP为“域58统一版”：Shell/Python启动强制58覆盖继承域，指南全部58，现有三个解压目录已同步并通过36文件SHA校验。支持Script Editor读当前Stage/Session、--check-intrinsics读USD/比对K/D/JSON、6.2自动识别/--check-env；模型哈希未改。七路RGB/TF/Clock/米制夹爪/cmd_vel/Odom已实测，横移yaw≤.024274°、72帧TF无环；继承头/躯干/lift限位。雷达暂缓；CTAG模型约86.38mm未对齐真机120mm，左腕/头部有标定边界；移动版2内嵌脚本，固定/双臂无脚本，启动及工具修法有独立证据。 此为英文四文件简版的来源，不再是最新交付。

- [H012升降限位修正版（11-13来源版本）](h012-lift-limits-fix-20261113.md) — 用户发现原lift±0.7m会把上半身降进底盘；实际正向向下。outputs/h012_lift_fix_20261113把lift改为[-0.48,0]m，默认0，向上暂限480mm/导轨余27mm，非真机额定行程。60/240Hz各36.3秒全行程/两端越限/最高位转头通过，保守净空≥20.277mm；7+2RGB/原生Mimic回归通过。后续ROS2移动版继承此修正，见当前交付。

- [H012最新七路RGB交付与头部防碰限位](h012-rgb7-head-limits-delivery-20261113.md) — 最新整机/双臂单文件USD及ZIP在outputs/deliver_h012_rgb7_20261113；整机7RGB/双臂2腕RGB，Camera图标隐藏但取图正常。头yaw±15°/pitch-1..60°、原生头部自碰撞及5立柱凸包，60/240Hz硬限位、碰撞开关A/B、7503组几何通过；躯干上限0禁止后仰、双臂官方角度已修。默认姿态/22Mimic/标定内嵌，无外部依赖；其它CAD限位及任意全身组合未真机核定。

- [仅七路RGB，删除深度与额外右眼](seven-rgb-only-20261113.md) — 用户决定RGB-only：模型Camera/产品各7，删3Depth+ZED X额外右眼+自建ReviewCamera，观察用Kit Perspective。七路取图/原参数/原生view通过；新18765进程PID1046843、exec73667，旧7580已停。Studio over祖先须TraverseAll；当前引用匿名副本，未来扁平导出。未导出新USD。

- [左腕按右腕标定镜像参考](left-wrist-mirrored-calibration-20261113.md) — 用户明确对称复用；左右RGB统一640×480及K/D，左外参按局部Y反射并校正相机手性，标记derived而非左实测。9.2秒开合/±25°转腕138帧两指/两垫均可见，仍在下沿部分裁切。18765/7580暂停左腕，Sensor常更0；未导出。未来左单臂导出须prune跨侧来源元数据关系。

- [真机腕筒石墨黑、腕相机/支架银色与胸口实测内参](wrist-photo-chest-info-20261113.md) — 用户照片及补充明确银色相机与连接link；CTAG长筒黑色半光泽、指机构黑/销轴银。胸口CameraInfo640×480的K/D8已应用，用户明确“外参先不管”故保留CAD挂载；右腕标定保持。静态取图/字段读回通过，18765/7580暂停近景、Sensor常更0、未导出。

- [视口高清显示与标定分辨率分离](shell-viewport-quality-20261113.md) — 用户嫌低清后，将普通视口1920×1080、右腕4:3视口1920×1440，DLSS质量档；所有切视角入口同步，保留30FPS与按需Sensor。实际截图已验，内外参及Sensor采集分辨率未改，18765保留用户自由视角、未导出。

- [右腕手眼外参已应用与TCP/法兰证据](right-wrist-handeye-applied-20261113.md) — JSON20组关节/TCP匹配厂家MDH法兰（数值最大0.0405mm，非真机精度），当前arm6须补67mm端面变换并做OpenCV→USD轴转换。右腕RGB X/K/D已应用；Depth仍标称。9.2秒开合/±25°转腕138帧均见两指/两垫，但轮廓在下沿有裁切。同日新发“(1).json”与原件字节完全一致，仍只对应右腕RGB；左RGB保持640×360标称/CAD，右为640×480实测/手眼，故视角不同。未导出。

- [相机语义命名与标定实况复核](shell-camera-names-calibration-audit-20261113.md) — 7硬件组/11Camera按位置+型号命名，旧接口别名兼容；右腕640×480实测K/D确已应用，但TCP手眼X未套，其他仍名义FOV近似，不能称全部真实标定。新会话7580/18765在初始化前命名，10路取图与双腕两指通过、Sensor常更0，旧USD未更新；热改复用RP失败证据保留。

- [CTAG银白销轴与金属高光服务预览](ctag-metal-material-preview-20261113.md) — 原网格销轴与连杆合并，按Ø4mm贯穿销轴包络分12个面子集，银白metallic1/roughness0.18；黑色机构有高光、指垫橡胶、白色本体亮面。30网格/3216银白面；几何/物理/相机摘要全同，18765暂停右近景、Sensor常更0，旧4USD未更新。

- [官方master比对、真正灯孔及最新钟向校正](ctag-master-indicator-hole-20261113.md) — 用户确认问的是格兰头正对面的状态灯孔，非之前Ø9.2沉孔；CAD后方为外接指示灯电路板。本地changingtek-master的15STL+URDF/2Xacro/CSV与来源19/19同。发现旧补件坐标钟向误用，已改CAD Z→ROS-Y、固定安装补180°，保留下出线并使灯孔朝上；新服务87262/18765最终各153帧可见两指。当前暂停灯孔近景，旧4USD仍未更新；见indicator_final_verified_motion及新日志。

- [CTAG官方来源与小孔核对](ctag-source-small-hole-20261113.md) — 15个本体/手指STL已与厂家官网链接的Gitee指定commit逐个SHA256核验，15/15一致；当前USD仍属本地适配，格兰头取自厂商STEP经销镜像。近法兰圆孔是原STL阶梯沉孔（网格约Ø9.2/Ø4.3），更像紧固安装孔但具体用途未有厂家说明，不能冒认出线/指示灯/复位孔。

- [完整CAD格兰头与下出线服务预览](ctag-gland-preview-20261113.md) — 用户明确真机线朝下；当前18765新会话已补左右M10格兰头/短线，均朝下背离上方相机。每侧234几何样本最小净空24.89mm；20.4秒原生转腕/开合，左右各153帧均见两指/两垫。当前暂停在右出线近景，有中文切换面板，0 Sensor常更；未导出，旧4份USD未更新。新启动日志与恢复入口在outputs/ctag_gland_preview_20261113，长线束柔性未模拟。

- [CTAG格兰头缺件与方向证据修正](ctag-gland-orientation-20261113.md) — 用户近景中的凸出件为厂家STEP明确命名的“M10格兰头”及短线；现ROS简化STL无完整外形。原socket_orientation把+Y特征当实际插口证据不足，不能继续视为真机朝向已验。原CAD以Z向上看时格兰头在Z+侧，但未找到强制朝上安装规定。完整STEP/PDF及核对数据在outputs/ctag_orientation_audit_20261113；未改当前模型/交付。

- [URDF20261112原始交付包完整性检查](urdf20261112-package-audit-20261113.md) — 原RAR36文件hash全符、28link/27joint与28STL齐全；ZX4质量/惯量全0，碰撞复用169万面外观，缺TCP/零位与参数确认资料、urdf.rviz。累计导出日志有组件加载失败，须对方对照CAD解释；本轮仅离线检查，未改源或验证动力学。

- [当前双腕相机真实跟随检查](wrist-camera-follow-20261113.md) — 下垂前伸姿态在18765真实转腕：第6轴±30°、第5轴±8°，23.4秒/5616步；左175帧/右176帧均见两指和两垫，实际渲染矩阵旋转跨度60°，跟随误差≤0.265mm/0.080°。录像/对比图在outputs/wrist_camera_follow_20261113。临时参照板已移除，原4份USD未改；最终暂停在右腕视口、Sensor产品0。

- [参考图下垂前伸姿态与最新内嵌USD交付](shell-folded-usd-delivery-20261113.md) — 最新4个单文件USD在outputs/humanoid_folded_20261113/export：整机、含躯干肩座的双臂、左右单臂；约34.85MiB ZIP。灰色/对称前伸姿态，home/native mimic/相机均内嵌且外部资产/JSON依赖0，无RenderProduct。四份240Hz及整机60Hz新进程重开/正常重力开合通过；子机器人必须保留Newton根自碰撞false字段。服务暂停在新姿态。

- [外壳人形USD原生内嵌配置](shell-usd-embedded-settings-20261113.md) — 当前18765已内嵌默认FK/JointState、22条PhysX原生夹爪约束、11Camera/7路及实测右腕K/D，不需单独读3个JSON，仍未导出/按需渲染。关键是移除从动驱动和软件重复写入；单臂/整机各6.2秒及当前服务8.4秒通过，关系误差≤8.1e-5rad。旧导出器需适配后才能交新版本。

- [外壳人形按实际部位命名](shell-robot-naming-20261113.md) — 当前18765会话61项改名，49DOF/58links保留；双臂left/right_arm_1..6、升降/躯干俯仰/头/轮组按实测部位命名。8.4秒原生运动及双腕取图通过，仍按需渲染、未导出；完整名称映射在outputs/humanoid_named_20261113。NamespaceEditor会话relocates后须重建Sensor，再重建Articulation包装器及解除失效锁存。

- [灰色机身、七路相机与动态检查](shell-gray-seven-cameras-20261112.md) — 18765服务灰色；右腕D435/640×480实测K/D已应用。38.18秒两段真实PhysX：双腕各1145采样均见两指，但转头时左右环视边缘仍挡约4.1%/14.1%；静态通过不能代替动态。用户反馈卡后改默认按需，空闲只视口、检查只双腕持续，其余关键帧；停用GPU缓存不可读，暂停取图需Rep零时间步刷新+CPU副本。证据dynamic_check/，未导出。

- [H012概念配色与USD视觉副本](h012-humanoid-material-20261112.md) — 用户纠正仅两指纯黑，腕壳/腕相机/夹爪本体白色；最新整机与左右臂在outputs/h012_material_white_wrist_20261112/export/，原配色保留。6.2成像/绑定与静态差异通过，原几何/运动/物理未改；整机须保留textures/，本次未重跑动力学或量化训练收益。

- [外壳人形对称待机与最新USD交付](humanoid-arm-symmetry-20261112.md) — 用户授权对称后，Y/Z1与6各+90°形成限位内对称待机，原零位/安装/网格保留；优先用outputs/humanoid_symmetric_20261112/export/。3份USD正常重力23.7秒通过，TCP镜像差≤0.015mm、双指可见、插口背离相机、净空通过；新姿态六轴增量均反号，须按home_pose初始化。

- [外壳版人形拼接与正常重力USD交付](shell-humanoid-ctag-20261112.md) — 双爪180°、插口背离相机。原CAD臂/机身驱动增益为0，正常重力下坠；后续用旧RM65仿真参考补齐，优先用交付目录simulation_ready/：整机49DOF、左右单臂各18DOF，9.81重力23.4秒六轴/开合通过，有视频和新ZIP。独立根/层缓存注意事项及原失败证据保留。

- [双臂肩座接口朝向与旧数据兼容性待核验](arm-mount-data-compatibility-20261111.md) — 用户确认左右肩座接口应朝后、当前仿真不符；已查当前URDF与近期CPU/GPU数据身份和记录字段，旧验收仅旧装配有效；正确旋转/零位映射、迁移与接触重验未完成，原资产/数据保留。

- [GPU PhysX与CUDA批量阀门控制](humanoid-valve-gpu-20261110.md) — GPU物理/状态/接触/融合Warp IK/批量目标均实测CUDA，真实GPU4/4与GUI承载中停止通过；1/4各2次CPU/GPU对照，GPU4吞吐为GPU1的1.89倍但低于CPU4约24.5%，默认CPU、GPU可选；CCD差异明确、原视口恢复。

- [人形批采首轮加速与独立视觉域](humanoid-valve-lab-speed-randomization-20261110.md) — 1个Lab进程，完整397/每机96碰撞隔离证明、共享反馈、单个平铺渲染产品、LZF；四环境154→60秒，运行吞吐比新单环境高9.3%、含启动高45.5%；独立NVIDIA背景/地面/9顶部灯、GUI/接触/停止均验收。

- [人形批采慢且同质的初诊](humanoid-valve-lab-throughput-20261110.md) — 优化前同配RGB/预览：1环境21.1秒、4环境153.7秒，吞吐反低45%；根因为逐套控制/全场397形状/额外成像。后续已按上一条完成首轮加速和视觉随机化，本文保留旧基线。

- [人形阀门4环境Lab真实接触采集](humanoid-valve-lab-20261109.md) — 4套RM65/CTAG2F120+被动阀门，原状态机协作同线程，最终4/4约90.14°、4256状态/532RGB；官方ContactSensor必须打开Lab默认关闭的contact processing，GUI实时/停止已验；吞吐与随机化未验收。

- [Isaac Lab批采实时四宫格](l3-live-preview-20261109.md) — 前4路真实RGB/任务反馈，预览与训练RGB独立；固定4相机、130帧动态、4环境15/15、RGB8/8及停止验收；无可视化器须显式泵Lab RTX。

- [NVIDIA轻量网格厂房背景](nvidia-factory-backgrounds.md) — 暂不用工厂扫描；37类官方资产/6场景/4地面，默认换地面，顶部9灯较亮且色温小幅变化；整组支撑与视野内重试摆位、72回归。禁止Hydra热重建。

- [按采集相机一键预览背景与光照](camera-view-randomization-preview.md) — 用户选第三人称；新增随机/种子预览/恢复，只改可见背景外观与成像光照，不默认生成地面物体；原生状态/物理材质保持，53回归。

- [XRoboToolkit 6.2主线程VR示教](vr-teaching-xrobotoolkit.md) — 新原始位姿入口、双臂相对IK/离合/夹爪与停控；213合成回放样本读回，非臂目标保持；真实SDK无头显位姿，硬件联调未完成。

- [Genie／SimScene 场景与数采联动](genie-simscene-20261106.md) — Genie结果转版本化SimScene方案、逐物体编辑/随机化及场景元数据；195帧RGB真实阀门采集和HDF5读回通过，保留失败证据，独立worker禁用。

- [采集插件内视觉域随机化](collection-plugin-randomization.md) — 内联开关/种子/递增，Genie与SimScene背景接入；真实UI两回合337状态/337RGB，停止与回滚、13组原生状态保持；44回归，最终暂停。

- [阀门全开下降与快速松爪](valve-open-after-descent-20261106.md) — 用户纠正先下降再合爪、松爪后再抬；三阀固定台架GUI实测全开接近、实际转动与脱离后退出。

- [Genie Docker 与接触数采集成](genie-integration-20261106.md) — Codex选资产、原Genie布局/DSL、6.2背景/光照随机化和实际值记录；阀1正反转368帧RGB，USD未知API/层强度/视锥与相机属性resync已处理，物理随机化及Lab接触并行未验。

- [动力柜旋钮把手中部对轴与连续转动](cabinet-knob-continuous-20261106.md) — 用户纠正夹把手中部、中心对轴并加深；轴向分件、自由轴二次夹稳与载荷反馈，固定台架往返通过，停止后暂停并显式退出。

- [simManager 阀门代码与人形迁移核对](simmanager-valve-migration-20261106.md) — 原采集器在本地 origin/dev 历史，当前 dev 未包含；人形已有三阀固定台架真实接触，批量随机化与 ROS bag 尚未迁入。

- [人形数采中文插件](human-data-plugin-20261106.md) — 桌面自动展示，GUI实测阀1含RGB、阀2及绿色按钮走位按压；准备中停止不重启；解决相机预热与运动学锚点速度写入。

- [人形接触操作数采](human-contact-data-collection-20261105.md) — 6.2固定台架阀1正反转和168张第三人称RGB通过；渲染相位错开导致零图已修；曝光同步、官方格式和其它动作待验。

- [文档、TODO与外部资产入口](documentation-todo-external-assets.md) — 用户再次反馈跳转多后，根README合并现状/资产/教程；TODO仅待办、docs仅参考；vla_data忽略链接保留，路径/版本仍待完善。

- [平台定位与源码整理](repository-layout-20261103.md) — Real→Sim→Real主线、旧资产外置与恢复、tests集中；192项严格回归/公开克隆烟测，保留双远端历史与并行新文件。

- [Isaac Lab 阀门 RL 四条结论](isaaclab-valve-rl-findings.md) — **RL 对采数据不划算**（两版都卡在平台期，只会悬停 0.22m）；actuator 增益必须读 gains.json（lift 标定 182356，写零刚度整机塌陷）；夹爪 12 关节 mimic 链 ±1/-0.15；训练必调 handle_deprecated_rsl_rl_cfg 且导入必须在 launch_simulation 之后；**PhysX 雅可比是连杆质心的不是 TCP 的**，拿它做 IK 会越走越远

- [SimScene当前会话资产工具](simscene-attached-tools.md) — 34个MCP工具、资产搜索与静态层导入/移除/侵入拒绝通过；原PID/96形状/原生参数保持，不启动独立worker。

- [SimPeople附着单人巡检](simpeople-attached-patrol.md) — 原会话单人两点与原地阀门并行通过；完整Start事件与零时间范围坑、取消/卸载验收、重复动作选连续IK分支，冷启动仅语法检查。

- [阀门夹爪分段提速](valve-gripper-two-stage-speed.md) — 预张开实测宽+8mm，空段1000/近接触180、3mm锁存慢速；阀门3闭爪5.14→0.442sim秒/1.34wall秒，预收拢另2.79wall秒；三阀全流程通过、93项回归。

- [阀门2与阀门3操作](valve-variants-2-3.md) — 两者独立台架及GUI完整通过，实转91.60°/89.92°，底盘0；保留祖先缩放、扳杆局部夹持和原预算预紧、耦合轮轴扫掠，87项回归。

- [阀门动作提速](valve-operation-speed.md) — GUI90°完整流程220.9→16.83s（新含预检）；240Hz反馈+60Hz预检插值、静态元数据/精确相对几何缓存、Fabric、右臂速度前馈；默认1.2/转动2rad/s，原生cap3.14，底盘不动、保护保留。

- [阀门机械停稳与驻车验收](valve-grip-hold-and-parking.md) — GUI固定底盘真实89.861°、复测89.799°；双载+实际q/pad连续窗口修单SDK速度误拒，底盘全程0；未驻车拒绝、Tensor失效暂停止刷屏，53项回归。

- [阀门 IK 离线复核](valve-ik-offline.md) — SO(3)/雅可比/180°与dry-run误下发已修；历史原位不可达，摆位候选131点maxTCP0.455mm仅计算；旧valve_turn执行早拒绝、9/9回归；后续授权实测另见阀门夹持/抖动条目。
- [阀门真实夹持几何](valve-physical-grasp-geometry.md) — 2r不等于夹宽、源Hull不等于cooked面；11-03复测补齐逐步q/v/载荷，双载仍原生速度约−.28rad/s；一次Force增益参考也失败未采用，固定台架尚未转90°、未放宽门。

- [L3人形回位穿模](l3-return-self-collision.md) — 当前96碰撞体存在，但自碰撞读回0；回位仅关节插值、IK未做避碰；已定位，尚未修复，全身无碰撞验收缺失

- [L3 参考规格可操作机构](l3-operable-controls.md) — 4按钮/6旋钮/5压板全部在场景可见/可选，TGS240Hz独立75/75；现场15/15夹具往返通过；中文动作插件支持一键按压/换档/投退/停止，绿色按钮人形接触；小惯量旋钮需比例减力，真实力学标定与其余人形流程未完成

- [L3 前端资产可用性](l3-display-assets.md) — 23静态单网格GLB已试转预览；按钮/旋钮外观可用，object_14四连通优先改螺丝压板；8–12/17–18为铭牌；真实尺度与物理缺失

- [操作面板场景演示](operation-panel-demo.md) — 当前GUI已摆三类机构+静态断路器，39秒循环/28阶段通过；原人形50DOF正常；有开始/停止与近景UI，机构驱动不等于人形接触

- [Oxford 操作机构迁移](oxford-device-migration.md) — 三类 USD/状态机迁入，临时驱动往返与急停加载共 9/9；开关直接力矩未通过、人形接触未验；另有 Schneider 断路器分件 CAD 底模

- [线上操作资产候选](online-operation-asset-candidates.md) — Oxford manipulation_playground有急停双关节/隔离与安全开关(BSD3、Gazebo需迁移)；Schneider断路器STP、EMKA锁具CAD；压板未找到可信公开模型，PartNet仅非商业研究教育

- [USD001 新资产接入与动作覆盖](usd001-import-and-action-coverage.md) — 11包已接入 assets/USD001 并预览；全为合并 Mesh、无物理；010优先改造按钮/旋钮/门；用户要求仅按外观候选，尺寸/电气语义未确认

- [人形与电柜真实接触](cabinet-humanoid-contact.md) — Btn05 真实按压/回位两次通过；Knob01 自由转轴夹持正反转，反馈后 ±30° 状态误差 <1.4°；前移 12 cm、升降 -8 cm；真实档位阻力与电气逻辑待数据

- [动力柜资产操作验证](cabinet-asset-operations.md) — dongligui 11 关节中 10 个往返通过，锁柄偏差未解决；无额外铭牌版已配人形 RM65 整机(50 DOF)；中置柜/直流电源柜仅扫描、无关节；不把顶部三灯当按钮
- [动力柜控件铭牌尺寸](cabinet-asset-operations.md#动力柜的控件铭牌尺寸2026-11-26) — 用户现场实测原动力柜铭牌为 80 × 30 mm。历史模型中两张旋钮纸贴宽约 62、69 mm，早期指示牌宽 135 mm，灯态采集功能牌含安装缩放为 168 × 46.7 mm。

- [Gripper swap task](gripper-swap-task.md) — 把 changingtek 夹爪换进人形上装 URDF；ctag2f120 已合并+修复转腕关节，cthm3f460 版未做；2026-10-13 双臂 RM65 直连版完成（install_standalone_arm.py 一键幂等）
- [Ask user for data, don't guess](ask-user-for-data-dont-guess.md) — 需要规格/实测数据必须列清单向用户要，推定值必须标注，不自己猜
- [RouteManager project](routemanager-project.md) — Isaac 仿真 HTTP 服务器；env=isaacsim5.1；2026-09-23 七项修复（ROS2 闭环/加载等待/相机挂载等），实机链路未测
- [Isaac Teleop docs](isaac-teleop-docs.md) — XR 遥操作框架文档；1.6 起包名 isaaccapture；VLA 数据采集前端备选
- [Realman×Pico 遥操作](realman-pico-teleop.md) — rm_driver CANFD 透传要点、官方 XRoboToolkit 控制律（P 矩阵与仿真一致）、真机复刻代码位置
- [关节正方向实测法](joint-sign-measurement.md) — head_yaw 正值=右转（URDF 推反了）；驱动关节+抓图测质心位移的通用判定法；/python 不回显 result 要用写文件
- [场景摩擦≈0](scene-friction-zero.md) — 抓不住/机器人打滑的根因；static_scene.usda 加材质+地面绑材质；过盈可降到 0.5mm
- [夹爪 mimic 链与指令接口](gripper-mimic-chain.md) — **主动关节是两个：ctag_R2(右指根)+ctag_L2(左指根)，只驱动 R2 在不支持 mimic 的工具里打不开**；主动关节力矩被跟随关节反锁=闭不到底；leader↔开口实测表；TCP 随开口漂移 11mm；抓取配方（过盈 3mm）；set_gripper_position 睿尔曼语义；部分下发治身体塌陷；闭合穿模=acceleration 型驱动刚度被小惯量吃掉，stiffness 要 5000
- [自动抓取（VR 菜单键）](auto-pick-menu-key.md) — 左手菜单键→抓最近物体；非阻塞状态机；grasp_planner 共用；遥测字段
- [仿真臂 vs 官方 RM65](arm-model-vs-official-rm65.md) — 已重建：官方6轴(891mm与官方逐位相同)；腕壳旧夹爪安装板已切(cut_wrist_shell.py，相机在壳顶不受影响)；rm65变体+build脚本+5.x load_urdf修复(两步流程/defaultPrim/热reload失效)；config robot.name 已指向 rm65
- [URDF 颜色不生效](urdf-materials.md) — 导入器把颜色做成 link 级 material_<hex>，但被更近的 mesh 级空壳 DefaultMaterial 盖住；去实例化 visuals 后摘掉它；必须从 GetPrototype 读才判得出来；官方 RM65/CT 的颜色表
- [GUI 里手动驱动关节](gui-joint-control.md) — 6.2源码/自带文档复核：Tools→Physics→Physics Inspector，Select Articulation后选Joint Drives Target Position滑块；旧软件mimic资产依赖服务，11-13原生约束USD另见新交付记录。本轮未操作GUI。
- [GitHub/GitLab 推送链路](github-push-large-files.md) — ssh.github.com:443+SOCKS5；历史大文件 filter-repo 清洗；GH001；双远端双推(GitLab 子组 vla/RouteManager，main 受保护禁强推)；提交人已改 o_range；11-23 最新代码已合入 main；每周五北京时间17:00固定同步main、双端哈希核对；11-27固定快照397项离线回归（395通过、2跳过）。
- [抓取下降段抖动](auto-pick-descent-jitter.md) — 根因是每个笛卡尔路点发一次 `send_joint_command` → smoothstep 两端速度为 0 = N 次启停；改成 Catmull-Rom + 单条 smoothstep 时间律每帧流送；另附"别用墙钟算速度"的采样假象教训
- [RM65 抓不住 vs 旧臂抓得住](rm65-grasp-vs-old-arm.md) — 失败在合爪接触几何：旧臂虎口偏 3.4° 咬棱、方块落进楔形锁死；RM65 虎口对正、指垫平贴零力接触。附完整排除清单 + 两个被证伪的假设 + 位姿矩阵约定坑
- [抓不住/"抓住但抓不起来"根因链](rm65-grasp-failure-root-cause.md) — **结案**：三个缺陷叠加（夹爪连杆碰撞被剥、下降段在手臂没到位时就开跑 16°、夹爪驱动等效刚度只有 14 N·m/rad）；修完 0/N → 8/10，抬升 188mm 不滑
- [底盘推不动](base-wheel-drive-stiffness.md) — 轮关节被烘成 `stiffness 0 / damping 99.7` 纯阻尼，位置目标被忽略；`_tune_wheel_drives` 补成 203/0.08，5 秒 1.1mm → 963mm
- [远物抓取：降机身 + 接近轴铅垂](grasp-verticality-and-body-lowering.md) — 规划选的 body_dz 以前被丢掉(真 bug)；修好后远物自动降 0.18m，接近轴偏离铅垂 0.3°
- [臂的增益不是官方值](arm-gains-vs-official.md) — 质量/惯量来自 URDF 是官方的；官方 URDF 没有 `<dynamics>`，阻尼是我们烘的；附在 Isaac 里核对驱动参数的三种方法
- [颈部/相机转台阻尼](neck-camera-damping.md) — 烘出来的 damping 只有 0.02(几乎自由关节)，手臂一动头就点头 3.5°；`_tune_neck_drives` 按 ζ=1.5 补
- [静止待机抖动](idle-jitter-wake-lock.md) — 根因是 `set_base_velocity` 一旦调用过就永久每帧写轮子目标、把整机锁在唤醒态；PhysX 睡着=完全静止、醒着=0.3~4mrad 宽带微振；修完静止抖动 0.979→0.000。附官方 Gripper Tuning 方法与被排除的做法
- [四轮八驱待机抖动复查](idle-jitter-swerve-20261102.md) — 本次没有持续写目标；唤醒高层setter污染全身速度目标、L3重置丢颈部阻尼已修。真实短移后4.73秒全身零摆幅；运行期补根API会破坏tensor视图，试验已回滚。
- [阀门验证前接触抖动与状态恢复](valve-runtime-contact-jitter.md) — 支腿接触/90度轮体装配问题须独立诊断；fresh受控退离被Foot拦截未下发，单独授权恢复运输态；新prim暂停tensor读回会被首物理步覆盖，须先实例化再验真实帧，不能以sleep零值报成功。
- [地面physics材质绑定覆盖](ground-physics-material-binding.md) — 6.2 GroundPlane.geom默认physics绑定实际.5/.5/.8覆盖项目普通1/1/0绑定；修正physics用途强绑定、保留所有碰撞；须ComputeBoundMaterial验证，不能据此声称所有抖动已解决。
- [人形 URDF 对外交付包](humanoid-urdf-delivery.md) — assets/deliver/ 的包结构约定；源用 rm65_isaac 那份；visual 精简/collision 原样；open3d 精简后必须先算面法线否则写盘静默失败
- [VR 遥操作接入 XRoboToolkit](vr-teleop-xrobotoolkit-bridge.md) — 进程外 UDP 通路（placo IK + xrobotoolkit_sdk），与进程内 CloudXR 那套互斥；必须 setsid 起服务（SIGHUP 会带走）；PC Service 只推一个客户端；errno=28 是 inotify 不是磁盘
- [ROS2 sim 契约](ros2-sim-contract.md) — `/<robot>/sim/...` 手臂+相机话题；**运行期停用任何 prim 会让 articulation 物理视图失效**；`body_names` 不是 `link_names`；控制话题不能自发布（自环占满队列）；中继要按占空比让出 HTTP 队列
- [ROS2 契约改进程内](ros2-inprocess-contract.md) — Isaac 6.2 自带 py312 rclpy（`isaacsim.ros2.core/humble/rclpy`，消息包也在那），**不需要 py3.10 中继**；sys.path 插路径前要先清 sys.modules 里的坏 rclpy；回调跑在主线程可直接写 articulation；实测 40Hz（旧中继 5~8Hz）；**`LD_LIBRARY_PATH` 必须让 ext 的 lib 排在 `/opt/ros/humble/lib` 前面，否则 `create_node()` SIGABRT**
- [Isaac GUI 中文字形](kit-ui-text-gone-cjk.md) — `font.customFontPath` 是**整体替换**不是补缺字，字体必须**同时含拉丁**且是 **TrueType 轮廓**；DroidSansFallback 无拉丁 → 全界面空白（零报错）；Noto CJK 是 CFF 用不了；可用方案 NotoSansSC 实例化 wght=500 + region 每行 192 字 + `overresolutionSize=66`
- [迁移到 Isaac Sim 6.2](isaac62-migration.md) — 5.1 被 10-20 的升级覆盖成 py312 torch prebundle 而报废；URDF 导入器两套 API；**mimic 必须剥 NewtonMimicAPI 否则夹爪把仿真带崩**；GroundPlane.set_world_pose 不生效；USD 限位存的是度
- [背景场景渲染开销](backdrop-scene-render-cost.md) — NuRec 扫描吃满 GPU：可见 15~17fps / 隐藏 42~45fps；分辨率/采样/反射/render_interval **全无效**；crop 运行时改不了（插件换成代理 prim）；唯一对策 `set_scene_visible`；加载后头一分钟只有半速
- [ROS humble 污染 py3.12 运行时](ros-env-python-pollution.md) — pink 扩展报 pinocchio 找不到子模块的真因；PYTHONPATH+LD_LIBRARY_PATH 两层，**/opt/ros/humble/lib 不能动**
- [STEP→USD HOOPS 导入验收](step-hoops-import.md) — headless 调 hoops_core 转 STEP；原型实例化导致 Traverse 数不到 Mesh；mm 双层 wrapper + 180° 翻转落地；pxr 先开 stage 会搞崩 World；Gf Matrix3d.SetRow 按列存坑；6 开口曲面=相机/电机外购件
- [L3中文插件与Isaac Lab批量采集](l3-isaaclab-batch.md) — 33任务、4环境66/66，RGB与合作停止；独立进度窗口/暂停刷新、按钮80/80读回；世界固定锚点与Lab3配置扫描坑，机构数据不是人形示教。
- [电柜实际名称、前置走位与四轮八驱](mobile-asset-approach-swerve.md) — 原生4转向+4滚轮、参考±90、到位停稳门控、90度分支与停车反扭矩、参考提速。
- [纯侧移与柜体净空纠正](pure-lateral-and-cabinet-clearance.md) — 禁止临时转车身代横移、停轮90对舵后斜坡、柜壳补碰撞/96覆盖、运输收臂与实时净空。
- [轮脚包络拦截与安全退出](wheel-foot-envelope-recovery.md) — 整轮高投影误挡3cm脚，当前无碰但回正真会碰；用户要求默认自动回退：停稳/真实几何复核/一次退出重试/停止不重启，手动退离明确未完成。
- [动作提速与面板对正](motion-speed-and-panel-facing.md) — 用户选择胸部垂直朝操作面；独立对正后固定朝向平移，首次机构误差0.78°通过；90°换轴10cm初轮19→13秒，近脚座仍慢。现场因阀门聊天独占暂停，显式锁定已验舵角的进一步优化仅离线，须配套恢复后验收。

- [统一阀门工作站与行走布局](unified-workcell-plugin.md) — 中文统一入口/GUI菜单、顶部仅执行动作不录制、三阀真实转动接入；可移动布局与固定台架分模式，尚无移动驻车拧阀门连续认证。
- [新场景走位按钮无反应](approach-startup-mixed-scene.md) — 禁用台架关节误入树导致空StopIteration；人物Capsule、厘米缩放与Trigger建模补齐。真实走到object_0、暂停后按压复位通过，最终到位停稳。
- [界面按钮渲染重入与闪退](gui-render-callback-crash.md) — 日志为RTX重复begin frame崩溃；L3按钮改主循环队列，真实app update内Widget点击后无内嵌play，走位/按压复测通过，不能以HTTP直调替代UI验证。
- [人形绿色按钮举臂后停止](button-arm-tracking-governor.md) — 第5轴10Nm饱和而目标持续前跑，原1.5秒等待误停；反馈约束插值、位置窗口停稳和明确失败记录，真实人形按压2.947mm并回撤通过。
- [按钮保持亮灭、当前位置复用与运动抖动](button-state-position-jitter.md) — 有效按压沿切换并消抖；当前位姿/实际停稳/净空复用，合适时0底盘指令；五次轨迹+连续调速+单臂速度前馈，高频抖动下降73%～95%，三轮真实人形亮灭切换通过。
- [已验证人形动作统一入口](verified-human-actions-unified.md) — 用户限定先接已验证动作：9入口/6接触资产；动力柜按钮/自由轴旋钮与3阀整合，台架模式明确；中央通道与0.8m停稳对正补齐完整绿色按钮长途流程，88项回归。
- [下把手旋钮与螺丝压板人形接触](lower-handle-and-plate-robot-contact.md) — 用户纠正抓下把而非圆盘；径向分件、稳定指垫TCP、预配置双Pad报告，真实两档往返与压板投退完成；新台架对象3/14、调试折叠、重夹零位修复、95回归。

- [语雀原生数采导图导入验收](yuque-mindmap-native-import.md) — 原生剪贴板修复白屏；初版108节点读回，紧凑版保留全部原内容并增加2个重点分组，字号20～32px、默认75%，保存刷新及原生导出验证。

- [H012 实扫工厂交互场景](h012-factory-interactive-scenes-20261118.md) — 飞华管廊、凯米拉罐区、嘉利合设备间的 3 套 USD；扫描近远景与相机遮挡复核、柜面锚点、手轮与门扇往返验收。
