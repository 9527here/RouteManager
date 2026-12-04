# RouteManager

**面向自研机器人的一站式工厂仿真配置、可达性验证与数据采集平台。**

以 **Isaac Sim 6.2 + Isaac Lab 3.0** 为底座，把真实机器人、工厂资产、任务验证、交互示教和批量采集接到一起，逐步实现 **Real → Sim → Real**。

```text
真实机器人与工厂任务 → 资产与参数配置 → 场景/控制接入 → 可达性与接触验证
        ↑                                             ↓
     真机反馈 ← 策略评估与部署 ← 训练 ← 示教与Isaac Lab批量采集
```

## 项目现状

当前重点是RM65六轴双臂轮式人形、CTAG2F120夹爪，以及电柜按钮、旋钮、压板和阀门。以下范围以各自验收记录为准，新增功能先在本机验证后发布。

| 方向 | 已有能力 | 仍需完成 |
|---|---|---|
| 场景与控制 | URDF/USD导入、预设、HTTP/ROS2、关节/夹爪/四轮八驱控制 | 统一机器路径与资产版本 |
| 可达性与操作 | FK/连续IK、全身几何与接触门控；H012 R4 自由底盘到原动力柜连续两次按键验收 | 其他移动工位的接触复验 |
| 并行采集 | L3机构33任务；4环境人形阀门真实接触、独立视觉随机化、RGB、实时画面和合作停止 | 更多人形任务、回合重置与更大规模吞吐 |
| 多方资源 | Pico/XRoboToolkit、SimPeople单人巡检、SimScene静态方案接入 | 人物避让/物理交互和更多任务覆盖 |
| 策略评测 | H012 单右臂双按钮、驻车整机 D3 储能旋钮，Arena 阶段评分、LeRobot／HTTP、配对报告 | D3 首批 2 条轨迹待人工复核，使用正式训练权重测量领域表现 |
| Real → Sim → Real | 已有控制语义和真机桥接基础 | 实物标定、领域策略训练和真机回验闭环 |

**机构直接施力数据、人形真实接触数据、几何可达和真机验收分别标记。** 机构Lab数据标为`fixture_effort`；新增人形阀门数据标为`robot_contact`。固定台架结果不代表自由底盘操作已通过。

**旧服务预设与接触数据的装配待修正（2026-11-11）**：用户确认左右机械臂肩部底座的接口面应朝机器人背后，旧仿真朝向不符。已有接触成功、可达性与采集验收只适用于旧装配版本。11-17独立H012组件交付已按官方RM65链核对安装、零位和关节方向，但尚未替换旧任务预设或迁移数据。旧数据保留，须完成映射、限位/碰撞/接触复验及受影响图像处理后，才能用于修正版模型或真机策略训练；见TODO的MODEL-01、DATA-04。

统一工作站、动力柜旋钮把手对轴、L3旋钮/压板接触及新增采集相关代码已合入 `main`，以代码快照同步至 GitHub/GitLab，需独立验收后发布。每周五北京时间 17:00 的自动同步统一以 `main` 为目标。已发布运行能力沿用11-03基线`38a780b`，文档/资产接入在11-05更新；旧阀门RL参考尚未学会拧阀门。

## 接入资产并启动

环境统一为 **Isaac Sim 6.2 / Python 3.12、Isaac Lab 3.0**。本机解释器是`/home/jy/micromamba/envs/isaacsim6.0/bin/python`，目录沿用旧名，实际已升级为6.2。

### 1. 连接外部资产库

从项目根执行：

```bash
python3 scripts/link_asset_library.py link --root /home/jy/datasets/vla_data
python3 scripts/link_asset_library.py status
```

建立的`third_party/vla_assets`链接由Git忽略，模型保留原位。其它机器把`--root`换成自己的资产目录，或设置`ROUTE_MANAGER_ASSET_ROOT`。脚本不复制模型、不覆盖已有不同入口，也不改当前配置和USD引用；这不是Git submodule。

| 资产层级 | 用途 |
|---|---|
| L0原始档案 | CAD、扫描、厂商原件，保留源数据 |
| L1制作资产 | URDF/网格、载体设备和操作资产，核对依赖、单位及参数 |
| L2仿真运行 | USD场景/机器人，检查相对引用、材质和物理 |
| L3前端展示 | GLB外观，需另做关节、碰撞与操作语义适配 |

源码`assets/`保存小型参数、来源清单和构建说明；完整模型在外部库，采集与验收产物在本机`outputs/`，均不混入源码提交。外部库及工具版本登记在`third_party/libraries.json`，不是自动安装器。

本机资产库的日常入口为 [vla_data/README](third_party/vla_assets/README.md)。[H012 当前运行版](third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/当前版本/README.md)为 R5。升降从最低位向上为 0–0.65 m，腰部从直立向前为 0–90°。R5 采用 R2 修订的 Gemini 305g 左右腕支架，提供整机与独立单右臂 USD、ROS2 设备桥 v2 和 `run.sh`。头部四路俯视 10°，胸部以 −5° 支架读数启动并采用实测手眼，双腕设为俯视 15°、640×480 标称内参。[七路安装角与光学外参](third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/当前版本/docs/七路相机安装角.json)。RMV01016 上支架 21.0 g，RMV01017 外侧下固定支架 25.4 g。每侧 J6 采用 428.11 g 仿真估值，已包含 121.37 g 的 CT119 转接法兰。[合成依据与惯量](third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/当前版本/docs/J6与CT119质量属性.json)。可根据旧拆件合重和新件名义质量做[换件差量核算](third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/J6换件差量核算.md)，或直接取得[总成质量属性](third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/当前版本/docs/J6质量属性获取.md)。头前、胸部和双腕按同一相机开关发布 RGB 与光轴深度（32FC1，米）。整机默认开启胸部和右腕，单右臂用 `bash run.sh --model right` 即可从右腕取图；整机原生滑块用 `bash run.sh --inspect`。CPU PhysX 为 240 Hz，ROS 域为 58。[本版验收](third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/当前版本/docs/validation_summary.json) · [七路启动画面](third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/当前版本/docs/七路相机初始视角.jpg)

11 月 18 日交付更新将 CTAG2F120 调到每只 1.5 kg，差额计入夹爪本体，惯量按本体质量比缩放。整机与单右臂均复验了逐体物性和 120 mm 开合。整机开启预测式连续碰撞检测后，原右臂截图姿态穿入峰值约 0.99 mm。

同日整机补齐了同臂非相邻、双臂之间和臂对机身附件的 1141 对自碰撞。截图折叠姿态由原生驱动接触阻挡，实际右第 2 连杆到第 5 连杆和腕部的净空为约 6.9 和 2.4 mm。双臂交叉、退回、升降和夹爪行程见[11 月 18 日原版验收](outputs/h012_self_collision_20261118/final/docs/arm_self_collision_validation.json)。

**Isaac Sim 中文搜资产。** 在普通 Isaac Sim 6.2 中打开 **仿真工具 → 中文资产搜索**，点搜索词框或 **中文输入**，在系统输入窗口用拼音选词，回车搜索。可以输入品牌、型号或用途，例如“智元 G2”“能观察电信号随时间变化的仪器”。所选库没有匹配时，窗口会显示其他已接入库的候选入口。在结果框选中资产，再点 **导入所选资产到当前场景**。在线 SimReady 首次导入时下载所选 USD 包；Genie 和 Oxford 读取本机文件。物体作为独立 USD 引用出现在场景树中，支持移动、撤销和重做。托管机器人会话中的静态背景继续走 Genie／SimScene 面板。换机器时，在扩展管理器添加本项目 `exts/` 目录并启用 `routemanager.asset_search`，保持项目资产路径可访问。

**中文资产库网站。** 执行 `./scripts/run_asset_library.sh`，打开 [本机资产库](http://127.0.0.1:18790/)。界面参考 SimReady，支持中文搜索、类别／来源／格式／层级筛选、真实 3D 预览与原文件路径查看。在 Isaac Sim 6.2 启用“中文资产搜索”扩展并暂停仿真后，可从网页导入当前编辑场景；也可从“仿真工具 → 中文资产库网站”打开。模型保持原位，网页只缓存派生预览。[配置与实现](asset_library/README.md)

### 2. 准备配置

新部署参照`config.example.json`准备`config.json`，填写`robot.presets`里的URDF/USD路径，核对地面高度、夹爪和关节命名；已有部署保留自己的配置。当前六轴RM65、旧七轴和单臂模型的姿态表不能混用。路径存在不等于该资产已完成物理适配或实物标定。

### 3. 启动服务并确认模型

```bash
./scripts/run.sh                    # GUI；先在这个终端保持运行

# 另一个终端：检查服务
curl -s http://127.0.0.1:18765/health

# 仅空会话执行一次；已有机器人则跳过
./scripts/load_scene.sh

# 读取实际关节，确认模型已加载
curl -s -X POST http://127.0.0.1:18765/execute \
  -H 'Content-Type: application/json' -d '{"action":"get_joint_names"}'
curl -s -X POST http://127.0.0.1:18765/execute \
  -H 'Content-Type: application/json' -d '{"action":"get_joint_positions"}'
```

`IDLE`表示服务空闲，是否已有机器人以关节反馈为准。同一会话只能加载一次机器人；任务忙时HTTP返回409，客户端等待重试。首次启动可能需1～3分钟。相机默认按需启用。

RouteManager无头启动用`HEADLESS=1 ./scripts/run.sh`；换环境用`ISAAC_PYTHON=/path/to/isaac/python ./scripts/run.sh`。脚本会隔离ROS Humble路径污染。**Lab 3.0**另需清除`DISPLAY`、省略可视化参数，不使用`--headless`。旧`bringup.sh`会重启并加载相机，一般任务使用上述入口。

## 常用任务

### 工厂布局与场景切换

打开工厂场景，选厂房和机位，点击「在 Isaac 中打开」。此后勾选「切换时同步 Isaac」，选下一个厂房即可在同一窗口切换。Isaac 顶部也有「工厂场景」菜单。在场景树展开 `/World/Factory` 可选择设备、平台、管段和建筑。编辑保存在该厂房的 `working.usda` 工作副本中。[打开工厂场景](http://127.0.0.1:18768/factory/)

**参考现场布局**有 11 个采集入口，包括飞华两层、凯米拉、嘉利合 B 区、上海巴斯夫两次采集、礼嘉、福州电力院及泉州三个采集版本。建筑、通道和设备使用独立资产按现场可见的位置关系搭建。现场原有的成排机柜区域留空。点「查看现场参考」可对照原始画面，也可单独打开原始 3DGS。两版使用各自适合查看布局的机位。所有场景的尺寸均为仿真设计值。

**独立设计**包括托盘仓储车间和机器人装配线。仓储区使用 NVIDIA 货架、托盘、叉车和手动托盘车。装配区按工件托盘转运布置滚筒段、定位台和 RM65 工位。网页列出参考资料，每个厂房的 `assets.json` 记录实际使用的资产、文件摘要及适用的授权。[NVIDIA 仓储环境](https://docs.isaacsim.omniverse.nvidia.com/latest/assets/usd_assets_environments.html) · [Bosch Rexroth TS 2plus](https://www.boschrexroth.com/en/us/rexrothi40/products/ts-2plus/)

每个场景只放一台指定的 GGD-D3 和一台原动力柜。选择「暂存双柜」能看到它们，正式柜位待定。「下载导航栅格」提供 0.05 m/像素的 Nav2 PGM 和 YAML。验收记录包括两柜模型、可见性、全场碰撞栅格、主通道路径及到临时原动力柜前的栅格路径。整机实走和 Btn05 接触验收在下方固定工位单独记录。[本机场景目录](outputs/factory_layouts) · [已发布清单](outputs/factory_layouts/catalog.json)

```bash
./scripts/run_factory_scans.sh list
./scripts/run_factory_scans.sh view kemira editable overview
./scripts/run_factory_scans.sh view kemira reference aisle
./scripts/run_factory_scans.sh view robot_assembly editable cabinets
```

### 礼嘉原始 3DGS 实景评测

礼嘉另有使用完整原始 NuRec 的工位。网页显示原生 Isaac 画面、D3 的两套坐标、连续两次按放和事件记录。工厂目录选「礼嘉」后可进入「礼嘉 3DGS 实景测评」。[礼嘉实景工作台](http://127.0.0.1:18768/factory/lijia-3dgs)

原动力柜 `cab_01` 位于 map 原点。GGD-D3 的设备 ID 为 `d3_01`，USD 根原点在 **(0.050, 1.550, 0.000) 米**，四元数 xyzw 为 **(0, 0, 0, 1)**，柜门朝 +X。换算到礼嘉原始扫描系为 **(−29.460, −8.660, −0.177) 米**。坐标取柜体根，原动力柜 Btn05 是本工位的评分构件。工作区的 5 cm 导航栅格包含两台柜；未知区保留。[坐标文件](outputs/lijia_3dgs_eval/d3_pose.json) · [栅格包](outputs/lijia_3dgs_eval/ros_map.zip)

```bash
./scripts/run_lijia_3dgs.sh start
curl 'http://127.0.0.1:18774/sim/ground_truth?object_ids=d3_01'
./scripts/run_lijia_3dgs.sh accept
```

完整传感器实例采用 ROS 2 Humble 域 177 和 HTTP 18774。网页演示使用域 178、HTTP 18775，优先绘制桌面视口。模型快照从同一次 H012 R4 发布包提取。原始高斯提供外观，四路深度将同光心对实扫表面的光轴 Z 与动态机器人、柜体的 RTX Z 取近值。雷达使用一层地坪与实扫碰撞表面。发布包中含完整高斯、USD、URDF、相对网格、接口启动器及复验记录。[场景 USD](outputs/lijia_3dgs_eval/lijia_h012.usda) · [交付包](outputs/lijia_3dgs_eval/礼嘉3DGS_H012双柜评测场景.zip)

接收方可在解压目录运行 `python demo.py --check-interfaces`，读取 D3 位姿，复验传感器，并用种子 42 检查原动力柜 Btn05 的两次按放。已收到原场景的同事只需追加小补充包。[完整演示包](outputs/lijia_3dgs_eval/收包演示/礼嘉3DGS_H012双柜评测场景_含Demo.zip) · [补充包](outputs/lijia_3dgs_eval/收包演示/礼嘉收包Demo_补充.zip) · [收包用法和需求对照](power_eval/lijia/receiver/收包演示.md)

当前服务器评测工位使用礼嘉可编辑工厂与 GGD_D3_1201，机器人、ROS 和网页共享一台 H012。HTTP 18804、ROS 域 181、Fast DDS TCP 18805。独立进程按订阅渲染机载相机，图像和反馈使用曝光时刻的物理时间戳。七路机载相机按原比例渲染到 1080 行，头部四路为 1728×1080，胸前与双腕为 1440×1080。网页可切换现场与右腕，默认暂停。服务器旧工位的对照数据见[异步发布实测](outputs/lijia_factory_eval/async_ab_20261127_3uQ3dL/异步发布实测.md)及[持续与按需四轮实测](outputs/lijia_factory_eval/two_camera_20261130_UIqeJ8/礼嘉双视角评测.md)。[当前网页](http://10.10.10.9:18806/) · [D3 用户端说明](docs/礼嘉D3按需收图.md) · [下载 Agent 客户端](http://10.10.10.9:18804/sim/agent.zip)

礼嘉正式工位的 ROS TF 树以 `base_link` 为根，动态 `/tf` 使用 Reliable、Volatile。底盘在 `map` 系的仿真真值由 `GET /sim/ground_truth` 的 `robot_pose` 提供给评测端。

礼嘉原始 3DGS 的七路相机默认各自渲染。胸前与双腕共用一个渲染图集时，同帧与按钮事件通过，但厂房背景和腕部深度出现明显偏差。独立产品集中读回保留了画面。本次网页 FPS 依次为原版 1.52、图集 1.54、独立产品集中读回 1.49。[同姿态图像和种子 42 三组实测](outputs/lijia_3dgs_eval/verification/tiled_rgbd_20261127_Ywxiba/三路RGBD对照.md)

[可转发的礼嘉用户端接口说明（内含双按客户端）](outputs/lijia_3dgs_eval/礼嘉H012用户端接口说明.html) · [Agent 精简接口](docs/礼嘉H012_Agent精简接口.md) · [Agent 工具转发包](outputs/lijia_3dgs_eval/礼嘉H012_Agent接口包.zip)

### 原动力柜 Btn05 操作验证

在[现场演示](http://127.0.0.1:18768/factory/demo)点「打开 Isaac Sim」，再点「连续按两次 Btn05」。H012 以连续逆运动学参考轨迹驱动右手。首次有效按压点亮按钮自身的绿灯，松手保持，第二次按压熄灭。网页读取原生视口、灯态和本轮四条按放记录。演示按需关闭机载相机，完整外部接口另有七路相机。

操作基准工位沿用原动力柜已验操作点，旁边仅保留暂存的 GGD-D3。两柜中的机械关节、材质和标牌来自各自的源 USD。按现场布局搭建的各厂房另有导航栅格，正式操作位待选定。

```bash
./scripts/run_btn05_demo.sh
./scripts/run_factory_eval.sh view --directory outputs/factory_nav_power
```

[双柜基准与历史回合](http://127.0.0.1:18768/factory/operations) · [双柜工位 USD](outputs/factory_nav_power/power_cabinet.usda) · [基准工位栅格](outputs/factory_nav_power/ros_map.zip)

### ROS 2 Humble 外部测评接口

统一接口使用独立的 H012 R4 工厂实例。外部程序可以发布底盘、升降、头部和右臂指令，持续收取七路 RGB、四路深度、前后点云及 TF。用 HTTP 重置回合和读取原动力柜的按钮状态、按压与释放事件。

```bash
./scripts/run_unified_sim.sh --domain 174 --port 18771 --output outputs/unified_demo
# 在另一个终端用固定种子从外部连续按两次 Btn05
./scripts/run_unified_client.sh accept_btn05 --seed 42 \
  --interfaces outputs/unified_demo/interfaces.json --output outputs/unified_demo_test
```

[接口、布置和启停说明](docs/H012统一仿真接口.md) · [本机当前状态](http://127.0.0.1:18771/sim/status) · [查看原动力柜与本轮事件](http://127.0.0.1:18771/sim/ground_truth?object_ids=cab_01)

### 电力操作统一评测

日常测评使用服务器工位。打开 **仿真工具 → 电力操作评测** 即可进入浏览器。下方本机工作台和命令记录的是独立开发工具。[服务器测评入口](http://10.10.10.9:18804/)

```bash
# 默认运行四个按钮任务，每项十个种子、每种子两次，共 80 回合
./scripts/run_power_eval.sh run --output outputs/power_eval/my_baseline
```

首版使用固定台架上的 H012 单右臂 RM65、CTAG2F120 和红绿自复位按钮。可测试单钮、两种顺序、五类中文指令，以及固定、六面图片、三维工厂背景。工作台支持参考脚本、误按和静止负对照、HTTP 策略与本地 LeRobot checkpoint。选择批次可查看物理行程、实际接触、回位、成功率、受扰后的自主恢复率与延迟，并对完整批次做配对比较。运行清单、逐回合 JSON 和独立 HTML 报告在 `outputs/power_eval/`。[评分、模型接入与实验契约](docs/电力操作评测契约.md)

[评测首页](http://127.0.0.1:18768/)先选任务。可以搜索动作、型号、批次或策略，点击任务进入配置，点击批次标题打开实测报告。

[台架按钮](http://127.0.0.1:18768/buttons)配置时可在「台架取景」切换前视和腕部，放大查看所选背景最近保存的初态帧。「本次评测计划」随任务、指令、种子和重复次数实时更新。批次列表可按标识或策略搜索，报告内可按回合、指令或结果筛选证据。

任务库里的 [D3 旋钮](http://127.0.0.1:18768/d3) 使用 H012 驻车整机、右手和 D3 原生 026 储能开关。选择「仿真评测」可看双指带载转角、退出净空和 018 储能灯。「轨迹采集」默认安排两个采集种子，柜体定版后先复验正例和静止对照，再按 HDF5 5.0.0 封存。批次页支持停止；采集报告可打开胸腕视频、关节与夹爪同步回放并导出人工区间标注。三维回放和数据布局见[旋钮采集与回放](docs/电力操作评测契约.md#d3-储能旋钮)。

[D3 026 的首个实训 ACT 模型](outputs/training/d3_026_act_wrist_v1/README.md)使用右腕图像、右臂关节和夹爪开口。运行 `./outputs/training/d3_026_act_wrist_v1/evaluate.sh` 可在采集时封存的柜体上复测。[三种子实测报告](outputs/power_eval/d3_026_act_wrist_v1_archived/report.html)

开启 RGB 的新评测会为网页保存 1280×720 的腕部参考图，点图可看原始像素。按钮页保存首回合初态，D3 页可切换初态和终态。

### VR双手示教

启动XRoboToolkit PC Service，在PICO中连接电脑并打开Head/Controller Tracking及Send。工作站点击 **VR 双手示教** → **连接手柄输入**；看到新鲜头显/手柄数据后，松开双侧握把，点击 **对齐朝向并接管**。侧握控制对应手臂的相对平移和转动，食指扳机调节夹爪；松开保持，B键停止。示教期间先暂停接管再进行底盘走位。

面板可独立开始、保存或丢弃 HDF5 5.0.0 录制。停控或手柄冻结后继续记录可用观测，RGB 按需开启，任务结果默认未知。6.2原生回放已验证双臂/夹爪和冻结停控，真实头显尚待在线联调；依赖、数据与边界见[VR示教说明](scripts/teleop/README.md)。

### 电柜交互

工作站采集区提供“随机背景／光照预览”“按当前种子预览”和“恢复外观”。资源池含 **37类NVIDIA官方网格资产**，可组成装配、仓储、输送分拣、包装、周转物流、配电检修6类背景；同一场景也随种子变化设备组合与布局。**地面默认参与随机化**，可选混凝土、环氧、地砖和通道标线。主照明为顶部9盏矩形灯，向下照射、较亮且色温小幅变化，预览时屏蔽视口默认太阳光。机器人、操作目标、地面碰撞和物理材质保持不变。

首次运行`python3 scripts/factory_backgrounds.py fetch`缓存模型及必要贴图，之后预览不联网、不解码本机工厂扫描。按当前采集相机视野为设备寻找安全位置，货架整组筛选、箱体保留支撑；预览不启动动作或采集。满意后直接采集，或勾选每回合重新随机；移动相机后重新预览。来源、hash、种子、实际布局、地面与灯光参数随回合保存。

GUI顶部菜单 **仿真工具 → 操作与采集工作站** 可随时打开总面板；**仿真工具 → VR示教与录制** 打开手动示教窗口。已有机构工位时，可用 **仿真工具 → 机构操作面板** 重开对应面板。随机化设置默认收起，采集按钮和下方动作区保持可见。

终端备用入口：

```bash
python3 scripts/workcell_plugin.py install
```

这条命令只重开统一窗口。顶部“人形操作与数据采集”选择动作、切换所需场景后，点击 **仅执行所选动作（不录制）** 即可观看机器人动作；点击 **开始采集** 则执行并保存状态和可选RGB。单独执行沿用当前背景，不自动重新随机化；模式不符时提示先准备场景。“VR双手示教”内另有手动示教录制。下方仍保留已验证人形动作快捷按钮，以及“按钮／旋钮／压板：机构直接操作面板”。界面空间不足时先收起“随机化设置”，再滚动查看下方动作。

操作顺序为：**准备操作场景 → 随机背景/地面/灯光 → 开始采集**。切换场景会重置初态和背景。选定对象后执行对应动作，区分“机构直接操作”和“人形接触”，以实际行程、转角、接触与退出结果判断完成。机构型号、档位语义、阻力等工程参考值仍待实测。旧`setup_cabinet_actions.py`用于空服务搭建或已有L3工位重开，不适合作为任意已有机器人场景的通用插件加载器。

### 工厂阀门烟雾

正常启动Isaac Sim 6.2，点击 **仿真工具 → 工厂阀门烟雾**，即可打开厂房、阀门1和中文控制面板，并开始播放。本机已安装扩展并设置自动加载，无需手动运行脚本或启用Python Server。

面板提供 **分闸（冒烟）／合闸（消烟）／停止转动** 和 **阀门近景／工厂全景**。烟量由真实物理阀位驱动，周围与车间烟层逐步弥漫，合闸后自然消散。0°／90°为演示参考映射。扩展位于[`exts/routemanager.valve_smoke`](exts/routemanager.valve_smoke/README.md)，旧的`scripts/valve_smoke_demo.py`已迁入扩展。

菜单重复打开会复用已有联动场景；切换其它场景前会备份未保存层。此入口使用独立的Isaac Sim GUI，当前由RouteManager机器人服务管理的场景会拒绝外部替换。换机安装方法及数据依赖见扩展说明。

### 阀门可达性与接触验证

前提是已有匹配的RM65/CTAG2F120与固定台架阀门。先采现场反馈，再离线规划，每次使用新的输出目录：

```bash
python3 scripts/valve_operation.py capture --output outputs/valve/new_capture
python3 scripts/valve_operation.py plan \
  --snapshot outputs/valve/new_capture/snapshot.json \
  --output outputs/valve/new_plan
```

检查模型身份、真实轴、TCP与完整路径。下面预检/执行只用于已驻车的匹配台架；`--audit-static-assembly`审计既有不变装配重叠，保留碰撞检查，不代表全局无碰撞。

```bash
python3 scripts/valve_operation.py preflight --audit-static-assembly
python3 scripts/valve_operation.py run --audit-static-assembly --angle 90 \
  --output outputs/valve/new_run

# 另一个终端查看或合作停止同一运行
python3 scripts/valve_operation.py status --output outputs/valve/new_run
python3 scripts/valve_operation.py stop --output outputs/valve/new_run
```

运行器会重新采样并预检：悬停和下降期间保持夹爪全开，到抓取位置后才闭合；转动后快速张开，确认实际开口及指垫脱离后再抬起。稳定、双侧承载、实际转动、滑移和退出均通过才判成功。离线假设底盘平移/升降不会让机器人自动到位。走位前收臂并查全身净空，操作时核对位置、胸部朝向与停稳；纯横移保持`wz=0`。用户停止后不自动恢复，不能删除STOP文件强续失败动作。

## Isaac Lab批量采集

### 人形阀门真实接触

GUI顶部 **仿真工具 → 人形阀门批量采集 → 开始4环境人形采集**。每个环境都有完整的RM65双臂整机、CTAG2F120和阀门1，沿用已验证的固定台架条件：全开下降、夹爪双指实际承载、接触转动90°、张开停稳并脱离、退出。阀门轮轴保持无驱动。四宫格显示各环境的人形与阀门，以及阶段、实际转角和双指承载；当前桌面场景保留。

首版支持1～4环境、每环境1回合；GUI固定4环境。**只启动1个Isaac Lab采集进程，四套环境共用物理时钟**；桌面Isaac Sim负责插件交互和看图，保留原场景。状态、指令目标和接触以240Hz保存；训练RGB默认开启，30Hz保存并记录对应状态索引。四路相机使用一个平铺渲染产品；预览复用训练成像，最多约4Hz刷新。停止会保留中断回合并标记，原任务不会自动恢复。首次启动只在项目`outputs/dependencies/`准备固定版本的协作调度依赖，不替换Isaac环境的其它包。

GUI默认开启**独立随机背景／地面／顶部灯光**，输入主种子即可复现。各环境派生独立子种子，分层选择不同NVIDIA工厂模块背景和地坪样式，分别采样顶部9盏工厂灯的位置、向下倾角、较亮强度及5000～6200K色温。灯光/阴影通过链接限定本环境；机器人、阀门、任务目标与物理参数保留。资产来源/hash、实际布局、地坪纹理和灯光读回值随回合保存。背景在物理初始化前准备，不在执行中切换；仅使用已缓存的官方网格资源。

首轮CPU优化已把旧四环境约154秒降至约60秒，包括共享当前步反馈、经每步隔离证明后保留各环境完整96机器人碰撞体的局部检查、平铺成像及无损LZF落盘。更多任务、连续重置和更大规模仍在TODO，规模收益按“合格且有差异的回合数/分钟”判断。

**GPU模式已接入并独立验收，但本机4环境仍以CPU更快。** 在窗口勾选“GPU物理＋GPU批量控制”可切换：GPU PhysX、原生CUDA接触缓冲、融合Warp TCP雅可比/DLS及`N×50`批量目标下发，四套仍共用一个进程和时钟。整段GPU生成轨迹在动前完整扫掠，运行中每个240Hz子步保留实测全身几何门控；几何审计和落盘仍在CPU。GPU后端不支持CCD，明确禁用并重新验收；源机器人/阀门、质量/惯量、摩擦、增益、限位及接触门槛保留。GPU松爪按实际阀轴角速度补偿单指卸载的切向运动，之后快开并证明全开停稳/脱离。

最新同配置对照各2次，原桌面视口渲染暂停、实时四宫格保留；以下仅为采集运行时间，不含准备/启动/预热：

| 模式 | 1环境（1回合） | 4环境（共4回合） | 4环境合格回合/分钟 |
|---|---:|---:|---:|
| CPU物理与原控制器 | 14.8秒 | 55.7秒 | 4.31 |
| GPU物理与CUDA批量控制 | 34.8秒 | 73.8秒 | 3.25 |

GPU四环境相对GPU单环境的吞吐为1.89倍，但比CPU四环境低24.5%；尚未实时。CUDA IK计算约0.1秒/批，GPU物理同步、完整几何审计和成像仍是主要开销，因此GUI默认保留CPU，GPU作为显式选项。可勾选“采集时暂停原视口渲染”，仅暂停原视口刷新，保留原物理和实时四宫格，结束自动恢复。完整计时/原生执行证据在本机`outputs/humanoid_valve_gpu_20261110/comparison.json`；更大规模尚未验收，不能用CUDA配置名推断提速。

```bash
./scripts/collect_humanoid_valve_isaaclab.sh --num-envs 4 --episodes 1 \
  --rgb --preview --seed 20261110 --output outputs/humanoid_valve_lab/new_batch

/path/to/isaac/python scripts/validate_humanoid_valve_dataset.py \
  outputs/humanoid_valve_lab/new_batch
/path/to/isaac/python scripts/validate_humanoid_valve_visuals.py \
  outputs/humanoid_valve_lab/new_batch
```

对照单环境时把`--num-envs`改为`1`并使用新目录；相同主种子的环境0保持同一背景/地坪/灯光配置。`--no-randomize-visuals`可关闭视觉随机化。`timing.json`分别记录资产准备、启动/克隆/预热及采集运行耗时；含启动和仅运行的吞吐分别比较。

GPU使用同一个入口，显式加`--device cuda:0 --controller gpu`；CPU默认兼容旧脚本。GPU批次另运行`/path/to/isaac/python scripts/validate_humanoid_valve_gpu.py <批次目录>`，核对实际GPU物理标志、CUDA缓冲、批量下发计数、完整轨迹扫掠，并用HDF5记录的原生全身位姿做独立CPU精确几何复核。

基线输入为本机已验`bench.usdc`、阀门1验收快照及其匹配URDF；来源/hash随批保存，缺输入或URDF变化时明确拒绝。新批次每环境提交一条 `robot_ros.episode_hdf5` 5.0.0 源轨迹。原始反馈和最终下发按各自的主机接收时间建流，30 FPS 完整回放按源索引关联 MP4。批次物理验收文件 `assets/valve_physics.h5` 保存同一子步的 50 DOF 前后状态、驱动寄存器读回、底盘位姿、轮轴转角、接触冲量、阶段和渲染对应关系。旧 `humanoid_valve_contact_v1` 批次仍可按原版读回。可视位姿来自同帧PhysX反馈，并核对物理/可视指垫及下降时手部图像变化，防止冻结画面混入训练。全开接近、双指承载、实际角度、脱离、时间对齐及无关关节目标都独立读回检查。首版先保证行为与证据，更多阀门/任务、连续重置和规模吞吐继续列入TODO。

### 机构直接操作

准备好L3机构USD、参考参数和Lab环境后，先用2～4环境验证，再扩大规模。这个入口直接对机构施力，数据与上述人形批采分别标记。批采使用独立进程，不接管桌面机器人：

GUI在 **机构操作面板 → Isaac Lab 机构批量采集（无机器人接触） → 开始批量采集** 启动。默认勾选 **显示多环境实时画面**，会在现有GUI弹出实时四宫格，监看前4个环境的真实相机图像、当前任务和实际反馈；更多环境仍继续并行采集。预览约每秒更新4次，与 **保存彩色图像** 独立，未勾选保存RGB时不会把预览图像写入训练HDF5。关闭预览开关后启动的批次可减少渲染开销。

采集仍由独立无头环境运行，当前桌面机器人保持原场景。另有 **Isaac Lab 批量采集进度** 窗口，显示回合进度，可停止保存、打开数据目录或查看日志。“查看实时画面”和“查看采集进度”可重新打开窗口；桌面暂停时也会刷新。采集结束后明确显示最后一帧。想看当前机器人的单次动作，使用工作站“仅执行所选动作（不录制）”。

```bash
./scripts/collect_l3_isaaclab.sh --num-envs 4 --episodes 2 \
  --tasks all --output outputs/l3_dataset/new_batch

# 生成实时监看文件；GUI启动的批次会自动显示，与--rgb分别控制
./scripts/collect_l3_isaaclab.sh --num-envs 4 --episodes 1 \
  --tasks selector --preview --output outputs/l3_dataset/new_preview_batch

# 需要图像时另建一批
./scripts/collect_l3_isaaclab.sh --num-envs 2 --episodes 1 \
  --tasks button --rgb --output outputs/l3_dataset/new_rgb_batch

/path/to/isaac/python scripts/validate_l3_dataset.py \
  outputs/l3_dataset/new_batch --require-all-tasks
```

15件机构对应33个任务，标记`execution_mode=fixture_effort`、`robot_contact_demonstration=false`。每批新建目录，保留成功、失败和中断；`STOP`支持合作停止并保存。

| 产物 | 检查内容 |
|---|---|
| `manifest.json` | 任务/模型身份、资产hash、单位、种子、初态/目标与执行模式 |
| `clone_validation.json` | 各环境固定根的位置一致性 |
| `episodes.h5` | 状态、控制、时间、阶段及终态 |
| `summary.json` / `validation.json` | 回合结果与独立行为/完整性验收 |
| RGB与相机参数 | 实际有效图像、内外参和状态时间对齐 |

控制240Hz、保存30Hz及额外终止帧；一条`q/qd/effort → next_q/next_qd`对应同一个240Hz子步，不是相邻30Hz保存记录。桌面新增接触动作不会改变旧数据的执行模式，画面中出现人形也不能重标为人形示教。


## 外部资源

| 资源 | 在本项目中的作用 |
|---|---|
| ROS2 | 优先用Isaac 6.2自带py312绑定的`setup_ros2_contract`；独立py3.10中继仅作兜底，两者互斥 |
| Pico / XRoboToolkit | 交互遥操作；先验证真实SDK输入，再验证映射、IK目标和实际末端 |
| SimPeople | 附着既有会话的原生单人巡检；已附着会话可用`python3 scripts/simpeople_patrol.py status`检查 |
| SimScene | 资产发现、缓存、测量和静态视觉层附着，禁用独立仿真worker；不替代可操作机构迁移 |
| Oxford机构 | 固定版本来源与迁移参数已登记；保持原始来源和许可 |

人物巡检不等于人体接触/机器人避让已通过。SimScene在暂停、无任务且场景身份/版本匹配时导入静态视觉方案，物理API、相机和活动灯会拒绝；当前姿态的布局检查不代表未来轨迹安全。

## 开发与排错

```text
核心Python模块 / ros2_bridge/  服务、控制与运动学
scripts/ / tests/             任务、转换、采集与离线回归
exts/                        Isaac Sim原生菜单扩展（工厂阀门烟雾）
assets/ / third_party/        参数、来源与外部资产入口
docs/ / memory/               详细契约与有日期的工程记录
outputs/                      本机数据和验收证据，Git忽略
```

离线回归不启动Kit，缺少未分发模型输入时会明确跳过；输入齐备时可增加`ROUTE_MANAGER_REQUIRE_MODEL_TESTS=1`禁止跳过：

```bash
env -u PYTHONPATH -u LD_LIBRARY_PATH /path/to/isaac/python \
  -m unittest discover -s tests -p 'test_*.py'
```

启动/导入失败先查解释器和ROS路径；无动作先查409、STOP及预检结果；资产异常先查相对依赖、单位和材质。物理view失效时暂停检查，不继续读旧view或随意reset。离线回归通过后，动作/UI仍须在真实Kit中验反馈与取消路径，数据另做独立读回。

后续工作保留在[TODO](TODO.md)，按稳定ID记录验收条件。**项目现状和常用教程只维护本页。**

<details>
<summary>需要查接口、完整数据契约或历史证据时展开</summary>

- [专题参考与历史索引](docs/README.md)：接口、任务、集成及旧试验原文；普通使用无需先读。
- [源码资产与旧包恢复](assets/README.md)：旧资源包hash与恢复命令。
- [目录与文档维护约定](docs/项目目录与文件管理.md)：源码/产物边界与归档规则。
- [Agent工程约束](AGENTS.md)：初始化、主线程、控制与物理边界。

当前代码另有[人形操作单回合数采](docs/人形操作数采.md)：桌面服务启动后，在工作站窗口顶部选择动作、切换所需场景，然后点击“开始采集”；可选第三人称画面、停止、打开结果目录与导出整条源轨迹。桌面、VR 和 Lab 人形阀门均使用 HDF5 5.0.0。数据集入口为 `dataset.json` 和 `manifests/episodes.jsonl`。旧台架夹爪最终下发单位为弧度，默认训练布局所需的米制目标缺失，相关源轨迹仍可完整回放。历史实测还包含阀门2及绿色按钮；真机标定、曝光同步和 LeRobot 训练导出仍待验收。

数采面板的 **Genie／SimScene 资产库（高级，可选）** 可调用本机已登录的 Codex 选择 Genie 库内物体，转为 SimScene 可逐物体编辑的场景方案；预览并应用后，选择 SimScene 背景进行回合随机化。先准备操作场景，再生成/编辑并应用背景；场景重置后需要重新应用。方案版本、资产来源和实际随机值随回合保存；[范围与接口](docs/Genie数采集成.md)。

</details>

代码采用[MIT许可证](LICENSE)，第三方工具和资产遵循各自来源与许可。
