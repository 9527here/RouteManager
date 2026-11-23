# 人形批采首轮加速与独立视觉域（2026-11-10）

## 用户范围

用户授权先优化四环境速度，再迁入每环境独立背景/地面/顶部工厂灯光，机器人和阀门保留，实时画面保留；完成后与单环境同配对照。用户把四环境理解为四个独立进程：实际一直是一个Lab进程、一个共享物理时钟、四套克隆；另一个既有桌面Isaac Sim仅供交互/监看且原场景保留。CPU USD准备子进程不是仿真器。

## 根因与改动

- 原四环境控制器各捕获397形状、重复组装其它环境的反馈，Python协作控制没有自动矢量化。新增`humanoid_valve_lab_scope.BatchIsolation`：环境间距16米，对所有可见/隐藏/guide/instance-proxy CollisionAPI计算保守刚体球包络；每物理步检查各环境XY边界、全局USD notice检查尺寸/拓扑/约束。证明隔离后，`ValveSafety`和`FeedbackReader`仅保留本环境全部形状及共享地面。最终全场397、每局部100、每机96，256原生刚体，最小边界净空6.139433米。没有删碰撞体或放宽阈值。
- **普通stage.Traverse会漏instance proxies**；最初诊断包络只数到121，虽原窄相仍覆盖96，但不足以支持隔离证明。最终必须用`Usd.PrimRange.Stage(...,Usd.TraverseInstanceProxies())`，BBox包含guide并忽略visibility；独立validator交叉核对全场/各局部/每机数量。旧中间试验仅作诊断，不能作为最终隔离验收。
- 控制与录制共享同一个`FeedbackReader`；同物理tick复用实际q/pose/contact组装结果，USD guard与native view仍逐次检查，cmd_positions始终即时读native target，避免隐藏本步新命令。桌面默认路径不启用这个Lab专用缓存；共享reader由recorder统一关闭。
- 训练RGB开启时，预览复用同次采样，不再墙钟4Hz额外触发四路成像。`PreviewCameras(tiled=True)`使用Lab官方同一`rep.create.render_product_tiled`接口，四相机一个RP；行优先解包每格480×360，K/world_matrix不变。旧机构默认separate路径保留。原生SDK→USDRT视觉桥和每帧无物理变化校验继续保留；不重建Hydra。
- HDF5压缩从gzip改为无损LZF，RGB以单帧chunk保存；仍240Hz状态/接触、30Hz RGB、索引严格对齐与终帧去重。
- 默认GroundPlane远程URL在新启动中阻塞OmniClient.stat。现在使用仓库小型`assets/humanoid_valve_lab/ground.usda`，保留Z=0无限Plane与1/1/0物理材质，无远程地面依赖；视觉地坪独立。

## 视觉随机化

`humanoid_valve_lab_visuals.py`在独立CPU USD准备阶段复用已有NVIDIA资产缓存/整组支撑与视野安全布局算法，仿真启动后、reset前挂载。默认开启`--randomize-visuals`，主种子20261110，可用`--no-randomize-visuals`关闭。主种子分层选场景/地坪，环境子种子独立控制布局、纹理、顶部9灯位置/向下倾角/强度/5000～6200K；光照/阴影通过UsdLux lightLink/shadowLink仅包含本环境根，Dome低强度填充。机器人/阀门/相机和物理不随机，Workcell全属性/关系签名前后相同；视觉树拒绝Physics/Physx/Newton API。

该种子4套：输送分拣/tiles，周转物流/concrete，仓储货架/marked，装配车间/epoxy；分别14/15/39/14个模块、各9灯。保存实际原生灯位置/方向/强度/色温/链接、背景与纹理hash、主/子种子到manifest和每回合HDF5 metadata。`validate_humanoid_valve_visuals.py`独立核对采样复现、物理不变、相机固定、文件hash、原生灯读回及真实图像差异。相同主种子的环境0在1/4配置相同。背景在回合中保持，不带入本机扫描/NuRec。

GUI`仿真工具→人形阀门批量采集`默认RGB/预览/随机化开启，主种子可编辑；明确“1个Lab进程、4个隔离环境”。只启动子进程/写STOP/读文件，不碰桌面World。

## 最终证据与重复对照

根`outputs/humanoid_valve_speed_20261110/`，`comparison.json`与`datasets.json`为入口。两种配置各2次顺序测量，CPU PhysX/TGS/CCD240Hz、480×360 RGB30Hz、实时预览和随机化均开启，RTX A5000/i7-14650HX，同一桌面PID894792保留；非独占硬件基准，没有GPU帧延迟测量。

| 配置 | 运行阶段均值 | 含准备/启动/克隆/预热 | 运行合格回合/分钟 | 含启动回合/分钟 |
|---|---:|---:|---:|---:|
| 1环境×1回合 | 16.396秒 | 26.345秒 | 3.659 | 2.277 |
| 4环境×1回合 | 59.989秒 | 72.430秒 | 4.001 | 3.314 |

运行吞吐高9.33%，含启动高45.49%；相对旧无随机化四环境153.655秒，自身快2.561倍。每环境仍仅4.433仿真秒，四环境实时率0.0739，尚未实时。不能把启动摊销算成纯物理并行加速，也不能宣称4倍吞吐。

- 对照路径：`final_one_03/04`、`final_four_03`和`gui_runs/人形阀门_20261110_103259_168811`，均通过接触/时间/可视指垫/图像运动/独立视觉/397全覆盖校验。
- 最终合格训练批为上述GUI路径：4/4，实转90.0624/90.0503/90.0674/90.0285°，每环境1064状态/133RGB和332步转动双指正承载，共4256/532；base drift最大2.086e-7米，可视/物理指垫误差0，下降图像变化41.1%～56.7%。`accepted_contact.jpg/json`取自HDF5正双指承载的turn帧，不是回放或生成图。
- 停止：`stop_runs/人形阀门_20261110_103516_842898`，在实际预览动作帧点击停止Widget，4个中断回合各120状态/15RGB，共480/60；success=false、cancelled=true，STOP保留，--allow-interrupted与视觉校验通过；没有自动恢复。
- `gui_install/gui_start/gui_stop_start/gui_stop/gui_finish.json`：真实app更新事件调用Widget，原桌面13组native参数/状态和回调物理时钟保持；开始时World.play调用0。最后恢复显示合格批次最后一帧，输出父目录恢复标准episodes路径，seed20261110；`final_gui.png`。
- 原阀门108回归、新增/原人形批采11回归、相关预览/进度/工作站16回归通过，语法与git diff --check通过。

## 边界

固定台架阀门1、每环境1回合、1～4环境。CPU PhysX和逐套Python IK/扫掠/安全状态机仍是主要成本；物理参数、接触门槛未变，没有RL/真机验收。连续重置、更大规模、GPU控制/物理、初态和任务变化继续待办。代码本机未提交/推送，保留全部失败和中间诊断产物。
