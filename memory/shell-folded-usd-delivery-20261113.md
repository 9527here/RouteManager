# 参考图下垂前伸姿态与内嵌USD交付（2026-11-13）

> 同日后续格兰头核对：当前交付的夹爪本体简化STL不包含厂家M10格兰头/短线。此前把局部+Y特征当作实际插口的识别证据不足，因此下文“插口背离相机”只保留为装配目标，不应当作实物接口朝向已验收。完整CAD与实机方向待对齐，见[格兰头与方向修正](ctag-gland-orientation-20261113.md)；本次仅核对，交付文件未修改。

## 用户要求与最新交付

用户给侧面图，要求保持图中姿态并保存、分别导出整体和双臂。仅改变姿态，沿用此前灰色机身/白臂腕/黑双指、新部位命名、原生PhysX联动及相机；没有恢复图片中的红色机身涂装。

最新四个独立单文件在`outputs/humanoid_folded_20261113/export/`：

- `humanoid_folded.usd`：整机，58刚体/49DOF/22条native mimic/11 Camera prim（7逻辑路）。
- `dual_arms_folded.usd`：双臂组合，包含真实躯干肩座作为共同载体，45刚体/36DOF/22 mimic/4 Camera prim（双腕）。
- `left_arm_folded.usd`、`right_arm_folded.usd`：各22刚体/18DOF/11 mimic/2 Camera prim（本侧RGB/Depth）。

ZIP：`outputs/humanoid_folded_20261113/humanoid_folded_usd_20261113.zip`，约34.85MiB，含4个USD、中文使用说明、验证结果和4张预览。**没有运行所需的外部网格、纹理、USD层或JSON依赖**。清单与原生反馈保留于`validation/export_manifest.json`、`validation/reopened_verified/`，未放三个侧车JSON进交付。

旧文件/原始源资产保留；当前18765服务也暂停在这个新姿态，所有10个Sensor产品更新停用，仅当前视口按30FPS轻量预览。根部仍固定世界；独立臂保留整机侧装朝向与整机基坐标系，不再像旧交付那样整体转成第一轴+Z的台装方向。

## 姿态与相机

右臂1~6轴角度为`[90,-90,0,90,90,180]`度；左臂`[90,90,0,-90,-90,0]`度。双爪主动角0.7rad，其余按原生约束倍率初始化。此是关节限位内默认姿态，不改机械零位、肩座安装、网格、惯量或限位。长段下垂，在腕部转为前伸，RGB相机位于腕上方，插口相对相机仍背离。

默认FK、JointState、驱动目标、原生Mimic与类型化home/camera信息均随USD保存。右腕RGB640×480实测K/D、其它标称光学均保留。头部的旧动态边缘遮挡和支架未重建问题没有由本次导出消除。

`validation/static_clearance.json`：排除肩座等设计连接接触，活动臂段对机身最小三角网格净空约24.797mm，左右臂相互净空约286mm。`camera_validation.json`：当前张开姿态左右腕两指及指垫均可见；左指像素7758/7773、指垫206/205，右13532/13331、垫349/348。只覆盖指定默认姿态和开合，不是全范围扫掠或真机验收。

## 导出实现与坑

新导出器`scripts/export_shell_embedded_usd.py`从当前匿名候选层展开后复制机器人，重新映射关系/材质/Camera挂载、提取躯干双臂/左右臂并添加固定世界关节。保留原始已验证的物理设置。所有文件不含RenderProduct、OmniGraph和灯光/地面/审阅相机，避免打开即全路渲染。

材质先将有效绑定固化到Mesh/GeomSubset，删除被覆盖的旧涂装材质，再沿材质输出连接保留可达Shader；已断开但残存的红色/贴图Shader不携带。当前实际材质均为常量PBR，最终四文件外部asset依赖0；灰/白/黑外观经实际USD重开渲染确认。不能将包含Material后代的Geometry根当作“材质Scope”复制，否则会覆盖提取后的Geometry。

**提取子机器人时须复制源`NewtonArticulationRootAPI`的根定义属性**，尤其`newton:selfCollisionEnabled=false`、`jointsAddMobility=false`。6.2 PhysX也消费这些通用字段；漏掉会使四连杆自碰撞互顶，双臂组合首步跟随轴误差约0.022rad。只复制该API定义的属性，不能把原底盘的newton惯量/质量覆盖到新肩座上。失败产物在`validation/initial_export/`，最终已修复，不能回退到初次导出的独立臂。

旧`Articulation`包装器在`world.reset()->scene.post_reset()`会把无drive的从动轴按默认drive target=0重置。为检验USD原生初态，验证器先在没有包装器的情况下`world.reset()`初始化PhysX，再包装Articulation读原生状态，未调用`set_joint_positions`。这样49/36/18DOF初态都直接来自USD。若上层程序主动设定或重置关节状态，它仍须尊重USD内的home字段；无外部JSON需求。

## 实际文件验证

`scripts/validate_shell_embedded_exports.py`新6.2进程重新打开真正交付的四个USD，不读外部配置、不运行软件联动、不指令从动轴：

| 文件/物理频率 | 初始最大偏差(rad/m) | 最大原生联动误差(rad) |
|---|---:|---:|
| 整机240Hz | 0.0004594 | 0.00005227 |
| 双臂240Hz | 0.00006206 | 0.00005791 |
| 左臂240Hz | 0.00005658 | 0.00006801 |
| 右臂240Hz | 0.00005682 | 0.00006583 |
| 整机60Hz | 0.0013915 | 0.00081138 |

各3.4秒：默认张开保持、闭合、再张开，正常重力/固定基座/空载，均通过。17.0秒合计3468物理步（各频率步数以报告为准）。证据`validation/reopened_verified/native_validation.json`和NPZ；失败尝试保留。Kit的`app.close()`可能吞掉脚本异常退出码，必须看完整case状态而非只看exit_code=0。

`scripts/render_shell_embedded_exports.py`另开单个审阅视口顺序重开四文件，未建立任何机器人Sensor产品。最终预览`validation/previews_final/`和交付`export/previews/`；按BBox八角点的相机坐标投影求视距，保证手指/肩座完整入画。旧`previews/`近景裁切失败保留，不用于交付。

ZIP解压完整性及各USD SHA256检查通过；根部物理句柄、native名称/反馈、暂停与0活动Sensor产品由`validation/final_idle_state.json`确认。未做全关节运动/负载接触/底盘移动或实物验收。
