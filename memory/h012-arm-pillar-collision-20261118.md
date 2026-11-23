# H012右臂穿躯干/立柱：启用真实接触（2026-11-18）

## 用户现象与实际姿态

用户明确是“手臂穿进躯干，碰撞没有挡住”，要求打开右臂查看。最初交付只修复Inspector兼容，沿用了11-13“头部保护、其它机构互碰关闭”的旧表；两侧6个臂段对torso_link全部在FilteredPairs与CollisionGroups中排除。此前“自碰撞保持开启”不能被理解成已经开放全身自碰撞，这一点需要纠正。

用户截图/实时反馈右臂目标约[-58,-130,-26.6,-90,90,-180]度。保存于`outputs/h012_arm_collision_20261118/user_pose/`。实际刚体姿态下，可视与碰撞三角网格独立距离核对：right_arm_2_link对主躯干约10.193mm净空，right_arm_1_link对肩座约1.7e-8m（正常连接界面）；right_arm_3/4/6_link与base_link可视立柱确实相交。不能只凭视角认定碰的是主躯干；立柱归base_link。

## 根因与修法

`scripts/fix_h012_arm_body_collision.py`：

- 开放42个两侧臂段/夹爪刚体对torso_link和base_link的84对碰撞，肩座固定安装界面、夹爪内部闭环及其它旧排除保持。
- 旧刚体FilteredPairs会与新碰撞组叠加，仅删直接臂-躯干条目仍无接触。统一为CollisionGroups；头部原有形状级规则先等价转换，不能盲目删掉，否则升降引发假头部接触。
- 躯干原大凸包按CAD焊接后的10个连通件重建（9555顶点/19019三角形），原外观与全部原三角形保留。底盘仍使用此前271分件。
- 旧HeadSafetyColliders的5个保守包络只用于头部；从base主组移出，建立BaseHeadSafetyOnly。主CAD底盘组保留原头部排除；其它底盘形状单独BaseOtherShapes并保留原规则。**每个活动碰撞形状只能属于一个组**，有346个活动机器人碰撞形状逐一验证；重叠组会打`Collisions are supported currently only in one collision group`。
- 复用头/胸壳既有0.5mm contactOffset，restOffset=0；新增硬接触把数值求解迭代32/1提高到64/4。质量/COM/惯量、机构/闭环、驱动增益/力矩、限位、相机均有保护签名断言不变；求解迭代是显式数值精度改动，不冒充真机参数。
- 当前`run.sh --inspect`默认Play并选择原生Joint Drives Target Position。Joint States Position是直接摆姿态，不是碰撞阻挡或避碰规划器。

## 验证

诊断与正式报告在`outputs/h012_arm_collision_20261118/`。

- 负对照：原规则下左J3目标90实测89.987度，右J3目标-100实测-99.988度，无躯干接触且CAD表面相交。
- 正式原生滑块回调：左90目标被挡在51.006度，右-100目标被挡在-52.595度，均能反向退回0；接触深度约微米量级。回调在真实app update内调用NVIDIA面板原有回调。
- 用户同一目标：右实际约[-14.275,-107.649,-26.284,-89.997,90.001,-179.999]度，464次立柱接触。峰值接触分离量约-1.684mm（进入接触的暂态），接触稳态很小；没有伪造零穿透或用硬角限位代替碰撞。蓝色滑块显示的是目标，不是实际反馈。
- 直接关节直返并非任意姿态都能无碰撞回家：用户姿态的一条直接回转路径也被柱挡住。该失败保留`final_validation/`，未通过关闭碰撞强行恢复。正式用例最后验证目标被挡，不宣称自动避障/任意组合路径已验。
- 原升降100/240/480mm、Commit/Discard、Play/Stop继续通过；完整报告`release_validation/inspector_validation.json`。
- 运行回归：整机49DOF、82.7807682827kg、4闭环、7相机，右臂18DOF、8.3114680424kg、2闭环、1相机；20/120/86.38mm开口，最大闭合端点误差<3e-7m。ROS2底盘实走约79.17mm并停车，未固定世界根。

## 交付与窗口

当前目录与唯一完整ZIP更新，23文件逐项SHA/CRC通过，旧文件在`before_release/`。整机SHA=38a0d7f6ee9bdd3d370a46d48e4eec4225a060e73e1a2887f9d5fc4ef34bcc04；单右臂保持b4af9d16fad20a4fd796be0071ad295aefbf5b79fa733fa46276fa5493b8c3d3不变。

用户核对窗口最初打开Torso-only副本；正式发布后在同一GUI异步重开“当前版本”，从默认姿态开始，没有自动重放已证实穿柱的旧目标。旧当前姿态/目标/相机与SessionLayer保存在`current_before_reload.json`、`session_before_reload.usda`，正式窗口状态见`formal_gui.json`。

热重开后Workspace.get_windows有时返回WindowHandle，不能直接访问_inspector_toolbar。这次通过PhysxSupportUiExtension实例的_inspector_windows拿到真实Python窗口对象；只用于诊断重开，不是产品运行依赖。重开必须先停时间线/关闭旧Inspector并等待更新，再open_stage_async，不能在物理回调里嵌套app.update。
