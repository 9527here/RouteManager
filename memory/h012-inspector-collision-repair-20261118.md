# H012原生Physics Inspector：碰撞根因与资产修复（2026-11-18，第一阶段）

后续用户发现手臂穿立柱，已补齐84对接触、统一过滤和默认物理驱动入口；当前结论见[h012-arm-pillar-collision-20261118.md](h012-arm-pillar-collision-20261118.md)。本页是第一阶段验收快照，不能把其“自碰撞开关开启”理解为全身所有配对都已开放。

## 用户要求

用户明确要继续用原来的Physics Inspector关节滑块，不要单独升降面板。11-17运行时面板只是绕行方案，本轮已从当前包与源码入口移除，备份保留于诊断目录previous_panel及before_release。

## 根因与定位

`outputs/h012_inspector_fix_20261118/`保存全新进程对照。移动ArticulationRoot、取消准静态/引力、额外选择闭合关节、扩大到父级、只禁闭环均未修复；关闭碰撞可准确到-.1m。给刚体临时加ContactReport后抓到43对接触，41对已经在刚体physics:filteredPairs里明确排除，Inspector局部场景却仍产生接触，最深底盘-躯干穿入约162.6mm。因此不能再把问题笼统归因于“闭环不兼容”。

把原有刚体排除规则转换为UsdPhysics.CollisionGroup后，错误41对接触消失，只剩base_link与head_link/head_yaw_link。底盘原是全CAD网格的单一convexHull，填满导轨与机身之间空隙，产生假头部接触。默认convexDecomposition32凸包仍未完全消除；没有选择通过屏蔽头部保护解决。

## 修复

`scripts/fix_h012_inspector_asset.py`：

- 按完全相同坐标焊接STL法线拆分顶点，再做连通分析；得到271个CAD分件、205622焊接点/410959三角形。原三角形逐件保留，分别凸包，不把间隙包成实体。原总碰撞Mesh停用且由271个碰撞件替代；外观Mesh保留。
- 用原有FilteredPairs生成等价CollisionGroups，整机58组/1542条排除，右臂22组/105条；原规则也保留。碰撞组放在Physics/CollisionGroups，而非动态base_link的子级，避免Inspector重建时“Removing a CollisionGroup while simulation is running”错误。
- 不改根API、树结构、闭合关节、mimic、质量/COM/惯量、驱动、限位和相机。构建对全部刚体、关节、相机属性/关系做前后签名一致断言；整机/右臂均通过。自碰撞保持开启，头部与环境碰撞保留。
- 当前run.sh去掉独立面板，新增`--inspect`仅打开NVIDIA原生Inspector并保持停止。File Open也可直接使用，因为修复在USD，无额外插件依赖。

## 验证

`scripts/validate_h012_inspector.py`通过原生面板滑块回调，在真实app更新事件内下发，而非用另建面板/HTTP替代。无窗口布局可能未给滚动行挂回调，测试调用该行原有InspectorTreeDelegate._on_value_changed；GUI渲染与原生后端相同。

- 停止态Joint States Position：-.1/-.24/-.48/0m均通过，升降体世界Z位移与请求匹配至约1e-7m，姿态保持，躯干变化<6e-8度。
- 原有Commit/Discard、两轮Play/Stop、再次停止态拖动通过。真实渲染窗口测试`gui_ui/inspector_validation.json`通过，未重现此前退出。
- Play中的Joint Drives Target Position：-.1、-.2、0m通过；实测约-.09836、-.19872、近0。保留原驱动约1～2mm静差，不以此冒充硬件精度。
- `runtime_regression.json`：49/18DOF；原生质量82.7807682827kg / 8.3114680424kg，逐体源质量匹配。20/120/86.38mm开口通过，120实测约119.9985～119.9986mm，闭合端点最大误差<4e-7m。整机/右臂4/2闭环不变。
- ROS2 `/rm65_robot/sim/chassis/cmd_vel`实发.05m/s，底盘真实移动约.07959m并停车，没有用固定世界关节或位姿传送掩盖问题。回归中的相机总数11/5包括4个Kit视口相机；机器人相机仍7/1，源属性签名不变。

停止态摆姿态用Joint States Position；Play后物理控制用Joint Drives Target Position。停止态Drive局部预览会隔离环境，闭环浮动底座有惯性反作用，本轮不宣称修好了NVIDIA整个扩展的所有局部动态预览功能。已验收的是用户H012的原生位置滑块和完整播放驱动路径。

## 交付

当前路径仍`L2_仿真运行/机器人/H012_RM65/当前版本`→20261117_ctag120_native；完整ZIP原入口更新，旧版在诊断目录before_release备份。整机SHA256=863dfec1a03977168bbbefe5115ed3f945d04475cf03c30dcdeabce853622d01；右臂SHA256=b4af9d16fad20a4fd796be0071ad295aefbf5b79fa733fa46276fa5493b8c3d3。与11-17旧source SHA不同，旧报告作为历史证据保留；新构建和本版UI/运行回归在包内docs/inspector_*.json。

240Hz指每个仿真秒240个物理求解步，dt=1/240秒≈4.17ms；不等于240FPS，也不保证墙钟实时。不能把正常播放验收自动扩展到Inspector停止态预览，反之亦然。
