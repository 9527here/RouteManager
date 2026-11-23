# 已验证人形动作统一入口（2026-11-04）

## 用户范围

用户回答明确：先统一接入已验证的人形动作，其余保留机构直接操作。本轮没有把其他L3按钮、旋钮、压板或Oxford机构冒充新增的人形接触任务。

## 接入

verified_human_actions.py列9个入口：L3绿色按钮1、动力柜Btn05按压1、Knob01夹持±30°往返1、三个阀门各±90°共6。workcell_plugin主窗口和L3面板“其他已验证的人形动作”共用目录。主窗口滚动区保留所有入口，停止和状态固定在下方。真实Widget宽480/高32，已截图目视确认9项中文入口及台架/自由轴说明。

三种显式模式：mobile、bench（阀门固定台架）、cabinet（动力柜固定台架）。按钮自动选择场景；切换会恢复对应初态，界面明确，不是机器人自行移动到阀门再驻车。load沿用先clear旧World再open_stage流程。新增cabinet_fixed.usdc仅在outputs内，用原cabinet_repaired.usda关节模型、已验整机和物理世界固定关节；Native fixed_base=true、96形状。原源USD/URDF不改。

当前行走布局只有静态PatrolCabinet，原CabinetProbe.controls为空，不能直接给展示柜下人形关节动作。因此在workcell_cabinet.py补已验关节模型的独立模式。首次自由底盘按压预接近时实测偏差约17/16mm、底盘yaw约-4.4度，被5mmTCP门拦下，未按压；保留失败。底盘kp/kd/maxForce和mobile逐项相同，未猜测增益。改为明确固定台架验证，保留接触动作和新右臂平滑限速/速度前馈。按压每路点可按当前机身重算目标，原按钮回位驱动目标0始终不变。

Knob01仍是自由轴传动验证，临时释放主动轴Drive，正反转反馈往返后恢复500/30/5000/0。不代表真实档位负载或电气映射。中止或跟踪失败时保持实测臂姿态，不突然恢复大位置伺服/自动松爪；保留pending_recovery，显式“动力柜松爪退出”先开爪再恢复Drive并回撤；未退出禁止换模式。停止时主循环队列/STOP合作取消；stop_epoch防止切场景过程中用户已停止后继续启动后续动作。此停止清理的分支本轮有3项离线契约，不声称做过全部中途夹持停止的现场矩阵。

run_verified_human按真实pass/success反馈更新状态；绿色按钮为异步pending导航/HTTP动作，run_robot结束才写completed/failed。不能用HTTP成功冒充动作完成。

## 新暴露的长途走位问题

从台架切回mobile原点到绿色按钮，旧两段路线先靠柜边X≈2.3再长侧移，在PatrolCabinet旁12mm保护停住；一次回退未解除受阻。中央通道路线避免贴柜，但6m长侧移累计yaw超过2度又被正确拦停。两次失败记录blocked_first_green_route.json / blocked_second_green_route.json保留。

AssetApproach.transit_route新增中央通道候选X=0/-0.8/0.8/1.2，所有边和转舵仍复用原全身真实几何检查；长侧移优先通道，代价相同选较少段。资产走位每0.8m停稳检查，面朝误差超过1度则独立对正后重新锁朝向。平移仍wz=0，12mm身体/50mm手部、2度漂移等原门限未放宽；手动横移不拆出转向/前后绕行。新增为待实测仿真参考，不是硬件标定。

## 现场验证

outputs/verified_human_actions_20261104/有原场景/状态备份、失败和最终证据。各现成接触资产通过真实app update里的Widget触发：

- 动力柜Btn05：5.83005mm，释放残差0.03064mm，冲量0.016326Ns，pass。
- Knob01：+28.87960/0.78478/-30.11168/-0.35868度；最大目标误差1.1204度，冲量0.083357Ns；Drive恢复，pass。
- 阀门1 +89.75804、阀门2 +89.78210、阀门3 -89.71006度，均原run结果success。三个阀门本轮各复测一个方向，反方向入口共用已有执行器及原机械限位，不宣称本轮9个按钮每个方向都独立重测。
- 绿色按钮先恢复行走初态，再从统一入口完整行驶：fresh_green_navigation.json记录arrived、9段、一次中途对正、77.84sim/112.54wall秒、最终位置误差18.03mm（进入18mm后停稳保持25mm规则）；最终真实按压2.99676mm、冲量0.017889Ns、松开保持亮灯并回撤，pass。未用根位姿setter替代此走位。
- 机构直接操作保留：真实Widget选择object_3切90°，实际89.684°，pass；执行方式仍fixture。
- 最终mobile、free-base、50DOF有限、96形状、Native tensor有效、停轮，主窗口打开。final_ui_report.json和unified_actions_ui.png已检查。截图最初错误导入get_capture_interface，已改用官方acquire_renderer_capture_interface；不影响动作结果，Kit日志仍保留该辅助截图错误。
- 88项相关离线测试全通过（目录/模式/场景切换停止、取消夹持、通道/分段、原阀门49、单臂轨迹、UI队列、启动/当前位置/灯），详见regression.json；语法与diff检查通过。

## 使用边界

其余机构继续原直接操作；IsaacLab旧fixture数据契约不改变。固定台架不能当作移动底盘抱闸认证；新带壳URDF接入前仍须重验模型身份、TCP、碰撞和站位。当前源码入口与本机完整模型/outputs派生副本相配；缺少历史动力柜wrapper时明确报缺输入，不猜补资产。
