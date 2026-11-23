# 按钮保持亮灭、当前位置复用与运动抖动（2026-11-04）

## 现象与根因

用户指出按下松手应改变并保持灯状态、位置合适不必再动底盘、举臂仍有抖动。

- L3Controls的indicator_on直接等于pressed，导致松开灭灯。
- AssetApproach.at_target要求历史phase=arrived、asset_id相同，并把25mm/2度当作唯一操作位；真实已有可操作站位也会因历史或小偏差重新走位。最初当前37.9mm/2.31度，停稳实际成立。
- 上一轮反馈插值在0.02rad门限上暂停/继续，往返一次94/32个暂停帧，造成指令突变。原生全身50个速度目标全0，不是之前唤醒污染问题。实际采样第5轴6Hz高频RMS约0.068度（含闲置段）；整机自由底盘运动中也有缓慢反作用位移，不能当成全部高频抖动。

## 修改

1. scripts/l3_controls_runtime.py按有效按压上升沿翻转indicator_on，与机械帽回弹分开。完整释放50ms参考消抖后才允许下一次翻转；dt=0查询不累计时间，持按/接触抖动不反复翻转。shader emissive和SphereLight跟随保持状态。indicator_transitions独立计数，机械pressed transitions仍保留。人形真实接触验收同时检查灯只翻一次、释放保持；中文界面说明是仿真控制逻辑，未声称实物回路。
2. at_target从当前根/胸部朝向、40Hz真实四轮四舵/根位置窗口、全身12mm和手部50mm净空判定，不用上次任务状态冒充真值。操作区复用参考5cm/3度，新导航仍按18mm/2度驶入；参数待实测。缺少0.25s停稳窗口时先原地checking_position，不能因此先动底盘；活动导航/活动速度命令/固定台架不复用。_step_approach闲置时也积累窗口。人形仍在当前姿态重算所有按钮路点IK，未通过不发伸臂指令。
3. 五次轨迹（零端点速度/加速度）、连续调节轨迹时钟、仅右臂六轴速度前馈；速度受0.5rad/s及原URDF/PhysX限速，参考加速度0.6rad/s²。保持原生kp/kd/maxForce，持续受阻仍8s有界拒绝。finally清零右臂速度前馈，用户停止仍不重放动作。不修改八个底盘关节目标、不固定机身。

## 现场证据

outputs/button_state_position_jitter_20261104/：

- baseline.json / after_smooth.json为相同类型真实预接近/回撤及闲置采样，非日志猜测。analyze_jitter.py对原生实际q做三阶零相位6Hz高通，只统计运动段；jitter_comparison.json：arm1/3/5/6高频RMS下降87.68%/94.91%/72.98%/93.00%，颈俯仰下降43.61%。往返含闲置墙钟15.31→16.93s，本次不声称提速。原生驱动参数逐项相等。
- 真实Widget在app update中触发三轮人形按压：灭→亮→灭→亮，均真实指垫触发并回撤，释放后保持；toggle_on_result / toggle_off_result / third_toggle_reuse_result均pass。第一次触发前朝向超标所以正常走位；第二次开始位置26.78mm/1.64度通过，base_command_audit的run2调用0次；第三次43.39mm/2.24度在保持范围内通过，final_reuse_acceptance的base_velocity_calls为空。
- lamp_on_held.png和lamp_off_held.png在统一工位l3目录，亮图已目视确认可见发光。最终灯亮、indicator_transitions=3，原生所有速度目标0、kp/kd/maxForce未变、50DOF有限、Tensor有效；调试底盘wrapper已恢复。
- 离线6项轨迹/速度索引/停止、4项灯触发/持按/消抖、5项当前位置复用/历史无效/活动导航拒绝，加既有启动4/UI4/统一入口4共27项通过。语法与diff检查通过。

## 边界

不是任意接触状态都保证零抖动：自由底盘运动中的平滑反作用漂移仍可能使位置/朝向离开操作区，超限应重新走位。保留环境保护，自碰撞按用户要求等带壳URDF。

当前改的是桌面交互。IsaacLab旧l3_fixture_v1仍为瞬时按钮灯字段，验收器明确要求灯=pressed；已有数据不能重标为切换保持。后续采切换保持任务必须升级采集逻辑/元数据/验收并单独实测。
