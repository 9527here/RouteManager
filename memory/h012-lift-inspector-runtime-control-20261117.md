# H012升降：Physics Inspector预览异常与运行时入口（2026-11-17，历史）

**2026-11-18已用资产修复恢复原生滑块，独立面板已移除。当前用法与根因见[h012-inspector-collision-repair-20261118.md](h012-inspector-collision-repair-20261118.md)；以下是11-17调查快照，不再是当前限制。

## 现象

用户对L2/H012_RM65/当前版本（20261117_ctag120_native）使用Physics Inspector，负向拖lift也无法正常控制。首次GUI是微信只读旧h012_full_robot.usd嵌入新机器人，两个Inspector；单独File Open当前版后仍复现。用户截图中lift=-0.167、torso滑块约0，却发生上半身前俯。建议放弃预览后切Play时GUI退出，该步骤不可再作为恢复流程。

## 定位与证据边界

`outputs/h012_lift_diagnosis_20261117/`保存诊断。当前整机SHA256=25d17b16ba63e2a481f20dd7084307b58aae1e18b574411ef6663b0ee2f0d416。原生lift范围[-.48,0]m，轴向世界-Z，最低位0。CPU PhysX240Hz独立重开，USD目标-.1、tensor目标-.2、返回0分别实测-.098571、-.198593、近0，上升方向正确，源USD未改。

直接使用本机6.2/PhysX SupportUI110.4.4的PhysXInspectorModel，选择base_link，在停止态预览可复现全身异常。准静态开关、引力开关、选择整个H012Mobile或额外包含4闭合关节均未解决。新闭环版比旧线性mimic版表现更严重；这只能定位为当前资产与Inspector authoring路径兼容问题，尚未证明唯一内部实现根因。60/120/240步长探针均未修复，不能称为仅60Hz不足。

GUI退出前日志为`gui_before_exit.log`，结束于Hydra async→sync切换附近；没有完整原生崩溃栈，不据此认定渲染重入、OOM或唯一根因。不要让用户在坏预览姿态下反复Play/Commit，也不要把混合场景当作唯一原因。

## 可用入口

`scripts/h012_lift_control.py`（复制到当前包lift_control.py）提供中文运行时面板；当前包run.sh在Play前关闭Inspector预览，GUI整机自动建面板。Widget回调只排队，由app.update返回后的主循环读真实反馈、限速30mm/s、仅改lift目标；其它位置目标与全部速度目标保留。停止时间线清除待办，不自动恢复。没有修改USD/质量/惯量/增益/限位/夹爪闭环，也没有修好NVIDIA内置Inspector。

输入为升高0～480mm，映射到原生q=-height；“停在当前位置”“回最低位”同样排队。运行时控制只覆盖已验默认姿态的升降，不建立任意双臂/躯干组合路径的碰撞验收。

## 验证入口

`scripts/validate_h012_lift_ui.py`：真实Kit app更新事件内改Slider模型/点击Stop按钮，断言回调不写物理；循环外下发，检查100/200mm、运动中停止、回0、躯干实际角、升降体真实平移/四元数、其它DOF位置/速度目标和源文件hash。报告为`ui_validation/lift_ui_validation.json`，随包复制到docs。Kit时间线Stop为延迟请求，必须先app.update消费Stop事件，再断言控制器清队列；不能即时检查is_playing后判失败。

此前探针`inspector_result.json`一度使用“Z增加”作为通过条件，已明确改为失败并注明不足；它不是验收报告。正式验证须检查q、XYZ、姿态、底座及非目标关节，不能把全身飞离误判为升降成功。

正式运行时UI验收已通过：100mm实测98.653mm，200mm实测198.651mm；过程躯干角相对初值变化<1.1e-5rad，升降体姿态保持，停止/回0、所有其它目标保留、源USD hash均通过。当前完整ZIP已原子更新并逐项hash/CRC核对19文件；旧ZIP备份在诊断目录backup。18:30经当前包run.sh恢复GUI，中文面板可见，默认0mm等待指令，未自动重放用户之前的动作。
