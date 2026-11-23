# 按钮点击后渲染器闪退（2026-11-04）

实际933214进程退出，/tmp/workcell_visible.log于11:03:19记录RTx `cmdEnd before cmdBegin again`、`acquireNextFrameBufferNoWait: Failed to begin frame command list`。不是可捕获的普通Python走位错误，无OOM证据。dump的Python栈停在外层World.step，未捕获原始点击栈，因此不能凭这一份日志断言唯一根因。

发现明确重入风险：L3窗口的clicked_fn直接执行request/World.play；本机SimulationContext.play在ISAAC_LAUNCHED_FROM_TERMINAL=False时会app.update。上一轮HTTP主线程直接调回调没有覆盖真实界面更新环境。

修：ChineseActionsMixin._defer_ui只排队，所有show_ui Button及ui_callbacks统一包装；RobotManager.step通过view guard后、world.step前消费一次。不能在station物理回调中消费。重复点击不重复排任务；stop替换未执行的start，取消后不重放；异常有状态提示。ui_events.jsonl记录点击标签/选择及epoch，补足崩溃前按钮取证。选择/忙门控包含未消费UI请求。

第一次构建新UI时局部helper名button被widget变量遮蔽，已改deferred_button并在真实Kit构建通过。

恢复：保存原crash log到outputs/gui_crash_fix_20261104/crash_before.log，用6.2、DISPLAY=:1与实际Xauthority恢复已有mobile保存场景，不自动重放崩溃前未知请求。

真实渲染上下文验证：app update订阅中调用Button.call_clicked_fn，回调后queue=1、World仍暂停、内部play调用0；离开界面更新后主循环才play。完成到object_0走位，净位移6.277m，arrived/停稳/q有限。另在app update中调用实际“按压并复位”Widget，world.play发生于更新外，机构pass，Tensor有效；结束暂停。报告render_callback_validation.json与render_button_validation.json。4项队列契约含stop覆盖/不重启通过，启动/缩放既有回归保留。

这是已移除重入风险并完成现场复测的边界，不能据此承诺任意长期运行不再发生其他驱动或渲染故障。
