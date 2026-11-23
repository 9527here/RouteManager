# 完整 Isaac Sim 导入 H012 后拖升降

用户用的是完整 Isaac Sim 6.2，在新场景里导入解压目录 `H012_整机与单右臂_ROS2_120mm夹爪_20261117 (1)/H012_Full_Right_120mm_20261117` 的整机。实测用同一文件，整机 SHA256 为 `9d258d1c62aa8a34efec2db5cb650942cfcba71df4b2ff6c4df8f9303a6c2861`，核对整个目录与正式版和 ZIP 一致。

此前验收检查了升降和躯干姿态，未覆盖停止态驱动时的底盘世界位姿。完整 GUI 用原生 Inspector 滑块回调复现，直接打开和引用到空白场景结果一致。停止态驱动在 Inspector 的局部场景内运行，外部地面没有正常支撑浮动底盘。升高 240 mm 时，底盘峰值下沉约 82.5 mm、横移约 19.2 mm；勾选原生 Fix Articulation Base 后，该资产实测仍有相同位移。

手动升降时点 Stop，在 Physics Inspector 的 Options → Sliders / Drags 选择 Joint States Position，然后拖 lift_joint。实测升高 100、240、480 mm 和回零，底盘峰值位移低于 0.001 mm。测试环境碰撞时用 Play 与 Joint Drives Target Position。空白场景引用后，快速切换升降目标时，底盘单次横移峰值约 5.7 mm。位置模式用于直接摆姿态，播放态保留底盘与地面的接触动力学。

在独立的完整 GUI 会话引用用户的解压文件，保留停止态原生位置滑块。源 USD 字节保持，使用说明和 `docs/full_gui_lift_validation.json` 写入正式目录、用户所用解压目录和唯一完整 ZIP，30 项成员通过校验。原始复测和截图位于 `outputs/h012_full_gui_lift_20261118/`。
