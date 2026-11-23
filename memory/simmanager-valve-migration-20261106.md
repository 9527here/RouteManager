# simManager 阀门代码与人形迁移核对（2026-11-06）

## 现象与来源

用户希望核对 `/home/jy/VLA/simManager` 的拧阀门代码能否迁移到人形。检查时
simManager 当前 `dev` 为 `d13df4b`，工作区没有阀门采集器；本地保存的远端跟踪引用
`origin/dev` 为 `cefdbab`，其中包含 `core/valve_episode_collector.py`、
`test/test_valve_turn_ros.py` 和 `config/piper_arm.json`。这是本地引用检查，未联网确认远端
最新状态；不需要切换分支即可通过 `git -C /home/jy/VLA/simManager show
origin/dev:core/valve_episode_collector.py` 查看。两个项目均有其他未提交改动。

## 实现差异与处理建议

- simManager 旧采集器针对 Piper 单臂：从轮盘几何计算中心和垂直抓取位姿，合爪后保持
  joint1～5，分步转 joint6，再松爪退出。配置目标是 90°，成功条件以世界四元数 Z
  分量变化为依据，`min_success_deg` 默认参考 20°；配置 `use_attach=false`。它还包括
  阀门位置随机化、多回合重试与 rosbag 录制。其 `valve_2/wheel_link/RevoluteJoint`
  与人形阀门2层级名称一致，但本次没有证明两个场景的 USD 版本完全相同。
- RouteManager 已有 RM65 六轴右臂及 CTAG2F120 的独立实现，使用当前闭合 TCP、真实
  轮轴圆弧、双指垫载荷、滑移、实际转角和全身几何反馈。不能直接复制 Piper 的关节、
  TCP、夹爪参数或转腕轨迹；如果补批量采集，应在已有执行器和安全边界外编排回合，
  逐次验证复位与随机化，并保留失败和停止记录。
- 人形已有单回合 `human_episode_v1` 采集和本项目 HDF5 导出；尚未完成 simManager
  那套批量随机化、ROS bag 数据契约及训练格式迁移，相机曝光与状态同步也未验收。

## 验证数据与边界

本次只读检查了源码、已有结果、服务健康与人形关节名；未执行新的转阀动作。服务当时
返回 IDLE，机器人有 50 个 DOF。既有固定台架结果：阀门1正转 89.702°，阀门2反转
−91.768°，阀门3反转 −89.692°，分别见 `outputs/valve_sequence_20261103/run_153706/valve_1/result.json`、
`outputs/valve_sequence_20261103/run_154059/valve_2/result.json` 和
`outputs/valve_sequence_20261103/run_154059/valve_3/result.json`。阀门2另有一次
GUI 单回合状态采集，实际正转 89.782°、346 帧，见
`outputs/human_data_collection/plugin_20261106/episodes/20261106_103519_f9940ec18e06/result.json`。
这些属于已固定底盘的仿真验证，不代表自由移动驻车或真机已经完成验证。
