# H012 原动力柜统一接口与外部按压

2026-11-26 按《统一仿真接口需求》在独立的 CPU PhysX 240 Hz 世界中实施。外部 ROS 模式独占驱动，评测程序只使用 HTTP 初始化和取证。既有台架与工厂参考控制器入口继续使用原有配置。可评分类型为原动力柜，Btn05 的灯位于自身帽面。前后雷达测量外参及线型标明仿真参考，真实安装系来自 R4 USD，参数可替换。

## 联调中复现的问题

- R4 相机带原设备 15 Hz 的 USD tickRate。在手动推进的物理世界直接对原相机建产品，Replicator 会等待一个未到的时间点，RGB 或深度缓冲为空。使用继承相同镜头的相机，以每个采样步的实际刚体位姿和安装变换驱动，覆盖产品 tickRate 为 0，由实例仿真时钟调度七路采样。RGB、光轴深度和 CameraInfo 共用当前物理步及 frame_id。
- 本机 Fast DDS 默认共享段约 0.5 MiB。七路彩图和四路深度同发时，外部端最初收齐一组的中位速率仅 2 Hz 仿真时间。两端启用随库配置的 64 MiB 段、2 MiB 单消息和 UDP 后备传输后，连续 12 个相隔 100 ms 的采样点在外部完整配齐，关节 30 Hz、点云 10 Hz。
- Isaac 6.2 的 URDF 导出器遍历嵌套 link 时遇到刚体用 continue，仍把其后代形状挂到祖先。原始导出有 1125 个碰撞项。仅在本次转换进程中按最近刚体过滤视觉和已启用碰撞，最终 368 个碰撞形状对应 R4 物理模型。49 个实际自由度名称齐全，附件涉及的 11 个关节位置／速度限位与 PhysX 相符。ROS 的 check_urdf 通过，四个夹爪闭环以 loop_joint 扩展随模型交付。

## 验收

正式请求两次均仅有 `{"seed":42}`，初态都抽到柜前，灯灭，事件为空。两个 episode_id 不同，外部初始位置差为 0 m。独立 Humble 客户端从 TF 和关节反馈计算右臂控制目标，通过 ROS 发给 H012。当前回合为 `episode_b9faf5ab3b7449dfb6a08d11e3aaad86`。两次越过 4.5 mm 时刻为 27.604167、31.975000 仿真秒，松手回到 0.5 mm 的时刻为 28.262500、32.625000 秒。HTTP 事件按 press、release、press、release 排列，输出灯态依次为亮、亮、灭、灭。两次翻转均有实际指垫正冲量，按钮弹簧目标始终为 0。

两实例使用不同物理进程、域 174／176 和端口 18771／18773。在一台上重置、移动、暂停和解除急停时，另一台轮次与事件保持、物理时间继续推进。双柜布局在 (4, −4) m 新增的柜占用 131 个原本空闲的地图单元。部署输出目录的每次重置有独立物理证据文件夹。

[原始 HTTP 往返](../outputs/unified_h012_btn05/acceptance/http_transcript.json) · [物理事件](../outputs/unified_h012_btn05/production/episodes/episode_b9faf5ab3b7449dfb6a08d11e3aaad86/physical_events.jsonl) · [实际传感器](../outputs/unified_h012_btn05/sensors/ros_sensors.json) · [运动与隔离](../outputs/unified_h012_btn05/controls.json) · [随模型核对](../outputs/unified_h012_btn05/model_validation.json)
