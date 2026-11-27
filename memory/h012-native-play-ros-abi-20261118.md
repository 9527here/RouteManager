# H012 完整 Isaac Sim 点 Play 闪退

11-18 本机 16:14:59、16:15:32 的桌面启动均在 Play 后收到 SIGABRT（`/var/log/apport.log`）。Kit 日志最后停在 Hydra 切换线程，系统记录未保留调用栈。仅凭那条 Kit 日志不能定位崩溃组件。

原生 `isaacsim` CLI、相同完整 GUI、相同整机 USD（SHA256 `9d258d1c62aa8a34efec2db5cb650942cfcba71df4b2ff6c4df8f9303a6c2861`），走原生工具栏 Play 指令做对照。系统 Humble 的库在前时，可进入界面且内置 rclpy 导入成功，但播放时失败。GDB 捕获同为 SIGABRT，栈为 Isaac 自带 Python 3.12 的 `_rclpy_pybind11` 调用系统 `librcl_interfaces__rosidl_generator_py.so` 的 `rcl_interfaces__msg__parameter_event__convert_from_py`，触发 `PyUnicode_IS_READY(name_attr)` 断言。USD 的 PoseFeedback 在 Play 时才创建 rclpy 节点并初始化 use_sim_time，因此导入阶段表现正常。无调试器的一次同配置试验也在首步退出（SIGSEGV）。

仅把 Isaac 自带 `isaacsim.ros2.core/humble/lib` 前置，保留其余 ROS 环境和默认 RTX 设置，已验证 3 轮 Play/Stop；每轮约 3 仿真秒、49 DOF 有限值。再以该环境允许本地可信资产的 ScriptNode，复测三轮并实际从左右法兰和夹爪各收到 8 条 ROS2 消息，采用本机隔离域 162。包内 `run.sh --inspect` 会隔离系统 ROS 的 PYTHONPATH/LD_LIBRARY_PATH 并用内置库，仍为原生 Physics Inspector。手动启动完整版时须在进程启动前处理库顺序。操作说明已同步到当前包、用户解压目录和 ZIP。

证据在 `outputs/h012_native_play_crash_20261118/`，主要文件 `toolbar_system_ros_gdb.log`、`toolbar_ros_path_fixed.log`。未改 USD、应用安装或全局 shell 配置。


## 11-25 终端 isaacsim 启动

本机完整版在 17:32:17、17:54:19 两次收到 SIGABRT。用原终端函数和 R4 的原生工具栏复现了退出码 134。进程同时加载 Isaac Python 3.12 的 rclpy 和系统 Humble 消息库，在 PoseFeedback 声明 use_sim_time 时触发参数事件转换器的 PyUnicode_IS_READY 断言。项目包的启动器已经隔离了这一组合，终端的旧函数只把 cmeel 前置。

已修正本机 `~/.bashrc` 的 `isaacsim` 函数，将所选 Isaac 环境的 `isaacsim.ros2.core/humble/lib` 和 cmeel 放在系统库之前，仅作用于该次启动。已打开的旧终端需执行一次 `source ~/.bashrc`。在完整窗口使用相同的 R4 USD，私有域 162 与正式域 58 各验证三轮原生 Play/Stop、每轮约两秒仿真，49 个自由度可读。外部 Humble 进程读到了左右法兰与夹爪反馈各至少六个不同时间戳。[本轮故障和修复复验](../outputs/h012_cli_play_20261125/终端播放复验.json)
