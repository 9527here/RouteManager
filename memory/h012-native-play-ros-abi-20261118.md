# H012 完整 Isaac Sim 点 Play 闪退

11-18 本机 16:14:59、16:15:32 的桌面启动均在 Play 后收到 SIGABRT（`/var/log/apport.log`）。Kit 日志最后停在 Hydra 切换线程，系统记录未保留调用栈。仅凭那条 Kit 日志不能定位崩溃组件。

原生 `isaacsim` CLI、相同完整 GUI、相同整机 USD（SHA256 `9d258d1c62aa8a34efec2db5cb650942cfcba71df4b2ff6c4df8f9303a6c2861`），走原生工具栏 Play 指令做对照。系统 Humble 的库在前时，可进入界面且内置 rclpy 导入成功，但播放时失败。GDB 捕获同为 SIGABRT，栈为 Isaac 自带 Python 3.12 的 `_rclpy_pybind11` 调用系统 `librcl_interfaces__rosidl_generator_py.so` 的 `rcl_interfaces__msg__parameter_event__convert_from_py`，触发 `PyUnicode_IS_READY(name_attr)` 断言。USD 的 PoseFeedback 在 Play 时才创建 rclpy 节点并初始化 use_sim_time，因此导入阶段表现正常。无调试器的一次同配置试验也在首步退出（SIGSEGV）。

仅把 Isaac 自带 `isaacsim.ros2.core/humble/lib` 前置，保留其余 ROS 环境和默认 RTX 设置，已验证 3 轮 Play/Stop；每轮约 3 仿真秒、49 DOF 有限值。再以该环境允许本地可信资产的 ScriptNode，复测三轮并实际从左右法兰和夹爪各收到 8 条 ROS2 消息，采用本机隔离域 162。包内 `run.sh --inspect` 会隔离系统 ROS 的 PYTHONPATH/LD_LIBRARY_PATH 并用内置库，仍为原生 Physics Inspector。手动启动完整版时须在进程启动前处理库顺序。操作说明已同步到当前包、用户解压目录和 ZIP。

证据在 `outputs/h012_native_play_crash_20261118/`，主要文件 `toolbar_system_ros_gdb.log`、`toolbar_ros_path_fixed.log`。未改 USD、应用安装或全局 shell 配置。
