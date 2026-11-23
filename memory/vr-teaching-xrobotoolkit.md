# XRoboToolkit 位姿输入与6.2主线程示教

## 用户目标与当前范围

用户要求完善VR示教，使手柄正确控制当前RM65六轴双臂/CT夹爪。新入口默认XRoboToolkit；保留旧接口名，四轮八驱拒绝旧CloudXR差速路径。当前实现双臂相对6DoF与夹爪，底盘/升降/躯干/颈部目标不由示教写入。

## 原问题及实现

- 外部旧Placo脚本把非臂关节固定在0再整机发送，不能沿用当前升降/躯干初态；旧进程内VR还直接积分差速轮目标，与当前四轮八驱专管契约冲突。
- 新 `vr_pose_source.py` 在独立 `xr-robotics` 环境读真实SDK，只发原始位姿与输入。`vr_input.py` 在本地63902接收，拒绝乱序/非有限/无效四元数；以SDK时钟变化判断新鲜度，心跳不能掩盖源冻结。PC Service实际SDK端口60061，不是旧记忆里推定的63901。
- `vr_retarget.py` 采用项目已有P矩阵，按当前头显朝向和实际机器人机身yaw对齐；接管/重连须先松手，接合锚实际姿态。相对旋转在世界系左乘；扳机相对接合时实际开口，避免突然全开/全闭。
- `vr_teaching_runtime.py` 在6.2主线程读取实际关节和法兰，校验URDF/FK，再做局部数值雅可比DLS、原生限位/速度限幅和全96形状碰撞路径检查。控制点为接合时实测两指垫中点固定于法兰局部；手指开口不动态移动该控制点。只写接管侧手臂/夹爪根关节，mimic沿用原表。
- 接合0.15秒持续重锚吸收捏握位移。可显式选择已识别的手轮/柜体控件作为接触目标，只允许四片指垫与该刚体的有界接触；其他身体对仍受保护。Native中阀门1的4个接触对配置通过，真实手柄接触操控仍未验证。
- 失联、SDK冻结、明显位姿跳变、不可达/碰撞或机身大幅变化时保持接管侧当前位置，要求重新接管。自动动作暂停示教并结束录制；示教接管期间拒绝非零底盘速度。
- GUI纯请求，`start_vr_teleop`只连接，`enable_vr_teaching`才在HTTP主任务里对齐并play；`pause_vr_teaching`保持并暂停，不自动恢复。VR/旧UDP源互斥。

## 重要接口与坑

- 默认仿真仍为Isaac Sim6.2；SDK解释器 `~/micromamba/envs/xr-robotics/bin/python`，可用`XR_TEACHING_PYTHON`覆盖。PC Service `/opt/apps/roboticsservice/runService.sh`。
- 新输入协议 `xr_pose_v1`，手柄/头显为xyzw，机器人实测姿态wxyz显式换序。代码默认工作区/速度/阈值为仿真参考，不能当真机标定。
- 当前SDK没有独立控制器tracking标志，只有全局设备时钟与位姿；只可证明整体源冻结/无效位姿停控。头显仍更新但单个手柄旧快照被保留的情况要真实联调；不外推速度。
- 热加载 `importlib.reload(robot_manager)` 本次仍命中旧Kit代码缓存，意外启动旧入口，但场景始终暂停、视图有效；已停止旧会话并改用 `exec(compile(磁盘源码), module.__dict__)`后换class。新增/更改入口要检查实际返回后端，不能仅看reload成功。
- 真实GUI事件可能发生在当前HTTP任务的app.update内，外部请求会先遇409；VR客户端仅对409做有界重试，不能对超时未知结果重放接管或录制。
- `_mimic_map` 的值是 `(follower_index, multiplier)`，不是3元组；首个合成回放触发解包拒绝并保持，失败证据保留，已按实际表修正。

## 验证与未完成

- 当前进程62432，6.2固定台架、50DOF。真实SDK进程能向接收端发心跳，无丢包，但全局SDK时间戳为0、头显/手柄无有效位姿；没有真实硬件操控验收。头显需连接本机10.20.1.51并开启Tracking/Send。
- 明确标记 `synthetic_validation` 的原生回放：左右臂关节实际变化峰值0.0278/0.0347rad；最大控制点误差1.056mm、朝向误差0.527°。松手/重锚、夹爪开口及源冻结停控通过；保存213状态和213原始输入。未修改kp/kd、force/velocity上限、限位、质量、惯量；14个非臂/非夹爪关节的位置和速度目标逐项保持。
- `HumanEpisodeRecorder`支持`execution_mode=vr_teleoperation`，未标注示教的`action_success=null`。合成数据`validation_only=true`；HDF5保留`vr_input_jsonl`，状态与原始输入完整读回。
- 另用全中立合成输入验证冷相机预热及录制：27状态/27RGB，回合完整，任务结果仍未标注；GUI实际app update触发连接回调，World.play重入计数0。
- 完整离线回归329项（1项独立SimScene SDK测试跳过）；VR/录制/HDF5针对性22项通过。最终保持暂停、96形状、物理视图有效，SDK输入通道在等待真实头显。
- 证据 `outputs/vr_teaching_20261106/`，成功回放目录 `41db57a8f7/episode_9ab9b34b92`（因主动冻结源时钟，终态interrupted；数据完整）。真实PICO方向/手感、独立单手遮挡/重定位和VR视野体验尚待操作员联调，不能用合成回放代替。

使用入口与依赖说明统一在 `scripts/teleop/README.md`；旧安装脚本现只检查依赖，不再克隆5.1环境。
