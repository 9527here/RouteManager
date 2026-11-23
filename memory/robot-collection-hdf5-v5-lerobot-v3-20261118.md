# 机器人采集规范：HDF5 5.0.0 与 LeRobot 3.0

## 用户要求与适用方式

2026-11-18，用户明确要求把以下三份文档加入记忆，**今后采集按照这些规范**。后续设计、实现、采集、封存、回放、导出和验收时均以文档为准；执行前重新核对在线文档是否有更新。本文是检索入口和操作摘要，字段树、必填条件、精确类型、示例及冲突处以原文为准，不可仅凭摘要声称合规。

1. [数据规范-HDF5源数据](https://sv-agent.yuque.com/hzxtq9/oro1s3/zbto6qu64f9qwwp5)：轨迹和数据集组织、字段树及采集/回放/导出原则，`robot_ros.episode_hdf5` 5.0.0。
2. [数据规范-LeRobot3.0 训练与数据集格式](https://sv-agent.yuque.com/hzxtq9/oro1s3/qh6xq1fr13th5bn4)：`robot_ros.training_export_v1` 1.0.0（文档日期 2026-11-16），输出数据集固定为 LeRobot v3.0。
3. [数据规范-HDF5源数据-详细设计](https://sv-agent.yuque.com/hzxtq9/oro1s3/rgntdo833a244fa0)：5.0.0 详细字段、写入/读取/对齐/提交/恢复及导出验收；文档标记为开发基线。

适用性按数据实际类型判断：机器人轨迹和其训练导出分别遵循对应契约；对非轨迹类采集也检查可适用的来源、标定、质量和交付规则，不能臆称文档定义了其没有覆盖的专项标注格式。既有其他专项采样与标注要求继续执行，除非用户另行修改。规范变更不自动修改既有交付和历史数据。

**2026-11-18 迁移前核对**：语雀文档明确指出原有采集、回放和导出代码尚未迁移，5.0.0 不兼容旧版，旧文件要按其原版本读取，不能只改版本号冒充新格式。2026-11-18 对本仓库的一个具体只读核对：`scripts/export_human_hdf5.py` 仍写 `human_episode_hdf5_v1`，其 `training_ready` 为 false；这不是 HDF5 5.0.0 合规证据。未逐一审计所有采集入口。今后启动新批次前应检查所用路径；未符合的采集器、封存器、回放器或导出器须先适配并验收，不能把记忆更新误报为实现完成。

## HDF5 源轨迹与磁盘结构

- 一次由用户开始、保存或丢弃的连续录制为一条轨迹；轨迹包含一个 HDF5、所引用的相机视频及必要共享资产。数据集内使用相对 POSIX 路径，解析后不得逃逸数据集根；没有视频或引用资产时不建相应目录。
- 根目录使用 `dataset.json`、`manifests/episodes.jsonl`、`episodes/<episode_id>.hdf5`、按需 `videos/<episode_id>/observation.images.<camera_role>.mp4` 和 `assets/`；录制用隐藏的 `.<episode_id>.partial`，编码用隐藏的 `.partial.mp4`，临时产物不进已提交清单。`dataset.json` 有 `schema_id=robot_ros.episode_hdf5`、`schema_version=5.0.0`、数据集唯一 `dataset_id`、字符串 `manifest_version="2"`。
- 已提交清单每条轨迹唯一一行，必填轨迹 ID、相对路径、HDF5 SHA-256/字节数、`source_kind`、`control_source`、`intervention_status`、任务/结果、采集质量、视频资产引用及各自 hash/字节数、各流采样数、对齐帧数和首次提交 UTC。计数非负、hash 为 64 位小写十六进制；精确字段见详细设计 1.2。
- HDF5 顶层公共组为 `metadata`、`observation`、`action`、`aligned`、`annotations`；仿真另建 `simulation`。`action` 可以是空组，未收到的原始流省略整组；`annotations` 是无属性/子节点的空组，表示未审核。没有观察到事件或接管记录时不建其数组；不能据此推断事件从未发生。
- `metadata` 包含格式和轨迹身份、来源与接管状态、UTC 创建时间、结束时间、封存状态、任务 ID 和自然语言指令、结果、结束原因、控制来源区间和质量；机器人配置 `robot_json`、时钟 `clock_json` 为组属性。`episode_id`、`task_id`、`instruction` 和结束原因非空，未知结果/来源/接管状态用 `unknown`，不编造事实。`complete=true` 只代表写入与封存完成；任务成功、采集质量、训练有效性分开判断。`intervention_status=none` 需要确有未接管的记录依据。
- 原始观测按实际设备和收到的信号建组：`joint_state/<part_id>`、`end_effector/<part_id>/flange` 与 `/tcp`、`gripper/<side>`、`wrench/<sensor_role>`、`images/<camera_role>/rgb` 和 `/depth`。位置、速度、力矩、法兰/TCP、夹爪宽度、六维力、相机与深度均按真实来源保存；未提供的数据不能造假。法兰与 TCP 独立，派生值须声明算法和来源；工具标定未知时不能把法兰冒充有效 TCP，电流不能冒充力矩。
- 每个原始组有 `definition_json` 属性、`timestamp_ns`、`source_timestamp_ns` 与相应 `valid/<字段>`；定义来源、源时钟、名称及顺序、逐列单位、坐标系/参考点和必要派生信息。异步、不能共用行号的信号拆成独立组。关节位置/速度/力矩及动作的 mask 与各自数值同形；法兰/TCP 的 position 和 orientation 共用 `[M]` 的 `valid/pose`；夹爪宽度 `[M,1]`；wrench 共用 `[M]` 的 `valid/wrench`；RGB、深度各用 `[M]` 的帧有效性。准确形状见详细设计 3.1。
- 旋转关节用 rad，移动关节和夹爪开口用 m，夹爪 0 表示闭合；速度分别为 rad/s 或 m/s，力矩/力分别为 N·m/N，六维力包含 N 和 N·m。原始末端姿态保存位置 m 与四元数 XYZW。相机及 TCP 分别保存带已知/未知状态的 `calibration_json`；不得把估计或未知标定冒充实测。
- RGB 原始组保存时间和有效性，像素保存在对应整段 MP4；没有真正收到 RGB 的相机不造视频。30 FPS 对齐未选入视频的源 RGB 像素不会保存。深度保存无损的 `image`，类型为 uint16 或 float32；`depth_scale_m` 为正的 float64 属性，float32 米制取 1.0。像素有效性为 `isfinite(image) AND image > 0` 并与整帧 mask 结合，不暗加置信度/过滤条件。
- 各 `action/<interface_id>` 只记**最终软件下发的绝对目标**及有效性，按实际接口分组并声明固定维度、单位、列序和含义；规划或限幅中间过程不是最终指令，反馈也不能代替动作。它不代表设备确认或已完成运动。

## 录制、时间、对齐和训练区间

- 录制由开始、保存、丢弃控制；使能、是否运动、遥操启停、控制器故障不自动决定录制起止。控制停止或故障时继续保存观测，动作按来源状态和时效判无效；存储错误应报告并记录。
- `timestamp_ns` 是采集端主机单调时钟相对轨迹开始的**接收时间**，非负、按接收顺序不下降，等时保留原行顺序；源时间 `source_timestamp_ns` 另存，无效或不可得填 -1。时间和索引为 int64，mask 为 bool；原始数值一般 float32，可声明 float64；对齐数值固定 float32。接收时间代理对齐不证明设备时钟已同步或策略真实使用了这些输入。
- 控制来源区间以左闭右开区间覆盖 `[0,D)`，有序且不重叠；来源 `teleoperation/program/policy/unknown`，状态 `active/stopped/failed/unknown`，多来源汇总为 `mixed`。未知部分明确为 unknown。策略模型身份仅在已知时提供，接管和事件只记实际通知。
- 仿真数据必须写 `simulation/definition_json` 的 `simulator` 与 `source_clock`；固定步长时写正整数 `step_ns`。版本、引擎、实验号、种子、场景、初态、随机化和资产等按实际提供，文档标记可选，不能伪造。对齐仍按接收时间。
- 封存生成唯一 30 FPS 对齐网格：时长 D ns，行数 `ceil(D*30/1e9)`，第 i 行 `floor(i*1e9/30)` ns；行号即整段 MP4 帧号。`aligned` 保存布局、单位、原始路径、对齐/时效规则与训练配置；保存 `observation.state`、`action`、各分量和视频 mask、每个原始组的 `source_indices`、`videos_json`、`training_valid` 与按条件建立的 `segments_json`。
- 对齐方法为 `previous_receive`：选择接收时间不晚于网格时刻的最新样本，同时间选择最后一行，不插值；默认观测最大年龄和动作保持各 `100000000` ns，可按任务覆盖成正整数并写入定义。超过上限或无来源索引为 -1；选中行某分量无效时保留该行号、对应对齐值为 0/false，不回退到更旧的有效样本。动作源行与网格行须处于同一 active 来源区间，停止、故障、切换或 unknown 时旧动作立即失效。
- 每路收到 RGB 的相机生成一份与完整网格等帧数的 30 FPS H.264 MP4；缺失画面以黑帧占位并标 invalid。`videos_json` 记相机源路径、相对 URI、hash、大小、codec/container/fps、宽高、帧数、像素及颜色约定。可无有效动作但保留完整回放。
- `training_valid` 为状态和动作所有分量、所选相机均有效，且控制 active 与质量 PASS 的交集；来源切换处也必须切段。每个最大连续有效区间为 `[start_frame,end_frame)`；有区间时逐相机存解码后 RGB24/255 的 `min/max/mean/std/count`（总体标准差，通道统计 `[3,1,1]`）。无完整训练配对时全 false、不创建空区间数组，仍可保存完整回放。标注不是清单、回放或训练导出前提。
- 原始样本丢失或写入错误一经检测则质量 INVALID；缺失训练动作本身不必然判采集失败。`PASS` 不能单独证明任务成功或训练可用。

## 封存、恢复和直接导出

- 每个 episode 单写者、独占临时文件，拒绝已有 ID；丢弃只清理本次临时产物。封存时解码校验视频帧数、PTS、编码和 hash，计算并验证所有区间统计。
- 同一文件系统内，设置 complete、关闭并 fsync HDF5，先重命名视频再重命名 HDF5，fsync 修改的父目录；持数据集排他锁重读清单，写同目录临时完整新清单并 fsync，原子替换后 fsync 父目录。**清单是读者看到的提交点**，单个重命名不等于多文件原子事务。
- 清单提交前崩溃时不展示临时或未索引文件，恢复程序隔离孤儿；不能仅凭文件名发布。编码失败时保留唯一可恢复源像素且不提交成功记录。清单已提交后文件缺失或 hash 不符须阻止导出并报告 ID。
- 首次导出已有的 30 FPS 有效区间，直接切取同一对齐状态和动作；每区间独立一个 LeRobot episode，不跨无效段训练。段内 `frame_index=0..N-1`、`timestamp=frame_index/30`，生成全数据集索引及任务索引。相同源 MP4 只复制或链接一次，区间时间为 `start_frame/30` 至 `end_frame/30`，校验 hash 并复用封存时验证过的区间视频统计；快速导出不重新编解码。改变切段边界、帧率、图像变换或重新选帧需另作处理及相应统计。布局与请求不符、坐标系不明或最终动作接口有歧义时拒绝直接导出；接收时间代理配对须显式批准 `estimated`。
- 验收直接导出时禁用导出进程的视频编码器和解码器：多区间 Parquet 总行数等于区间长度和，各段局部索引从零开始，MP4 hash、引用范围和逐段统计与封存一致；统计基准为封存阶段对同一 MP4 的独立解码结果。格式增字段须依文档升级版本，不得静默改变现有字段语义。

## LeRobot v3.0 训练导出

- 一个数据集固定控制模式 `joint` 或 `end_effector`、所选臂、相机、频率与末端旋转/目标语义；不同控制模式或旋转表示分开。`value_mode=absolute`、`feature_layout=packed`。同一向量按 `[左臂控制量, 左夹爪, 右臂控制量, 右夹爪]` 排列；单臂只含所选臂，没有夹爪不补假维。躯干/其他关节在双臂后按文档扩展；末端加躯干为需独立定义的混合布局。
- `action` 与 `observation.state` 的 `dtype=float32`、`shape=[D]`、`names` 完全相同，但数值分别来自最终目标和实际反馈，不能互相复制。按 `<side>_joint<ordinal>`、`<side>_gripper_width`、`<side>_flange_<axis>` 或 `<side>_tcp_<axis>` 命名；关节实际绑定和单位存于 `meta/robot_schema.json`。`len(names)==shape[0]`，不得仅靠 7/14 维推断控制模式。
- 六轴＋夹爪例子：关节每臂 7 维；末端四元数每臂 8 维，Euler XYZ 每臂 7 维，R6D 每臂 10 维；双臂翻倍，实际关节数由机器人决定。夹爪是向量内的物理宽度 m，不额外重复 gripper 列，也不使用厂商刻度/百分比/归一化值代替。
- 末端显式选择 flange 或 tcp；每臂固定 `reference_frame`，状态和动作须用同一参考系及目标。`T_reference_tcp = T_reference_flange × T_flange_tcp`，未标定 TCP 不可冒充有效。四元数用 XYZW、单位范数，按 episode 分别对 state/action 作符号连续化；首个 state 用确定符号、首个 action 与首个 state 对齐，细节见原文。Euler 为固定轴外禀 xyz、rad，`Rz(yaw) @ Ry(pitch) @ Rx(roll)`，有界、不跨帧 unwrap；R6D 是旋转矩阵**前两行按行展开**，不能与前两列混用。
- 训练 features 只含当前布局的状态/动作、白名单相机及五个基础字段 `timestamp`、`frame_index`、`episode_index`、`index`、`task_index`；保留数值均为有效值，不用 0/NaN/null 代表缺失。关节速度、力矩、wrench、depth、诊断、人工审核、reward/done 和 valid 等不加入本规范的逐帧 features，但可依源格式在 HDF5 保留。
- `meta/info.json` 写 `codebase_version=v3.0`、实际 features/fps/计数/路径及 splits；视频 feature 的 HWC、codec、pix_fmt 和 fps 与实际一致。`meta/stats.json` 保存统计，`meta/tasks.parquet` 保存真实自然语言任务，`meta/episodes/` 保存 episode 文件及视频时间范围，`data/` 存逐帧数据，`videos/` 按需存在。一个文件可包含多个 episode，不能由文件名推断 episode。
- `meta/robot_schema.json` 是项目的文件级扩展，记录 schema 版本、控制方式、旋转表示、flange/TCP、所选臂及向量切片、关节/夹爪绑定、逐维单位、各臂坐标系和旋转约定；它不是官方 LeRobot 必需字段，也不进入逐帧 features。


## 2026-11-19 人形源轨迹实现与实跑

当天重新核对上方三份语雀原文。工作站原先只在物理步后读驱动目标，图像随 JSONL 引用逐张 PNG。VR 停控会结束录制。Lab 另有把所有环境写入单个文件的入口。历史数据没有主机接收时钟，无法事后还原 5.0.0 的时间轴。

桌面程序动作、外部结果录制、VR 和 Lab CPU/GPU 阀门采集现共用源写入器。每环境每回合一条清单。数值流按实际接收时间与源时钟分别留存，30 FPS 网格可回放全段。夹爪主动关节目标保留原生弧度，渲染读取时间和未知 TCP 标定均按各自有效性处理。VR 可在接管前开始录制，暂停及失联后继续记录，保存和丢弃由单独入口控制。未知的接管情况记为 `unknown`。同步单次自动任务由用户的“执行并保存本次回合”请求收尾。

桌面及 Lab 的实际指垫碰撞内表面可提供仿真米制开口反馈。所用软件驱动接收主动关节角，缺少已核定的最终米制目标接口或换算标定。当前完整右臂加夹爪布局的实跑回合均为 `training_valid=false`。源数据集导出重验 HDF5、MP4 和诊断资产的摘要，保留完整回放。项目级 LeRobot v3.0 Parquet 训练导出尚未接入。

| 固定台架验证 | 状态样本 / 源 RGB | 读回结果 |
|---|---:|---|
| 工作站正常数采入口，右臂阀门正转 | 196 / 196 | 实转 89.962°，723 个 30 FPS 主机时间网格帧，质量 PASS |
| Lab CPU 双环境，独立背景与光照 | 每环境 1064 / 133 | 实转 90.013° / 90.032°，网格 808 / 807 帧，两路视频、接触和背景差异校验通过 |
| Lab GPU 双环境，关闭 RGB | 每环境 1040 / 0 | 实转 88.251° / 88.263°，两个环境各 131 个几何抽检帧通过 |
| 同一条历史桌面轨迹的 JSONL 与 v1 HDF5 | 各 168 | 完整回放逐行相等，原仿真时间一致。历史 Lab v1 环境 0 读回 785 行 |

双环境首次 RGB 实跑暴露旧平铺读端固定正方形的假设。Kit 110 对两路 480×360 相机输出 960×360。首次两条成功动作均封存为 INVALID，清单视频为空。按 Kit 实际行数拆图后重采，同种子两环境各读回 133 张源图，未修补旧数据。原生与离线证据在 [本机验收目录](../outputs/hdf5_v5_audit_20261119_4g8SIR/)，数据操作见[人形操作数采](../docs/人形操作数采.md)。

全量离线回归共 382 项。Isaac 6.2 解释器下 381 项通过，独立 SimScene USD 转换用例按环境跳过，在其控制环境补跑通过。桌面和两条 CPU 环境轨迹在导出进程禁用编解码时仍完成逐字节复制，三个副本都已重新验证并完整回放。[读回证据](../outputs/hdf5_v5_audit_20261119_4g8SIR/readback.json)

### 本次改动路径

| 环节 | 仓库相对路径 |
|---|---|
| 主线程最终下发、工作站及 CLI | `robot_manager.py`、`scripts/human_episode_recorder.py`、`scripts/human_collection_runner.py`、`scripts/human_collection_ui.py`、`scripts/collect_human_episode.py`、`scripts/workcell_plugin.py`、`scripts/valve_feedback.py` |
| HDF5、提交、视频、读回及源导出 | `scripts/human_episode_hdf5.py`、`scripts/human_episode_store.py`、`scripts/human_episode_video.py`、`scripts/human_episode_replay.py`、`scripts/inspect_human_geniesim.py`、`scripts/export_human_hdf5.py` |
| VR 输入与录制 | `scripts/vr_input.py`、`scripts/vr_teaching_runtime.py`、`scripts/vr_teaching_client.py`、`scripts/vr_teaching_ui.py` |
| Lab 批采及物理验收 | `scripts/collect_humanoid_valve_isaaclab.py`、`scripts/humanoid_valve_lab_recorder.py`、`scripts/humanoid_valve_gpu_runtime.py`、`scripts/l3_live_preview.py`、`scripts/validate_humanoid_valve_dataset.py`、`scripts/validate_humanoid_valve_gpu.py`、`scripts/validate_humanoid_valve_visuals.py` |
| 离线回归 | `tests/test_human_episode_recorder.py`、`tests/test_human_collection_runner.py`、`tests/test_export_human_hdf5.py`、`tests/test_collect_human_episode_cli.py`、`tests/test_collection_randomization.py`、`tests/test_humanoid_valve_lab.py`、`tests/test_humanoid_valve_lab_optimization.py`、`tests/test_vr_teaching.py` |
| 说明及验收记录 | `README.md`、`TODO.md`、`docs/人形操作数采.md`、`scripts/teleop/README.md`、`memory/MEMORY.md`、本文件 |

### 待实测输入

- 最终夹爪目标宽度（m）或当前具体装配的角度到宽度换算、零点和标定版本。已有台架的几何反馈、历史厂商刻度和不同装配的行程须分别保留来源。
- 当前工具标定的 `flange_T_tcp`、工具及参考系身份。指垫中点附派生说明并标记无效 TCP。
- 当前桌面相机的曝光源时间与时钟对应关系，以及逐机内参、畸变和外参。Lab 保存其固定仿真相机的内外参。
- 真实 PICO/SDK 输入及其与状态、指令和曝光的时钟关系。可靠的接管/纠正通知、VR 任务结果需要实际操作端提供。
- 六维力传感器与深度在这些采集入口没有启用。需要时提供带坐标系、时间和单位的力/扭矩流，或深度图和米制尺度。台架测出的双指接触冲量保存在物理诊断中。
