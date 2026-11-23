# VR 双手示教（Isaac Sim 6.2）

适用：当前 RM65 六轴双臂、CTAG2F120 夹爪和 PICO / XRoboToolkit。PC Service 与独立 `xr-robotics` Python 读取手柄；现有 RouteManager 6.2 主线程用实际关节反馈、数值雅可比和全机器人碰撞检查生成目标。输入线程不访问物理，未接管的关节不被写零。

## 开始使用

1. 启动 `/opt/apps/roboticsservice/runService.sh`。头显与电脑网络可达，在头显 XRoboToolkit 中选择该电脑，开启 Head / Controller Tracking 与 Data & Control / Send。
2. 启动 RouteManager，准备对应机器人场景。在工作站点击 **VR 双手示教**，再点 **连接手柄输入**。输入收包增长不等于头显已就绪，必须看到新鲜源位姿与有效手柄。
3. 默认接触范围为自由空间。需要操作机构时先选择已识别的阀门手轮或柜体控件；只允许指垫与该刚体的有界接触，其他身体碰撞仍受保护。面向希望作为机器人前方的方向，松开两个侧握，点击 **对齐朝向并接管**。按住某侧侧握，该侧机械臂跟随；松开保持当前位置，重新握紧从当前姿态继续。更换接触范围或重新对齐前先暂停示教。
4. 侧握接管期间，食指扳机相对调节夹爪开口，使用项目现有非线性开口标定和软件 mimic。接合时不突然全开或全闭。转动手柄控制腕部相对姿态。
5. **B键**停止接管；面板的 **停止接管并暂停** 同时暂停仿真。失联/冻结、位姿跳变、碰撞或不可达会保持当前接管侧位置，需重新接管，不自动续动。

当前入口控制双臂和夹爪；底盘走位沿用工作站。四轮八驱仍由 `set_base_velocity` 专管。升降、躯干、颈部及相机转台维持原控制目标。自动动作、旧 UDP 关节源及 CloudXR 不可与新示教同时接管。

## 依赖与接口

仿真固定使用 `/home/jy/micromamba/envs/isaacsim6.0/bin/python`（实际6.2）。原脚本入口 `setup_isaacteleop.sh` 现仅检查依赖，不克隆5.1环境。SDK默认解释器 `~/micromamba/envs/xr-robotics/bin/python`，可用 `XR_TEACHING_PYTHON` 覆盖。请勿把SDK或ROS Humble绑定装入Isaac Python。

```bash
./scripts/teleop/setup_isaacteleop.sh
# 当前已加载机器人场景后：
curl -s http://127.0.0.1:18765/execute -H 'Content-Type: application/json' \
  -d '{"action":"start_vr_teleop"}'
curl -s http://127.0.0.1:18765/execute -H 'Content-Type: application/json' \
  -d '{"action":"vr_teleop_status"}'
curl -s http://127.0.0.1:18765/execute -H 'Content-Type: application/json' \
  -d '{"action":"enable_vr_teaching"}'
```

`start_vr_teleop` 默认XRoboToolkit输入，可传 `workspace_scale`、`rotation`、`port`；也读取可选 `config.json.vr_teaching` 同名配置。默认位移比例0.7、局部输入端口63902。停止/录制接口为 `pause_vr_teaching`、`stop_vr_teleop`、`record_vr_teaching(enabled, rgb)`。旧 CloudXR 后端仅保留显式入口，当前四轮八驱整机拒绝其旧差速控制路径。

## 示教数据

连接输入后可点击 **开始示教录制**。停控、手柄冻结或暂停接管会更新控制状态，观测在后续物理步继续采集。点击 **结束并保存回合** 封存，或 **丢弃本次录制** 清理本次临时文件。断开输入会保存正在进行的回合。RGB 按需启用。

源轨迹采用 HDF5 5.0.0，通过 `manifests/episodes.jsonl` 定位。原始 XR 消息及 SDK 时钟、输入新鲜度和跟踪误差在 HDF5 引用的压缩诊断文件内；关节反馈和实际下发有各自的接收时间轴。任务结果默认 `unknown`。合成输入会记录来源，未证实遥操来源的区间没有有效训练配对。真实头显及相机曝光同步仍待联调。读回命令见[人形操作数采](../../docs/人形操作数采.md)。

## 验收范围

已在6.2台架用明确标记的合成输入验证双臂平移/转腕、夹爪、松手重锚与源时钟冻结停控，未改动原生增益、限位、质量或惯量。比例、速度上限、工作区及跳变门限为仿真工程参考，不是硬件标定。

当前SDK只暴露全局设备时钟和位姿，没有独立控制器跟踪标志。实现检测整体源冻结、无效四元数及明显位姿跳变，不外推速度；单个手柄被遮挡而SDK保留旧有效快照的情形仍需真实头显联调。真实设备收发、方向及操作手感需与操作员一起确认，不能用合成输入替代硬件验收。
