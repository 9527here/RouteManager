# 礼嘉 H012｜Agent 接入仿真速查

**联调任务**　让 H012 用右手按原动力柜的绿色按钮 Btn05 两次，每次都松开。两个模型由 Agent 团队自行接入。Agent 通过 ROS 2 读取观测、发送动作，通过 HTTP 开回合、查询灯态和事件。客户端有 ROS 2 Humble 即可，无需安装 Isaac Sim 或登录服务器。

浏览器可直接旁观 Agent 控制 H012，打开后用页面的「当前回合」和重置返回的 `episode_id` 核对。观看免账号。[3DGS 实时画面](http://10.10.10.9:18776/) · [礼嘉可编辑工厂实时画面](http://10.10.10.9:18786/)

按需取图可选礼嘉 Mesh 的独立工位，HTTP 用 18794，ROS 域为 180，TCP 用 18795。模型订阅对应视角的 RGB 或深度后该相机开始出图，退出图像订阅后自动暂停。[选择工位并查看接入地址](http://10.10.10.9:18796/stations)

## 1. 连工位，开一个回合

在能访问 `10.10.10.9` 的内网电脑上执行。下面示例连接 3DGS（HTTP 18774，ROS TCP 18775，域 177）。连接可编辑工厂时，将 SIM 改为 `http://10.10.10.9:18784/sim`，将 ROS_DOMAIN_ID 改为 `179` 并重新执行下载 XML 的命令，ROS TCP 用 18785。在同一个终端启动 Agent，让它继承下面的环境。

```bash
source /opt/ros/humble/setup.bash
SIM=http://10.10.10.9:18774/sim
curl -fsS "$SIM/ros2.xml" -o lijia-ros2.xml
export ROS_DOMAIN_ID=177 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/lijia-ros2.xml"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
curl -fsS "$SIM/status"
ros2 topic list --no-daemon --spin-time 3 -t
```

工位由多人共用。轮到本次测试且 `safety="NORMAL"` 时执行一次重置。保存返回的 `episode_id`，核对 `success=true`、`actual_seed=42`。两次按放在这个回合内完成，中途重置会清空本轮事件。

```bash
curl -fsS -H 'Content-Type: application/json' -d '{"seed":42}' "$SIM/reset"
BTN="$SIM/ground_truth?object_ids=cab_01%2Fbtn_05"
curl -fsS "$BTN"
```

种子 42 从柜前开始。查询中按 `objects[].id == "cab_01/btn_05"` 取 `state`，初态应为 `{"pressed":false,"lit":false}`、`events=[]`。保留这次查询的 `stamp`，丢弃重置前缓存的观测。

## 2. 拿一帧观测给模型

| Agent 订阅的 ROS 2 话题 | 消息类型 | 交给模型的数据 |
|---|---|---|
| `/robot/sim/cameras/chest/rgb` | `sensor_msgs/msg/Image` | 胸前画面，用于看面板和按钮 |
| `/robot/sim/cameras/right_wrist/rgb` | `sensor_msgs/msg/Image` | 右腕画面，用于看指尖接近按钮 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 用 `dict(zip(msg.name, msg.position))` 按名取右臂 1 至 6 轴，单位 rad。需要升降位置时读 `lift_joint`，单位 m |

图像是 `rgb8`，从 `data` 按消息的 `height/width/step` 解码。订阅使用 `rclpy.qos.qos_profile_sensor_data`（Best Effort，深度 5）。用 `header.stamp` 对齐两路图和最近的关节反馈，拿到本轮新帧再推理。相机 10 Hz、关节 30 Hz 均按仿真时间计。做视觉策略评测时，把按钮真值留给评分程序。

## 3. 把模型输出发给机器人

| Agent 发布的 ROS 2 话题 | 消息类型 | 一步动作怎么填 |
|---|---|---|
| `/rm65_robot/sim/right_arm/control/joint_states` | `sensor_msgs/msg/JointState` | `name` 按 `right_arm_1_joint` 到 `right_arm_6_joint` 排列，`position` 放对应的六个绝对关节角，单位 rad |
| `/rm65_robot/sim/right_arm/control/gripper` | `sensor_msgs/msg/JointState` | `name=["gripper"]`，`position=[开口宽度]`，单位 m，范围 0 至 0.12 |
| `/robot/sim/lift/command` | `trajectory_msgs/msg/JointTrajectory` | `joint_names=["lift_joint"]`，`points` 放一个点，`positions=[绝对升降位置]`，单位 m，范围 −0.48 至 0。`frame_id` 为空，`time_from_start` 为零 |

下面是右臂发布片段。先在 ROS 节点上创建发布器。每一步把模型转换好的六个关节角和最新关节反馈传给函数。指令 QoS 为 Reliable / Keep Last / 1，时间戳取本轮仿真反馈。

```python
from sensor_msgs.msg import JointState

arm_pub = node.create_publisher(JointState, "/rm65_robot/sim/right_arm/control/joint_states", 1)
arm_names = [f"right_arm_{i}_joint" for i in range(1, 7)]

def send_arm_step(q_rad, latest_joint_msg):
    msg = JointState(name=arm_names, position=[float(q) for q in q_rad])
    msg.header.stamp = latest_joint_msg.header.stamp
    arm_pub.publish(msg)
```

若输出已归一化，先按模型约定还原单位。关节增量要与对应观测的实测关节角相加。若输出末端位姿，先按其参考系做坐标变换和逆运动学。动作序列按模型的步长逐步发送，用新反馈核对动作再推进。右臂和夹爪断流 3 秒、升降断流 0.5 秒后会保持实测位置，均按墙钟计时。推理慢时，让 ROS 收发循环独立运行。关节限位、相机内参和 TF 帧可按需查[在线接口清单](http://10.10.10.9:18774/sim/interfaces.json)。

## 4. 按两次，怎么判成功

执行「接近 → 按下 → 退开松手」两遍。第一次松手和第二次松手后，各运行一次 `curl -fsS "$BTN"`，保存返回的 `episode_id`、`objects[].state` 和 `events`。两次查询都要与重置返回的回合 ID 一致。

| 读到的时点 | `pressed` | `lit`（Btn05 自身绿灯） | 本轮累计 `events[].action` |
|---|---|---|---|
| 按之前 | false | false | 空 |
| 第一次松手后 | false | true | `press, release` |
| 第二次松手后 | false | false | `press, release, press, release` |

**通过条件**　三个快照符合上表，四条事件均属于 `cab_01/btn_05`，`seq` 依次为 1、2、3、4，仿真时间 `stamp` 递增。`state_after.pressed` 依次为真、假、真、假，`state_after.lit` 依次为亮、亮、灭、灭。服务端按指垫接触并压入至少 4.5 mm 记一次按下，回弹至 0.5 mm 以内记一次松开。超时仍缺事件则未通过。回合 ID 变化则本轮作废。
