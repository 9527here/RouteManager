# 礼嘉 H012 · Agent 工具接口

## 选工位，看 H012 的实时画面

三个工位各有一台 H012 和一个独立回合。同事可以在内网浏览器选工位、看画面和下载工具包，免 SSH 账号、ROS 和 Isaac Sim。[选择评测工位](http://10.10.10.9:18796/stations)

| 工位 | 实时画面 | HTTP 接口清单 | ROS 2 域 / TCP 端口 |
|---|---|---|---|
| 礼嘉可编辑工厂 · 按需渲染 | [打开按需工位](http://10.10.10.9:18796/) | [18794 接口清单](http://10.10.10.9:18794/sim/interfaces.json) | 180 / 18795 |
| 礼嘉可编辑工厂 · 七路常开 | [打开常开工位](http://10.10.10.9:18786/) | [18784 接口清单](http://10.10.10.9:18784/sim/interfaces.json) | 179 / 18785 |
| 礼嘉原始 3DGS | [打开 3DGS 画面](http://10.10.10.9:18776/) | [18774 接口清单](http://10.10.10.9:18774/sim/interfaces.json) | 177 / 18775 |

三个工位的话题、关节指令和 Btn05 评分规则相同。在启动 Agent 的终端用 `export LIJIA_SCENE=factory-demand` 选择按需工位，`factory` 选择 Mesh 常开，`3dgs` 选择原始实景。工具默认选 3DGS。直接使用 ROS 2 时，下载所选 HTTP 地址的 `/sim/ros2.xml`，使用表中对应的域。

按需工位只渲染有 RGB 或深度订阅的机位。订阅 `/robot/sim/cameras/right_wrist/rgb` 即可唤醒右腕，退出订阅后自动待机。仅订阅 `camera_info` 也能收到内参。七路一起订阅时可按同一物理时间戳收齐七幅 RGB 和四幅深度。打开旁观页仅唤醒网页视口。[查看正在取图的机位和累计渲染次数](http://10.10.10.9:18794/sim/camera_state)

Agent 与仿真在同一台服务器时，运行 `LIJIA_SCENE=factory-demand bash agent-images/run_agent_cameras.sh --roles head right_wrist --count 12` 可用共享内存验证 12 组头部前视和右腕观测。每组含两幅 RGB、两幅米制光轴深度，四幅共享同一物理时间戳。模型可连续取图，也可只在决策点订阅、取一组后退出。代码示例见包内的 `agent-images/README.md`。

1. 打开页面，等右上角显示「画面更新中」，确认下方仿真时间在走。
2. Agent 按自己的流程重置回合，把接口返回的 `episode_id` 与页面下方的「当前回合」核对。工位由团队共享，重置后网页会跟随新的回合。
3. 保持页面打开，从 Agent 客户端发动作，网页会自动显示同一台 H012 的执行过程。页面只读。测试自家模型时，动作由自己的 Agent 发送。包内 `press_btn05_twice` 运行的是参考轨迹。

如果浏览器连不上，先确认这台电脑能访问所选工位的网页端口。若页面显示「正在重连」，等仿真恢复出帧，页面会自动恢复。

## 在自己的电脑上调用工具

这两个工具通过局域网访问仿真，免服务器账号。解压转发包，在 `AGENT.md` 所在目录工作。`tools.json` 定义的是本地 Agent 工具。将两个函数注册给 Agent。收到工具调用后，将函数名和序列化的 JSON 参数作为两个独立参数传给 `agent_tools.py`。**标准输出是一条 JSON，退出码 0 表示成功。**

下面两条 JSON 分别表示查询与双按的工具调用。

```json
[
  {"name":"get_d3_pose","arguments":{}},
  {"name":"press_btn05_twice","arguments":{"seed":42}}
]
```

## 1. 查 GGD-D3 坐标

| 项目 | 约定 |
|---|---|
| 工具 | `get_d3_pose`，只读 |
| 入参 | `{}`。设备 ID 固定为 `d3_01` |
| 实际调用 | 在所选 HTTP 地址调用 `GET /sim/ground_truth?object_ids=d3_01` |
| 成功返回 | `ok`、`object_id`、`episode_id`、仿真时间 `stamp`、`frame_id`、`position_m` 和 `orientation_xyzw` |
| 成功条件 | HTTP 200，匹配到唯一的 `d3_01`，回合 ID 非空，坐标系为 `map`，位置为三个有限数，姿态为有效单位四元数。工具核对后返回 `ok: true` |

```bash
python3 agent_tools.py get_d3_pose '{}'
```

Agent 应向用户报告 **柜体根原点**。当前可编辑工厂返回约 `[-17.7184,9.58,0]` 米，原始 3DGS 工位返回 `[0.05,1.55,0]` 米，两边的柜体朝向均为 `orientation_xyzw=[0,0,0,1]`。柜子移动后，以新查询的位姿作答。

## 2. 让 H012 连按两次原动力柜 Btn05

| 项目 | 约定 |
|---|---|
| 工具 | `press_btn05_twice`，会重置共享工位并驱动 H012 |
| 入参 | `{"seed":42}`。必填整数，范围为 0 至 9007199254740991。42 是已验的柜前灭灯初态。目标固定为 `cab_01/btn_05`，按压次数固定为 2 |
| 实际调用 | 工具自行下载连接配置，用同一种子重置两次以复核初态，在第二个回合通过 ROS 2 控制升降、右臂和夹爪，并从 HTTP 真值取证 |
| 成功返回 | `ok: true`、`episode_id`、`object_id`、`seed`、三个状态快照、四条 `events` 和用户电脑上的 `evidence_dir` |
| 调用条件 | 工位空闲，`GET /sim/status` 返回 `{"safety":"NORMAL","error":""}`。一次任务提交一次调用，等待工具返回，可耗时数分钟 |

```bash
/usr/bin/python3 agent_tools.py press_btn05_twice '{"seed":42}'
```

参考轨迹会在柜前检查实测指尖和腕姿。进给线或姿态超出容差时，客户端只在按钮松开且有足够净空时重新对正一次，随后再次校验整条进给线。发生纠偏时，本地回合记录含 `alignment_1.json` 或 `alignment_2.json`。

**怎样判成功。** 同一个 `episode_id` 下，`before` 为松开／灭，`after_first_release` 为松开／亮，`after_second_release` 为松开／灭。`pressed` 表示按钮是否按住，`lit` 表示 Btn05 自身绿灯是否点亮。下列四条事件必须来自 `cab_01/btn_05`，且按仿真时间顺序发生。每条事件的 `stamp={sec,nanosec}` 为仿真时刻。

| `seq` | `action` | `state_before` 按住／灯亮 | `state_after` 按住／灯亮 |
|---|---|---|---|
| 1 | `press` | false／false | true／true |
| 2 | `release` | true／true | false／true |
| 3 | `press` | false／true | true／false |
| 4 | `release` | true／false | false／false |

一次已验回合的返回字段摘录如下，完整返回还含种子、对象 ID、事件和证据目录。

```json
{"ok":true,"episode_id":"episode_40f5029e8a1141f0a05d15ac3e7c4861",
 "before":{"pressed":false,"lit":false},
 "after_first_release":{"pressed":false,"lit":true},
 "after_second_release":{"pressed":false,"lit":false}}
```

工具已核对这三个快照和全部事件。Agent 可回复「第一次松手后灯亮，第二次松手后灯灭」，并附回合 ID。需要再查当前灯态时，调用 `GET /sim/ground_truth?object_ids=cab_01%2Fbtn_05`。若回合已切换，以本次返回的 `events` 和 `evidence_dir` 中的记录作答。

## 连接与失败处理

- 查询需要 Python 3 和所选工位的 HTTP 端口。双按另需 Ubuntu 22.04、ROS 2 Humble 和系统 Python 的 NumPy、SciPy。保留解压后的目录结构。工具会设置所选域，在仿真服务器上使用随包的共享内存配置，在其他局域网电脑上使用表中对应的 ROS TCP 端口。
- 失败返回 `{"ok":false,"error":"原因"}`，已创建运行目录时另有 `evidence_dir`。双按失败可能已发生部分动作，先查本轮灯态和事件，再决定是否重开回合。共享实例每次重置都会清空上一回合的在线事件。
