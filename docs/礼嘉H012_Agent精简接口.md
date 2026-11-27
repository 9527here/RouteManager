# 礼嘉 H012 · Agent 工具接口

## 用浏览器看自己的 Agent 控制 H012

**在能访问服务器内网的电脑上，直接打开 [礼嘉 H012 实时画面](http://10.10.10.9:18776/)。** 只观看时，一台普通浏览器即可，免 SSH 账号、ROS 和 Isaac Sim。

1. 打开页面，等右上角显示「画面更新中」，确认下方仿真时间在走。
2. Agent 按自己的流程重置回合，把接口返回的 `episode_id` 与页面下方的「当前回合」核对。工位由团队共享，重置后网页会跟随新的回合。
3. 保持页面打开，从 Agent 客户端发动作，网页会自动显示同一台 H012 的执行过程。页面只读。测试自家模型时，动作由自己的 Agent 发送。包内 `press_btn05_twice` 运行的是参考轨迹。

如果浏览器连不上，先确认这台电脑能访问 `10.10.10.9` 的 TCP `18776`。若页面显示「正在重连」，等仿真恢复出帧，页面会自动恢复。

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
| 实际调用 | `GET http://10.10.10.9:18774/sim/ground_truth?object_ids=d3_01` |
| 成功返回 | `ok`、`object_id`、`episode_id`、仿真时间 `stamp`、`frame_id`、`position_m` 和 `orientation_xyzw` |
| 成功条件 | HTTP 200，匹配到唯一的 `d3_01`，回合 ID 非空，坐标系为 `map`，位置为三个有限数，姿态为有效单位四元数。工具核对后返回 `ok: true` |

```bash
python3 agent_tools.py get_d3_pose '{}'
```

Agent 应向用户报告 **柜体根原点**。当前布置的返回值为 `position_m=[0.05,1.55,0.0]` 米、`orientation_xyzw=[0.0,0.0,0.0,1.0]`。柜子移动后，以新查询的位姿作答。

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

- 查询需要 Python 3 和内网 TCP 18774。双按另需 Ubuntu 22.04、ROS 2 Humble、系统 Python 的 NumPy 和 SciPy，以及可访问的 TCP 18775。把包内的 `agent_tools.py` 和 `btn05.pyz` 放在同一目录，工具会自行设置域 177 并加载 Fast DDS 配置。[状态](http://10.10.10.9:18774/sim/status) · [在线接口清单](http://10.10.10.9:18774/sim/interfaces.json)
- 失败返回 `{"ok":false,"error":"原因"}`，已创建运行目录时另有 `evidence_dir`。双按失败可能已发生部分动作，先查本轮灯态和事件，再决定是否重开回合。共享实例每次重置都会清空上一回合的在线事件。
