# 礼嘉 Mesh 工位的服务器本机收图

在运行 Isaac 的服务器上启动 Agent。默认工位为礼嘉可编辑工厂，HTTP 端口 18784，ROS 域 179。Fast DDS 通过回环 UDP 发现节点，通过共享内存传送图像。网页旁观仍可从局域网打开。[实时画面](http://10.10.10.9:18786/)

同一场景另有独立的按需工位。下面的命令连接 HTTP 18794、ROS 域 180，只订阅头部前视 `head` 和右腕 `right_wrist`。每组有四张同一物理时间戳的图。头部前视的 RGB 和光轴深度均为 640 × 400，右腕两张图均为 640 × 480。[工位选择](http://10.10.10.9:18796/stations)

```bash
LIJIA_SCENE=factory-demand bash ~/lijia-eval/service/agent-images/run_agent_cameras.sh --roles head right_wrist --count 12
```

## 验证 12 组图像

在服务器上进入收图端的安装目录。部署账号的路径为 `~/lijia-eval/service/agent-images`，其他账号可以在自己的目录解压同一收图包。启动脚本使用系统 ROS 2 Humble 的 Python 环境。

```bash
cd ~/lijia-eval/service/agent-images
bash run_agent_cameras.sh --count 12
```

输出包含首末物理时间戳、实际收齐组数和每个现实秒的组数。每组包含头前、头左、头右、头后、胸前、左腕、右腕七路 RGB，以及头前、胸前和双腕四路深度。

## 在模型代码里取一组观测

用同一个启动脚本运行自己的 Agent。脚本会设置本机发现、共享内存、Python 导入路径，并从接口清单读取 ROS 域。

```bash
LIJIA_SCENE=factory-demand bash run_agent_cameras.sh -- /usr/bin/python3 /path/to/my_agent.py
```

```python
import os
from agent_cameras import open_camera_groups

with open_camera_groups(os.environ["LIJIA_SIM_URL"], roles=("head", "right_wrist")) as reader:
    observation = reader.take(timeout=30)
    stamp_ns = observation.stamp_ns
    head_rgb = observation.rgb["head"]
    right_wrist_z_m = observation.depth["right_wrist"]
```

`rgb` 中的数组为 `uint8[H,W,3]`，通道顺序为 RGB。`depth` 中的数组为 `float32[H,W]`，数值是以米计的光轴 Z，未命中的像素为 NaN。同一组的四张图共享物理时间戳。缺图时读取器等待后续完整组，超时抛出 `TimeoutError`。

在 `with` 中循环调用 `take()`，适合需要连续反馈的视觉策略或录像。要在某个决策点临时拍一组，可以像上例一样取到图即退出 `with`，之后再推理。在按需工位，最后一个图像订阅退出后，对应机位在后续采样检查时进入待机。未指定 `roles` 的旧调用继续订阅全部机位。只需一个机位的单一通道时也可直接用 ROS 的 Sensor Data QoS 订阅其 `rgb` 或 `depth`。

机载图像经 ROS 2 的 `/robot/sim/cameras/<机位>/rgb` 和 `depth` 进入 Agent 的主机内存。落盘由采集程序负责。旁观网页单独从原生视口接收 HTTP MJPEG。只查询设备坐标或读取按钮的物理按放事件可以直接用 HTTP，内参可以从接口清单或 `camera_info` 读取。

在容器里运行模型时，使用与仿真相同的宿主网络和 IPC 命名空间（`--network host --ipc host`），并让进程能读写对应的 `/dev/shm` 段。模型处理的是主机内存上的 NumPy 数组。需要 CUDA 张量时由模型侧显式上传。跨机器运行的客户端使用该工位 `/sim/ros2.xml` 提供的 TCP 配置。
