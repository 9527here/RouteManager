# H012无RGB仍卡与查询终端ROS域（2026-11-17）

> 后续已进一步定位：两个底盘SteeringDrive+RollingDrive共同触发高开销路径，同一副本基线约87ms，同时停二者约12ms；停其他驱动、发布或订阅无明显改善。另已读取用户提供的话题规范v2，见[后续对照](h012-ros2-v2-contract-review-20261117.md)。不能继续只以“597节点过多”概括根因；正式包仍未修改。

用户反馈新版直接run.sh、RGB关闭仍卡，随后称没有ROS话题，并询问与原`2026-11/robot/`包的域号逻辑是否一致。本轮只读检查活跃窗口及独立副本分项测量，没有修改交付文件、停掉用户进程或发/real控制。

## ROS实际发布与终端查询

活跃PID2623981，运行的是已解压的官方组件包；/proc环境ROS_DOMAIN_ID=58、ROS_LOCALHOST_ONLY=0、LD_LIBRARY_PATH为6.2内置Humble库。实际日志在安装目录的`isaacsim/kit/logs/Kit/Isaac-Sim Python/6.2/kit_20261117_095739.log`，不能只查~/.nvidia-omniverse，后者未出现此standalone日志。Bridge/rclpy初始化成功、PhysX工作、RGB打印关闭，无Graph运行错误。

独立系统ROS Humble终端在域58、`ros2 topic list --no-daemon --spin-time 4 -t`发现sim下完整话题；实际收到/clock（当时36.245833333秒）及right_arm六关节反馈，非仅发现空publisher。不能把用户最初“没有话题”冒称已证明DDS/Bridge坏了，也没有看到用户原查询终端的域变量。

用户反馈`ros2 topic list | rg ...`失败：交互终端没有rg，管道右侧退出导致BrokenPipeError；这是查询命令问题，不是ROS发布报错。应给`grep -E`或直接topic list，不让其安装新工具。agent能调用rg不代表用户交互PATH也有。

参考包三处Context（ROS2_Lidar、ROS2_Cameras、ROS2_ArmControl）没有作者化domain_id/useDomainIDEnvVar的值；独立Sdf读取证据`outputs/h012_performance_20261117/reference_ros_contexts.json`。当前6.2安装的OgnROS2Context.ogn规定useDomainIDEnvVar默认true、domain_id默认0，即有环境变量就读它，没设回退0，不是旧包固定58。新版run.sh已经在Shell和Python中自动设置58；另开的ROS查询/控制终端仍需各自export58，子进程脚本不能反改父终端。已启动的Isaac进程不会因另一终端后来export而换域。

通用查询：

```bash
export ROS_DOMAIN_ID=58
ros2 topic list --no-daemon --spin-time 3 | grep -E '^(/rm65_robot/sim|/clock|/tf)'
```

随后用户询问为何出现很多/real接口。只读`topic info --verbose`核实：`/rm65_robot/real/right_arm/feedback/joint_states`由`joint_group_right_arm`（namespace /rm65_robot/real/right_arm）发布，胸口真实图像由`camera_chest_camera`（/rm65_robot/real/chest_camera）发布；仿真右臂反馈由`_World_H012Mobile_ROS2_Graph_Feedback_right_arm`（/rm65_robot/sim）发布。这是同一域内发现真机侧节点；当前run/Graph源码没有配置/real控制发布。没有依据断言具体来自哪台机器/IP。话题列表也包含仅订阅的接口，当时`real/right_arm/control/move_js`为0 publisher/2 subscribers，数量多不等于全部在传数据。真机胸图像的7个订阅节点中没有本仿真节点，发现话题不会自动让Isaac渲染这些真实图像。namespace区分名称，完整发现隔离需仿真与真机采用不同domain；不能擅自改变用户明确统一58的交付政策。

### 后续：用户明确硬件未启动、仿真已关；已定位来源IP

上述“真机侧”仅按命名判断，不能据此断言硬件上电或有新数据；已向用户纠正。用户关仿真后，确认本机matrix地址10.20.1.51、Isaac主进程已退出（只剩telemetry子程序，不是仿真）。新`--no-daemon --spin-time 5`查询仅剩对应/real接口，没有/sim右臂与/clock，不能简单归为本机daemon缓存。

证据`outputs/h012_real_topic_origin_20261117/`：用普通UDP socket只接收域58的DDS发现组播239.255.0.1:21900，16秒内持续收到10.20.1.25的RTPS发现包。其header GUID前12字节与两处真实namespace发布端GID严格相同：joint_group_right_arm=`01.0f.11.cb.23.00.aa.65.00.00.00.00`，camera_chest_camera=`01.0f.11.cb.c9.6d.01.06.00.00.00.00`，各6包。`origin_confirmation.json`确认发现源10.20.1.25；未SSH进入/停止/修改那台机器，也没启动任何仿真。

实际/real右臂消息读取超时：默认QoS7秒和显式best_effort8秒都没收到新JointState。所以结论是10.20.1.25上仍有ROS参与者声明这些接口，不是“机械臂一定已启动/反馈中”；可能为常驻后台软件，具体服务/容器未查。命名/发现/数据流/硬件状态必须分开表述。不要建议只重启本机daemon就能消除其他机器持续发现的接口，也不要擅自关闭远端程序或改变域58。

### 后续作者核对：当前USD已排除，远端作者仍待源码

用户继续要求核对/real是否由Codex编写。不能用“来源IP是另一台电脑”推导“不是以前协助写的代码”。本地源码/记忆和可见聊天没有找到robot-ros对应项目。用独立工作目录保存只读观察的SSH公钥，没有改~/.ssh或放宽已有主机密钥检查；尝试用用户此前给过的lf账号访问.25，结果Permission denied(publickey,password)，没有执行远端命令。远端源码作者及具体后台启动服务仍未确认，已请求其现有登录终端的git log，用户随后询问局域网发现逻辑，尚未提供记录。不要凭节点codex_前缀就认定整个真机栈作者。

本次实际USD端点审计（非仅grep脚本）`outputs/h012_real_topic_origin_20261117/authorship/usd_ros_endpoint_inventory.json`：整机71个ROS端点声明、双臂34个，二者/real端点均0，含rm65_robot/real的字符串元数据均0；整机两个嵌入脚本也无/real，双臂无脚本。实际接口来自/rm65_robot/sim、兼容/robot/sim及clock/tf/odom等公共名称。本次仿真包由本线程编写的接口可确认，但.25程序是否曾由其他历史协作编写尚无法定论。

已解释局域网发现条件：同一网络且同domain、DDS发现可达时通常能互相发现；不同domain、仅本机通信、防火墙/容器等网络隔离可能阻断。发现接口不证明硬件已上电或有新数据。

## 实际慢速与副本对比

`outputs/h012_performance_20261117/live_ros_rates.json`：10秒实墙时间内/clock37.87Hz、/tf9.39Hz、state和右CameraInfo各3.10Hz，Clock实时倍率0.15767；没有sim RGB image_raw话题。用户进程采样CPU约230%，GPU A5000约75%、总显存约5GB，不等于七路相机在渲染。RAM available约12.6GB，swap虽几乎满但短测几乎没有换页，不能据此猜内存是根因。

使用相同整机、私有域208、独立无视口渲染副本，7路Enable全False、物理240Hz、Graph597节点，测量各100次app.update。每个运行case恰400物理步/1.666667仿真秒，没有改dt。用户窗口一直保持原状；并行窗口负载影响绝对值，因此这些不是用户GUI的精确FPS。结果`component_profile.json`：

| case | 平均ms/update | 说明 |
|---|---:|---|
| 完整Graph、RGB关（首次） |158.658|附cProfile|
| 整张Graph关闭 |21.441|用于隔离ROS/控制Graph相关路径，不是建议这样交付|
| 只停ReadTransforms |156.525|无明显改善|
| 只停CameraInfo节点 |158.150|无明显改善|
| StateRate跳过反馈 |155.379|无明显改善|
| 完整Graph恢复复测 |159.749|无cProfile，重复基线|
| 物理暂停 |0.677|无渲染更新，不是GUI帧率|

明确瓶颈集中在完整Graph及其触发的计算/控制路径，RGB并非主因。不能直接说“TF发太快”或“CameraInfo太多”，这两项单独停掉实测没改善。关整图也可能让驱动不再持续唤醒物理，尚未细分纯Graph遍历、订阅轮询、驱动和物理唤醒成本。Python cProfile仅记录约0.739秒/15.868秒wall，主要剩余在C++/调度路径；没有Tracy/GPU frametime结果，不得冒称已定位某个C++函数。

源码测量只在outputs下，未改变run.sh/USD/发布频率/驱动。功能验收通过不代表实时性能达标；本交付的597节点Graph确有性能缺口，后续应在保留ROS控制及当前240Hz物理约束下，继续隔离订阅、控制器及数据路径并精简Graph。不要仅降分辨率、关RGB或随意改物理步长宣称修好。
