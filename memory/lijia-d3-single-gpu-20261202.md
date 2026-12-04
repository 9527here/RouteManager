# 服务器 D3 1201 单卡工位

2026-12-02 用户要求关闭本机评测、停掉旧工位、沿用 18804。现在服务器 2 号 RTX A6000 上只有一套礼嘉 Isaac Sim 6.2。HTTP 18804，ROS 域 181，DDS TCP 18805。HTTP 根地址跳到同一回合的 18806 网页，网页进程只转发画面。旧 3DGS、Mesh、240 Hz D3、本机 18768 以及过渡 18808/18810 都已退出，旧回合文件仍可查。

实际引用已签收的 12 月 1 日 D3 包，柜体 SHA 为 `ac8f3e3c2a710d88f13650979dc115d06ed4cd4f0d493a005e15efc10e1ebf5a`。运行场景通过默认根 `/D3` 引用，柜体包外的根级总览相机不随之导入。新版急停压入的导向件通过右旋复位关节连到按钮帽，发布校验检查两段实际刚体连接。`ControlDetents` 两个 `OnTick` 的原有输出一起接入仿真物理时钟。

部署运行 60 Hz 物理，机载按需渲染，左右腕原生 1280×720 RGB-D 并使用换算后的相机内参。网页默认暂停，选择右腕与 DDS 共用实际渲染。回验收到右腕网页非黑原图、服务器同机 5 组头部和双腕的同步 RGB-D、局域网客户端收到头部和右腕同戳 RGB-D。订阅退出后 `active_roles` 清空。真实 `/robot/sim/d3_01/joint_states` 三帧全部含 27 个同名关节及递进的仿真戳。此次服务器验证聚焦柜体引用、上网访问、取图和关节反馈。

用户随后确认以原《礼嘉D3_Agent接入说明.pdf》为后续兼容基准。保留 18804 / 181 / 18805、网页 18806、下载和运行客户端的命令、HTTP 与 ROS 契约及按需同戳取图。约定的相机规格变更是双腕 RGB-D 原生 720p。PDF 的 26 个关节是 1130 资产快照，1201 的 27 项反馈仍通过原话题按名称读取。

用户确认本地评测平台不再部署。Isaac 菜单「电力操作评测」直接打开服务器 `18804`。本机评测网页和工作进程停用。

随后在同一个 100 mm 摆位复测右腕。1708×960 原生渲染后缩到 854×480 时，026 还能辨认，027 两行小字显著变糊。正式工位一度以 `LIJIA_WRIST_720P=1 LIJIA_RIGHT_WRIST_1080P=1` 启用 16:9 过渡版，右腕走原生 DLAA 1920×1080，左腕 1280×720。网页右腕和 Agent 共用 RGB，右腕深度为 1080×1920 float32 光轴米制。正式工位的两项图像及 CameraInfo 同戳通过，旧客户端从局域网以原命令实收到一组同戳图。服务器 2 号 A6000 仅运行一套正式 Isaac 工位，旁观容器只转发。[部署实测](../outputs/lijia_factory_eval/right_wrist_1080p_online_20261202/) · [480p 同机位试拍](../outputs/lijia_factory_eval/right_wrist_2x480p_10cm_20261202/right-wrist-480p.png)

[工位](http://10.10.10.9:18804/) · [上线证据](../outputs/lijia_factory_eval/server_d3_1201_720p_20261202/) · [接入说明](../docs/礼嘉D3按需收图.md)

用户要求启用左腕 ROS 收图。新下载的 Agent 运行 `bash run.sh` 默认订阅头前和双腕，显式 `--roles` 仍可限定机位。只更新在线 ZIP 和说明，工位没有重启。局域网实收同戳的左腕 1280×720、右腕 1920×1080 RGB-D 及左腕 CameraInfo，退出订阅后 `active_roles` 清空，再用新版无参数命令实收头前和双腕同戳图。右腕 640×480 的独立对照图由同一 100 mm 摆位渲染，2× 使用 1280×960 后缩小，线上继续使用 1080p。[ROS 验证](../outputs/lijia_factory_eval/right_wrist_2x640x480_10cm_20261202/left-wrist-ros.json) · [同机位 2× 图](../outputs/lijia_factory_eval/right_wrist_2x640x480_10cm_20261202/right-wrist-640x480-2x.png)

用户确认双腕都用 4:3。`LIJIA_WRIST_720P=1 LIJIA_RIGHT_WRIST_1080P=1` 在新正式版生成左腕 960×720、右腕 1440×1080。针孔标定主点分别为 (480,360) 和 (720,540)，头部仍为 640×400。独立工位通过后切换回 18804，域 181 和 TCP 18805 保持原用途，仍在服务器 2 号 A6000 上。正式网页实收 1440×1080，ROS 彩色、光轴深度和双腕 CameraInfo 同戳通过。640×480 并排图的两块图像逐像素保持原样。[4:3 上线验证](../outputs/lijia_factory_eval/wrist_4by3_online_20261202/) · [原生与 2× 并排](../outputs/lijia_factory_eval/right_wrist_2x640x480_10cm_20261202/right-wrist-native-vs-2x-640x480.png)

用户随后指定七路均按各自原比例升到 1080 行。启动使用 `LIJIA_ALL_CAMERAS_1080P=1`，头部四路 16:10 为 1728×1080，胸前和双腕 4:3 为 1440×1080。针孔 K 等比换算；鱼眼系数按 `k_i / scale^i` 换算，保持相同归一位置的入射角。正式域 181 同机共享内存实收三组七路彩色和四路光轴深度，其中两组七路 CameraInfo 与图像完全同戳。网页右腕实收 1440×1080。依旧按订阅采样。[七路上线验收](../outputs/lijia_factory_eval/all_cameras_1080p_online_20261202/primary/ros-rgbd.json)

2026-12-03 正式域 181 新增 `/rm65_robot/sim/left_arm/control/joint_states` 和 `/rm65_robot/sim/left_arm/control/gripper`。左右控制组各有独立时间戳校验、墙钟看门狗和目标数组索引。隔离工位中左 J6 实际达到 0.08873 rad，左夹爪由主关节反馈换算开口达到 114.36 mm；当时右侧最大角变化为 7.63e-6 rad，左右分别复位。正式工位验证四个左右臂订阅和七路 RGB-D 同帧。[动作证据](../outputs/lijia_factory_eval/left_arm_ros_online_20261203/trial/left-arm.json) · [局域网发现](../outputs/lijia_factory_eval/left_arm_ros_online_20261203/lan-graph.json)
