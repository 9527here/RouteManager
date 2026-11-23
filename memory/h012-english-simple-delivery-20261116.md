# H012英文节点四文件简版（2026-11-16，当前交付）

后续当前交付已更新为`outputs/h012_controller_angles_20261116/`的关节方向统一版，见`h012-controller-angle-alignment-20261116.md`。本篇英文简版是前序CAD角度定义来源，不能再按本篇原角度直接与控制器转发。

用户要求节点和相机菜单英文，并明确参考`2026-11/robot/`的完整交付状态，“不要整复杂了”。

当前目录`outputs/h012_english_names_20261116/deliver/`，ZIP为同级`H012_整机与双臂_USD_英文命名简版_20261116.zip`。31,354,215字节，仅4文件，ZIP根H012_USD；SHA256 `3bee23ef9230e38483973339529545240a765e97e2c2f30da8d6a445bd28a182`。

- `humanoid_robot.usd`：移动整机、地面/灯光/240Hz物理场景，扁平成独立单文件，49DOF、7RGB、2内嵌底盘脚本。
- `humanoid_dual_arms.usd`：独立双臂，36DOF、2腕RGB、0脚本节点。
- `run.sh`：唯一脚本，Shell自动检测6.2+内嵌Python；`bash run.sh`整机，`--model dual`双臂，--camera按需RGB、默认全关；强制ROS域58，--check-env独立检查。
- `使用说明.txt`：短说明、ROS接口及原有硬件/标定边界，第三人称，不提转发对象。

整机SHA `76cbfaada404be4ac2d6a48625f595927c6cdedfa255978bd5caa5e66c5723dd`；双臂SHA `2d512706f63338d1e93456f1f259889820a31e03add163d528b895d3cfbcd1c8`。开发脚本、旧新对照CSV、历史报告、预览图全部保留工作目录，不打入ZIP。旧交付及当前GUI所用USD没有覆盖；需要重新打开新文件才能看到新标签。

## 命名修正

实际相机Prim名已是英文，但displayName是中文，导致Cameras菜单中文。当前所有Prim名/displayName均ASCII，相机菜单为Right/Left Wrist D435 RGB Camera、Chest Gemini 335L RGB Camera、Head Front ZED X RGB Camera及Head Left/Right/Rear ZED X One S RGB Camera。

Y5/Y6/Z5/Z6是CAD几何导入名，不是额外关节。此资产Y6是可视组，Y6_1是CollisionAPI/guide网格组；_1是同名编号，不应泛化为所有_1都是碰撞。按所属RigidBody/CollisionAPI改为right_arm_6_visual/right_arm_6_collision和对应*_mesh；SJ/XB/TB/YB/ZB/ZX/CL及ctag2f120_R/L几何代码也清理。BlackWristShell实际为银色相机/支架表面，改wrist_camera_mount_surface。

固定整机/移动资产各259处路径改名，双臂195处；Usd.NamespaceEditor自动修复关系/连接。物理link/joint名、相机真实名/挂载、ROS接口不变。逐属性按路径映射归一化哈希一致：几何点/面、Xform、材质/绑定、碰撞、质量惯量、K/D/外参、驱动/限位、22Mimic均未改。最终两USD无外部引用/资产，全部关系/连接有效，保留1 articulation root。

## 内部验证

`outputs/h012_english_names_20261116/validation/`：

- `delivery_static_validation.json`：最终单文件与来源场景的归一化属性哈希一致、所有名字英文、旧CAD几何代码消失。
- `core/core_validation.json`：改名后固定整机/双臂ROS控制、转腕、30/50mm夹爪/100mm饱和、22Mimic、升降、全部CameraInfo通过；最终双臂字节相同。
- `dual_images/rgb_validation.json`：最终双臂2腕RGB/CameraInfo及开关后控制通过。
- `mobile_smoke_validation.json`：最终整机无World/外部控制器/瞬移，ROS Twist .03m/s前进.060224m，零速后末段XY最大跨度.2612mm、轮角<.001652rad；49DOF/7英文相机/右腕K通过。
- `render/`两张最终文件RTX图已人工检查，原姿态颜色和隐藏Camera图标正确，文件未改。
- `bootstrap_probe.log`：run.sh验证副本仅把58替换198隔离当前GUI；反向替换与正式脚本逐字节一致。带空格路径启动整机240更新、exit0，独立ROS终端收到CameraInfo；正式脚本继承181仍打印58。当前GUI未重载/修改，未向真机发布控制。
- `final_delivery_validation.json`：4文件/ZIP CRC与内容逐字节复核及SHA。

继承边界：夹爪CAD全开约86mm未对齐真机120mm；左腕复制右腕K/D并镜像参考；胸外参CAD、头部标称/F-theta非逐台标准标定；底盘物性/增益部分为已标记的仿真参考，仅低速平地；lift[-.48,0]m、躯干禁后仰、头部碰撞和保守限位保留，不是全身任意组合/真机认证；雷达仍暂不做。不能因“简版”隐去这些事实。

RGB开关说明：用户直接打开USD、未开RGB却能从Cameras菜单查看各相机。菜单切换是主视口借用该Camera的视角渲染，停着仿真也可观察；不等于七路Sensor采集同时工作。`scripts/h012_ros2_graph.py`中Enable_*同时连接CreateRenderProduct.enabled和ROS2CameraHelper.enabled，控制传感器采集/图像发布，而非删除Camera或禁止视口。只有一个视口时其当前选中相机在绘制，视口本身仍耗GPU。应看image_raw是否持续有消息判断ROS图像输出；CameraInfo仅参数，不代表RGB采集。也不能仅凭无ROS图像话题断言所有后台RenderProduct均无活动。采集画面的分辨率/裁剪以实际image_raw为准，可能与主视口不同。

右臂控制器符号差异复核：用户截图询问“H012与RM65的J4/J6正方向相反”原因。读取当前整机SHA76cbfaada...的USD关节localFrames（来自TF提取记录）与官方RM65-6FB-V URDF，在已核定CAD←MDH基座旋转下比较零位正轴：J1余弦1，J2/3/5约+.999999736，J4/6约-.999999999966；右臂映射[+,+,+,-,+,-]与11-13手眼audit的45姿态FK核对一致（最大1.03364mm/.07847°，非真机精度）。源CAD右Y4/Y6轴本就+Y，官方同基准为-Y，改名/对称待机没有改变这些定义，非此次USD英文化或夹爪安装180°引入。当前原生ROS2位置控制Graph仍直接接position到ArticulationController，保留CAD角度；同名话题未自动完成真机角度符号对齐。不能直接无映射转发真机角度，也不能把右臂结论套到左臂。该次仅只读说明原因，未改模型/接口或驱动真机。证据outputs/h012_tf_tree_20261116/work/right_arm_axis_sign_recheck.json。后续若统一控制器语义，必须同时核对零位/安装/法兰与命令、反馈、IK的一致映射，避免多层重复取反。
