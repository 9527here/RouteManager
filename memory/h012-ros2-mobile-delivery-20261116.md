# H012 ROS2与四舵轮移动版交付（2026-11-16）

后续当前交付为`outputs/h012_english_names_20261116/`的英文节点四文件简版，见`h012-english-simple-delivery-20261116.md`。本篇记录前序来源及详细验证，多入口工具包不再作为最新交付。

## 当前交付与用户决定

最新目录`outputs/h012_mobile_complete_20261116/package/`，最新压缩包`outputs/h012_mobile_complete_20261116/H012_整机与双臂_ROS2移动版_20261116_域58统一版.zip`，59,865,645字节、37文件，ZIP SHA256 `06163943ae65fdbcc45c19f5043120ced07f021f8f59c58558f6a1ce3e9cf79b`。此前各版ZIP保留，七个USD/USDA入口哈希相同。

文档修订要求：说明采用第三人称陈述，不出现“同事”等转发对象表述。新增`验收指南.txt`（文件→加载→ROS2/关节/夹爪→RGB/TF→移动/停车，逐项命令及通过判据）和`校验文件包.py`（纯标准库，当前校验36个清单文件，不把完整性冒称物理验收）。当前启动与验收全部使用58，原181独立验收示例已撤销。七个USD/USDA入口哈希均未改变；校验工具已验证损坏/缺失/空清单/必要项缺失。“验收说明版”解压复核证据`validation/document_revision_validation.json`。

固定域政策（最新明确要求）：用户要求“启动脚本和验收指南里的ROS_DOMAIN_ID都统一成58，启动时自动设置，再重新打包”。Shell现使用`export ROS_DOMAIN_ID=58`而非默认回退；Python入口在SimulationApp/ROS2初始化之前写`os.environ['ROS_DOMAIN_ID']='58'`，即使继承181或其他值也强制58。其他ROS查询终端仍需各自export58，脚本不改变父终端或已经运行的GUI。已验证Shell继承未设/58/181/0/999/abc均打印58；直接Python入口继承181在真实参数解析--help之前被改为58。未改USD，未为这项环境设置改动重复历史全身动作，也未新增同域整机发布器干扰当前GUI。证据validation/domain58_policy_validation.json；原始测试JSON的历史私有域保持真实，并在验证结果.txt明确属于历史记录。还发现验收指南残留旧解释器占位导出，现已彻底清除，采用自动检测与--check-env。三个现有解压目录的脚本/文档/记录/清单均已同步并校验36项通过，变化前的小文件备份位于validation/domain58_sync_backups/；当前GUI未被重载。新ZIP解压后继承181仍检查为58。

启动修正：旧指南含可复制的`export ISAAC_PYTHON=/path/to/isaacsim/bin/python`，实际执行后固定版报“没有那个文件或目录”。不得再把无效占位路径作为可执行命令。启动脚本现自动检查环境，优先显式有效解释器，再当前env/常见micromamba目录/SDK/PATH；只对已知占位值回退，真实无效显式值明确报错。探测只读包元数据，不启动Kit，必须是6.2/Python3.12且有配套ROS库；`--check-env`可独立检查。清理系统ROS的PYTHONPATH/LD_LIBRARY_PATH仅影响子进程。已测未设值、旧占位值、显式正确值、无效值、系统Python五种情况。保持原占位值，在用户当前解压目录真实启动fixed、无头240次更新后正常退出0（私有Domain190）；证据`validation/launcher_env_detection.json`和`launcher_autodetect_fixed.log`。该目录启动器/文档/清单已同步，文件校验33项通过；不需要重新下载即可重试原命令。七个USD入口未改。

入口：`h012_mobile_scene.usd`（地面/灯光/240Hz场景，相对引用`h012_mobile_robot.usd`）；`h012_full_robot_fixed.usd`；`h012_dual_arms.usd`。三个`*_legacy.usda`强覆盖入口切换为用户参考robot包的相机话题/frame。包内中文启动器可选mobile/fixed/dual、legacy相机、按需RGB；不用RouteManager、外部JSON或工程模块。移动版2个纯标准库ScriptNode内嵌USD，固定/双臂0脚本节点。

用户要求参考`2026-11/robot/`完整包补ROS2、移动底盘；后来明确“雷达先不做吧”，最终无RTX lidar、点云发布、估计雷达TF。新源URDF28link27joint没有独立雷达link/joint，雷达外形合在base_link.STL。将来应向结构索取含base_link父节点的固定安装xyz/rpy、光学/测量原点、轴向/单位；独立零点URDF不够。

夹爪用户纠正为**0～0.12米**，JointState.position[0.1]为100mm，取代早先0～1猜测。新`/rm65_robot/sim/{left,right}_arm/control/gripper`用米；用户参考完整包的旧`/robot/sim/driver/.../gripper_command`实际是raw rad，不是此前本工程旧Float32的1～1000。不要混用。新USD还保留旧控制/反馈端点，旧分组反馈用`*_gripper_right_2_joint`别名，实际USD主动名仍`*_gripper_joint`。旧包额外两个腕相机旋转关节在新CAD没有，未虚构。

## 沿用与边界

从11-13升降修正版继续：原默认姿态/配色、头部碰撞、lift[-.48,0]m、躯干禁后仰、头yaw±15/pitch[-1,60]°、22条PhysX原生Mimic、相机安装/标定保留。固定/双臂原属性严格比较，仅Camera tickRate从0设15；不重扫全身组合。Camera图标隐藏，整机7RGB/双臂2RGB，全部默认不渲染。

右腕640×480实测K/D和手眼外参；左腕按右腕复制K/D及镜像安装，是derived参考；胸K/D实测、外参CAD（用户要求先不处理）。头部官方标称近似；三路F-theta CameraInfo为自定义`ftheta_nominal_rad_per_pixel`、K[0]=0、原多项式，不能冒充OpenCV标定给image_proc。

内参复核：对新给出的微信目录`2026-11/瑞尔曼侧装1.23毫米误差.json`直接解析，与三个交付模型及当前解压固定整机USD逐项读回比较。文件SHA256 `2f3ba27d84eaee20fd24eec977bcc0f2ea0f97e57e00dbcda1e357c232302ed0`与相机calibrationSourceSha256相同；OmniLensDistortionOpenCvPinholeAPI已应用，实际fx/fy/cx/cy及5项D、640×480 imageSize和ROS CameraInfo节点均匹配。K最大浮点量化差2.81512e-5像素，D最大差3.82464e-8；左腕同值且明确mirrored_right_calibration_reference。只读检查，未修改USD或当前GUI；证据`validation/current_json_intrinsics_check.json`。

UI通用Lens面板显示Focal Length=1、Horizontal Aperture≈1.05333、Vertical Aperture≈.78992时，不是未写入K：`scripts/mount_shell_cameras.py:apply_confirmed_right_intrinsics`明确取f=1归一化，Aw=640/fx、Ah=480/fy。按fx=W*f/Aw、fy=H*f/Ah可还原607.599/607.657（GUI小数截断有误差）。主点cx/cy和D从已启用的`omni:lensdistortion:opencvPinhole:*`读取，通用apertureOffset=0不能据此判断主点仍居中。这个f=1是等效投影尺度，不可宣称真实镜头焦距为1mm；物理焦距需要传感器像元尺寸等额外资料。

代码读取工具：包内`检查相机内参.py`的`inspect_stage`只读Stage实际属性、K/D/尺寸、Lens反算fx/fy、ROS CameraInfo及可选JSON比较；`check_current_stage`供Script Editor读取当前窗口及未保存Session。菜单由6.2已安装`omni.kit.window.script_editor`配置定义为Window/Script Editor。交付USD直接打开后可用其rootLayer.realPath的父目录定位工具，runpy.run_path导入不会创建SimulationApp。命令行`bash 启动ROS2仿真.sh --check-intrinsics`读取已保存文件；可加--usd、--camera、--calibration、--report。已验证JSON数值匹配、独立测试进程中的Session fx+10被读出且判不一致、Clear后恢复通过、模型文件哈希不变。证据`validation/intrinsics_tool_validation.json`、`intrinsics_tool_cli.json`。当前用户解压目录已同步工具/文档/清单，35项校验通过；同一启动器旧fixed入口240更新exit0（Domain194）回归通过。当前GUI未重载或修改，图像投影标靶误差未在该参数工具中验证。

GUI“没有话题”排查：2026-11-16原生Full GUI PID2266368（非包内启动器）直接打开“启动修正版”下的h012_mobile_robot.usd。日志kit_20261116_145650.log证明Bridge已启用、PhysX已激活、Play触发发布器；未设ROS_DOMAIN_ID时Context日志明确使用输入58。该进程确实加载系统Humble的rcl/rmw/fastrtps库，但不能据此断言故障：独立系统ROS终端在58实际收到/clock、base/status及640×480右腕CameraInfo；默认daemon和--no-daemon列表均有sim话题，发布器计数1、节点_H012Humanoid_ROS2_Graph_Info_right_hand_camera。域181未发现sim话题；它是指南的独立验收域，不能与此GUI58混用。原查询终端的域/发现状态未观察到，初始无话题现象检查结束时未复现，不可冒称已证明缓存故障或库污染。另在私有193运行干净启动器，跨进程系统ROS订阅同样通过，K/D与当前GUI完全相同；辅助进程退出0。仅只读现有GUI，未重载/停机/修改模型，未向真机发布控制。证据validation/current_gui_external_ros_validation.json、current_gui_camera_info_domain58.yaml、external_ros_clean_camera_info.yaml。以后ROS CLI读CameraInfo可显式给sensor_msgs/msg/CameraInfo并使用--once，topic list加--no-daemon --spin-time 5排除发现缓存影响。

**120mm仍未物理对齐**：厂家changingtek-master CTAG URDF主动R2为0～.7rad，当前模型全开指垫真实间隙约86.380mm。新接口分段逆映射并饱和到资产上限，0.1/0.12米请求都只能约86mm；反馈如实反映模型。零角度仍约.5mm间隙。未拉伸CAD或越过厂家URDF限位来伪造120mm，后续须厂家确认完整行程模型。

## 关键修法

- 基础原生Graph：Clock、49/36DOF全状态、按实际部位的名字命令/分组反馈、7/2 RGB与CameraInfo、link TF+ROS光学TF；Context读环境Domain，默认58。新namespace`/rm65_robot/sim`，绝不写/real。旧robot包静态检查，不执行其脚本；旧七相机文件头部4路inactive且缺CameraInfo、雷达有远程USD依赖。
- **反馈顺序不能假设**：IsaacReadJointState顺序可不同Legacy Articulation.dof_names。按传感器jointNames用原生ArrayFindValue找每个索引；此前硬编码索引令旧夹爪反馈错到.7rad。新/旧分组均已修正。
- Graph直接Controller.set/connect需`update_usd=True`或集中SET_VALUES；否则只改运行值、重开丢失。Generic ROS2Publisher的messagePackage/subfolder/name必须持久写入。动态string端口应复制已解析类型，BaseDataType.STRING不存在。
- 相机variant因层强度/缓存不可靠，改为强覆盖legacy入口。包装层必须显式metersPerUnit=1、upAxis=Z、kilograms=1；不能假设继承。所有入口时间0～1e6。
- 移动版删除world_to_base锚并同步IsaacRobotAPI的robotJoints登记，允许根自由运动，上移.332m落地。原RR舵座质量/惯量0，暂复制同型FR质量2.0502906kg及局部COM/惯量，明确非实测。舵驱动50/2/20、轮0/30/40来自参考包，仅仿真参考。
- **±.051m轴接头不是胎面偏心**：实际轮胎网格几乎抵消该偏移，胎面接触中心横向偏心只有±.0002904m。半径.15939472m，转轴x约+.25011/-.24989、y±.2425，舵轴-Z、轮轴左右异号。不能直接照抄旧常数。
- 内嵌四舵轮控制只写电机目标：实际停轮→平滑对舵→稳定起步，平移分支平衡净舵扭矩、闭环保持朝向；.5墙钟秒watchdog、手臂home±.08rad互锁、限速vx/vy.15/wz.25。对舵放行yaw窗口1°；过紧.006rad曾使转向后前进永久等待，已改并增加“先证明行驶再测超时”断言。已有场景需240Hz及60Hz控制门，不把60Hz失败原型当通过。
- 移动TF去掉base→base自环，ReadTransforms相对base发布子树，额外从同一原生里程计发odom→base_link。Odom原点是开始时基座，不是世界离地高度。
- 关闭工具必须先timeline.stop、更新清理后app.close。完整动作断言通过后，旧工具直接Play中close_stage曾exit139；TF重复验证与包内启动器采用Stop再Close均exit0。不要把关闭期崩溃掩盖为完整进程通过。

## 实测证据

`outputs/h012_mobile_complete_20261116/validation/`，最终包`验证记录/`只复制有效结果，历史失败仍在本机。Isaac6.2/PhysX、隔离ROS库与私有Domain，不操作真机。

- `release_core/core_validation.json`：固定整机49/双臂36DOF命令、22Mimic、升降/CameraInfo通过；原生指垫三角网格间隙30.010/50.001mm；请求100mm饱和86.380mm。Mimic关系误差最大.001193/.000297rad。
- `release_mobile_verified/mobile_validation.json`：纯ROS Twist依次前后、左右平移、左转、再前进、真实行驶后停止发指令；无瞬移。横移yaw最大.024274°，转向+.156583rad，odom对齐初始原点后对原生基座最大误差.5573mm。6次停车末段>.25sim秒，最大XY跨度1.891mm/轮角.014525rad；超时后额外位移约9mm，不能说瞬时刹停。断言通过后该旧工具关闭时exit139，关闭流程已修正；不要误报该整进程exit0。
- `mobile_tf_validation.json`与`mobile_tf_clean_exit.log`：72frame、无自环/多父，379组同时间戳Odom/TF矩阵误差0；右腕-.12rad时光学转动.11984008rad；工具正常exit0。
- `release_images/`及`release_dual_images/`：直接USD+Play、不建World/不重建控制图，7+2 ROSRGB独立开关、分辨率/帧名/K/D、关闭停止发布、切换后机械臂仍可控制通过。临时色块仅测试Session层，不代表任意姿态两指全程可见。
- `release_legacy/legacy_validation.json`：旧6轴完整命令、18DOF反馈/别名、旧raw rad与新米制、旧RGB话题/光学frame通过。
- `asset_audit.json`：7入口依赖/关系/连接/7或2隐藏相机/22Mimic/0或2脚本均通过，无外部资产或雷达。`render/`最终RTX两图已人工检查，保留姿态配色，无巨大相机图标。
- `launcher_validation.json`：复制到带空格新路径，启动器移动版默认RGB关闭，240更新后Stop/Close正常exit0，不依赖原工程。

移动模型SHA `e8636508c125d4053eb9dbe327f9f38e8a8cb0db96bfe51f03c488625be129e4`；固定整机`163bb06ac902d2b57dd52d7696b4c654ddf39b801da45505426a46400ce9473d`；双臂`b8d5d877541d1add3d0dc96129d8f4073a616fd07af6f99959a555cbc9a22a7c`。移动场景hash不能替代其引用模型hash。

仅平坦空地/当前运输姿态低速验证，不是Nav2/自动避障、任意全身组合防碰、真机规格认证或实时帧率保证。后续不要把中间`h012_ros2_graph_20261116/package`当最新完整交付。没有启动/替换用户18765服务，未提交/推送杂乱工作区。
