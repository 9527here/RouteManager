# H012官方RM65组件装配版（2026-11-17，当前交付）

> 后续性能补充：用户实际运行反馈卡顿，已测得无RGB/无视口副本约160ms/update，整张ROS2 Graph关约21ms。当前功能正确性通过，但597节点Graph尚未达到实时运行要求，见[性能与域号诊断](h012-performance-domain-diagnosis-20261117.md)。本轮诊断未修改该交付。

用户明确要求：手臂以官方RM65 URDF为准，本体保留结构导出模型，夹爪和相机独立挂载；先核对J4/J6/零位/控制器与肩部，再多姿态法兰/TCP验证，更新USD和映射说明。同时安装新URDF拆出的雷达。已完成，旧交付及原始CAD/URDF均未覆盖；未改活动服务或真机。

交付目录`outputs/h012_modular_rm65_20261116/deliver/`。ZIP同级`H012_官方RM65_整机与双臂_组件装配版_20261117.zip`，35,582,540字节，SHA256 `beaffa552b5c8aac1f71f49a26083c08778ad817518001c19ab65aec92ceaef2`。15文件：整机、双臂、run.sh、短说明、关节/安装说明、81帧TF树SVG，加components下9个USD。正式脚本仍自动域58、RGB默认关；整包保留components相对位置即可移动，无外部JSON/网格/纹理依赖。

最终整机SHA `12c3ea5612f1a231e7b476d8afe732b0b4db8c2af7e7f12e3d8e0df003f289ff`；双臂`3dab9898246d2c8f6d7257fd8a4eaab111595e9aad1d34d53065e3ff4f1f4777`；本体组件`0a49d9e32e90b94f1357f1a5e635176a50220acdb02e028b24b1f9d8fe2e3697`。

## 官方定义与安装

官方来源`assets/RM65-6FB-V/urdf/RM65-6FB-V.urdf`，SHA `9da434fd26a2ce36a61cec608dd61c369d8ecbe9f2bc721fe4080a7db7290e3a`。只采用joint_1～6，不引入原包额外的相机转台。两侧统一官方+Z轴、原origin xyz/rpy、原限位/力矩/速度；ROS q直接用官方rad，零偏全0，不在外面反号。旧原CAD角度需按[+,+,+,-,+,-]迁移一次；前序“关节方向统一版”已是官方角度，无需再次转换，但旧CAD FK几何不可沿用。

`work/definition_audit.json`：两侧各枚举64种符号映射，用零位、20条右腕JSON记录及80组随机角度验证。最优均为上述映射。CAD零轴来自选定SolidWorks基准轴，不能据文件编造具体导出按钮操作。左侧只有结构/公式依据，没有左臂真实采样。

肩部`T_torso_officialBase`列矩阵：右R=[[-1,0,0],[0,0,-1],[0,-1,0]]，xyz=(-.004669399932,-.148000005960,.231999993324)m；左R=[[-1,0,0],[0,0,1],[0,1,0]]，xyz=(-.004669361748,-.061999998659,.231996655464)m。来自原肩部固定关节乘CAD→官方基座登记，非末端目标拟合。官方底座与结构网格包络最大差<.03mm，表面顶点中位差约.035mm。torso原点不在对称面，Y数值不是简单±。J1沿轴的link原点可以不同（CAD .1365 vs官方 .2405），不能误判成肩部零位偏移。

官方arm_6_link原点就是法兰；旧CAD arm6在腕壳内部，迁移时用F_R=[Rx(+90°),(0,-.067,0)]、F_L=[Rx(-90°),(0,+.067,0)]换坐标。夹爪挂载约Rz(+90°)、零平移。右RGB现相对法兰直接为X*diag(1,-1,-1,1)，不再重复67mm。左右flange_frame、calibration_tcp_frame显式写入USD和TF；标定TCP=法兰，不是指垫抓取TCP。

JSON20条与本地官方URDF复算max .505706mm/.107672°，RMS .484873mm/.075386°。官方URDF d6=.18448、厂家MDH=.184，差.48mm原样保留；不是新真机精度。右K/D/X保持，左仍右标定复用/镜像派生，胸实测K/D+CAD外参，头部标称。

## 组件与本体

裸臂rm65_left/right.usd各7个官方惯性，质量7.21334kg，无额外articulation root；总装仅一个root。力矩60/60/30/10/10/10Nm，速度3.14rad/s，限位±[3.106,2.2689,2.356,3.106,2.234,6.28]rad。刚度/阻尼保留仿真参考，不称厂家实测。

ctag2f120_left/right.usd保存厂家夹爪、下格兰头/短线、黑金属/银销及22个原生联动；d435_wrist_left/right.usd保存定制腕盖/银色相机和原K/D/X，根坐标为法兰。定制腕盖替换总装中的厂家腕盖可视/碰撞，裸臂原件仍保留。含定制腕盖/相机的CAD聚合腕部0.20976kg只在总装覆盖，不污染裸臂0.14434kg。移除相机需同步移除该聚合物性覆盖并恢复厂家末端可视/碰撞；改变接口/机构需同步Graph/TF/联动。

本体保留已有躯干禁止后仰、头部碰撞/保守限位和lift[-.48,0]m、移动底盘。总装姿态/控制契约元数据直接写主USD，不仅继承本体，便于以后换本体文件。

雷达按新URDF四处固定CAD安装系接入，Geometry/碰撞作为base_link固定子结构，/tf_static已发布：LD1右避障(.00010683,-.22713,.14562)，LD2前(.30795,-.00021766,.03571)，LD3左避障(.0011068,.2271,.14562)，LD4后(-.37926,.00028206,.11709)，rpy均0。前后CAD标识mid-360s_fov，不再猜XT32。新底盘410959面+四件122980面=旧533939，避免重复外观；原底盘聚合质量保留，不重复加传感器质量。前后CAD质量约.00021268kg不当硬件规格。只有模型/碰撞/CAD安装TF，没有测量系、点云或推测扫描配置；型号及安装→测量变换仍需资料。

## 原生验证与最终文件溯源

工作证据集中`outputs/h012_modular_rm65_20261116/work/`：

- native_full/native_dual各每侧202组独立FK，max约5e-8m/1.4e-7rad；各26条原生实测法兰检查，max .000516mm/.000570mm，约1e-6rad。实际引擎PhysX，未写初始q、未加软件符号映射；两侧J4/J6各+.06rad正向cos>.9999997，多轴组合与右J6负pi分支通过。整机默认误差max .000180rad。
- core_dual：夹爪30/50mm物理网格间距.0300095/.0500006m；22Mimic max关系差.000148rad，100mm请求饱和原机构约86.38mm。右J6跨负pi到-3.26159rad跟随通过。
- wrist_rgb：实际整机两腕640×480/K/D/光学frame，RGB关闭停止发布、切换后控制通过。两指机构入镜但下沿部分裁切，未为构图改实测X/K，不承诺全范围完整居中。
- mobile_smoke：.03m/s真实前进.0602018m，停稳末段XY跨度max .299mm；无瞬移，49DOF，7RGB。
- 整机完整TF81帧80边、单根odom、无重复父/环，4新雷达安装frame及4法兰/标定TCP frame均收到。双臂54帧53边，固定世界根是world，不能误按torso_link为根而漏算固定世界边。
- portable_validation：复制到含空格目录重开，整机9层、双臂8层，全在包内，无外部非USD资产或未解析依赖；全部相机光学属性与前序逐项相同，58个本体碰撞过滤表逐项保持，裸臂物性与官方相同。
- render_verified：前后侧顶+双臂5张1280×960非黑图；普通Kit透视观察，未加机器人Camera，未写回模型。最终启动器用一份只改域58→206的临时副本直接运行最终USD，正常进入Play并关闭；正式run.sh从继承域181自动设置58的--check-env通过。

运行验收的原始主USD SHA为9eed0e96.../c69b5d75...。之后只将总装根属性显式固化到主层，修正新底盘的渲染法线/废弃涂色UV；metadata_normals_validation、render_primvar_validation证明除指定base渲染primvar外，全体物理/控制/状态/相机/变换/关系语义哈希不变。最终依赖SHA由portable及render逐项核对，final_delivery_validation又验证运行→元数据→渲染修正→最终包链路，不可仅因主文件哈希改变就说未验证物理。

验证全部私有ROS域206/207，未发送/real控制。全新包15文件ZIP CRC和逐项SHA通过。真实左右编码器零位/全身任意组合碰撞、完整120mm夹爪机构及实际雷达测量系仍未现场核定。

## 实施中捕获的坑

1. 跨组件碰撞过滤属于总装。纯本体移除悬空arm目标后，必须在总装恢复原58个FilteredPairs表；否则立柱大凸包把肩部包住，J1/J2启动偏.11/.13rad，接触冲量达约1333Ns。已读取原生接触对定位，并恢复原过滤而非增大驱动力或关闭全局自碰。
2. Sensors下面还有Scope分组，Camera不是直接子节点。换CAD腕壳→法兰坐标应将共同Sensors改Xform并挂F^-1，不能只遍历直接Xform子节点而漏掉Camera；static X检查能捕获漏转。
3. 替换底盘三角形后，导入器的primvars:normals是索引法线，不能只写Mesh.normals或误找单数primvars:normal。旧indices有533939个，须改为新410959个未索引uniform法线；旧h012_st/ld_st按旧面号的UV应移除（机身统一灰），否则Hydra报告normal buffer不匹配。
4. 6.2的JointStateAPI在PhysxSchema，PopulateRobotSchemaFromArticulation在usd.schema.isaac.robot_schema.utils，非技能片段里展示的根模块导入位置。
5. capture_viewport_to_file.wait_for_result后需renderer_capture.acquire_renderer_capture_interface().wait_async_capture()完成异步写盘；否则立即PIL.open会FileNotFound，但退出进程后PNG又出现。官方viewport.utility测试也明确这样等待。

源码为scripts/build_h012_official_assembly.py、audit_h012_rm65_definition.py、validate_h012_official_assembly.py；前者CLI接source/official-urdf/structure/output，不在运行包增加额外依赖。源代码未提交/推送，原服务/config/旧4文件包未切换。
