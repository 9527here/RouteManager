# 右腕D435手眼外参已核对并应用（2026-11-13）

## 用户要求

用户要求先核对右臂模型TCP/法兰定义，能对应后应用昨天JSON的手眼X；其它相机保留官方标称参数，在服务查看，先不导出。已在当前18765/exec7580会话完成，无需再次询问TCP。

## TCP定义的证据

`/home/jy/下载/瑞尔曼侧装1.23毫米误差.json`不只含X，还保留20组关节角和TCP位姿。用厂家RM65-6FB-V **MDH**（a3=256mm、d1=240.5mm、d4=210mm、d6=184mm、offset2/3=90°）逐条复算。枚举24个右手轴置换后，侧装基准`R=[[1,0,0],[0,0,1],[0,-1,0]]=Rx(-90°)`唯一对应：

- 20组TCP与**无附加工具偏移的厂家MDH法兰**，位置RMS0.015061mm、最大0.040461mm；姿态RMS0.075332°、最大0.107450°。下一轴置换位置RMS310.69mm，非任意拟合选择。
- 这些是JSON记录与公式的**数值复算残差**，不是新的真机定位精度或手眼精度；样本欧拉角只记3位小数。未拟合未知TCP、未按图像好看反试X方向。
- 本地官方旧URDF的joint6用了184.48mm，和厂家MDH的184mm相差0.48mm，不能将其误认成0.485mm真实工具偏移。使用官方MDH后TCP近似等于法兰，无指垫长度工具偏移。
- 官方来源：https://develop.realman-robotics.com/robot/robotParameter/RM65OntologyParameters/。

## 当前CAD法兰与轴系

当前是外壳版URDF20261112，`right_arm_6_link`原点在腕壳内部，**不是法兰端面**。当前法兰在该link局部`[0,-0.067,0]m`；法兰轴向定义为X=CAD+X、Y=CAD+Z、Z=CAD-Y，即列向量`T_arm6_flange=[Rx(+90°), (0,-67,0)mm]`。

通过当前USD关节框架对照厂家MDH（CAD关节符号=[+,+,+,-,+,-]，CAD基座位置偏差2mm单独归一化），45组零位/JSON姿态/随机姿态的末端差最大1.03364mm/0.07847°。保留原CAD轴线微倾/尺寸差，未改机器人运动学。

另从官方link_6.STL与当前法兰网格的独立Φ4定位孔排除钟向歧义：官方XY中心[17.32412,-17.32411]mm，对应CAD XZ中心[17.33675,-17.31147]mm，映射误差0.01787mm、角差0.04179°。所以不是随意选180°或90°。当前夹爪相对法兰绕Z+90°，夹爪钟向修正仍保留，下出线不变。

旧RobotManager的抓取TCP是“两指垫中点”，旧ROS元数据还写gripper_base_link；它们**不等于本JSON的标定TCP**，未把这套旧角色套到手眼上，也未改其控制契约。

## 应用方式与范围

源码`scripts/apply_right_wrist_handeye.py`。按列向量：

`T_arm6_cameraUSD = T_arm6_flange × I(flange→calibrationTCP) × X(T_tcp_cameraOpenCV) × diag(1,-1,-1,1)`。

最后一项从OpenCV(+Z前、+Y下)转换到USD(-Z前、+Y上)。没有对X求逆，没有省掉67mm端面偏置。只改`right_wrist_d435_rgb_camera`的现有局部变换，并在现有Camera/arm6节点写类型化法兰/TCP/X及来源属性，不新增相机、刚体、碰撞或RenderProduct。右腕RGB实测K/D和640×480保持；所有其它10个Camera局部矩阵前后相同，尤其右腕Depth仍待内部RGB-Depth外参，不复制RGB的X。

新右RGB在arm6坐标的平移为[-0.0809273960,-0.0419964921,+0.0336744216]m。相对原CAD前窗中心预览移动33.9203mm、转向13.9927°；更接近RGB镜头在D435窗一侧的光心，而非原居中的虚拟视角。`routeManager:handEyeApplied=true`仅此一路；get_camera_specs现返回handeye_applied及外参来源。中文面板显示右腕RGB实测内外参，其余仍标称。

`bootstrap_clean_preview.py`已加手眼作者化入口，Camera建完后、Articulation初始化前调用。未来USD导出应保存当前Camera变换与类型化数据；这些属性不要求打开USD再读JSON，JSON只用于作者化及追溯。

## 验证和当前状态

全部证据在`outputs/right_wrist_handeye_20261113/`：`tcp_flange_audit.json`、`flange_keying_check.json`、`official_flange_geometry.json`、`candidate_transform.json`、`application.json`、`final_state.json`、前后/最终RGB及服务视口截图、`motion/`。

- 真实PhysX固定基座/正常重力空载9.2秒、2208步/240Hz；仅右腕第6轴±25°，夹爪0/0.35/0.7rad开合。
- 138个RGB/ID样本双指及两垫丢失0，最小机构10317像素、指垫83像素；相机实际渲染转角跨度约49.9985°，跟随误差≤0.2031mm/0.05593°。
- **画面两指更贴近下沿，部分轮廓裁切**，不能称完整两指全程在画面中央。没有为了改善构图私自改实测K/D或X。不是全腕范围/任意轨迹验收。
- 手眼原报告平移一致性RMS仍是1.2262mm，不因上述数值复算或仿真跟随而变成0.015mm真机精度。
- 当前暂停在右腕真实标定视口，Sensor常更0（只有视口渲染），49DOF/58刚体/22原生mimic健康；灰身、白腕、黑金属双指/银白销轴、下出线均保留。
- 四个旧USD SHA未变，本次仍**未导出**。

## 用户追问左右视角与重复文件（同日后续）

新发`/home/jy/下载/瑞尔曼侧装1.23毫米误差 (1).json`与原文件**逐字节一致**，SHA256仍2f3ba27d84eaee20fd24eec977bcc0f2ea0f97e57e00dbcda1e357c232302ed0。binding仍为rm65_robot/real/right_arm、right_hand_camera、Domain58，只含这一路右腕RGB的K/D和T_tcp_camera X；不是左腕/胸口/深度模组的新标定，顶层intrinsics是同一组参数的重复存储。

已再次只读检查当前服务，证据`outputs/right_wrist_handeye_20261113/current_left_right_parameter_comparison.json`：左RGB640×360、标称K（fx465.603/fy468.916）、CAD挂载/下俯15°；右RGB640×480、实测K（fx607.599/fy607.657）、已应用手眼，局部光心相对旧预览移动约34mm且朝向差14°。左右针孔FOV估算为69×42°和55.55×43.10°（右有实测畸变），所以画幅、取景宽度和指爪在画面中的位置本就不同。两侧Depth均640×360、87×58°标称，均未套用RGB X。未根据这次问答改动任何相机或复制右标定到左。
