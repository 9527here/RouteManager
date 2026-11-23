# 真机RM65-6F-V（三代）与6FB-V源资产的型号核定（2026-11-17）

用户明确真机铭牌为RM65-6F-V，并确认第三代控制器。不能将源文件名相近当作硬件型号已核定，也不能仅根据后缀断言整条臂运动学不同。

## 官方资料与代际区别

- 三代参数：https://develop.realman-robotics.com/robot/robotParameter/RM65OntologyParameters/ ：6F为老式分体式六维力，6FB为一体式；RM65-6FB-V的d6=184mm。非视觉6F=172.5mm、6FB=161.2mm，页面未单列旧6F-V；不能把非视觉数字套到用户的V型号。
- 四代参数：https://develop.realman-robotics.com/robot4th/robotParameter/RM65OntologyParameters/ ：RM65-6F-V的d6=184mm，其余MDH和三代6FB-V一致。
- 四代V1.0.6版本说明：https://develop.realman-robotics.com/robot4th/releaseNotes/releaseNotesfour/ ：一体化六维力显示名统一改6F、移除6FB描述。ROS快速开始明确四代1.0.6+用65-6f，三代/四代1.0.5及以前用65-6fb。
- 官方MoveIt说明：https://develop.realman-robotics.com/robot4th/ros2/moveit2Config/ ：新一体化结构仍沿用6fb模型/配置文件名，旧6f launch仍表示原六维力结构。四代改名不能直接证明这台三代6F-V的身份。

现场数据缺口为该机匹配的厂家6F-V URDF/CAD或控制器DH及工具TCP设置、末端力传感器/法兰配置。尚未直接访问或控制真机。

## 本地源与20组记录实证

本地6FB-V URDF与当日官方raw GitHub文件逐SHA完全相同：`9da434fd26a2ce36a61cec608dd61c369d8ecbe9f2bc721fe4080a7db7290e3a`。本地joint6 origin为(0,-0.18448,0)，六轴全+Z。CSV是旧B残留，不能拿它反证URDF或再翻J6。

重新使用用户原始JSON的20组joint/tcp_pose，在原先基座约定Rx(-90deg)下复算，不拟合基座/零位。只改变d6作敏感性比较：

| d6 | 最大位置差 | RMS位置差 |
|---|---:|---:|
| 当前URDF184.48mm |0.505706mm|0.484873mm|
| 标称184mm |0.038739mm|0.013414mm|
| 172.5mm（非视觉旧6F示例）|11.499948mm|11.495296mm|
| 161.2mm（非视觉一体式示例）|22.799947mm|22.795293mm|

四种角度差都相同，max0.107672deg。记录强烈支持控制器的运动学接近184mm视觉版，而不是非视觉172.5mm。它不能证明物理法兰长度、型号身份或新硬件测量精度，工具坐标设置仍需确认。J4/J6不能因型号后缀再次反号；K/D像素内参不因臂型号变化，手眼X须核对法兰/TCP参考定义。

证据`outputs/h012_rm65_variant_audit_20261117/variant_audit.json`与五份官方正文快照；搜索服务API鉴权失败后使用可用网页搜索及官方HTML直读，requests必须显式utf-8（默认编码会乱码）。网页工具open缓存未展示最新1.0.6/MoveIt补充，HTML正文及搜索摘要交叉核对。

## 交付状态修正

所有USD保持原SHA，运动链/质量/标定/关节映射未改。源deliver与库内运行版README补充“真机三代6F-V精确型号适配待核定”，区分仿真源链验证和硬件型号等价。另建`H012_整机与双臂_ROS2v2_型号核对说明版_20261117.zip`，旧性能修复ZIP保留。16文件CRC及SHA重新校验，无需重跑未变的动力学；正式硬件等价不标通过。库根入口及交付验收元数据同步新说明版。
