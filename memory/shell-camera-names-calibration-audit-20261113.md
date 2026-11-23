# 外壳人形相机语义命名与标定复核（2026-11-13）

**同日后续：右腕RGB手眼X已根据JSON20组记录、厂家MDH及法兰定位孔核对后应用。以下“X未应用”描述的是改名时历史状态，当前以[right-wrist-handeye-applied-20261113.md](right-wrist-handeye-applied-20261113.md)为准。**

## 用户要求与当前结果

用户要求相机也按实际位置、型号改名，并询问昨天误差JSON是否已标定、所有内参是否与真实官方对齐。实际Camera节点及7组硬件节点均已改名，界面显示中文位置+型号；保持CAM编号和`left/right_hand_camera`等旧角色为接口别名。

7组名称：`head_front_zed_x`、`head_left_zed_x_one_s`、`head_right_zed_x_one_s`、`head_rear_zed_x_one_s`、`chest_gemini_335l`、`left_wrist_d435`、`right_wrist_d435`。11个Camera叶节点均有完整位置/型号/流名后缀，如`right_wrist_d435_rgb_camera`、`head_front_zed_x_left_rgb_camera`。新属性`routeManager:cameraName/location/intrinsicsSource/handEyeApplied`标清来源，root相机关系同步。

源码`scripts/name_shell_cameras.py`只负责初始化前命名与记录迁移；`mount_shell_cameras.py`面板及抓图别名支持语义名称，get_camera_specs保留旧角色key并添加name/display_name。当前重建入口仍是`outputs/ctag_gland_preview_20261113/bootstrap_clean_preview.py`，先补件/材质、命名，后构造Sensor/Articulation；原runtime_restore.json保留旧路径作为来源，不能覆盖成新路径再对旧USD直接读取。

## 标定结论（不能混淆）

仅右腕D435 RGB已应用用户确认的640×480实测K/D。当前USD实际属性读回与`/home/jy/下载/瑞尔曼侧装1.23毫米误差.json`SHA256 `2f3ba27d84eaee20fd24eec977bcc0f2ea0f97e57e00dbcda1e357c232302ed0`一致，误差只为USD Float约3e-5px量级。

- K fx607.5989782638869、fy607.657193678456、cx317.9192315928014、cy247.75804132724159。
- D=[0.04848720688682414,0.6111390875502786,0.002703556064946162,-0.005229286036178439,-2.1723900223771633]。
- JSON中1.22620639675mm为手眼固定目标一致性平移RMS；内参重投影RMS为0.0456807406286px，不是同一个误差。
- JSON的X明确为T_tcp_camera，**仍未应用**。当前外参沿用CAD安装/用户授权视野调整；需要真实TCP相对法兰定义才能正确映射，不能冒称整个JSON都已对齐。
- 左腕、头部、胸部以及所有深度仍为型号名义FOV推算/拟合，非逐台厂家K/D。ZED鱼眼用F-theta拟合，非真实鱼眼标定。理想RTX深度无双目噪声/MinZ等。

本轮在线核对官方：ZED X Wide 2.2mm名义110×80°；ZED X One S Fisheye 204×137°、对角218°；Gemini335L RGB94×68°/Depth90×65°；D435名义RGB69×42°/Depth87×58°。镜头版本/分辨率模式还须匹配实机，公开规格不提供用户设备逐台K/D。ZED官方标定按序列号SN文件读取；RealSense/Orbbec需对应设备、图像流和分辨率的SDK参数或ROS camera_info。

证据`outputs/humanoid_camera_names_20261113/official_specification_check.json`列官方链接。不可为追求名义FOV而覆盖已确认的右腕实测K。

## 运行验证与当前服务

最终新6.2进程PID919371，exec会话**7580**，18765服务应保持运行；日志`outputs/humanoid_camera_names_20261113/service_named_cameras.log`。旧87262会话已停止。

`camera_audit.json`、`name_mapping.json`、`http_specs.json`、`final_state.json`及`images/`为最终证据：11个Camera节点、7硬件组；10个已有产品逐路RGB取图成功，头部主右眼仍只有Camera prim、未常开产品。所有光学属性、Camera局部矩阵与改名前逐项一致。左腕两指7773/7757像素、两垫205/206；右腕13331/13531像素、两垫348/349。当前姿态静态检查，不冒充新动态全范围验收。

最终暂停右夹爪金属近景，中文七路相机面板为新名称；Sensor常更0，49DOF/58刚体/22原生mimic正常，12银白销轴子集保留。四个旧导出USD SHA不变，**本次未导出**。

## 热改失败教训

Camera NamespaceEditor改名也会使Tensor view失效；单纯替换sensor._rtx_camera、修改RP camera关系并复用旧RP/Annotator不可靠：SyntheticData内部图仍持有旧CAM_XX字符串，首次取图反复尝试作者化被relocate的旧路径，并触发Articulation的无条件prim-deletion回调删除_physics_view。旧热迁移失败证据保留在`attempt_hot_namespace/`、旧服务日志；`rename_live.py`已明确拒绝再执行。

最终在新进程且所有Sensor/Articulation初始化之前完成改名，干净创建运行时图，逐路取图后物理view仍有效。不要复用本轮失败的热迁移办法。重置后的底盘8轴没有位置home驱动，滚轮可随接触自由转；姿态验收应排除底盘自由滚动分量，不可因此给底盘发送全身位置home指令。
