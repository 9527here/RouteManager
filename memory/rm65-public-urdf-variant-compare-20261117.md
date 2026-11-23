# RM65-6F-V公开URDF检索与6FB-V源比较（2026-11-17）

## 问题与范围

用户真机为三代RM65-6F-V，要求查官方URDF并与当前6FB-V比较。官方GitHub API当时返回403，改用Git浅克隆、blob过滤、无checkout取得完整路径树及提交，再按固定提交下载原文件。检查rm_models/main、rm_robot默认分支、ros2_rm_robot的humble/foxy/jazzy，未发现单独RM65-6F-V或rm_65_6f_v命名的URDF/Xacro。此结论只覆盖本轮公开检索，不表示厂家内部没有文件。

证据目录：`outputs/rm65_6f_v_official_compare_20261117_153222/`，含repository_inventory.json、source_manifest.json、comparison.json与sources原文件。rm_models提交cff49bb40f5ed0728505c03bff0e521a0dc21acd，ROS2 humble提交711abedd48c6614f26fb4f7661db92f306ff05bd；其余提交见inventory。当前本地6FB-V与下载官方原文件SHA256相同。

## 实际找到的文件与比较

官方rm_models提供RM65-6F（不带V）、RM65-6FB、RM65-6FB-V；**不能把非视觉6F当成用户的6F-V**。

- 6F与6FB-V的J1～J5 origin/axis/limit/parent/child逐项相同；J6仅origin的y由−.1725m改为−.18448m。六轴axis均为局部+Z、相同限位，不需因这两个文件名给J4/J6翻号。
- 基座和link1～5的STL Git blob SHA逐文件相同；link6 STL不同。
- base_link及link1～6的完整inertial XML相同，合计7.21334kg；仅证明URDF重复使用这些参数，不证明实物质量等价。
- 6FB-V额外camera_rolink=.019695kg、camera_link=.03915kg，合计58.845g；这不是用户定制D435的重量，当前H012装配没有重复计入官方camera_*。
- 同基座/同q/不拟合工具偏置，零位+100组随机姿态FK验证：法兰位置差恒11.98mm（数值范围11.979999999999922～11.98000000000011mm），姿态差0°。差向量随腕姿态旋转。
- 额外核对6FB非视觉URDF的J6偏移为161.0mm，参数网页标称161.2mm，须区分文件值与网页值。

## 6F-V资料与缺口

四代官方MDH页明确RM65-6F-V d6=184mm，与三代6FB-V网页标称一致；四代1.0.6命名变更不能反推用户三代6F-V精确硬件结构。此前20组控制器记录支持184mm视觉版运动学，见h012-rm65-variant-identity-20261117.md。

官方机器狗案例（https://develop.realman-robotics.com/symbiosis/demo/robotDog/）明确使用RM65-6F-V，提供https://develop1.oss-cn-beijing.aliyuncs.com/files/robotDog/rm65_roh_b1_ws.zip；本轮普通读取及带Referer/Range读取均403，服务端说明bucket ACL AccessDenied。未能查包内文件，不能声称里面有或没有6F-V URDF。记录在robot_dog_archive_access.json。

本轮未替换USD/配置/关节方向/物性/标定。用户这台三代6F-V的完整URDF、末端硬件、DH与TCP设置仍需厂家匹配资料。
