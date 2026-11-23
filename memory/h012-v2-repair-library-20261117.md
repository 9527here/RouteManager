# H012设备桥v2、PhysX性能修复与资产库整理（2026-11-17）

## 现象与根因

七路RGB关闭仍慢，不能以相机/TF发布多或Graph节点总数作为主要根因。前序禁用实验显示只有同时停两底盘ArticulationController才从约87ms/update降到12ms；仅换共享句柄仍慢。后续同一模型/240Hz无视口对照：GPU PhysX即使一次写入恒定运动目标也约91ms；CPU PhysX/MBP保留原控制约18ms。主要成本为单机器人GPU PhysX活动/同步路径，持续重复底盘目标使其一直活跃。仅停两驱动不能作为交付修复。

## 修法

- 官方RM65组件基线为`outputs/h012_modular_rm65_20261116/deliver`，不改源资产；新版本在`outputs/h012_v2_repair_20261117/deliver`。两USD各引用组件目录，运行时无外部JSON。
- 显式CPU PhysX/MBP，保持240Hz及原增益、质量、惯量、几何、限位、碰撞过滤和K/D/X。逐机械/光学属性签名对比相同。GPU RTX绘图仍保留。
- 去掉底盘两重复ArticulationController，内嵌ScriptNode使用共享直接PhysX Tensor视图，只写变化的四舵/四轮目标。唤醒低层回写同一实际速度，其他关节位置/速度驱动目标逐项保持。缓存视图随SimulationManager owner变化重建，Stop/Play复验通过。
- 原先缓存legacy Articulation在新增视觉资产的RGB测试中出现`_physics_view`缺失；直接Tensor视图解决，不用USD静态变换冒充实际反馈。
- 按语雀v2已读正文对齐**设备桥子集**：相机role路径、夹爪JointState宽度m、实际PhysX的法兰/标定TCP PoseStamped、chassis底盘路径、BE反馈/相机与Reliable控制depth1；移除Legacy直接控制别名，TF隔离到sim/tf与sim/tf_static。无假Runtime/operation_manager/Action/control_ready；完整业务Runtime接线仍在外部。
- 新贴命名规范已核对：实体link/joint小写、唯一、功能语义；肩部实际父link是torso，保留torso_to_*_arm_joint；caster保留主动revolute；不按表格示例虚构刚体或质量。

## 最终验证

记录位于新版本`work/`：`validate_full/validation.json`、`validate_dual/validation.json`、`rgb_release/rgb_validation.json`、`inventory_validation.json`、`render_verified/render_validation.json`、`portable_validation.json`、`launcher_*_validation.json`，最终汇总见`final_delivery_validation.json`。旧失败文件仅作失败证据，不是当前结论。

- 当前整机SHA256：`386cc73656cc4cd29e0fefbff105e5c8d5108456599e419048c09aa8f003831c`。
- 当前双臂SHA256：`54e58c82ffe812a69be3673e51050eea90c38a5449ae0a74c1615820f264177b`。
- 整机49DOF/7RGB，双臂36DOF/2RGB，22个PhysX mimic。J4/J6+0.06/-0.12rad、负pi分支、实际法兰/TCP与基座表达、30/50mm实际宽度反馈通过。Stop/Play后重新收到新消息，联动误差最大约2.63e-6rad。
- 整机无视口/240Hz待机15.43ms/update，行驶23.58ms；0.03m/s实际前进61.25mm，停车span0，0.5墙钟秒断流停车，停后重复目标写0。非底盘驱动目标逐项不变。不是GUI帧率承诺。
- 七路逐路RGB/CameraInfo当前K/D检查、关闭停止发布及切换后控制通过；5视角渲染无黑图。含空格新目录重开两USD依赖完整，无外部资产。实际启动器副本在私有域225/226验证，不污染真机/用户域58。
- 当前TF74帧/73边（含odom），移除旧重复别名；四雷达CAD安装frame仍不是核定测量系，不启用点云。保留86.38mm夹爪饱和、左腕镜像派生、头部标称等边界。官方运动链未变，前序每侧202姿态FK证据继续适用；本次未做任意全身组合/真机逐轴验收。

## 资产库整理

用户明确整理既有`/home/jy/datasets/vla_data`，不新建“整体资产库”平行目录。保留原L0–L3。根8项扫描/截图/数据/迁移资料同盘归位并保留旧路径相对软链；18个H012旧输出同盘归档到`RouteManager/outputs/_历史归档/H012_20261117`，约3.24GiB，保留入口，无永久删除、无宣称释放空间。有终端/ROS daemon cwd的两个旧交付目录保持原位。

保护`/home/jy/RouteManager/outputs`原软链；代码/Git/环境内部不清理。根空GenieSimAssets权限阻止移动，保留原样；实际资源在L2，未提权强删。根AGENTS引用的知识库目录不存在，已记录。

新结构URDF/STL原件与右腕JSON入L0；本地RM65原版+历史适配资料入L1，来源说明区分官方文件和项目适配。61文件复制逐SHA验证，原位置不动。新版可运行包入`L2_仿真运行/机器人/H012_RM65/20261117_ros2_v2`，`当前版本`相对软链指向该目录，包内不含本机路径链接。

资产库根README为唯一日常入口，CSV/JSON目录及压缩文件元数据索引便于搜索；跳过代码缓存/Git/环境，未对TB级全文件计算hash或声称逐项验收。整理记录、移动回滚脚本、源文件hash、交付验收汇总保留在`_整理记录/20261117`。当前配置/旧训练数据未自动迁移；未启动用户GUI、未向/real发送控制、未提交或推送源码。
