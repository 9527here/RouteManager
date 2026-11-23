# Genie 与 SimScene 场景及数采联动（2026-11-06）

## 目标与实现

用户要求将已接入的 Genie 与 SimScene 结合。新增 `simscene_recipes.py`（控制环境 USD 配方）、`simscene_bridge.py`（MCP 客户端）、`simscene_ui.py`（中文方案窗口）。原有 Genie/采集入口保留，SDK 依赖仍放在独立 SimScene 控制环境。

- 新 MCP 工具 `attached_scene_from_genie`：在原6.2主线程只读预检摆位后，把已生成背景拆成独立物体资产，保存为版本化 SimScene 方案。引用原有静态 USD，不复制大资产、不更改原 Genie 文件。
- 通过真正的 stdio MCP 调用 SceneStore、测量/导出、导入与移除；工具表不含 `simulation_start`。原容器5.1及SimScene独立worker均未启动，Isaac PID仍4024095。
- 插件提供保存/预览、逐物体世界位置编辑、新版本应用/移除及资源元数据检索。修改方案不会移动已应用场景；修改后先移除旧版本，再应用新版。应用绑定 revision、stage 和 SessionLayer 身份，防止同一路径重载后旧请求误入新会话。
- 应用 SimScene 配方会隐藏同批 Genie 直接背景，并把采集来源选为 SimScene。每回合可按独立物体随机平移/yaw；旧覆盖层继续按整层处理。
- 采集新增 `simscene.json`，保存已应用版本、方案/源文件hash、Genie来源、资产映射和实际世界变换；HDF5保留完整元数据。矩阵为 USD/Gf 行向量约定，最后一行为平移。

## 关键修正

1. 拆物体时需清除原生成场景的外层平移/yaw，把它们交给 SimScene；保留落地偏置。否则重复变换会造成错误布局。独立控制环境用真实 USD 转换回归验证包络一致。
2. 场景切换清除 `_simscene_attached` 与 `_collection_simscene_randomization`；仍保留外部方案和证据。
3. SimScene 随机化增加逐物体目标；仅随机布局、不随机光照时不再调用“空选项”的 Genie 光照入口。隐藏的 Genie 背景不再作为活动视觉障碍。
4. 移除背景同时清除本命名空间的随机化意见及基线，再按原适配器重新绑定有效后端，不reset、不自动恢复动作。

## 实测

- 将 Codex 之前选出的纸箱与两个饮料瓶存入 `genie_20261106_174413_0cc0d0`，版本1；真实UI修改纸箱X位置后得到版本2，已应用版本仍为1。移除/应用后使用版本2，三个独立物体可按种子随机化。
- 同种子实际世界矩阵相同，换种子改变布局；布局单独随机化通过。导入/移除保留q/qd、根位姿/速度、目标、kp/kd、上限、限位、质量、惯量；96形状保留。旧revision与旧session请求均被拒绝。
- 真实 app update 调用编辑、移除、采集 Widget，回调内 World.play 为0。公共资源检索返回8条候选，仅元数据，未下载新资产。
- 首次沿用旧动作姿态预检失败，保存33状态/33 RGB；未放宽任何IK门限。显式恢复已有台架初态并重新应用版本2后，阀门1实转89.9247°，195状态/195 RGB；HDF5与原状态数组、随机化和SimScene版本元数据完全一致。
- 完整离线回归319项（1项需要独立SDK环境而跳过）；独立SimScene控制环境3项通过。最终针对性回归44项（同一SDK测试跳过）。

证据：`outputs/genie_simscene_20261106/acceptance/`，成功回合 `episodes/20261106_180307_29eae254c41a`，失败回合 `episodes/20261106_175613_bbbc62fb56df`。资产/方案保存在 SimScene 数据目录，原来源与依赖仍需保留，不是完整内容快照。

范围为静态视觉背景与现有真实接触采集；未新增物理操作机构、目标物理随机化或Isaac Lab并行执行器。当前聊天既有MCP连接可能仍持旧工具表；桌面桥接会启动新的附着MCP控制进程以调用新入口，无需重启仿真。
