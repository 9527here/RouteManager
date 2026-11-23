# 脚本入口

日常操作优先使用根[README](../README.md)中的GUI入口。这个目录还包含运行模块和独立验收工具；没有被其他Python文件导入，并不表示没有用途。

| 入口或文件组 | 用途 |
|---|---|
| `run.sh`、`load_scene.sh` | 启动RouteManager服务与加载机器人预设 |
| `workcell_plugin.py`、`l3_*` | 操作与采集工作站、机构控制及接触运行模块 |
| `collect_*`、`human_episode_*`、`humanoid_valve_*` | 示教轨迹、HDF5、Isaac Lab批采与进度/视觉验证 |
| `valve_operation.py`、其余`valve_*` | 机器人真实接触阀门的规划、反馈、保护和执行 |
| `vr_*`、`teleop/` | 真实VR输入、重定向和示教 |
| `factory_backgrounds.py`、`nvidia_*`、`simscene_*`、`genie_*` | 资产缓存与采集背景接入 |
| `build_*`、`export_*`、`apply_*`、`h012_*` | 模型构建、标定和交付运行模块 |
| `validate_*`、`audit_*`、`check_*`、`verify_*` | 独立验收/诊断；先读脚本，部分会启动Kit或操作现场 |
| `scene/` | 场景构建与几何快照工具 |

工厂阀门烟雾已迁到[`exts/routemanager.valve_smoke`](../exts/routemanager.valve_smoke/README.md)，使用 **仿真工具 → 工厂阀门烟雾**。原终端脚本已移除。

2026-11-20清理了已迁移烟雾脚本、旧夹爪失败实验及一次性外观预览，并清理Python字节码缓存。控制、采集、物理保护、现行验收入口和原始数据均保留。移除清单及恢复位置见[项目目录管理记录](../docs/项目目录与文件管理.md#脚本清理2026-11-20)。
