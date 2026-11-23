# 工厂阀门烟雾

适用 Isaac Sim 6.2。扩展 ID：`routemanager.valve_smoke`。

启用后点击 **仿真工具 → 工厂阀门烟雾**，自动打开工厂场景、开始播放并显示中文控制面板。

- **分闸（冒烟）**：实际阀位逐步转到演示开度，烟雾向周围和整个车间延迟弥漫。
- **合闸（消烟）**：逐步停止发射，已有烟层自然消散。
- **停止转动**：保持当前阀位。
- **阀门近景／工厂全景**：切换当前视口，不增加相机渲染产品。

重复点击菜单会重开现有控制面板。禁用扩展时移除菜单、释放回调、停源并保持当前阀位。扩展启用本身不切换场景；切换到工厂前会备份当前未保存层到项目 `outputs/valve_smoke/scene_backups/`。RouteManager机器人服务持有场景时，请在独立的Isaac Sim GUI使用该演示。

本机已连接到6.2的 `extsUser` 并设置自动加载，以后正常启动Isaac Sim即可使用菜单，无需Python Server或终端控制脚本。换机器时，在 **Window → Extensions → Settings** 增加本项目 `exts` 搜索目录，启用“工厂阀门烟雾”并勾选自动加载。

场景描述位于 `data/factory_valve_smoke.usda`，运行代码位于 `routemanager/valve_smoke/`。阀门与NVIDIA工厂网格保留在原资产库/缓存，引用清单见 `data/assets_manifest.json`。可通过设置 `/exts/routemanager.valve_smoke/scene_path` 指定其它带绑定元数据的场景。

0°合闸、90°分闸与驱动增益为仿真演示参考；烟层为视觉扩散近似。原始阀门、NVIDIA模型及旧验收输出不改写。
