# 工厂布局、双柜与场景切换

用户要从工厂 3DGS 中参考空间组织。早期把裁剪后的扫描表面当成重建模型，设备边缘破碎，原柜也难以去除。现在从现场画面记录通道方向、柱网、平台和主要设备分区，用可编辑的独立构件搭建厂房。资产版从 `outputs/factory_layouts/<id>/world.usda` 打开。原始扫描及其拍摄机位独立保存在原对照目录，只由「查看现场参考」和「打开原扫描」调用。

布局定义在 `power_eval/factory_scans/layout_recipes.py`。两次上海巴斯夫采集表示同一厂区，复用空间布局并保留各自的观察方向。与原始库同名的重打包已去重。追加的托盘仓储和机器人装配线有各自的官方参考与资产清单。建模尺寸为设计值。所有场景的电柜限于原动力柜和用户指定目录的 GGD-D3，正式柜位待定。

每处的 `validation.json` 记录组成层与纹理检查、两柜 11 和 25 个关节、两柜遮挡差分、栅格及规划路径。货架从实际承载面取托盘与货物底高，装配线从原版锚点拼接滚筒，核对支脚、接缝与定位台高度。原始扫描默认不载入。查看器将发布层作为只读来源，通过每个地点的工作层保存用户编辑。网页通过同一专用 Isaac 窗口切换，不影响固定工位的外部评测进程。

实测 39 张资产场景图片、13 个地图包、13 个柜前栅格目标均通过。真实网页在同一进程覆盖 13 个厂房，另实点 Isaac 中文菜单切换到装配线。

[总验收](../outputs/factory_layouts/acceptance.json) · [场景清单](../outputs/factory_layouts/catalog.json) · [原生画面](../outputs/factory_layouts/editable_overview.jpg) · [网页切换实测](../outputs/factory_layouts/operations/switch_validation.json)
