"""独立设计的可编辑车间。线上资料用于工艺布局，尺寸为本项目仿真设计值。"""

from power_eval.protocol import ROOT

from .sources import SITES

LAYOUTS = ROOT / "outputs/factory_layouts"

WAREHOUSE = {
    "title": "NVIDIA · Multi-Shelf Warehouse / Full Warehouse",
    "url": "https://docs.isaacsim.omniverse.nvidia.com/latest/assets/usd_assets_environments.html",
    "detail": "参考平行货架、横向通行区及收发货空间。",
}
TRANSFER = {
    "title": "Bosch Rexroth · TS 2plus",
    "url": "https://www.boschrexroth.com/en/us/rexrothi40/products/ts-2plus/",
    "detail": "参考工件托盘在输送段、定位工位和人工工位之间的转运顺序。",
}
CONVEYOR = {
    "title": "NVIDIA · Conveyor Belt Utility",
    "url": "https://docs.isaacsim.omniverse.nvidia.com/latest/py/source/extensions/isaacsim.asset.gen.conveyor/docs/index.html",
    "detail": "滚筒模块取自 NVIDIA Conveyor Track，沿原始连接点拼装。",
}
REALMAN = {
    "title": "睿尔曼 · RM65 系列",
    "url": "https://www.realman-robotics.com/en/products/rm65.html",
    "detail": "工位机械臂引用本机 H012 R4 配套的 RM65 单臂几何。",
}
DESIGNS = {
    "pallet_warehouse": {
        "name": "托盘仓储车间",
        "note": "从收货暂存区进入纵向货架通道，横向主通道连到复核打包台。厂房尺寸为仿真设计值。",
        "sources": [WAREHOUSE],
    },
    "robot_assembly": {
        "name": "机器人装配线",
        "note": "工件随滚筒线经过装配与检查工位，线侧布置 RM65 和周转区。设备按静态工位陈列。",
        "sources": [TRANSFER, CONVEYOR, REALMAN],
    },
}
LABELS = {
    **{key: value[0] for key, value in SITES.items()},
    **{key: d["name"] for key, d in DESIGNS.items()},
}
