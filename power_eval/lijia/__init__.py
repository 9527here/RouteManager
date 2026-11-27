"""礼嘉原始 3DGS 工厂及 H012 外部评测工位。"""

from power_eval.protocol import ROOT

DIRECTORY = ROOT / "outputs/lijia_3dgs_eval"
SCENE = DIRECTORY / "lijia_h012.usda"
LAYOUT = DIRECTORY / "layout.json"
DOMAIN, PORT = 177, 18774
GUI_DOMAIN, GUI_PORT = 178, 18775
