"""礼嘉交付包的服务器入口。网页、视口、七路相机和 ROS 客户端共用一个物理世界。"""

import argparse
import os
import signal
import threading
import time
from ipaddress import IPv4Address
from pathlib import Path

from power_eval.gui_demo import GuiDemo, alive
from power_eval.protocol import ROOT
from power_eval.web import serve


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--web-port", type=int, default=28768)
    parser.add_argument("--sim-port", type=int, default=18774)
    parser.add_argument("--domain", type=int, default=177)
    parser.add_argument("--lan-address", type=IPv4Address, help="对团队提供接口的服务器 IPv4 地址")
    parser.add_argument("--ros-tcp-port", type=int, default=18775)
    args = parser.parse_args()
    # 在独立容器重启时继续使用部署目录中登记的服务器网卡。
    address_file = args.data.parent / "service/lan-address"
    if args.lan_address is None and address_file.is_file():
        args.lan_address = IPv4Address(address_file.read_text().strip())
    if args.web_port == args.sim_port or not 0 <= args.domain <= 232:
        parser.error("请设置不同的 HTTP 端口和有效的 ROS 域")
    # 与局域网地址一样，所选相机实现随部署目录保留，重启同一容器即可生效。
    mode_file = args.data.parent / "service/3dgs-camera-rendering"
    mode = mode_file.read_text().strip() if mode_file.is_file() else "individual"
    if mode not in ("individual", "tiled-rgbd", "grouped-readback"):
        parser.error("3dgs-camera-rendering 应为 individual、tiled-rgbd 或 grouped-readback")
    demo = GuiDemo(
        args.data / "gui",
        scene=ROOT / "scene/lijia_h012.usda",
        layout=ROOT / "scene/layout.json",
        domain=args.domain,
        port=args.sim_port,
        media_prefix="/lijia-demo-assets/",
        robot_cameras=True,
        rgbd_mode=mode,
        lan_address=args.lan_address,
        ros_tcp_port=args.ros_tcp_port,
        asset_package=args.data / "files/礼嘉3DGS_H012双柜评测场景.zip",
    )
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    demo.open()
    session = demo.current()
    web = threading.Thread(
        target=serve, args=(args.web_port,), kwargs={"deployed_lijia": demo}, daemon=True
    )
    try:
        web.start()
        while not stop.wait(1):
            if not web.is_alive() or not alive(session):
                raise RuntimeError("工作台或仿真进程退出，请检查容器和本次实例日志")
    finally:
        if alive(session):
            os.kill(session["pid"], signal.SIGTERM)
            deadline = time.monotonic() + 30
            while alive(session) and time.monotonic() < deadline:
                time.sleep(0.25)


if __name__ == "__main__":
    main()
