"""给跨网段的 Humble 客户端提供固定 Fast DDS TCP 入口。"""

import xml.etree.ElementTree as ET
from ipaddress import IPv4Address
from pathlib import Path

from .contract import ARM_COMMAND_TOPICS, DEPTH, ROLES

NS = "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"
ET.register_namespace("", NS)


def add(parent, tag, text=None, **attrs):
    item = ET.SubElement(parent, f"{{{NS}}}{tag}", attrs)
    item.text = text
    return item


def write_profiles(directory, address, port):
    address = str(IPv4Address(address))
    if not 1 <= port <= 65535:
        raise ValueError("ROS TCP 端口必须在 1 到 65535 之间")
    # 服务端沿用本机共享内存和环回 UDP。跨网段的客户端主动连接同一 TCP 端口。
    server = ET.parse(Path(__file__).with_name("fastdds.xml")).getroot()
    transports = server.find("{*}transport_descriptors")
    for descriptor in transports:
        if descriptor.findtext("{*}type") == "UDPv4":
            add(add(descriptor, "interfaceWhiteList"), "address", "127.0.0.1")
    tcp = add(transports, "transport_descriptor")
    add(tcp, "transport_id", "lijia_tcp")
    add(tcp, "type", "TCPv4")
    add(add(tcp, "listening_ports"), "port", str(port))
    add(add(tcp, "interfaceWhiteList"), "address", address)
    add(server.find(".//{*}userTransports"), "transport_id", "lijia_tcp")

    client = ET.Element(f"{{{NS}}}profiles")
    tcp = add(add(client, "transport_descriptors"), "transport_descriptor")
    add(tcp, "transport_id", "lijia_tcp")
    add(tcp, "type", "TCPv4")
    participant = add(client, "participant", profile_name="lijia_client", is_default_profile="true")
    rtps = add(participant, "rtps")
    peers = add(add(rtps, "builtin"), "initialPeersList")
    locator = add(add(peers, "locator"), "tcpv4")
    add(locator, "address", address)
    add(locator, "physical_port", str(port))
    add(add(rtps, "userTransports"), "transport_id", "lijia_tcp")
    add(rtps, "useBuiltinTransports", "false")
    for name, root in (("ros2-server.xml", server), ("ros2.xml", client)):
        ET.indent(root)
        ET.ElementTree(root).write(directory / name, encoding="utf-8", xml_declaration=True)


def topic_types(cameras_enabled):
    subscriptions = {
        f"/robot/sim/{group}/command": "trajectory_msgs/msg/JointTrajectory"
        for group in ("chassis", "lift", "head")
    }
    subscriptions.update(dict.fromkeys(ARM_COMMAND_TOPICS.values(), "sensor_msgs/msg/JointState"))
    publications = {
        "/joint_states": "sensor_msgs/msg/JointState",
        "/clock": "rosgraph_msgs/msg/Clock",
        "/tf": "tf2_msgs/msg/TFMessage",
        "/tf_static": "tf2_msgs/msg/TFMessage",
        "/lidar_points": "sensor_msgs/msg/PointCloud2",
        "/lidar_points_rear": "sensor_msgs/msg/PointCloud2",
    }
    for role in (ROLES.values() if cameras_enabled else ()):
        prefix = f"/robot/sim/cameras/{role}/"
        publications[prefix + "rgb"] = "sensor_msgs/msg/Image"
        publications[prefix + "camera_info"] = "sensor_msgs/msg/CameraInfo"
        if role in DEPTH:
            publications[prefix + "depth"] = "sensor_msgs/msg/Image"
    return {"sim_subscribes": subscriptions, "sim_publishes": publications}


def delivery_files(instance, layout, scene, archive):
    json_type = "application/json; charset=utf-8"
    files = {
        "/sim/interfaces.json": (instance / "interfaces-lan.json", json_type),
        "/sim/ros2.xml": (instance / "ros2.xml", "application/xml"),
        "/sim/layout.json": (layout, json_type),
        "/sim/map.yaml": (instance / "map.yaml", "application/yaml"),
        "/sim/map.pgm": (instance / "map.pgm", "image/x-portable-graymap"),
        "/sim/ros_map.zip": (instance / "ros_map.zip", "application/zip"),
    }
    if (scene.parent / "devices.json").is_file():
        files["/sim/devices.json"] = (scene.parent / "devices.json", json_type)
    if (scene.parent / "d3_operators.json").is_file():
        files["/sim/d3_operators.json"] = (scene.parent / "d3_operators.json", json_type)
    for path, mime in (("agent.zip", "application/zip"), ("AGENT.md", "text/plain; charset=utf-8")):
        if (scene.parent / path).is_file():
            files["/sim/" + path] = (scene.parent / path, mime)
    if archive:
        files["/sim/assets.zip"] = (archive.resolve(strict=True), "application/zip")
    return files


def public_manifest(description, address, tcp_port, files, scene):
    public = dict(description)
    public.pop("viewer", None)
    public["http"] = {**description["http"], "host": str(address)}
    public["http_routes"] = ["GET /sim/status", "POST /sim/reset", "GET /sim/ground_truth",
                             "GET /sim/camera_state"]
    public["ros2"] = {
        "distribution": "humble", "rmw": "rmw_fastrtps_cpp", "transport": "TCPv4",
        "address": str(address), "port": tcp_port, "client_profile": "/sim/ros2.xml",
    }
    public["topics"] = topic_types(description["camera_streams"] != "off")
    if target := description.get("interaction_device"):
        public["topics"]["sim_publishes"][target["joint_topic"]] = "sensor_msgs/msg/JointState"
    public["downloads"] = list(files)
    root = scene.resolve().parent.parent

    def asset_name(value):
        path = Path(value)
        return str(path.relative_to(root)) if path.is_relative_to(root) else path.name

    public["scene_source"] = asset_name(description["scene_source"])
    public["robot_layers"] = {asset_name(k): v for k, v in description["robot_layers"].items()}
    return public
