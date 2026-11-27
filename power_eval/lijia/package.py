"""生成可搬运的礼嘉 USD 与统一接口运行包，所有项目资产引用落在包内。"""

import json
import os
import shutil
import tempfile
import zipfile
from pathlib import Path
from xml.etree import ElementTree

from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdUtils, UsdVol

from power_eval.factory_scans.sources import D3, POWER
from power_eval.protocol import ROOT, atomic_json, digest

from . import DIRECTORY

NAME = "礼嘉3DGS_H012双柜评测场景"
DOC = """# 礼嘉 3DGS 双柜评测场景

在 Isaac Sim 6.2 中直接打开 `scene/lijia_h012.usda` 可查看完整厂房、H012 和两台柜。厂房使用原始 NuRec，隐藏的实扫几何为车辆、雷达和深度相机提供度量表面。坐标系 map 为右手米制，z=0 对应一层拟合地坪；厂房原坐标到 map 的刚体变换记录在 `scene/d3_pose.json`。

| 设备 | map 根原点 XYZ（米） | 四元数 xyzw | 用途 |
|---|---|---|---|
| cab_01 · 原动力柜 | (0, 0, 0) | (0, 0, 0, 1) | Btn05 物理按下后自身绿灯翻转 |
| d3_01 · GGD-D3 | (0.05, 1.55, 0) | (0, 0, 0, 1) | 场景设备，可配置位置、查询位姿 |

两个柜门均朝局部 +X。D3 在礼嘉原始坐标系的根原点为 (−29.460, −8.660, −0.177) 米。各柜尺寸、关节、零位和可评分构件见 `scene/devices.json`，运行接口见 `evidence/interfaces.json`。前后雷达使用随包的仿真参考扫描参数，实机标定待补。

## 收到文件后如何使用

请转发整个 ZIP，并完整解压；不要单独转发 USD 或 map.pgm/map.yaml。场景、机器人、两柜、贴图、原始 NuRec 和接口代码都已放入包内，无需另取原作者电脑上的资产。打开 `scene/lijia_h012.usda` 可查看场景，统一接口由下述启动器启动。

### 1. 启动仿真和接口

运行环境为 Linux、Isaac Sim 6.2 / Python 3.12。完整传感器模式依赖 Isaac 环境中的 Warp、NumPy、OpenCV、SciPy、Pillow、PyYAML。服务使用 Isaac 自带的 Humble 绑定；动作示例客户端另外需要系统 ROS 2 Humble（`/opt/ros/humble`）及系统 Python 的 NumPy、SciPy。

先激活对方已安装 Isaac Sim 6.2 的 Python 环境，再进入解压目录执行。ISAAC_PYTHON 必须指向这台电脑实际安装的解释器，不要照抄原作者的环境路径。

```bash
export ISAAC_PYTHON="$(command -v python)"
"$ISAAC_PYTHON" -c 'import sys; from importlib.metadata import version; v=version("isaacsim"); print(sys.executable, v); assert v.startswith("6.2.") and sys.version_info[:2] == (3, 12)'
bash run.sh --output "$PWD/instances/local-01"
```

保持这个终端运行。默认无窗口，仍运行物理和完整传感器；需要窗口时在最后一行追加 `--gui`。仅看窗口、暂不需要机载图像时可追加 `--gui --no-robot-cameras`，该模式不发布机载 RGB 和深度。启动脚本会处理无头 DISPLAY 和 ROS Python/动态库路径隔离。

每次启动选择一个尚不存在的输出目录，例如下一次改为 `instances/local-02`。Ctrl+C 停止该实例。默认 ROS 域为 177，HTTP 端口为 18774，可用 `--domain`、`--port` 覆盖。

### 2. 用 HTTP 重置和查询

另开终端。先等 `/sim/status` 返回 HTTP 200，启动未完成时返回 503。

```bash
curl http://127.0.0.1:18774/sim/status
curl -X POST http://127.0.0.1:18774/sim/reset -H 'Content-Type: application/json' -d '{"seed":42}'
curl 'http://127.0.0.1:18774/sim/ground_truth?object_ids=d3_01'
curl 'http://127.0.0.1:18774/sim/ground_truth?object_ids=cab_01%2Fbtn_05'
```

当前 HTTP 管理回合与读取结果，底盘、升降、头部、机械臂和夹爪的连续运动指令通过 ROS 2 下发。不存在纯 HTTP 的关节或底盘运动接口。`/sim/reset` 可指定种子和初态；原动力柜 Btn05 的稳定 ID 为 `cab_01/btn_05`。真实接触和按钮行程产生 press/release 事件，松手后灯态保持。D3 目前提供几何、关节信息和位姿查询，自动按键示例操作的是原动力柜 Btn05。

### 3. 复现连续两次按键

在已安装 ROS 2 Humble 的同一电脑上，另开终端进入解压目录。仿真保持运行，执行：

```bash
bash scripts/run_unified_client.sh accept_btn05 --seed 42 --continuous-press --interfaces "$PWD/instances/local-01/interfaces.json" --output "$PWD/instances/proof-01"
```

客户端通过 ROS 读取关节和 TF、发送右臂与夹爪命令，通过 HTTP 重置并核对事件。第一次按下并松手后 Btn05 灯亮，第二次松手后灯灭。每次复测使用新的 proof 目录。该示例会重置并移动指定实例。

### 4. 从局域网另一台电脑连接

在仿真电脑启动时追加 `--host 0.0.0.0`。客户端将上面的 `127.0.0.1` 换成仿真电脑的实际局域网 IP；0.0.0.0 是监听地址，不是客户端目标地址。只查询 HTTP 的电脑不需要安装 Isaac Sim。跨电脑下发动作时还需 ROS 2 网络互通、相同 ROS 域；将本次生成的 interfaces.json 复制到客户端，并给动作客户端加 `--url http://仿真电脑实际IP:18774`。两机吞吐需按实际网络联测。

## 地图、配置与验收记录

`scene/map.pgm` 和 `scene/map.yaml` 是 5 cm 导航栅格，保留未观察区；它们不含运行中的接口服务。部署后以本次 `instances/local-01/map.pgm`、`map.yaml` 和 `interfaces.json` 为准。interfaces.json 记录实际端口、ROS 域、设备参数和话题信息；`evidence/interfaces.json` 属于随包的原验收记录。调整柜位使用 `--layout` 指定自己的布置 JSON，启动时按该布局重建地图。

模型、外参、机构状态与原验收记录分别在 assets、scene 和 evidence。原始实景中的其他设备作为背景。包已检查 USD 依赖闭合、异目录布局生成及启动入口；原始工位另有实走、外部按键和传感器验收，具体数值见 evidence/acceptance.json。接收方硬件与驱动环境仍以其首次运行结果为准。
"""


def subset_cabinet(out):
    folder = out / "assets/PowerCabinet"
    folder.mkdir(parents=True)
    stage = Usd.Stage.CreateInMemory()
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    prim = UsdGeom.Xform.Define(stage, "/World/PowerCabinet")
    prim.GetPrim().GetReferences().AddReference(str(POWER.resolve(strict=True)), "/World/PowerCabinet")
    flat = stage.Flatten(False)

    def texture(asset):
        p = Path(asset).resolve(strict=True)
        local = folder / "textures" / p.name
        local.parent.mkdir(exist_ok=True)
        shutil.copy2(p, local)
        return local.relative_to(folder).as_posix()

    UsdUtils.ModifyAssetPaths(flat, texture)
    target = folder / "power_cabinet.usdc"
    flat.Export(str(target))
    return target


def copy_runtime(out):
    modules = [
        "power_eval/__init__.py",
        "power_eval/protocol.py",
        "power_eval/kinematics.py",
        "power_eval/factory_scans/__init__.py",
        "power_eval/factory_scans/sources.py",
        "swerve_base.py",
    ]
    modules.extend(
        "power_eval/factory/" + f + ".py"
        for f in (
            "__init__",
            "cabinet",
            "indicator",
            "scene",
            "grid",
            "trial",
            "process_bay",
            "conveyor",
        )
    )
    modules.extend(
        "scripts/" + f
        for f in (
            "h012_swerve_embedded.py",
            "nvidia_factory_assets.py",
            "run_unified_sim.sh",
            "run_unified_client.sh",
        )
    )
    modules.extend(
        str(p.relative_to(ROOT))
        for p in (ROOT / "power_eval/unified").iterdir()
        if p.is_file() and p.suffix in (".json", ".xml", ".py")
    )
    for name in modules:
        f = out / name
        f.parent.mkdir(exist_ok=True, parents=True)
        shutil.copy2(ROOT / name, f)
    (out / "run.sh").write_text("""#!/usr/bin/env bash
set -euo pipefail
bundle="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "$bundle/scripts/run_unified_sim.sh" --scene "$bundle/scene/lijia_h012.usda" --layout "$bundle/scene/layout.json" --domain 177 --port 18774 "$@"
""")
    (out / "run.sh").chmod(0o755)


def create(out):
    info = json.loads((DIRECTORY / "scene.json").read_text())
    assets = out / "assets"
    scene = out / "scene"
    scene.mkdir(parents=True)
    robot = Path(info["robot"])
    rpath = assets / "H012_R4" / robot.name
    rpath.parent.mkdir(parents=True)
    shutil.copy2(robot, rpath)
    shutil.copytree(robot.parent / "components", rpath.parent / "components")
    shutil.copytree(DIRECTORY / "robot_urdf", rpath.parent / "urdf")
    shutil.copytree(D3.parent.resolve(), assets / "GGD-D3")
    if digest(assets / "GGD-D3/GGD_D3.usda") != info["d3"]["sha256"]:
        raise ValueError("D3 源资产版本已经变更")
    cg = subset_cabinet(out)
    raw = assets / "Lijia"
    raw.mkdir()
    shutil.copy2(info["scan"]["entry_usd"], raw / "gauss.usda")
    shutil.copy2(info["scan"]["gaussian_file"], raw / "model.nurec")
    target = scene / "lijia_h012.usda"
    shutil.copy2(DIRECTORY / info["scene"], target)
    layer = Sdf.Layer.FindOrOpen(str(target))
    substitutions = {
        str(Path(info["scan"]["entry_usd"]).resolve()): raw / "gauss.usda",
        str(robot): rpath,
        str(D3.resolve()): assets / "GGD-D3/GGD_D3.usda",
        str(POWER.resolve()): cg,
    }

    def relative(value):
        if value in substitutions:
            return os.path.relpath(substitutions[value], scene)
        if Path(value).is_absolute():
            raise ValueError("未收录的绝对资产引用 " + value)
        return value

    UsdUtils.ModifyAssetPaths(layer, relative)
    layer.Save()
    for name in (
        "survey_collision.usdc",
        "survey_ground.pgm",
        "metric_surfaces.npz",
        "layout.json",
        "devices.json",
        "d3_pose.json",
        "map.yaml",
        "map.pgm",
        "ros_map.zip",
        "route.json",
        "map_overview.png",
        "navigation_measured.png",
    ):
        shutil.copy2(DIRECTORY / name, scene / name)
    placement = json.loads((scene / "d3_pose.json").read_text())
    placement["model"] = "../assets/GGD-D3/GGD_D3.usda"
    atomic_json(scene / "d3_pose.json", placement)
    if (
        digest(rpath) != info["robot_sha256"]
        or digest(raw / "model.nurec") != info["scan"]["gaussian_sha256"]
    ):
        raise ValueError("打包的机器人或礼嘉原始高斯与验收来源不符")
    portable = {
        **info,
        "scene_sha256": digest(target),
        "robot": os.path.relpath(rpath, scene),
        "cabinet": {
            **info["cabinet"],
            "source": os.path.relpath(cg, scene),
            "packaged_sha256": digest(cg),
        },
        "d3": {**info["d3"], "source": "../assets/GGD-D3/GGD_D3.usda"},
    }
    portable["scan"] = {
        **info["scan"],
        "gaussian_file": "../assets/Lijia/model.nurec",
        "entry_usd": "../assets/Lijia/gauss.usda",
    }
    atomic_json(scene / "scene.json", portable)
    copy_runtime(out)
    (out / "README.md").write_text(DOC)
    request = (
        ROOT.parent
        / "文档/xwechat_files/wxid_540qzhvsbtnu22_115d/msg/file/2026-11/统一仿真接口需求.md"
    )
    if request.is_file():
        shutil.copy2(request, out / "统一仿真接口需求.md")
    evidence = out / "evidence"
    evidence.mkdir()
    verify = DIRECTORY / "verification"
    interface = (
        Path(json.loads((DIRECTORY / "active.json").read_text())["instance"]) / "interfaces.json"
    )
    shutil.copy2(interface, evidence / "interfaces.json")
    for name in (
        "native_views.json",
        "navigation.json",
        "d3_ground_truth.json",
        "overview.jpg",
        "d3.jpg",
        "button/acceptance.json",
        "button/http_transcript.json",
        "sensors/ros_sensors.json",
        "acceptance.json",
        "controls.json",
        "optical_depth_check.json",
        "gui_validation.json",
        "urdf_parser.log",
        "d3_ground_truth_after.json",
        "button/physical_events.json",
    ):
        f = verify / name
        if f.is_file():
            dest = evidence / name
            dest.parent.mkdir(exist_ok=True)
            shutil.copy2(f, dest)
    check = Usd.Stage.Open(str(target))
    assert len([p for p in check.Traverse() if p.IsA(UsdVol.Volume)]) == 1
    assert (
        len([p for p in Usd.PrimRange(check.GetPrimAtPath("/World/D3")) if p.IsA(UsdPhysics.Joint)])
        == 25
    )
    assert (
        len(
            [
                p
                for p in Usd.PrimRange(check.GetPrimAtPath("/World/PowerCabinet"))
                if p.IsA(UsdPhysics.Joint)
            ]
        )
        == 11
    )
    layers, others, missing = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(target)))
    outside = [
        str(p)
        for p in [*[l.realPath for l in layers if l.realPath], *others]
        if not Path(str(p)).resolve().is_relative_to(out)
    ]
    if outside or missing:
        raise ValueError(f"交付场景仍有包外引用或未解析依赖 {outside[:5]} {list(missing)[:5]}")
    # 从包内代码实际组合一次部署层，验证执行入口也能在新路径下找到两台柜与实扫底图。
    import subprocess
    import sys

    command = (
        "import json,tempfile;from pathlib import Path;from power_eval.unified.layout import build;"
        "from power_eval.factory.trial import FactoryWorld;"
        "f=Path('scene');d=tempfile.TemporaryDirectory();"
        "paths,g,start=build(json.loads((f/'layout.json').read_text()),Path(d.name),f/'lijia_h012.usda');"
        "assert set(paths)=={'cab_01','d3_01'} and g.resolution==.05"
    )
    env = {
        k: v
        for k, v in os.environ.items()
        if k not in ("PYTHONPATH", "VIRTUAL_ENV", "LD_LIBRARY_PATH", "DISPLAY")
    }
    env.update(PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1")
    subprocess.run([sys.executable, "-c", command], cwd=out, env=env, check=True)
    subprocess.run(
        [str(out / "run.sh"), "--help"], cwd=out, env=env, check=True, stdout=subprocess.DEVNULL
    )
    subprocess.run(
        [str(out / "scripts/run_unified_client.sh"), "accept_btn05", "--help"],
        cwd=out,
        env=env,
        check=True,
        stdout=subprocess.DEVNULL,
    )
    model = rpath.parent / "urdf/h012_r4.urdf"
    xml = ElementTree.parse(model)
    meshes = [model.parent / m.get("filename") for m in xml.findall(".//mesh")]
    assert all(f.is_file() and f.resolve().is_relative_to(out) for f in meshes)
    desc = json.loads(interface.read_text())
    joint_names = {j.get("name") for j in xml.findall("joint")}
    assert (
        len(desc["default_joint_positions"]) == 49
        and set(desc["default_joint_positions"]) <= joint_names
    )
    records = {
        "scene_version": info["scene_version"],
        "original_gaussians": info["scan"]["original_gaussians"],
        "original_nurec_sha256": digest(raw / "model.nurec"),
        "packaged_entry_sha256": digest(target),
        "resolved_usd_layers": len(layers),
        "resolved_other_assets": len(others),
        "outside_bundle": outside,
        "missing_dependencies": list(missing),
        "h012_usd_sha256": digest(rpath),
        "urdf_sha256": digest(model),
        "urdf_mesh_references": len(meshes),
        "urdf_links": len(xml.findall("link")),
        "mapped_sim_joints": 49,
        "relocated_layout_build": True,
        "launchers_imported_from_bundle": True,
    }
    atomic_json(evidence / "portable_validation.json", records)
    return records


def main():
    workspace = DIRECTORY.resolve()
    acceptance = json.loads((workspace / "verification/acceptance.json").read_text())
    if (
        acceptance["scene_version"]
        != json.loads((workspace / "scene.json").read_text())["scene_version"]
    ):
        raise ValueError("场景版本与验收证据不符")

    archive = workspace / (NAME + ".zip")
    with tempfile.TemporaryDirectory(prefix="pack_", dir=workspace) as work:
        root = Path(work) / NAME
        root.mkdir()
        proof = create(root)
        tmp = Path(work) / "verified.zip"
        with zipfile.ZipFile(tmp, "w", allowZip64=True) as z:
            for p in sorted(root.rglob("*")):
                if p.is_file():
                    kind = (
                        zipfile.ZIP_STORED
                        if p.suffix in (".nurec", ".png", ".jpg", ".zip", ".npz")
                        else zipfile.ZIP_DEFLATED
                    )
                    z.write(
                        p, p.relative_to(root.parent).as_posix(), compress_type=kind, compresslevel=2
                    )
        with zipfile.ZipFile(tmp) as z:
            if z.testzip():
                raise ValueError("压缩包 CRC 错误")
        os.replace(tmp, archive)
    atomic_json(
        workspace / "package.json",
        {**proof, "archive": archive.name, "bytes": archive.stat().st_size, "sha256": digest(archive)},
    )
    print(archive)


if __name__ == "__main__":
    main()
