"""用独立 OpenUSD 解释器只读检查原始模型。"""
import argparse
import json
import math
import struct
from collections import Counter
from pathlib import Path


def declared(attr):
    if attr and attr.HasAuthoredValueOpinion():
        return attr.Get()
    return None


def number(value, scale=1.0):
    if value is None:
        return None
    value = float(value) * scale
    if math.isnan(value):
        return None
    if math.isinf(value):
        return "−∞" if value < 0 else "+∞"
    return value


def vector(value, scale=1.0):
    return [number(component, scale) for component in value] if value is not None and all(map(math.isfinite, value)) else None


def positive(value, scale):
    converted = number(value, scale)
    return converted if isinstance(converted, float) and converted > 0 else None


def joint_details(prim, meters):
    from pxr import UsdPhysics

    kind = prim.GetTypeName()
    joint = UsdPhysics.Joint(prim)
    angular = kind == "PhysicsRevoluteJoint"
    linear = kind == "PhysicsPrismaticJoint"
    scale = meters if linear else 1
    bodies = [
        [str(target) for target in relationship.GetTargets()]
        for relationship in (joint.GetBody0Rel(), joint.GetBody1Rel())
    ]
    drivers = []
    for schema in prim.GetAppliedSchemas():
        if not schema.startswith("PhysicsDriveAPI:"):
            continue
        axis = schema.split(":", 1)[1]
        drive = UsdPhysics.DriveAPI(prim, axis)
        drivers.append({
            "axis": axis,
            "type": declared(drive.GetTypeAttr()),
            "stiffness": number(declared(drive.GetStiffnessAttr())),
            "damping": number(declared(drive.GetDampingAttr())),
            "max_force": number(declared(drive.GetMaxForceAttr())),
            "target_position": number(declared(drive.GetTargetPositionAttr())),
            "target_velocity": number(declared(drive.GetTargetVelocityAttr())),
        })
    return {
        "name": prim.GetName(), "path": str(prim.GetPath()), "kind": kind,
        "enabled": joint.GetJointEnabledAttr().Get() is not False,
        "axis": prim.GetAttribute("physics:axis").Get() if angular or linear else None,
        "lower": number(prim.GetAttribute("physics:lowerLimit").Get(), scale) if angular or linear else None,
        "upper": number(prim.GetAttribute("physics:upperLimit").Get(), scale) if angular or linear else None,
        "limit_unit": "°" if angular else "m" if linear else None,
        "bodies": bodies, "drives": drivers,
    }


def mass_details(prim, meters, kilograms):
    from pxr import UsdPhysics

    mass = UsdPhysics.MassAPI(prim)
    return {
        "name": prim.GetName(), "path": str(prim.GetPath()),
        "mass_kg": positive(declared(mass.GetMassAttr()), kilograms),
        "density_kg_m3": positive(declared(mass.GetDensityAttr()), kilograms / meters ** 3),
        "center_m": vector(declared(mass.GetCenterOfMassAttr()), meters),
        "inertia_kg_m2": vector(declared(mass.GetDiagonalInertiaAttr()), kilograms * meters ** 2),
    }


def simready_details(metadata):
    validation = metadata.get("validation", {})
    if not isinstance(validation, dict):
        validation = {}
    features = {}
    for date, batch in sorted(validation.get("validated_features", {}).items()):
        if not isinstance(batch, dict):
            continue
        for name, feature in batch.items():
            if isinstance(feature, dict) and isinstance(feature.get("passed"), bool):
                features[name] = {"name": name, "date": date, "passed": feature["passed"]}
    return {
        "profile": validation.get("profile"),
        "profile_version": validation.get("profile_version"),
        "category": metadata.get("category"),
        "asset_type": metadata.get("asset_type"),
        "qcode": metadata.get("qcode"),
        "mass_kg": number(metadata["mass"]) if isinstance(metadata.get("mass"), (float, int)) else None,
        "rigid_bodies": metadata.get("rigid_body_count"),
        "author": metadata.get("author"),
        "generated": metadata.get("usd_date_generated"),
        "features": sorted(features.values(), key=lambda row: row["name"]),
    }


def inspect_entry_layer(path):
    # 只读官方入口层的元数据，不打开 payload、材质或引用的文件。
    from pxr import Sdf

    layer = Sdf.Layer.OpenAsAnonymous(str(path))
    if not layer:
        raise ValueError("无法读取固定版本 USD 的入口层")
    metadata = layer.customLayerData.get("SimReady_Metadata", {})
    if not isinstance(metadata, dict) or not metadata:
        return {"origin": "online_missing"}
    pseudo = layer.pseudoRoot
    units = {
        "meters": number(pseudo.GetInfo("metersPerUnit")) if pseudo.HasInfo("metersPerUnit") else None,
        "up_axis": pseudo.GetInfo("upAxis") if pseudo.HasInfo("upAxis") else None,
    }
    details = simready_details(metadata)
    variants = metadata.get("Variants", {})
    physics = variants.get("Physics", {}) if isinstance(variants, dict) else {}
    details["engines"] = sorted(physics) if isinstance(physics, dict) else []
    extents = metadata.get("asset_extents")
    dimensions = vector(extents, units["meters"]) if isinstance(units["meters"], float) and extents is not None else None
    return {
        "origin": "nvidia_usd_metadata", "dimensions_m": dimensions, "units": units,
        "default_prim": "/" + layer.defaultPrim if layer.defaultPrim else None,
        "simready": details, "entry_bytes": path.stat().st_size,
    }


def inspect_usd(path, root_path=None):
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    stage = Usd.Stage.Open(str(path))
    if not stage:
        raise ValueError("OpenUSD 无法打开原始文件")
    root = stage.GetPrimAtPath(root_path) if root_path else stage.GetDefaultPrim()
    if root_path and not root:
        raise ValueError("找不到登记的模型根节点")
    prims = Usd.PrimRange(root, Usd.TraverseInstanceProxies()) if root else stage.Traverse(Usd.TraverseInstanceProxies())
    meters, kilograms = UsdGeom.GetStageMetersPerUnit(stage), UsdPhysics.GetStageKilogramsPerUnit(stage)
    if not all(math.isfinite(value) and value > 0 for value in (meters, kilograms)):
        raise ValueError("USD 声明的单位无效")

    count = Counter({key: 0 for key in ("prims", "meshes", "faces", "materials", "cameras", "rigid_bodies",
                                         "kinematic_bodies", "colliders", "active_colliders", "articulations", "joints")})
    materials, asset_refs, physics_materials, joints, masses, variants = set(), set(), [], [], [], []
    rigid_masses = []
    bounding_box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    scope = root if root else stage.GetPseudoRoot()
    bounds = bounding_box.ComputeWorldBound(scope).ComputeAlignedRange()
    dimensions = vector(bounds.GetSize(), meters) if not bounds.IsEmpty() else None
    for prim in prims:
        count["prims"] += 1
        if prim.IsA(UsdGeom.Mesh):
            count["meshes"] += 1
            faces = UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get()
            count["faces"] += len(faces) if faces is not None else 0
        if prim.IsA(UsdGeom.Gprim):
            material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
            if material:
                materials.add(str(material.GetPath()))
        if prim.IsA(UsdGeom.Camera):
            count["cameras"] += 1
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            count["rigid_bodies"] += 1
            if UsdPhysics.RigidBodyAPI(prim).GetKinematicEnabledAttr().Get():
                count["kinematic_bodies"] += 1
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            count["colliders"] += 1
            if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is not False:
                count["active_colliders"] += 1
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            count["articulations"] += 1
        if prim.HasAPI(UsdPhysics.MassAPI):
            body = mass_details(prim, meters, kilograms)
            masses.append(body)
            if prim.HasAPI(UsdPhysics.RigidBodyAPI) and body["mass_kg"] is not None:
                rigid_masses.append(body["mass_kg"])
        if prim.HasAPI(UsdPhysics.MaterialAPI):
            m = UsdPhysics.MaterialAPI(prim)
            physics_materials.append({
                "path": str(prim.GetPath()), "static_friction": number(declared(m.GetStaticFrictionAttr())),
                "dynamic_friction": number(declared(m.GetDynamicFrictionAttr())),
                "restitution": number(declared(m.GetRestitutionAttr())),
            })
        if prim.IsA(UsdPhysics.Joint):
            joints.append(joint_details(prim, meters))
        for name in prim.GetVariantSets().GetNames():
            variant = prim.GetVariantSet(name)
            variants.append({"path": str(prim.GetPath()), "name": name, "selection": variant.GetVariantSelection(),
                             "options": variant.GetVariantNames()})
        if prim.IsA(UsdShade.Shader):
            for attr in prim.GetAttributes():
                if attr.GetTypeName() != Sdf.ValueTypeNames.Asset:
                    continue
                value = attr.Get()
                if value and value.path:
                    asset_refs.add(value.resolvedPath or value.path)
    layers = sorted({layer.realPath or layer.identifier for layer in stage.GetUsedLayers() if not layer.anonymous})
    count["materials"] = len(materials)
    count["joints"] = len(joints)
    stage_data = stage.GetRootLayer().customLayerData
    simready = next((value for key, value in stage_data.items()
                     if key.casefold().replace("_", "") == "simreadymetadata" and isinstance(value, dict)), {})
    return {
        "origin": "local_usd",
        "scope": str(scope.GetPath()),
        "default_prim": str(stage.GetDefaultPrim().GetPath()) if stage.GetDefaultPrim() else None,
        "units": {"meters": meters, "kilograms": kilograms, "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
                  "meters_authored": stage.HasAuthoredMetadata("metersPerUnit"),
                  "kilograms_authored": stage.HasAuthoredMetadata("kilogramsPerUnit"),
                  "up_axis_authored": stage.HasAuthoredMetadata("upAxis")},
        "dimensions_m": dimensions, "counts": dict(count), "joints": joints,
        "explicit_rigid_mass_kg": sum(rigid_masses) if rigid_masses else None,
        "explicit_mass_bodies": len(rigid_masses),
        "masses": masses, "physics_materials": physics_materials, "variants": variants,
        "references": {"layer_count": len(layers), "layers": layers[:120],
                       "material_asset_count": len(asset_refs), "material_assets": sorted(asset_refs)[:120],
                       "warnings": [str(error)[:500] for error in stage.GetCompositionErrors()][:20]},
        "simready": simready_details(simready) if simready else {},
    }


def inspect_glb(path):
    with path.open("rb") as stream:
        magic, version, _length, size, kind = struct.unpack("<4sIII4s", stream.read(20))
        if magic != b"glTF" or version != 2 or kind != b"JSON" or size > 32 * 1024 * 1024:
            raise ValueError("不支持该 GLB 头部")
        document = json.loads(stream.read(size))
    return {"origin": "local_glb", "counts": {
        name: len(document.get(name, [])) for name in ("nodes", "meshes", "materials", "cameras", "animations", "skins", "images")
    }, "generator": document.get("asset", {}).get("generator")}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--root")
    parser.add_argument("--entry-layer-only", action="store_true")
    args = parser.parse_args()
    try:
        if args.entry_layer_only:
            details = inspect_entry_layer(args.path)
        elif args.path.suffix.lower() in {".usd", ".usda", ".usdc", ".usdz"}:
            details = inspect_usd(args.path, args.root)
        elif args.path.suffix.lower() == ".glb":
            details = inspect_glb(args.path)
        else:
            details = {"origin": "local_geometry"}
        print(json.dumps(details, allow_nan=False, ensure_ascii=False))
    except (OSError, ValueError, RuntimeError, struct.error) as error:
        print(json.dumps({"error": str(error)}))
        raise SystemExit(1)


if __name__ == "__main__":
    main()
