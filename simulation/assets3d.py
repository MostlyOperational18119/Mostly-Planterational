"""Build local GPU triangle buffers from the team's GLB and the official STEP."""

import json
import sys
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory

import DracoPy
import fast_simplification
import numpy as np

from footprint import INCH, excluded_body, glb_header, instances, moving_part, measure, read_parts

CAD = Path(__file__).parent / "cad"
FIELD = CAD / "field-cad-step.step"
ROBOT = CAD / "Wall-E.glb"


def tessellate(source, target):
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.collections import (
        IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString,
        Sequence_TDF_Label,
    )
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Message import Message_ProgressRange
    from OCP.RWGltf import RWGltf_CafWriter
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("field"))
    reader = STEPCAFControl_Reader()
    if reader.ReadFile(str(source)) != IFSelect_RetDone or not reader.Transfer(doc):
        raise ValueError(f"Could not load {source}")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        BRepMesh_IncrementalMesh(tool.GetShape_s(roots.Value(i)), 0.7, False, 0.48, True)
    writer = RWGltf_CafWriter(TCollection_AsciiString(str(target)), True)
    info = IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString()
    if not writer.Perform(doc, info, Message_ProgressRange()):
        raise ValueError("STEP tessellation failed")


def material_color(material, *, onshape, field):
    rgb = material.get("pbrMetallicRoughness", {}).get("baseColorFactor", [0.5] * 3)[:3]
    # Our Onshape export stores the original sRGB swatches in baseColorFactor.
    # The STEP converter already produces linear glTF colors.
    if onshape:
        return [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in rgb]
    # Soften the STEP field's pure display primaries for alliance markings.
    if field:
        if rgb == [1, 0, 0]:
            return [0.82, 0.018, 0.032]
        if rgb == [0, 0, 1]:
            return [0.015, 0.095, 0.76]
    return rgb


def geometry(file, robot):
    doc, base = glb_header(file)

    onshape = robot and "ONSHAPE" in doc["asset"].get("generator", "").upper()

    def buffer(view):
        file.seek(base + view.get("byteOffset", 0))
        return file.read(view["byteLength"])

    @lru_cache(None)
    def field_buffer(index):
        return buffer(doc["bufferViews"][index])

    def accessor(index):
        a = doc["accessors"][index]
        dtype = {5123: "<u2", 5125: "<u4", 5126: "<f4"}[a["componentType"]]
        size = 3 if a["type"] == "VEC3" else 1
        return np.frombuffer(
            field_buffer(a["bufferView"]), dtype, a["count"] * size, a.get("byteOffset", 0)
        ).reshape(-1, 3)

    @lru_cache(None)
    def mesh(index):
        triangles, colors = [], []
        for p in doc["meshes"][index]["primitives"]:
            if p.get("mode", 4) != 4:
                continue
            if robot:
                view = p["extensions"]["KHR_draco_mesh_compression"]["bufferView"]
                decoded = DracoPy.decode(buffer(doc["bufferViews"][view]))
                points, faces = decoded.points, decoded.faces
            else:
                points = accessor(p["attributes"]["POSITION"])
                faces = accessor(p["indices"])
            material = doc["materials"][p["material"]] if "material" in p else {}
            color = material_color(material, onshape=onshape, field=not robot)
            triangles.append(points[faces])
            colors.append(np.broadcast_to(color, (len(faces), 3)))
        xyz = np.concatenate(triangles).astype("f4")
        rgb = np.concatenate(colors).astype("f4")
        centre = (xyz.min(axis=(0, 1)) + xyz.max(axis=(0, 1))) / 2
        # Weld the duplicate vertices at CAD face boundaries. Decimate each
        # material independently so holes and colored details survive.
        if len(xyz) > 350 and not (
            not robot and "Soft Tiles" in doc["meshes"][index].get("name", "")
        ):
            parts, paints = [], []
            palette, groups = np.unique(rgb, axis=0, return_inverse=True)
            for i, color in enumerate(palette):
                tris = xyz[groups == i]
                limit = 1350 if robot else 3000
                if len(tris) > 350:
                    grid = 0.00035 if robot else 0.0005
                    coords = np.rint(tris.reshape(-1, 3) / grid).astype(np.int64)
                    keys = coords @ np.array([1, 100000, 10000000000])
                    _, ix, inv = np.unique(keys, return_index=True, return_inverse=True)
                    pts = tris.reshape(-1, 3)[ix]
                    faces = inv.reshape(-1, 3)
                    faces = faces[np.all(faces != np.roll(faces, 1, axis=1), axis=1)]
                    target = min(limit, max(160, len(faces) // 3))
                    if len(faces) > target:
                        pts, faces = fast_simplification.simplify(
                            pts.astype("f8"), faces.astype("i4"), target_count=target
                        )
                    tris = pts[faces].astype("f4")
                parts.append(tris)
                paints.append(np.broadcast_to(color, (len(tris), 3)))
            xyz, rgb = np.concatenate(parts), np.concatenate(paints)
        return xyz, rgb, centre

    wheels = {}
    loose = []
    result = {None: []}
    for name, drive, index, matrix, group in instances(doc, moving_groups=True):
        if not robot and ("Glass 11in" in name or "187 pop rivet" in name):
            continue  # keep sight lines through the clear perimeter panels
        tri, rgb, centre = mesh(index)
        transform = matrix[:3, :3].astype("f4").T
        offset = matrix[:3, 3].astype("f4")
        centre = centre @ transform + offset
        if robot:
            if excluded_body(name, centre):
                continue
            if drive and name == "Wheel Core":
                wheels[group] = centre
        xyz = tri.reshape(-1, 3) @ transform + offset
        # Both exports are Y-up. Keep the cached robot in CAD coordinates. The red wall is at -X.
        pos = xyz[:, [2, 0, 1]] * np.array([-1, -1, 1], dtype="f4") / INCH
        if not robot:
            pos[:, :2] += 72
            # The AprilTag plate shares am-5888 with the clear bottom skin.
            if group in ("red", "blue") and "Hive Goal" in name and "Skin" in name:
                group += " skins"
            if name.startswith(("am-5851:", "am-5852:")):
                group = name.split(": ")[1]

        vertices = np.column_stack((pos, np.repeat(rgb, 3, axis=0)))
        if robot and not drive and group is None:
            loose.append((name, centre, vertices))
        else:
            result.setdefault(group, []).append(vertices)
    buffers = {}
    if robot:
        if len(wheels) != 4:
            raise ValueError("Cannot place robot without four wheel centres")
        x, y, z = np.mean(list(wheels.values()), axis=0)
        origin = np.array([-z, -x, y - 0.052]) / INCH
        for name, centre, vertices in loose:
            local = centre[[2, 0, 1]] * [-1, -1, 1] / INCH - origin
            result.setdefault(moving_part(name, local), []).append(vertices)
        for group in (None, "arm", "roller", "ramp"):
            if result.get(group):
                vertices = np.concatenate(result.pop(group))
                vertices[:, :3] -= origin
                buffers[group or "body"] = vertices
        centres = []
        for i, (part, (x, y, z)) in enumerate(wheels.items()):
            point = np.array([-z, -x, y]) / INCH
            centres.append(point - origin)
            vertices = np.concatenate(result[part])
            vertices[:, :3] -= point
            buffers[f"wheel{i}"] = vertices
        buffers["centres"] = np.asarray(centres)
    else:
        buffers["body"] = np.concatenate(result.pop(None))
        # Keep the original CAD poses for old replays. New runs reuse one
        # centred mesh per piece type and rotate each HIVE about its axle.
        for key in ("red", "blue"):
            buffers[key] = np.concatenate(result.pop(key))
            if key + " skins" in result:
                buffers[key + " skins"] = np.concatenate(result.pop(key + " skins"))
        for key in ("Pollen", "Red Nectar", "Blue Nectar"):
            copies = result.pop(key)
            centres = [(v[:, :3].min(0) + v[:, :3].max(0)) / 2 for v in copies]
            buffers[key + " starts"] = np.array(centres)
            buffers[key] = copies[0]
            buffers[key][:, :3] -= centres[0]
    return buffers


def load(source):
    cache = CAD / (source.stem + ".render.npz")
    if not source.exists():
        return None
    if not cache.exists() or cache.stat().st_mtime < max(
        p.stat().st_mtime
        for p in (source, Path(__file__), Path(__file__).with_name("footprint.py"))
    ):
        print(f"Preparing {source.name} for 3D viewing…", file=sys.stderr)
        with TemporaryDirectory(dir=CAD) as scratch:
            path = source
            if source == FIELD:
                path = Path(scratch) / "field.glb"
                tessellate(source, path)
            with path.open("rb") as f:
                data = geometry(f, source == ROBOT)
            temp = Path(scratch) / cache.name
            np.savez(temp, **data)
            temp.replace(cache)
    with np.load(cache) as arrays:
        return dict(arrays)


if __name__ == "__main__":
    if ROBOT.exists():
        with ROBOT.open("rb") as file:
            hulls, *_ = measure(read_parts(file), articulated=True)
        # Keep the projected hulls in the same inch coordinates as the GPU meshes.
        (CAD / "hulls.json").write_text(json.dumps({
            key: (-points[:, ::-1] / INCH).tolist() for key, points in hulls.items()
        }))
    for source in [FIELD, ROBOT]:
        data = load(source)
        if data is not None:
            print(
                source.name,
                {k: len(v) // 3 for k, v in data.items() if k != "centres"},
                "triangles",
            )
