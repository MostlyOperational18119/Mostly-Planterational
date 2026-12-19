"""Measure Wall-E's planar wall clearance from a private Onshape Draco GLB."""

import argparse
import json
import struct
from functools import lru_cache
from pathlib import Path

import DracoPy
import numpy as np
from scipy.spatial import ConvexHull

INCH = 0.0254

# GLB bounding-box centres in metres. Mounted copies share these part names.
DETACHED_PARTS = (
    ("1120-0003-0096", (0.02696, 0.17970, -0.28672)),
    ("Spur gear (24 teeth)", (0.04445, -0.13955, 0.26580)),
    ("Spur gear (24 teeth)", (-0.00827, -0.13956, 0.26579)),
)


def glb_header(file):
    """Read a self-contained GLB and locate the binary chunk."""
    magic, version, size, length, kind = struct.unpack("<4sIII4s", file.read(20))
    if (magic, version, kind) != (b"glTF", 2, b"JSON") or size != file.seek(0, 2):
        raise ValueError("Expected a complete GLB 2 file")
    file.seek(20)
    doc = json.loads(file.read(length))
    if file.read(8)[4:] != b"BIN\0":
        raise ValueError("Expected an embedded binary buffer")
    base = file.tell()

    return doc, base


def instances(doc, *, moving_groups=False):
    """Yield mesh instances with composed glTF transforms."""
    from scipy.spatial.transform import Rotation

    def visit(index, parent, drive, group=None):
        node = doc["nodes"][index]
        name = node.get("name", "")
        if "matrix" in node:
            local = np.array(node["matrix"]).reshape(4, 4).T
        else:
            local = np.eye(4)
            if "rotation" in node:
                local[:3, :3] = Rotation.from_quat(node["rotation"]).as_matrix()
            local[:3, :3] *= node.get("scale", 1)
            local[:3, 3] = node.get("translation", 0)
        world = parent @ local
        drive = drive or name.startswith("NEW DT ")
        if "Mecanum Wheel Set" in name:
            group = index
        elif name.startswith("am-5853-Red Hive"):
            group = "red"
        elif name.startswith("am-5853-Blue Hive"):
            group = "blue"
        if "mesh" in node:
            instance = name, drive, node["mesh"], world
            yield (*instance, group) if moving_groups else instance
        for child in node.get("children", []):
            yield from visit(child, world, drive, group)

    for root in doc["scenes"][doc.get("scene", 0)]["nodes"]:
        yield from visit(root, np.eye(4), False)


def read_parts(file):
    """Yield body name, drivetrain membership and world vertices in GLB metres."""
    doc, base = glb_header(file)

    @lru_cache(maxsize=32)
    def vertices(index):
        arrays = []
        for primitive in doc["meshes"][index]["primitives"]:
            draco = primitive.get("extensions", {}).get("KHR_draco_mesh_compression")
            if not draco:
                raise ValueError("Export from Onshape as compressed GLB")
            view = doc["bufferViews"][draco["bufferView"]]
            file.seek(base + view.get("byteOffset", 0))
            arrays.append(DracoPy.decode(file.read(view["byteLength"])).points)
        return np.vstack(arrays)

    for name, drive, index, world in instances(doc):
        yield name, drive, vertices(index) @ world[:3, :3].T + world[:3, 3]


def excluded_body(name, centre):
    return any(tag in name.lower() for tag in ("am-5851", "am-5852", "pollen", "nectar")) or any(
        name.endswith(part) and np.allclose(centre, position, atol=0.001, rtol=0)
        for part, position in DETACHED_PARTS
    )


def outline(points):
    points = np.unique(points, axis=0)
    if len(points) < 3 or np.linalg.matrix_rank(points - points[0]) < 2:
        return points
    return points[ConvexHull(points).vertices]


def moving_part(name, centre):
    """The Wall-E export flattens the two arms into the root assembly.
    Disambiguate repeated part names by their wheel-relative centres in inches.
    """
    x, _, z = centre
    if name in ("flowerR", "FlowerL") or (name in ("Part 17", "Part 18") and x < -11 and z < 2):
        return "ramp"
    if name in ("Right", "Left") or (x < -10.7 and name.startswith(("1121 Series", "1205 Series"))):
        return "arm"
    if -10.7 < x < -7.0 and 2 < z < 6.6 and not name.startswith("Funnel"):
        return "roller"
    return None


def measure(parts, *, articulated=False):
    """Keep the full exported envelope for standalone footprint reports.
    In the simulator the moving parts have their own collision shapes.
    """
    groups = {"Drivetrain": [], "Assembly": []}
    components = []
    wheels = []
    excluded = []
    bounds = []
    for name, drive, xyz in parts:
        low, high = xyz.min(axis=0), xyz.max(axis=0)
        centre = (low + high) / 2
        if excluded_body(name, centre):
            excluded.append(name)
            continue
        bounds.append((name, low, high))
        if drive and name == "Wheel Core":
            wheels.append(centre)
        # Onshape GLB is Y-up. Project X and Z onto the floor.
        hull = outline(xyz[:, [0, 2]])
        components.append((name, drive, centre, hull))
        if drive:
            groups["Drivetrain"].append(hull)
    if len(wheels) != 4:
        raise ValueError(f"Expected four Wheel Core bodies in NEW DT, found {len(wheels)}")
    origin = np.mean(wheels, axis=0)
    for name, drive, centre, hull in components:
        local = (centre - origin)[[2, 0, 1]] * [-1, -1, 1] / INCH + [0, 0, 0.052 / INCH]
        if not articulated or drive or moving_part(name, local) is None:
            groups["Assembly"].append(hull)
    footprints = {
        label: outline(np.vstack(shapes)) - origin[[0, 2]] for label, shapes in groups.items()
    }
    return footprints, excluded, bounds, origin


def clearance(hull, degrees, distance):
    """Signed gap to a full-height wall along +Z at zero yaw, in metres."""
    angle = np.radians(degrees)
    normal = np.stack([np.sin(angle), np.cos(angle)])
    return distance - (hull @ normal).max(axis=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "glb", type=Path, nargs="?", default=Path(__file__).parent / "cad/Wall-E.glb"
    )
    parser.add_argument(
        "--wall-in",
        type=float,
        default=15.5,
        help="distance from mean wheel centre to wall in inches",
    )
    args = parser.parse_args()
    with args.glb.open("rb") as file:
        footprints, excluded, bounds, origin = measure(read_parts(file))
    print(f"{len(bounds)} bodies retained, {len(excluded)} non-robot bodies excluded")
    for name in sorted(set(excluded)):
        print(f"  {excluded.count(name)} x {name}")
    for label, hull in footprints.items():
        width, length = np.ptp(hull, axis=0) / INCH
        radius = np.linalg.norm(hull, axis=1).max() / INCH
        print(f"{label}: {width:.2f} in wide x {length:.2f} in long")
        print(
            f"  Full-turn radius {radius:.2f} in, worst gap at {args.wall_in:g} in: "
            f"{args.wall_in - radius:+.2f} in"
        )
        gaps = clearance(hull, np.arange(0, 360, 90), args.wall_in * INCH)
        print("  Gap at 0/90/180/270 degrees (in):", np.round(gaps / INCH, 2))
    floor = origin[1] - 0.052  # nominal 104 mm mecanum wheels
    for name, low, high in bounds:
        if low[1] < floor - 0.01:
            print(f"  {name}: {(floor - low[1]) * 1000:.1f} mm below nominal floor")
    print("Furthest toward -Z:", min(bounds, key=lambda part: part[1][2])[0])


if __name__ == "__main__":
    main()
