"""Cross-check projected CAD footprints against a stationary wall in MuJoCo."""

import argparse
from pathlib import Path

import mujoco
import numpy as np

from footprint import INCH, clearance, measure, read_parts


def contacts(hull, distance, angles):
    # Extrude the footprint for horizontal contact checks only. The body
    # rotates about the CAD wheel reference, independent of the mesh centroid.
    vertices = " ".join(f"{x} {y} {z}" for z in (-0.05, 0.05) for x, y in hull)
    model = mujoco.MjModel.from_xml_string(f"""
    <mujoco>
      <asset><mesh name="outline" vertex="{vertices}"/></asset>
      <worldbody>
        <geom type="box" pos="0 {distance + 0.05} 0" size="2 0.05 1"/>
        <body>
          <joint type="hinge" axis="0 0 1"/>
          <geom type="mesh" mesh="outline"/>
        </body>
      </worldbody>
    </mujoco>""")
    data = mujoco.MjData(model)
    result = []
    for angle in angles:
        data.qpos[0] = np.radians(angle)
        mujoco.mj_forward(model, data)
        result.append(data.ncon > 0)
    return np.array(result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "glb", type=Path, nargs="?", default=Path(__file__).parent / "cad/Wall-E.glb"
    )
    args = parser.parse_args()
    with args.glb.open("rb") as file:
        footprints, *_ = measure(read_parts(file))
    angles = np.arange(360)
    for name, hull in footprints.items():
        for inches in (10, 15.5):
            distance = inches * INCH
            gaps = clearance(hull, angles, distance)
            hits = contacts(hull, distance, angles)
            mismatch = (hits != (gaps < 0)) & (np.abs(gaps) > 0.0001)
            if mismatch.any():
                raise RuntimeError(f"{name}: geometry mismatch at {angles[mismatch]} degrees")
            print(f"{name}, {inches:g} in: contact at {hits.sum()}/360 sampled headings")
