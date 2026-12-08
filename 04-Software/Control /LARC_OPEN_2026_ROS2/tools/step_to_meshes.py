"""Tessellate the purchased-part STEP files of robotAssy.zip into recentred, decimated STL
meshes for larc_description (URDF + MuJoCo). Units stay millimetres (scale 0.001 in the models).

  python tools/step_to_meshes.py <dir with the extracted robotAssy.zip> [--out ros2_ws/src/larc_description/meshes]

The SolidWorks-native parts (.SLDPRT/.SLDASM: chassis plates, elevator carriage, intake, sorter,
doors) cannot be read without SolidWorks. Export them as STEP (File > Save As > STEP AP214) into
the same folder and add them to PARTS below; until then the generator models those parts
parametrically from the validated sim/firmware dimensions.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

# STEP file -> mesh name, target triangle count
PARTS = {
    "3624-0014-0096.step": ("omni_wheel_96mm", 6000),
    "5202-2402-0027.step": ("gobilda_5202_motor", 3000),
    "3967 VL5SL1X TOF Sensor.step": ("vl53l1x_board", 800),
    "4754.STEP": ("bno085_board", 800),
    "MG90S Micro Servo Motor.step": ("mg90s_servo", 1500),
    "L298N Motor Driver.STEP": ("l298n_driver", 2000),
    "XL4016.stp": ("xl4016_buck", 2000),
    "protoboard.step": ("teensy_protoboard", 1500),
    "qtrx-md-08x.step": ("qtrx_md_08x", 800),
    "300mm Body.STEP": ("linear_actuator_body", 1500),
    "300mm Rod.STEP": ("linear_actuator_rod", 400),
    "rail1.stp": ("elevator_rail", 300),
    "rail2.stp": ("elevator_slider", 600),
    "D-SUN-IRdetector1.step": ("dsun_ir_detector", 1000),
}


def tessellate(step: Path, tol=0.25, ang=0.35):
    import cadquery as cq
    shape = cq.importers.importStep(str(step))
    comp = cq.Compound.makeCompound(shape.vals()) if len(shape.vals()) != 1 else shape.val()
    verts, tris = comp.tessellate(tol, ang)
    v = np.array([[p.x, p.y, p.z] for p in verts], dtype=np.float64)
    f = np.array(tris, dtype=np.int64)
    return v, f


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "ros2_ws/src/larc_description/meshes"))
    a = ap.parse_args(argv)
    import trimesh
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for fname, (name, target) in PARTS.items():
        p = Path(a.src) / fname
        if not p.exists():
            print("missing", fname)
            continue
        v, f = tessellate(p)
        m = trimesh.Trimesh(v, f, process=True)
        n0 = len(m.faces)
        if n0 > target:
            # one gentle pass: harder passes move vertices on these multi-body STEP meshes
            # (fast_simplification stops short of the target on non-manifold pieces - fine)
            try:
                m = m.simplify_quadric_decimation(face_count=target)
            except Exception as e:  # noqa: BLE001
                print("  decimation failed", e)
        lo, hi = m.bounds
        c = (lo + hi) / 2
        m.apply_translation(-c)
        m.export(out / f"{name}.stl")
        manifest[name] = {"source": fname, "faces_in": int(n0), "faces": int(len(m.faces)),
                          "size_mm": np.round(hi - lo, 2).tolist(), "src_center_mm": np.round(c, 2).tolist()}
        print(f"{name:24s} {n0:7d} -> {len(m.faces):6d} faces  size {np.round(hi - lo, 1).tolist()} mm")
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1))


if __name__ == "__main__":
    main()
