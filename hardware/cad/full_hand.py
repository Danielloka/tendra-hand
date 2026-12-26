"""The standard hand (Fusion "Tendra Hand - full hand") -> hardware/robot_description/v1_export/.

    uv run --with manifold3d python hardware/cad/full_hand.py            # meshes + routes
    uv run python hardware/cad/full_hand.py --routes                              # only tendon_routes.json

Input: `full_hand_raw/` (git-ignored), written by fusion_scripts/ExportFullHand. Output: hand_v1.json, simplified
meshes and tendon_routes.json, which sim/convert_v1.py, mirror_export.py and tendra.tendon read.

tendon_routes.json holds what was MEASURED in the Fusion parts (joint drums, spool places) and the DIP linkage of
dip_linkage.py. The strand paths between the finger base and the spool are SCHEMATIC (straight pieces): inside its
sheath a strand keeps its length whatever the path, so they only matter for the picture. The old V1 palm and servo
layout (tendon_router.py) is in archive/.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import dip_linkage
import numpy as np

ROBOT = Path(__file__).resolve().parents[1] / "robot_description"
RAW, OUT = ROBOT / "full_hand_raw", ROBOT / "v1_export"
ROUTES = OUT / "tendon_routes.json"

SPOOL_R = 5.0  # strand centre line (forearm/params.py)
# Strand radius on each joint's drum, from the Fusion parts: every groove floor is r 6.0 (named 6 mm since V1), the
# thumb base's rotation drum has floor r 6.82 (strand r 7.0, palm/params.py ROT_DRUM_R). The old V1 had 7 mm on the
# finger mcp_flex and 7.5 mm on thumb_cmc_rot.
DRUMS = {"thumb_cmc_rot": 7.0}
DRUM_R = 6.0

SERVO_JOINTS = [
    "index_pip", "index_mcp_flex", "index_mcp_abd", "thumb_ip", "thumb_mcp_flex", "thumb_cmc_flex", "thumb_cmc_rot",
    "middle_pip", "middle_mcp_flex", "middle_mcp_abd", "ring_pip", "ring_mcp_flex", "ring_mcp_abd",
    "little_pip", "little_mcp_flex", "little_mcp_abd",
]  # fmt: skip
# Shaft (x, y, z, direction in y) of servo ID 1..16: shaft axis in the case top face, as engraved on the covers
SERVO_PLACE = {
    8: (-7.74, 40.0, -247.52, 1), 4: (-7.74, 40.0, -222.52, 1), 2: (-7.74, 40.0, -197.52, 1),
    6: (-7.74, 40.0, -172.52, 1), 12: (-47.32, 40.0, -260.02, 1), 7: (-47.32, 40.0, -235.02, 1),
    15: (-47.32, 40.0, -210.02, 1), 14: (-47.32, 40.0, -185.02, 1), 10: (-47.32, 12.5, -247.52, -1),
    13: (-47.32, 12.5, -222.52, -1), 11: (-47.32, 12.5, -197.52, -1), 16: (-47.32, 12.5, -172.52, -1),
    9: (-7.74, 12.5, -260.02, -1), 1: (-7.74, 12.5, -235.02, -1), 3: (-7.74, 12.5, -210.02, -1),
    5: (-7.74, 12.5, -185.02, -1),
}  # fmt: skip
GROOVE = {"flex": 10.6, "ext": 16.8}  # strand planes above the case top (hub groove, tensioner groove)
PALM_BASE_Z, FOREARM_TOP_Z = -17.0, -100.0  # both ends of the wrist link
BUNDLE_XY, CELL = (-27.5, 26.25), 2.6  # 9 x 4 sheath grid through the wrist
THUMB_BACK = (6.257, 22.2, 6.4)  # back end of the thumb base's hollow axle, on the cmc_rot axis

# How far simplifying may move a surface (mm): fine on the moving parts, coarse on what is only seen
TOL_MM = {"forearm": 0.15, "palm": 0.05, "wrist": 0.1, "servo": 0.15, "spool": 0.15}
TOL_SEGMENT_MM = 0.03


def drum(joint: str) -> float:
    return DRUMS.get(joint, DRUM_R)


def strands() -> list[dict]:
    joints = {j["name"]: j for j in json.loads((OUT / "hand_v1.json").read_text(encoding="utf-8"))["joints"]}
    rows = []
    for i, joint in enumerate(SERVO_JOINTS):
        x, y, z, out = SERVO_PLACE[i + 1]
        for side, s in (("flex", 1), ("ext", -1)):
            if joint.startswith("thumb"):
                entry = [*THUMB_BACK]
            else:  # the 2 x 3 sheath holes under each finger
                ax, ay, az = joints[joint.split("_")[0] + "_mcp_abd"]["point_mm"]
                row = ("mcp_flex", "pip", "mcp_abd").index(joint.split("_", 1)[1])
                entry = [ax + 1.4 * s, ay - 2.6 + 2.6 * row, az - 14.0]
            tangent = [x + s * SPOOL_R, y + out * GROOVE[side], z]
            rows.append((joint, side, i + 1, entry, tangent))
    # bundle cells: thumb-side strands in the thumb-side columns, so the fan does not cross
    cells = [(BUNDLE_XY[0] + (c - 4) * CELL, BUNDLE_XY[1] + (r - 1.5) * CELL) for c in range(9) for r in range(4)][2:34]
    order = sorted(range(32), key=lambda k: (rows[k][3][0], k))
    cell = {k: cells[n] for n, k in enumerate(order)}
    out_rows = []
    for k, (joint, side, sid, entry, tangent) in enumerate(rows):
        cx, cy = cell[k]
        pts = [entry, [cx, cy, PALM_BASE_Z], [cx, cy, FOREARM_TOP_Z], [tangent[0], tangent[1], FOREARM_TOP_Z - 35.0], tangent]
        out_rows.append({"name": f"{joint}_{side}", "joint": joint, "side": side, "servo_id": sid,
                         "tangent_mm": [round(v, 3) for v in tangent],
                         "points_mm": [[round(float(v), 3) for v in p] for p in pts]})  # fmt: skip
    return out_rows


def routes() -> dict:
    return {
        "source": "hardware/cad/full_hand.py",
        "units": "mm, V1 world frame, all joints at 0",
        "note": "Drums and spool places measured in Fusion; strand paths between them are schematic.",
        "spool_radius_mm": SPOOL_R,
        "drums_mm": {j: drum(j) for j in SERVO_JOINTS},
        "coupling": {
            "type": "linkage", "ratio": dip_linkage.RATIO,
            "joints": {f"{f}_dip": f"{f}_pip" for f in dip_linkage.FINGERS},
            "frame": "middle phalanx plane: x from the PIP axis toward the DIP axis, y toward the back of the finger; "
                     "pin angles from +x toward +y at q = 0; pin A on the proximal phalanx, pin B on the distal phalanx",
            "layout": {**dip_linkage.LAYOUT, "bar_plane_mm": dip_linkage.BAR_PLANE_MM},
            "linkages": dip_linkage.linkages(),
        },
        "servos": [{"id": i + 1, "joint": j, "servo_per_joint": drum(j) / SPOOL_R,
                    "shaft_mm": list(SERVO_PLACE[i + 1][:3]), "shaft_dir": [0, SERVO_PLACE[i + 1][3], 0]}
                   for i, j in enumerate(SERVO_JOINTS)],
        "strands": strands(),
    }  # fmt: skip


def read_bodies(path: Path) -> list[np.ndarray]:
    """Triangles (N x 3 x 3, mm) per Fusion body: ExportFullHand writes the body's number in the STL attribute."""
    dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec = np.frombuffer(path.read_bytes()[84:], dtype=dtype)
    return [rec["v"][rec["a"] == k].astype(np.float64) for k in np.unique(rec["a"])]


def weld(tris: np.ndarray, digits: int) -> tuple[np.ndarray, np.ndarray]:
    """(vertices, faces) with equal corners merged, and hairline gaps (< 0.02 mm) of Fusion's mesh closed."""
    v, f = np.unique(tris.reshape(-1, 3).round(digits), axis=0, return_inverse=True)
    f = f.reshape(-1, 3)
    edges = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    pairs, count = np.unique(edges, axis=0, return_counts=True)
    rim = np.unique(pairs[count == 1])
    to = np.arange(len(v))
    for i in rim:
        to[i] = to[rim[np.argmax(np.linalg.norm(v[rim] - v[i], axis=1) < 0.02)]]
    f = to[f]
    return v, f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]


def simplify_body(tris: np.ndarray, tol: float) -> np.ndarray:
    """A closed body with fewer triangles, no surface moved more than about `tol` (mm)."""
    import manifold3d as m3

    for digits in (5, 4):  # 0.01 um apart is the same corner; some bodies need the coarser step
        v, f = weld(tris, digits)
        try:
            body = m3.Manifold(m3.Mesh(v.astype(np.float32), f.astype(np.uint32)))
        except m3.ManifoldError:
            continue
        mesh = body.simplify(tol).to_mesh()
        return mesh.vert_properties[:, :3][mesh.tri_verts]
    raise SystemExit("a body's mesh is not closed: check it in Fusion")


def volume(tris: np.ndarray) -> float:
    return float(np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum() / 6)


def simplify() -> None:
    from mirror_export import stl_bytes

    spec = json.loads((RAW / "hand_v1.json").read_text(encoding="utf-8"))
    (OUT / "meshes").mkdir(parents=True, exist_ok=True)
    for part in spec["parts"]:
        name = part["name"]
        tol = TOL_MM.get(name, TOL_MM.get(name.split("_")[0], TOL_SEGMENT_MM))
        bodies = read_bodies(RAW / part["mesh"])
        tris = np.concatenate([simplify_body(b, tol) for b in bodies])
        change = 100 * volume(tris) / part["volume_mm3"] - 100
        print(f"{name:26s} {sum(map(len, bodies)):8d} -> {len(tris):6d}  volume {change:+.2f} %", flush=True)
        if abs(change) > 2.0:
            raise SystemExit(f"{name}: the simplified mesh lost its shape")
        (OUT / part["mesh"]).write_bytes(stl_bytes(tris, b"Tendra Hand V1"))
    (OUT / "hand_v1.json").write_bytes((RAW / "hand_v1.json").read_bytes())
    keep = {Path(p["mesh"]).name for p in spec["parts"]}
    for old in (OUT / "meshes").glob("*.stl"):
        if old.name not in keep:
            old.unlink()  # parts that no longer exist in the design


def main() -> None:
    if "--routes" not in sys.argv:
        simplify()
    ROUTES.write_text(json.dumps(routes(), indent=1) + "\n", encoding="utf-8", newline="\n")
    print("wrote", ROUTES)


if __name__ == "__main__":
    main()
