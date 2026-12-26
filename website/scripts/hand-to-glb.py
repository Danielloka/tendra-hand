"""Build website/public/models/hand.glb, the rigged 3D hand the whole site shows, from the real design.

    uv run --with trimesh --with manifold3d python website/scripts/hand-to-glb.py

Reads hardware/robot_description/v1_export (Fusion "Tendra Hand - full hand"): forearm, wrist link, palm, five
fingers, 16 servos and 16 spools. Writes glTF (metres, Y up = fingertips, palm toward +Z, thumb toward +X) with the
nodes from public/models/README.md: one node per joint (local X = axis, positive = closing), fingertip markers,
and `extras.explode` offsets for the exploded view. The origin is on the
forearm's axis at the bottom of the palm, so the hand turns like an arm does.

The insides (32 tendons in PTFE tubes, motor cables) come from hand_details.py, the back cover from
hardware/cad/palm_cover. `arm.extras.strands` holds the 32 tendon paths for the glowing, moving cords.

With `--hd <file.glb>` it writes a finer, uncompressed copy for the Blender renders (render-hand.py) and stops.

Then it shrinks the file with meshopt (needs Node: `npx @gltf-transform/cli`).
"""

import json
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import manifold3d
import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hand_details as details

ROOT = Path(__file__).resolve().parents[2]
EXPORT = ROOT / "hardware/robot_description/v1_export"
OUT = ROOT / "website/public/models/hand.glb"
AXES = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=float)  # design (Z up, palm -Y) -> glTF (Y up, palm +Z)
ORIGIN_MM = np.array([-27.53, 26.25, -17.0])  # forearm axis, bottom of the palm
CREASE = np.cos(np.radians(32))  # sharper edges than this stay sharp
FINGERS = ("index", "middle", "ring", "little")
# Simplification tolerance (mm) per kind of part: small enough not to see, on screen.
TOLERANCE = {"forearm": 0.3, "palm": 0.15, "spool": 0.4, "servo": 0.15}
MATERIALS = {
    "shell": ([0.74, 0.75, 0.775, 1], 0.0, 0.48),
    "tip": ([0.055, 0.06, 0.07, 1], 0.0, 0.62),
    "motor": ([0.03, 0.032, 0.036, 1], 0.1, 0.42),
    "spool": ([0.42, 0.44, 0.48, 1], 0.25, 0.4),
    "cover": ([0.74, 0.75, 0.775, 1], 0.0, 0.42),
    "tube": ([0.82, 0.86, 0.9, 1], 0.0, 0.25),
    "wire_red": ([0.55, 0.02, 0.02, 1], 0.0, 0.4),
    "wire_black": ([0.015, 0.015, 0.017, 1], 0.0, 0.4),
    "wire_white": ([0.75, 0.75, 0.75, 1], 0.0, 0.4),
}


def to_gltf(p: np.ndarray) -> np.ndarray:
    return (np.asarray(p, dtype=float) - ORIGIN_MM) @ AXES.T / 1000


def load(name: str) -> tuple[np.ndarray, np.ndarray]:
    """Simplified triangles of one part, mm. Each closed body is simplified on its own (manifold3d)."""
    raw = (EXPORT / "meshes" / f"{name}.stl").read_bytes()
    n = struct.unpack_from("<I", raw, 80)[0]
    rec = np.frombuffer(raw, np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), n, 84)
    tol = TOLERANCE.get(name.split("_")[0], 0.05)
    verts, faces, base = [], [], 0
    for body in np.unique(rec["a"]):
        v, inv = np.unique(rec["v"][rec["a"] == body].reshape(-1, 3), axis=0, return_inverse=True)
        f = inv.reshape(-1, 3)
        solid = manifold3d.Manifold(manifold3d.Mesh(v.astype(np.float32), f.astype(np.uint32)))
        if solid.status() == manifold3d.Error.NoError and not solid.is_empty():
            small = solid.simplify(tol).to_mesh()
            v, f = np.asarray(small.vert_properties)[:, :3], np.asarray(small.tri_verts)
        verts.append(v)
        faces.append(f.astype(int) + base)
        base += len(v)
    return np.vstack(verts).astype(float), np.vstack(faces)


def shade(v: np.ndarray, f: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Smooth normals on round surfaces, hard ones on edges: splits vertices where faces meet sharply."""
    cross = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    area = np.linalg.norm(cross, axis=1)
    keep = area > 1e-12
    f, cross, area = f[keep], cross[keep], area[keep]
    unit = cross / area[:, None]
    a, b, c = (v[f[:, i]] for i in range(3))
    corner = np.stack([_angle(b - a, c - a), _angle(c - b, a - b), _angle(a - c, b - c)], 1)
    around: list[list[int]] = [[] for _ in v]
    for i, tri in enumerate(f):
        for k in tri:
            around[k].append(i)
    normals = np.empty((len(f), 3, 3))
    for i, tri in enumerate(f):
        for k in range(3):
            near = np.array(around[tri[k]])
            near = near[unit[near] @ unit[i] > CREASE]
            w = corner[near][f[near] == tri[k]]
            total = (unit[near] * w[:, None]).sum(0)
            normals[i, k] = total / max(np.linalg.norm(total), 1e-12)
    flat = np.hstack([v[f].reshape(-1, 3), normals.reshape(-1, 3)]).round(5)
    uniq, inv = np.unique(flat, axis=0, return_inverse=True)
    return uniq[:, :3], uniq[:, 3:], inv.reshape(-1, 3)


def _angle(p: np.ndarray, q: np.ndarray) -> np.ndarray:
    d = (p * q).sum(1) / np.maximum(np.linalg.norm(p, axis=1) * np.linalg.norm(q, axis=1), 1e-12)
    return np.arccos(np.clip(d, -1, 1))


class Glb:
    """Just enough of a glTF writer: nodes, one-material meshes, extras."""

    def __init__(self) -> None:
        self.blob = b""
        self.doc = {
            "asset": {"version": "2.0", "generator": "Tendra hand-to-glb.py", "copyright": "Tendra Hand, CERN-OHL-S-2.0"},
            "scene": 0, "scenes": [{"nodes": []}], "nodes": [], "meshes": [], "accessors": [], "bufferViews": [],
            "materials": [
                {"name": n, "pbrMetallicRoughness": {"baseColorFactor": c, "metallicFactor": m, "roughnessFactor": r}}
                for n, (c, m, r) in MATERIALS.items()
            ],
        }  # fmt: skip

    def accessor(self, a: np.ndarray, kind: str, target: int) -> int:
        a = a.astype("<u4") if kind == "SCALAR" else a.astype("<f4")
        self.doc["bufferViews"].append({"buffer": 0, "byteOffset": len(self.blob), "byteLength": a.nbytes, "target": target})
        acc = {"bufferView": len(self.doc["bufferViews"]) - 1, "componentType": 5125 if kind == "SCALAR" else 5126, "count": len(a), "type": kind}
        if kind == "VEC3":
            acc |= {"min": a.min(0).tolist(), "max": a.max(0).tolist()}
        self.blob += a.tobytes()
        self.doc["accessors"].append(acc)
        return len(self.doc["accessors"]) - 1

    def mesh(self, v: np.ndarray, f: np.ndarray, material: str) -> int:
        """`v` already in the frame of the node it will hang under."""
        p, n, t = shade(v * 1000, f)
        return self.raw(p / 1000, n, t, material)

    def raw(self, p: np.ndarray, n: np.ndarray, t: np.ndarray, material: str) -> int:
        prim = {
            "attributes": {"POSITION": self.accessor(p, "VEC3", 34962), "NORMAL": self.accessor(n, "VEC3", 34962)},
            "indices": self.accessor(t.reshape(-1), "SCALAR", 34963),
            "material": list(MATERIALS).index(material),
        }
        self.doc["meshes"].append({"primitives": [prim]})
        return len(self.doc["meshes"]) - 1

    def node(self, name: str, parent: int | None, m: np.ndarray | None = None, mesh: int | None = None, explode=None) -> int:
        node: dict = {"name": name}
        if m is not None:
            node["translation"] = m[:3, 3].tolist()
            q = trimesh.transformations.quaternion_from_matrix(m)
            node["rotation"] = [q[1], q[2], q[3], q[0]]
        if mesh is not None:
            node["mesh"] = mesh
        if explode is not None:
            node["extras"] = {"explode": [round(float(x), 5) for x in explode]}
        self.doc["nodes"].append(node)
        i = len(self.doc["nodes"]) - 1
        if parent is None:
            self.doc["scenes"][0]["nodes"].append(i)
        else:
            self.doc["nodes"][parent].setdefault("children", []).append(i)
        return i

    def find(self, name: str) -> int:
        return next(i for i, n in enumerate(self.doc["nodes"]) if n["name"] == name)

    def write(self, path: Path) -> None:
        self.doc["buffers"] = [{"byteLength": len(self.blob)}]
        text = json.dumps(self.doc, separators=(",", ":")).encode()
        text += b" " * (-len(text) % 4)
        blob = self.blob + b"\0" * (-len(self.blob) % 4)
        head = struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(blob))
        path.write_bytes(head + struct.pack("<I4s", len(text), b"JSON") + text + struct.pack("<I4s", len(blob), b"BIN\0") + blob)


def swept(part: tuple, about=0.0) -> tuple:
    """A part from hand_details (mm, with normals) in glTF space."""
    v, n, f = part
    return to_gltf(v) - about, n @ AXES.T, f


def frame(pivot: np.ndarray, axis: np.ndarray, toward: np.ndarray) -> np.ndarray:
    """Joint node: X = axis (positive = closing), Y toward the fingertip, so +Z is the palm side."""
    x = axis / np.linalg.norm(axis)
    y = toward - pivot
    y = y - x * (y @ x)
    if np.linalg.norm(y) < 2e-3:  # the thumb's base turns about its own length
        y = np.cross(x, [1, 0, 0])
    y /= np.linalg.norm(y)
    m = np.eye(4)
    m[:3, :3] = np.column_stack([x, y, np.cross(x, y)])
    m[:3, 3] = pivot
    return m


def shift(p) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = p
    return m


def main() -> None:
    hd = Path(sys.argv[sys.argv.index("--hd") + 1]) if "--hd" in sys.argv else None
    if hd:
        TOLERANCE.update(forearm=0.03, palm=0.02, spool=0.03, servo=0.02, wrist=0.02)
    spec = json.loads((EXPORT / "hand_v1.json").read_text())
    routes = json.loads((EXPORT / "tendon_routes.json").read_text())
    assert spec["closing_positive"]
    glb = Glb()
    arm = glb.node("arm", None)
    glb.node("forearm", arm, mesh=glb.mesh(*_local(load("forearm")), "shell"))
    glb.node("wrist_link", arm, shift([0, 0, 0]), glb.mesh(*_local(load("wrist_link")), "shell"), explode=[0, 0.02, 0])
    hand = glb.node("hand", arm, shift([0, 0, 0]), explode=[0, 0.045, 0])
    glb.node("palm", hand, mesh=glb.mesh(*_local(load("palm")), "shell"))
    cover = trimesh.load(ROOT / "hardware/cad/palm_cover/out/palm_cover.stl")
    glb.node("palm_cover", hand, shift([0, 0, 0]), glb.mesh(to_gltf(cover.vertices), cover.faces, "cover"), explode=[0, 0, -0.045])
    paths = details.strands(routes)
    for where, part in details.tubes(paths).items():
        parent = {"forearm": arm, "wrist_link": glb.find("wrist_link"), "hand": hand}[where]
        glb.node(f"tubes_{where}", parent, mesh=glb.raw(*swept(part), "tube"))
    glb.doc["nodes"][arm]["extras"] = {
        "strands": [{"joint": s["joint"], "side": s["side"], "points": to_gltf(s["points"]).round(5).tolist()} for s in paths]
    }

    # Fingers: identical parts, so the index finger's meshes are stored once and used four times.
    joints = {j["child"]: j for j in spec["joints"]}
    shared: dict[str, int] = {}
    for finger in ("thumb", *FINGERS):
        links = ("base", "metacarpal", "proximal", "distal") if finger == "thumb" else ("base", "proximal", "middle", "distal")
        tip_v = load(f"{finger}_distal")[0]
        last = to_gltf(joints[f"{finger}_distal"]["point_mm"])
        first = to_gltf(joints[f"{finger}_{links[0]}"]["point_mm"])
        tip_g = to_gltf(tip_v)
        reach = (tip_g - last) @ ((last - first) / np.linalg.norm(last - first))
        tip = tip_g[reach > reach.max() - 0.002].mean(0)
        parent, world = hand, np.eye(4)
        for link in links:
            j = joints[f"{finger}_{link}"]
            m = frame(to_gltf(j["point_mm"]), AXES @ np.array(j["axis"]), tip)
            local = np.linalg.inv(world) @ m
            step = local[:3, 3]
            # Exploded view: finger segments slide apart along the finger, the bases out of the palm.
            length = np.linalg.norm(step)
            out = step / length * (0.014 if link != links[0] else 0.016) if length > 1e-6 else np.zeros(3)
            if link == links[0]:
                away = to_gltf(j["point_mm"]) - to_gltf(ORIGIN_MM)
                out = np.array([away[0] * 0.3, 0.016, 0.0]) if finger != "thumb" else np.array([0.022, 0.0, 0.015])
            name = j["name"].replace("thumb_mcp_flex", "thumb_mcp")
            parent = glb.node(name, parent, local, explode=out)
            world = m
            key = link if finger != "thumb" else f"thumb_{link}"
            if key not in shared:
                v, f = load(f"{finger}_{link}")
                shared[key] = glb.mesh((to_gltf(v) - m[:3, 3]) @ m[:3, :3], f, "tip" if link == "distal" else "shell")
            glb.node(f"{finger}_{link}", parent, mesh=shared[key])
        glb.node(f"{finger}_tip", parent, shift((np.linalg.inv(world) @ np.append(tip, 1))[:3]))

    # Motors and spools: one node per motor, moving out sideways in the exploded view.
    names = [p["name"] for p in spec["parts"]]
    for servo in sorted(n for n in names if n.startswith("servo_")):
        number, joint = servo[6:8], servo[9:]
        sv, sf = load(servo)
        pv, pf = load(f"spool_{number}_{joint}")
        sv, pv = to_gltf(sv), to_gltf(pv)
        centre = (sv.min(0) + sv.max(0)) / 2
        side = np.array([centre[0], 0, centre[2]])
        side = side / max(np.linalg.norm(side), 1e-6)
        node = glb.node(f"motor_{number}", arm, shift(centre), explode=side * 0.062)
        glb.node(servo, node, mesh=glb.mesh(sv - centre, sf, "motor"))
        glb.node(f"spool_{number}", node, mesh=glb.mesh(pv - centre, pf, "spool"))
        raw = load(servo)[0]
        for material, parts in details.servo_leads(raw.min(0), raw.max(0), raw.mean(0)[0] < ORIGIN_MM[0]).items():
            glb.node(f"lead_{number}_{material}", node, mesh=glb.raw(*swept(details.merge(parts), centre), material))

    if hd:
        glb.write(hd)
        print(f"{hd} {hd.stat().st_size / 1e6:.1f} MB")
        return
    with tempfile.TemporaryDirectory() as tmp:
        big, small = Path(tmp) / "hand.glb", Path(tmp) / "small.glb"
        glb.write(big)
        tris = sum(glb.doc["accessors"][m["primitives"][0]["indices"]]["count"] // 3 for m in glb.doc["meshes"])
        print(f"{tris} triangles stored, {big.stat().st_size / 1e6:.2f} MB before compression")
        cmd = [shutil.which("npx"), "--yes", "@gltf-transform/cli@4", "meshopt", str(big), str(small), "--level", "medium"]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
        OUT.write_bytes(small.read_bytes())
    print(f"{OUT.relative_to(ROOT)} {OUT.stat().st_size / 1e6:.2f} MB, {len(glb.doc['nodes'])} nodes")


def _local(part: tuple[np.ndarray, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    return to_gltf(part[0]), part[1]


if __name__ == "__main__":
    main()
