"""Export the standard hand (Fusion design "Tendra Hand - full hand") for the simulation. READ-ONLY for Fusion.

Writes the full-detail meshes and joints to hardware/robot_description/full_hand_raw/ (git-ignored; mm, V1 world
frame, all joints at 0). Run it in Fusion (Utilities > Scripts) with the design open, then hardware/cad/full_hand.py
(simplifies them into v1_export/) and `/regen-models`. It fails, and writes nothing,
when a joint axis below no longer matches a bearing hole in both parts it joins: then the design was changed and
JOINTS must be updated first.

Joint axes are written closing-positive (CLAUDE.md), see "closing_positive" in the JSON.
"""

import json
import math
import os
import struct

import adsk.core
import adsk.fusion

DESIGN = "Tendra Hand - full hand"
OUT = "C:/Users/07dan/Projects/Tendra-Hand/hardware/robot_description/full_hand_raw"

FINGERS = {"index": (0.0, 0.0), "middle": (-19.0, 4.0), "ring": (-38.0, 1.0), "little": (-57.0, -7.0)}  # x, z offsets
ROT_AXIS = (0.0, -0.8660254, 0.5)  # thumb_cmc_rot: out of the palm, 60 deg from the fingers' direction
THUMB_FLEX = (0.12005, -0.49639, -0.85976)  # thumb_cmc_flex, mcp_flex and ip: parallel, closing = across the palm


def joints():
    """name, parent, child, point on the axis (mm), closing-positive axis."""
    out = [
        ("thumb_cmc_rot", "palm", "thumb_base", (6.257, 8.333, 14.433), ROT_AXIS),
        ("thumb_cmc_flex", "thumb_base", "thumb_metacarpal", (8.15, -3.14, 2.95), THUMB_FLEX),
        ("thumb_mcp_flex", "thumb_metacarpal", "thumb_proximal", (8.15, -32.58, 19.95), THUMB_FLEX),
        ("thumb_ip", "thumb_proximal", "thumb_distal", (8.15, -62.03, 36.95), THUMB_FLEX),
    ]
    for f, (dx, dz) in FINGERS.items():
        out += [
            (f + "_mcp_abd", "palm", f + "_base", (-8.508 + dx, 19.023, 57.976 + dz), (0.0, 1.0, 0.0)),
            (f + "_mcp_flex", f + "_base", f + "_proximal", (-8.508 + dx, 19.023, 76.976 + dz), (1.0, 0.0, 0.0)),
            (f + "_pip", f + "_proximal", f + "_middle", (-8.508 + dx, 19.023, 110.976 + dz), (1.0, 0.0, 0.0)),
            (f + "_dip", f + "_middle", f + "_distal", (-8.508 + dx, 19.023, 138.976 + dz), (1.0, 0.0, 0.0)),
        ]
    return out


# Servo ID (engraved on the covers) by motor place: (cover side in y, x, z) in mm
SERVO_AT = {
    (1, -7.7, -247.5): 8, (1, -7.7, -222.5): 4, (1, -7.7, -197.5): 2, (1, -7.7, -172.5): 6,
    (1, -47.3, -260.0): 12, (1, -47.3, -235.0): 7, (1, -47.3, -210.0): 15, (1, -47.3, -185.0): 14,
    (-1, -47.3, -247.5): 10, (-1, -47.3, -222.5): 13, (-1, -47.3, -197.5): 11, (-1, -47.3, -172.5): 16,
    (-1, -7.7, -260.0): 9, (-1, -7.7, -235.0): 1, (-1, -7.7, -210.0): 3, (-1, -7.7, -185.0): 5,
}  # fmt: skip
SERVO_JOINTS = [
    "index_pip", "index_mcp_flex", "index_mcp_abd", "thumb_ip", "thumb_mcp_flex", "thumb_cmc_flex", "thumb_cmc_rot",
    "middle_pip", "middle_mcp_flex", "middle_mcp_abd", "ring_pip", "ring_mcp_flex", "ring_mcp_abd",
    "little_pip", "little_mcp_flex", "little_mcp_abd",
]  # fmt: skip
SEGMENT = {
    "Finger base": "base", "Finger proximal": "proximal", "Finger middle": "middle", "Finger tip": "distal",
    "Thumb rotate": "base", "Thumb proximal": "metacarpal", "Thumb middle": "proximal", "Thumb tip": "distal",
}  # fmt: skip
SOFT = ("tubes", "tendons", "wire", "plugs")  # flexible parts, left out
HIDDEN_OK = ("face_front",)  # hidden in the design only to look inside; the box is not closed without it


def part_of(occ, servo):
    top, comp = occ.fullPathName.split(":")[0], occ.component.name
    if comp in SEGMENT:
        return "%s_%s" % (top.split()[0].lower(), SEGMENT[comp])
    if comp == "Palm":
        return "palm"
    if comp == "wrist_link":
        return "wrist_link"
    if comp == "motor_with_spool":
        return servo[occ.fullPathName]
    return "forearm"


def servo_names(occs):
    out = {}
    for o in occs:
        if o.component.name != "motor_with_spool":
            continue
        p = adsk.core.Point3D.create(0, 0, 0)
        z = adsk.core.Vector3D.create(0, 0, 1)
        p.transformBy(o.transform2)
        z.transformBy(o.transform2)
        side = 1 if z.y > 0 else -1
        near = [i for (s, x, h), i in SERVO_AT.items() if s == side and math.hypot(p.x * 10 - x, p.z * 10 - h) < 0.5]
        assert len(near) == 1, "motor %s is not at a known place" % o.name
        out[o.fullPathName] = "%02d_%s" % (near[0], SERVO_JOINTS[near[0] - 1])
    assert len(set(out.values())) == 16, out
    return out


def on_axis(body, point, axis, r_min=1.5):
    """True if the body has a round hole or pin (r >= r_min) on this axis (within 0.05 mm and 0.1 deg)."""
    for f in body.faces:
        g = f.geometry
        if g.objectType != "adsk::core::Cylinder" or g.radius * 10 < r_min:
            continue
        a, o = g.axis.asArray(), [v * 10 for v in g.origin.asArray()]
        if abs(sum(x * y for x, y in zip(a, axis))) < math.cos(math.radians(0.1)):
            continue
        d = [x - y for x, y in zip(o, point)]
        t = sum(x * y for x, y in zip(d, axis))
        if math.sqrt(sum((x - t * y) ** 2 for x, y in zip(d, axis))) < 0.05:
            return True
    return False


def triangles(body, tol_mm, angle):
    calc = body.meshManager.createMeshCalculator()
    calc.surfaceTolerance, calc.maxNormalDeviation = tol_mm / 10, angle
    m = calc.calculate()
    p, idx = m.nodeCoordinatesAsDouble, m.nodeIndices
    out = []
    for k in range(0, len(idx), 3):
        t = []
        for q in idx[k : k + 3]:
            t += [p[3 * q] * 10, p[3 * q + 1] * 10, p[3 * q + 2] * 10]
        out.append(t)
    return out


def run(_context: str):
    app = adsk.core.Application.get()
    doc = [d for d in (app.documents.item(i) for i in range(app.documents.count)) if d.name.startswith(DESIGN)][0]
    root = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType")).rootComponent
    occs = list(root.allOccurrences)
    servo = servo_names(occs)
    bodies = {}
    for o in occs:
        if o.component.name.startswith(SOFT) or o.component.name == "tension_key":
            continue
        for b in o.bRepBodies:
            if not b.isVisible and o.component.name not in HIDDEN_OK:
                continue
            name = part_of(o, servo)
            if o.component.name == "motor_with_spool":
                name = ("servo_" if b.name == "hls3606m" else "spool_") + name
            bodies.setdefault(name, []).append(b)
    spec = joints()
    bad = [(j, p) for j, a, c, pt, ax in spec for p in (a, c) if not any(on_axis(b, pt, ax) for b in bodies[p])]
    assert not bad, "no hole or pin on the joint axis: %s" % bad

    os.makedirs(OUT + "/meshes", exist_ok=True)
    parts = []
    for name in sorted(bodies):
        # the STL attribute holds the body's number, so full_hand.py can simplify each closed body on its own
        tris = [(t, k) for k, b in enumerate(bodies[name]) for t in triangles(b, 0.05, 0.5)]
        with open("%s/meshes/%s.stl" % (OUT, name), "wb") as f:
            f.write(b"Tendra Hand V1".ljust(80, b"\0") + struct.pack("<I", len(tris)))
            f.write(b"".join(struct.pack("<12fH", 0, 0, 0, *t, k) for t, k in tris))
        parts.append({"name": name, "mesh": "meshes/%s.stl" % name,
                      "volume_mm3": round(sum(b.volume for b in bodies[name]) * 1000, 1)})  # fmt: skip
        print(name, len(tris))
    out = {
        "source": "Fusion design '%s' version %d, exported by ExportFullHand.py" % (DESIGN, doc.dataFile.versionNumber),
        "units": "mm, V1 world frame, all joints at 0",
        "closing_positive": True,
        "note": "Joint axes are closing-positive: a positive rotation about the axis closes the hand.",
        "parts": parts,
        "joints": [{"name": n, "child": c, "parent": p, "point_mm": list(pt), "axis": list(ax), "angle_rad": 0.0}
                   for n, p, c, pt, ax in sorted(spec)],
    }  # fmt: skip
    with open(OUT + "/hand_v1.json", "w", encoding="utf-8", newline="\n") as f:
        json.dump(out, f, indent=1)
        f.write("\n")
    print(len(parts), "parts,", len(spec), "joints")
