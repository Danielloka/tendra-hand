"""Fusion 360 builder: sensing finger tip and thumb tip on the owner's tip shapes (2026-12-07).

Same design as the mesh preview `hardware/cad/fingertip/ref_tip/build_ref_tip.py`, which writes every
position into `ref_tip/fusion_layout.json`; this script reads that file and builds real B-Rep solids with the
TemporaryBRepManager, in one component per tip:

  joint part (the owner's body below z 5, unchanged) + core = one PETG print, nail, nail screws, board screw,
  FR4 stiffeners, flex PCB (pad, neck round the fold, tip tab, tail), 5 MLX90393 chips, 6 caps, 5 magnets,
  silicone outer shell (Dragon Skin 20) and soft layer (Dragon Skin 10).

Inputs (written by prep.py, STAGE "export" in the Palm design, then "inner" in the new design):
  <WORK>/<tip>_ref_local.smt   the owner's tip body in the fingertip frame (origin on the joint axis)
  <WORK>/<tip>_inner1.smt      the tip block (z >= 4) 1 mm inside its surface (Fusion Shell feature)

Run inside Fusion with globals TIP ('finger' or 'thumb'), WORK (folder of the .smt files), OFFSET_MM (where
the component goes, x offset) and LAYOUT_PATH. Units: the layout is in mm, Fusion works in cm.
"""

import json
import os

import adsk.core
import adsk.fusion

# set by the caller (exec globals) or found next to the repo layout
LAYOUT_PATH = globals().get("LAYOUT_PATH") or os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..",
    "..",
    "fingertip",
    "ref_tip",
    "fusion_layout.json",
)

BT = adsk.fusion.BooleanTypes
tbm = adsk.fusion.TemporaryBRepManager.get()

COLORS = {  # part -> (r, g, b)
    "Core + joint (PETG)": (200, 205, 214),
    "Nail (PETG)": (243, 239, 232),
    "Nail screw": (150, 156, 165),
    "Board screw (brass)": (201, 162, 74),
    "Stiffener (FR4)": (95, 127, 85),
    "Flex PCB": (200, 128, 31),
    "Chip MLX90393": (29, 31, 34),
    "Cap": (181, 139, 90),
    "Magnet N52": (213, 217, 222),
    "Skin shell (Dragon Skin 20)": (233, 201, 181),
    "Skin soft (Dragon Skin 10)": (244, 221, 207),
}


# ----------------------------------------------------------------------------- helpers (mm in, cm inside)
def P(v):
    return adsk.core.Point3D.create(v[0] / 10, v[1] / 10, v[2] / 10)


def V(v):
    return adsk.core.Vector3D.create(v[0], v[1], v[2])


def add(a, b, k=1.0):
    return [a[i] + k * b[i] for i in range(3)]


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


EX = [1.0, 0.0, 0.0]


def box(center, size, a, b):
    """Box centred on `center`, size[0] along a, size[1] along b, size[2] along a x b."""
    obb = adsk.core.OrientedBoundingBox3D.create(
        P(center), V(a), V(b), size[0] / 10, size[1] / 10, size[2] / 10
    )
    return tbm.createBox(obb)


def cyl(p1, p2, r):
    return tbm.createCylinderOrCone(P(p1), r / 10, P(p2), r / 10)


def half(p0, nrm, s=100.0):
    """Big box: the side of the plane through p0 where (p - p0) . nrm <= 0 (nrm in the YZ plane or Z)."""
    if abs(nrm[0]) > 0.9:
        raise ValueError("half() wants a normal in the YZ plane")
    tan = [0.0, nrm[2], -nrm[1]]
    if abs(tan[1]) + abs(tan[2]) < 1e-9:
        tan = [0.0, 1.0, 0.0]
    return box(add(p0, nrm, -s / 2), (s, s, s), EX, tan)


def op(target, tool, kind):
    tbm.booleanOperation(target, tbm.copy(tool), kind)
    return target


def inter(a, b):
    return op(tbm.copy(a), b, BT.IntersectionBooleanType)


def sub(a, *tools):
    a = tbm.copy(a)
    for t in tools:
        op(a, t, BT.DifferenceBooleanType)
    return a


def uni(*bodies):
    a = tbm.copy(bodies[0])
    for t in bodies[1:]:
        op(a, t, BT.UnionBooleanType)
    return a


def vol(b):
    return b.volume * 1000.0  # mm^3


# ----------------------------------------------------------------------------- build one tip
def build(tip, work):
    with open(LAYOUT_PATH) as fh:
        L = json.load(fh)
    C = L["consts"]
    T = L["tips"][tip]
    ref = tbm.createFromFile(os.path.join(work, tip + "_ref_local.smt")).item(0)
    inner1 = tbm.createFromFile(os.path.join(work, tip + "_inner1.smt")).item(0)

    z_keep, z_skin = C["Z_KEEP"], C["Z_KEEP"] + C["COLLAR_T"]
    joint = inter(ref, half([0, 0, z_keep], [0, 0, 1]))
    collar = inter(inter(ref, half([0, 0, z_keep], [0, 0, -1])), half([0, 0, z_skin], [0, 0, 1]))
    skin_zone = inter(ref, half([0, 0, z_skin], [0, 0, -1]))

    pc, u, n = T["pad"]["c"], T["pad"]["u"], T["pad"]["n"]
    tt, tn, tu = T["tip"]["top"], T["tip"]["n"], T["tip"]["u"]
    ct = C["CHIP_TOP"]
    stiff = C["STIFF"]
    flex_t = C["BOARD_T"] - stiff
    f1 = add(pc, n, -ct)  # pad board floor centre
    f2 = add(tt, tn, -ct)  # tip board floor, under the tip chip
    fold = T["fold"]
    rr = fold["r_mid"]  # flex mid-line radius of both neck arcs

    def perp(d):
        return [0.0, -d[2], d[1]]

    def sector(c, ps, pe):
        """Wedge from centre c between the rays through ps and pe (angle < 180 deg)."""
        d0 = [ps[i] - c[i] for i in range(3)]
        d1 = [pe[i] - c[i] for i in range(3)]
        m0, m1 = perp(d0), perp(d1)
        if dot(m0, d1) > 0:
            m0 = [-x for x in m0]
        if dot(m1, d0) > 0:
            m1 = [-x for x in m1]
        return inter(half(c, m0), half(c, m1))

    def ring(arc, r0, r1, w):
        c = arc["c"]
        rng = sub(
            cyl(add(c, EX, -w / 2), add(c, EX, w / 2), r1), cyl(add(c, EX, -w), add(c, EX, w), r0)
        )
        return inter(rng, sector(c, arc["start"], arc["end"]))

    # --- core: 1 mm inside the skin, behind both board floors; under the main neck arc the corner is a
    # cylinder that carries the flex (it stands the stiffener height above the tip floor: the raised band)
    arc1, arc2 = fold["arcs"]
    sec2 = sector(arc2["c"], arc2["start"], arc2["end"])
    base = inter(half(f1, n), half(f2, tn))
    region = uni(
        sub(base, sec2),
        inter(cyl(add(arc2["c"], EX, -20), add(arc2["c"], EX, 20), rr - flex_t / 2), sec2),
    )
    core = uni(inter(inner1, region), collar)

    # tail slot down the pad face
    tl = T["tail_len"]
    half_len = C["BOARD_LEN"] / 2
    tail_mid = add(f1, u, -(half_len + tl / 2))
    slot = box(add(tail_mid, n, -0.4), (C["TAIL_W"] + 0.2, tl + 0.4, 0.8), EX, u)

    # --- nail: U-shaped plate on the flat back
    w, z0, yb = T["nail_half_w"], T["nail_z0"], T["y_back"]
    y0, y1 = yb - C["NAIL_T"], yb + 1.0
    slab = uni(
        box([0, (y0 + y1) / 2, (z0 + w + 45) / 2], (2 * w, y1 - y0, 45 - z0 - w), EX, [0, 1, 0]),
        cyl([0, y0, z0 + w], [0, y1, z0 + w], w),
    )
    nail = inter(slab, ref)
    core = sub(core, slab, slot)
    ns = C["NAIL_SCREW"]
    screws = []
    for zs in T["nail_screw_z"]:
        head = cyl([0, yb - 0.35, zs], [0, yb, zs], ns["head_d"] / 2)
        shank = cyl([0, yb - ns["length"], zs], [0, yb - 0.3, zs], ns["d"] / 2)
        nail = sub(nail, head, cyl([0, yb - 3, zs], [0, yb + 0.1, zs], ns["clear"] / 2))
        core = sub(core, cyl([0, yb - 6, zs], [0, yb, zs], ns["pilot"] / 2))
        screws.append(uni(head, shank))

    # --- boards, chips, caps, magnets, screw
    bw, blen, tab = T["board_w"], C["BOARD_LEN"], C["TAB_LEN"]
    stiff_pad = box(add(f1, n, stiff / 2), (bw, blen, stiff), EX, u)
    flex_pad = box(add(f1, n, stiff + flex_t / 2), (bw, blen, flex_t), EX, u)
    tab_c = add(f2, tu, tab / 2 - C["TIP_CHIP_FROM_EDGE"])
    stiff_tip = box(add(tab_c, tn, stiff / 2), (C["TIP_BOARD_W"], tab, stiff), EX, tu)
    flex_tip = box(add(tab_c, tn, stiff + flex_t / 2), (C["TIP_BOARD_W"], tab, flex_t), EX, tu)
    chip = C["CHIP"]
    chips, magnets = [], []
    for ch in T["chips"]:
        top, cu, cn = ch["top"], ch["u"], ch["n"]
        chips.append(box(add(top, cn, -chip[2] / 2), chip, EX, cu))
        magnets.append(
            cyl(
                add(top, cn, C["SOFT_GAP"]),
                add(top, cn, C["SOFT_GAP"] + C["MAG_T"]),
                C["MAG_D"] / 2,
            )
        )
    caps = [box(cp["c"], cp["size"], EX, cp["u"]) for cp in T["caps"]]
    bs = C["BOARD_SCREW"]
    btop = add(f1, n, C["BOARD_T"])
    brass = uni(
        cyl(btop, add(btop, n, bs["head_h"]), bs["head_d"] / 2),
        cyl(add(btop, n, -bs["length"]), btop, bs["d"] / 2),
    )
    core = sub(core, cyl(add(f1, n, -4), f1, bs["pilot"] / 2))

    # flex neck: straight from the pad board's edge, then the S (small outward arc + main arc) to the tab
    w_f = C["FLEX_W"]
    pieces = [flex_pad, flex_tip]
    pieces += [
        ring(a_, rr - flex_t / 2, rr + flex_t / 2, w_f)
        for a_ in (arc1, arc2)
        if abs(a_["turn_deg"]) > 0.05
    ]
    if fold["l0"] > 0.01:
        mid = [(fold["a"][i] + fold["p0"][i]) / 2 for i in range(3)]
        pieces.append(box(mid, (w_f, fold["l0"], flex_t), EX, u))
    if fold["l1"] > 0.01:
        e2 = arc2["end"]
        mid = [(e2[i] + fold["b"][i]) / 2 for i in range(3)]
        pieces.append(box(mid, (w_f, fold["l1"], flex_t), EX, tu))
    tail = box(add(tail_mid, n, C["TAIL_T"] / 2 - 0.4), (C["TAIL_W"], tl, C["TAIL_T"]), EX, u)
    pieces.append(tail)
    flex = uni(*pieces)
    hole = cyl(add(btop, n, -2), add(btop, n, 0.1), bs["board_hole"] / 2)
    flex = sub(flex, hole)
    stiff_pad = sub(stiff_pad, hole)

    core = sub(core, flex, stiff_pad, stiff_tip, brass, *chips, *caps)
    printed = uni(core, joint)

    hard = uni(printed, nail, *screws, brass, flex, stiff_pad, stiff_tip, *chips, *caps, *magnets)
    skin = sub(skin_zone, hard)
    shell = sub(skin, inner1)
    soft = inter(skin, inner1)

    parts = [("Core + joint (PETG)", printed), ("Nail (PETG)", nail)]
    parts += [("Nail screw", s) for s in screws]
    parts += [
        ("Board screw (brass)", brass),
        ("Stiffener (FR4)", stiff_pad),
        ("Stiffener (FR4)", stiff_tip),
    ]
    parts += [("Flex PCB", flex)]
    parts += [("Chip MLX90393", c) for c in chips]
    parts += [("Cap", c) for c in caps]
    parts += [("Magnet N52", m) for m in magnets]
    parts += [("Skin shell (Dragon Skin 20)", shell), ("Skin soft (Dragon Skin 10)", soft)]
    info = {
        "joint_vol": round(vol(joint), 2),
        "printed_below_zkeep": round(vol(inter(printed, half([0, 0, z_keep], [0, 0, 1]))), 2),
        "neck_bend_r_inner": fold.get("r_inner"),
        "volumes": {
            nm: round(vol(b), 2)
            for nm, b in parts
            if nm.startswith(("Core", "Nail (", "Skin", "Flex"))
        },
    }
    return parts, info


def appearance(design, name, rgb):
    ap = design.appearances.itemByName("Tendra " + name)
    if ap:
        return ap
    lib = adsk.core.Application.get().materialLibraries.itemByName("Fusion Appearance Library")
    base = None
    for i in range(lib.appearances.count):
        a = lib.appearances.item(i)
        if a.name.startswith("Plastic - Matte"):
            base = a
            break
    ap = design.appearances.addByCopy(base, "Tendra " + name)
    for i in range(ap.appearanceProperties.count):
        p = ap.appearanceProperties.item(i)
        if (
            isinstance(p, adsk.core.ColorProperty)
            or p.objectType == adsk.core.ColorProperty.classType()
        ):
            cp = adsk.core.ColorProperty.cast(p)
            if cp and cp.value is not None:
                cp.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
                break
    return ap


def place(tip, work, offset_mm):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    parts, info = build(tip, work)
    root = design.rootComponent
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(offset_mm / 10, 0, 0)
    occ = root.occurrences.addNewComponent(m)
    comp = occ.component
    comp.name = "Sensing " + tip + " tip"
    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    keys = []
    for nm, b in parts:
        comp.bRepBodies.add(b, bf)
        bb = b.boundingBox
        keys.append(
            (
                nm,
                vol(b),
                (
                    bb.minPoint.x + bb.maxPoint.x,
                    bb.minPoint.y + bb.maxPoint.y,
                    bb.minPoint.z + bb.maxPoint.z,
                ),
            )
        )
    bf.finishEdit()
    bf.name = "Sensing " + tip + " tip (from fusion_layout.json)"
    # name bodies by volume + bounding-box centre (names set inside the edit do not survive)
    counts = {}
    used = set()
    for nm, v, c in keys:
        best, bd = None, 1e9
        for i in range(comp.bRepBodies.count):
            if i in used:
                continue
            b = comp.bRepBodies.item(i)
            bb = b.boundingBox
            cb = (
                bb.minPoint.x + bb.maxPoint.x,
                bb.minPoint.y + bb.maxPoint.y,
                bb.minPoint.z + bb.maxPoint.z,
            )
            d = abs(b.volume * 1000 - v) + sum(abs(cb[k] - c[k]) for k in range(3)) * 10
            if d < bd:
                best, bd = i, d
        used.add(best)
        counts[nm] = counts.get(nm, 0) + 1
        body = comp.bRepBodies.item(best)
        same = sum(1 for k in keys if k[0] == nm)
        body.name = nm if same == 1 else f"{nm} {counts[nm]}"
        body.appearance = appearance(design, nm, COLORS[nm])
    info["bodies"] = comp.bRepBodies.count
    return info


def run(_context: str):
    info = place(TIP, WORK, OFFSET_MM)  # noqa: F821
    print(json.dumps(info))
