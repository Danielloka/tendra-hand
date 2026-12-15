"""Control box under the forearm (owner, 2026-12-15): the servo bus splitters, the URT-2 and the ESP32, in a box that
hangs under the bay's bottom plate. Remove 4 screws and it comes off; the bay works without it.

Inside (from the bottom plate down), every level an open printed tray standing on the one below (corner legs):

- a 7 mm cable deck under the plate: the servo cables come down the plate's slots, turn and run to their ports.
- level 1: 6 x SCS-Y4-2012 splitters (2 columns x 3 rows). The top servos' cables (39 mm left below the plate)
  reach this level.
- level 2: 6 splitters.
- level 3: 2 splitters + the URT-2 (on 4 M3 bosses).
- floor: the ESP32-S3 board (on a bed with slots for its pin rows; its USB-C at a hole in the wall) and the 40 mm
  fan, which moves here from the bottom plate when the box is on: it blows in through a grille in the floor, through
  the trays and the plate's grille into the bay (the chimney as before, now cooling the electronics too).

Two bus lines of 8 servos (7 splitters each: in, servo, out; the 8th servo plugs into the 7th's out). Power: 5 V to
the C+/C- pads of each line's middle splitter, each line through its own 5 A inline fuse (on the floor beside the
fan); the URT-2 carries signal + GND only.

The box hangs on 4 lugs under the bottom plate's corners (forearm.plate_bottom), one M2 x 8 self-tapping through
each x wall into each lug. The trays stand on each other; the top one is held down by the lugs.

Sizes marked (verify) are from a seller page or a photo, not measured.
Run: uv run --no-project --python 3.12 --with cadquery --with numpy python hardware/cad/forearm/ebox.py
"""

from __future__ import annotations

import json
from pathlib import Path

import cadquery as cq
import forearm as F
import parts as PT

OUT = Path(__file__).resolve().parent / "out" / "ebox"

# ---------------------------------------------------------------------------------------------------------------
# bought parts
# ---------------------------------------------------------------------------------------------------------------
SPLITTER = {  # SCS-Y4-2012 (owner photo 2026-12-15): in/out sockets face +-x near the +y end, the servo socket faces -y
    "body": (17.0, 20.0),  # socket span x, PCB + servo socket y (verify)
    "h": 8.0,  # PCB 1.6 + sockets (verify)
    "plug_out": 4.5,  # a plug sticks out this far past its socket (owner: plug ~10 x 10 x 5)
    "bend": 3.0,  # room for the cable to turn up or down behind a plug
}
URT2 = {
    "size": (55.8, 36.6, 11.5),
    "holes": (48.8, 28.8),
    "screw": "4 x M3 x 6 self-tapping",
}  # (verify)
ESP32 = {
    "size": (65.0, 28.0, 14.0),
    "pin_row": 11.0,
}  # owner measured; |y| of the pin rows from the centre (verify)
FAN_T = 10.0

# ---------------------------------------------------------------------------------------------------------------
# box (bay frame x, y; depth d below the bottom plate's underside, z = Z_UNDER - d)
# ---------------------------------------------------------------------------------------------------------------
Z_UNDER = F.Z_BOT - F.BOT_PLATE_T
HX, HY = F.X_SIDE + F.COVER_T, F.FRONT_Y[1]  # outline = the bottom plate's (38.95 x 43.1)
WALL, FLOOR = 2.0, 2.5
IX, IY = HX - WALL, HY - WALL  # inner half sizes
TRAY_T = 1.5
PAD = 1.5  # splitter PCB on 4 corner pads (solder joints underneath)
# levels: (top face of the tray, depth below the plate). Each level's tray sits at its bottom.
CABLE_DECK = 7.0  # free height under the plate: the servo cables come down the plate slots, turn and run to their ports
TRAY_D = {1: 14.0 + CABLE_DECK, 2: 28.0 + CABLE_DECK, 3: 46.0 + CABLE_DECK}  # tray underside depth; top = this - TRAY_T
FLOOR_D = 64.0 + CABLE_DECK  # floor top
DEPTH = FLOOR_D + FLOOR  # 73.5
COLS = (-16.5, 16.5)  # splitter column centres (x)
ROW_ENV = 27.0  # one row: servo plug side bend 3 + plug 4 + body 20
ROWS_Y0 = -40.5  # bottom of row 0's envelope
CHANNEL_X = 32.9  # |x| beyond this: the cable channels along the x walls (servo cables down, links)
CORNER = (
    CHANNEL_X,
    IX - 0.65,
    36.3,
    IY - 0.7,
)  # |x0|,|x1|,|y0|,|y1| of the corner columns (lugs above, legs below)
LUG_SCREW_D = 5.0  # depth of the box screws
FAN_C = (0.0, -(IY - 20.5))  # fan on the floor, the ESP32 beside it
ESP_C = (0.0, IY - ESP32["size"][1] / 2 - 0.5)
ESP_BED = 9.0  # pins under the board
URT_C = (0.0, IY - URT2["size"][1] / 2 - 1.0)
POWER_HOLE = (
    +1,
    -30.0,
    58.0,
    7.0,
)  # x wall side, y, depth, dia: the 5 V cable in (zip-tie it inside)


def z(d: float) -> float:
    return Z_UNDER - d


def rbox(hx: float, hy: float, d0: float, d1: float, r: float) -> cq.Workplane:
    return PT.box(-hx, hx, -hy, hy, z(d1), z(d0)).edges("|Z").fillet(r)


def splitter_slots(level: int) -> list[tuple[float, float]]:
    """(x, y) of each splitter body centre on a level (servo socket toward -y)."""
    rows = (0, 1, 2) if level in (1, 2) else (0,)
    out = []
    for k in rows:
        y_top = ROWS_Y0 + ROW_ENV * (k + 1)
        for x in COLS:
            out.append((x, y_top - SPLITTER["body"][1] / 2))
    return out


def corner_boxes(d0: float, d1: float) -> cq.Workplane:
    x0, x1, y0, y1 = CORNER
    out = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            xa, xb = sorted((sx * x0, sx * x1))
            ya, yb = sorted((sy * y0, sy * y1))
            b = PT.box(xa, xb, ya, yb, z(d1), z(d0))
            out = b if out is None else out.union(b)
    return out


def plate_lugs() -> cq.Workplane:
    """Added to the bottom plate: the 4 corner lugs the box screws into (pilot along x)."""
    lugs = corner_boxes(-0.01, TRAY_D[1] - TRAY_T)
    for sx in (-1, 1):
        for sy in (-1, 1):
            yc = sy * (CORNER[2] + CORNER[3]) / 2
            lugs = lugs.cut(
                F.xcyl(
                    F.PILOT_M2 / 2, sx * (CORNER[1] + 1), sx * (CORNER[0] - 1), yc, z(LUG_SCREW_D)
                )
            )
    return lugs


def fan_grille_floor() -> cq.Workplane:
    return F.fan_grille(z(DEPTH) - 1, z(FLOOR_D) + 1).translate((FAN_C[0], FAN_C[1], 0))


def box() -> cq.Workplane:
    outer = rbox(HX, HY, 0.0, DEPTH, F.CORNER_R)
    inner = rbox(IX, IY, -1.0, FLOOR_D, F.CORNER_R - WALL)
    b = outer.cut(inner)
    # floor: fan grille + 4 M3 clearance holes (M3 x 16 from below, nut on the fan's top)
    b = b.cut(fan_grille_floor())
    h = F.FAN["hole_pitch"] / 2
    for dx in (-h, h):
        for dy in (-h, h):
            b = b.cut(PT.cyl(3.4 / 2, z(DEPTH) - 1, z(FLOOR_D) + 1, FAN_C[0] + dx, FAN_C[1] + dy))
    # ESP32 bed on the floor: two slots for the pin rows, open at the ends
    ex, ey, _ = ESP32["size"]
    bed = PT.box(
        -ex / 2 + 2,
        ex / 2 - 2,
        ESP_C[1] - ey / 2 + 1,
        ESP_C[1] + ey / 2 - 1,
        z(FLOOR_D),
        z(FLOOR_D - ESP_BED),
    )
    for sy in (-1, 1):
        yc = ESP_C[1] + sy * ESP32["pin_row"]
        bed = bed.cut(
            PT.box(-ex / 2, ex / 2, yc - 3.0, yc + 3.0, z(FLOOR_D) - 1, z(FLOOR_D - ESP_BED) + 1)
        )
    b = b.union(bed)
    # USB-C of the ESP32 through the -x wall (cable plug overmold ~ 12 x 7)
    usb_d = FLOOR_D - ESP_BED - 1.6 - 1.6
    b = b.cut(
        PT.box(-HX - 1, -IX + 0.5, ESP_C[1] - 6.5, ESP_C[1] + 6.5, z(usb_d + 4.0), z(usb_d - 4.0))
        .edges("|X")
        .fillet(2.0)
    )
    # power cable in
    sx, py, pd, pdia = POWER_HOLE
    xa, xb = sorted((sx * (IX - 1), sx * (HX + 1)))
    b = b.cut(F.xcyl(pdia / 2, xa, xb, py, z(pd)))
    # box screws into the plate's lugs
    for s in (-1, 1):
        for sy in (-1, 1):
            yc = sy * (CORNER[2] + CORNER[3]) / 2
            xa, xb = sorted((s * (IX - 0.5), s * (HX + 1)))
            b = b.cut(F.xcyl(F.CLEAR_M2 / 2, xa, xb, yc, z(LUG_SCREW_D)))
    return b


def tray(level: int) -> cq.Workplane:
    """One level: an open plate with a pad set and a window under each splitter, slots where the cables pass, legs
    down to the level below (corner columns)."""
    d1 = TRAY_D[level]
    d0 = d1 - TRAY_T
    t = PT.box(-CHANNEL_X, CHANNEL_X, -(IY - 0.7), IY - 0.7, z(d1), z(d0))
    t = t.union(corner_boxes(d0, d1))
    bx, by = SPLITTER["body"]
    for x, y in splitter_slots(level):
        t = t.cut(
            PT.box(
                x - bx / 2 + 2.5,
                x + bx / 2 - 2.5,
                y - by / 2 + 2.5,
                y + by / 2 - 2.5,
                z(d1) - 1,
                z(d0) + 1,
            )
        )
        for px in (x - bx / 2 + 1.25, x + bx / 2 - 1.25):  # pads under the PCB's corners
            for py in (y - by / 2 + 1.25, y + by / 2 - 1.25):
                t = t.union(
                    PT.box(px - 1.25, px + 1.25, py - 1.25, py + 1.25, z(d0) - 0.01, z(d0 - PAD))
                )
        # the cable behind the servo plug goes up or down here
        yb = y - by / 2 - SPLITTER["plug_out"]
        t = t.cut(PT.box(x - 14.0, x + 14.0, yb - SPLITTER["bend"], yb, z(d1) - 1, z(d0) + 1))
    if level == 3:  # the URT-2 on 4 bosses, a window under it
        hx, hy = (v / 2 for v in URT2["holes"])
        for sx in (-1, 1):
            for sy in (-1, 1):
                cx, cy = URT_C[0] + sx * hx, URT_C[1] + sy * hy
                t = t.union(PT.cyl(3.0, z(d0) - 0.01, z(d0 - 4.0), cx, cy))
                t = t.cut(PT.cyl(2.5 / 2, z(d1) - 1, z(d0 - 4.0) + 1, cx, cy))
        t = t.cut(
            PT.box(-hx + 4, hx - 4, URT_C[1] - hy + 4, URT_C[1] + hy - 4, z(d1) - 1, z(d0) + 1)
        )
    # legs: corner columns down to the next level's tray top (or the floor)
    below = {1: TRAY_D[2] - TRAY_T, 2: TRAY_D[3] - TRAY_T, 3: FLOOR_D}[level]
    return t.union(corner_boxes(d1 - 0.01, below))


# ---------------------------------------------------------------------------------------------------------------
# bought-part dummies (for checks and the picture)
# ---------------------------------------------------------------------------------------------------------------
def splitter_dummy(x: float, y: float, d_pcb: float) -> cq.Workplane:
    bx, by = SPLITTER["body"]
    po = SPLITTER["plug_out"]
    body = PT.box(
        x - bx / 2, x + bx / 2, y - by / 2, y + by / 2, z(d_pcb), z(d_pcb - SPLITTER["h"])
    )
    yt = y + by / 2 - 5.0
    plugs = PT.box(
        x - bx / 2 - po, x + bx / 2 + po, yt - 5.0, yt + 5.0, z(d_pcb - 1.6), z(d_pcb - 6.6)
    )
    sp = PT.box(x - 5.0, x + 5.0, y - by / 2 - po, y - by / 2, z(d_pcb - 1.6), z(d_pcb - 6.6))
    return body.union(plugs).union(sp)


def dummies() -> dict:
    out = {"splitters": [], "boards": [], "fan": []}
    for lv in (1, 2, 3):
        d_pcb = TRAY_D[lv] - TRAY_T - PAD
        for x, y in splitter_slots(lv):
            out["splitters"].append(splitter_dummy(x, y, d_pcb).val())
    ux, uy, uh = URT2["size"]
    d_u = TRAY_D[3] - TRAY_T - 4.0
    out["boards"].append(
        PT.box(-ux / 2, ux / 2, URT_C[1] - uy / 2, URT_C[1] + uy / 2, z(d_u), z(d_u - uh)).val()
    )
    ex, ey, eh = ESP32["size"]
    d_e = FLOOR_D - ESP_BED
    out["boards"].append(
        PT.box(-ex / 2, ex / 2, ESP_C[1] - ey / 2, ESP_C[1] + ey / 2, z(d_e), z(d_e - 5.0)).val()
    )
    fx, fy = FAN_C
    out["fan"].append(
        PT.box(fx - 20, fx + 20, fy - 20, fy + 20, z(FLOOR_D), z(FLOOR_D - FAN_T)).val()
    )
    return {k: cq.Compound.makeCompound(v) for k, v in out.items()}


def checks(printed: dict, dm: dict) -> dict:
    """Overlap volumes (mm3) between every printed part and bought part, and the lugs (plate) against the rest."""
    shapes = {**{k: v.val() for k, v in printed.items()}, **dm, "plate_lugs": plate_lugs().val()}
    names = list(shapes)
    res = {}
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            v = shapes[a].intersect(shapes[b]).Volume()
            if v > 1e-3:
                res[f"{a}|{b}"] = round(v, 3)
    return res


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    printed = {"box": box(), "tray_1": tray(1), "tray_2": tray(2), "tray_3": tray(3)}
    dm = dummies()
    info = {}
    for name, wp in printed.items():
        v = wp.val()
        info[name] = {
            "valid": v.isValid(),
            "solids": len(wp.solids().vals()),
            "vol_cm3": round(v.Volume() / 1000, 1),
        }
        ww = wp.translate(F.TO_WORLD)
        cq.exporters.export(ww, str(OUT / f"{name}.step"))
        cq.exporters.export(ww, str(OUT / f"{name}.stl"), tolerance=0.05, angularTolerance=0.2)
    for name, shp in dm.items():
        cq.exporters.export(
            cq.Workplane().add(shp.translate(F.TO_WORLD)), str(OUT / f"{name}.stl"), tolerance=0.1
        )
    clash = checks(printed, dm)
    summary = {
        "printed": info,
        "depth_mm": DEPTH,
        "forearm_length_with_box_mm": round(-(Z_UNDER - DEPTH + F.BAY_Z0) + 0.0, 1),
        "splitters": sum(len(splitter_slots(lv)) for lv in (1, 2, 3)),
        "overlaps_mm3": clash,
    }
    (OUT / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))
    ok = all(v["valid"] and v["solids"] == 1 for v in info.values()) and not clash
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
