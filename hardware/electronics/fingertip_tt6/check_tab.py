"""Checks on the built TT6 tab board (tt6_tab.kicad_pcb) that KiCad's DRC can't do. Run with KiCad's Python after
gen_tab_pcb.py; it reads the board itself (tracks, vias and pads), not the router's model.

Every Rx item (track, via, pad) is measured against every Tx item, edge to edge (track centreline minus w/2, via
centre minus r, pad outline).
1. No Rx copper over or under Tx (projected; a via is on both layers), and no opposite-layer near miss <= 0.25 mm
   (through 25 um PI that couples more than a same-layer gap).
2. Rx/Tx side coupling per pair: length along which Rx and Tx copper on the same layer are <= 0.25 mm apart.
   Rough capacitance ~0.036 pF/mm (0.1/0.1 coplanar strips on thin polyimide). Budget: <= 10 fF per pair outside
   the package (about a quarter of a taxel's Cm, TT6_SPEC 1.5). U1 pad to U1 pad is the package's own and is skipped.
3. The arm map: which pin feeds which arm line (the sheet must match it).
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pcbnew as pn

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tt6_tab as T  # noqa: E402

PF_PER_MM = 0.036
BUDGET_PF = 0.010
GAP = 0.25
STEP = 0.01


def xz(v) -> tuple[float, float]:
    return 100.0 - pn.ToMM(v.x), 100.0 - pn.ToMM(v.y)


class Item:
    def __init__(self, kind, net, layers, geom, ref=""):
        self.kind, self.net, self.layers, self.geom, self.ref = kind, net, layers, geom, ref
        self.cls = T.net_class(net)

    def gap(self, x: float, z: float) -> float:
        """Edge distance from the point (x, z) to this item's copper (negative inside)."""
        if self.kind == "track":
            (x0, z0), (x1, z1), w = self.geom
            dx, dz = x1 - x0, z1 - z0
            L2 = dx * dx + dz * dz
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (z - z0) * dz) / L2))
            return math.hypot(x - x0 - u * dx, z - z0 - u * dz) - w / 2
        if self.kind == "via":
            (cx, cz), r = self.geom
            return math.hypot(x - cx, z - cz) - r
        x0, x1, z0, z1 = self.geom
        dx, dz = max(x0 - x, x - x1, 0.0), max(z0 - z, z - z1, 0.0)
        return math.hypot(dx, dz) if dx or dz else -min(x - x0, x1 - x, z - z0, z1 - z)

    def samples(self) -> tuple[list[tuple[float, float]], float]:
        """Points along this item's copper and the half-width to take off: edge gap = other.gap(p) - half.
        Track: centreline, half = w/2. Via: its centre, half = r. Pad: its outline, half = 0."""
        if self.kind == "track":
            (x0, z0), (x1, z1), w = self.geom
            n = max(1, int(math.hypot(x1 - x0, z1 - z0) / STEP))
            return [(x0 + (x1 - x0) * k / n, z0 + (z1 - z0) * k / n) for k in range(n + 1)], w / 2
        if self.kind == "via":
            return [self.geom[0]], self.geom[1]
        x0, x1, z0, z1 = self.geom
        pts = []
        for (ax, az), (bx, bz) in (((x0, z0), (x1, z0)), ((x1, z0), (x1, z1)), ((x1, z1), (x0, z1)), ((x0, z1), (x0, z0))):
            n = max(1, int(math.hypot(bx - ax, bz - az) / STEP))
            pts += [(ax + (bx - ax) * k / n, az + (bz - az) * k / n) for k in range(n)]
        return pts, 0.0


def load(path: Path) -> list[Item]:
    b = pn.LoadBoard(str(path))
    items = []
    for t in b.GetTracks():
        net = t.GetNetname()
        if t.GetClass() == "PCB_VIA":
            items.append(
                Item(
                    "via", net, {"F", "B"}, (xz(t.GetPosition()), pn.ToMM(t.GetWidth(pn.F_Cu)) / 2)
                )
            )
        else:
            lay = "F" if t.GetLayer() == pn.F_Cu else "B"
            items.append(
                Item("track", net, {lay}, (xz(t.GetStart()), xz(t.GetEnd()), pn.ToMM(t.GetWidth())))
            )
    for fp in b.GetFootprints():
        for p in fp.Pads():
            if not p.GetNetname():
                continue
            bb = p.GetBoundingBox()
            xs = sorted((100.0 - pn.ToMM(bb.GetLeft()), 100.0 - pn.ToMM(bb.GetRight())))
            zs = sorted((100.0 - pn.ToMM(bb.GetTop()), 100.0 - pn.ToMM(bb.GetBottom())))
            items.append(Item("pad", p.GetNetname(), {"F"}, (*xs, *zs), fp.GetReference()))
    return items


def main() -> int:
    items = load(HERE / "tt6_tab.kicad_pcb")
    rx = [i for i in items if i.cls == "rx"]
    tx = [i for i in items if i.cls == "tx"]
    overlap, side, opp, closest = [], {}, {}, (math.inf, None)
    for a in rx:  # every Rx item against every Tx item, once
        pts, half = a.samples()
        for o in tx:
            if a.kind == o.kind == "pad" and a.ref == o.ref == "U1":
                continue  # the package's own pins
            gaps = [o.gap(*p) - half for p in pts]
            g_min = min(gaps)
            key = (a.net, o.net)
            if a.layers & o.layers:  # same layer: side coupling
                n = sum(1 for g in gaps if g <= GAP + 1e-9)
                if n:
                    side[key] = side.get(key, 0.0) + n * STEP
                if g_min < closest[0]:
                    closest = (g_min, (a.net, a.kind, o.net, o.kind, "same layer"))
            if (a.layers | o.layers) - (a.layers & o.layers):
                # copper on opposite layers (a via is on both): projected overlap, and near misses through 25 um PI
                if g_min < 0:
                    overlap.append((a.net, a.kind, o.net, o.kind))
                elif g_min <= GAP:
                    opp[key] = round(min(opp.get(key, math.inf), g_min), 3)
    print(f"1. Rx over/under Tx (projected, opposite layers): {len(overlap)} {'OK' if not overlap else overlap}")
    print(f"   opposite-layer near misses (edge gap <= {GAP}): {opp if opp else 'none'}")
    worst = sorted(side.items(), key=lambda kv: -kv[1])
    over = [(k, round(v * PF_PER_MM * 1000, 1)) for k, v in worst if v * PF_PER_MM > BUDGET_PF]
    print(f"2. Rx beside Tx (same layer, edge gap <= {GAP}): {len(worst)} pairs")
    for (r, t), v in worst[:6]:
        print(f"   {r:11s} / {t:11s} {v:5.2f} mm  ~{v * PF_PER_MM * 1000:4.1f} fF")
    print(f"   over the {BUDGET_PF * 1000:.0f} fF budget: {over if over else 'none'}")
    print(f"   closest same-layer Rx/Tx copper: {closest[0]:.3f} mm {closest[1]}")
    print("3. -x arm at the tab edge (top -> bottom):")
    for pin, (lay, z) in sorted(T.NEG_SLOTS.items(), key=lambda kv: (-kv[1][1], kv[1][0])):
        print(f"   z {z:5.2f} {lay}  pin {pin:2d}  {T.PIN_NET[pin]}")
    print(f"   z {T.NEG_GND_Z:5.2f} F+B GND guard {T.NEG_GND_W}")
    print("   +x arm (bottom -> top, F): " + ", ".join(T.POS_ORDER))
    ok = not overlap and not over and not opp
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
