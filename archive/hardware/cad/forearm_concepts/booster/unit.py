"""One-way capstan unit ("grip keeper") for one bare flexor strand. CadQuery, mm.

Local frame: strand plane = XY, axes along Z, sheave axis at the origin, groove plane z = 0. The finger is at +X, the
spool at -X. The strand comes from the finger along y = +R, runs round the sheave (one-way, V groove, 217 deg), then
round a plain ball-bearing idler, and leaves toward the spool along y = R - OFFSET. Closing: both roll. Holding: the
clutch blocks the sheave and the groove friction carries all but 1/G of the pull. Opening: the servo slackens its
side and the strand slips.

SIZES: "bench" = HF0612 clutch (torque margin > 2.5, for the rig), "compact" = HF0406 (for the forearm; no margin).
"""

from __future__ import annotations

import math

import cadquery as cq

LINE = 0.4
SIZES = {
    # clutch d D B torque Nm [S Schaeffler]; side bearings d D B; R = pitch radius; idler d D B pitch radius
    "bench": dict(clutch=("HF0612", 6.0, 10.0, 12.0, 1.76), side=("MR106ZZ", 3.0), R=7.0, RF=8.6,
                  idler=("U623ZZ", 3.0, 12.0, 4.0, 5.2), body_wall=6.6, lid=3.0, rim=2.2, mount=6.0, screw=3.0),
    "compact": dict(clutch=("HF0406", 4.0, 8.0, 6.0, 0.34), side=("MR84ZZ", 3.0), R=5.4, RF=6.8,
                    idler=("U623ZZ", 3.0, 12.0, 4.0, 5.2), body_wall=3.2, lid=1.8, rim=1.6, mount=1.6, screw=2.0),
}  # fmt: skip
V_INCL = 50.0
GAP = 0.25  # flange <-> pocket wall: less than the strand, so a slack strand cannot leave the groove
RUN = 0.3  # axial play


def cyl(r, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(r).extrude(z1 - z0)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


class Unit:
    def __init__(self, size: str = "bench"):
        s = SIZES[size]
        self.size, self.s = size, s
        _, self.d, self.D, self.Bc, self.Mmax = s["clutch"]
        self.W = self.Bc + 2 * s["side"][1]  # sheave width = clutch + two side bearings in one through bore
        self.R, self.RF = s["R"], s["RF"]
        _, self.di, self.Di, self.Bi, self.Ri = s["idler"]
        self.CD = self.RF + self.Di / 2 + 0.5
        # the outgoing strand passes under the sheave flange with 0.3 of air
        self.yi = -(self.RF + 0.3 + LINE / 2 - self.Ri)
        self.xi = math.sqrt(self.CD**2 - self.yi**2)
        self.OFFSET = self.R - self.yi + self.Ri
        self.y_out = self.R - self.OFFSET
        phi = math.atan2(-self.yi, self.xi)
        self.wrap = 180 + math.degrees(-phi + math.asin((self.R + self.Ri) / self.CD))
        z = self.W / 2 + RUN
        self.z_pocket = (-z, z)
        self.zb, self.zt = -z - s["body_wall"], z + s["lid"]
        r = s["rim"]
        self.x0, self.x1 = -(self.RF + GAP + r), self.xi + self.Di / 2 + GAP + r
        self.y0, self.y1 = self.yi - self.Di / 2 - GAP - r, self.RF + GAP + s["mount"]
        k = s["screw"] / 2 + 1.15
        self.lid_xy = [(self.x0 + k, self.y1 - k), (self.x1 - k, self.y1 - k), (self.x1 - k, self.y0 + k)]  # no 4th: the strand channel is there

    # --- strand path (centre line) for drawing and clash checks ---
    def path(self, x_f=40.0, x_s=-30.0):
        n, w = 40, math.radians(self.wrap)
        pts = [(x_f, self.R)]
        pts += [(self.R * math.cos(math.pi / 2 + w * i / n), self.R * math.sin(math.pi / 2 + w * i / n)) for i in range(n + 1)]
        # idler: the strand arrives at the mirrored angle and leaves at the bottom (-90 deg), turning the other way
        a0 = -math.pi / 2 + w
        pts += [(self.xi + self.Ri * math.cos(a0 - w * i / n), self.yi + self.Ri * math.sin(a0 - w * i / n)) for i in range(n + 1)]
        return pts + [(x_s, self.y_out)]

    def strand(self, x_f=40.0, x_s=-30.0):
        pts = self.path(x_f, x_s)
        w = cq.Workplane("XY").polyline(pts).wire().val()
        return cq.Workplane("YZ", origin=(x_f, self.R, 0)).circle(LINE / 2).sweep(cq.Workplane(obj=w), transition="round")

    # --- parts ---
    def sheave(self):
        h = self.W / 2
        rs = self.D / 2 + 1.5  # sleeve over the clutch
        fl = 2.2  # half width of the grooved rim
        t = math.tan(math.radians(V_INCL / 2))
        # V flanks touch a LINE-thick strand whose centre is at R; the bottom is cut flat 0.1 half width
        rb = self.R - LINE / 2 / math.sin(math.radians(V_INCL / 2)) + 0.1 / t
        half_top = 0.1 + (self.RF - rb) * t
        self.groove_floor, self.groove_half = rb, half_top
        prof = [(self.D / 2, -h), (rs, -h), (rs, -fl - (self.RF - rs)), (self.RF, -fl), (self.RF, -half_top), (rb, -0.1), (rb, 0.1),
                (self.RF, half_top), (self.RF, fl), (rs, fl + (self.RF - rs)), (rs, h), (self.D / 2, h)]  # fmt: skip
        return cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0))

    def sheave_half(self):
        """For printing: cut at the groove plane, groove side up, glued on the clutch. Two per unit."""
        return self.sheave().intersect(box(-20, 20, -20, 20, -30, 0))

    def _cavity(self, z1):
        z0 = self.z_pocket[0]
        c = cyl(self.RF + GAP, z0, z1).union(cyl(self.Di / 2 + GAP, z0, z1, self.xi, self.yi))
        # strand channels, open toward the lid so the strand is laid in, never threaded
        c = c.union(box(0, self.x1 + 1, self.R - 0.9, self.R + 0.9, -1.2, z1))
        c = c.union(box(self.x0 - 1, self.xi, self.y_out - 0.9, self.y_out + 0.9, -1.2, z1))
        # the crossing from sheave to idler (the two pockets only just touch)
        a = math.pi / 2 + math.radians(self.wrap)
        ps = (self.R * math.cos(a), self.R * math.sin(a))
        L = math.sqrt(self.CD**2 - (self.R + self.Ri) ** 2)
        x = box(0, L, -1.6, 1.6, z0, z1).rotate((0, 0, 0), (0, 0, 1), self.wrap - 180).translate((*ps, 0))
        return c.union(x)

    def body(self):
        s, top = self.s, self.z_pocket[1]
        b = box(self.x0, self.x1, self.y0, self.y1, self.zb, top).edges("|Z").fillet(1.5)
        b = b.cut(self._cavity(top + 1))
        # stand for the idler: carries its pin right beside the bearing
        zi = self.Bi / 2 + 0.15
        b = b.union(cyl(2.6, self.z_pocket[0] - 0.01, -zi, self.xi, self.yi))
        b = b.cut(cyl(self.di / 2 + 0.05, -zi - 9.0 if self.size == "bench" else self.zb - 1, 5, self.xi, self.yi))
        # shaft: split clamp in the floor. Screw tight = the shaft stands still; a turn loose = the lock is off
        b = b.cut(cyl(self.d / 2 + 0.05, self.zb - 1, self.z_pocket[0] + 1))
        zc = (self.zb + self.z_pocket[0]) / 2
        b = b.cut(box(self.x0 - 1, 0, -0.5, 0.5, self.zb - 1, self.z_pocket[0] + 0.01))
        b = b.cut(box(self.x0 - 1, 0, -0.5, 0.5, self.zb - 1, -1.6))  # the lips are free of the wall below the groove
        cs = 3.0 if self.size == "bench" else 2.0
        xs = -(self.d / 2 + cs / 2 + 1.0)
        rod = cq.Workplane("XZ", origin=(xs, 0, zc))
        b = b.cut(rod.circle(cs / 2 + 0.15).extrude(40))  # clearance half: screw comes from the -y side
        b = b.cut(rod.circle(cs / 2 - 0.25).extrude(-9.0))  # threads into the +y half
        b = b.cut(cq.Workplane("XZ", origin=(xs, -6.5, zc)).circle(cs * 0.95).extrude(40))  # head seat
        for x, y in self.lid_xy:
            b = b.cut(cyl(s["screw"] / 2 - 0.25, top - 9.0, top + 1, x, y))
        if self.size == "bench":  # two mounting holes in the +y face
            for x in (self.x0 + 7.0, self.x1 - 9.0):
                b = b.cut(cq.Workplane("XZ", origin=(x, self.y1 + 1, self.zb + 5.0)).circle(1.25).extrude(6.0))
        return b

    def lid(self):
        z0 = self.z_pocket[1]
        p = box(self.x0, self.x1, self.y0, self.y1, z0, self.zt).edges("|Z").fillet(1.5)
        zi = self.Bi / 2 + 0.15
        p = p.union(cyl(2.6, zi, z0 + 0.01, self.xi, self.yi))
        p = p.cut(cyl(self.di / 2 + 0.05, zi - 1, z0 + 0.6, self.xi, self.yi))
        p = p.cut(cyl(self.d / 2 + 0.05, z0 - 1, self.zt + 1))
        # tongues close the strand channels down to 0.9 above the strand
        for x0, x1, y in ((self.xi + 1.0, self.x1, self.R), (self.x0, -1.0, self.y_out)):
            t = box(x0, x1, y - 0.7, y + 0.7, 1.0, z0 + 0.01)
            t = t.cut(cyl(self.RF + GAP, -20, z0)).cut(cyl(self.Di / 2 + GAP + 0.1, -20, z0, self.xi, self.yi))
            big = max(t.solids().vals(), key=lambda q: q.Volume())
            p = p.union(cq.Workplane(obj=big))
        for x, y in self.lid_xy:
            p = p.cut(cyl(self.s["screw"] / 2 + 0.2, z0 - 1, self.zt + 1, x, y))
        return p

    def bought(self):
        w = self.W / 2
        ring = lambda r0, r1, z0, z1, x=0.0, y=0.0: cyl(r1, z0, z1, x, y).cut(cyl(r0, z0 - 1, z1 + 1, x, y))  # noqa: E731
        idl = ring(self.di / 2, self.Di / 2, -self.Bi / 2, self.Bi / 2, self.xi, self.yi)
        g = cq.Workplane("XZ").center(self.Ri + 0.0, 0).circle(LINE / 2 + 0.15).revolve(360, (-self.Ri, 0, 0), (-self.Ri, 1, 0))
        prof = [(self.Ri - LINE / 2, -0.25), (self.Di / 2 + 1, -1.0), (self.Di / 2 + 1, 1.0), (self.Ri - LINE / 2, 0.25)]
        g = cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0)).translate((self.xi, self.yi, 0))
        zi = -self.Bi / 2 - 9.0 if self.size == "bench" else self.zb + 0.3
        return {
            "shaft": cyl(self.d / 2, self.zb, self.zt),
            "clutch": ring(self.d / 2, self.D / 2, -self.Bc / 2, self.Bc / 2),
            "bearing_a": ring(self.d / 2, self.D / 2, -w, -self.Bc / 2),
            "bearing_b": ring(self.d / 2, self.D / 2, self.Bc / 2, w),
            "idler": idl.cut(g),
            "idler_pin": cyl(self.di / 2, zi, self.z_pocket[1] + 0.5, self.xi, self.yi),
        }

    def parts(self):
        return {"body": self.body(), "lid": self.lid(), "sheave": self.sheave(), **self.bought()}

    def loads(self, T=88.3, G=3.8) -> dict:
        """Loads and stresses while closing at T (both sides T) and holding (T, T/G)."""
        res = 2 * T * math.sin(math.radians(self.wrap / 2))
        q = T / self.R / (2 * math.sin(math.radians(V_INCL / 2)))
        M = (T - T / G) * self.R
        ws = self.s["body_wall"]
        L = self.Bi + 0.3 + 2.0
        F_clamp = 600.0 if self.size == "bench" else 300.0
        return {
            "T_N": T, "wrap_deg": round(self.wrap, 1), "sheave_resultant_N": round(res), "per_side_bearing_N": round(res / 2),
            "idler_resultant_N (static 218, NSK 623)": round(res),
            "clutch_torque_Nmm": round(M), "clutch_margin": round(self.Mmax * 1000 / M, 2),
            "clamp_torque_Nmm (mu 0.2, screw preload %d N)" % F_clamp: round(2 * F_clamp * 0.2 * self.d / 2),
            "groove_flank_MPa (0.3 mm wide contact)": round(q / 0.3),
            "shaft_seat_MPa": round(res / 2 / (self.d * min(ws, self.s["lid"])), 1),
            "idler_pin_bending_MPa": round(res * L / 4 / (math.pi * self.di**3 / 32)),
            "idler_pin_seat_MPa": round(res / 2 / (self.di * 3.0), 1),
            "couple_on_mount_Nmm": round(T * self.OFFSET), "strand_offset_mm": round(self.OFFSET, 1),
            "envelope_mm": [round(self.x1 - self.x0, 1), round(self.y1 - self.y0, 1), round(self.zt - self.zb, 1)],
        }  # fmt: skip


def vol(w) -> float:
    return sum(s.Volume() for s in w.solids().vals()) if w is not None and w.solids().vals() else 0.0


def check(size: str) -> dict:
    u = Unit(size)
    P = u.parts()
    P["strand"] = u.strand()
    P["sheave_half"] = u.sheave_half()
    out = {"loads_cap": u.loads(), "loads_stall": u.loads(117.7), "parts": {}, "clash_mm3": {}}
    for k, w in P.items():
        out["parts"][k] = dict(valid=w.val().isValid(), solids=len(w.solids().vals()), cm3=round(vol(w) / 1000, 2))
    P.pop("sheave_half")
    names = list(P)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = vol(P[a].intersect(P[b]))
            if v > 1e-3:
                out["clash_mm3"][f"{a} x {b}"] = round(v, 3)
    return out


if __name__ == "__main__":
    import json
    from pathlib import Path

    out = Path(__file__).parent / "out"
    (out / "parts").mkdir(parents=True, exist_ok=True)
    rep = {}
    for size in SIZES:
        rep[size] = check(size)
        u = Unit(size)
        for n, w in {"body": u.body(), "lid": u.lid(), "sheave": u.sheave(), "sheave_half": u.sheave_half()}.items():
            cq.exporters.export(w, str(out / "parts" / f"{size}_{n}.step"))
        asm = cq.Assembly()
        for n, w in {**u.parts(), "strand": u.strand()}.items():
            asm.add(w, name=n)
        asm.export(str(out / f"unit_{size}.step"))
    (out / "unit_check.json").write_text(json.dumps(rep, indent=1))
    print(json.dumps(rep, indent=1))
