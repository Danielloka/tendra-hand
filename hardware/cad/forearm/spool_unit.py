"""One servo with its whole tensioner spool on it, every part as its own file (owner 2026-12-15).

All parts are in the servo frame (origin on the shaft axis in the case top face, +Z out of the shaft), so they
sit where they go when opened together: out/spool_unit/<part>.step and .stl, plus spool_unit.step (all of them as
one assembly). Print: hub, tensioner. Buy: servo, horn (comes with it), horn screw (comes with it), 4 pins (M2 x 6
set screws), lock screw (M2 x 8 self-tapping), tip bearing (MR128ZZ, sits in the side cover).

    uv run python hardware/cad/forearm/spool_unit.py
"""

from __future__ import annotations

from pathlib import Path

import cadquery as cq
import parts as S

OUT = Path(__file__).resolve().parent / "out" / "spool_unit"

# file name -> (what it is, print or buy)
INFO = {
    "1_servo_hls3606m": ("Feetech HLS3606M servo", "buy"),
    "2_horn": ("aluminium horn (comes with the servo)", "buy"),
    "3_horn_screw": ("Feetech's own M2.3 x 5 horn screw (comes with the servo)", "buy"),
    "4_pin_1": ("drive pin: M2 x 6 set screw in a horn hole", "buy"),
    "4_pin_2": ("drive pin: M2 x 6 set screw in a horn hole", "buy"),
    "4_pin_3": ("drive pin: M2 x 6 set screw in a horn hole", "buy"),
    "4_pin_4": ("drive pin: M2 x 6 set screw in a horn hole", "buy"),
    "5_hub": ("hub: flexor groove + ratchet cup + post", "print"),
    "6_tensioner": ("tensioner: pawls + extensor groove + hat with 4 key slots", "print"),
    "7_lock_screw": ("M2 x 8 self-tapping through the hat into the post", "buy"),
    "8_tip_bearing": ("MR128ZZ on the hat (pressed into the side cover)", "buy"),
}


def parts() -> dict[str, cq.Shape]:
    screws = sorted(S.centre_screw().solids().vals(), key=lambda s: s.BoundingBox().zmin)
    pins = S.pins().solids().vals()
    assert len(screws) == 2 and len(pins) == 4
    out = {
        "1_servo_hls3606m": S.hls3606m().val(),
        "2_horn": S.horn().val(),
        "3_horn_screw": screws[0],
        **{f"4_pin_{i + 1}": p for i, p in enumerate(pins)},
        "5_hub": S.hub().val(),
        "6_tensioner": S.tensioner().val(),
        "7_lock_screw": screws[1],
        "8_tip_bearing": S.tip_bearing().val(),
    }
    assert set(out) == set(INFO)
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    ps = parts()
    asm = cq.Assembly(name="spool_unit")
    for name, shape in ps.items():
        assert shape.isValid(), name
        cq.exporters.export(cq.Workplane().add(shape), str(OUT / f"{name}.step"))
        cq.exporters.export(
            cq.Workplane().add(shape),
            str(OUT / f"{name}.stl"),
            tolerance=0.02,
            angularTolerance=0.1,
        )
        asm.add(shape, name=name)
        b = shape.BoundingBox()
        print(f"{name:18s} {INFO[name][1]:5s} z {b.zmin:5.1f}..{b.zmax:5.1f}  {INFO[name][0]}")
    asm.save(str(OUT / "spool_unit.step"))
    print("->", OUT)


if __name__ == "__main__":
    main()
