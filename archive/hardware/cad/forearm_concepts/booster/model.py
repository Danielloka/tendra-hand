"""Force budget of one index finger for every booster option (numbers first, CAD later).

Run: uv run --no-project --python 3.12 --with numpy --with scipy python model.py   -> out/compare.json

Units here: N, mm, N mm. Every assumption is tagged [S] sourced, [C] computed, [G] guess.
The finger is solved as a whole: tip force F needs tau = F * lever at the MCP *and* at the PIP (+ coupled DIP) at the
same time, so boosting one joint alone moves the bottleneck to the other. Structure matrix S (servo x joint, mm):
strand travel = S q, joint torque = S^T T. Every row is one closed one-spool loop, so its length stays constant.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

OUT = Path(__file__).parent / "out"

# --- servo and spool (hardware/cad/forearm/params.py; datasheet values) ---
STALL, CAP, RATED = 588.4, 0.75 * 588.4, 147.1  # N mm
W0 = 111 * 2 * math.pi / 60  # rad/s no load
R_SPOOL = 5.0
T_CAP, T_CONT = CAP / R_SPOOL, RATED / R_SPOOL  # 88.3 / 29.4 N
OHM, KT = 2.8, 441.0  # ohm, N mm/A
ETA = 0.70  # spool -> joint, today's path (brief). Same value for every option, so the comparison is fair
R_MCP, R_PIP, R_ABD = 7.0, 6.0, 6.0  # joint drums today
A_ABD = 4.0  # [G] sideways offset of a strand from the abduction axis (a finger is ~15 wide)

# --- finger levers, mm (report 02 / tendon-mechanics.md). PIP includes the DIP bar: L_dip_side + 0.75 * L_dip ---
POSE = {"straight": (40 + 22.4 + 12, 22.4 + 12 + 0.75 * 12), "pinch 45/45/10": (57.0, 43.1)}
THUMB = {"cmc": 60.0, "mcp": 40.0, "ip": 15.0}  # [G] levers from report 02

# --- one-way capstan (measured friction: 0.46 mm Spectra, Gemmell, Yale EMBC 2016) ---
MU = {"polished / steel (low)": 0.08, "blasted aluminium (low)": 0.15, "blasted aluminium (high)": 0.175}
V_ANGLE = 50.0  # included angle of the V groove, deg
WRAP = 218.9  # deg on the sheave, from the unit's geometry (unit.py asserts it)


def gain(mu: float, wrap_deg: float, v: float | None = V_ANGLE) -> float:
    m = mu if v is None else mu / math.sin(math.radians(v / 2))
    return math.exp(m * math.radians(wrap_deg))


def tip(S: np.ndarray, T: float, lev, mult=None) -> float:
    """Largest tip force with every |strand pull at the joint| <= T, no net sideways torque. S columns: abd, mcp, pip."""
    n = len(S)
    mult = np.ones(n) if mult is None else np.asarray(mult)
    # x = [T1..Tn, F]; S^T T = [0, F Lm, F Lp]
    A = np.hstack([S.T, np.array([[0.0], [-lev[0]], [-lev[1]]])])
    r = linprog([0] * n + [-1], A_eq=A, b_eq=[0, 0, 0], bounds=[(-T * m, T * m) for m in mult] + [(0, None)])
    return float(r.x[-1])


def speeds(S: np.ndarray) -> dict:
    """No-load joint speed (deg/s) at the servo's no-load speed: MCP alone, PIP alone, both together (fist)."""
    v = math.degrees(W0) * R_SPOOL
    return {k: round(v / np.abs(S @ np.array(q)).max()) for k, q in
            {"mcp": (0, 1, 0), "pip": (0, 0, 1), "fist": (0, 1, 1)}.items()}


a, m, p, b = A_ABD, R_MCP, R_PIP, R_ABD
TODAY = np.array([[b, 0, 0], [0, m, 0], [0, 0, p]], float)
K = 1.8  # 2:1 pulley at the joint: 2 minus friction of the pulley and the wraps [C, mu 0.1, ~30 deg mean wrap]
OPTS = {
    "0 today": dict(S=TODAY),
    "a1 2:1 pulley at MCP only": dict(S=np.array([[b, 0, 0], [0, 2 * m, 0], [0, 0, p]]), loss=(1, K / 2, 1)),
    "a2 2:1 pulley at MCP and PIP": dict(S=np.array([[b, 0, 0], [0, 2 * m, 0], [0, 0, 2 * p]]), loss=(1, K / 2, K / 2)),
    "d1 abd servo geared onto MCP (abd lost)": dict(S=np.array([[0, m, 0], [0, m, 0], [0, 0, p]], float)),
    "d2 twin drive MCP (flex = sum, abd = difference)": dict(S=np.array([[a, m, 0], [-a, m, 0], [0, 0, p]])),
    "f1 shared finger: twin pair runs on to the PIP": dict(S=np.array([[a, m, p], [-a, m, p], [0, m, 0]])),
    "f2 f1 + 2:1 at the PIP": dict(S=np.array([[a, m, 2 * p], [-a, m, 2 * p], [0, m, 0]]), loss=(0.95, 0.95, 1)),
}


def loop_error(a=A_ABD, g=3.0, h=5.0, k_loop=2 * 25.0) -> dict:
    """Does the crossed loop keep its length when the finger moves sideways? Flexor at +a, extensor at -a: fixed eyelet g
    before the abduction axis, tangent point h after it. Error = change of the loop's length; dT = pretension change."""
    out = {}
    for deg in (5, 10, 15, 20):
        p = math.radians(deg)
        L = lambda s, p: math.hypot(h * math.cos(p) - s * a * math.sin(p) + g, h * math.sin(p) + s * a * math.cos(p) - s * a)  # noqa: E731
        e = L(1, p) + L(-1, p) - 2 * (g + h)
        out[deg] = dict(loop_mm=round(e, 3), pretension_N=round(e / 2 * k_loop / 2, 1), arm_mm=round((L(-1, p) - L(1, p)) / 2 / p, 2))
    return out


def main() -> dict:
    wrap = WRAP
    res = {"capstan": {k: {"flat": round(gain(v, wrap, None), 2), f"V{V_ANGLE:.0f}": round(gain(v, wrap), 2)}
                       for k, v in MU.items()}}
    G = gain(0.15, wrap)
    rows = {}
    for k, o in OPTS.items():
        S, loss = o["S"], o.get("loss")
        d = {"rank": int(np.linalg.matrix_rank(S))}
        for pn, lev in POSE.items():
            d[f"peak {pn}"] = round(tip(S, T_CAP * ETA, lev, loss), 1)
            # 1 minute = servo at its rated torque. After closing, the path friction reverses and helps: 1/eta.
            d[f"1min {pn}"] = round(tip(S, T_CONT * ETA, lev, loss), 1)
            d[f"1min+friction {pn}"] = round(min(d[f"peak {pn}"], tip(S, T_CONT / ETA, lev, loss)), 1)
            for g, nm in ((G, "capstan"), (gain(0.08, wrap), "capstan low mu")):
                d[f"1min {nm} {pn}"] = round(min(d[f"peak {pn}"], tip(S, T_CONT * g * ETA, lev, loss)), 1)
        d["speed"] = speeds(S)
        t = np.abs(S @ np.radians([0, 90, 95]))
        d["spool_travel_deg"] = round(float(np.degrees(t.max() / R_SPOOL)))
        d["abd_torque_Nmm"] = round(float(np.abs(S[:, 0]).sum() * T_CAP * ETA))
        rows[k] = d
    res["finger"] = rows

    # thumb: today every flexor acts on its own joint only; shared: ip strand also flexes mcp + cmc, mcp strand also cmc
    t = T_CAP * ETA * 6.0
    res["thumb_peak_N"] = {
        "today": round(min(t / v for v in THUMB.values()), 1),
        "shared": round(min(3 * t / THUMB["cmc"], 2 * t / THUMB["mcp"], t / THUMB["ip"]), 1)}

    # b: squeeze bar. Strand tension T0 -> T1 with the spool locked; path length and EA span the two repo estimates
    sq = {}
    for ea in (5500.0, 14000.0):
        L, T0, T1, span = 450.0, 88.0, 150.0, 100.0
        take = (T1 - T0) / ea * L  # mm
        ob = (T1 - T0) * ETA * 7 / 74.4 / 1.0 * 7 / 74.4  # mm of strand a 1 N/mm object swallows
        need = take + ob
        h = math.sqrt((span / 2 + need / 2) ** 2 - (span / 2) ** 2)
        F = 2 * T1 * h / math.hypot(span / 2, h)
        E = (T0 + T1) / 2 * need / 1000
        sq[f"EA {ea:.0f}"] = dict(take_up_mm=round(need, 2), bar_travel_mm=round(h, 1), bar_force_N=round(F),
                                 energy_J=round(E, 2), s_per_strand_at_1W=round(E, 2), lock_torque_Nmm=round(T1 * R_SPOOL))
    res["squeeze_bar_88_to_150N"] = sq

    res["abduction_loop_error"] = loop_error()

    # c: other locks, on the spool
    res["locks"] = {
        "one-way + constant drag brake, strand N": round(T_CAP - T_CONT, 1),
        "  its extension torque share of stall": round((T_CAP - T_CONT) * R_SPOOL / STALL, 2),
        "ratchet 60 teeth step, mm strand": round(2 * math.pi * R_SPOOL / 60, 2),
        "  force lost per half step at 25 N/mm": round(math.pi * R_SPOOL / 60 * 25, 1)}
    res["heat_W_per_servo"] = {"hold at cap": round((CAP / KT) ** 2 * OHM, 2), "at rated": round((RATED / KT) ** 2 * OHM, 2),
                               f"behind capstan G={G:.1f}": round((CAP / G / KT) ** 2 * OHM, 2)}
    OUT.mkdir(exist_ok=True)
    (OUT / "compare.json").write_text(json.dumps(res, indent=1))
    return res


if __name__ == "__main__":
    print(json.dumps(main(), indent=1))
