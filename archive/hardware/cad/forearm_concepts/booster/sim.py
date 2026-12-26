"""Time-domain model of one finger pressing on an object: servo torque-speed line, gear friction, 12-bit encoder,
line stretch, one-way capstan, path friction, contact. SI units. Run with numpy + matplotlib -> out/sim.json, sim.png

One equivalent degree of freedom: the straight finger turns about its MCP (tip lever 74.4 mm). `n` servos pull on the
same r 7 mm drum (n = 1 today, n = 3 shared finger); the PIP balance is in model.py (17 N in both joints).
Strand of one servo:  spool --k1-- capstan --k2-- path friction --k3-- joint drum.
Friction elements hold the strand's position and move it only when the two sides differ by more than their ratio.
[G] = guess, needs the bench: gear friction, rotor inertia, EA, clutch lash.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from model import CAP, ETA, RATED, STALL, W0, WRAP, gain

OUT = Path(__file__).parent / "out"
RS, RJ, LTIP = 0.005, 0.007, 0.0744
TS, TCAP, TRATED = STALL / 1000, CAP / 1000, RATED / 1000
JM = 8e-4  # rotor inertia at the output [G]
TFG = 0.04  # gear Coulomb friction at the output, N m, ~7 % of stall [G]
EA = 10000.0  # N, 80 lb braid; the repo's estimates are 5500 and 14000 [G]
K1, K2, K3 = EA / 0.06, EA / 0.20, EA / 0.20  # the capstan sits 60 mm from the spool
KE = EA / 0.45  # extensor strand
T0 = 8.0  # pretension
LASH = 0.15e-3  # strand run-back before the clutch grips: ~1.5 deg at r 6 [G]
JF = 5.5e-5  # finger inertia about the MCP
TICK = 2 * math.pi / 4096
DT = 4e-5


def run(n: int, G: float, kc: float, cmd, t_end: float, gap=0.35, eta=ETA):
    """cmd(t, F) -> dict(F=target N or None, relax=bool, ticks=int offset or None). Returns traces."""
    th = w = q = v = 0.0
    y = z = 0.0  # strand position at the capstan and at the path friction (closing +)
    ymax = 0.0  # furthest rolled position: the clutch grips LASH behind it
    ref, integ, tr, t, nxt = 0.0, 0.0, [], 0.0, 0.0
    F = 0.0
    contact_ref = None
    ks = 1 / (1 / K1 + 1 / K2 + 1 / K3)  # one strand
    kf = eta * n * ks * RJ / LTIP  # tip force per metre of strand
    KTH = kf * RS / (1 + kf * RJ / (kc * LTIP))  # tip force per rad of spool, for the controller
    while t < t_end:
        # --- strand forces, one servo ---
        x_s, x_j = RS * th, RJ * q
        for _ in range(2):
            T1 = max(0.0, T0 + K1 * (x_s - y))
            T2 = max(0.0, T0 + K2 * (y - z))
            if T1 > T2:  # closing: the sheave rolls
                y += (T1 - T2) / (K1 + K2)
                ymax = max(ymax, y)
            elif y > ymax - LASH:  # running back until the clutch grips
                y = max(ymax - LASH, y + (T1 - T2) / (K1 + K2))
            elif T2 > G * T1:  # slips on the locked sheave (opening)
                y -= (T2 - G * T1) / (K2 + G * K1)
                ymax = y + LASH
            T2 = max(0.0, T0 + K2 * (y - z))
            T3 = max(0.0, T0 + K3 * (z - x_j))
            if eta * T2 > T3:
                z += (eta * T2 - T3) / (eta * K2 + K3)
            elif eta * T3 > T2:
                z -= (eta * T3 - T2) / (K2 + eta * K3)
        T1 = max(0.0, T0 + K1 * (x_s - y))
        T3 = max(0.0, T0 + K3 * (z - x_j))
        Te = max(0.0, T0 - KE * (x_s - x_j))
        # --- contact ---
        d = LTIP * (q - gap)
        F = max(0.0, kc * d + 0.02 * math.sqrt(kc) * LTIP * v) if d > 0 else 0.0
        # --- 1 kHz controller: approach at a speed limit, then integrate the force error into the spool angle ---
        if t >= nxt:
            nxt += 1e-3
            c = cmd(t, F)
            if c.get("open"):
                ref = max(-0.02, ref - 8.0e-3)
                contact_ref = None
            elif c.get("ticks") is not None:
                if contact_ref is None:
                    contact_ref = ref
                ref = contact_ref + c["ticks"] * TICK
            elif c.get("F") is not None and not c.get("relax"):
                if F < 0.2:
                    ref += (9.0 if d < -0.010 else 2.0) * 1e-3  # rad/s of spool: fast, then slow near the object
                else:
                    ref += max(-0.012, min(0.012, 20.0 * (c["F"] - F) / KTH * 1e-3))
                ref = min(ref, round(th / TICK) * TICK + 0.5)
            lim = TRATED if c.get("relax") else TCAP
            meas = round(th / TICK) * TICK
        u = max(-1.0, min(1.0, (30.0 * (ref - meas) - 0.35 * w)))
        tau = max(-lim, min(lim, TS * u - TS * w / W0))
        load = RS * (T1 - Te)
        net = tau - load
        if abs(w) < 0.02 and abs(net) < TFG:
            w = 0.0
        else:
            net -= TFG * (1 if w > 0 or (w == 0 and net > 0) else -1)
            wn = w + net / JM * DT
            w = 0.0 if wn * w < 0 else wn
        th += w * DT
        v += (n * RJ * (T3 - Te) - F * LTIP - 2e-3 * v) / JF * DT
        q += v * DT
        if len(tr) * 1e-3 <= t:
            tr.append((t, F, math.degrees(q), T1, T3, tau, math.degrees(th)))
        t += DT
    return list(map(list, zip(*tr)))


def grip(Fgoal, hold=0.9, rel=1.7):
    def cmd(t, F):
        if t > rel:
            return {"open": True}
        return {"F": Fgoal, "relax": t > hold}

    return cmd


def stats(tr, Fgoal, hold=0.9, rel=1.7):
    t, F, q, T1, T3, tau, th = tr
    i = lambda s: min(range(len(t)), key=lambda k: abs(t[k] - s))  # noqa: E731
    tc = next(k for k in range(len(F)) if F[k] > 0.2)
    pre = [f for f, s in zip(F, t) if s < hold]
    t90 = next((t[k] for k in range(len(F)) if F[k] > 0.9 * Fgoal), None)
    opened = next((t[k] - rel for k in range(i(rel), len(F)) if F[k] < 0.05), None)
    return dict(contact_s=round(t[tc], 3), peak_N=round(max(pre), 2), overshoot_pct=round(100 * (max(pre) / Fgoal - 1), 1),
                t90_after_contact_s=None if t90 is None else round(t90 - t[tc], 3), F_before_relax=round(F[i(hold)], 2),
                F_held=round(F[i(rel - 0.02)], 2), servo_Nm_held=round(tau[i(rel - 0.02)], 3),
                strand_at_spool_N=round(T1[i(rel - 0.02)], 1), strand_at_joint_N=round(T3[i(rel - 0.02)], 1),
                release_s=None if opened is None else round(opened, 3))


def staircase(n, G, kc, F0=6.0, eta=ETA):
    """After settling at F0: +1 encoder tick every 40 ms x 40, then back down. Force per tick up, dead band down."""
    ts, dt = 0.9, 0.04

    def cmd(t, F):
        if t < ts:
            return {"F": F0}
        k = int((t - ts) / dt)
        return {"ticks": k if k <= 40 else 80 - k}

    tr = run(n, G, kc, cmd, ts + dt * 180, eta=eta)
    t, F = tr[0], tr[1]
    at = lambda k: F[min(range(len(t)), key=lambda i: abs(t[i] - (ts + dt * (k + 0.95))))]  # noqa: E731
    up = [at(k) - at(k - 1) for k in range(31, 41)]
    top = at(40)
    dead = next((k - 40 for k in range(41, 178) if at(k) < top - 0.1), None)
    return dict(mean_step_up_N=round(sum(up) / len(up), 3), max_step_up_N=round(max(up), 3),
                dead_band_down_ticks=dead, dead_band_down_spool_deg=None if dead is None else round(dead * 360 / 4096, 1)), tr


def small_steps(n, G, kc, step=0.1, F0=6.0, eta=ETA):
    """Closed loop on the fingertip force sensor: 5 steps up, 10 down, 5 up, 150 ms each."""
    ts, dt = 0.9, 0.15

    def lev(t):
        k = int((t - ts) / dt) + 1 if t > ts else 0
        return F0 + step * (k if k <= 5 else (10 - k if k <= 15 else min(k - 20, 0)))

    tr = run(n, G, kc, lambda t, F: {"F": lev(t)}, ts + dt * 21, eta=eta)
    err = [abs(tr[1][int((ts + dt * (k + 0.97)) * 1000)] - lev(ts + dt * (k + 0.97))) for k in range(20)]
    return dict(step_N=step, worst_error_at_step_end_N=round(max(err), 3), mean_error_N=round(sum(err) / len(err), 3)), tr, lev


if __name__ == "__main__":
    G = gain(0.15, WRAP)
    res, traces = {"G": round(G, 2)}, {}
    for name, kc in (("hard", 10000.0), ("soft", 1000.0)):  # N/m; hard = rigid object behind a silicone pad
        for cfg, n, g, goal in (("today", 1, 1.0, 5.5), ("shared, no capstan", 3, 1.0, 16.0), ("shared + capstan", 3, G, 16.0),
                                ("shared + capstan, G 2.0", 3, 2.0, 16.0)):  # fmt: skip
            tr = run(n, g, kc, grip(goal), 2.2)
            res[f"{name} | {cfg}"] = stats(tr, goal)
            traces[name, cfg] = tr
    # the straight, bearing-guided forearm path of report 03 (88 % arrives): more force, but less free holding
    for cfg, g in (("shared, no capstan", 1.0), ("shared + capstan", G), ("shared + capstan, G 2.0", 2.0)):
        tr = run(3, g, 10000.0, grip(20.0), 2.2, eta=0.88)
        res[f"hard, path 0.88 | {cfg}"] = stats(tr, 20.0)
        traces["low", cfg] = tr
    for cfg, n, g in (("today", 1, 1.0), ("shared + capstan", 3, G)):
        res[f"ticks | {cfg}"], _ = staircase(n, g, 10000.0)
        res[f"0.1 N steps | {cfg}"], traces["steps", cfg], lev = small_steps(n, g, 10000.0)
    (OUT / "sim.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))

    col = {"today": "#8a8f98", "shared, no capstan": "#d98324", "shared + capstan": "#0066cc", "shared + capstan, G 2.0": "#7fb2e5"}
    fig, ax = plt.subplots(2, 3, figsize=(13, 6.6))
    for j, name in enumerate(("hard", "soft")):
        for cfg in col:
            tr = traces[name, cfg]
            ax[0, j].plot(tr[0], tr[1], color=col[cfg], label=cfg, lw=1.8)
            ax[1, j].plot(tr[0], [abs(x) for x in tr[5]], color=col[cfg], lw=1.4)
        ax[0, j].set_title(f"Tip force, {name} object ({'10' if name == 'hard' else '1'} N/mm)", loc="left", fontsize=10)
        ax[1, j].set_title("Torque of each servo (N m)", loc="left", fontsize=10)
        ax[1, j].axhline(TRATED, color="k", lw=0.8, ls=":")
        ax[1, j].text(0.02, TRATED + 0.01, "rated 0.147", fontsize=8)
        for a in ax[:, j]:
            a.axvspan(0.9, 1.7, color="#f1f3f6", zorder=0)
        ax[0, j].text(0.92, 18.2, "servo relaxed to rated torque", fontsize=8)
        ax[0, j].set_ylim(0, 19.5), ax[0, j].set_ylabel("N"), ax[1, j].set_xlabel("s")
    ax[0, 0].legend(fontsize=8, frameon=False, loc="center left", bbox_to_anchor=(0.0, 0.62))
    for cfg in ("shared, no capstan", "shared + capstan", "shared + capstan, G 2.0"):
        tr = traces["low", cfg]
        ax[0, 2].plot(tr[0], tr[1], color=col[cfg], lw=1.8)
    ax[0, 2].axvspan(0.9, 1.7, color="#f1f3f6", zorder=0)
    ax[0, 2].set_ylim(0, 23)
    ax[0, 2].set_title("Tip force, hard object, low-friction path (0.88)", loc="left", fontsize=10)
    for cfg in ("today", "shared + capstan"):
        s = traces["steps", cfg]
        ax[1, 2].plot(s[0], s[1], color=col[cfg])
    ax[1, 2].plot(s[0], [lev(x) for x in s[0]], color="k", lw=0.7)
    ax[1, 2].set_ylim(5.2, 6.8)
    ax[1, 2].set_title("0.1 N steps with the tip sensor (black = command)", loc="left", fontsize=10)
    ax[1, 2].set_xlabel("s")
    ax[1, 2].set_xlim(0.8, 4.0)
    for a in ax.flat:
        a.spines[["top", "right"]].set_visible(False)
        a.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(OUT / "sim.png", dpi=110)
