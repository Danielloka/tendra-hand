"""Tendon calculator: strand force, safety margin, stretch, pretension and slack for one joint.

    uv run python -m tendra.tendon                       # compare 0.15 mm vs 0.40 mm Dyneema
    uv run python -m tendra.tendon --joint index_pip --length 0.35 --pretension 4

Why this exists (research/log.md, 2026-12-09 hand-pull test): with thin line, the finger "drops"
when gravity changes side. In an antagonistic loop (one flexor + one extensor strand per joint,
both on one servo spool) that happens when one strand goes slack. This module puts numbers on it.

Model (one joint, servo held still):
  * strand force      F = tau_servo / r_spool
  * sheath friction   F_joint = F_spool * exp(-mu * wrap)  (capstan equation, PTFE sheath bends)
  * joint torque      tau_joint = F_joint * r_drum
  * line as a spring  k = EA / L, with EA ~ F_break / strain_at_break (a braid estimate, MEASURE IT)
  * loop with pretension T0: both strands carry T0 at rest. A joint torque tau moves tau / (2 r)
    from one strand to the other, so both stay taut while |tau| <= 2 T0 r (joint stiffness
    2 k r^2). Beyond that, one strand is slack: stiffness halves and the joint drops.
  * loop with slack s (no pretension): the joint moves s / r freely when the load changes side.
  * ratchet click: shortening the loop by d stretches both strands in series: dT0 = d * EA / (2 L).

Neglected: sheath compression, spool/print compliance, friction hysteresis, creep. All of them make
the real loop softer than this model, so read the stiffness numbers as an upper bound.

Units: SI (m, N, N m, rad). Line catalogue values marked "typical" are placeholders until we
measure our own line (hanging weights + ruler; see the log's "next" list).
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path

G = 9.80665
LB = 4.448222  # N per pound-force

# --------------------------------------------------------------------------------------------
# Catalogue
# --------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Line:
    """A tendon line. Break force is the rated (straight-pull) strength."""

    name: str
    diameter: float  # m
    break_force: float  # N, rated straight pull
    strain_at_break: float = 0.04  # typical UHMWPE braid (fibre ~3.5 %, braid a bit more); MEASURE
    knot_efficiency: float = 0.5  # knots in slippery UHMWPE braid keep ~40-70 % (conservative)

    @property
    def ea(self) -> float:
        """Axial stiffness EA (N per unit strain), linear estimate from break force and strain."""
        return self.break_force / self.strain_at_break

    @property
    def safe_force(self) -> float:
        """Force at which a knotted strand is expected to break (N)."""
        return self.break_force * self.knot_efficiency


LINES: dict[str, Line] = {
    # owner's current line: "15-20 lb" class, ~70-90 N; mid value
    "dyneema_0.15": Line("Dyneema 0.15 mm", 0.15e-3, 80.0),
    # planned line (hardware/cad/forearm/params.py: STRAND_D 0.40, "80 lb")
    "dyneema_0.40": Line("Dyneema 0.40 mm", 0.40e-3, 80 * LB),
}


@dataclass(frozen=True)
class Servo:
    name: str
    stall_torque: float  # N m
    rated_torque: float  # N m (continuous / life-test load)


# Feetech HLS3606M at 6 V (spec tables 5 and 6). Keep in sync with hardware/cad/forearm/params.py
# (a test checks it).
HLS3606M = Servo("Feetech HLS3606M", 6.0 * G / 100, 1.5 * G / 100)

SPOOL_R = 5.0e-3  # m, strand centre line on the HLS ratchet spool (forearm/params.py SPOOL_R; 6.5 until 2026-12-10)
RATCHET_STEP = math.radians(360 / 30 / 3) * SPOOL_R  # m of strand per click (30 teeth, 3 pawls)

_ROUTES = (
    Path(__file__).resolve().parents[2]
    / "hardware"
    / "robot_description"
    / "v1_export"
    / "tendon_routes.json"
)


def joint_drums() -> dict[str, float]:
    """Joint drum radii (m) of V1 from the tendon router's export."""
    data = json.loads(_ROUTES.read_text(encoding="utf-8"))
    return {j: r / 1000 for j, r in data["drums_mm"].items()}


# --------------------------------------------------------------------------------------------
# Physics
# --------------------------------------------------------------------------------------------


def strand_force(torque: float, spool_r: float = SPOOL_R) -> float:
    """Strand force (N) from a spool torque (N m)."""
    return torque / spool_r


def capstan_efficiency(mu: float, wrap: float) -> float:
    """Fraction of the spool-side force that reaches the joint after `wrap` rad of sheath bends."""
    return math.exp(-mu * wrap)


def stiffness(line: Line, length: float) -> float:
    """Spring rate (N/m) of one strand of `length` m."""
    return line.ea / length


def pretension_per_click(line: Line, length: float, step: float = RATCHET_STEP) -> float:
    """Pretension added by one ratchet click (N): the loop (2 strands in series) shortens by `step`."""
    return step * line.ea / (2 * length)


def min_pretension(load_torque: float, drum_r: float) -> float:
    """Smallest pretension (N) that keeps both strands taut under `load_torque` (N m)."""
    return abs(load_torque) / (2 * drum_r)


@dataclass(frozen=True)
class LoopState:
    deflection: float  # rad, joint rotation caused by the load (servo held still)
    loaded_tension: float  # N
    other_tension: float  # N (0 = slack)
    slack: bool  # True if one strand carries nothing


def loop_response(
    load_torque: float,
    drum_r: float,
    k: float,
    pretension: float = 0.0,
    slack: float = 0.0,
) -> LoopState:
    """Joint deflection and strand tensions for an external joint torque, servo held still.

    `k` is one strand's spring rate (N/m). Give either a `pretension` (N) or a loop `slack` (m),
    not both. With slack, the deflection includes the free play up to the loaded strand
    (half the loop slack on each side of centre).
    """
    if pretension < 0 or slack < 0:
        raise ValueError("pretension and slack must be >= 0")
    if pretension > 0 and slack > 0:
        raise ValueError("a loop is either pretensioned or slack, not both")
    sign = 1.0 if load_torque >= 0 else -1.0
    tau = abs(load_torque)
    shift = tau / (2 * drum_r)  # tension moved between strands while both are taut
    if shift <= pretension:  # both taut
        theta = tau / (2 * k * drum_r**2)
        return LoopState(sign * theta, pretension + shift, pretension - shift, False)
    # one strand slack: the loaded strand alone carries the torque
    loaded = tau / drum_r
    theta = (loaded - pretension) / (k * drum_r) + slack / (2 * drum_r)
    return LoopState(sign * theta, loaded, 0.0, True)


def max_torque_fraction(
    line: Line, safety: float = 2.0, spool_r: float = SPOOL_R, servo: Servo = HLS3606M
) -> float:
    """Servo torque limit (fraction of stall) that keeps a knotted strand at `safety` x margin."""
    allowed = line.safe_force / safety * spool_r
    return min(1.0, allowed / servo.stall_torque)


@dataclass(frozen=True)
class Report:
    line: Line
    joint: str
    drum_r: float
    length: float
    efficiency: float
    strand_stall: float  # N at the spool
    strand_rated: float
    safety_stall: float  # knotted break / strand stall force
    safety_rated: float
    torque_limit_frac: float  # of stall, for safety factor 2
    joint_torque_stall: float  # N m at the joint (opposite strand slack)
    joint_torque_rated: float
    tip_force_rated: float  # N at `lever` from the joint
    tip_force_stall: float
    stretch_rated: float  # m, one strand at rated force
    joint_stiffness_taut: float  # N m / rad, both strands taut
    gravity_torque: float
    gravity_sag_taut: float  # rad, gravity load with enough pretension
    gravity_drop_slack: float  # rad, extra drop when gravity flips side with `slack` m of play
    min_pretension: float  # N for the gravity load
    click_pretension: float  # N per ratchet click

    def lines(self) -> list[str]:
        d = math.degrees
        warn = "   !! can break at stall" if self.safety_stall < 1.5 else ""
        head = (
            f"{self.line.name}  |  {self.joint}  (drum {self.drum_r * 1e3:.1f} mm, "
            f"strand {self.length * 1e3:.0f} mm, sheath efficiency {self.efficiency:.2f})"
        )
        safety = (
            f"  knotted break  {self.line.safe_force:5.1f} N  -> safety factor stall "
            f"{self.safety_stall:.2f}, rated {self.safety_rated:.2f}{warn}"
        )
        torque = (
            f"  joint torque   stall {self.joint_torque_stall:.3f} N m   "
            f"rated {self.joint_torque_rated:.3f} N m"
        )
        tip = (
            f"  fingertip force (at the lever) stall {self.tip_force_stall:.1f} N   "
            f"rated {self.tip_force_rated:.1f} N"
        )
        stretch = (
            f"  stretch at rated force {self.stretch_rated * 1e3:.2f} mm "
            f"= {d(self.stretch_rated / self.drum_r):.1f} deg of joint"
        )
        gravity = (
            f"  gravity {self.gravity_torque * 1e3:.1f} mN m: sag {d(self.gravity_sag_taut):.2f} deg "
            f"if pretensioned >= {self.min_pretension:.2f} N; "
            f"drop {d(self.gravity_drop_slack):.1f} deg when it flips side with slack"
        )
        click = (
            f"  one ratchet click ({RATCHET_STEP * 1e3:.2f} mm) adds "
            f"{self.click_pretension:.1f} N pretension"
        )
        return [
            head,
            f"  strand force   stall {self.strand_stall:5.1f} N   rated {self.strand_rated:5.1f} N",
            safety,
            f"  torque limit for safety 2: {self.torque_limit_frac * 100:.0f} % of stall",
            torque,
            tip,
            stretch,
            f"  joint stiffness (both taut) {self.joint_stiffness_taut:.2f} N m/rad",
            gravity,
            click,
        ]


def report(
    line: Line,
    joint: str = "index_mcp_flex",
    length: float = 0.40,
    mu: float = 0.1,
    wrap: float = math.radians(120),
    lever: float = 0.09,
    finger_mass: float = 0.015,
    finger_com: float = 0.045,
    slack: float = RATCHET_STEP,
    servo: Servo = HLS3606M,
    spool_r: float = SPOOL_R,
) -> Report:
    """Everything for one line and joint. Defaults: the 2026-12-09 hand-pull finger (15 g, CoM
    45 mm, ~90 mm long), ~0.4 m strand (forearm spool -> finger), 120 deg of PTFE bends at
    mu 0.1 (estimates), slack of one ratchet click."""
    drum = joint_drums()[joint]
    eff = capstan_efficiency(mu, wrap)
    k = stiffness(line, length)
    f_stall = strand_force(servo.stall_torque, spool_r)
    f_rated = strand_force(servo.rated_torque, spool_r)
    tq_stall = f_stall * eff * drum
    tq_rated = f_rated * eff * drum
    grav = finger_mass * G * finger_com
    taut = loop_response(grav, drum, k, pretension=min_pretension(grav, drum) + 1e-9)
    slackened = loop_response(grav, drum, k, slack=slack)
    return Report(
        line=line,
        joint=joint,
        drum_r=drum,
        length=length,
        efficiency=eff,
        strand_stall=f_stall,
        strand_rated=f_rated,
        safety_stall=line.safe_force / f_stall,
        safety_rated=line.safe_force / f_rated,
        torque_limit_frac=max_torque_fraction(line, 2.0, spool_r, servo),
        joint_torque_stall=tq_stall,
        joint_torque_rated=tq_rated,
        tip_force_stall=tq_stall / lever,
        tip_force_rated=tq_rated / lever,
        stretch_rated=f_rated / k,
        joint_stiffness_taut=2 * k * drum**2,
        gravity_torque=grav,
        gravity_sag_taut=taut.deflection,
        gravity_drop_slack=2 * slackened.deflection,  # from one side to the other
        min_pretension=min_pretension(grav, drum),
        click_pretension=pretension_per_click(line, length),
    )


# --------------------------------------------------------------------------------------------
# Command line
# --------------------------------------------------------------------------------------------


def main(argv: list[str] | None = None) -> None:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument(
        "--line", choices=sorted(LINES), action="append", help="line(s) to compare (default: all)"
    )
    p.add_argument("--joint", default="index_mcp_flex", choices=sorted(joint_drums()))
    p.add_argument("--length", type=float, default=0.40, help="strand length spool -> joint (m)")
    p.add_argument("--mu", type=float, default=0.1, help="sheath friction coefficient")
    p.add_argument("--wrap-deg", type=float, default=120.0, help="total sheath bend angle (deg)")
    p.add_argument("--lever", type=float, default=0.09, help="joint -> fingertip (m)")
    p.add_argument(
        "--pretension",
        type=float,
        default=None,
        help="also show the loop under gravity with this pretension (N)",
    )
    a = p.parse_args(argv)
    for name in a.line or sorted(LINES):
        r = report(LINES[name], a.joint, a.length, a.mu, math.radians(a.wrap_deg), a.lever)
        print("\n".join(r.lines()))
        if a.pretension is not None:
            s = loop_response(
                r.gravity_torque, r.drum_r, stiffness(r.line, a.length), pretension=a.pretension
            )
            state = "ONE STRAND SLACK" if s.slack else "both taut"
            print(
                f"  with {a.pretension:.1f} N pretension: {state}, sag "
                f"{math.degrees(s.deflection):.2f} deg, tensions {s.loaded_tension:.2f} / "
                f"{s.other_tension:.2f} N"
            )
        print()


if __name__ == "__main__":
    main()
