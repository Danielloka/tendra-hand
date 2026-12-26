"""Plot the routed TT6 tab (board view, +x on the left; solid = F, dashed = B; red Rx, blue Tx, green GND).

    uv run --no-project --with numpy --with matplotlib python plot_tab.py [out.png]
"""

import sys
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent))
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon
import tt6_tab as T
b = T.route_all()
fig, ax = plt.subplots(figsize=(11, 11), dpi=110)
ax.add_patch(Polygon([(-x, z) for x, z in T.outline()], fill=False, ec="k", lw=1))
for hx, hz in T.HOLES:
    ax.add_patch(Circle((-hx, hz), T.HOLE_D / 2, fc="0.85", ec="k"))
    ax.add_patch(Circle((-hx, hz), T.HOLE_D / 2 + T.HOLE_CLR, fill=False, ec="0.5", ls=":"))
col = lambda n: "tab:red" if n.startswith("RX") else "tab:blue" if n.startswith("TX") else "tab:green" if n == "GND" else "tab:orange" if n == "+3V3" else "tab:purple"
for ref, num, p in b.pads:
    x0, x1, z0, z1 = p.rect
    ax.add_patch(Rectangle((-x1, z0), x1 - x0, z1 - z0, fc=col(p.net), alpha=0.35, ec="k", lw=0.3))
    if ref == "U1" and num != "33":
        ax.text(-(x0 + x1) / 2, (z0 + z1) / 2, num, fontsize=5, ha="center", va="center")
for t in b.tracks:
    xs = [-x for x, _ in t.pts]; zs = [z for _, z in t.pts]
    ax.plot(xs, zs, color=col(t.net), lw=t.width * 40 / 1.0 * 0.55, alpha=0.9 if t.layer == "F" else 0.45,
            ls="-" if t.layer == "F" else (0, (2, 1)), solid_capstyle="round")
for x, z, n in b.vias:
    ax.add_patch(Circle((-x, z), T.VIA_D / 2, fc="w", ec=col(n), lw=1))
for net, at in b.failed:
    pt = at if len(at) == 2 else ((at[0] + at[1]) / 2, (at[2] + at[3]) / 2)
    ax.plot(-pt[0], pt[1], "kx", ms=8)
    ax.text(-pt[0], pt[1] + 0.08, net, fontsize=5)
ax.set_aspect("equal"); ax.set_xlim(-5.7, 5.7); ax.set_ylim(8.8, 19.5); ax.grid(alpha=0.2)
ax.set_title("TT6 tab (board view: fingertip +x on the LEFT). solid = F, dashed = B; red Rx, blue Tx")
ticks = [-4, -2, 0, 2, 4]
ax.set_xticks(ticks, [f"{-t:g}" for t in ticks]); ax.set_xlabel("fingertip x (mm)"); ax.set_ylabel("fingertip z (mm)")
fig.savefig(sys.argv[1] if len(sys.argv) > 1 else "reports/tt6_tab_route.png", bbox_inches="tight")
print(len(b.failed), "failed")
