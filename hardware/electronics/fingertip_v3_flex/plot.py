import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle


def draw(d, M):
    from tabroute import FPS, pad_rects

    fig, ax = plt.subplots(1, 2, figsize=(22, 15), gridspec_kw=dict(width_ratios=[2.1, 1]))
    for a in ax:
        for p in d["pads"]:
            (u, s), (w, h) = p["at"], p["size"]
            a.add_patch(Rectangle((u - w / 2, s - h / 2), w, h, angle=p.get("turn", 0), rotation_point="center", fc="#e0b050"))
        for q in d["parts"]:
            if q["fp"] in FPS:
                for num, u0, u1, s0, s1 in pad_rects(q):
                    a.add_patch(Rectangle((u0, s0), u1 - u0, s1 - s0, fc="#e0b050"))
                    if a is ax[1] and q["fp"] != "TP":
                        a.text((u0 + u1) / 2, (s0 + s1) / 2, q["nets"].get(num, ""), fontsize=6, ha="center", va="center", clip_on=True)
                if a is ax[1] or q["at"][0] < 10:
                    a.text(*q["at"], q["ref"], fontsize=9, ha="center", clip_on=True)
        for t in d["tracks"]:
            a.plot(*zip(*t["pts"]), color="#c03020" if t["layer"] == "F" else "#2050c0", lw=t["w"] * (17 if a is ax[0] else 34), alpha=0.6, solid_capstyle="round")
        a.plot(*zip(*d["outline"], d["outline"][0]), color="k", lw=1)
        for v in d["vias"]:
            a.add_patch(Circle(v["at"], 0.175, fc="#207030"))
        a.set_aspect("equal")
    ax[0].set(xlim=(-6, 26), ylim=(-6, 28))
    ax[1].set(xlim=(18, 25.4), ylim=(7.2, 22.8))
    fig.tight_layout()
    fig.savefig(M.HERE / "layout.png", dpi=75)
