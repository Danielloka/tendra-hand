"""Turn the router's answer into real parts: few bends per strand, each on a 3 mm dowel that has room.
python refine.py out/sol_x.json -> out/route.json"""
import sys, json, math
import numpy as np
import params as P, layout as L
FA = P.FA; G = P.PIN_R + P.LINE_D / 2


def load(fn):
    d = json.load(open(fn)); P.E, P.HALF_Y = d["E"], d["half_y"]
    if d["kind"] == "elbow": P.COLS = P.cols_elbow(d["p"]); L.SPLIT = {"R": P.JR10, "L": P.JL6}
    else: P.COLS = P.cols44(d["p"], 3 * d["p"] + .2, -138., -138.)
    return d


def pin_gap(y, z, x, me, sl, ln, paths, strands=True):
    """smallest free gap round a dowel at (y, z) that reaches 1.5 mm past the strand at x (side R frame)."""
    g = 9.0; xe = x + 1.5; te = xe + P.E
    for o in sl:
        if o["s"] > 0:
            d = math.hypot(y - o["y"], z - o["z"])
            r = max([rr for a, b, rr in L.SPOOL if a < te + .3] + [0])
            g = min(g, d - r - P.PIN_R)
        else:
            dy, dz = max(abs(y - o["y"]) - 6, 0), max(o["z"] - P.TAB_DN - z, z - o["z"] - P.TAB_UP, 0)
            g = min(g, math.hypot(dy, dz) - P.PIN_R)
    for b in (P.MOD, P.WSERVO):
        if xe > b[0] - .3:
            dy, dz = max(b[2] - y, y - b[3], 0), max(b[4] - z, z - b[5], 0)
            g = min(g, math.hypot(dy, dz) - P.PIN_R)
    g = min(g, P.HALF_Y - P.WALL - abs(y) - P.PIN_R)
    if strands:
        for k, p in enumerate(paths):
            if k == me or np.interp(z, p[:, 2], p[:, 0]) > xe + .4 or z < p[0, 2] - 2: continue
            a, b = p[:-1, 1:], p[1:, 1:]; q = np.array([y, z]); ab = b - a
            t = np.clip(((q - a) * ab).sum(1) / (ab * ab).sum(1), 0, 1)
            g = min(g, np.linalg.norm(a + t[:, None] * ab - q, axis=1).min() - G)
    return g


def refine(side, d, verbose=True):
    sv = P.servos(); f = 1
    if side == "L": sv, f = P.turned(sv), -1
    mir = d[side]["mir"]; assign = [tuple(a) for a in d[side]["assign"]]
    sv = [dict(q, m=mir.get(q["name"], 1)) for q in sv]; ln = L.lanes(L.order_slots(sv)); cells = L.quick(assign, f); wt = L.weights(assign)
    r = L.solve(ln, cells, sv, wt); best = None
    for it in range(14):
        fl = np.zeros((2, r["N"]), bool); bw = []
        for i, p in enumerate(r["paths"]):
            w = np.ones(len(p) - 2)
            dd = np.zeros(len(p) - 2)
            for b in r["turn"][i]["bends"]: dd[b[5] - 1] = b[2]
            sm = np.convolve(dd, [.5, 1, .5], "same"); w = np.clip(6.0 / (sm + 3.0), .4, 1.6) if it > 3 else w
            bw.append(w)
            for q in range(1, len(p) - 1):
                for k, sg in ((0, -1), (1, 1)):
                    if pin_gap(p[q, 1] + sg * G, p[q, 2], p[q, 0], i, sv, ln, r["paths"], it > 1) < P.PIN_GAP: fl[k, r["idx"][i] + q] = True
        r = L.solve(ln, cells, sv, wt, bw=bw, flags=fl)
        # true state
        bad = []; pins = []
        for i, t in enumerate(r["turn"]):
            for z, y, a, sg, x, q in t["bends"]:
                g = pin_gap(y + sg * G, z, x, i, sv, ln, r["paths"])
                pins.append((i, z, y + sg * G, x, a, sg, g))
                if g < P.PIN_GAP - .1: bad.append((i, round(z), round(y, 1), round(a, 1), sg, round(g, 1)))
        J = sum(b[3] for b in bad) + 300 * max(0, r["slack"] - .1)
        if best is None or J < best[0]: best = (J, r, pins, bad)
        if verbose: print(side, it, L.report(r, assign), "bends", len(pins), "without room", len(bad), round(sum(b[3] for b in bad)), flush=True)
    return assign, best, sv, ln


if __name__ == "__main__":
    d = load(sys.argv[1])
    for side in "RL":
        a, b, sv, ln = refine(side, d); print(b[3]); L.show(a, b[1])
