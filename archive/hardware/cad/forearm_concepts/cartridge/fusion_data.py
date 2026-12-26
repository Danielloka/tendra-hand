"""Placements for the Fusion build, closed and opened like a book (V1 world frame, mm). -> out/fusion.json"""
from check import *

FD = HERE.parents[1] / "forearm" / "out" / "parts"
W = np.eye(4); W[:3, 3] = P.W; Wi = np.linalg.inv(W)
OPEN = (2.5, 4, 30)  # outward, up, degrees: a pose of the swing check


def mat(loc):
    T_ = loc.wrapped.Transformation(); return np.array([[T_.Value(i, j) for j in (1, 2, 3, 4)] for i in (1, 2, 3)] + [[0, 0, 0, 1.]])


def frame_z(p, d):
    d = unit(d); h = np.eye(3)[np.argmin(abs(d))]; x = unit(np.cross(h, d)); m = np.eye(4); m[:3, :3] = np.array([x, np.cross(d, x), d]).T; m[:3, 3] = p; return m


out = dict(servo=[], spacer=[], eye=[], strand=[], strand_open=[], open={}); err = 0
L = {f: mat(motion(f, *OPEN)) for f in (1, -1)}
for f in L: out["open"][str(f)] = (W @ L[f] @ Wi).tolist()
ref = {"hls3606m": FP.hls3606m, "horn": FP.horn, "hub": FP.hub, "tensioner": FP.tensioner, "tip_bearing": FP.tip_bearing}
for n, q in ref.items():  # the STEP files must be the very parts this concept was checked with
    a, b = cq.importers.importStep(str(FD / f"{n}.step")).val(), q().val()
    e = max(abs(a.Volume() - b.Volume()) / b.Volume(), max(abs(x - y) for x, y in zip(bb(a), bb(b)))); print(n, "STEP against code", round(e, 5)); assert e < .02, n
sv, sp = ref["hls3606m"]().val(), spacer()
for i, s in enumerate(SV):
    M = mat(cq.Location(frame_of(s))); j = [a["name"] for a in STR if a["servo"] == i][0].rsplit("_", 1)[0]
    out["servo"].append((f"{i:02d} {j}", s["face"], (W @ M).tolist()))
    c = np.array([*sv.Center().toTuple(), 1]); err = max(err, np.linalg.norm((M @ c)[:3] - place(sv, s).Center().toTuple()))
    if s["level"] < 3:
        t = np.eye(4); t[2, 3] = P.HLS_TAB_Z[0] - 3.28; out["spacer"].append((s["face"], (W @ M @ t).tolist()))
for a in STR:
    f = SV[a["servo"]]["face"]; p = a["path"]
    out["strand"].append((a["name"], f, (p + np.array(P.W)).tolist()))
    q = p.copy(); q[:-1] = (L[f] @ np.c_[p[:-1], np.ones(len(p) - 1)].T).T[:, :3]
    out["strand_open"].append((a["name"], f, (q + np.array(P.W)).tolist()))
    for q, d, k in guides(a): out["eye"].append((0 if k == "comb" else f, (W @ frame_z(q - d * 2.5, d)).tolist()))
out["eye_dims"] = (EYE_OD / 2, EYE_ID / 2, 5)
assert err < 1e-6, err
(HERE / "out" / "fusion.json").write_text(json.dumps(out))
PRT = {n: load(n) for n in PRN}
print("placement error", err, {k: len(v) for k, v in out.items()}, {n: round(v.Volume() / 1000, 2) for n, v in PRT.items()})
b = bb(cq.Compound.makeCompound(list(PRT.values()))); print([round(v + P.W[i // 2], 2) for i, v in enumerate(b)])
