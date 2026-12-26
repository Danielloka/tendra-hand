"""Placements for the Fusion build (world frame, mm). -> out/fusion.json"""
import json
import numpy as np, cadquery as cq
import cad as C
from cad import B, L, P
def M(R=None, t=(0, 0, 0)): m = np.eye(4); m[:3, :3] = np.eye(3) if R is None else R; m[:3, 3] = t; return m
def Rz(a): a = np.radians(a); return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
RX = np.diag([1., -1, -1]); W = M(t=B.W) @ M(Rz(90))
pl = lambda j, d: W @ M(Rz(180 * d)) @ M(t=(0, 0, L.SUB_Z[j])) @ M(RX if j % 2 else None)
S0 = M(np.array([[0, 0, 1.], [-1, 0, 0], [0, -1, 0]]), (P.CASE_TOP_X, P.SHAFT_Y, 0))  # servo x -> -y, servo z -> +x
ids = {(v["face"], v["slot"]): (n.rsplit("_", 1)[0], C.JO.index(n.rsplit("_", 1)[0]) + 1) for n, v in C.R.items()}
out = dict(servo=[], block=[], cyl={}, strands=[], half=(W @ M(Rz(180)) @ np.linalg.inv(W)).tolist())
b0 = M(t=(0, 0, L.SUB_Z[0]))
for d in range(2):
    for j in range(8):
        n, i = ids["PN"[d], j]; out["servo"].append((f"servo {i:02d} {n}", (pl(j, d) @ S0).tolist())); out["block"].append((pl(j, d) @ np.linalg.inv(W @ b0)).tolist())
# check against the CAD code's own placement
su = dict((n[2:], s) for n, s in B.spool_unit_s0()); raw = cq.importers.importStep(str(B.SPOOL_PARTS / "hls3606m.step")).val(); tb = C.load("tab_block"); e = 0
for d in range(2):
    for j in range(8):
        for src, m, ref in ((raw, np.array(out["servo"][d * 8 + j][1]), B.to_world(B.place_servo(su["hls3606m"], j, d))), (B.to_world(tb), np.array(out["block"][d * 8 + j]), B.to_world(C.blocks()[f"{'PN'[d]}{j}"]) if j in (0, 3) else None)):
            if ref is None: continue
            c = src.Center().toTuple(); e = max(e, np.linalg.norm((m @ [*c, 1])[:3] - ref.Center().toTuple()))
            v = src.Vertices()[0].toTuple(); q = (m @ [*v, 1])[:3]; e = max(e, min(np.linalg.norm(q - np.array(w.toTuple())) for w in ref.Vertices()))
assert e < 1e-3, e
def add(k, F, x, y, z, ax="x"):
    m = W @ M(Rz(0 if F == "P" else 180)) @ M(t=(x, y, z)); r = np.array([[0, 0, 1.], [0, 1, 0], [-1, 0, 0]]) if ax == "x" else np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]])
    out["cyl"].setdefault(k, []).append((m @ M(r)).tolist())
for F in "PN":
    for t in C.strands(F):
        _, y, z = t["idler"]; A = t["layer"] == "A"; add("pin 3x12" if A else "pin 3x20", F, C.RIB_X, y, z)
        if A: add("collar OD5", F, 25.45 if t["bearing"] else 25.2, y, z)
        if t["bearing"]:
            add("bearing 683ZZ", F, 22.35 if A else 29.05, y, z)
            if not A: add("brass spacer 4x3x6.4", F, P.SKIN[1], y, z)
    for k in "AB": add("rod 4x30", F, C.ROD_X[k], -C.LUG_Y[1] + 1.1, C.ROD_Z, "y")
out["dims"] = {"pin 3x12": (1.5, 0, 12.5), "pin 3x20": (1.5, 0, 20), "collar OD5": (2.5, 1.5, 1.2), "bearing 683ZZ": (3.5, 1.5, 3), "brass spacer 4x3x6.4": (2, 1.5, 6.4), "rod 4x30": (2, 0, 2 * C.LUG_Y[1] - 2.2)}
for n, v in C.R.items(): out["strands"].append((n, v["layer"], [(np.array(p) + B.W).tolist() for p in v["pts"]]))
json.dump(out, open("out/fusion.json", "w")); print("placement error", e, {k: len(v) for k, v in out["cyl"].items()})
