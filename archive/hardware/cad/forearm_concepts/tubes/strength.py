"""Hand calculation of the loads the tubes put on the printed parts (75 % torque cap 88 N, stall 118 N per tendon)."""
import json, math
import numpy as np
R = json.load(open("routes.json")); MU = .15
for T0, nm in ((88, "75 % cap"), (118, "stall")):
    rows = []
    for n, d in R.items():
        a = np.radians(d["angles"]); drag = T0 * (1 - math.exp(-MU * a.sum())); arcp = T0 / d["R"]
        rows.append((n, drag, T0, arcp, 2 * T0 * math.sin(a[1] / 2)))
    A = np.array([r[1:] for r in rows]); ring = math.pi / 4 * (2.25**2 - 1.2**2); shear = math.pi * 2.25 * 1.5
    print(nm, "| tube held by the block all along: end push = drag, worst %.0f N; tube free beyond the forearm: up to %.0f N" % (A[:, 0].max(), T0))
    print("   stop: bearing %.1f MPa, shoulder shear %.1f MPa (at the full %.0f N)" % (T0 / ring, T0 / shear, T0), "| side load in bends max %.1f N/mm -> %.1f MPa on the tube seat" % (A[:, 2].max(), A[:, 2].max() / 2))
    for F in "PN":
        fl = [k for k, n in enumerate(R) if R[n]["face"] == F and n.endswith("_flex")]; ex = [k for k, n in enumerate(R) if R[n]["face"] == F and n.endswith("_ext")]
        worst = sum(max(A[k, 3] for k, n in enumerate(R) if R[n]["face"] == F and R[n]["slot"] == s) for s in range(8)); print("   face", F, "inward push on the block with all 8 servos pulling: %.0f N (taken by its own upper bends, same size outward)" % worst)
