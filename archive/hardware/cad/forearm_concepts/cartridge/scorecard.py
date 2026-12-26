"""Numbers for the README from the saved layout."""
from swing import *
S = d["strands"]; t = np.array([a["turn"] for a in S]); n = [a["name"] for a in S]
# the turn up to and including the comb entry; the wrist and palm conduits are not in it
for mu in (.075, .15): e = np.exp(-mu * np.radians(t)); print("mu", mu, "mean", e.mean().round(3), "min", e.min().round(3), "flexors", e[[k.endswith("_flex") for k in n]].mean().round(3), "min flexor", e[[k.endswith("_flex") for k in n]].min().round(3))
print("turn mean", t.mean().round(1), "max", t.max().round(1), n[int(t.argmax())])
Ls = np.array([np.linalg.norm(np.diff(np.array(a["path"]), axis=0), axis=1).sum() for a in S]); print("strand length", Ls.min().round(), Ls.max().round(), "stretch at 88 N, EA 14 kN:", (88 * Ls / 14000).min().round(2), (88 * Ls / 14000).max().round(2))
i = n.index("middle_mcp_flex_flex"); j = n.index("index_mcp_flex_flex")
for k in (i, j):
    print(n[k], "turn", round(t[k], 1), [(mu, round(math.exp(-mu * math.radians(t[k])), 3), "knuckle N m", round(88 * math.exp(-mu * math.radians(t[k])) * .007, 3)) for mu in (.075, .15)])
print("eyelets", sum(len(a["path"]) - 1 for a in S), {k: sum(1 for a in S if len(a["path"]) == k) for k in (3, 4, 5)})
print("free speed knuckle", round(111 * 6 * 5 / 7), "deg/s; closest strands (excess over 1.0)", d["gap"])
