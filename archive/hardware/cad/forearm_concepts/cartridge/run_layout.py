"""Solve one layout and save it: uv run ... python run_layout.py [name] [iters] [seed]"""
import json, sys, time
from strings import *
CFG = {
    "A_tilt8": dict(z0=-146.0, tilt=(8, 8, 8, 8)),
    "B_tilt12_6": dict(z0=-146.0, tilt=(12, 9, 7, 6)),
    "D_12mm_longer": dict(z0=-158.0, tilt=(11, 8, 7, 6)),
    "E_tilt10_y15": dict(z0=-146.0, tilt=(10, 10, 10, 10), y=15.25),
    "C_tabs_end_to_end": dict(z0=-146.0, pitch=32.3, tilt=(8, 8, 8, 8)),
}
if __name__ == "__main__":
    name = sys.argv[1]; it = int(sys.argv[2]); seed = int(sys.argv[3])
    t = time.time(); sv = inline(**CFG[name]); n = Net(sv, zq=-129.0, ez=(-119.0, -110.0, -101.0)); t1 = time.time()
    r = solve(sv, seed=seed, iters=it, net=n); report(r, name); print(round(t1 - t), round(time.time() - t), 's')
    r = refine(r, sv, -129.0); report(r, name + ' refined'); print('margin to wanted gap', round(r['gap'], 2), 'min clearance', round(r['clear'], 2), round(time.time() - t), 's')
    if r:
        (HERE / "out").mkdir(exist_ok=True)
        f = HERE / "out" / f"layout_{name}.json"
        old = json.loads(f.read_text())["cost"] if f.exists() else 1e9
        d = dict(cost=r["cost"], gap=r["gap"], cfg=CFG[name], asg=r["asg"],
                 strands=[dict(a, path=a["path"].round(3).tolist(), turns=a["turns"].round(2).tolist()) for a in r["strands"]])
        if r["cost"] < old: f.write_text(json.dumps(d, indent=1))
        for a in r["strands"]: print(a["servo"], a["kind"], a["name"], a["turns"].round(0), round(a["fleet"], 1), a["path"][1:-1].round(1).tolist())
