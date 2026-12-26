"""Assignment search (version 2) with the stack lowered by dz (argv[1]); writes study/assignment2_dz<dz>.json."""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import layout as L
dz = float(sys.argv[1])
L.SUB_Z = [z - dz for z in L.SUB_Z]
L.TOP_PLATE = tuple(z - dz for z in L.TOP_PLATE)
L.BOTTOM -= dz
L.FAN_START -= dz
sl = L.slots()
a = L.heuristic_assignment(sl)
a, m = L.local_search(sl, a, rounds=3, iters=400)
r, m = L.route(sl, a, 1500)
print("final", {k: round(v, 2) for k, v in m.items()}, flush=True)
Path(__file__).with_name(f"assignment2_dz{int(dz)}.json").write_text(json.dumps({"a": {k: list(v) for k, v in a.items()}, "m": m}, indent=1))
