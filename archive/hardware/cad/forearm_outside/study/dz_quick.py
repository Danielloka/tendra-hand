import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import layout as L
dz = float(sys.argv[1])
L.SUB_Z = [z - dz for z in L.SUB_Z]; L.TOP_PLATE = tuple(z - dz for z in L.TOP_PLATE); L.FAN_START -= dz
sl = L.slots(); a = L.heuristic_assignment(sl); r, m = L.route(sl, a, 600)
print(dz, {k: round(v, 2) for k, v in m.items()}, flush=True)
