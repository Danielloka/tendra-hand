"""Book opening: how much every loop slackens when a cartridge swings out about a hinge at (y=+-py, z=pz)."""
import json
from strings import *
d = json.loads((HERE / "out" / "layout_E_tilt10_y15.json").read_text())
sv = inline(**{k: tuple(v) if isinstance(v, list) else v for k, v in d["cfg"].items()})
def slack(py, pz, phi, zq=-129.0):
    a = math.radians(phi); out = {}
    for s in d["strands"]:
        f = sv[s["servo"]]["face"]; p = np.array(s["path"])
        iq = int(np.argmin(np.abs(p[:, 2] - zq)))  # the harp eyelet (fixed to the neck)
        q = p[:iq].copy(); y = q[:, 1] * f - py; z = q[:, 2] - pz
        q[:, 1] = f * (py + y * math.cos(a) - z * math.sin(a)); q[:, 2] = pz + y * math.sin(a) + z * math.cos(a)
        L = lambda P_: np.linalg.norm(np.diff(P_, axis=0), axis=1).sum()
        c = L(p[:iq + 1]) - L(np.vstack([q, p[iq]]))
        out.setdefault(s["servo"], []).append(c)
    return np.array([sum(v) for v in out.values()])
if __name__ == "__main__":
    for py in (17, 19, 20, 21, 22, 23):
        for pz in (-126, -122):
            print(py, pz, {phi: (round(slack(py, pz, phi).min(), 1), round(slack(py, pz, phi).mean(), 1), round(slack(py, pz, phi).max(), 1)) for phi in (5, 15, 25, 35)})
