"""model.js against wrench.py: same movement, field and hard-stop travel. Needs node.

uv run --no-project --with numpy python hardware/cad/fingertip_v3/viewer/test_model.py
"""

import importlib.util
import json
import subprocess
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
_s = importlib.util.spec_from_file_location("wrench", HERE.parent / "wrench.py")
W = importlib.util.module_from_spec(_s)
_s.loader.exec_module(W)

CASES = [(0, 14, 20, 0), (0, 14, 10, 6), (3, 11.5, 8, -5), (-2, 22, 15, 4), (1, 26, 5, 0)]  # u, s, press, sideways
js = "const vm=require('vm'),fs=require('fs');const c=vm.createContext({console});" + "vm.runInContext(fs.readFileSync(process.argv[1],'utf8')+fs.readFileSync(process.argv[2],'utf8')+`;console.log(JSON.stringify(${process.argv[3]}.map(c=>TipModel.touch(...c))))`,c)"
got = json.loads(subprocess.run(["node", "-e", js, HERE / "data.js", HERE / "model.js", json.dumps(CASES)], capture_output=True, text=True, check=True).stdout)
ki = np.linalg.inv(W.stiffness(W.cad_pads()))
obs, mag = W.layout(W.CHIP, W.gap_now(), W.P.MAGNET)
src = W.discs(mag, W.P.MAGNET, W.SIGNS)
b0 = W.field(np.zeros(6), src, obs)
for (u, s, press, side), g in zip(CASES, got, strict=True):
    z, y, a = W.P.pad_curve(s)
    n, d = np.array([0, -np.cos(a), np.sin(a)]), W.P.FLEX + W.P.FILM + W.P.SKIN_T
    q = ki @ W.wrench(np.array([u, y, z]) + d * n, np.array([side, 0, 0]) - press * n)
    db = 1e3 * (W.field(q, src, obs) - b0)
    assert np.allclose(q, g["q"], atol=1e-6), (q, g["q"])
    assert np.abs(db - g["dB"]).max() < 0.05, np.abs(db - g["dB"]).max()  # mT; one count of the chip is 0.13
    print(f"u {u} s {s} press {press} N side {side} N: move {g['travel']:.3f} mm, field change up to {np.abs(db).max():.1f} mT, difference {np.abs(db - g['dB']).max():.4f} mT, cells sum {sum(g['cells']) * 1.15 * 1.5 / 1000:.1f} N")
print("model.js agrees with wrench.py")
