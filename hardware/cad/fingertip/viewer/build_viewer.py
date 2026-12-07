"""Bundle the sensing-fingertip parts into one interactive 3D viewer page.

Reads the STLs that fingertip.py and bench/bench.py wrote, packs each mesh small (shared vertices,
16-bit quantised positions, base64), adds the PCB renders, and fills template.html.

Outputs (git-ignored, rebuild any time):
  viewer/out/fingertip_viewer.html   one self-contained file: double-click to open, works offline
  viewer/out/site/index.html + parts.json   the same page with the data beside it (for publishing)

Run from the repo root:
  uv run --no-project --with cadquery --with numpy python hardware/cad/fingertip/viewer/build_viewer.py
(cadquery is only needed once, to turn the middle phalanx STEP into a mesh; it is cached in out/.)
"""

from __future__ import annotations

import base64
import json
import struct
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TIP = HERE.parent
OUT = HERE / "out"
PCB = TIP.parents[1] / "electronics" / "fingertip_tt5" / "fab"
REF_SHIFT = np.array([8.53, -19.02, -140.98])  # Tendra Finger world frame -> fingertip frame

sys.path.insert(0, str(TIP))
import params as P  # noqa: E402


def read_stl(path: Path) -> np.ndarray:
    """Triangles (n, 3, 3) from a binary or ASCII STL."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0] if len(data) > 84 else 0
    if len(data) == 84 + 50 * n:
        rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        return np.frombuffer(data, rec, count=n, offset=84)["v"].astype(np.float64)
    pts = [
        [float(t) for t in line.split()[1:4]]
        for line in data.decode("ascii", "ignore").splitlines()
        if line.strip().startswith("vertex")
    ]
    return np.array(pts, dtype=np.float64).reshape(-1, 3, 3)


def index_mesh(tris: np.ndarray, tol: float = 1e-4):
    flat = tris.reshape(-1, 3)
    key = np.round(flat / tol).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    verts = np.zeros((len(uniq), 3))
    np.add.at(verts, inv.ravel(), flat)
    verts /= np.bincount(inv.ravel())[:, None]
    faces = inv.reshape(-1, 3)
    faces = faces[
        (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    ]
    return verts, faces


def components(verts: np.ndarray, faces: np.ndarray) -> list[np.ndarray]:
    """Split a mesh into connected pieces (lists of face indices)."""
    parent = np.arange(len(verts))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for f in faces:
        ra, rb, rc = find(f[0]), find(f[1]), find(f[2])
        parent[rb] = ra
        parent[find(rc)] = ra
    roots = np.array([find(f[0]) for f in faces])
    return [np.where(roots == r)[0] for r in np.unique(roots)]


def pack(verts: np.ndarray, faces: np.ndarray) -> dict:
    lo, hi = verts.min(0), verts.max(0)
    span = np.maximum(hi - lo, 1e-6)
    q = np.round((verts - lo) / span * 65535).astype("<u2")
    idx = faces.astype("<u2" if len(verts) < 65536 else "<u4")
    return dict(
        lo=[round(float(v), 4) for v in lo],
        span=[round(float(v), 4) for v in span],
        v=base64.b64encode(q.tobytes()).decode(),
        i=base64.b64encode(idx.tobytes()).decode(),
        i32=len(verts) >= 65536,
        tris=int(len(faces)),
    )


def mesh_from(path: Path, shift=None) -> tuple[np.ndarray, np.ndarray]:
    tris = read_stl(path)
    if shift is not None:
        tris = tris + shift
    return index_mesh(tris)


def middle_phalanx_stl() -> Path:
    """The middle phalanx only exists as STEP; mesh it once with cadquery and cache it."""
    out = OUT / "ref_middle.stl"
    if not out.exists():
        import cadquery as cq

        OUT.mkdir(parents=True, exist_ok=True)
        shp = cq.importers.importStep(str(TIP / "ref" / "tendra_finger_middle.step"))
        cq.exporters.export(shp, str(out), tolerance=0.05, angularTolerance=0.2)
    return out


# --------------------------------------------------------------------------------------------------
# what goes in the page: (id, file, group, label, colour, text)
# --------------------------------------------------------------------------------------------------

FT = TIP / "out"
FINGERTIP = [
    (
        "middle",
        None,
        "context",
        "Middle phalanx (unchanged, from Fusion)",
        "#c9ccd1",
        "The finger's middle segment. The fingertip turns about the DIP axis (the x axis here). Shown for context; in the Fusion copy it only gets a Ø4.1 hole through its +x cheek for the brass tube.",
    ),
    (
        "core",
        FT / "core.stl",
        "printed",
        "Core (printed PETG)",
        "#f2f2ee",
        "The new distal phalanx. Below z 5 mm it is the original Fusion part (knuckle, pin stubs, tendon holes). Above that it is cut down to carry the flex board in a flat pocket on the pad side, a 30° facet for the tip chip, a wire channel to the DIP and two pins that register the skin.",
    ),
    (
        "tube",
        FT / "env_brass_tube.stl",
        "hardware",
        "Hollow brass DIP pin (Ø4.0 / 3.1)",
        "#c99a2e",
        "Replaces the +x pin stub. The four wires run through it. On the joint axis a wire's length does not change when the finger bends, so nothing pulls on the solder joints.",
    ),
    (
        "pad_board",
        FT / "env_pad_board.stl",
        "pcb",
        "Flex PCB: pad section + FR4 stiffener",
        "#2e7d4f",
        "12 × 10 mm. A 0.11 mm flex circuit with a 0.2 mm FR4 stiffener under the chips (never steel: it is magnetic). Holds the four pad chips.",
    ),
    (
        "flex",
        FT / "env_flex.stl",
        "pcb",
        "Flex PCB: neck (folds r 2 mm)",
        "#d79b2b",
        "A 4 mm wide strip that bends round the core's corner on a raised band, from the pad section to the tip tab. Only this part flexes.",
    ),
    (
        "tip_board",
        FT / "env_tip_board.stl",
        "pcb",
        "Flex PCB: tip tab",
        "#2e7d4f",
        "6 × 6 mm, on the 30° facet. Holds the tip chip that feels pushes on the end of the finger.",
    ),
    (
        "tail",
        FT / "env_tail.stl",
        "pcb",
        "Flex PCB: tail (4 solder pads)",
        "#d79b2b",
        "Goes down into a service pocket: 3V3, GND, SDA, SCL. The four thin wires are soldered here and run through the brass tube.",
    ),
    (
        "chips",
        FT / "env_chips.stl",
        "pcb",
        "5 × MLX90393 magnetometers",
        "#1d1f24",
        "3 × 3 mm chips that measure the magnetic field in x, y and z. Four on the pad (I²C 0x0C to 0x0F, the -011 part), one on the tip (0x10, the -012 part).",
    ),
    (
        "caps",
        FT / "env_caps.stl",
        "pcb",
        "Decoupling capacitors (0402)",
        "#b07a4a",
        "100 nF next to each chip plus one 1 µF: they keep the supply clean when the chips draw current pulses.",
    ),
    (
        "board_screw",
        FT / "env_board_screw.stl",
        "hardware",
        "M1.6 brass screw (board)",
        "#c99a2e",
        "Holds the pad section flat at the centre of the 2 × 2 grid. Brass because a steel screw 3 mm from four magnetometers would swamp them.",
    ),
    (
        "skin_soft",
        FT / "skin_soft.stl",
        "skin",
        "Soft layer (Dragon Skin 10)",
        "#8fc7e8",
        "Cast 2. The 3.5 mm layer between magnet and chip. This is what squeezes when you press, so the magnet moves toward the chip.",
    ),
    (
        "magnets",
        FT / "env_magnets.stl",
        "skin",
        "5 × N52 magnets Ø2 × 1 mm",
        "#d33b3b",
        "Sit in the outer shell, 1 mm under the surface, one over each chip. Checkerboard polarity (red = N out, blue = S out) so their far fields cancel: less false signal from steel and from the other fingertip.",
    ),
    (
        "skin_shell",
        FT / "skin_shell.stl",
        "skin",
        "Outer shell (Dragon Skin 20, 1 mm)",
        "#e8a983",
        "Cast 1. Tougher, grippy outer skin that holds the magnets. Its back flange is clamped under the nail, so the cap is replaceable.",
    ),
    (
        "nail",
        FT / "nail.stl",
        "printed",
        "Nail plate (printed PETG)",
        "#5b6170",
        "1.2 mm plate on the back. Clamps the skin's flange and gives a hard edge for picking up thin things.",
    ),
    (
        "nail_screws",
        FT / "env_nail_screws.stl",
        "hardware",
        "2 × M2 × 5 screws (A2 / brass)",
        "#9aa0a8",
        "Hold the nail. Non-magnetic stainless or brass.",
    ),
]
MOULDS = [
    (
        "mould_pad_half",
        FT / "mould_pad_half.stl",
        "mould",
        "Mould: pad half",
        "#4a78c2",
        "Printed. Forms the palm side of the skin. Has the two alignment pins.",
    ),
    (
        "mould_back_half",
        FT / "mould_back_half.stl",
        "mould",
        "Mould: back half",
        "#7a9fd9",
        "Printed. Forms the back and flange. Has the pour hole and vents, and pins that form the flange's registration holes.",
    ),
    (
        "mould_insert_cast1",
        FT / "mould_insert_cast1.stl",
        "mould",
        "Insert for cast 1",
        "#e3c25a",
        "Fills everything inside the 1 mm shell during cast 1. Little pins on it leave the magnet sockets.",
    ),
    (
        "mould_dummy_core_cast2",
        FT / "mould_dummy_core_cast2.stl",
        "mould",
        "Dummy core for cast 2",
        "#9bc46a",
        "A copy of the core with the boards and chips as solid fill. The soft layer is poured between it and the shell.",
    ),
]
BENCH_TEXT = {
    "holder_base": "Holds the Adafruit MLX90393 breakout on 4 pins.",
    "holder_lid": "Clamps the breakout; window places the test puck right over the chip.",
    "stage": "Base plate: holder pocket, post pins, pulley fork, screw bracket.",
    "press_crossbar": "Gantry over the kitchen scale.",
    "press_leg": "Gantry leg (feet on the table, not the scale).",
    "press_leg_mirror": "Second gantry leg.",
    "press_knob": "Turn 2 marks = 0.117 mm of press (M4).",
    "press_rod_screw": "Screw-driven press rod.",
    "press_rod_weights": "Rod for pressing with stacked weights instead.",
    "press_head_flat6x6": "Flat 6 × 6 mm indenter.",
    "press_head_ball10": "Ø10 ball indenter (round objects).",
    "puck_mould_g2.5": "Casts 4 test pucks with a 2.5 mm gap.",
    "puck_mould_g3.5": "Casts 4 test pucks with a 3.5 mm gap (the design value).",
    "puck_mould_g4.5": "Casts 4 test pucks with a 4.5 mm gap.",
    "puck_lid": "Lid for cast 1 of the pucks (sets the soft layer).",
    "puck_template_D2": "Drops Ø2 magnets onto the exact centre.",
    "puck_template_D3": "Same for Ø3 magnets.",
    "shear_slider": "Pulls sideways on the puck: shear test.",
    "shear_pulley": "Turns the thread down to the weight cup.",
    "shear_hanger": "Cup for coins / calibration weights.",
    "jig_carrier": "Holds a spoon, knife or magnet over the puck (interference test).",
    "jig_posts_d2": "Posts: carrier 2 mm above the puck.",
    "jig_posts_d4": "Posts: 4 mm.",
    "jig_posts_d8": "Posts: 8 mm.",
    "jig_posts_d16": "Posts: 16 mm.",
}
BENCH_COL = {
    "holder": "#5b8def",
    "stage": "#8a94a6",
    "press": "#e07b39",
    "puck": "#4caf7a",
    "shear": "#b06ad9",
    "jig": "#d9b13b",
}


def polarity_of(c) -> int:
    pol = P.POLARITY
    if c[2] > 21:
        return int(pol["tip"])
    # pad: proximal z 10, distal z 16; left x -3, right x +3
    key = ("pad_prox" if c[2] < 13 else "pad_dist") + ("_l" if c[0] < 0 else "_r")
    return int(pol[key])


def build() -> dict:
    parts = []
    for pid, path, group, label, col, text in FINGERTIP + MOULDS:
        if pid == "middle":
            v, f = mesh_from(middle_phalanx_stl(), REF_SHIFT)
        else:
            v, f = mesh_from(path)
        if pid == "magnets":
            for k, comp in enumerate(components(v, f)):
                ff = f[comp]
                used = np.unique(ff)
                remap = -np.ones(len(v), int)
                remap[used] = np.arange(len(used))
                vv, fff = v[used], remap[ff]
                pol = polarity_of(vv.mean(0))
                parts.append(
                    dict(
                        id=f"magnet{k}",
                        group=group,
                        label=label,
                        colour="#d33b3b" if pol > 0 else "#3b6fd3",
                        text=text + (" This one: N out." if pol > 0 else " This one: S out."),
                        pol=pol,
                        mesh=pack(vv, fff),
                    )
                )
            continue
        parts.append(dict(id=pid, group=group, label=label, colour=col, text=text, mesh=pack(v, f)))
    ref_v, ref_f = mesh_from(TIP / "ref" / "tendra_finger_distal.stl", REF_SHIFT)
    parts.append(
        dict(
            id="ref_distal",
            group="context",
            label="Original fingertip (before)",
            colour="#ff9f43",
            text="The Tendra Finger's distal phalanx as it was in Fusion: 13 × 16 mm, 25.5 mm long. The new one is 15 × 16.6 mm and 29 mm long to fit the skin and board, and round all over like a real fingertip.",
            mesh=pack(ref_v, ref_f),
        )
    )
    bench = []
    for path in sorted((TIP / "bench" / "out").glob("*.stl")):
        v, f = mesh_from(path)
        name = path.stem
        bench.append(
            dict(
                id=name,
                group="bench",
                label=name.replace("_", " "),
                colour=BENCH_COL[name.split("_")[0]],
                text=BENCH_TEXT.get(name, ""),
                mesh=pack(v, f),
            )
        )
    imgs = {}
    for key, fn in (
        ("pcb_top", "tt5_flex_render_top.png"),
        ("pcb_bottom", "tt5_flex_render_bottom.png"),
    ):
        p = PCB / fn
        if p.exists():
            imgs[key] = "data:image/png;base64," + base64.b64encode(p.read_bytes()).decode()
    return dict(parts=parts, bench=bench, images=imgs)


def main() -> None:
    data = build()
    tpl = (HERE / "template.html").read_text(encoding="utf-8")
    blob = json.dumps(data, separators=(",", ":"))
    OUT.mkdir(parents=True, exist_ok=True)
    marker = "<!--DATA-->"
    assert marker in tpl
    inline = (
        '<script id="partsdata" type="application/json">' + blob.replace("</", "<\\/") + "</script>"
    )
    (OUT / "fingertip_viewer.html").write_text(tpl.replace(marker, inline), encoding="utf-8")
    site = OUT / "site"
    site.mkdir(exist_ok=True)
    (site / "index.html").write_text(tpl.replace(marker, ""), encoding="utf-8")
    (site / "parts.json").write_text(blob, encoding="utf-8")
    ntri = sum(p["mesh"]["tris"] for p in data["parts"] + data["bench"])
    print(
        f"{len(data['parts'])} fingertip parts, {len(data['bench'])} bench parts, {ntri} triangles, "
        f"{len(blob) / 1e6:.2f} MB data -> {OUT / 'fingertip_viewer.html'}"
    )


if __name__ == "__main__":
    main()
