"""The 4 sensor wires down the owner's finger to the palm: side plates, their checks, STLs.

uv run --no-project --with numpy --with scipy --with trimesh --with manifold3d --with shapely --with networkx --with rtree python hardware/cad/finger_wiring/wiring.py

Frame: as the slim tip (origin on the DIP axis, +x thumb side, -y pad, +z tip, mm). Every plate sits on the +x cheek: w = x - 6.5.
Layers: floor 0.3, wires 0.9, gap 0.2, lid 0.6 = 2.0 mm (as the bending rig, ../wire_tray/params.py).
Each bone gets two prints, screwed on together: `base` (0.3 floor + the ring of the joint below) and `top` (roof and walls of the wire
channel + the lid of the joint above). Lay the wires in the top, close it with the base. Ribs in the channel press on the wires, so
they can't creep. Print the base floor down and the top outside down: no supports on a running face.
"""

import json
import math
import sys
import time
from pathlib import Path

import manifold3d as m3
import numpy as np
import shapely.geometry as shp
import tray
import trimesh
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
sys.path.insert(0, str(HERE.parent / "fingertip_slim"))
import slim as S  # noqa: E402

X0 = 6.51  # the cheek (6.5)
FLOOR, WIRE, GAP, LID = 0.3, 0.9, 0.2, 0.6
W1, W2, W3 = FLOOR + WIRE, FLOOR + WIRE + GAP, FLOOR + WIRE + GAP + LID
R_IN, R_OUT = 6.6, 7.2
GROOVE, BAND = 0.75, 2.0  # channel width; half width of the plate beside the wire
RIB, RIB_W, EDGE = (
    0.3,
    0.55,
    0.75,
)  # ribs leave 0.6 for a bundle 0.66 high; radius of the channel's mouths
JOINT = dict(dip=0.0, pip=-28.02, mcp=-62.02)
ABD = -81.02  # sideways axis (along y)
SCREW = dict(
    d=1.6, length=4.0, pilot=1.3, through=1.8, head=3.2, head_h=1.3, recess=3.5, sink=0.8, ear=2.5
)  # M1.6 x 4 self-tapping, pan head
SCREWS = dict(
    tip=[(7.2, 6.05)],
    finger_2=[(4.4, -11.0), (-4.0, -17.0)],
    finger_3=[(4.0, -40.5), (-3.6, -51.0)],
    finger_end=[(4.5, -69.75), (-4.5, -69.75)],
)
# the owner's 2 mm aluminium pins: the tendons slide over them. They go in from -x; the base's floor is their stop on +x
PINS = dict(finger_3=[(-2.0, -36.52), (2.0, -36.52)], finger_end=[(-2.0, -70.52), (2.0, -70.52)])
PIN_D, PIN_L = 2.0, 12.6  # 0.2 short of the finger's side at both ends
ABD_FREE = 13.7  # wire between the two clamps of the sideways joint, which stay 13.4 to 13.5 apart: it bows about 1.2 mm
Y_ABD = 8.1  # it passes this far behind the finger's middle: clear of the palm's ear even if it bows inward
Z_BASE, Z_PALM = -73.6, -88.9  # the two clamps
ARM_R = 1.75  # the bracket behind the sideways joint
HUB_X, HUB_NOTCH_Z = (
    (-28.0, -34.0, -40.0, -46.0),
    29.4,
)  # notches (3 wide, 3 deep) in the hub board's upper edge: the cover sits right on it
RANGE = dict(dip=(-5, 85), pip=(-5, 95), mcp=(-10, 90))
FINGERS = dict(
    index=(-8.5306, 59.9764),
    middle=(-27.5306, 63.9764),
    ring=(-46.5306, 60.9764),
    little=(-65.5306, 52.9764),
)  # as ../palm/params.py


def prism(poly, w0, w1):
    """Outline in (y, z) -> solid between w0 and w1 outside the cheek."""
    r = m3.Manifold()
    for g in getattr(poly, "geoms", [poly]):
        if g.geom_type != "Polygon" or g.area < 1e-6:
            continue
        g = orient(g)
        c = m3.CrossSection([np.array(q.coords)[:-1] for q in (g.exterior, *g.interiors)])
        r += m3.Manifold.extrude(c, w1 - w0).transform(
            np.array([[0, 0, 1, X0 + w0], [1, 0, 0, 0], [0, 1, 0, 0]], float)
        )
    return r


def bezier(p0, a0, p1, a1, n=60):
    """Smooth channel from p0 (heading a0) to p1 (heading a1): the one with the largest bend radius."""
    best = None
    t = np.linspace(0, 1, n)[:, None]
    d = math.dist(p0, p1)
    e = lambda a: np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])  # noqa: E731
    for f in np.linspace(0.15, 0.6, 12):
        for g in np.linspace(0.15, 0.6, 12):
            c = (
                (1 - t) ** 3 * p0
                + 3 * (1 - t) ** 2 * t * (p0 + f * d * e(a0))
                + 3 * (1 - t) * t**2 * (p1 - g * d * e(a1))
                + t**3 * p1
            )
            r = rmin(c)
            if best is None or r > best[0]:
                best = (r, c)
    return best[1]


def rmin(c):
    """Smallest bend radius of a point row (2D or 3D)."""
    c = np.asarray(c, float)
    c = c if c.shape[1] == 3 else np.c_[c, np.zeros(len(c))]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]
    g = np.arange(0, s[-1], 0.25)
    c = np.c_[[np.interp(g, s, v) for v in c.T]].T
    a, b, d = c[:-4], c[2:-2], c[4:]
    ar = np.linalg.norm(np.cross(b - a, d - a), axis=1) / 2
    return float(
        (
            np.linalg.norm(b - a, axis=1)
            * np.linalg.norm(d - b, axis=1)
            * np.linalg.norm(d - a, axis=1)
            / (4 * ar + 1e-9)
        ).min()
    )


def fillet3(pts, r, step=0.15):
    """Straight run through the corners, each rounded to radius r (list or one number)."""
    pts = [np.array(p, float) for p in pts]
    r = [r] * (len(pts) - 2) if np.isscalar(r) else r
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b, c = pts[i - 1], pts[i], pts[i + 1]
        u, v = (a - b) / np.linalg.norm(a - b), (c - b) / np.linalg.norm(c - b)
        th = math.acos(np.clip(u @ v, -1, 1))
        k = r[i - 1] / math.tan(th / 2)
        m = b + (u + v) / np.linalg.norm(u + v) * (r[i - 1] / math.sin(th / 2))
        p, q = b + u * k, b + v * k
        e1 = (p - m) / r[i - 1]
        e2 = (q - m) - ((q - m) @ e1) * e1
        e2 /= np.linalg.norm(e2)
        n = max(3, int(r[i - 1] * (math.pi - th) / step))
        out += [
            m + r[i - 1] * (math.cos(f) * e1 + math.sin(f) * e2)
            for f in np.linspace(0, math.pi - th, n)
        ]
    return np.array([*out, pts[-1]])


def tube(path, r, n=10):
    b = [m3.Manifold.sphere(r, n).translate(tuple(p)) for p in np.asarray(path, float)]
    return m3.Manifold.batch_boolean(
        [m3.Manifold.batch_hull([a, c]) for a, c in zip(b[:-1], b[1:], strict=True)], m3.OpType.Add
    )


def turn(m, q, z):
    """Bend by q degrees (toward the pad) about the joint at height z."""
    return m.translate((0, 0, -z)).rotate((q, 0, 0)).translate((0, 0, z))


disc = lambda z, r: shp.Point(0, z).buffer(r, 48)  # noqa: E731
W_MID = FLOOR + WIRE / 2


def sector(z, a0, a1, r=40):
    t = np.radians(np.linspace(a0, a1, 40))
    return shp.Polygon([(0, z), *zip(r * np.cos(t), z + r * np.sin(t), strict=True)])


def swept(j):
    """Directions (deg) the child's clamp sweeps, with room for its width."""
    c = tray.CHILD_TIP if j == "dip" else tray.CHILD
    a = math.degrees(math.atan2(c[1], c[0]))
    return a + RANGE[j][0] - 26, a + RANGE[j][1] + 26


def ring(j, path):
    """Wall round the wire space, open where the child's clamp sweeps and where the wires leave."""
    z = JOINT[j]
    w = (
        disc(z, R_OUT)
        .difference(disc(z, R_IN))
        .difference(sector(z, *swept(j)))
        .difference(shp.LineString(path).buffer(GROOVE / 2 + 0.15))
    )
    return w.buffer(-0.25).buffer(0.25, 12)


def channel(path, body):
    """The wires' groove in a top: rounded mouths, ribs. -> outline to cut, ribs to leave."""
    ln = shp.LineString(path)
    chan = ln.buffer(GROOVE / 2, 12, cap_style="square")
    walls = body.difference(chan)
    chan = chan.union(
        walls.difference(walls.buffer(-EDGE).buffer(EDGE, 24)).intersection(
            ln.buffer(GROOVE / 2 + EDGE + 0.1)
        )
    )
    inside = [
        d
        for d in np.arange(0, ln.length, 0.1)
        if body.contains(ln.interpolate(d).buffer(GROOVE / 2 + 0.3))
    ]
    a, b = inside[0] + EDGE, inside[-1] - EDGE
    n = max(1, min(3, int((b - a) / 3)))
    ribs = []
    for c in np.linspace(a + 0.75, b - 0.75, n):
        q = [np.array(ln.interpolate(c + e).coords[0]) for e in (-0.75, 0.75)]
        ribs.append(shp.LineString(q).buffer(RIB_W / 2, 8))
    return chan, unary_union(ribs)


def pins(name, r=PIN_D / 2, x0=-PIN_L / 2, x1=PIN_L / 2):
    return prism(shp.MultiPoint(PINS[name]).buffer(r, 24), x0 - X0, x1 - X0)


def plates():
    ear = lambda q: shp.Point(q).buffer(SCREW["ear"], 24)  # noqa: E731
    out, route = {}, {}

    def finish(name, top, base, path, body):
        chan, ribs = channel(path, body)
        if name in PINS:
            base += prism(shp.LineString(PINS[name]).buffer(1.8), 0, FLOOR)
        top = (
            top
            - prism(chan, -1, W1)
            + (prism(ribs, W1 - RIB, W1 + 0.1) if name != "tip" else m3.Manifold())
        )
        for q in SCREWS[name]:
            hole = prism(shp.Point(q).buffer(SCREW["through"] / 2, 24), -1, 9)
            top -= hole + prism(shp.Point(q).buffer(SCREW["recess"] / 2, 24), W3 - SCREW["sink"], 9)
            base -= hole
        out["top_" + name] = top
        if not base.is_empty():
            out["base_" + name] = base
        route[name] = path

    # lid of the DIP, on the tip's bone: the wires come out of the tip's trench at (5.1, 6.45). A lip over the bone's back stops it turning
    c = tray.CHILD_TIP
    path = np.array([(5.1, 7.0), (5.05, 6.4), (4.86, 5.7), c[:2]])
    zone = shp.box(3.0, 3.6, 9.5, 7.15)
    band = (
        shp.LineString(path)
        .buffer(1.5)
        .intersection(zone)
        .union(ear(SCREWS["tip"][0]).intersection(zone))
    )
    band = band.union(shp.Polygon([(4.0, 4.0), (6.4, 4.0), (7.1, 7.1), (4.6, 7.1)])).union(
        shp.box(7.5, 4.9, 9.5, 7.1)
    )
    near = band.difference(disc(0, 6.2))
    top = (
        prism(disc(0, R_OUT), W2, W3)
        + prism(near, FLOOR + GAP, W3)
        + prism(band.difference(disc(0, 7.8)), 0, W3)
    )
    top += S.box(4.3, X0 + 0.5, 8.58, 9.5, 4.9, 7.1)
    finish("tip", top, m3.Manifold(), path, near)

    for name, a, b in (("finger_2", "dip", "pip"), ("finger_3", "pip", "mcp")):
        z0, z1 = JOINT[a], JOINT[b]
        p0, p1 = np.array(tray.PARENT[:2]) + [0, z0], np.array(tray.CHILD[:2]) + [0, z1]
        path = bezier(p0, tray.PARENT[2], p1, tray.CHILD[2])
        ln = shp.LineString(path)
        body = unary_union(
            [
                ln.buffer(BAND, 16),
                *[ear(q) for q in SCREWS[name]],
                *[
                    shp.LineString([q, ln.interpolate(ln.project(shp.Point(q)))]).buffer(1.6)
                    for q in SCREWS[name]
                ],
            ]
        )
        own = body.difference(
            disc(z1, 8.0)
        )  # on this bone's cheek; nearer the joint above it passes over the next bone's tray
        top = (
            prism(own.difference(disc(z0, R_OUT + 0.2)), FLOOR, W3)
            + prism(
                body.difference(disc(z0, 12)).intersection(disc(z1, 9)).difference(disc(z1, 6.2)),
                FLOOR + GAP,
                W3,
            )
            + prism(disc(z1, R_OUT), W2, W3)
        )
        base = prism(own.union(disc(z0, R_OUT)), 0, FLOOR) + prism(ring(a, path), 0, W1)
        finish(
            name, top, base, path, body.difference(disc(z0, R_OUT + 0.2)).difference(disc(z1, 6.2))
        )

    # finger end: tray of the MCP, then round the back to the clamp behind the sideways axis
    p0 = np.array(tray.PARENT[:2]) + [0, JOINT["mcp"]]
    x = X0 + W_MID
    k = math.radians(tray.PARENT[2])
    q1 = p0 + 4.2 * np.array([math.cos(k), math.sin(k)])
    path3 = fillet3(
        [
            (x, *p0),
            (x, *q1),
            (x, Y_ABD + 0.15, q1[1]),
            (0, Y_ABD + 0.15, q1[1]),
            (0, Y_ABD, Z_BASE - 1.2),
        ],
        [1.9, 1.5, 1.5],
    )
    path = np.array([(q[1], q[2]) for q in path3 if q[0] > x - 0.01])
    flat = shp.LineString([p0, q1, (Y_ABD - 1.6, q1[1])])
    body = unary_union(
        [
            flat.buffer(BAND, 16),
            *[ear(q) for q in SCREWS["finger_end"]],
            shp.LineString([SCREWS["finger_end"][0], (4.5, q1[1])]).buffer(2.0),
            shp.LineString([SCREWS["finger_end"][1], (-2.9, -69.8)]).buffer(2.0),
        ]
    )
    full, body = body, body.difference(disc(JOINT["mcp"], R_OUT + 0.2))
    keep = m3.Manifold.batch_hull(
        [
            m3.Manifold.sphere(1.45, 20).translate((q[0], q[1], q[2]))
            for q in ((x - 0.2, Y_ABD - 1.6, q1[1]), (x - 0.2, Y_ABD - 0.1, q1[1]))
        ]
    )
    arm = tube(
        [(x - 0.5, Y_ABD, q1[1]), (1.2, Y_ABD + 0.1, q1[1]), (0, Y_ABD + 0.05, Z_BASE)], ARM_R, 24
    )
    trim = S.box(-20, X0 + W3, -20, 20, -200, 50)
    e = prism(body, FLOOR, W3) + ((keep + arm) ^ trim)
    base = prism(
        full.intersection(shp.box(-20, -200, 5.5, 50)).union(disc(JOINT["mcp"], R_OUT)), 0, FLOOR
    ) + prism(ring("mcp", path), 0, W1)
    e -= prism(shp.box(-20, -200, 5.6, 50), -0.6, FLOOR)
    fe = S.to_mf(S.owner("finger_end"))
    clear = S.union(
        *[fe.translate(q) for q in ((0, 0.15, 0), (0, 0, 0.15), (0, 0, -0.15))]
    ) ^ S.box(-20, X0 - 0.005, -20, 20, -100, -50)  # clear of the owner's part behind the cheek
    clear += S.union(
        *[fe.translate(q) for q in ((0.2, 0, 0), (0.2, 0.2, 0.2), (0.2, -0.2, 0.2))]
    ) ^ S.box(X0 - 0.1, 20, -20, 20, -100, -72.4)  # it widens to 7.5 there
    e -= clear
    # channel: open to the outside on the arm (lay the wires in, a drop of silicone at both ends), covered on the cheek
    pts = path3[path3[:, 1] > Y_ABD - 2.2]
    slot, r = m3.Manifold(), GROOVE / 2 + 0.02
    for a_, b_ in zip(pts[:-1], pts[1:], strict=True):
        o = np.array([0, 3.0, 0]) if a_[0] < X0 - 0.6 else np.array([3.0, 3.0, 0])
        slot += m3.Manifold.batch_hull(
            [m3.Manifold.sphere(r, 10).translate(tuple(v)) for v in (a_, b_, a_ + o, b_ + o)]
        )
    e -= slot
    finish("finger_end", e, base - clear, path, body)
    route["finger_end3"] = path3
    return out, route


def bones():
    """The owner's parts with the pilot holes for the plates' screws."""
    b = {}
    for n in ("finger_2", "finger_3", "finger_end"):
        s = S.to_mf(S.owner(n))
        for y, z in SCREWS[n]:
            s -= S.cyl_x(
                y, z, X0 - (SCREW["length"] - W3 + SCREW["sink"]) - 0.2, X0 + 5, SCREW["pilot"]
            )
        b[n] = s
    b["tip"] = S.to_mf(trimesh.load(S.OUT / "bone.stl"))
    return b


def clip():
    """Holds the wires on the back of a knuckle post, 10 mm below the sideways axis (glued)."""
    y0 = 6.47  # the palm's back face
    s = S.box(-5, 5, y0, Y_ABD + 1.3, Z_PALM - 4.4, Z_PALM + 0.6)
    s -= m3.Manifold.batch_hull(
        [
            m3.Manifold.sphere(0.4, 10).translate(q)
            for q in (
                (0, Y_ABD, Z_PALM + 2),
                (0, Y_ABD, Z_PALM - 7),
                (0, Y_ABD + 3, Z_PALM + 2),
                (0, Y_ABD + 3, Z_PALM - 7),
            )
        ]
    )
    return s


def sample(g, step=0.3):
    """Points on a line or an arc (start, middle, end) of palm/out/routes.json."""
    if "line" in g:
        a, b = np.array(g["line"], float)
        return a + (b - a) * np.linspace(0, 1, max(2, int(math.dist(a, b) / step)))[:, None]
    a, m, b = np.array(g["arc"], float)
    n = np.cross(m - a, b - a)
    n /= np.linalg.norm(n)
    # centre: the same distance from all three, in their plane
    c = np.linalg.solve(
        np.array([m - a, b - a, n]), [(m @ m - a @ a) / 2, (b @ b - a @ a) / 2, n @ a]
    )
    e1 = (a - c) / np.linalg.norm(a - c)
    e2 = np.cross(n, e1)
    end = math.atan2((b - c) @ e2, (b - c) @ e1) % (2 * math.pi)
    t = np.linspace(0, end, max(3, int(end * np.linalg.norm(a - c) / step)))[:, None]
    q = c + np.linalg.norm(a - c) * (np.cos(t) * e1 + np.sin(t) * e2)
    assert np.linalg.norm(q[-1] - b) < 1e-6 and np.linalg.norm(q - m, axis=1).min() < step
    return q


def palm_paths(step=0.5, room=0.38):
    """From each clip through the gap between the knuckles and the back cover to the hub's upper edge: the shortest way that keeps
    `room` from the palm, the cover, the hub and every tendon tube. Points in the palm's frame (V1)."""
    import shapely
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra

    d = HERE.parent / "palm/out"
    solid = [S.to_mf(trimesh.load(d / f"{n}.stl")) for n in ("palm_chassis", "palm_cover_hub")]
    lo, hi = np.array([-76.0, 20.0, 27.0]), np.array([14.0, 38.0, 58.0])
    ax = [np.arange(a, b + 1e-6, step) for a, b in zip(lo, hi, strict=True)]
    gx, gy = np.meshgrid(ax[0], ax[1], indexing="ij")
    free = np.ones([len(a) for a in ax], bool)
    for k, z in enumerate(ax[2]):
        for s in solid:
            for dz in (-0.4, 0, 0.4):
                q = s.slice(float(z + dz)).to_polygons()
                if q:
                    g = shp.Polygon()
                    for c in q:
                        g = g.symmetric_difference(shp.Polygon(c).buffer(0))
                    free[:, :, k] &= ~shapely.contains_xy(g.buffer(room), gx, gy)
    b = [abs(a[:, None] - c).T for a, c in zip(ax, ((-43.0,), (30.4,), (23.4,)), strict=True)]
    hub = (
        (b[0][0][:, None, None] < 20.5)
        & (b[1][0][None, :, None] < 2.5)
        & (b[2][0][None, None, :] < 9.5)
    )  # the hub board
    for x in HUB_X:  # its notches
        hub[abs(ax[0] - x) < 1.1, :, 0:] &= (ax[2] < HUB_NOTCH_Z)[None, None, :]
    free &= ~hub
    from scipy.spatial import cKDTree

    tubes = np.vstack(
        [
            sample(g)
            for q in json.loads((d / "routes.json").read_text())["strands"]
            for g in q["segments"]
        ]
    )
    pts = np.stack(np.meshgrid(*ax, indexing="ij"), -1)
    near = cKDTree(tubes).query(pts.reshape(-1, 3))[0].reshape(free.shape)
    free &= near > 1.0 + 0.33 + 0.35
    idx = np.arange(free.size).reshape(free.shape)
    rows, cols, w = [], [], []
    for o in [
        (1, 0, 0),
        (0, 1, 0),
        (0, 0, 1),
        (1, 1, 0),
        (1, -1, 0),
        (1, 0, 1),
        (1, 0, -1),
        (0, 1, 1),
        (0, 1, -1),
    ]:
        a = tuple(slice(max(0, -q), n - max(0, q)) for q, n in zip(o, free.shape, strict=True))
        c = tuple(slice(max(0, q), n - max(0, -q)) for q, n in zip(o, free.shape, strict=True))
        m = free[a] & free[c]
        (
            rows.append(idx[a][m]),
            cols.append(idx[c][m]),
            w.append(np.full(m.sum(), step * math.sqrt(sum(q * q for q in o)))),
        )
    rows, cols, w = map(np.concatenate, (rows, cols, w))
    graph = coo_matrix((w, (rows, cols)), shape=(free.size,) * 2).tocsr()
    at = lambda p: tuple(int(round(v)) for v in (np.array(p) - lo) / step)  # noqa: E731

    def clear(p, q):
        n = max(2, int(np.linalg.norm(q - p) / 0.2))
        return all(free[at(p + (q - p) * t)] for t in np.linspace(0, 1, n))

    out = {}
    for f, x_hub in zip(FINGERS, HUB_X, strict=True):
        xa, za = FINGERS[f]
        a = np.array([xa, 19.03 + Y_ABD, za - ABD + Z_PALM - 4.6])
        g = np.array([x_hub, 30.0, HUB_NOTCH_Z + 0.5])
        ia, ig = at(a), at(g)
        assert free[ia] and free[ig], (
            f,
            free[ia],
            free[ig],
            [(ax[1][k]) for k in np.flatnonzero(free[ig[0], :, ig[2]])],
        )
        dist, prev = dijkstra(graph, directed=False, indices=idx[ia], return_predecessors=True)
        assert np.isfinite(dist[idx[ig]]), f"{f}: no way in"
        p, k = [], idx[ig]
        while k >= 0:
            p.append(lo + step * np.array(np.unravel_index(k, free.shape)))
            k = prev[k]
        p = [a, *p[::-1][1:-1], g]
        q, i = [p[0]], 0
        while i < len(p) - 1:  # pull it straight
            j = next(j for j in range(len(p) - 1, i, -1) if j == i + 1 or clear(p[i], p[j]))
            q.append(p[j])
            i = j
        c = np.array(q)
        # round it
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]
        t = np.linspace(0, s[-1], int(s[-1] / 0.25))
        c = np.c_[[np.interp(t, s, v) for v in c.T]].T
        for _ in range(60):
            n = c.copy()
            n[1:-1] = 0.5 * c[1:-1] + 0.25 * (c[:-2] + c[2:])
            ok = np.array([free[at(v)] for v in n])
            c[ok] = n[ok]
        out[f] = c
    solid_ = S.union(*solid)
    rep = {
        f: dict(
            length=round(float(np.linalg.norm(np.diff(c, axis=0), axis=1).sum()), 1),
            to_tube=round(float(cKDTree(tubes).query(c)[0].min()) - 1.33, 2),
            in_solid=round((tube(c[::3], 0.33, 8) ^ solid_).volume(), 4),
        )
        for f, c in out.items()
    }
    return out, rep


def checks(pl, bn, route):
    v = lambda a, b: round((a ^ b).volume(), 4)  # noqa: E731
    pl0, pl = pl, {}
    for (
        n,
        q,
    ) in (
        SCREWS.items()
    ):  # what moves with each bone: base, top and the real screw heads, which stand 0.5 proud
        pl["plate_" + n] = (
            pl0["top_" + n]
            + pl0.get("base_" + n, m3.Manifold())
            + prism(
                shp.MultiPoint(q).buffer(SCREW["head"] / 2),
                W3 - SCREW["sink"],
                W3 - SCREW["sink"] + SCREW["head_h"],
            )
        )
    r = dict(one_piece={n: len(m.decompose()) for n, m in pl0.items()})
    order = ["tip", "finger_2", "finger_3", "finger_end"]
    shell = S.union(
        *[
            S.to_mf(trimesh.load(S.OUT / f"{n}.stl"))
            for n in ("shell_pad", "shell_nail", "sleeve", "cap")
        ]
    )
    z = {}
    for n in order:
        if "base_" + n in pl0:
            z[f"{n}: top in base"] = v(pl0["top_" + n], pl0["base_" + n])
        z[f"{n}: plate in its own bone"] = v(pl["plate_" + n], bn[n])
    for q in ((0, 0, 0), (0.3, 0, 0), (0, -0.3, 0), (0, 0.3, 0), (0, 0, -0.3)):
        z[f"tip plate against the moving shell {q}"] = v(shell.translate(q), pl["plate_tip"])
    for i, j in enumerate(JOINT):
        c, p = order[i], order[i + 1]
        a = pl["plate_" + c] + (shell if c == "tip" else m3.Manifold())
        o = max(
            (
                max(
                    v(turn(a, q, JOINT[j]), pl["plate_" + p]),
                    v(turn(a, q, JOINT[j]), bn[p])
                    if c != "tip"
                    else v(turn(pl["plate_tip"], q, 0), bn[p]),
                    v(turn(bn[c], q, JOINT[j]), pl["plate_" + p]),
                ),
                q,
            )
            for q in range(RANGE[j][0], RANGE[j][1] + 1, 5)
        )
        z[f"{j}: plates while bending (worst at {o[1]} deg)"] = o[0]
    r["overlap_mm3"] = z
    # the owner's pins, 0.03 thinner so that touching their own hole does not count
    r_ = PIN_D / 2 - 0.03
    pin = {n: pins(n, r_) for n in PINS}
    w = {}
    for n, m in pin.items():
        screws = prism(
            shp.MultiPoint(SCREWS[n]).buffer(0.8), W3 - SCREW["sink"] - SCREW["length"], W3
        )
        w[f"{n}: in bone, cover, screws"] = v(m, bn[n]) + v(m, pl["plate_" + n]) + v(m, screws)
        w[f"{n}: pushed in from the open side"] = v(
            pins(n, r_, -40), S.union(*bn.values(), *pl.values())
        )
    limit = {}
    for i, j in enumerate(JOINT):
        c, p = order[i], order[i + 1]
        none = m3.Manifold()
        pc, pp = pin.get(c, none), pin.get(p, none)
        o = 0
        for q in range(RANGE[j][0], RANGE[j][1] + 1, 5):  # against our covers
            o = max(
                o,
                v(turn(pl["plate_" + c], q, JOINT[j]), pp),
                v(turn(pc, q, JOINT[j]), pl["plate_" + p]),
            )
        w[f"{j}: covers while bending"] = o
        # the owner's own parts against the pins at full size: the first angle at which they touch
        full = {n: pins(n) for n in PINS}
        hit = [
            q
            for q in range(60, RANGE[j][1] + 1)
            if (turn(bn[c], q, JOINT[j]) ^ full.get(p, none)).volume()
            + (turn(full.get(c, none), q, JOINT[j]) ^ (bn[p] + full.get(p, none))).volume()
            > 1e-3
        ]
        limit[j] = f"touches from {hit[0]} deg" if hit else f"free to {RANGE[j][1]} deg"
    r["pins against the owner's parts"] = limit
    r["pins_mm3"] = w
    # each pin alone, pushed 0.5 to the cover's side, must hit the floor with its whole end (0.29 x area)
    r["pin_stop_share"] = {
        f"{n} {q}": round(
            v(prism(shp.Point(q).buffer(r_, 24), -1, PIN_L / 2 + 0.5 - X0), pl0["base_" + n])
            / ((PIN_L / 2 + 0.5 - X0) * math.pi * r_**2),
            2,
        )
        for n in PINS
        for q in PINS[n]
    }
    # screws: the thinnest wall beside each pilot
    r["screw_wall_mm"] = {}
    for n in order:
        m = S.to_tm(bn[n])
        for y, h in SCREWS[n]:
            k = np.linspace(0, 2 * math.pi, 48, endpoint=False)
            wall = 1.5
            for d in np.arange(0.05, 1.5, 0.05):
                q = np.array(
                    [
                        (X0 - e, y + (0.65 + d) * math.cos(a), h + (0.65 + d) * math.sin(a))
                        for a in k
                        for e in (0.4, 1.2, 2.0, 2.7)
                    ]
                )
                if not m.contains(q).all():
                    wall = round(float(d) - 0.05, 2)
                    break
            r["screw_wall_mm"][f"{n} {y, h}"] = wall
    r["check can fail"] = (
        v(turn(pl["plate_finger_2"].translate((-1, 0, 0)), 40, JOINT["pip"]), pl["plate_finger_3"])
        > 1
    )
    # wires in their trays
    r["wire"] = {}
    for j, c in (("dip", tray.CHILD_TIP), ("pip", tray.CHILD), ("mcp", tray.CHILD)):
        s = [
            q
            for ln in (tray.FREE - 0.7, tray.FREE, tray.FREE + 1.1)
            for q in tray.shapes(c, ln, range(RANGE[j][0], RANGE[j][1] + 1, 5))
        ]
        r["wire"][j] = dict(
            smallest_bend_radius=round(min(q[1] for q in s), 2),
            end_gap=round(max(q[2] for q in s), 3),
            nearest_to_wall=round(R_IN - 0.33 - max(q[3] for q in s), 2),
        )
    r["channel_bend_radius"] = {
        n: round(rmin(p), 2) for n, p in route.items() if n not in ("tip", "finger_end")
    }
    # palm: every finger, turned sideways
    R_ = HERE.parent / "palm/out"
    palm = {n: S.to_mf(trimesh.load(R_ / f"{n}.stl")) for n in ("palm_chassis", "palm_cover_hub")}
    r["palm"] = {}
    for f, (xa, za) in FINGERS.items():
        w = {}
        for n, m in palm.items():
            q = m.translate((-xa, -19.03, -za + ABD))
            for a in (-15, -8, 0, 8, 15):
                e = (
                    pl["plate_finger_end"]
                    .translate((0, 0, -ABD))
                    .rotate((0, a, 0))
                    .translate((0, 0, ABD))
                )
                w[n] = max(w.get(n, 0), v(e, q))
            w[n + ", clip"] = v(clip(), q)
        r["palm"][f] = w
    paths, r["palm_run"] = palm_paths()
    route["palm"] = {f: c.round(2).tolist() for f, c in paths.items()}
    for f, (xa, za) in FINGERS.items():  # the free wire behind the sideways axis
        q = S.union(*palm.values()).translate((-xa, -19.03, -za + ABD))
        o = 0
        for a in np.radians((-15, 0, 15)):
            e = (
                (Z_BASE - 1.2 - ABD) * math.sin(a),
                Y_ABD,
                ABD + (Z_BASE - 1.2 - ABD) * math.cos(a),
            )
            g = np.array([0, Y_ABD, Z_PALM + 0.6])
            o = max(
                o, v(tube([e, (np.array(e) + g) / 2 - [0, 1.25, 0], g], 0.33), q)
            )  # bowed inward
        r["palm"][f]["free wire"] = o
    a = np.radians(np.arange(-15, 16, 5))
    d = -ABD
    g = np.hypot(
        (Z_BASE - 1.2 + d) * np.sin(a), (Z_BASE - 1.2 + d) * np.cos(a) - (Z_PALM + 0.6 + d)
    )
    r["sideways: clamp to clamp_mm"] = [round(float(g.min()), 2), round(float(g.max()), 2)]
    r["PASS"] = r["check can fail"] and max(r["pins_mm3"].values()) < 0.01 and min(r["pin_stop_share"].values()) > 0.95 and min(r["screw_wall_mm"].values()) >= 0.4 and max(z.values()) < 0.01 and set(r["one_piece"].values()) == {1} and all(q["smallest_bend_radius"] > 2.5 and q["end_gap"] < 0.1 for q in r["wire"].values()) and max(x for w in r["palm"].values() for x in w.values()) < 0.01 and all(q["in_solid"] < 0.01 and q["to_tube"] > 0.2 for q in r["palm_run"].values()) and min(r["channel_bend_radius"].values()) > 1.4  # fmt: skip
    return r


if __name__ == "__main__":
    t0 = time.time()
    OUT.mkdir(exist_ok=True)
    pl, route = plates()
    bn = bones()
    for old in OUT.glob("*.stl"):  # all made here
        old.unlink()
    for n, m in {**pl, **{n: m for n, m in bn.items() if n != "tip"}, "clip_palm": clip()}.items():
        S.to_tm(m).export(OUT / f"{n}.stl")
    print(f"built {time.time() - t0:.0f} s")
    r = checks(pl, bn, route)
    ln = lambda c: float(np.linalg.norm(np.diff(np.asarray(c, float), axis=0), axis=1).sum())  # noqa: E731
    run = (
        3 * tray.FREE
        + sum(ln(route[n]) for n in ("tip", "finger_2", "finger_3", "finger_end3"))
        + ABD_FREE
        + 5
    )
    r["wire_length_mm"] = {
        f: dict(path=round(run + q["length"]), cut=math.ceil((run + q["length"] + 45) / 5) * 5)
        for f, q in r["palm_run"].items()
    }
    (OUT / "route.json").write_text(
        json.dumps(
            {
                n: (np.asarray(c).round(3).tolist() if not isinstance(c, dict) else c)
                for n, c in route.items()
            }
        ),
        newline="\n",
    )
    (OUT / "checks.json").write_text(json.dumps(r, indent=1), newline="\n")
    print(json.dumps(r, indent=1), f"{time.time() - t0:.0f} s")
    sys.exit(not r["PASS"])
