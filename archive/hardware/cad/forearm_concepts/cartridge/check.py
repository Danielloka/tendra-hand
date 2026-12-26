"""Clash check (closed), take-out path (clash and tendon slack), driver access, assembly STEP and mesh for the picture."""
import json, sys, time
from cad import *

def load(n):
    return cq.importers.importStep(str(HERE / "out" / "parts" / f"{n}.step")).val().translate(V(*[-c for c in P.W]))

def bb(a): b = a.BoundingBox(); return (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)
def vol(a, b, A=None, B=None):
    A = A or bb(a); B = B or bb(b)
    if any(A[2 * i] > B[2 * i + 1] or B[2 * i] > A[2 * i + 1] for i in range(3)): return 0.0
    return a.intersect(b).Volume()

PRN = ["frame_back", "frame_palm", "cover_back", "cover_palm", "neck", "cap"]

def wrist():
    d = HERE.parents[1] / "wrist" / "out"; out = {}
    for n in ("forearm_top", "module_R", "module_L"):
        out["w_" + n] = cq.importers.importStep(str(d / f"{n}.step")).val().translate(V(*[-c for c in P.W]))
    for sx in (-1, 1):
        s = box(sx * 8.21, sx * 31.21, -6, 6, SM - 27.5, SM).fuse(box(sx * 3.7, sx * 35.7, -6, 6, SM - 7, SM - 5.5))
        out[f"w_servo_{sx}"] = s
    return out

def motion(f, dy, dz, phi):
    """Cartridge taken out: turn phi about the comb (0, -68), then shift (outward dy, up dz)."""
    return cq.Location(V(0, f * dy, dz)) * cq.Location(V(0, 0, -68), V(1, 0, 0), phi * f) * cq.Location(V(0, 0, 68))

def loops(f, dy, dz, phi):
    a = math.radians(phi); o = {}
    for s in STR:
        if SV[s["servo"]]["face"] != f: continue
        q, c = s["path"][-2], s["path"][-1]; y, z = q[1] * f, q[2] + 68
        q2 = np.array([q[0], f * (y * math.cos(a) - z * math.sin(a) + dy), -68 + y * math.sin(a) + z * math.cos(a) + dz])
        o.setdefault(s["servo"], []).append(np.linalg.norm(q - c) - np.linalg.norm(q2 - c))
    v = np.array([sum(x) for x in o.values()]); return v.min(), v.mean()

if __name__ == "__main__":
    t0 = time.time(); mode = sys.argv[1]
    PR = {n: load(n) for n in PRN}
    if mode == "key":  # tension key and tab screws: straight access
        for i, s in enumerate(SV):
            k = lcyl(s, 0, 0, P.SPOOL_TOP + .1, 60, 4.8); n = "cover_back" if s["face"] > 0 else "cover_palm"
            edge = PR[n].intersect(lcyl(s, 0, 0, 15, 60, 5.6)).Volume(); fr = PR["frame_back" if s["face"] > 0 else "frame_palm"]
            scr = [round(vol(lcyl(s, x, y, -90, -7.1, 2.2), fr), 2) for x in P.HLS_HOLE_X for y in (-3.25, 3.25)]
            print(i, "key hits cover", round(vol(k, PR[n]), 3), "cover ring round the key mm3", round(edge, 1), "driver (cartridge out) hits frame", scr)
    if mode == "area":
        for z in (-75, -90, -110, -125):
            for n, zz in (("neck", z),):
                q = PR[n].intersect(box(-60, 60, -60, 60, z, z + .1)); print(n, z, "section mm2", round(q.Volume() / .1, 1))
        for z in (-133, -140, -160, -174, -200, -230, -250):
            q = PR["frame_back"].intersect(box(-60, 60, -60, 60, z, z + .1)); r = q.intersect(box(-29.6, 29.6, -60, 60, -300, 0)); rv = sum(x.Volume() for x in r.Solids())
            print("frame_back", z, "section mm2", round(q.Volume() / .1, 1), "of which plate", round(rv / .1, 1))
    if mode == "clash":
        B = bought(); Wd = wrist(); bad = {}; allp = {**PR, **B, **Wd}; box_ = {k: bb(v) for k, v in allp.items()}
        for k, v in allp.items():
            for n in PRN + list(Wd) + [q for q in B if q[:3] in ("ser", "hub", "ten", "hor")]:
                if n == k or (n in allp and k in PRN and PRN.index(k) > (PRN.index(n) if n in PRN else -1)): continue
                if k.startswith("w_") and n.startswith("w_"): continue
                if k.startswith("eye") and not (n in Wd): continue
                own = k[-2:] == n[-2:] and k[:3] in ("ser", "hub", "ten", "hor", "tip", "spa") and n[:3] in ("ser", "hub", "ten", "hor")
                if own: continue
                if k.startswith("strand") and n[:3] in ("hub", "ten"):
                    a = next(a for a in STR if a["name"] == k[7:])
                    if n[-2:] == f"{a['servo']:02d}": continue
                x = vol(v, allp[n], box_[k], box_[n])
                if x > .02: bad["|".join(sorted((k, n)))] = round(x, 2)
        print("clashes", json.dumps(bad, indent=0)); (HERE / "out" / "clash.json").write_text(json.dumps(bad, indent=1))
        print(round(time.time() - t0), "s")
    if mode == "towers":  # stress at the foot of each lane tower, 118 N strand
        w = []
        for f, n in ((1, "frame_back"), (-1, "frame_palm")):
            for a in STR:
                if SV[a["servo"]]["face"] != f: continue
                p = a["path"]
                for j, (q, d, k) in enumerate(guides(a)):
                    if k not in ("lane", "corner"): continue
                    F = 118 * (unit(p[j + 2] - q) - unit(q - p[j])) if j + 2 < len(p) else None
                    y0 = 20.3 if k == "lane" else None
                    if k == "corner":
                        sl = PR[n].intersect(box(q[0] - 7, q[0] + 7, 0, f * 40, -126.2, -126.1)); arm = q[2] + 126.2; ax = 1
                    else:
                        sl = PR[n].intersect(box(q[0] - 3.5, q[0] + 3.5, f * y0, f * (y0 + .1), q[2] - 3.3, q[2] + 2.5)); arm = abs(q[1]) - y0; ax = 2
                    S_ = sl.Solids()
                    if not S_ or arm <= 0: w.append((a["name"], k, "short", round(arm, 1))); continue
                    s0 = max(S_, key=lambda t: t.Volume()); b_ = bb(s0); hx = b_[1] - b_[0]; ho = (b_[5] - b_[4]) if ax == 2 else (b_[3] - b_[2])
                    A = s0.Volume() / .1; sg = abs(F[0]) * arm / (A * hx / 6) + abs(F[2 if ax == 2 else 1]) * arm / (A * ho / 6)
                    w.append((a["name"], k, "F", round(float(np.linalg.norm(F))), "arm", round(float(arm), 1), "MPa", round(float(sg))))
        for q in sorted(w, key=lambda t: -t[-1] if len(t) > 4 else 0): print(q)
        for f, n in ((1, "back"), (-1, "palm")):  # cover off along the spool axes
            o = {k: v for k, v in {**{x: PR[x] for x in PRN if "cover" not in x}, **wrist(), **{k: v for k, v in bought().items() if k[:3] in ("ten", "hub", "hor")}}.items()}
            for d in (.5, 5, 12):
                e = [s for s in SV if s["face"] == f][0]["ez"] * d; m = PR["cover_" + n].translate(V(*map(float, e)))
                h = {k: round(vol(m, v), 2) for k, v in o.items()}; print("cover", n, d, {k: v for k, v in h.items() if v > .02}, flush=True)
    if mode == "swing":
        F0 = int(sys.argv[2]) if len(sys.argv) > 2 else 1
        B = bought(); Wd = wrist()
        own = {f: [PR["frame_back" if f > 0 else "frame_palm"]] + [v for k, v in B.items() if k[:3] in ("ser", "hub", "ten") and SV[int(k[-2:])]["face"] == f] for f in (1, -1)}
        fixed = {"neck": PR["neck"], **Wd}
        for i, v in enumerate(own[-F0]): fixed[f"other_{i}"] = v
        fb = {k: bb(v) for k, v in fixed.items()}
        path = [(3, 3 * math.tan(math.radians(SEAT_DEG)), 0), (6, 6 * math.tan(math.radians(SEAT_DEG)), 0), (9.5, 9.5 * math.tan(math.radians(SEAT_DEG)), 0)]
        for phi in (5, 10, 20, 30, 45, 60, 75):
            g = [(abs(y - 9.5) * .3 + abs(z - 4), y, z, phi) for y in np.arange(0, 16, .5) for z in np.arange(0, 16, .5) if loops(1, y, z, phi)[0] > .3]
            if g: path.append(min(g)[1:])
            else: print(phi, "no slack position")
        for dy, dz, phi in path:
            L = motion(F0, dy, dz, phi); hit = {}
            for i, v in enumerate(own[F0]):
                m = v.moved(L); mb = bb(m)
                for n, w in fixed.items():
                    x = vol(m, w, mb, fb[n])
                    if x > .02: hit[f"{'frame' if i == 0 else i}|{n}"] = (round(x, 1), [[round(e, 1) for e in bb(q)] for q in m.intersect(w).Solids()][:3])
            print((dy, dz, phi), "slack per loop min/mean", [round(float(q), 1) for q in loops(1, dy, dz, phi)], "palm", [round(float(q), 1) for q in loops(-1, dy, dz, phi)], "hits", hit, round(time.time() - t0), "s", flush=True)
    if mode == "asm":
        B = bought(); A = cq.Assembly(name="cartridge_forearm"); W0 = cq.Location(V(*P.W))
        col = {"frame": (.22, .23, .25), "cover": (.93, .93, .94), "neck": (.3, .31, .34), "cap": (.22, .23, .25), "servo": (.1, .1, .11), "horn": (.75, .75, .77), "hub": (.55, .57, .6), "tensioner": (.0, .4, .8), "tipbrg": (.8, .8, .82), "strand": (.95, .6, .1), "eye": (.85, .85, .88), "spacer": (.4, .4, .4)}
        for k, v in {**PR, **B}.items(): A.add(v, name=k, loc=W0, color=cq.Color(*col[k.split("_")[0]]))
        A.export(str(HERE / "out" / "assembly.step")); print("assembly", round(time.time() - t0), "s", flush=True)
    if mode == "png":
        from vtkmodules.vtkRenderingCore import vtkActor, vtkPolyDataMapper, vtkRenderer, vtkRenderWindow, vtkWindowToImageFilter, vtkLight
        from vtkmodules.vtkIOImage import vtkPNGWriter
        import vtkmodules.vtkRenderingOpenGL2  # noqa: F401
        B = bought(); Wd = wrist()
        col = {"frame": (.30, .32, .36), "cover": (.93, .93, .94), "neck": (.42, .44, .48), "cap": (.25, .26, .29), "servo": (.10, .10, .12), "horn": (.75, .75, .77), "hub": (.62, .64, .68), "tensioner": (0, .4, .8), "tipbrg": (.8, .8, .82), "strand": (.98, .55, .05), "eye": (.9, .9, .92), "spacer": (.5, .5, .5), "w": (.80, .81, .84)}
        cache = {}
        def scene(name, keep, move, cam, up=(0, 0, 1), zoom=1.0, size=(1100, 1300)):
            r = vtkRenderer(); r.SetBackground(1, 1, 1); w = vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetMultiSamples(8); w.SetSize(*size); w.AddRenderer(r)
            for k, v in {**PR, **B, **Wd}.items():
                if not keep(k): continue
                if k not in cache: cache[k] = v.toVtkPolyData(.015, .1, True) if 'cover' in k else v.toVtkPolyData(.08, .25, True)
                L = move(k); pd = cache[k] if L is None else v.moved(L).toVtkPolyData(.08, .25, True)
                m = vtkPolyDataMapper(); m.SetInputData(pd); m.ScalarVisibilityOff(); a = vtkActor(); a.SetMapper(m); p = a.GetProperty()
                p.SetColor(*col[k.split("_")[0]]); p.SetAmbient(.25); p.SetDiffuse(.75); p.SetSpecular(.2); p.SetSpecularPower(20); r.AddActor(a)
            c = r.GetActiveCamera(); r.ResetCamera(); fp = c.GetFocalPoint(); c.SetPosition(*[fp[i] + cam[i] for i in range(3)]); c.SetViewUp(*up); c.SetViewAngle(18); r.ResetCamera(); c.Zoom(zoom); r.ResetCameraClippingRange(); w.Render()
            f_ = vtkWindowToImageFilter(); f_.SetInput(w); f_.Update(); q = vtkPNGWriter(); q.SetFileName(str(HERE / "out" / name)); q.SetInputConnection(f_.GetOutputPort()); q.Write(); print(name, round(time.time() - t0), "s", flush=True)
        face = lambda k: (SV[int(k[-2:])]["face"] if k[:3] in ("ser", "hub", "ten", "hor", "tip", "spa") else next((SV[a["servo"]]["face"] for a in STR if a["name"] in k), 0) if k[:3] in ("str", "eye") else 1 if "back" in k else -1 if "palm" in k else 0)
        scene("closed.png", lambda k: k[:3] not in ("str", "eye"), lambda k: None, (260, 420, 130))
        scene("open_covers.png", lambda k: "cover" not in k, lambda k: None, (200, 460, 110))
        L = {f: motion(f, 2.5 if f > 0 else 2.5, 4, 30) for f in (1, -1)}
        def st_open(k): return "cover" not in k and "cap" not in k and k[:7] != "strand_" and "_comb" not in k
        for f in (1, -1):  # strands of the open pose: the comb end stays put
            for a in STR:
                if SV[a["servo"]]["face"] == f:
                    p = a["path"].copy(); T_ = L[f].wrapped.Transformation()
                    for i in range(len(p) - 1):
                        q = V(*map(float, p[i])).toPnt().Transformed(T_); p[i] = (q.X(), q.Y(), q.Z())
                    B["strand2_" + a["name"]] = cq.Compound.makeCompound([rod(p[i], p[i + 1], .35) for i in range(len(p) - 1)])
        col["strand2"] = col["strand"]
        scene("open_book.png", lambda k: st_open(k) or k.startswith("strand2"), lambda k: L.get(face(k)) if not k.startswith("strand2") and "comb" not in k else None, (520, 120, 60), size=(1300, 1100))
