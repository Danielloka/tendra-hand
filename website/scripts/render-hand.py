"""Photo-like pictures and films of the hand, with Blender as a Python module (no Blender app needed).

    uv run --with trimesh --with manifold3d python website/scripts/hand-to-glb.py --hd <hd.glb>
    uv run --no-project --python 3.13 --with bpy python website/scripts/render-hand.py <hd.glb> <out folder> <shot> [draft]

Stills are in SHOTS (several: comma between) and use Cycles, 2-4 minutes each on a laptop CPU; `draft` uses EEVEE. The shot
`film` writes the loop in film() as PNG frames to <out>/film/ and skips frames that exist, so it can be stopped and restarted.
State: pose (joint -> degrees), explode 0..1, xray 0..1 (shell turns to glass), cover 0..1 (lifted off), turn (degrees).
"""

import json
import math
import struct
import sys
from pathlib import Path

import bpy
from mathutils import Euler, Matrix, Vector

FINGERS = ("index", "middle", "ring", "little")
RELAXED = {f"{f}_{j}": a for i, f in enumerate(FINGERS) for j, a in (("mcp_flex", 14 + 4 * i), ("pip", 20 + 4 * i))}
RELAXED |= {"index_mcp_abd": 4, "little_mcp_abd": -8, "ring_mcp_abd": -3, "thumb_cmc_rot": -84, "thumb_cmc_flex": 12, "thumb_mcp": 15, "thumb_ip": 15}
OPEN = {f"{f}_{j}": 2 for f in FINGERS for j in ("mcp_flex", "pip")}
OPEN |= {"index_mcp_abd": 11, "middle_mcp_abd": 3, "ring_mcp_abd": -6, "little_mcp_abd": -15, "thumb_cmc_rot": -98, "thumb_cmc_flex": 3}
FIST = {f"{f}_{j}": a for f in FINGERS for j, a in (("mcp_flex", 80), ("pip", 90))} | {"thumb_cmc_rot": -80, "thumb_mcp": 20, "thumb_ip": 50}
PINCH = RELAXED | {"index_mcp_flex": 48, "index_pip": 46, "index_mcp_abd": 0, "thumb_cmc_rot": -62, "thumb_cmc_flex": 24, "thumb_mcp": 22, "thumb_ip": 18}

DARK, LIGHT = (0.030, 0.035, 0.045), (0.80, 0.82, 0.85)
SHOTS = {  # name: size, (sideways, height of the centre, how much is in view) in metres, turn, tilt, backdrop, state
    "studio-arm": ((1200, 1600), (0.0, -0.032, 0.535), -28, 4, LIGHT, {"pose": RELAXED}),
    "studio-main": ((2000, 1125), (0.0, -0.03, 0.36), 150, 5, DARK, {"pose": RELAXED, "roll": 58}),
    "studio-back": ((1600, 1200), (0.0, 0.075, 0.30), 152, 10, LIGHT, {"pose": RELAXED}),
    "studio-glass": ((1200, 1600), (0.0, -0.032, 0.535), -28, 4, DARK, {"pose": RELAXED, "xray": 1}),
    "studio-forearm": ((1600, 1200), (0.0, -0.165, 0.245), 32, 8, DARK, {"pose": RELAXED, "xray": 1}),
    "studio-apart": ((1200, 1600), (0.0, 0.0, 0.62), 146, 5, DARK, {"pose": OPEN, "explode": 1}),
    "studio-fist": ((1600, 1200), (0.0, 0.03, 0.26), -34, 6, LIGHT, {"pose": FIST}),
}


FILM_SECONDS, FPS = 12, 24
ROLL = 58  # wide pictures: the camera leans, so the arm runs across the frame


def film(t: float) -> tuple[tuple, float, float, dict]:
    """The loop: whole hand, shell turns to glass, fingers close and open on their tendons, everything comes apart, back."""
    far, near, apart = Vector((0, -0.03, 0.375)), Vector((0, 0.035, 0.29)), Vector((0, 0.012, 0.50))
    glass = ease((t - 1.4) / 1.2) - ease((t - 6.4) / 0.9)
    out = ease((t - 7.0) / 1.4) - ease((t - 10.2) / 1.3)
    view = far.lerp(near, ease((t - 1.6) / 1.6) - ease((t - 6.0) / 1.2)).lerp(apart, out)
    pose = {}
    for i, f in enumerate((*FINGERS, "thumb")):
        shut = ease((t - 2.9 - 0.16 * i) / 0.75) - ease((t - 4.7 - 0.12 * i) / 0.75)
        wide = ease((t - 5.2) / 0.8) - ease((t - 10.4) / 1.1)
        p = mix(mix(RELAXED, OPEN, wide), FIST, shut)
        pose |= {k: v for k, v in p.items() if k.startswith(f)}
    # One full turn from the back and its cover: slow while the fingers move, so the palm side is in view; the back again when it is apart.
    turn = 150 + 230 * ease(t / 3.0) - 40 * ease((t - 2.6) / 3.4) + 150 * ease((t - 5.8) / 3.0) + 20 * ease((t - 8.6) / 3.4)
    return tuple(view), turn, 5, {"pose": pose, "xray": glass, "explode": out}


def read_glb(path: Path) -> dict:
    raw = path.read_bytes()
    return json.loads(raw[20 : 20 + struct.unpack_from("<I", raw, 12)[0]])


def ease(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3 - 2 * x)


def mix(a: dict, b: dict, t: float) -> dict:
    return {k: a.get(k, 0) * (1 - t) + b.get(k, 0) * t for k in {*a, *b}}


class Hand:
    def __init__(self, glb: Path) -> None:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.scene = bpy.context.scene
        bpy.ops.import_scene.gltf(filepath=str(glb))
        self.ob = {o.name: o for o in bpy.data.objects}
        doc = read_glb(glb)
        self.explode = {n["name"]: n["extras"]["explode"] for n in doc["nodes"] if "explode" in n.get("extras", {})}
        self.strands = next(n["extras"]["strands"] for n in doc["nodes"] if n["name"] == "arm")
        self.rest = {n: o.matrix_basis.copy() for n, o in self.ob.items()}
        self.turn = bpy.data.objects.new("turn", None)
        self.scene.collection.objects.link(self.turn)
        self.ob["arm"].parent = self.turn
        self.materials()
        self.cords = []
        for s in self.strands:
            c = bpy.data.curves.new("cord", "CURVE")
            c.dimensions, c.bevel_depth, c.bevel_resolution, c.resolution_u = "3D", 0.00032, 2, 8
            c.materials.append(bpy.data.materials["cord"])
            o = bpy.data.objects.new("cord", c)
            self.scene.collection.objects.link(o)
            self.cords.append(o)

    # ---- looks
    def materials(self) -> None:
        looks = {  # base colour, roughness, metallic, coat
            "shell": ((0.80, 0.81, 0.83), 0.46, 0, 0), "cover": ((0.80, 0.81, 0.83), 0.38, 0, 0), "tip": ((0.012, 0.013, 0.016), 0.55, 0, 0),
            "motor": ((0.012, 0.012, 0.014), 0.38, 0, 0.2), "spool": ((0.11, 0.115, 0.13), 0.35, 0, 0),
        }  # fmt: skip
        for name, (colour, rough, metal, coat) in looks.items():
            b = self.bsdf(name)
            b.inputs["Base Color"].default_value = (*colour, 1)
            b.inputs["Roughness"].default_value, b.inputs["Metallic"].default_value, b.inputs["Coat Weight"].default_value = rough, metal, coat
        for name, size, depth in (("shell", 2600, 0.05), ("cover", 2600, 0.04), ("tip", 1800, 0.08)):  # fine grain of a printed / cast surface
            t = bpy.data.materials[name].node_tree
            noise, bump, co = (t.nodes.new(k) for k in ("ShaderNodeTexNoise", "ShaderNodeBump", "ShaderNodeTexCoord"))
            noise.inputs["Scale"].default_value, bump.inputs["Strength"].default_value, bump.inputs["Distance"].default_value = size, depth, 0.0002
            t.links.new(co.outputs["Object"], noise.inputs["Vector"])
            t.links.new(noise.outputs["Fac"], bump.inputs["Height"])
            t.links.new(bump.outputs["Normal"], self.bsdf(name).inputs["Normal"])
        cord = bpy.data.materials.new("cord")
        cord.use_nodes = True
        b = self.bsdf("cord")
        b.inputs["Base Color"].default_value, b.inputs["Roughness"].default_value = (0.0, 0.10, 0.62, 1), 0.45
        self.glassy("tube", (0.86, 0.92, 1.0), 0.30, 0.85)
        self.ghost = self.bodies("shell", "cover")

    @staticmethod
    def bsdf(name: str):
        return next(n for n in bpy.data.materials[name].node_tree.nodes if n.type == "BSDF_PRINCIPLED")

    @staticmethod
    def glassy(name: str, colour, low: float, high: float):
        """See-through in the middle, solid at the edges: cheap glass that renders without noise. Returns the mix node."""
        m = bpy.data.materials[name]
        m.surface_render_method = "BLENDED" if name == "tube" else "DITHERED"
        t = m.node_tree
        b = Hand.bsdf(name)
        b.inputs["Base Color"].default_value = (*colour, 1)
        face, ramp = t.nodes.new("ShaderNodeLayerWeight"), t.nodes.new("ShaderNodeMapRange")
        face.inputs["Blend"].default_value = 0.35
        ramp.inputs["To Min"].default_value, ramp.inputs["To Max"].default_value = low, high
        t.links.new(face.outputs["Facing"], ramp.inputs["Value"])
        t.links.new(ramp.outputs["Result"], b.inputs["Alpha"])
        return ramp

    def bodies(self, *names: str):
        """Copies of the shell materials for the parts that turn to glass (arm, wrist, palm, cover), fingers stay solid."""
        ramps = []
        for name in names:
            m = bpy.data.materials[name].copy()
            m.name = f"{name}_ghost"
            for o in ("forearm", "wrist_link", "palm", "palm_cover"):
                data = self.ob[o].data
                if data.materials[0].name == name:
                    data.materials[0] = m
            ramps.append(self.glassy(m.name, (0.80, 0.81, 0.83), 1, 1))
        return ramps

    # ---- state
    def set(self, pose=RELAXED, explode=0.0, xray=0.0, cover=0.0, hide_cover=False) -> None:
        for name, e in self.explode.items():
            k = explode
            if name == "palm_cover":
                k = max(explode, cover)
            m = self.rest[name].copy()
            m.translation += Vector((e[0], -e[2], e[1])) * k
            self.ob[name].matrix_basis = m
        for finger in ("thumb", *FINGERS):
            chain = ("cmc_rot", "cmc_flex", "mcp", "ip") if finger == "thumb" else ("mcp_abd", "mcp_flex", "pip", "dip")
            for j in chain:
                a = 0.75 * pose.get(f"{finger}_pip", 0) if j == "dip" else pose.get(f"{finger}_{j}", 0)
                o = self.ob[f"{finger}_{j}"]
                o.matrix_basis = o.matrix_basis @ Matrix.Rotation(math.radians(a), 4, "X") if f"{finger}_{j}" in self.explode else self.rest[o.name] @ Matrix.Rotation(math.radians(a), 4, "X")
        self.ob["palm_cover"].hide_render = hide_cover
        for r in self.ghost:
            r.inputs["To Min"].default_value, r.inputs["To Max"].default_value = 1 - 0.98 * xray, 1 - 0.6 * xray
        bpy.context.view_layer.update()
        self.lay_cords()

    def lay_cords(self) -> None:
        for s, o in zip(self.strands, self.cords, strict=True):
            pts = [(("arm", "arm", "wrist_link", "hand", "hand")[i], Vector((p[0], -p[2], p[1]))) for i, p in enumerate(s["points"])]
            finger = s["joint"].split("_")[0]
            chain = ("cmc_rot", "cmc_flex", "mcp", "ip") if finger == "thumb" else ("mcp_abd", "mcp_flex", "pip")
            last = s["joint"].removeprefix(f"{finger}_").replace("mcp_flex", "mcp") if finger == "thumb" else s["joint"].removeprefix(f"{finger}_")
            sign = -1 if s["side"] == "flex" else 1  # local -Y in Blender = glTF +Z = palm side
            for j in chain:
                end = j == last
                pts.append((f"{finger}_{j}", Vector((0, sign * ((0.006 if end else 0.0022) * (0.45 if finger == "thumb" else 1)), 0))))
                if end:
                    pts.append((f"{finger}_{j}", Vector((0, sign * 0.0042, 0.0043))))
                    break
            world = [self.ob[n].matrix_world @ p for n, p in pts]
            curve = o.data
            curve.splines.clear()
            sp = curve.splines.new("NURBS")
            sp.points.add(len(world) - 1)
            for q, w in zip(sp.points, world, strict=True):
                q.co = (*w, 1)
            sp.order_u, sp.use_endpoint_u = 3, True

    # ---- studio
    def studio(self, size, view, turn, tilt, colour=DARK) -> None:
        sc, dark = self.scene, sum(colour) < 1
        sc.render.resolution_x, sc.render.resolution_y = size
        _x, h, _tall = view
        cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
        cam.data.lens, cam.data.sensor_fit = 100, "VERTICAL"
        cam.data.sensor_height = 24
        self.cam = cam
        sc.collection.objects.link(cam)
        sc.camera = cam
        self.view(view, turn, tilt)
        w = sc.world = bpy.data.worlds.new("world")
        w.use_nodes = True
        t = w.node_tree
        bg = next(n for n in t.nodes if n.type == "BACKGROUND")
        bg.inputs["Color"].default_value, bg.inputs["Strength"].default_value = (0.6, 0.75, 1, 1), 0.10 if dark else 0.28
        # A plain backdrop with a soft pool of light; seen by the camera only.
        back, paths, mixer = t.nodes.new("ShaderNodeBackground"), t.nodes.new("ShaderNodeLightPath"), t.nodes.new("ShaderNodeMixShader")
        co, sub, length, ramp = (t.nodes.new(k) for k in ("ShaderNodeTexCoord", "ShaderNodeVectorMath", "ShaderNodeVectorMath", "ShaderNodeValToRGB"))
        sub.operation, length.operation = "SUBTRACT", "LENGTH"
        sub.inputs[1].default_value = (0.5, 0.52, 0)
        t.links.new(co.outputs["Window"], sub.inputs[0])
        t.links.new(sub.outputs[0], length.inputs[0])
        t.links.new(length.outputs["Value"], ramp.inputs["Fac"])
        ramp.color_ramp.elements[0].color = (*[c * (2.6 if dark else 1.0) for c in colour], 1)
        ramp.color_ramp.elements[1].position = 0.75
        ramp.color_ramp.elements[1].color = (*[c * (0.35 if dark else 0.6) for c in colour], 1)
        t.links.new(ramp.outputs["Color"], back.inputs["Color"])
        t.links.new(paths.outputs["Is Camera Ray"], mixer.inputs["Fac"])
        out = next(n for n in t.nodes if n.type == "OUTPUT_WORLD")
        t.links.new(bg.outputs[0], mixer.inputs[1])
        t.links.new(back.outputs[0], mixer.inputs[2])
        t.links.new(mixer.outputs[0], out.inputs[0])
        for name, power, wide, tall_, at, c in (
            ("key", 9, 0.5, 0.9, (-0.75, -0.75, 0.55), (1, 0.97, 0.93)),
            ("rim", 24, 0.18, 1.1, (0.75, 0.55, 0.2), (0.55, 0.74, 1)),
            ("rim2", 14, 0.18, 1.1, (-0.75, 0.6, 0.0), (0.85, 0.92, 1)),
            ("fill", 0.9 if dark else 1.8, 0.9, 0.9, (0.8, -0.9, -0.1), (0.9, 0.95, 1)),
        ):
            light = bpy.data.lights.new(name, "AREA")
            light.shape, light.size, light.size_y, light.energy, light.color = "RECTANGLE", wide, tall_, power, c
            o = bpy.data.objects.new(name, light)
            o.location = Vector(at)
            o.rotation_euler = (Vector((0, 0, h)) - o.location).to_track_quat("-Z", "Y").to_euler()
            sc.collection.objects.link(o)
        sc.view_settings.view_transform = "AgX"
        sc.view_settings.look = "AgX - Medium High Contrast"
        sc.view_settings.exposure = 0.55 if dark else 0.2

    def view(self, view, turn: float, tilt: float, roll: float = 0) -> None:
        x, h, tall = view
        d = tall / 24 * 100
        t = math.radians(tilt)
        self.cam.location = (x, -d * math.cos(t), h + d * math.sin(t))
        self.cam.rotation_euler = (Euler((math.pi / 2 - t, 0, 0)).to_matrix() @ Matrix.Rotation(math.radians(roll), 3, "Z")).to_euler()
        self.turn.rotation_euler = (0, 0, math.radians(turn))
        bpy.context.view_layer.update()

    def engine(self, draft: bool, samples: int) -> None:
        r = self.scene.render
        if draft:
            r.engine = "BLENDER_EEVEE"
            self.scene.eevee.taa_render_samples = samples
            self.scene.eevee.use_raytracing = True
        else:
            r.engine = "CYCLES"
            c = self.scene.cycles
            c.device, c.samples, c.use_denoising, c.denoiser = "CPU", samples, True, "OPENIMAGEDENOISE"
            c.adaptive_threshold, c.transparent_max_bounces, c.max_bounces = 0.03, 24, 6
        r.image_settings.file_format = "PNG"


def main() -> None:
    glb, out, name = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
    draft = "draft" in sys.argv
    hand = Hand(glb)
    if name == "film":
        size = (1600, 900)
        hand.studio(size, *film(0)[:3], DARK)
        hand.engine(True, 56)
        (out / "film").mkdir(parents=True, exist_ok=True)
        only = [int(a) for a in sys.argv[4:] if a.isdigit()]  # some frames, to look at first
        for i in only or range(FILM_SECONDS * FPS):
            path = out / "film" / f"{i:04d}.png"
            if path.exists() and not only:
                continue
            view, turn, tilt, state = film(i / FPS)
            hand.view(view, turn, tilt, ROLL)
            hand.set(**state)
            hand.scene.render.filepath = str(path)
            bpy.ops.render.render(write_still=True)
        return
    for shot in name.split(","):
        size, view, turn, tilt, colour, state = SHOTS[shot]
        for o in [o for o in hand.scene.collection.objects if o.type in ("CAMERA", "LIGHT")]:
            bpy.data.objects.remove(o)
        hand.studio(size, view, turn, tilt, colour)
        hand.view(view, turn, tilt, state.get("roll", 0))
        hand.set(**{k: v for k, v in state.items() if k != "roll"})
        hand.engine(draft, 24 if draft else 96)
        hand.scene.render.resolution_percentage = 45 if draft else 100
        hand.scene.render.filepath = str(out / f"{shot}.png")
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
