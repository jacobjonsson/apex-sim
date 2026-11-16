"""AV-21 as a crewed modern hybrid formula car: a Cycles render (APE-197).

The sim's AV-21 (data/cars/av21.toml) is the Indy Autonomous Challenge's
driverless Dallara. This builds a car on its dimensions styled after a
Super Formula SF23 instead: a long low nose on the front wing's main
plane, endplates curling outward, slim sidepods with a deep undercut and
winglets, turning vanes, rear wing endplates running down to the
diffuser, natural flax-fibre panels showing low on the sidepods and engine
cover (the SF23's "hybrid" flax/carbon bodywork), halo and driver; plus
the cues of a hybrid power unit (status lights, high-voltage warnings, an
orange HV cable to the motor-generator). Original design and livery
(invented names, no real logos or team colours).

    wheelbase 2.9718 m, 43.5 % front weight, track 1.639 m / 1.524 m
    tires 0.30 m radius (tread 0.25 m front, 0.30 m rear) on 15 in rims

Run headless:

    blender -b --factory-startup -P tools/blender/av21_render.py -- [--quick] [--out DIR]
        [--view front34|rear34|side|top] [--scene track|studio] [--sun DEG] [--exposure EV]

Writes DIR/av21_<scene>_<view>.png and DIR/av21_<scene>.blend (DIR
defaults to out/blender). With `--export [--model FILE] [--quick]` it
renders nothing and writes the game model instead (APE-192,
tools/blender/game_model.py): data/cars/models/av21.glb, which
data/cars/av21.toml's `[visual] model` names. The track scene needs the HDRI and asphalt scan
in data/raw (tools/blender/kit.py, track_scene). Axes as the sim
(docs/CONVENTIONS.md): x forward, y left, z up, metres; origin on the
ground under the CG.
"""

import bmesh
import bpy
import math
import os
import sys
from mathutils import Euler, Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kit  # noqa: E402
from kit import *  # noqa: E402,F401,F403  (loft, tube, material, decal, ...)

ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
QUICK = "--quick" in ARGS


def arg(name, default):
    return ARGS[ARGS.index(name) + 1] if name in ARGS else default


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.abspath(arg("--out", os.path.join(REPO, "out", "blender")))
VIEW = arg("--view", "front34")
SCENE = arg("--scene", "track")
EXPOSURE = float(arg("--exposure", "0.0"))
SUN_DEG = float(arg("--sun", "75"))

for ob in list(bpy.data.objects):
    bpy.data.objects.remove(ob)

# --------------------------------------------------------------- dimensions

WHEELBASE = 2.9718
WEIGHT_FRONT = 0.4352
AXLE_X = [WHEELBASE * (1.0 - WEIGHT_FRONT), -WHEELBASE * WEIGHT_FRONT]  # 1.678, -1.293
TRACK = [1.639, 1.524]
INCH = 0.0254
TIRE = [dict(radius=0.30, tread=0.25, section=0.275), dict(radius=0.30, tread=0.30, section=0.33)]
LOADED = [0.293, 0.292]
RIM_R = 15.0 * INCH / 2
RIM_HALF_W = [0.118, 0.145]
CAMBER = [math.radians(-2.5), math.radians(-1.5)]
STEER = math.radians(6.0)

# -------------------------------------------------------------- materials

WHITE = (0.78, 0.79, 0.80)
LIME = (0.40, 0.79, 0.025)
GRAPHITE = (0.018, 0.019, 0.021)

# Body paint: pearl white over bare carbon low down, a lime band sweeping
# up the sidepod and engine cover, a lime nose tip; clear over all of it.
PAINT = material("paint", WHITE, rough=0.3, coat=1.0, coat_rough=0.02)


def paint_nodes(m, flax=False):
    """`flax`: the low panels are natural flax fibre (woven, golden) up to
    0.30 m, else bare carbon below a line rising toward the back."""
    g = Nodes(m)
    p = principled(m)
    tc = g.add("ShaderNodeTexCoord")
    sep = g.add("ShaderNodeSeparateXYZ")
    g.l.new(tc.outputs["Object"], sep.inputs[0])
    x, y, z = sep.outputs
    # Lime band: between two lines leaning back, x + 0.9 z in a window.
    lean = g.math("ADD", x, g.math("MULTIPLY", z, 0.9))
    band = g.math("MULTIPLY", g.math("GREATER_THAN", lean, -0.62), g.math("LESS_THAN", lean, -0.22))
    tip = g.math("GREATER_THAN", x, 2.52)
    lime = g.math("MAXIMUM", band, tip)
    # Bare carbon below a line rising toward the back.
    if flax:
        carbon = g.math("LESS_THAN", z, 0.30)
        # Basket weave: a checker picks warp or weft, each a band of
        # fibres; noise for the fibres' unevenness.
        ck = g.add("ShaderNodeTexChecker", Scale=160.0, Color1=(0.34, 0.22, 0.095, 1), Color2=(0.22, 0.135, 0.055, 1))
        g.l.new(tc.outputs["Object"], ck.inputs["Vector"])
    else:
        carbon_line = g.math("ADD", 0.17, g.math("MULTIPLY", g.math("SUBTRACT", 0.6, x, clamp=False), 0.035))
        carbon = g.math("LESS_THAN", z, carbon_line)
        ck = g.add("ShaderNodeTexChecker", Scale=220.0, Color1=(0.03, 0.03, 0.034, 1), Color2=(0.008, 0.008, 0.009, 1))
        g.l.new(tc.outputs["Object"], ck.inputs["Vector"])
    c1 = g.add("ShaderNodeMix", _data_type="RGBA", A=(*WHITE, 1), B=(*LIME, 1))
    g.l.new(lime, c1.inputs["Factor"])
    c2 = g.add("ShaderNodeMix", _data_type="RGBA")
    g.l.new(c1.outputs["Result"], c2.inputs["A"])
    g.l.new(ck.outputs["Color"], c2.inputs["B"])
    g.l.new(carbon, c2.inputs["Factor"])
    g.l.new(c2.outputs["Result"], p.inputs["Base Color"])
    # Pearl: a faint thin film on the white (not on the carbon).
    film_t = g.math("MULTIPLY", g.math("SUBTRACT", 1.0, carbon), 260.0)
    g.l.new(film_t, p.inputs["Thin Film Thickness"])
    nz = g.add("ShaderNodeTexNoise", Scale=900.0, Detail=2.0)
    g.l.new(tc.outputs["Object"], nz.inputs["Vector"])
    peel = g.add("ShaderNodeBump", Strength=0.025, Distance=0.0003)
    g.l.new(nz.outputs["Fac"], peel.inputs["Height"])
    g.l.new(peel.outputs["Normal"], p.inputs["Coat Normal"])


paint_nodes(PAINT)
PAINT_FLAX = material("paint_flax", WHITE, rough=0.3, coat=1.0, coat_rough=0.02)
paint_nodes(PAINT_FLAX, flax=True)
# Rubber marbles and brake dust low on the body.
for m in (PAINT, PAINT_FLAX):
    weather(m, (0.05, 0.047, 0.042), 0.3, 11.0, rough_to=0.6, mask=low_on_car(0.22))

CARBON = material("carbon", (0.02, 0.02, 0.022), rough=0.32, coat=1.0, coat_rough=0.03)


def carbon_nodes(m, scale=220.0):
    g = Nodes(m)
    tc = g.add("ShaderNodeTexCoord")
    ck = g.add("ShaderNodeTexChecker", Scale=scale, Color1=(0.022, 0.022, 0.025, 1), Color2=(0.006, 0.006, 0.007, 1))
    g.l.new(tc.outputs["Object"], ck.inputs["Vector"])
    g.l.new(ck.outputs["Color"], principled(m).inputs["Base Color"])


carbon_nodes(CARBON)
weather(CARBON, (0.035, 0.033, 0.03), 0.12, 8.0, rough_to=0.45)
CARBON_SATIN = material("carbon_satin", (0.02, 0.02, 0.022), rough=0.5, coat=0.4, coat_rough=0.3)
carbon_nodes(CARBON_SATIN)
weather(CARBON_SATIN, (0.045, 0.042, 0.038), 0.2, 6.0, rough_to=0.7)
INTERIOR = material("interior", (0.012, 0.012, 0.013), rough=0.85)
noise_bump(INTERIOR, 300.0, 0.15)
SUEDE = material("suede", (0.012, 0.012, 0.013), rough=0.95, Sheen_Weight=0.4)
RADIATOR = material("radiator", (0.03, 0.03, 0.032), rough=0.5, metal=0.6)
g = Nodes(RADIATOR)
tcn = g.add("ShaderNodeTexCoord")
wv = g.add("ShaderNodeTexWave", Scale=220.0, Distortion=0.0, _wave_type="BANDS", _bands_direction="Z")
g.l.new(tcn.outputs["Object"], wv.inputs["Vector"])
bb = g.add("ShaderNodeBump", Strength=0.8, Distance=0.001)
g.l.new(wv.outputs["Fac"], bb.inputs["Height"])
g.l.new(bb.outputs["Normal"], principled(RADIATOR).inputs["Normal"])
GUNMETAL = material("rim_gunmetal", (0.10, 0.10, 0.105), rough=0.32, metal=1.0, coat=0.5, coat_rough=0.08)
weather(GUNMETAL, (0.09, 0.075, 0.06), 0.5, 22.0, rough_to=0.55)
ANODISED = material("anodised", (0.06, 0.06, 0.065), rough=0.35, metal=1.0)
CAST = material("cast", (0.30, 0.30, 0.30), rough=0.5, metal=0.9)
weather(CAST, (0.08, 0.07, 0.06), 0.4, 12.0, rough_to=0.75)
TITANIUM = material("titanium", (0.55, 0.45, 0.33), rough=0.3, metal=1.0, Thin_Film_Thickness=280.0, Thin_Film_IOR=2.0)
CHROME = material("chrome", (0.9, 0.9, 0.92), rough=0.08, metal=1.0)
NUT_BLUE = material("nut_blue", (0.02, 0.10, 0.45), rough=0.25, metal=1.0)
NUT_RED = material("nut_red", (0.50, 0.02, 0.02), rough=0.25, metal=1.0)
MIRROR = material("mirror_glass", (0.85, 0.86, 0.88), rough=0.0, metal=1.0)
LED_RED = material("led_red", (0.2, 0.0, 0.0), rough=0.2, Emission_Color=(1.0, 0.02, 0.01, 1), Emission_Strength=6.0)
LED_GREEN = material("led_green", (0.0, 0.2, 0.0), rough=0.2, Emission_Color=(0.1, 1.0, 0.2, 1), Emission_Strength=5.0)
HOUSING = material("housing", (0.015, 0.015, 0.016), rough=0.4)
HV_ORANGE = material("hv_orange", (0.85, 0.22, 0.01), rough=0.45, coat=0.3)
DECAL_WHITE = material("decal_white", WHITE, rough=0.3, coat=1.0, coat_rough=0.03)
DECAL_BLACK = material("decal_black", GRAPHITE, rough=0.3, coat=1.0, coat_rough=0.03)
DECAL_LIME = material("decal_lime", LIME, rough=0.3, coat=1.0, coat_rough=0.03)
DECAL_YELLOW = material("decal_yellow", (0.85, 0.62, 0.0), rough=0.35, coat=1.0, coat_rough=0.03)
HELMET = material("helmet", WHITE, rough=0.25, coat=1.0, coat_rough=0.02)
g = Nodes(HELMET)
tch = g.add("ShaderNodeTexCoord")
seph = g.add("ShaderNodeSeparateXYZ")
g.l.new(tch.outputs["Object"], seph.inputs[0])
stripe = g.math("LESS_THAN", g.math("ABSOLUTE", seph.outputs[1]), 0.022)
mixh = g.add("ShaderNodeMix", _data_type="RGBA", A=(*WHITE, 1), B=(*LIME, 1))
g.l.new(stripe, mixh.inputs["Factor"])
g.l.new(mixh.outputs["Result"], principled(HELMET).inputs["Base Color"])
VISOR = material("visor", (0.01, 0.01, 0.012), rough=0.03, metal=0.6, Thin_Film_Thickness=520.0, Thin_Film_IOR=1.9)
SUIT = material("suit", (0.03, 0.035, 0.04), rough=0.8, Sheen_Weight=0.5)
SCREEN = material("screen", (0.0, 0.0, 0.0), rough=0.1, Emission_Color=(0.3, 0.6, 1.0, 1), Emission_Strength=1.0)
LETTERING = material("tire_lettering", (0.75, 0.75, 0.72), rough=0.55)
BAND = material("tire_band", (0.85, 0.62, 0.0), rough=0.55)


def slick(name):
    """Racing slick: smooth dull sidewalls, a tread worn to a sheen with
    rubber pick-up and graining."""
    m = material(name, (0.025, 0.025, 0.027), rough=0.7)
    g = Nodes(m)
    p = principled(m)
    attr = g.add("ShaderNodeAttribute", _attribute_name="tread")
    tread = attr.outputs["Fac"]
    r = g.add("ShaderNodeMapRange", **{"To Min": 0.72, "To Max": 0.5})
    g.l.new(tread, r.inputs["Value"])
    g.l.new(r.outputs["Result"], p.inputs["Roughness"])
    col = g.add("ShaderNodeMix", _data_type="RGBA", A=(0.025, 0.025, 0.027, 1), B=(0.04, 0.039, 0.04, 1))
    g.l.new(tread, col.inputs["Factor"])
    g.l.new(col.outputs["Result"], p.inputs["Base Color"])
    tc = g.add("ShaderNodeTexCoord")
    nz = g.add("ShaderNodeTexNoise", Scale=180.0, Detail=6.0)
    g.l.new(tc.outputs["Object"], nz.inputs["Vector"])
    b = g.add("ShaderNodeBump", Strength=0.25, Distance=0.0008)
    g.l.new(nz.outputs["Fac"], b.inputs["Height"])
    g.l.new(b.outputs["Normal"], p.inputs["Normal"])
    weather(m, (0.014, 0.014, 0.014), 0.5, 45.0, rough_to=0.85, lo=0.55, hi=0.75)  # pick-up
    weather(m, (0.05, 0.047, 0.043), 0.06, 12.0, rough_to=0.8)  # dust
    return m


RUBBER = [slick("slick_front"), slick("slick_rear")]

# --------------------------------------------------------------- helpers


def plate(name, pts_xz, y, thickness, mat, angle=30.0, yaw_deg=0.0):
    """A flat plate: the polygon `pts_xz` (side view) at `y`, `thickness`
    thick across, turned `yaw_deg` about its first point (leading edge out
    for positive yaw on the left)."""
    bm = bmesh.new()
    x0 = pts_xz[0][0]
    c, sn = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))

    def at(x, z, off):
        dx = x - x0
        return (x0 + dx * c - off * sn, y + dx * sn + off * c, z)

    a = [bm.verts.new(at(x, z, -thickness / 2)) for x, z in pts_xz]
    b = [bm.verts.new(at(x, z, thickness / 2)) for x, z in pts_xz]
    n = len(pts_xz)
    bm.faces.new(a)
    bm.faces.new(list(reversed(b)))
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((a[i], a[j], b[j], b[i]))
    return obj_from_bm(name, bm, mat, angle)


def airfoil(n=36, camber=0.06, pos=0.4, thick=0.11):
    """Closed (u, w) loop of an inverted NACA-style section, chord 1:
    suction side underneath. TE (upper) -> LE -> TE (lower)."""
    def yc(t):
        if t < pos:
            return camber / pos ** 2 * (2 * pos * t - t * t)
        return camber / (1 - pos) ** 2 * (1 - 2 * pos + 2 * pos * t - t * t)

    def yt(t):
        return 5 * thick * (0.2969 * math.sqrt(t) - 0.1260 * t - 0.3516 * t ** 2 + 0.2843 * t ** 3 - 0.1036 * t ** 4)

    ts = [0.5 * (1 - math.cos(math.pi * k / n)) for k in range(n + 1)]
    upper = [(t, -yc(t) + yt(t)) for t in reversed(ts)]
    lower = [(t, -yc(t) - yt(t)) for t in ts[1:-1]]
    return upper + lower


def wing(name, stations, mat, step=0.02, **foil):
    """A wing element along y through `stations` (y, x_le, z_le, chord,
    angle_deg), linear between them; the trailing edge rises with the
    angle (downforce)."""
    prof = airfoil(**foil)
    st = []
    for a, b in zip(stations, stations[1:]):
        m = max(1, int(abs(b[0] - a[0]) / step))
        for k in range(m):
            t = k / m
            st.append(tuple(p + (q - p) * t for p, q in zip(a, b)))
    st.append(stations[-1])
    bm = bmesh.new()
    rings = []
    for y, xle, zle, chord, ang in st:
        a = math.radians(ang)
        d = Vector((-math.cos(a), 0.0, math.sin(a)))
        nrm = Vector((math.sin(a), 0.0, math.cos(a)))
        le = Vector((xle, y, zle))
        rings.append([bm.verts.new(le + d * (u * chord) + nrm * (w * chord)) for u, w in prof])
    n = len(prof)
    for r0, r1 in zip(rings, rings[1:]):
        for i in range(n):
            j = (i + 1) % n
            bm.faces.new((r0[i], r0[j], r1[j], r1[i]))
    bm.faces.new(rings[0])
    bm.faces.new(list(reversed(rings[-1])))
    return obj_from_bm(name, bm, mat, 40)


# ---------------------------------------------------------------- bodywork

# Nose and tub (x, half width, bottom, top, exponent), nose tip to the
# fuel cell behind the driver.
TUB = [
    (-0.55, 0.38, 0.05, 0.73, 3.8),
    (-0.35, 0.40, 0.04, 0.72, 4.2),
    (0.00, 0.41, 0.04, 0.71, 4.5),
    (0.40, 0.40, 0.04, 0.71, 4.5),
    (0.70, 0.36, 0.04, 0.69, 4.2),
    (0.95, 0.30, 0.06, 0.66, 3.8),
    (1.25, 0.25, 0.12, 0.60, 3.8),
    (1.55, 0.225, 0.15, 0.52, 4.0),
    (1.85, 0.205, 0.15, 0.44, 4.0),
    (2.15, 0.19, 0.14, 0.36, 4.0),
    (2.45, 0.17, 0.125, 0.29, 3.8),
    (2.68, 0.14, 0.12, 0.24, 3.4),
    (2.80, 0.09, 0.125, 0.205, 2.8),
    (2.86, 0.03, 0.14, 0.18, 2.2),
    (2.875, 0.008, 0.152, 0.166, 2.0),
]
tub, TUB_DENSE = loft("tub", TUB, PAINT, around=128, step=0.012, angle=50, n_bottom=6.0)
COCKPIT = dict(cx=0.07, ax=0.40, ay=0.245, n=3.4)
boolean(tub, prism_z("cockpit_cut", COCKPIT["cx"], 0.0, COCKPIT["ax"], COCKPIT["ay"], COCKPIT["n"], 0.24, 1.5, INTERIOR, count=96))
smooth_by_angle(tub.data, 50)

# Engine cover: a narrow airbox over the driver's head widening down to
# the sidepods, then tapering over the gearbox. A low top exponent gives
# its peaked roof.
ENGINE = [
    (-1.88, 0.07, 0.20, 0.36, 2.2),
    (-1.75, 0.12, 0.16, 0.44, 2.2),
    (-1.50, 0.19, 0.12, 0.58, 2.0),
    (-1.20, 0.27, 0.08, 0.76, 1.9),
    (-0.90, 0.35, 0.06, 0.92, 1.8),
    (-0.60, 0.39, 0.05, 1.03, 1.8),
    (-0.42, 0.20, 0.50, 1.065, 2.0),
    (-0.30, 0.10, 0.80, 1.045, 2.2),
]
engine, ENGINE_DENSE = loft("engine_cover", ENGINE, PAINT_FLAX, around=128, step=0.012, angle=50, n_bottom=6.0)
boolean(engine, prism_x("airbox_cut", -0.52, -0.20, 0.0, 0.955, 0.075, 0.072, 3.0, INTERIOR))
smooth_by_angle(engine.data, 50)

# Sidepods (x, half width, bottom, top, exponent, y centre): letterbox
# inlet, rounded undercut, tapering into the coke-bottle.
SIDEPOD = [
    (-1.30, 0.04, 0.07, 0.24, 2.4, 0.27),
    (-1.10, 0.07, 0.07, 0.30, 2.8, 0.33),
    (-0.80, 0.11, 0.08, 0.38, 3.5, 0.42),
    (-0.40, 0.15, 0.12, 0.50, 4.5, 0.50),
    (0.00, 0.175, 0.18, 0.60, 5.5, 0.55),
    (0.30, 0.185, 0.24, 0.63, 5.5, 0.57),
    (0.55, 0.17, 0.28, 0.62, 5.0, 0.57),
    (0.62, 0.13, 0.31, 0.57, 4.5, 0.56),
]
sidepods = []
POD_DENSE = []
for side in (1, -1):
    secs = [(x, hw, b, t, n, side * yc) for x, hw, b, t, n, yc in SIDEPOD]
    pod, pod_dense = loft(f"sidepod_{'L' if side > 0 else 'R'}", secs, PAINT_FLAX, around=96, step=0.012, angle=50, n_bottom=1.8)
    boolean(pod, prism_x("inlet_cut", 0.38, 0.80, side * 0.585, 0.47, 0.125, 0.115, 4.0, RADIATOR))
    smooth_by_angle(pod.data, 50)
    sidepods.append(pod)
    POD_DENSE.append(pod_dense)

for side in (1, -1):
    ys = [0.45, 0.72] if side > 0 else [-0.72, -0.45]
    wing(f"pod_winglet_{side}", [(y, 0.50, 0.665, 0.13, 8.0) for y in ys], CARBON, camber=0.06, pos=0.4, thick=0.10)
    plate(f"pod_winglet_fin_{side}", [(0.58, 0.56), (0.58, 0.70), (0.36, 0.71), (0.33, 0.58)], side * 0.725, 0.006, CARBON)
    # Turning vanes: two curved-in plates between the front wheels and
    # the sidepods.
    for k, (yv, yaw) in enumerate(((0.62, 9.0), (0.52, 6.0))):
        plate(f"vane_{side}_{k}", [(1.06, 0.06), (1.06, 0.30), (0.95, 0.36), (0.72, 0.36), (0.68, 0.06)],
              side * yv, 0.006, CARBON, yaw_deg=side * yaw)


# Floor: a flat carbon plate between the wheels with fences along its
# edges, and the diffuser rising behind it with strakes.
bm = bmesh.new()
outline = [(1.05, 0.0), (1.05, 0.30), (0.92, 0.64), (0.70, 0.72), (-0.70, 0.72), (-0.92, 0.60), (-1.08, 0.54)]
outline = outline + [(x, -y) for x, y in reversed(outline[1:])]
lo = [bm.verts.new((x, y, 0.035)) for x, y in outline]
hi = [bm.verts.new((x, y, 0.047)) for x, y in outline]
bm.faces.new(list(reversed(lo)))
bm.faces.new(hi)
for i in range(len(outline)):
    j = (i + 1) % len(outline)
    bm.faces.new((lo[i], lo[j], hi[j], hi[i]))
obj_from_bm("floor", bm, CARBON_SATIN, 30)
for side in (1, -1):
    plate(f"floor_fence_{side}", [(0.70, 0.047), (0.70, 0.10), (0.20, 0.13), (-0.70, 0.10), (-0.70, 0.047)], side * 0.715, 0.006, CARBON_SATIN)
    plate(f"floor_edge_{side}", [(0.92, 0.047), (0.85, 0.12), (0.72, 0.15), (0.72, 0.047)], side * 0.66, 0.006, CARBON_SATIN)
bm = bmesh.new()
DIFF = [(-1.08, 0.047), (-1.40, 0.11), (-1.65, 0.20), (-1.85, 0.30)]
rows = [[bm.verts.new((x, y, z)) for x, z in DIFF] for y in (-0.52, 0.52)]
for i in range(len(DIFF) - 1):
    bm.faces.new((rows[0][i], rows[0][i + 1], rows[1][i + 1], rows[1][i]))
dif = obj_from_bm("diffuser", bm, CARBON_SATIN, 40)
sol = dif.modifiers.new("solid", "SOLIDIFY")
sol.thickness = 0.008
bake(dif)
for ys in (-0.34, -0.16, 0.16, 0.34):
    plate(f"strake_{ys}", [(-1.20, 0.07), (-1.85, 0.30), (-1.85, 0.17), (-1.45, 0.08)], ys, 0.006, CARBON_SATIN)

# ------------------------------------------------------------------ wings

# Front wing: a main plane raised under the nose (the neutral section),
# two flaps outboard, endplates, the nose on two pylons.
FOIL = dict(camber=0.07, pos=0.4, thick=0.10)
main = [(-0.95, 2.97, 0.10, 0.30, 6.0), (-0.75, 2.97, 0.075, 0.32, 4.0), (-0.30, 2.97, 0.072, 0.33, 3.0),
        (-0.18, 2.97, 0.10, 0.36, 1.0), (0.18, 2.97, 0.10, 0.36, 1.0), (0.30, 2.97, 0.072, 0.33, 3.0),
        (0.75, 2.97, 0.075, 0.32, 4.0), (0.95, 2.97, 0.10, 0.30, 6.0)]
wing("fw_main", main, CARBON, **FOIL)
for side in (1, -1):
    s1 = [(0.20, 2.68, 0.115, 0.19, 14.0), (0.70, 2.68, 0.122, 0.20, 18.0), (0.95, 2.69, 0.17, 0.19, 24.0)]
    s2 = [(0.24, 2.52, 0.175, 0.15, 26.0), (0.70, 2.52, 0.185, 0.16, 32.0), (0.95, 2.53, 0.235, 0.15, 38.0)]
    flip = (lambda st: st) if side > 0 else (lambda st: [(-y, *r) for y, *r in reversed(st)])
    wing(f"fw_flap1_{side}", flip(s1), PAINT, **FOIL)
    wing(f"fw_flap2_{side}", flip(s2), PAINT, **FOIL)
    # Endplate turned out at its trailing edge, a footplate and a canard.
    plate(f"fw_endplate_{side}", [(2.99, 0.035), (3.00, 0.20), (2.88, 0.31), (2.42, 0.34), (2.36, 0.26), (2.38, 0.035)],
          side * 0.965, 0.010, CARBON, yaw_deg=side * 6.0)
    box(f"fw_footplate_{side}", (2.66, side * 0.99, 0.037), (0.60, 0.07, 0.006), CARBON)
    ys = [0.975, 1.05] if side > 0 else [-1.05, -0.975]
    wing(f"fw_canard_{side}", [(y, 2.92, 0.22, 0.10, 12.0) for y in ys], CARBON, camber=0.05, pos=0.4, thick=0.10)

# Rear wing, after the SF23: one arched element and its flap, highest on
# the centreline and drooping toward the tips, which run into short raked
# endplates; a Gurney strip on the flap; the whole wing carried by one
# central pylon rising out of the engine cover. A beam wing low down.
RW_SPAN = 0.52


def arch(y, top, droop, span=RW_SPAN):
    """Height of an arched element at `y`: `top` on the centreline,
    `droop` lower at the tips."""
    return top - droop * (abs(y) / span) ** 2.6


ys = [RW_SPAN * (k / 12 - 1) for k in range(25)]
wing("rw_main", [(y, -1.72, arch(y, 0.86, 0.09), 0.31 - 0.04 * abs(y) / RW_SPAN, 10.0) for y in ys], CARBON, **FOIL)
wing("rw_flap", [(y, -1.995, arch(y, 0.935, 0.09), 0.18, 35.0) for y in ys], CARBON, **FOIL)
wing("rw_gurney", [(y, -2.142, arch(y, 0.935, 0.09) + 0.103, 0.02, 88.0) for y in ys], CARBON, camber=0.0, pos=0.4, thick=0.3)
wing("beam_wing", [(-0.47, -1.78, 0.40, 0.15, 10.0), (0.47, -1.78, 0.40, 0.15, 10.0)], CARBON, **FOIL)
LIME_PAINT = material("lime_paint", LIME, rough=0.3, coat=1.0, coat_rough=0.02)
for side in (1, -1):
    # A slim raked blade: from below the main plane's tip up past the
    # flap's, its top swept back.
    plate(f"rw_endplate_{side}", [(-1.69, 0.52), (-1.70, 0.80), (-1.86, 0.86), (-2.12, 0.93), (-2.19, 0.92), (-2.19, 0.84),
                                  (-2.00, 0.70), (-1.88, 0.52)], side * 0.528, 0.012, LIME_PAINT)
    # LED strip down each endplate's trailing edge; the diffuser's side wall.
    box(f"rw_led_{side}", (-2.195, side * 0.528, 0.875), (0.006, 0.014, 0.07), LED_RED)
    plate(f"diffuser_wall_{side}", [(-1.08, 0.047), (-1.85, 0.30), (-1.85, 0.06), (-1.30, 0.04)], side * 0.52, 0.008, CARBON_SATIN)
# The pylon: one blade from the engine cover's tail up under the wing.
pylon = plate("rw_pylon", [(-1.50, 0.60), (-1.62, 0.80), (-1.74, 0.87), (-1.95, 0.885), (-1.98, 0.85), (-1.88, 0.62),
                           (-1.78, 0.42), (-1.58, 0.42)], 0.0, 0.022, PAINT)

# --------------------------------------------------------------- cockpit

HALO_PTS = [(-0.30, 0.30, 0.71), (-0.20, 0.30, 0.86), (0.15, 0.29, 0.935), (0.48, 0.20, 0.955), (0.62, 0.0, 0.96)]
halo = HALO_PTS + [(x, -y, z) for x, y, z in reversed(HALO_PTS[:-1])]
tube("halo", halo, 0.026, PAINT, smooth=True, res=6)
tube("halo_strut", [(0.62, 0.0, 0.96), (0.69, 0.0, 0.84), (0.78, 0.0, 0.70)], 0.024, PAINT, smooth=True, res=6)

# Driver: helmet with an iridescent visor, shoulders in the suit, head
# surround pads either side.
HEAD = Vector((-0.08, 0.0, 0.845))
helmet = ellipsoid("helmet", HEAD, (0.145, 0.125, 0.13), HELMET, segs=48)
visor = ellipsoid("visor", HEAD, (0.149, 0.129, 0.134), VISOR, segs=48)
cut = box("visor_window", HEAD + Vector((0.11, 0.0, 0.012)), (0.12, 0.30, 0.062), VISOR)
boolean(visor, cut, op="INTERSECT")
smooth_by_angle(visor.data, 60)
ellipsoid("shoulders", (-0.12, 0.0, 0.66), (0.17, 0.24, 0.09), SUIT)
for side in (1, -1):
    box(f"head_pad_{side}", (-0.12, side * 0.20, 0.76), (0.34, 0.08, 0.11), SUEDE, bevel=0.03)
box("head_pad_back", (-0.31, 0.0, 0.79), (0.08, 0.32, 0.16), SUEDE, bevel=0.03)
# Steering wheel: a flat-bottomed carbon wheel with grips and a screen.
box("wheel_body", (0.36, 0.0, 0.705), (0.03, 0.26, 0.12), CARBON, bevel=0.012, rot=(0, math.radians(-20), 0))
box("wheel_screen", (0.343, 0.0, 0.715), (0.004, 0.10, 0.05), SCREEN, rot=(0, math.radians(-20), 0))
for side in (1, -1):
    box(f"wheel_grip_{side}", (0.36, side * 0.14, 0.70), (0.045, 0.04, 0.13), SUEDE, bevel=0.015, rot=(0, math.radians(-20), 0))

# Mirrors on stalks off the tub's shoulders, each turned about its pod so
# the driver sees back along the car in it: the glass faces halfway
# between the eye and a line back past the car's flank, as the sim aims
# the procedural car's (car_model::mirror_frame).
EYE = HEAD + Vector((0.05, 0.0, 0.01))
for side in (1, -1):
    tube(f"mirror_stalk_{side}", [(0.52, side * 0.36, 0.70), (0.55, side * 0.46, 0.76), (0.56, side * 0.51, 0.78)], 0.009, CARBON, smooth=True)
    pod_c, glass_c = Vector((0.565, side * 0.53, 0.785)), Vector((0.517, side * 0.53, 0.785))
    to_eye = (EYE - glass_c).normalized()
    aim = Vector((-1.0, side * 0.06, -0.02)).normalized()
    n = (to_eye + aim).normalized()
    yaw = math.atan2(-n.y, -n.x)
    turn = Matrix.Rotation(yaw, 3, "Z")
    pod = ellipsoid(f"mirror_{side}", pod_c, (0.05, 0.085, 0.035), PAINT)
    pod.rotation_euler = (0.0, 0.0, yaw)
    box(f"mirror_glass_{side}", pod_c + turn @ (glass_c - pod_c), (0.003, 0.15, 0.055), MIRROR, rot=(0.0, 0.0, yaw))

# Hybrid: status lights atop the airbox and on the rain light, a TV pod.
box("ers_light_housing", (-0.40, 0.0, 1.072), (0.08, 0.06, 0.03), HOUSING, bevel=0.006)
box("ers_light", (-0.358, 0.0, 1.075), (0.004, 0.045, 0.016), LED_GREEN)
# A camera on a short post atop the airbox, in the accent colour.
cam_post = cylinder_y("camera_post", 0.022, 0.0, 0.11, LIME_PAINT, segs=24)
cam_post.location = (-0.50, 0.0, 1.05)
cam_post.rotation_euler = (math.radians(90), 0, 0)
cam_head = cylinder_y("camera_head", 0.028, -0.03, 0.05, LIME_PAINT, segs=24)
cam_head.location = (-0.50, 0.0, 1.17)
cam_head.rotation_euler = (0, 0, math.radians(-90))

# ----------------------------------------------------------- running gear

loft("gearbox", [(-1.96, 0.05, 0.22, 0.36, 3.0), (-1.85, 0.10, 0.16, 0.38, 4.0), (-1.55, 0.13, 0.12, 0.40, 4.0), (-1.30, 0.15, 0.12, 0.42, 3.5)], CAST, around=64)
# Rear crash structure with the rain light and a status light under it.
loft("crash_structure", [(-2.06, 0.05, 0.27, 0.35, 3.0), (-1.95, 0.08, 0.24, 0.38, 3.0)], CARBON, around=48)
# Rain light: a cluster of LEDs on a dark panel low on the diffuser, the
# hybrid status light beside it.
box("rain_panel", (-1.995, 0.0, 0.175), (0.02, 0.13, 0.11), HOUSING, bevel=0.004)
for i in range(3):
    for j in range(3):
        box(f"rain_led_{i}{j}", (-2.007, (i - 1) * 0.034, 0.141 + j * 0.034), (0.006, 0.022, 0.022), LED_RED, bevel=0.004)
box("ers_rear_light", (-2.064, 0.0, 0.31), (0.006, 0.06, 0.02), LED_GREEN)
# Motor-generator on the gearbox's flank, its orange high-voltage cable
# running forward under the engine cover.
mgu = cylinder_y("mgu", 0.075, 0.12, 0.22, CAST, segs=48)
mgu.location = (-1.48, 0.0, 0.25)
tube("hv_cable", [(-1.48, 0.20, 0.32), (-1.40, 0.24, 0.40), (-1.25, 0.24, 0.34), (-1.10, 0.20, 0.25)], 0.011, HV_ORANGE, smooth=True)
tube("hv_cable_2", [(-1.52, 0.21, 0.30), (-1.43, 0.26, 0.37), (-1.27, 0.255, 0.30), (-1.10, 0.215, 0.22)], 0.011, HV_ORANGE, smooth=True)
# Exhaust: one titanium pipe out under the rear wing.
tube("exhaust", [(-1.55, 0.0, 0.44), (-1.80, 0.0, 0.47), (-1.96, 0.0, 0.50)], 0.042, TITANIUM, smooth=True, caps=False)

# ------------------------------------------------------------------ wheels


def slick_profile(t, rim_half):
    """(r, w): inboard bead, short sidewall, flat tread, outboard bead."""
    R, Ws = t["radius"], t["section"]
    rb = RIM_R + 0.012
    rmid = rb + 0.40 * (R - rb)
    pts = []
    for k in range(7):
        q = k / 6 * math.pi / 2
        pts.append((rmid - (rmid - rb) * math.cos(q), -(rim_half + 0.004 + (Ws / 2 - rim_half - 0.004) * math.sin(q))))
    n = 7.0
    for k in range(1, 56):
        q = math.pi * k / 56
        c, s = math.cos(math.pi - q), math.sin(math.pi - q)
        pts.append((rmid + (R - rmid) * abs(s) ** (2 / n), Ws / 2 * math.copysign(abs(c) ** (2 / n), c)))
    for k in range(6, -1, -1):
        q = k / 6 * math.pi / 2
        pts.append((rmid - (rmid - rb) * math.cos(q), rim_half + 0.004 + (Ws / 2 - rim_half - 0.004) * math.sin(q)))
    return pts


def annulus(r0, r1, segs=96):
    bm = bmesh.new()
    a = [bm.verts.new((r0 * math.cos(2 * math.pi * k / segs), r0 * math.sin(2 * math.pi * k / segs), 0)) for k in range(segs)]
    b = [bm.verts.new((r1 * math.cos(2 * math.pi * k / segs), r1 * math.sin(2 * math.pi * k / segs), 0)) for k in range(segs)]
    for k in range(segs):
        j = (k + 1) % segs
        bm.faces.new((a[k], a[j], b[j], b[k]))
    me = bpy.data.meshes.new("annulus")
    bm.to_mesh(me)
    bm.free()
    return me


def wheel(axle, side):
    t = TIRE[axle]
    hw = RIM_HALF_W[axle]
    tag = f"{'F' if axle == 0 else 'R'}{'L' if side > 0 else 'R'}"
    root = link(bpy.data.objects.new(f"wheel_{tag}", None))
    root.location = (AXLE_X[axle], side * TRACK[axle] / 2, LOADED[axle])
    steer = STEER if axle == 0 else 0.0
    root.rotation_euler = Euler((-CAMBER[axle], 0.0, steer + (0 if side > 0 else math.pi)), "XYZ")

    tire = lathe(f"tire_{tag}", slick_profile(t, hw), RUBBER[axle], segs=180, uv_metres=t["radius"], angle=60)
    tread = tire.data.attributes.new("tread", "FLOAT", "POINT")
    for i, v in enumerate(tire.data.vertices):
        r = math.hypot(v.co.x, v.co.z)
        tread.data[i].value = min(max((r - (t["radius"] - 0.012)) / 0.008, 0.0), 1.0)
    parent(tire, root)

    barrel = [(RIM_R + 0.016, -hw - 0.006), (RIM_R + 0.010, -hw - 0.008), (RIM_R + 0.001, -hw + 0.002), (RIM_R, -hw + 0.03),
              (RIM_R - 0.014, -hw + 0.05), (RIM_R - 0.014, hw - 0.05), (RIM_R, hw - 0.03), (RIM_R, hw - 0.004),
              (RIM_R + 0.010, hw + 0.008), (RIM_R + 0.016, hw + 0.006)]
    b = lathe(f"rim_{tag}", barrel, GUNMETAL, segs=128, angle=50)
    s = b.modifiers.new("solid", "SOLIDIFY")
    s.thickness = 0.004
    s.offset = 1.0
    bake(b)
    parent(b, root)
    # Ten-spoke centre-lock face: a dished disc with ten windows.
    face_front = [(0.0, hw - 0.02), (0.05, hw - 0.02), (0.07, hw - 0.03), (0.15, hw - 0.045), (RIM_R - 0.006, hw - 0.05)]
    face_back = [(RIM_R - 0.006, hw - 0.062), (0.15, hw - 0.057), (0.07, hw - 0.044), (0.0, hw - 0.044)]
    face = lathe(f"face_{tag}", face_front + face_back, GUNMETAL, segs=120, closed=True, angle=40)
    for k in range(10):
        a = 2 * math.pi * (k + 0.5) / 10
        cut = cylinder_y("window", 0.026, hw - 0.10, hw + 0.02, GUNMETAL, segs=32)
        cut.location = (0.122 * math.sin(a), 0.0, 0.122 * math.cos(a))
        cut.scale = (1.0, 1.0, 1.25)
        cut.rotation_euler = (0, a, 0)
        boolean(face, cut)
    smooth_by_angle(face.data, 40)
    parent(face, root)
    nut = cylinder_y(f"nut_{tag}", 0.036, hw - 0.03, hw + 0.012, NUT_BLUE if side > 0 else NUT_RED, segs=6)
    parent(nut, root)
    pin = cylinder_y(f"pin_{tag}", 0.012, hw + 0.01, hw + 0.03, CHROME, segs=16)
    parent(pin, root)
    # Carbon brake drum filling the barrel behind the spokes.
    drum = cylinder_y(f"drum_{tag}", RIM_R - 0.02, -hw + 0.01, hw - 0.07, CARBON_SATIN, segs=96)
    parent(drum, root)

    # Sidewall: a yellow compound band and the maker's lettering.
    rb = RIM_R + 0.012
    rm = rb + 0.62 * (t["radius"] - rb)
    m = Matrix.Translation((0, t["section"] / 2 + 0.01, 0)) @ SIDEWALL
    decal(f"band_{tag}", annulus(rm + 0.017, rm + 0.022), BAND, m, tire, 0.0004, par=root)
    for k, (txt, at, sz) in enumerate((("KESTREL", 110, 0.024), ("KESTREL", -70, 0.024))):
        decal(f"tire_text_{tag}_{k}", ring_text(txt, rm - 0.012, sz, at), LETTERING, m, tire, 0.0004, par=root)
    return root


for axle in (0, 1):
    for side in (1, -1):
        wheel(axle, side)

# -------------------------------------------------------------- suspension

for side in (1, -1):
    x, y = AXLE_X[0], side * TRACK[0] / 2
    bj = y - side * 0.10
    tube(f"f_lower_{side}", [(x + 0.28, side * 0.17, 0.21), (x, bj, 0.17), (x - 0.25, side * 0.17, 0.20)], 0.015, CARBON)
    tube(f"f_upper_{side}", [(x + 0.22, side * 0.15, 0.45), (x - 0.01, bj, 0.42), (x - 0.22, side * 0.16, 0.46)], 0.014, CARBON)
    tube(f"f_pushrod_{side}", [(x + 0.01, bj - side * 0.02, 0.19), (x + 0.03, side * 0.12, 0.46)], 0.011, CARBON)
    tube(f"f_track_rod_{side}", [(x + 0.08, bj, 0.40), (x + 0.10, side * 0.15, 0.42)], 0.010, CARBON)
    x, y = AXLE_X[1], side * TRACK[1] / 2
    bj = y - side * 0.10
    tube(f"r_lower_{side}", [(x + 0.30, side * 0.18, 0.12), (x, bj, 0.14), (x - 0.15, side * 0.15, 0.14)], 0.015, CARBON)
    tube(f"r_upper_{side}", [(x + 0.25, side * 0.20, 0.46), (x + 0.01, bj, 0.42), (x - 0.20, side * 0.16, 0.45)], 0.014, CARBON)
    tube(f"r_pullrod_{side}", [(x, bj - side * 0.02, 0.40), (x + 0.15, side * 0.15, 0.18)], 0.011, CARBON)
    tube(f"r_toe_{side}", [(x - 0.10, bj, 0.30), (x - 0.12, side * 0.14, 0.30)], 0.010, CARBON)
    tube(f"driveshaft_{side}", [(x, side * 0.14, LOADED[1]), (x, bj + side * 0.02, LOADED[1])], 0.02, ANODISED)

# ------------------------------------------------------------------ livery


def polygon_mesh(pts):
    """A flat polygon (xy) as a mesh, for a decal."""
    bm = bmesh.new()
    bm.faces.new([bm.verts.new((x, y, 0.0)) for x, y in pts])
    me = bpy.data.meshes.new("polygon")
    bm.to_mesh(me)
    bm.free()
    return me


NUMBER = "21"
nose_m = Matrix.Translation((2.30, 0.0, 0.7)) @ Matrix.Rotation(math.radians(90), 4, "Z")
decal("nose_number", decal_mesh_from_text(NUMBER, 0.11, 0.003), DECAL_BLACK, nose_m, tub, 0.0012)
for side in (1, -1):
    rot = Euler((math.radians(90), 0, math.radians(180) if side > 0 else 0)).to_matrix().to_4x4()
    decal(f"pylon_number_{side}", decal_mesh_from_text(NUMBER, 0.11, 0.004),
          DECAL_BLACK, Matrix.Translation((-1.78, side * 0.2, 0.68)) @ rot, pylon, 0.0012)
    pod = sidepods[0 if side > 0 else 1]
    decal(f"pod_sponsor_{side}", decal_mesh_from_text("APEX SIM", 0.085, 0.002), DECAL_BLACK,
          Matrix.Translation((0.12, side * 0.9, 0.42)) @ rot, pod, 0.0012)
    decal(f"cover_hybrid_{side}", decal_mesh_from_text("ARC HYBRID", 0.05, 0.0015), DECAL_BLACK,
          Matrix.Translation((-1.02, side * 0.8, 0.60)) @ rot, engine, 0.0012)
    # High-voltage warning: a yellow triangle with a black bolt.
    tri = [(0.038 * math.cos(math.radians(90 + 120 * k)), 0.038 * math.sin(math.radians(90 + 120 * k))) for k in range(3)]
    bolt = [(0.004, 0.020), (-0.009, -0.002), (0.0, -0.002), (-0.005, -0.017), (0.009, 0.004), (0.0, 0.004)]
    hv_m = Matrix.Translation((-1.36, side * 0.8, 0.52)) @ rot
    decal(f"hv_warning_{side}", polygon_mesh(tri), DECAL_YELLOW, hv_m, engine, 0.0012)
    decal(f"hv_bolt_{side}", polygon_mesh(bolt), DECAL_BLACK, hv_m, engine, 0.0020)
    decal(f"rw_text_{side}", decal_mesh_from_text("KESTREL", 0.04, 0.0012), DECAL_BLACK,
          Matrix.Translation((-1.96, side * 0.7, 0.80)) @ rot, bpy.data.objects[f"rw_endplate_{side}"], 0.001)

# Louvres: rows of cooling slots on the engine cover's flanks and the
# sidepods' tops (dark slots laid on the paint).
LOUVRE = material("louvre", (0.025, 0.025, 0.027), rough=0.55)


def louvres(name, dense, xs, y0, y1, width, target, yc=0.0):
    bm = bmesh.new()
    for x in xs:
        quad = []
        for dx, y in ((-width / 2, y0), (width / 2, y0), (width / 2, y1), (-width / 2, y1)):
            xx = x + dx
            quad.append(bm.verts.new((xx, y, loft_top(dense, xx, y) + 0.002)))
        bm.faces.new(quad)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    return decal(name, me, LOUVRE, Matrix.Identity(4), target, 0.0012)


for side in (1, -1):
    xs = [-0.80 - 0.026 * k for k in range(16)]
    louvres(f"cover_louvres_{side}", ENGINE_DENSE, xs, side * 0.12, side * 0.19, 0.009, engine)
    pod = sidepods[0 if side > 0 else 1]
    dense = POD_DENSE[0 if side > 0 else 1]
    xs = [-0.18 - 0.026 * k for k in range(10)]
    louvres(f"pod_louvres_{side}", dense, xs, side * 0.47, side * 0.57, 0.009, pod)

# ------------------------------------------------------------------- stage

VIEWS = {
    "front34": dict(loc=(8.4, 5.8, 1.3), target=(0.75, 0.0, 0.40), lens=62),
    "rear34": dict(loc=(-6.9, 5.3, 1.6), target=(0.05, 0.0, 0.45), lens=62),
    "side": dict(loc=(0.35, 9.2, 0.6), target=(0.35, 0.0, 0.45), lens=50),
    "top": dict(loc=(4.0, 3.0, 4.2), target=(0.3, 0.0, 0.3), lens=55),
}
if "--export" in ARGS:
    # The game model (APE-192): data/cars/models/av21.glb.
    import game_model  # noqa: E402

    game_model.export_glb(
        os.path.abspath(arg("--model", os.path.join(REPO, "data", "cars", "models", "av21.glb"))),
        steering=("wheel_body", "wheel_screen", "wheel_grip_1", "wheel_grip_-1"),
        steering_pivot=((0.36, 0.0, 0.705), Euler((0.0, math.radians(-20.0), 0.0))),
        eye=EYE,
        rain_lights=("led_red",),
        quick=QUICK,
    )
else:
    kit.stage("av21", VIEWS, VIEW, SCENE, repo=REPO, out_dir=OUT, quick=QUICK, exposure=EXPOSURE,
              sun_deg=SUN_DEG, tag=arg("--tag", ""), focus=(0.3, 0.75, 0.45), fstop=4.0)
