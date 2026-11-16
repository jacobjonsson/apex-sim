"""The sim's front-drive hot hatch (data/cars/golf_gti_mk7.toml) as a road
car: a Cycles render and the game model (APE-267).

The physics is a VW Golf VII GTI Performance; the body drawn here is an
original five-door hatchback on its published dimensions (no maker's
badges, grille stripe or seat cloth copied): a long flat bonnet, slim
headlamps joined by a narrow grille, a straight beltline over a crisp
shoulder, a thick C-pillar leaning forward, a roof spoiler over an upright
hatch, twin tailpipes. Inside: a dashboard with a binnacle and screen,
front and rear seats, a helmeted driver on the left (left-hand drive), the
steering wheel on its column.

    wheelbase 2.631 m, 61 % front weight, track 1.538 m / 1.516 m
    length 4.268 m, width 1.799 m (2.03 m over the mirrors), height 1.442 m
    225/40 R18 on 7.5J x 18 rims, 340 / 310 mm discs

Run headless:

    blender -b --factory-startup -P tools/blender/golf_gti_render.py -- [--quick] [--out DIR]
        [--view front34|rear34|side|top|cockpit] [--scene track|studio] [--sun DEG] [--exposure EV]

Writes DIR/golf_gti_<scene>_<view>.png (DIR defaults to out/blender). With
`--export [--model FILE] [--quick]` it renders nothing and writes the game
model (tools/blender/game_model.py): data/cars/models/golf_gti_mk7.glb,
which the car file's `[visual] model` names. Axes as the sim
(docs/CONVENTIONS.md): x forward, y left, z up, metres; the origin on the
ground under the CG at design ride height.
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

WHEELBASE = 2.631
WEIGHT_FRONT = 0.61
AXLE_X = [WHEELBASE * (1.0 - WEIGHT_FRONT), -WHEELBASE * WEIGHT_FRONT]  # 1.026, -1.605
TRACK = [1.538, 1.516]
INCH = 0.0254
# 225/40 R18: 0.3186 m unloaded, 0.225 m section, 0.195 m tread
# (data/tires/golf_gti_225_40r18.toml); loaded on the static corner loads
# over the tire's 260 kN/m.
TIRE_R, SECTION, TREAD = 0.3186, 0.225, 0.195
LOADED = [0.302, 0.308]
RIM_R = 18.0 * INCH / 2
RIM_HALF_W = 7.5 * INCH / 2
DISC_R = [0.170, 0.155]
CAMBER = [math.radians(-0.8), math.radians(-1.3)]
STEER = math.radians(8.0)
# Left-hand drive: the driver sits left of the centreline.
DRIVER_Y = 0.37
HEAD = Vector((-0.85, DRIVER_Y, 1.14))
EYE = HEAD + Vector((0.05, 0.0, 0.01))
# Steering wheel: its centre, and the column leaning 25 deg down towards
# the front (the rim's top further from the driver than its bottom).
SW_C = Vector((-0.40, DRIVER_Y, 0.875))
SW_TILT = math.radians(25.0)
SW_R = 0.185

# -------------------------------------------------------------- materials

RED = (0.40, 0.012, 0.010)
PAINT = material("paint", RED, rough=0.35, coat=1.0, coat_rough=0.02)
noise_bump(PAINT, 1400.0, 0.02, 0.0002, target="Coat Normal")
weather(PAINT, (0.12, 0.10, 0.085), 0.35, 9.0, rough_to=0.6, mask=low_on_car(0.30))
GLOSS_BLACK = material("gloss_black", (0.012, 0.012, 0.013), rough=0.12, coat=1.0, coat_rough=0.02)
TRIM = material("trim_black", (0.018, 0.018, 0.019), rough=0.55)
noise_bump(TRIM, 600.0, 0.15)
ARCH = material("arch_liner", (0.022, 0.022, 0.022), rough=0.85)
noise_bump(ARCH, 250.0, 0.3)
weather(ARCH, (0.09, 0.08, 0.065), 0.5, 7.0, rough_to=0.95)
GLASS = material("window_glass", (0.92, 0.95, 0.94), rough=0.02, Transmission_Weight=1.0, IOR=1.52)
HEADLINER = material("headliner", (0.10, 0.10, 0.105), rough=0.95)
CARPET = material("carpet", (0.035, 0.035, 0.037), rough=0.95)
noise_bump(CARPET, 500.0, 0.3)
DASH = material("dash", (0.03, 0.03, 0.032), rough=0.7)
noise_bump(DASH, 900.0, 0.12)
CLOTH = material("seat_cloth", (0.045, 0.045, 0.05), rough=0.9, Sheen_Weight=0.4)
g = Nodes(CLOTH)
tcs = g.add("ShaderNodeTexCoord")
wv = g.add("ShaderNodeTexWave", Scale=60.0, Distortion=0.0, _wave_type="BANDS", _bands_direction="X")
g.l.new(tcs.outputs["Object"], wv.inputs["Vector"])
cm = g.add("ShaderNodeMix", _data_type="RGBA", A=(0.04, 0.04, 0.045, 1), B=(0.075, 0.075, 0.08, 1))
g.l.new(wv.outputs["Fac"], cm.inputs["Factor"])
g.l.new(cm.outputs["Result"], principled(CLOTH).inputs["Base Color"])
BOLSTER = material("seat_bolster", (0.025, 0.025, 0.027), rough=0.6)
STITCH = material("seat_stitch", (0.45, 0.02, 0.02), rough=0.7)
ALU = material("aluminium", (0.6, 0.6, 0.62), rough=0.3, metal=1.0)
CHROME = material("chrome", (0.9, 0.9, 0.92), rough=0.06, metal=1.0)
LAMP = material("lamp_reflector", (0.75, 0.76, 0.78), rough=0.12, metal=0.9, coat=1.0, coat_rough=0.01)
LAMP_TINT = material("lamp_tint", (0.05, 0.05, 0.055), rough=0.1, coat=1.0, coat_rough=0.01)
DRL = material("drl", (0.8, 0.8, 0.8), rough=0.2, Emission_Color=(1.0, 0.97, 0.92, 1), Emission_Strength=4.0)
TAIL = material("tail_lens", (0.65, 0.02, 0.015), rough=0.08, coat=1.0, coat_rough=0.01)
TAIL_DARK = material("tail_smoke", (0.025, 0.004, 0.004), rough=0.08, coat=1.0, coat_rough=0.01)
FOG = material("rear_fog", (0.2, 0.0, 0.0), rough=0.2, Emission_Color=(1.0, 0.02, 0.01, 1), Emission_Strength=6.0)
AMBER = material("amber_lens", (0.55, 0.22, 0.0), rough=0.1, coat=1.0, coat_rough=0.01)
SCREEN = material("screen", (0.0, 0.0, 0.0), rough=0.08, Emission_Color=(0.25, 0.45, 0.8, 1), Emission_Strength=0.6)
DIAL = material("dial_face", (0.01, 0.01, 0.012), rough=0.3)
DIAL_RING = material("dial_ring", (0.7, 0.7, 0.72), rough=0.3, metal=0.8)
NEEDLE = material("needle", (0.2, 0.0, 0.0), rough=0.3, Emission_Color=(1.0, 0.15, 0.05, 1), Emission_Strength=2.0)
PLATE = material("plate", (0.85, 0.85, 0.82), rough=0.4)
PLATE_TEXT = material("plate_text", (0.015, 0.015, 0.015), rough=0.4)
MIRROR = material("mirror_glass", (0.85, 0.86, 0.88), rough=0.0, metal=1.0)
HELMET = material("helmet", (0.75, 0.76, 0.78), rough=0.25, coat=1.0, coat_rough=0.02)
VISOR = material("visor", (0.01, 0.01, 0.012), rough=0.03, metal=0.6, Thin_Film_Thickness=520.0, Thin_Film_IOR=1.9)
SUIT = material("suit", (0.03, 0.035, 0.05), rough=0.8, Sheen_Weight=0.5)
RIM_PAINT = material("rim_silver", (0.55, 0.56, 0.58), rough=0.22, metal=1.0, coat=0.6, coat_rough=0.05)
weather(RIM_PAINT, (0.10, 0.085, 0.07), 0.45, 25.0, rough_to=0.55)
CAP = material("centre_cap", (0.02, 0.02, 0.022), rough=0.3, coat=1.0)
DISC = material("disc_iron", (0.32, 0.31, 0.30), rough=0.45, metal=0.9)
g = Nodes(DISC)
tcd = g.add("ShaderNodeTexCoord")
wd = g.add("ShaderNodeTexWave", Scale=180.0, Distortion=1.5, _wave_type="RINGS")
g.l.new(tcd.outputs["Object"], wd.inputs["Vector"])
bd = g.add("ShaderNodeBump", Strength=0.15, Distance=0.0005)
g.l.new(wd.outputs["Fac"], bd.inputs["Height"])
g.l.new(bd.outputs["Normal"], principled(DISC).inputs["Normal"])
weather(DISC, (0.20, 0.08, 0.04), 0.4, 18.0, rough_to=0.8)
HUB = material("hub", (0.12, 0.12, 0.12), rough=0.6, metal=0.6)
LETTERING = material("tire_lettering", (0.07, 0.07, 0.07), rough=0.45)


def tire_rubber(name):
    """A road tire: satin sidewalls, the tread a touch duller and scuffed."""
    m = material(name, (0.028, 0.028, 0.03), rough=0.75)
    g = Nodes(m)
    tc = g.add("ShaderNodeTexCoord")
    nz = g.add("ShaderNodeTexNoise", Scale=220.0, Detail=6.0)
    g.l.new(tc.outputs["Object"], nz.inputs["Vector"])
    b = g.add("ShaderNodeBump", Strength=0.2, Distance=0.0006)
    g.l.new(nz.outputs["Fac"], b.inputs["Height"])
    g.l.new(b.outputs["Normal"], principled(m).inputs["Normal"])
    weather(m, (0.06, 0.055, 0.05), 0.12, 14.0, rough_to=0.9)
    return m


RUBBER = tire_rubber("tire_rubber")

# --------------------------------------------------------------- helpers


def polygon_mesh(pts):
    """A flat polygon (xy) as a mesh, for a decal: wound counter-clockwise
    whichever way `pts` run, so its face is to +z (the sim culls back
    faces)."""
    area = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    if area < 0:
        pts = list(reversed(pts))
    bm = bmesh.new()
    bm.faces.new([bm.verts.new((x, y, 0.0)) for x, y in pts])
    me = bpy.data.meshes.new("polygon")
    bm.to_mesh(me)
    bm.free()
    return me


def rounded_rect(w, h, r, n=6):
    """Corners of a w x h rectangle with radius r, centred, counter-clockwise."""
    pts = []
    for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0), (-w / 2 + r, h / 2 - r, 90), (-w / 2 + r, -h / 2 + r, 180), (w / 2 - r, -h / 2 + r, 270)):
        for k in range(n + 1):
            a = math.radians(a0 + 90 * k / n)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


# Decal frames: the polygon's (u, v) plane onto the car's faces.
FRONT = Matrix(((0, 0, 1, 0), (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))  # u -> y, v -> z, normal +x
REAR = Matrix(((0, 0, -1, 0), (-1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))  # u -> -y, v -> z, normal -x


def side_frame(side):
    """u -> -x on the left (forwards as seen from the left: u to the left
    of the picture is the car's front), v -> z, normal out (+y left)."""
    if side > 0:
        return Matrix(((-1, 0, 0, 0), (0, 0, 1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
    return Matrix(((1, 0, 0, 0), (0, 0, -1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


def lamp_at_every_level(ob):
    """Keep a lamp laid on as a decal in the coarser levels too (they leave
    decals out): the rain light must show at any distance."""
    ob["decal"] = False
    return ob


# The ends' decals stand a millimetre prouder than their layering needs,
# against the coarser levels' reduction of the paint on the rounded corners.
END_LIFT = 0.001


def on_front(name, pts, x, mat, target, lift, y=0.0, z=0.0):
    return decal(name, polygon_mesh(pts), mat, Matrix.Translation((x, y, z)) @ FRONT, target, lift + END_LIFT)


def on_rear(name, pts, x, mat, target, lift, y=0.0, z=0.0):
    return decal(name, polygon_mesh(pts), mat, Matrix.Translation((x, y, z)) @ REAR, target, lift + END_LIFT)


# ---------------------------------------------------------------- bodywork



def section_profile(hw, bot, top):
    """A lower-body section, (y, z) round from the bottom centre over the
    left side to the top centre: a flat floor, the sill's radius, the door
    upright to the crease, the flank leaning in above it to the shoulder's
    radius, the bonnet (or deck) crowned a little. A fixed count of points
    per stretch, so every section has as many and the crease is a row."""
    h = top - bot
    r_b = min(0.10, 0.28 * h, 0.4 * hw)
    zc = bot + 0.80 * h
    lean = min(0.032, 0.06 * hw)
    r_s = min(0.06, 0.15 * h, 0.25 * hw)
    crown = 0.012
    pts = []

    def seg(a, b, n, last=False):
        for k in range(n + (1 if last else 0)):
            t = k / n
            pts.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))

    def arc(c, r, a0, a1, n):
        for k in range(n):
            a = math.radians(a0 + (a1 - a0) * k / n)
            pts.append((c[0] + r * math.cos(a), c[1] + r * math.sin(a)))

    seg((0.0, bot), (hw - r_b, bot), 8)
    arc((hw - r_b, bot + r_b), r_b, -90.0, 0.0, 14)
    seg((hw, bot + r_b), (hw, zc), 10)
    seg((hw, zc), (hw - lean, top - crown - r_s), 8)
    arc((hw - lean - r_s, top - crown - r_s), r_s, 0.0, 90.0, 14)
    # The crown: top at the centre, `crown` lower at the shoulder.
    y0 = hw - lean - r_s
    for k in range(13):
        y = y0 * (1 - k / 12)
        pts.append((y, top - crown * (y / y0) ** 2))
    return pts


def profile_loft(name, sections, mat, step=0.012, angle=9.0):
    """The lower body through `section_profile`s along x (Catmull-Rom
    between the (x, half width, bottom, top) sections), capped at both
    ends."""
    dense = densify([s[:4] for s in sections], step)
    bm = bmesh.new()
    rings = []
    for x, hw, bot, top in dense:
        half = section_profile(hw, bot, top)
        # Round from the bottom centre: the left half up, the right half
        # back down (mirrored), without repeating the centre points.
        ring = half + [(-y, z) for y, z in reversed(half[1:-1])]
        rings.append([bm.verts.new((x, y, z)) for y, z in ring])
    n = len(rings[0])
    for a, b in zip(rings, rings[1:]):
        for k in range(n):
            k1 = (k + 1) % n
            bm.faces.new((a[k], a[k1], b[k1], b[k]))
    for ring, (x, hw, bot, top) in ((rings[0], dense[0]), (rings[-1], dense[-1])):
        c = bm.verts.new((x, 0.0, 0.5 * (bot + top)))
        for k in range(n):
            bm.faces.new((ring[k], ring[(k + 1) % n], c))
    return obj_from_bm(name, bm, mat, angle)


# The lower body (x, half width, bottom, top): bumper to bumper up to the
# shoulder; the top is the bonnet in front, the tail deck behind.
LOWER = [
    (1.905, 0.42, 0.30, 0.62, 3.0),
    (1.89, 0.62, 0.22, 0.70, 4.0),
    (1.86, 0.74, 0.19, 0.75, 5.0),
    (1.80, 0.82, 0.175, 0.78, 5.5),
    (1.70, 0.865, 0.17, 0.80, 6.0),
    (1.55, 0.885, 0.17, 0.83, 6.5),
    (1.30, 0.895, 0.17, 0.86, 7.0),
    (1.026, 0.90, 0.17, 0.885, 7.0),
    (0.75, 0.90, 0.17, 0.92, 7.0),
    (0.40, 0.90, 0.17, 0.975, 7.0),
    (0.00, 0.90, 0.17, 0.995, 7.0),
    (-0.80, 0.90, 0.17, 1.010, 7.0),
    (-1.605, 0.895, 0.17, 1.020, 7.0),
    (-1.95, 0.88, 0.19, 1.020, 7.0),
    (-2.20, 0.86, 0.22, 1.010, 7.0),
    (-2.32, 0.83, 0.25, 0.995, 6.5),
    (-2.36, 0.79, 0.29, 0.970, 5.5),
    (-2.375, 0.70, 0.33, 0.930, 4.5),
    (-2.385, 0.62, 0.38, 0.890, 4.0),
]
# (Not "body": that is the export's name for the joined part.)
body = profile_loft("lower_body", LOWER, PAINT)

# The cabin hollowed out of it: floor, door cards, the humps over the rear
# wheels; and the wheel wells (liners).
boolean(body, box("cabin_cut", (-0.30, 0.0, 1.015), (1.80, 1.46, 1.37), CARPET))
boolean(body, box("rear_cabin_cut", (-1.59, 0.0, 1.015), (0.80, 1.14, 1.37), CARPET))
boolean(body, box("rear_cabin_top_cut", (-1.59, 0.0, 1.215), (0.80, 1.46, 0.97), CARPET))
# Each well wider inside than its lip (the steered tire sweeps the well;
# the lip sits close over the tread).
WELL = [0.39, 0.375]
LIP = [0.375, 0.355]
for axle in (0, 1):
    for side in (1, -1):
        inner = 0.43 if axle == 0 else 0.57
        w = cylinder_y(f"well_{axle}_{side}", WELL[axle], side * inner, side * 0.875, ARCH, segs=96)
        w.location = (AXLE_X[axle], 0.0, LOADED[axle])
        boolean(body, w)
        lip = cylinder_y(f"lip_{axle}_{side}", LIP[axle], side * 0.86, side * 1.3, ARCH, segs=128)
        lip.location = (AXLE_X[axle], 0.0, LOADED[axle])
        boolean(body, lip)
smooth_by_angle(body.data, 9)


# The greenhouse (x, half width at the belt, belt height, roof, exponent):
# the upper half of each superellipse from belt to belt over the roof,
# dipped into the shoulder. The windscreen rakes 28 deg, the hatch 47.
HOUSE = [
    (0.78, 0.60, 0.905, 0.910, 2.4),
    (0.72, 0.68, 0.920, 0.965, 2.6),
    (0.55, 0.72, 0.935, 1.060, 2.8),
    (0.35, 0.75, 0.945, 1.175, 3.0),
    (0.12, 0.765, 0.955, 1.290, 3.1),
    (-0.10, 0.775, 0.962, 1.385, 3.2),
    (-0.35, 0.78, 0.968, 1.430, 3.3),
    (-0.80, 0.78, 0.975, 1.442, 3.3),
    (-1.35, 0.775, 0.985, 1.432, 3.3),
    (-1.75, 0.76, 0.990, 1.410, 3.2),
    (-1.93, 0.74, 0.990, 1.370, 3.0),
    (-2.10, 0.70, 0.995, 1.250, 2.8),
    (-2.24, 0.66, 0.990, 1.080, 2.6),
    (-2.31, 0.62, 0.975, 0.980, 2.4),
]
DIP = 0.07
# The windscreen's sides (the A-pillars' inner edge) as a share of the arc
# from the belt, each side; the black band round the glass inside them.
WS_EDGE, WS_TRIM = 0.205, 0.185


def arc(hw, zb, hh, n, count=720):
    """The upper superellipse from the left belt over the roof to the right,
    starting DIP below the belt: [(y, z)] and the cumulative length."""
    s0 = min((DIP / hh) ** (n / 2), 0.6)
    t0 = math.asin(s0)
    pts = []
    for k in range(count + 1):
        t = -t0 + (math.pi + 2 * t0) * k / count
        c, s = math.cos(t), math.sin(t)
        pts.append((hw * math.copysign(abs(c) ** (2 / n), c), zb + hh * math.copysign(abs(s) ** (2 / n), s)))
    lengths = [0.0]
    for a, b in zip(pts, pts[1:]):
        lengths.append(lengths[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return pts, lengths


def at_fraction(pts, lengths, f):
    target = f * lengths[-1]
    lo, hi = 0, len(lengths) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        lo, hi = (mid, hi) if lengths[mid] < target else (lo, mid)
    t = 0.0 if lengths[hi] == lengths[lo] else (target - lengths[lo]) / (lengths[hi] - lengths[lo])
    a, b = pts[lo], pts[hi]
    return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t


ROWS = sorted({round(k / 200, 6) for k in range(201)} | {WS_TRIM, WS_EDGE, 1 - WS_EDGE, 1 - WS_TRIM})

# Window edges in side view (x, z), as lines a x + b z = c, and the planes
# through them across the car: the mesh is cut along each so the glass and
# its black surround have straight edges.


def line(p, q):
    """(nx, nz, d) of the line through p and q: nx x + nz z = d, the normal
    turned so the side towards larger z (or larger x) is positive."""
    dx, dz = q[0] - p[0], q[1] - p[1]
    nx, nz = -dz, dx
    ln = math.hypot(nx, nz)
    nx, nz = nx / ln, nz / ln
    if nz < 0 or (nz == 0 and nx < 0):
        nx, nz = -nx, -nz
    return nx, nz, nx * p[0] + nz * p[1]


def offset(l, d):
    return l[0], l[1], l[2] + d


TRIM_W = 0.022
# Front door glass: the A-pillar line at its front, the beltline below, the
# roof rail above, the B-pillar behind.
A_LINE = line((0.56, 0.99), (-0.14, 1.345))        # positive: ahead/above it
BELT = line((0.60, 0.995), (-1.70, 1.025))          # positive: above it
RAIL = line((0.00, 1.352), (-1.60, 1.340))          # positive: above it
B_FRONT, B_REAR = -0.86, -0.94                      # the B-pillar (x)
C_LINE = line((-1.62, 1.03), (-1.44, 1.34))        # positive: ahead of it/above
HEADER = line((-0.12, 1.39), (-0.08, 1.20))         # the windscreen's top (x on the roof)
HATCH_TOP, HATCH_BOTTOM, HATCH_HALF = -1.93, 1.06, 0.53


def side_of(l, x, z):
    return l[0] * x + l[1] * z - l[2]


def classify(c, f):
    """What a greenhouse face is: glass, trim, paint or hidden (below the
    belt in the shoulder). `c` its centre, `f` its arc fraction."""
    x, y, z = c
    if z < 0.97:
        return "hidden"
    side = f < 0.5
    edge = min(f, 1 - f)
    # Windscreen: ahead of the header, between the A-pillars.
    a_header = side_of(HEADER, x, z)
    if x > -0.20 and a_header > 0 and edge > WS_EDGE and z > 0.975:
        return "glass" if a_header > TRIM_W * 0.5 and z > 0.995 else "trim"
    if x > -0.22 and side_of(HEADER, x, z) > -TRIM_W and edge > WS_TRIM and z > 0.97:
        return "trim"
    # Hatch glass.
    if x < HATCH_TOP and abs(y) < HATCH_HALF and z > HATCH_BOTTOM:
        return "glass" if x < HATCH_TOP - TRIM_W and abs(y) < HATCH_HALF - TRIM_W and z > HATCH_BOTTOM + TRIM_W else "trim"
    if x < HATCH_TOP + TRIM_W and abs(y) < HATCH_HALF + TRIM_W and z > HATCH_BOTTOM - TRIM_W:
        return "trim"
    # Side glass: between the A-pillar and the C-pillar, belt to rail; the
    # B-pillar black between the doors.
    if edge < WS_EDGE:
        a, b, r = side_of(A_LINE, x, z), side_of(BELT, x, z), side_of(RAIL, x, z)
        cl = side_of(C_LINE, x, z)
        inside = lambda m: a < -m and b > m and r < -m and cl < -m
        if inside(0.0):
            if B_REAR - TRIM_W < x < B_FRONT + TRIM_W:
                return "trim"
            return "glass" if inside(TRIM_W) else "trim"
        if inside(-TRIM_W):
            return "trim"
    return "paint"


def greenhouse(sections):
    dense = densify(sections, 0.010)
    bm = bmesh.new()
    # Each vertex keeps its arc fraction (the cuts below interpolate it).
    frac = bm.verts.layers.float.new("frac")
    rings = []
    for x, hw, zb, top, n in dense:
        pts, lengths = arc(hw, zb, max(top - zb, 0.004), n)
        ring = []
        for f in ROWS:
            v = bm.verts.new((x, *at_fraction(pts, lengths, f)))
            v[frac] = f
            ring.append(v)
        rings.append(ring)
    faces = []
    for r0, r1 in zip(rings, rings[1:]):
        for k in range(len(ROWS) - 1):
            faces.append(bm.faces.new((r0[k], r1[k], r1[k + 1], r0[k + 1])))
    bm.normal_update()
    crown = faces[len(faces) // 2]
    if crown.normal.z < 0:
        for fc in faces:
            fc.normal_flip()
    # Straight edges on the glass: cut along each window line's plane (and
    # its trim's), then sort the faces.
    planes = []
    for l in (A_LINE, BELT, RAIL, C_LINE, HEADER):
        for d in (0.0, TRIM_W, -TRIM_W):
            nx, nz, c = offset(l, d)
            planes.append(((nx * c, 0.0, nz * c), (nx, 0.0, nz)))
    for xb in (B_FRONT, B_REAR, B_FRONT + TRIM_W, B_REAR - TRIM_W, HATCH_TOP, HATCH_TOP - TRIM_W, HATCH_TOP + TRIM_W):
        planes.append(((xb, 0, 0), (1, 0, 0)))
    for zb in (HATCH_BOTTOM, HATCH_BOTTOM + TRIM_W, HATCH_BOTTOM - TRIM_W):
        planes.append(((0, 0, zb), (0, 0, 1)))
    for yb in (HATCH_HALF, HATCH_HALF - TRIM_W, HATCH_HALF + TRIM_W):
        for s in (1, -1):
            planes.append(((0, s * yb, 0), (0, 1, 0)))
    for co, no in planes:
        bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], dist=1e-5, plane_co=co, plane_no=no)
    bm.normal_update()
    out = {"glass": [], "trim": [], "paint": [], "hidden": []}
    for fc in bm.faces:
        f = sum(v[frac] for v in fc.verts) / len(fc.verts)
        out[classify(fc.calc_center_median(), f)].append(fc)
    return bm, out


def split(bm, faces, name, mat, inner=None, thickness=0.02):
    """The faces as an object of `mat`; with `inner`, a lining `thickness`
    inside them (the headliner, the pillars' trim) facing the cabin."""
    nb = bmesh.new()
    vmap = {}
    for fc in faces:
        vs = []
        for v in fc.verts:
            if v not in vmap:
                vmap[v] = nb.verts.new(v.co)
            vs.append(vmap[v])
        nb.faces.new(vs)
    if inner is not None:
        imap = {}
        for fc in faces:
            vs = []
            for v in fc.verts:
                if v not in imap:
                    imap[v] = nb.verts.new(v.co - v.normal * thickness)
                vs.append(imap[v])
            f2 = nb.faces.new(list(reversed(vs)))
            f2.material_index = 1
    me = bpy.data.meshes.new(name)
    nb.to_mesh(me)
    nb.free()
    me.materials.append(mat)
    if inner is not None:
        me.materials.append(inner)
    smooth_by_angle(me, 40)
    return link(bpy.data.objects.new(name, me))


hbm, zones = greenhouse(HOUSE)
roof = split(hbm, zones["paint"] + zones["hidden"], "greenhouse", PAINT, inner=HEADLINER)
split(hbm, zones["trim"], "window_trim", GLOSS_BLACK, inner=HEADLINER)
split(hbm, zones["glass"], "windows", GLASS)
hbm.free()

# Roof spoiler over the hatch: a blade in the paint with a black lip.
bm = bmesh.new()
SPOILER = [(-1.78, 1.420), (-1.90, 1.405), (-1.99, 1.383), (-2.005, 1.374), (-1.92, 1.385), (-1.80, 1.405)]
rows = [[bm.verts.new((x, y, z)) for x, z in SPOILER] for y in (-0.56, 0.56)]
for k in range(len(SPOILER)):
    k1 = (k + 1) % len(SPOILER)
    bm.faces.new((rows[0][k], rows[1][k], rows[1][k1], rows[0][k1]))
bm.faces.new(rows[0])
bm.faces.new(list(reversed(rows[1])))
obj_from_bm("spoiler", bm, PAINT, 35)

# ------------------------------------------------------------- front, rear

SHUT = material("shut_line", (0.008, 0.008, 0.008), rough=0.7)
# Bumper-level details laid on the paint (decals: they follow its curve).
on_front("grille", rounded_rect(0.80, 0.06, 0.02), 1.98, GLOSS_BLACK, body, 0.0015, z=0.585)
for side in (1, -1):
    # A slim headlamp each side, running round the corner; the daytime
    # light along its lower edge.
    lamp = [(0.0, 0.0), (0.36, 0.0), (0.40, 0.035), (0.38, 0.105), (0.0, 0.085)]
    lamp = [(side * (0.41 + u), v) for u, v in lamp]
    on_front(f"headlamp_{side}", lamp, 1.98, LAMP_TINT, body, 0.002, z=0.535)
    inner = [(side * (0.43 + u), v) for u, v in [(0.0, 0.025), (0.30, 0.025), (0.33, 0.085), (0.0, 0.072)]]
    on_front(f"headlamp_reflector_{side}", inner, 1.98, LAMP, body, 0.0028, z=0.535)
    drl = [(side * (0.43 + u), v) for u, v in [(0.0, 0.0), (0.33, 0.0), (0.345, 0.010), (0.0, 0.010)]]
    lamp_at_every_level(on_front(f"drl_{side}", drl, 1.98, DRL, body, 0.0034, z=0.547))
    # Fog lamp housings low at the corners.
    on_front(f"fog_surround_{side}", rounded_rect(0.16, 0.07, 0.03), 1.98, GLOSS_BLACK, body, 0.0015, y=side * 0.66, z=0.36)
# The lower intake: a wide trapezoid in honeycomb black.
HONEY = material("honeycomb", (0.015, 0.015, 0.016), rough=0.45)
g = Nodes(HONEY)
tch = g.add("ShaderNodeTexCoord")
vor = g.add("ShaderNodeTexVoronoi", Scale=55.0, _feature="DISTANCE_TO_EDGE")
g.l.new(tch.outputs["Object"], vor.inputs["Vector"])
mr = g.add("ShaderNodeMapRange", **{"From Min": 0.0, "From Max": 0.08, "To Min": 0.06, "To Max": 0.0})
g.l.new(vor.outputs["Distance"], mr.inputs["Value"])
hb = g.add("ShaderNodeBump", Strength=0.8, Distance=0.004)
g.l.new(mr.outputs["Result"], hb.inputs["Height"])
g.l.new(hb.outputs["Normal"], principled(HONEY).inputs["Normal"])
on_front("lower_intake", [(-0.46, 0.0), (0.46, 0.0), (0.42, 0.10), (-0.42, 0.10)], 1.98, HONEY, body, 0.0015, z=0.295)
on_front("splitter", [(-0.80, 0.0), (0.80, 0.0), (0.78, 0.04), (-0.78, 0.04)], 1.98, TRIM, body, 0.0015, z=0.19)
on_front("front_plate", rounded_rect(0.50, 0.11, 0.008), 1.98, PLATE, body, 0.0025, z=0.445)
decal("front_plate_text", decal_mesh_from_text("APX 267", 0.075, 0.002), PLATE_TEXT,
      Matrix.Translation((1.98, 0.0, 0.445)) @ FRONT, body, 0.0035 + END_LIFT)

# Rear: tail lamps across the corners, the plate in the hatch, the fog lamp
# (lit in the wet: the rain light), a black diffuser with twin tailpipes.
for side in (1, -1):
    tail = [(0.0, 0.0), (0.30, -0.02), (0.40, 0.0), (0.40, 0.11), (0.03, 0.12)]
    tail = [(side * (0.32 + u), v) for u, v in tail]
    on_rear(f"tail_lamp_{side}", tail, -2.45, TAIL_DARK, body, 0.002, z=0.80)
    inner = [(side * (0.36 + u), v) for u, v in [(0.0, 0.035), (0.30, 0.022), (0.33, 0.035), (0.33, 0.085), (0.0, 0.090)]]
    on_rear(f"tail_light_bar_{side}", inner, -2.45, TAIL, body, 0.003, z=0.80)
    on_rear(f"reflector_{side}", rounded_rect(0.14, 0.025, 0.01), -2.45, TAIL, body, 0.0015, y=side * 0.68, z=0.40)
on_rear("rear_plate", rounded_rect(0.50, 0.11, 0.008), -2.45, PLATE, body, 0.0025, z=0.665)
decal("rear_plate_text", decal_mesh_from_text("APX 267", 0.075, 0.002), PLATE_TEXT,
      Matrix.Translation((-2.45, 0.0, 0.665)) @ REAR, body, 0.0035 + END_LIFT)
# The hatch's shut line: across above the bumper, up both sides inside the
# lamps.
for k, (a, b) in enumerate((((-0.60, 0.585), (0.60, 0.585)), ((0.60, 0.585), (0.62, 0.80)), ((-0.60, 0.585), (-0.62, 0.80)))):
    d = Vector((b[0] - a[0], b[1] - a[1]))
    w = Vector((-d.y, d.x)).normalized() * 0.002
    quad = [(a[0] - w.x, a[1] - w.y), (b[0] - w.x, b[1] - w.y), (b[0] + w.x, b[1] + w.y), (a[0] + w.x, a[1] + w.y)]
    if d.cross(w) < 0:
        quad.reverse()
    on_rear(f"hatch_shut_{k}", quad, -2.45, SHUT, body, 0.0006)
on_rear("diffuser", [(-0.66, 0.0), (0.66, 0.0), (0.60, 0.09), (-0.60, 0.09)], -2.45, TRIM, body, 0.0015, z=0.36)
lamp_at_every_level(on_rear("rear_fog", rounded_rect(0.10, 0.03, 0.01), -2.45, FOG, body, 0.003, y=DRIVER_Y + 0.08, z=0.405))
on_rear("reverse_lamp", rounded_rect(0.10, 0.03, 0.01), -2.45, LAMP, body, 0.003, y=-(DRIVER_Y + 0.08), z=0.405)
for side in (1, -1):
    tube(f"tailpipe_{side}", [(-2.20, side * 0.56, 0.255), (-2.405, side * 0.56, 0.255)], 0.042, CHROME, caps=False)
    tube(f"tailpipe_inner_{side}", [(-2.25, side * 0.56, 0.255), (-2.40, side * 0.56, 0.255)], 0.036, TRIM, caps=True)

# Sides: door shut lines, handles, black sills and window bases, the fuel
# flap on the right.
for side in (1, -1):
    m = side_frame(side)
    # Shut lines (x, z) to (x, z): the front door's leading edge, the B
    # line, the rear door's trailing edge up from the arch.
    for k, (p, q) in enumerate((((0.58, 0.24), (0.58, 0.985)), ((-0.90, 0.22), (-0.90, 1.0)), ((-1.20, 0.69), (-1.24, 0.80)),
                                ((-1.24, 0.80), (-1.60, 1.01)))):
        d = Vector((q[0] - p[0], q[1] - p[1]))
        nrm = Vector((-d.y, d.x)).normalized() * 0.002
        quad = [(-(p[0] - nrm.x), p[1] - nrm.y), (-(q[0] - nrm.x), q[1] - nrm.y), (-(q[0] + nrm.x), q[1] + nrm.y), (-(p[0] + nrm.x), p[1] + nrm.y)]
        if side < 0:
            quad = [(-u, v) for u, v in reversed(quad)]
        decal(f"shut_{side}_{k}", polygon_mesh(quad), SHUT, Matrix.Translation((0.0, side * 1.0, 0.0)) @ m, body, 0.0006)
    for xs in (-0.70, -1.45):
        decal(f"handle_{side}_{xs}", polygon_mesh(rounded_rect(0.16, 0.03, 0.012)), PAINT,
              Matrix.Translation((xs, side * 1.0, 0.87)) @ m, body, 0.006)
        decal(f"handle_recess_{side}_{xs}", polygon_mesh(rounded_rect(0.18, 0.045, 0.02)), SHUT,
              Matrix.Translation((xs, side * 1.0, 0.87)) @ m, body, 0.0008)
    decal(f"sill_{side}", polygon_mesh([(-0.84, -0.04), (0.84, -0.04), (0.84, 0.04), (-0.84, 0.04)]), TRIM,
          Matrix.Translation((-0.30, side * 1.0, 0.24)) @ m, body, 0.0015)
decal("fuel_flap", polygon_mesh([(0.08 * math.cos(a / 16 * math.tau), 0.08 * math.sin(a / 16 * math.tau)) for a in range(16)]), SHUT,
      Matrix.Translation((-1.97, -1.0, 0.88)) @ side_frame(-1), body, 0.0006)

# Door mirrors: a housing on a short arm off each door's front corner, the
# glass aimed as the procedural car's are (the driver sees back along the
# flank): halfway between the eye and a line back past the car's side. The
# glass pitches as well as yaws: the eye is above it and well behind.
for side in (1, -1):
    pod_c = Vector((0.47, side * 1.00, 1.045))
    glass_c = pod_c + Vector((-0.072, 0.0, 0.0))
    to_eye = (EYE - glass_c).normalized()
    aim = Vector((-1.0, side * 0.06, -0.02)).normalized()
    n = (to_eye + aim).normalized()
    yaw = math.atan2(-n.y, -n.x)
    turn = Matrix.Rotation(yaw, 3, "Z")
    pod = ellipsoid(f"mirror_{side}", pod_c, (0.07, 0.125, 0.07), PAINT)
    pod.rotation_euler = (0.0, 0.0, yaw)
    box(f"mirror_arm_{side}", (0.50, side * 0.895, 1.015), (0.12, 0.12, 0.04), GLOSS_BLACK, bevel=0.012)
    face = Vector((-1.0, 0.0, 0.0)).rotation_difference(n).to_euler()
    box(f"mirror_glass_{side}", pod_c + turn @ (glass_c - pod_c), (0.003, 0.215, 0.11), MIRROR, rot=face)
    box(f"mirror_repeater_{side}", pod_c + Vector((0.02, side * 0.075, -0.045)), (0.05, 0.05, 0.008), AMBER, rot=(0.0, 0.0, yaw))

# ------------------------------------------------------------------ cabin

# Dashboard: a soft moulding from under the windscreen back to the
# driver's knees, the binnacle over the dials, the screen in the middle.
dash, _ = loft("dashboard", [(0.70, 0.40, 0.70, 0.93, 4.0), (0.58, 0.70, 0.55, 0.955, 5.0), (0.30, 0.72, 0.55, 0.975, 5.0),
                             (0.02, 0.71, 0.60, 0.95, 4.0), (-0.05, 0.69, 0.66, 0.89, 3.0), (-0.075, 0.60, 0.70, 0.85, 2.6),
                             (-0.085, 0.36, 0.73, 0.82, 2.4)], DASH, around=96, step=0.02, angle=40)
binnacle, _ = loft("binnacle", [(0.16, 0.17, 0.92, 1.03, 2.6, DRIVER_Y), (0.02, 0.17, 0.92, 1.03, 2.6, DRIVER_Y),
                                (-0.03, 0.16, 0.93, 1.012, 2.4, DRIVER_Y)], DASH, around=64, step=0.02, angle=40)
for k, dy in enumerate((0.075, -0.075)):
    c = Vector((-0.025, DRIVER_Y + dy, 0.955))
    face = cylinder_y(f"dial_{k}", 0.055, 0.0, 0.004, DIAL, segs=48)
    face.location = c
    face.rotation_euler = (0, 0, math.radians(-90))
    ring = lathe(f"dial_ring_{k}", [(0.052, -0.004), (0.06, -0.004), (0.06, 0.006), (0.052, 0.006)], DIAL_RING, segs=48, closed=True)
    ring.location = c
    ring.rotation_euler = (0, 0, math.radians(-90))
    box(f"needle_{k}", c + Vector((-0.006, 0.0, 0.015)), (0.002, 0.004, 0.04), NEEDLE, rot=(math.radians(35 if k else -40), 0, 0))
box("screen", (-0.045, 0.0, 0.875), (0.012, 0.22, 0.13), SCREEN, rot=(0, math.radians(-12), 0))
box("screen_bezel", (-0.04, 0.0, 0.875), (0.012, 0.24, 0.15), GLOSS_BLACK, bevel=0.003, rot=(0, math.radians(-12), 0))
for side in (1, -1):
    box(f"vent_{side}", (-0.05, side * 0.62, 0.88), (0.012, 0.10, 0.05), GLOSS_BLACK, bevel=0.003)
box("console", (-0.40, 0.0, 0.48), (0.90, 0.20, 0.30), DASH, bevel=0.03)
box("console_front", (-0.10, 0.0, 0.66), (0.34, 0.22, 0.22), DASH, bevel=0.03, rot=(0, math.radians(-30), 0))
tube("gear_lever", [(-0.42, 0.0, 0.63), (-0.44, 0.0, 0.72)], 0.010, ALU)
ellipsoid("gear_knob", (-0.445, 0.0, 0.74), (0.028, 0.028, 0.032), BOLSTER)
box("gear_boot", (-0.42, 0.0, 0.632), (0.09, 0.07, 0.01), BOLSTER, bevel=0.004)
tube("handbrake", [(-0.62, 0.0, 0.64), (-0.82, 0.0, 0.66)], 0.016, BOLSTER)

# Steering wheel: a thick rim on three spokes, a hub with no badge; the
# column into the dash. Built about its own axis (y), then turned onto the
# column (x along it, forwards and down).
SW_ROT = Matrix.Rotation(SW_TILT, 4, "Y") @ Matrix.Rotation(math.radians(-90), 4, "Z")
circle = [(SW_R + 0.016 * math.cos(a / 16 * math.tau), 0.016 * math.sin(a / 16 * math.tau) * 1.25) for a in range(16)]
sw_parts = []
rim = lathe("sw_rim", circle, BOLSTER, segs=72, closed=True, angle=60)
sw_parts.append(rim)
hub = lathe("sw_hub", [(0.0, -0.035), (0.055, -0.035), (0.065, -0.01), (0.06, 0.012), (0.0, 0.018)], BOLSTER, segs=48)
sw_parts.append(hub)
for k, ang in enumerate((90.0, 270.0, 180.0)):
    a = math.radians(ang)
    sp = box(f"sw_spoke_{k}", (0.12 * math.cos(a), 0.0, 0.12 * math.sin(a)), (0.13 if k < 2 else 0.035, 0.022, 0.035 if k < 2 else 0.12), ALU if k == 2 else BOLSTER, bevel=0.008)
    sw_parts.append(sp)
box("sw_stitch", (0.0, 0.0, SW_R + 0.016), (0.012, 0.036, 0.004), STITCH)
sw_parts.append(bpy.data.objects["sw_stitch"])
for o in sw_parts:
    o.matrix_world = Matrix.Translation(SW_C) @ SW_ROT @ o.matrix_world
col_dir = Vector((math.cos(SW_TILT), 0.0, -math.sin(SW_TILT)))
tube("column_shroud", [SW_C + col_dir * 0.04, SW_C + col_dir * 0.36], 0.045, DASH)

# Seats: shaped cloth centres with bolsters, headrests; the rear bench.


def seat(name, y):
    x0 = -0.92
    box(f"{name}_cushion", (x0 + 0.20, y, 0.50), (0.50, 0.36, 0.10), CLOTH, bevel=0.03)
    back = Matrix.Translation((x0 - 0.10, y, 0.85)) @ Matrix.Rotation(math.radians(-18), 4, "Y")
    for side in (1, -1):
        b = box(f"{name}_bolster_{side}", (0, 0, 0), (0.15, 0.09, 0.66), BOLSTER, bevel=0.035)
        b.matrix_world = back @ Matrix.Translation((0.03, side * 0.21, 0.0))
        box(f"{name}_cushion_bolster_{side}", (x0 + 0.20, y + side * 0.22, 0.53), (0.50, 0.09, 0.13), BOLSTER, bevel=0.035)
    b = box(f"{name}_back", (0, 0, 0), (0.12, 0.36, 0.62), CLOTH, bevel=0.03)
    b.matrix_world = back
    s = box(f"{name}_stripe", (0, 0, 0), (0.005, 0.012, 0.5), STITCH)
    s.matrix_world = back @ Matrix.Translation((0.062, 0.0, 0.0))
    h = box(f"{name}_headrest", (0, 0, 0), (0.10, 0.26, 0.17), BOLSTER, bevel=0.035)
    h.matrix_world = back @ Matrix.Translation((-0.01, 0.0, 0.43))


seat("seat_driver", DRIVER_Y)
seat("seat_passenger", -DRIVER_Y)
box("rear_bench", (-1.56, 0.0, 0.47), (0.48, 1.12, 0.14), CLOTH, bevel=0.04)
rb = box("rear_back", (0, 0, 0), (0.12, 1.12, 0.55), CLOTH, bevel=0.04)
rb.matrix_world = Matrix.Translation((-1.84, 0.0, 0.80)) @ Matrix.Rotation(math.radians(-22), 4, "Y")
for y in (-0.38, 0.0, 0.38):
    rh = box(f"rear_headrest_{y}", (0, 0, 0), (0.08, 0.22, 0.13), BOLSTER, bevel=0.03)
    rh.matrix_world = Matrix.Translation((-1.96, y, 1.13)) @ Matrix.Rotation(math.radians(-22), 4, "Y")
box("parcel_shelf", (-2.12, 0.0, 1.0), (0.34, 1.20, 0.012), CARPET)
for side in (1, -1):
    box(f"door_card_top_{side}", (-0.20, side * 0.725, 0.965), (1.40, 0.02, 0.04), DASH, bevel=0.008)
    box(f"armrest_{side}", (-0.70, side * 0.70, 0.75), (0.34, 0.06, 0.05), BOLSTER, bevel=0.015)

# The driver: helmet and visor (a track day), shoulders in the suit.
ellipsoid("helmet", HEAD, (0.14, 0.12, 0.13), HELMET, segs=48)
visor = ellipsoid("visor", HEAD, (0.144, 0.124, 0.134), VISOR, segs=48)
cut = box("visor_window", HEAD + Vector((0.11, 0.0, 0.012)), (0.12, 0.30, 0.062), VISOR)
boolean(visor, cut, op="INTERSECT")
smooth_by_angle(visor.data, 60)
torso = ellipsoid("torso", (0, 0, 0), (0.13, 0.22, 0.28), SUIT)
torso.matrix_world = Matrix.Translation((-0.96, DRIVER_Y, 0.82)) @ Matrix.Rotation(math.radians(-18), 4, "Y")
ellipsoid("neck", HEAD + Vector((-0.04, 0.0, -0.13)), (0.06, 0.06, 0.06), SUIT)

# ------------------------------------------------------------------ wheels


def tire_profile():
    """(r, w): the inboard bead, a bulging sidewall, the shoulder, a flat
    tread with four grooves, back down the outboard side."""
    R, hs, ht = TIRE_R, SECTION / 2, TREAD / 2
    rb = RIM_R + 0.012
    pts = []
    for k in range(9):
        q = k / 8
        r = rb + (R - 0.016 - rb) * q
        w = -(RIM_HALF_W + 0.010 + (hs - RIM_HALF_W - 0.010) * math.sin(math.pi * q * 0.8))
        pts.append((r, w))
    pts.append((R - 0.004, -ht - 0.004))
    grooves = (-0.068, -0.026, 0.026, 0.068)
    w = -ht
    for gc in grooves:
        pts.append((R, w))
        pts.append((R, gc - 0.005))
        pts.append((R - 0.007, gc - 0.004))
        pts.append((R - 0.007, gc + 0.004))
        pts.append((R, gc + 0.005))
        w = gc + 0.005
    pts.append((R, ht))
    pts.append((R - 0.004, ht + 0.004))
    side = [(r, -w) for r, w in reversed(pts[:9])]
    return pts + side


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
    hw = RIM_HALF_W
    tag = f"{'F' if axle == 0 else 'R'}{'L' if side > 0 else 'R'}"
    root = link(bpy.data.objects.new(f"wheel_{tag}", None))
    root.location = (AXLE_X[axle], side * TRACK[axle] / 2, LOADED[axle])
    steer = STEER if axle == 0 else 0.0
    root.rotation_euler = Euler((-CAMBER[axle], 0.0, steer + (0 if side > 0 else math.pi)), "XYZ")

    tire = lathe(f"tire_{tag}", tire_profile(), RUBBER, segs=160, uv_metres=TIRE_R, angle=50)
    parent(tire, root)

    barrel = [(RIM_R + 0.016, -hw - 0.006), (RIM_R + 0.010, -hw - 0.008), (RIM_R + 0.001, -hw + 0.002), (RIM_R, -hw + 0.03),
              (RIM_R - 0.016, -hw + 0.05), (RIM_R - 0.016, hw - 0.05), (RIM_R, hw - 0.03), (RIM_R, hw - 0.004),
              (RIM_R + 0.010, hw + 0.008), (RIM_R + 0.016, hw + 0.006)]
    b = lathe(f"rim_{tag}", barrel, RIM_PAINT, segs=128, angle=50)
    s = b.modifiers.new("solid", "SOLIDIFY")
    s.thickness = 0.004
    s.offset = 1.0
    bake(b)
    parent(b, root)
    # Five twin spokes: a dished face with five wide windows between the
    # pairs and a slot within each.
    face_front = [(0.0, hw - 0.012), (0.07, hw - 0.012), (0.09, hw - 0.018), (0.17, hw - 0.028), (RIM_R - 0.004, hw - 0.022)]
    face_back = [(RIM_R - 0.004, hw - 0.040), (0.17, hw - 0.046), (0.09, hw - 0.036), (0.0, hw - 0.036)]
    face = lathe(f"face_{tag}", face_front + face_back, RIM_PAINT, segs=160, closed=True, angle=40)
    for k in range(5):
        a = 2 * math.pi * (k + 0.5) / 5
        cut = cylinder_y("window", 0.054, hw - 0.08, hw + 0.02, RIM_PAINT, segs=40)
        cut.location = (0.158 * math.sin(a), 0.0, 0.158 * math.cos(a))
        cut.scale = (1.0, 1.0, 1.55)
        cut.rotation_euler = (0, a, 0)
        boolean(face, cut)
        a2 = 2 * math.pi * k / 5
        slot = cylinder_y("slot", 0.009, hw - 0.08, hw + 0.02, RIM_PAINT, segs=24)
        slot.location = (0.165 * math.sin(a2), 0.0, 0.165 * math.cos(a2))
        slot.scale = (1.0, 1.0, 5.0)
        slot.rotation_euler = (0, a2, 0)
        boolean(face, slot)
    smooth_by_angle(face.data, 40)
    parent(face, root)
    cap = cylinder_y(f"cap_{tag}", 0.032, hw - 0.016, hw - 0.006, CAP, segs=32)
    parent(cap, root)
    for k in range(5):
        a = 2 * math.pi * k / 5
        bolt = cylinder_y(f"bolt_{tag}_{k}", 0.0095, hw - 0.03, hw - 0.009, CHROME, segs=6)
        bolt.location = (0.05 * math.sin(a), 0.0, 0.05 * math.cos(a))
        parent(bolt, root)
    hubm = cylinder_y(f"hub_{tag}", 0.075, hw - 0.075, hw - 0.04, HUB, segs=32)
    parent(hubm, root)
    disc = lathe(f"disc_{tag}", [(0.09, hw - 0.09), (DISC_R[axle], hw - 0.09), (DISC_R[axle], hw - 0.118), (0.09, hw - 0.118)],
                 DISC, segs=96, closed=True, angle=40)
    parent(disc, root)

    # Sidewall: the maker's name and the size.
    rb = RIM_R + 0.012
    rm = rb + 0.55 * (TIRE_R - rb)
    m = Matrix.Translation((0, SECTION / 2 + 0.008, 0)) @ SIDEWALL
    for k, (txt, at, sz) in enumerate((("KESTREL", 110, 0.018), ("KESTREL", -70, 0.018), ("225/40 R18 91Y", 20, 0.010), ("225/40 R18 91Y", -160, 0.010))):
        decal(f"tire_text_{tag}_{k}", ring_text(txt, rm - 0.006, sz, at), LETTERING, m, tire, 0.0004, par=root)
    return root


for axle in (0, 1):
    for side in (1, -1):
        wheel(axle, side)

# ------------------------------------------------------------------- stage

VIEWS = {
    "front34": dict(loc=(8.6, 5.6, 1.6), target=(0.2, 0.0, 0.65), lens=62),
    "rear34": dict(loc=(-7.6, 5.4, 1.8), target=(-0.4, 0.0, 0.65), lens=62),
    "side": dict(loc=(-0.3, 10.5, 0.8), target=(-0.3, 0.0, 0.70), lens=50),
    "top": dict(loc=(4.6, 3.4, 5.0), target=(-0.2, 0.0, 0.5), lens=55),
    "cockpit": dict(loc=tuple(EYE + Vector((0.0, 0.0, 0.0))), target=tuple(EYE + Vector((3.0, 0.0, -0.35))), lens=16),
}
if "--export" in ARGS:
    # The game model (APE-267): data/cars/models/golf_gti_mk7.glb.
    import game_model  # noqa: E402

    game_model.export_glb(
        os.path.abspath(arg("--model", os.path.join(REPO, "data", "cars", "models", "golf_gti_mk7.glb"))),
        steering=tuple(o.name for o in sw_parts),
        steering_pivot=(tuple(SW_C), Euler((0.0, SW_TILT, 0.0))),
        eye=EYE,
        rain_lights=("rear_fog",),
        quick=QUICK,
    )
else:
    # Cycles refracts at a single glass surface (seen from inside, the raked
    # windscreen reflects totally): a thin slab for the renders. The game
    # model keeps one surface (the sim's glass only reflects).
    sol = bpy.data.objects["windows"].modifiers.new("slab", "SOLIDIFY")
    sol.thickness = 0.004
    if VIEW == "cockpit":
        # The driver's head would fill the lens.
        for name in ("helmet", "visor", "neck"):
            bpy.data.objects[name].hide_render = True
    kit.stage("golf_gti", VIEWS, VIEW, SCENE, repo=REPO, out_dir=OUT, quick=QUICK, exposure=EXPOSURE,
              sun_deg=SUN_DEG, tag=arg("--tag", ""), focus=(0.0, 0.6, 0.6), fstop=5.6)
