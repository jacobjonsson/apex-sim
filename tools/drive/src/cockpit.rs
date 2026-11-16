//! The cockpit as the driver sees it: a steering wheel that turns with the
//! steering-wheel angle, and a small dash (a rev counter, ten shift lights,
//! a gear digit and two warning lamps) on the back of the instrument cowl.
//! Original, generic design for a Formula Ford 1600-class car; procedural,
//! like the rest of the car (`car_model.rs`). The dash panel is carbon
//! fibre, the rev counter behind glass, the steering column brushed steel
//! and the quick-release boss turned aluminium; the driver's hands on the
//! rim are `arms.rs`.
//!
//! Around them (APE-184): toggle switches and a starter button at the
//! dash's two ends, each named on a strip of embossed label tape; a small
//! smoked wind deflector on the cowl, in the driver's line of sight to the
//! road; a suede grip with stitching on the steering wheel's rim. Further
//! down, out of the driver's view but seen from the chase, TV and replay
//! cameras: a six-point harness over the driver's shoulders and lap, and
//! the gear lever on the right, in the gate of the gear selected. The
//! grip, the webbing and the labels are printed into the cockpit's own
//! texture layer ([`print_textures`]), which the car uploads with its
//! liveries (`CarMeshes::cockpit_layers`).
//!
//! Built in the car's *ground frame* (body axes, origin on the ground under
//! the CG at ride height) and posed from a [`Snapshot`] each frame.
//! Rendering only: nothing here feeds back into physics.

use crate::car_model::{SKIN_SIZE, cowl_top};
use crate::scene::{Snapshot, shift_light_rpm};
use crate::skin::{Layout, Strokes, coverage, noise, uv_extent};
use apex_core::math::{Quat, Transform, Vec3};
use apex_render::mesh::{LoftSection, cuboid, lathe, lathe_uv, loft, sphere, superellipse, tube, z_to};
use apex_render::mesh_textures::encode_normal;
use apex_render::{Material, Mesh, MeshId, MeshInstance, MeshTextures, MeshVertex, Renderer, TextureLayers, font};
use std::f64::consts::{PI, TAU};

/// The driver's eye (ground frame): a little ahead of the helmet's centre
/// (`car_model::HELMET`), level with the top of the roll hoop's stays.
pub const EYE: Vec3 = Vec3::new(-0.35, 0.0, 0.85);

// --------------------------------------------------------- steering wheel

/// Centre of the steering wheel's rim (ground frame): 0.45 m ahead of the
/// eye, below the shoulders, low enough that the driver sees the dash and
/// the road over its top.
pub const WHEEL_CENTRE: Vec3 = Vec3::new(0.10, 0.0, 0.58);
/// Column inclination: the rim's top leans forward by this, and the column
/// runs forward and down at it to the dash bulkhead [rad].
pub const COLUMN_TILT: f64 = 24.0 * PI / 180.0;
/// Rim centreline radius [m] (a 10 in, 251 mm wheel over the grip).
pub const RIM_RADIUS: f64 = 0.112;
/// Grip radius (the rim's cross-section) [m].
pub const GRIP_RADIUS: f64 = 0.0135;
/// The hub sits this far forward of the rim's plane (dished wheel) [m].
const DISH: f64 = 0.03;
/// Spoke directions from the rim's top, positive towards the driver's
/// left (as the wheel turns): two just below horizontal and one down.
const SPOKES: [f64; 3] = [100.0 * PI / 180.0, -100.0 * PI / 180.0, PI];

/// The steering wheel's mounting (not turned): its local x runs along the
/// column, forward and down away from the driver; y left; z up the rim's
/// plane to its top.
fn wheel_mount() -> Quat {
    Quat::from_axis_angle(Vec3::Y, COLUMN_TILT)
}

/// The steering wheel's pose in the ground frame at `steering_wheel_angle`
/// (ISO, positive = turned left): turned about the column so the rim goes
/// counter-clockwise as the driver sees it when turning left.
pub fn wheel_pose(steering_wheel_angle: f64) -> Transform {
    // The column axis points away from the driver, so counter-clockwise as
    // the driver sees it is a negative turn about it.
    Transform::new(WHEEL_CENTRE, wheel_mount() * Quat::from_axis_angle(Vec3::X, -steering_wheel_angle))
}

/// The rim's top as the driver sees it after the wheel is turned: the
/// angle from straight up, counter-clockwise (towards the driver's left)
/// positive [rad]. What the centre marker shows; the inverse of
/// [`wheel_pose`].
#[cfg(test)]
pub fn rim_angle(pose: &Transform) -> f64 {
    let marker = pose.transform_point(Vec3::new(0.0, 0.0, RIM_RADIUS)) - WHEEL_CENTRE;
    let mount = wheel_mount();
    marker.dot(Vec3::Y).atan2(marker.dot(mount.rotate(Vec3::Z)))
}

// ------------------------------------------------------------------- dash

/// Driver-facing surface of the dash panel (x, ground frame); the
/// instrument cowl's rear face is just ahead, at 0.405.
const DASH_FACE: f64 = 0.396;
/// The rev counter: centre (y, z) and dial radius. Seen over the steering
/// wheel's top and the scuttle (the nose's top in front of the panel).
const TACH: (f64, f64, f64) = (0.0, 0.668, 0.036);
/// Dial sweep: 0 rpm at -135 deg (7:30 o'clock), full scale at +135 deg,
/// clockwise as the driver sees it.
const TACH_SWEEP: f64 = 1.5 * PI;
/// Height of the shift lights' centres; over the rim's top in the view.
const LIGHTS_Z: f64 = 0.727;
/// Shift light spacing and lens radius [m].
const LIGHT_PITCH: f64 = 0.019;
const LENS_RADIUS: f64 = 0.007;
/// The gear digit's centre (y, z) and its half-width and half-height [m].
const DIGIT: (f64, f64, f64, f64) = (-0.080, 0.668, 0.0095, 0.017);
/// Oil pressure and charge warning lamps (y, z), lit while the engine is
/// stopped.
const WARNINGS: [(f64, f64); 2] = [(0.075, 0.684), (0.075, 0.652)];
/// Below this the engine counts as stopped (warning lamps on) [rpm].
const STOPPED_RPM: f64 = 400.0;

/// What the driver must see past the wheel and the hands on it (ground
/// frame): the road over the cowl's top edge first, then each shift light,
/// then the dash's lowest points (the rev counter's bezel, the digit's foot,
/// the lower warning lamp).
#[cfg(test)]
pub fn sight_targets() -> Vec<Vec3> {
    let (ty, tz, tr) = TACH;
    let mut t = vec![Vec3::new(0.405, 0.0, 0.745)];
    t.extend((0..10).map(|i| light_position(i) - Vec3::new(0.006, 0.0, 0.0)));
    t.extend([
        Vec3::new(DASH_FACE - 0.005, ty, tz - tr - 0.007),
        Vec3::new(DASH_FACE - 0.005, ty + tr, tz),
        Vec3::new(DASH_FACE - 0.005, ty - tr, tz),
        Vec3::new(DASH_FACE - 0.005, DIGIT.0, DIGIT.1 - DIGIT.3),
        Vec3::new(DASH_FACE - 0.005, WARNINGS[1].0, WARNINGS[1].1 - LENS_RADIUS),
    ]);
    t
}

/// Full scale of the rev counter: a round 1000 at least 500 rpm over the
/// rev limit.
pub fn tach_max(rev_limit: f64) -> f64 {
    ((rev_limit + 500.0) / 1000.0).ceil() * 1000.0
}

/// The rev counter needle's angle at `rpm` [rad]: clockwise from straight
/// up as the driver sees it, -135 deg at 0, +135 deg at full scale.
pub fn needle_angle(rpm: f64, rev_limit: f64) -> f64 {
    let f = (rpm / tach_max(rev_limit)).clamp(0.0, 1.0);
    -0.5 * TACH_SWEEP + TACH_SWEEP * f
}

/// A dial-plane turn: clockwise as the driver (looking +x) sees it for a
/// positive `angle`, taking +z (up) towards -y (the driver's right).
fn dial_turn(angle: f64) -> Quat {
    Quat::from_axis_angle(Vec3::X, angle)
}

/// Whether shift light `i` (0..10, left to right) is lit: from its rpm up
/// (`scene::shift_light_rpm`), and all of them at the limiter.
pub fn light_lit(rpm: f64, rev_limit: f64, i: u32) -> bool {
    rpm >= shift_light_rpm(rev_limit, i) || rpm >= rev_limit - 50.0
}

/// Lit colour of shift light `i`: four green, three yellow, three red.
fn light_color(i: u32) -> [f32; 3] {
    match i {
        0..=3 => [0.06, 1.0, 0.12],
        4..=6 => [1.0, 0.7, 0.0],
        _ => [1.0, 0.06, 0.03],
    }
}

/// Shift light `i`'s lens centre (ground frame), left to right as the
/// driver sees it (+y is left).
fn light_position(i: u32) -> Vec3 {
    Vec3::new(DASH_FACE, 4.5 * LIGHT_PITCH - LIGHT_PITCH * f64::from(i), LIGHTS_Z)
}

/// Seven-segment patterns (a b c d e f g) for 0-9; 10 is "-" (neutral),
/// 11 "r" (reverse).
const SEGMENTS: [[bool; 7]; 12] = [
    [true, true, true, true, true, true, false],
    [false, true, true, false, false, false, false],
    [true, true, false, true, true, false, true],
    [true, true, true, true, false, false, true],
    [false, true, true, false, false, true, true],
    [true, false, true, true, false, true, true],
    [true, false, true, true, true, true, true],
    [true, true, true, false, false, false, false],
    [true, true, true, true, true, true, true],
    [true, true, true, true, false, true, true],
    [false, false, false, false, false, false, true],
    [false, false, false, false, true, false, true],
];

/// The gear's seven-segment pattern.
fn gear_pattern(gear: i32) -> [bool; 7] {
    SEGMENTS[match gear {
        0 => 10,
        g if g < 0 => 11,
        g => g.min(9) as usize,
    }]
}

/// Segments a..g of the gear digit: centre (ground frame) and size.
fn segment_boxes() -> [(Vec3, Vec3); 7] {
    let (y, z, w, h) = DIGIT;
    let t = 0.0045;
    let x = DASH_FACE - 0.003;
    let horizontal = Vec3::new(0.003, 2.0 * w, t);
    let vertical = Vec3::new(0.003, t, h);
    // Driver's right is -y.
    let at = |dy: f64, dz: f64, size| (Vec3::new(x, y + dy, z + dz), size);
    [
        at(0.0, h, horizontal),
        at(-w, 0.5 * h, vertical),
        at(-w, -0.5 * h, vertical),
        at(0.0, -h, horizontal),
        at(w, -0.5 * h, vertical),
        at(w, 0.5 * h, vertical),
        at(0.0, 0.0, horizontal),
    ]
}

// ---------------------------------------------------------------- meshes

pub const SUEDE: Material = Material::glossy([0.035, 0.035, 0.04], 0.9);
pub const ANODISED: Material = Material::metal([0.16, 0.16, 0.18], 0.35);
pub const MARKER: Material = Material::glossy([0.95, 0.72, 0.04], 0.3);
/// Carbon fibre (its weave in the panel's uv), lacquered.
const PANEL: Material = Material::carbon([0.045, 0.045, 0.05], 0.4);
/// The rev counter's cover glass.
const GAUGE_GLASS: Material = Material::glass(0.03);
/// The dial's face and markings carry their colours as vertex colours.
const DIAL: Material = Material::glossy([1.0, 1.0, 1.0], 0.5);
const TRIM: Material = Material::metal([0.60, 0.61, 0.63], 0.25);
/// The steering column: steel tube, brushed along its length.
const COLUMN: Material = Material::brushed([0.58, 0.59, 0.61], 0.3);
/// The quick-release boss: aluminium, turned on a lathe (rings round the
/// column).
pub const BOSS: Material = Material::turned([0.86, 0.86, 0.87], 0.22);
const NEEDLE: Material = Material::emissive([1.0, 0.32, 0.04]);
const LENS_OFF: Material = Material::glossy([0.035, 0.035, 0.04], 0.15);
const SEGMENT_ON: Material = Material::emissive([1.0, 0.92, 0.75]);
const SEGMENT_OFF: Material = Material::glossy([0.03, 0.03, 0.03], 0.8);
const WARNING_COLORS: [[f32; 3]; 2] = [[1.0, 0.05, 0.03], [1.0, 0.45, 0.0]];

/// The cockpit's meshes, built once.
pub struct Parts {
    /// Steering wheel, in its own frame (see [`wheel_pose`]).
    pub rim: Mesh,
    /// Spokes and hub.
    pub spokes: Mesh,
    /// The quick-release boss, in the column's frame (see
    /// [`column_frame`]): turned, so it looks the same however the wheel
    /// is turned.
    pub boss: Mesh,
    /// Centre marker on the rim's top.
    pub marker: Mesh,
    /// Dash panel, uv over its face [m] for the carbon's weave (ground
    /// frame).
    pub panel: Mesh,
    /// Rev counter face with its markings and the gear digit's window,
    /// vertex coloured (ground frame).
    pub dial: Mesh,
    /// The rev counter's glass, in front of the needle (ground frame).
    pub glass: Mesh,
    /// The rev counter's bezel (ground frame).
    pub trim: Mesh,
    /// The steering column from the boss to the dash, in the column's
    /// frame.
    pub column: Mesh,
    /// Rev counter needle: pivot at the origin, pointing +z, face to -x.
    pub needle: Mesh,
    /// A lamp lens: centred on its base at the origin, bulging to -x.
    pub lens: Mesh,
    /// Unit cube for the digit's segments.
    pub segment: Mesh,
    /// The switches' metal, the starter's cap, the label tapes (uv in the
    /// cockpit's layer), ground frame.
    pub switches: Mesh,
    pub caps: Mesh,
    pub labels: Mesh,
    /// The wind deflector and its top's trim, ground frame.
    pub deflector: Mesh,
    pub deflector_trim: Mesh,
    /// The harness's straps (uv in the cockpit's layer) and its buckle,
    /// ground frame.
    pub straps: Mesh,
    pub buckle: Mesh,
    /// The gear lever's rod and knob, up +z from its pivot.
    pub lever: Mesh,
    pub knob: Mesh,
}

impl Parts {
    /// Every part, named, for checks.
    #[cfg(test)]
    pub fn all(&self) -> Vec<(&'static str, &Mesh)> {
        vec![
            ("rim", &self.rim),
            ("spokes", &self.spokes),
            ("boss", &self.boss),
            ("marker", &self.marker),
            ("panel", &self.panel),
            ("dial", &self.dial),
            ("glass", &self.glass),
            ("trim", &self.trim),
            ("column", &self.column),
            ("needle", &self.needle),
            ("lens", &self.lens),
            ("segment", &self.segment),
            ("switches", &self.switches),
            ("caps", &self.caps),
            ("labels", &self.labels),
            ("deflector", &self.deflector),
            ("deflector trim", &self.deflector_trim),
            ("straps", &self.straps),
            ("buckle", &self.buckle),
            ("lever", &self.lever),
            ("knob", &self.knob),
        ]
    }
}

/// A disc of `radius` and `thickness` whose back is at the origin, facing
/// the driver (-x).
fn disc(radius: f64, thickness: f64, segments: usize) -> Mesh {
    lathe(&[[0.0, 0.0], [radius, 0.0], [radius, thickness], [0.0, thickness]], segments, false).transformed(z_to(-Vec3::X), Vec3::ZERO)
}

/// A ring (torus) of centreline radius `radius` and tube radius `tube_r`
/// about the x axis. Its uv [m]: along the centreline (from angle 0), and
/// round the tube from its outer edge (towards +x, the front, first: the
/// inner edge at pi `tube_r`, the face towards -x at 1.5 pi `tube_r`).
fn ring(radius: f64, tube_r: f64, segments: usize, around: usize) -> Mesh {
    let profile: Vec<[f64; 2]> = (0..around)
        .map(|k| {
            let a = TAU * k as f64 / around as f64;
            [radius + tube_r * a.cos(), tube_r * a.sin()]
        })
        .collect();
    let mut m = lathe_uv(&profile, segments, true);
    for v in &mut m.vertices {
        v.uv[0] = (f64::from(v.uv[0]) * TAU * radius) as f32;
    }
    m.transformed(z_to(Vec3::X), Vec3::ZERO)
}

/// The column's frame in the steering wheel's (straight ahead): z along
/// the column away from the driver (what brushed and turned metal take
/// their grain from), x down the rim's plane; the origin at the wheel's
/// centre.
pub fn column_turn() -> Quat {
    Quat::from_axis_angle(Vec3::Y, 0.5 * PI)
}

/// The column's frame in the ground frame (see [`column_turn`]).
pub fn column_frame() -> Quat {
    wheel_mount() * column_turn()
}

/// The quick-release boss in the column's frame: a turned cylinder ahead
/// of the hub.
pub fn boss() -> Mesh {
    let (z0, z1, r) = (DISH + 0.015, DISH + 0.055, 0.022);
    lathe(&[[0.0, z0], [r - 0.002, z0], [r, z0 + 0.002], [r, z1], [0.0, z1]], 32, false)
}

/// The steering wheel in its own frame (x along the column, away from the
/// driver; see [`wheel_pose`]): the rim, `segments` round and `around`
/// round its grip; the spokes and hub; the centre marker. The boss is
/// [`boss`].
pub fn wheel_parts(segments: usize, around: usize) -> (Mesh, Mesh, Mesh) {
    let rim = ring(RIM_RADIUS, GRIP_RADIUS, segments, around);
    let mut spokes = Mesh::new();
    let (r_in, r_out) = (0.03, RIM_RADIUS - 0.004);
    for &theta in &SPOKES {
        // Flat bar from the hub (forward by the dish) out to the rim, in the
        // top position, then turned to its place.
        let (a, b) = (Vec3::new(DISH, 0.0, r_in), Vec3::new(0.0, 0.0, r_out));
        let d = b - a;
        let tilt = Quat::from_axis_angle(Vec3::Y, d.x.atan2(d.z));
        let bar = cuboid(Vec3::new(0.006, 0.026, d.length())).transformed(tilt, (a + b) * 0.5);
        spokes.append(&bar.transformed(Quat::from_axis_angle(Vec3::X, -theta), Vec3::ZERO));
    }
    // Hub (through the spokes' inner ends).
    spokes.append(&disc(0.04, 0.035, 32).transformed(Quat::IDENTITY, Vec3::new(DISH + 0.018, 0.0, 0.0)));
    let marker = cuboid(Vec3::new(2.0 * GRIP_RADIUS + 0.004, 0.016, 2.0 * GRIP_RADIUS + 0.004)).transformed(Quat::IDENTITY, Vec3::new(0.0, 0.0, RIM_RADIUS));
    (rim, spokes, marker)
}

/// `mesh` with uv for a woven material: each vertex's position across the
/// face it looks out of most (the two axes other than its normal's
/// largest) [m].
pub fn box_uv(mut mesh: Mesh) -> Mesh {
    for v in &mut mesh.vertices {
        let [x, y, z] = v.position;
        let [nx, ny, nz] = v.normal.map(f32::abs);
        v.uv = if nx >= ny && nx >= nz {
            [y, z]
        } else if ny >= nz {
            [x, z]
        } else {
            [x, y]
        };
    }
    mesh
}

/// Builds every part. `rev_limit` sets the dial's scale and its red line.
pub fn parts(rev_limit: f64) -> Parts {
    let (_, spokes, marker) = wheel_parts(64, 14);
    // The printed parts, their uv in the cockpit's layer.
    let layout = print_layout();
    let mut printed = print_meshes().into_iter().enumerate().map(|(k, (_, m))| layout.map(k, &m));
    let rim = printed.next().expect("the rim");
    let straps = printed.next().expect("the webbing");
    let mut labels = Mesh::new();
    for tape in printed {
        labels.append(&tape);
    }
    let (deflector, deflector_trim) = deflector();
    let (lever, knob) = lever();

    // Dash panel: a thin superellipse plate on the cowl's rear face.
    let plate = |x0: f64, x1: f64, y: f64, z: f64, a: f64, b: f64, e: f64| {
        let s = |x| LoftSection { center: Vec3::new(x, y, z), outline: superellipse(a, b, e, 40) };
        loft(&[s(x0), s(x1)], true)
    };
    let panel = box_uv(plate(DASH_FACE, 0.404, 0.0, 0.67, 0.14, 0.075, 4.0));

    // Rev counter: face, markings every 1000 rpm (half-thousands short),
    // red from the rev limit.
    let (ty, tz, tr) = TACH;
    let centre = Vec3::new(DASH_FACE, ty, tz);
    let face_t = 0.004;
    let mut dial = disc(tr, face_t, 48).with_color([0.025, 0.025, 0.03]).transformed(Quat::IDENTITY, centre);
    let top = tach_max(rev_limit);
    let steps = (top / 500.0).round() as u32;
    for k in 0..=steps {
        let rpm = 500.0 * f64::from(k);
        let long = k.is_multiple_of(2);
        let len = if long { 0.009 } else { 0.005 };
        let color = if rpm >= rev_limit { [0.9, 0.06, 0.04] } else { [0.92, 0.92, 0.9] };
        let turn = dial_turn(needle_angle(rpm, rev_limit));
        let tick = cuboid(Vec3::new(0.002, if long { 0.0024 } else { 0.0015 }, len)).with_color(color);
        let at = centre + Vec3::new(-face_t - 0.0005, 0.0, 0.0) + turn.rotate(Vec3::new(0.0, 0.0, tr - 0.003 - 0.5 * len));
        dial.append(&tick.transformed(turn, at));
    }
    // The digit's dark window, a little proud of the panel.
    let (dy, dz, dw, dh) = DIGIT;
    let window = cuboid(Vec3::new(0.002, 2.0 * dw + 0.016, 2.0 * dh + 0.016)).with_color([0.02, 0.02, 0.022]);
    dial.append(&window.transformed(Quat::IDENTITY, Vec3::new(DASH_FACE - 0.001, dy, dz)));
    // The cover glass, a millimetre thick, just clear of the needle's cap
    // and over the bezel.
    let glass = disc(tr + 0.003, 0.001, 48).transformed(Quat::IDENTITY, centre + Vec3::new(-0.0105, 0.0, 0.0));
    // Bezel round the dial; the steering column from the boss to the dash
    // (its frame's z along it from the wheel's centre).
    let trim = ring(tr + 0.003, 0.0035, 48, 10).transformed(Quat::IDENTITY, centre + Vec3::new(-face_t, 0.0, 0.0));
    let axis = wheel_mount().rotate(Vec3::X);
    let column_start = DISH + 0.05;
    let column_end = (DASH_FACE + 0.006 - WHEEL_CENTRE.x) / axis.x;
    let column = lathe(&[[0.0, column_start], [0.016, column_start], [0.016, column_end], [0.0, column_end]], 24, false);

    // Needle with a pivot cap.
    let (tail, tip) = (-0.006, tr - 0.007);
    let mut needle = cuboid(Vec3::new(0.0015, 0.003, tip - tail)).transformed(Quat::IDENTITY, Vec3::new(-0.001, 0.0, 0.5 * (tail + tip)));
    needle.append(&disc(0.005, 0.004, 16));
    let needle = needle.transformed(Quat::IDENTITY, Vec3::new(-face_t - 0.0015, 0.0, 0.0));

    let lens = lathe(&[[0.0, 0.0], [LENS_RADIUS, 0.0], [LENS_RADIUS, 0.003], [0.6 * LENS_RADIUS, 0.0055], [0.0, 0.006]], 20, false)
        .transformed(z_to(-Vec3::X), Vec3::ZERO);

    Parts {
        rim,
        spokes,
        boss: boss(),
        marker,
        panel,
        dial,
        glass,
        trim,
        column,
        needle,
        lens,
        segment: cuboid(Vec3::new(1.0, 1.0, 1.0)),
        switches: switch_metal(),
        caps: button_caps(),
        labels,
        deflector,
        deflector_trim,
        straps,
        buckle: buckle(),
        lever,
        knob,
    }
}

// ------------------------------------------- switches and labels (APE-184)

/// A switch on the dash's face at (`y`, `z`) (ground frame), a toggle or a
/// push button, named on a strip of label tape just below it.
struct Switch {
    y: f64,
    z: f64,
    button: bool,
    label: &'static str,
}

/// Ignition and the starter on the driver's left, the fuel pump and the
/// rain light on the right: at the panel's ends, clear of the warning
/// lamps and the gear digit, and over the rim's top in the driver's view.
const SWITCHES: [Switch; 4] = [
    Switch { y: 0.113, z: 0.705, button: false, label: "IGN" },
    Switch { y: 0.113, z: 0.655, button: true, label: "START" },
    Switch { y: -0.118, z: 0.705, button: false, label: "FUEL" },
    Switch { y: -0.118, z: 0.655, button: false, label: "RAIN" },
];
/// The label tape: its height [m], its letters' capital height [m], how
/// far below its switch's centre its middle is [m], its thickness [m] and
/// the bare tape either side of the name [m].
const TAPE_HEIGHT: f64 = 0.009;
const TAPE_TEXT: f64 = 0.0052;
const TAPE_BELOW: f64 = 0.0155;
const TAPE_THICKNESS: f64 = 0.0008;
const TAPE_MARGIN: f64 = 0.003;

fn label_strokes(text: &str) -> Strokes {
    Strokes::text(text, TAPE_TEXT, f64::from(font::BOLD))
}

/// The tape's width for `text` [m].
fn tape_width(text: &str) -> f64 {
    let s = label_strokes(text);
    s.width() + 2.0 * (s.half + TAPE_MARGIN)
}

/// Switch `s`'s label tape on the dash's face, uv over its face [m]: u to
/// the right as the driver reads it (-y) from its left edge, v down from
/// its top.
fn label_tape(s: &Switch) -> Mesh {
    let w = tape_width(s.label);
    let (yc, zc) = (s.y, s.z - TAPE_BELOW);
    let mut m = cuboid(Vec3::new(TAPE_THICKNESS, w, TAPE_HEIGHT)).transformed(Quat::IDENTITY, Vec3::new(DASH_FACE - 0.5 * TAPE_THICKNESS, yc, zc));
    for v in &mut m.vertices {
        let (y, z) = (f64::from(v.position[1]), f64::from(v.position[2]));
        v.uv = [(yc + 0.5 * w - y) as f32, (zc + 0.5 * TAPE_HEIGHT - z) as f32];
    }
    m
}

/// The switches' metal: a toggle's hexagon nut, threaded bush and bat
/// lever (up: on), a button's bezel. Ground frame.
fn switch_metal() -> Mesh {
    let out = z_to(-Vec3::X);
    let mut m = Mesh::new();
    for s in &SWITCHES {
        let at = Vec3::new(DASH_FACE, s.y, s.z);
        if s.button {
            m.append(&lathe(&[[0.0, 0.0], [0.0075, 0.0], [0.0075, 0.002], [0.0062, 0.003], [0.0, 0.003]], 24, false).transformed(out, at));
            continue;
        }
        m.append(&lathe(&[[0.0, 0.0], [0.0058, 0.0], [0.0058, 0.0028], [0.0, 0.0028]], 6, false).transformed(out, at));
        m.append(&lathe(&[[0.0, 0.0], [0.0032, 0.0], [0.0032, 0.0075], [0.0, 0.0075]], 12, false).transformed(out, at));
        let (base, tip) = (at - Vec3::new(0.007, 0.0, 0.0), at + Vec3::new(-0.022, 0.0, 0.0075));
        m.append(&tube(base, tip, 0.0015, 10));
        m.append(&sphere(0.0022, 10).transformed(Quat::IDENTITY, tip));
    }
    m
}

/// The starter's cap, in its bezel.
fn button_caps() -> Mesh {
    let mut m = Mesh::new();
    for s in SWITCHES.iter().filter(|s| s.button) {
        m.append(&lathe(&[[0.0, 0.0], [0.0055, 0.0], [0.0055, 0.0045], [0.0045, 0.006], [0.0, 0.006]], 24, false).transformed(z_to(-Vec3::X), Vec3::new(DASH_FACE - 0.002, s.y, s.z)));
    }
    m
}

const SWITCH_METAL: Material = Material::metal([0.80, 0.80, 0.82], 0.15);
const STARTER_CAP: Material = Material::glossy([0.45, 0.02, 0.02], 0.3);
/// Untextured stand-ins (no cockpit layer: the GPU tests).
const LABEL_PLAIN: Material = Material::glossy([0.02, 0.02, 0.022], 0.3);
const WEBBING_PLAIN: Material = Material::glossy([0.30, 0.025, 0.025], 0.8);

/// A white vertex of `m` at `p` facing `n`; its index.
fn push_vertex(m: &mut Mesh, p: Vec3, n: Vec3) -> u32 {
    m.vertices.push(MeshVertex { position: [p.x as f32, p.y as f32, p.z as f32], normal: [n.x as f32, n.y as f32, n.z as f32], color: [1.0; 3], uv: [0.0; 2] });
    (m.vertices.len() - 1) as u32
}

/// A closed prism through `rings` of four corners each (in order round the
/// section): a thin sheet or a strap. Its faces are flat across and smooth
/// along (a loft would round the corners of so thin a section into its
/// faces' normals); every triangle is wound outward. uv [m]: along the
/// rings' centres, and across each face from its first corner.
fn prism(rings: &[[Vec3; 4]]) -> Mesh {
    let n = rings.len();
    let centre = |k: usize| (rings[k][0] + rings[k][1] + rings[k][2] + rings[k][3]) * 0.25;
    let mut along = vec![0.0; n];
    for k in 1..n {
        along[k] = along[k - 1] + (centre(k) - centre(k - 1)).length();
    }
    let tangent = |k: usize| (centre((k + 1).min(n - 1)) - centre(k.saturating_sub(1))).try_normalize().unwrap_or(Vec3::X);
    let mut m = Mesh::new();
    // Wind triangle (a, b, c) to face `out`.
    let tri = |m: &mut Mesh, a: u32, b: u32, c: u32, out: Vec3| {
        let p = |i: u32| {
            let v = m.vertices[i as usize].position;
            Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2]))
        };
        let face = (p(b) - p(a)).cross(p(c) - p(a));
        if face.dot(out) >= 0.0 {
            m.indices.extend([a, b, c]);
        } else {
            m.indices.extend([a, c, b]);
        }
    };
    for f in 0..4 {
        let (a, b) = (f, (f + 1) % 4);
        let base = m.vertices.len() as u32;
        let mut outs = Vec::with_capacity(n);
        for (k, ring) in rings.iter().enumerate() {
            let across = ring[b] - ring[a];
            let mut out = across.cross(tangent(k)).try_normalize().unwrap_or(Vec3::Z);
            if out.dot((ring[a] + ring[b]) * 0.5 - centre(k)) < 0.0 {
                out = -out;
            }
            for (corner, v) in [(ring[a], 0.0), (ring[b], across.length())] {
                let i = push_vertex(&mut m, corner, out);
                m.vertices[i as usize].uv = [along[k] as f32, v as f32];
            }
            outs.push(out);
        }
        for k in 0..n - 1 {
            let (a0, b0, a1, b1) = (base + 2 * k as u32, base + 2 * k as u32 + 1, base + 2 * k as u32 + 2, base + 2 * k as u32 + 3);
            let out = outs[k] + outs[k + 1];
            tri(&mut m, a0, a1, b1, out);
            tri(&mut m, a0, b1, b0, out);
        }
    }
    for (k, out) in [(0, -tangent(0)), (n - 1, tangent(n - 1))] {
        let base = m.vertices.len() as u32;
        for &corner in &rings[k] {
            let i = push_vertex(&mut m, corner, out);
            m.vertices[i as usize].uv = [along[k] as f32, 0.0];
        }
        tri(&mut m, base, base + 1, base + 2, out);
        tri(&mut m, base, base + 2, base + 3, out);
    }
    m
}

// ---------------------------------------------------------- wind deflector

/// A small smoked screen on the cowl ahead of the dash: half its width,
/// its height at the middle (less towards its ends), how far it leans back
/// towards the driver, its thickness [m, rad].
const DEFLECTOR_HALF_WIDTH: f64 = 0.13;
const DEFLECTOR_HEIGHT: f64 = 0.05;
const DEFLECTOR_LEAN: f64 = 32.0 * PI / 180.0;
const DEFLECTOR_THICKNESS: f64 = 0.003;
const DEFLECTOR: Material = Material::glass(0.04);
/// Its top edge's rubber trim.
const DEFLECTOR_TRIM: Material = Material::glossy([0.02, 0.02, 0.022], 0.6);

/// Where the deflector's foot meets the cowl at `y` (it curves forward
/// towards its ends), a few millimetres into it; and its height there.
fn deflector_foot(y: f64) -> (Vec3, f64) {
    let x = 0.45 + 0.5 * y * y;
    let t = y / DEFLECTOR_HALF_WIDTH;
    (Vec3::new(x, y, cowl_top(x, y) - 0.004), DEFLECTOR_HEIGHT * (1.0 - 0.45 * t * t) + 0.004)
}

/// The deflector (a thin bent sheet, closed) and the trim along its top.
fn deflector() -> (Mesh, Mesh) {
    const N: usize = 13;
    let ys: Vec<f64> = (0..N).map(|k| -DEFLECTOR_HALF_WIDTH + 2.0 * DEFLECTOR_HALF_WIDTH * k as f64 / (N - 1) as f64).collect();
    let lean = DEFLECTOR_LEAN.tan();
    // Its foot's front and back edges, its top's back and front, leaning
    // back towards the driver (-x).
    let rings: Vec<[Vec3; 4]> = ys
        .iter()
        .map(|&y| {
            let (foot, h) = deflector_foot(y);
            let (t, back) = (DEFLECTOR_THICKNESS, -Vec3::X);
            let top = foot + back * (h * lean) + Vec3::Z * h;
            [foot, foot + back * t, top + back * t, top]
        })
        .collect();
    let screen = prism(&rings);
    let top: Vec<Vec3> = ys
        .iter()
        .map(|&y| {
            let (foot, h) = deflector_foot(y);
            foot + Vec3::new(-(h * lean + 0.5 * DEFLECTOR_THICKNESS), 0.0, h)
        })
        .collect();
    let mut trim = Mesh::new();
    for w in top.windows(2) {
        trim.append(&tube(w[0], w[1], 0.0022, 8));
    }
    for &p in &top {
        trim.append(&sphere(0.0022, 8).transformed(Quat::IDENTITY, p));
    }
    (screen, trim)
}

// ----------------------------------------------------------------- harness

/// The straps' webbing: 3 in wide, 3 mm thick [m].
const STRAP_WIDTH: f64 = 0.075;
const STRAP_THICKNESS: f64 = 0.003;
/// The webbing's coordinates in the cockpit's layer are its own times
/// this: the weave is fine and the same along every strap, so a coarse
/// print of it does.
const WEBBING_SCALE: f64 = 0.3;
/// Where the straps meet: the cam-lock buckle on the driver's belly.
const BUCKLE: Vec3 = Vec3::new(-0.262, 0.0, 0.425);

/// The straps' paths (ground frame), over the driver's torso (the suit,
/// `car_model`'s `DRIVER` sections) and below the helmet: each shoulder
/// strap from the harness bar behind the seat over the shoulder and down
/// the chest to the buckle; each lap strap from the buckle round the hip
/// to its anchor by the seat.
fn strap_paths() -> Vec<Vec<Vec3>> {
    let mut paths = Vec::new();
    for side in [1.0, -1.0] {
        let y = side * 0.072;
        paths.push(vec![
            Vec3::new(-0.66, side * 0.085, 0.655),
            Vec3::new(-0.57, y, 0.672),
            Vec3::new(-0.49, y, 0.727),
            Vec3::new(-0.40, y, 0.712),
            Vec3::new(-0.315, y, 0.648),
            Vec3::new(-0.272, side * 0.062, 0.57),
            Vec3::new(-0.270, side * 0.04, 0.475),
            BUCKLE + Vec3::new(-0.004, side * 0.018, 0.02),
        ]);
        paths.push(vec![
            BUCKLE + Vec3::new(-0.004, side * 0.03, -0.012),
            Vec3::new(-0.285, side * 0.11, 0.405),
            Vec3::new(-0.33, side * 0.175, 0.395),
            Vec3::new(-0.40, side * 0.218, 0.37),
        ]);
    }
    paths
}

/// A strap along `path`: flat, its width across the path and level where
/// it can be (up the body where the path runs down it); uv [m] along it
/// and across each face.
fn strap(path: &[Vec3]) -> Mesh {
    let (hw, ht) = (0.5 * STRAP_WIDTH, 0.5 * STRAP_THICKNESS);
    let n = path.len();
    let rings: Vec<[Vec3; 4]> = (0..n)
        .map(|k| {
            let t = (path[(k + 1).min(n - 1)] - path[k.saturating_sub(1)]).try_normalize().unwrap_or(Vec3::X);
            let side = Vec3::Z.cross(t).try_normalize().unwrap_or(Vec3::Y);
            let up = t.cross(side);
            let p = path[k];
            [p - side * hw - up * ht, p + side * hw - up * ht, p + side * hw + up * ht, p - side * hw + up * ht]
        })
        .collect();
    prism(&rings)
}

/// Every strap in one mesh, its uv scaled to the webbing's print.
fn straps() -> Mesh {
    let mut m = Mesh::new();
    for path in strap_paths() {
        let mut s = strap(&path);
        for v in &mut s.vertices {
            v.uv = v.uv.map(|c| (f64::from(c) * WEBBING_SCALE) as f32);
        }
        m.append(&s);
    }
    m
}

/// The buckle: a round cam lock facing forward.
fn buckle() -> Mesh {
    lathe(&[[0.0, 0.0], [0.033, 0.0], [0.033, 0.006], [0.026, 0.011], [0.0, 0.011]], 32, false).transformed(z_to(Vec3::X), BUCKLE)
}

// --------------------------------------------------------------- gear lever

/// The gear lever on the right of the cockpit: its pivot in the tunnel
/// (ground frame), its length to the knob's centre, the knob's radius, and
/// how far it tilts into a gear (forward or back) and from one plane of the
/// gate to the next [m, rad]. Inside the cockpit's wall (0.235 m out)
/// whatever the gear.
const LEVER_PIVOT: Vec3 = Vec3::new(-0.10, -0.185, 0.30);
const LEVER_LENGTH: f64 = 0.215;
const KNOB_RADIUS: f64 = 0.019;
const LEVER_THROW: f64 = 12.0 * PI / 180.0;
const LEVER_PLANE: f64 = 5.0 * PI / 180.0;
const KNOB: Material = Material::glossy([0.015, 0.015, 0.017], 0.25);

/// The lever's tilt for `gear` of `gears` in an H gate: first to the
/// driver's left and forward, second back, and so on across; reverse a
/// plane beyond first, forward; neutral upright between the middle
/// planes.
fn lever_tilt(gear: i32, gears: usize) -> Quat {
    let planes = gears.div_ceil(2).max(1) as f64;
    let (plane, forward) = match gear {
        0 => return Quat::IDENTITY,
        g if g < 0 => (-1.0, true),
        g => (f64::from((g - 1) / 2), (g - 1) % 2 == 0),
    };
    // The driver's left is +y: the first plane furthest that way.
    let left = (0.5 * (planes - 1.0) - plane) * LEVER_PLANE;
    let fore = if forward { LEVER_THROW } else { -LEVER_THROW };
    // About y: +z towards +x (forward); about x: +z towards -y, so minus
    // to lean left.
    Quat::from_axis_angle(Vec3::Y, fore) * Quat::from_axis_angle(Vec3::X, -left)
}

/// The lever (a rod up +z from the pivot) and its knob.
fn lever() -> (Mesh, Mesh) {
    let rod = tube(Vec3::ZERO, Vec3::new(0.0, 0.0, LEVER_LENGTH), 0.006, 12);
    let knob = sphere(KNOB_RADIUS, 20).transformed(Quat::IDENTITY, Vec3::new(0.0, 0.0, LEVER_LENGTH));
    (rod, knob)
}

// ------------------------------------------------------- the cockpit's print

/// What the cockpit's texture layer holds, a region each: the rim's
/// suede, the harness's webbing, each switch's label.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Print {
    Rim,
    Webbing,
    Label(usize),
}

/// The parts the cockpit prints on, their uv in metres (the webbing's
/// scaled): the rim as the driver's own wheel is built.
fn print_meshes() -> Vec<(Print, Mesh)> {
    let mut m = vec![(Print::Rim, wheel_parts(64, 14).0), (Print::Webbing, straps())];
    m.extend(SWITCHES.iter().enumerate().map(|(k, s)| (Print::Label(k), label_tape(s))));
    m
}

/// Where the printed parts lie in the cockpit's layer (as large as the
/// car's, `car_model::SKIN_SIZE`; the most texels per metre that fit).
fn print_layout() -> Layout {
    let extents: Vec<_> = print_meshes().iter().map(|(_, m)| uv_extent(m)).collect();
    Layout::pack(&extents, SKIN_SIZE, 3000.0)
}

/// The suede's colour [linear] and the stitching's.
const SUEDE_COLOR: [f32; 3] = [0.035, 0.035, 0.04];
const THREAD_COLOR: [f32; 3] = [0.20, 0.20, 0.21];
const WEBBING_COLOR: [f32; 3] = [0.30, 0.025, 0.025];
const TAPE_COLOR: [f32; 3] = [0.018, 0.018, 0.02];
const TAPE_LETTERS: [f32; 3] = [0.75, 0.75, 0.74];

/// The cockpit's texture images: one colour, one orm and one normal layer
/// (`SKIN_SIZE` across), uploaded after the car's (`CarMeshes`).
pub fn print_textures() -> MeshTextures {
    let layout = print_layout();
    let kinds: Vec<Print> = print_meshes().into_iter().map(|(p, _)| p).collect();
    let n = layout.size;
    let mut color = vec![[255u8; 4]; n * n];
    let mut orm = vec![MeshTextures::NEUTRAL_ORM; n * n];
    let mut height = vec![0.0f32; n * n];
    let aa = 1.0 / layout.density;
    let srgb = |c: [f32; 3]| -> [u8; 4] {
        let e = |v: f32| {
            let v = v.clamp(0.0, 1.0);
            let s = if v <= 0.003_130_8 { v * 12.92 } else { 1.055 * v.powf(1.0 / 2.4) - 0.055 };
            (s * 255.0).round() as u8
        };
        [e(c[0]), e(c[1]), e(c[2]), 255]
    };
    let mix = |a: [f32; 3], b: [f32; 3], t: f64| -> [f32; 3] { std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t as f32) };
    for (region, kind) in kinds.iter().enumerate() {
        let r = layout.regions[region];
        let labels = if let Print::Label(k) = kind { Some((label_strokes(SWITCHES[*k].label), tape_width(SWITCHES[*k].label))) } else { None };
        for y in r.y..r.y + r.h {
            for x in r.x..r.x + r.w {
                let k = y * n + x;
                let [u, v] = layout.part_uv(region, x, y);
                let (c, rough, h) = match kind {
                    Print::Rim => {
                        // Suede: its nap in fine flecks and broader patches,
                        // a stitched seam round the inner edge (v = pi r).
                        let fleck = noise([u / 0.0006, v / 0.0006], 1);
                        let patch = noise([u / 0.006, v / 0.006], 2);
                        let shade = 0.82 + 0.22 * fleck + 0.12 * patch;
                        let mut c = SUEDE_COLOR.map(|s| s * shade as f32);
                        let seam = PI * GRIP_RADIUS;
                        let mut h = 0.00012 * (fleck - 0.5) - 0.0004 * (1.0 - ((v - seam).abs() / 0.0008).min(1.0));
                        let mut rough = 0.9 + 0.06 * (fleck - 0.5);
                        // Stitches each side of the seam, slanted, every 4 mm.
                        for row in [-1.0, 1.0] {
                            let along = u.rem_euclid(0.004);
                            let a = [0.0005, seam + row * 0.0008];
                            let b = [0.0030, seam + row * 0.0022];
                            let d = crate::skin::segment_distance([along, v], a, b);
                            let ink = coverage(0.00045 - d, aa);
                            if ink > 0.0 {
                                c = mix(c, THREAD_COLOR, ink);
                                h += 0.00025 * ink;
                                rough = rough + (0.65 - rough) * ink;
                            }
                        }
                        (c, rough, h)
                    }
                    Print::Webbing => {
                        // A twill's diagonal ribs (the print's own scale).
                        let rib = (TAU * (u + v) / (0.0012 * WEBBING_SCALE)).sin();
                        let shade = 0.9 + 0.08 * rib + 0.06 * (noise([u / 0.004, v / 0.004], 3) - 0.5);
                        (WEBBING_COLOR.map(|s| s * shade as f32), 0.75, 0.00008 * rib * WEBBING_SCALE)
                    }
                    Print::Label(_) => {
                        // Glossy black tape, the name embossed white.
                        let (strokes, w) = labels.as_ref().expect("a label's strokes");
                        let q = [u - 0.5 * w, 0.5 * TAPE_HEIGHT - v];
                        let ink = coverage(strokes.inside(q), aa);
                        (mix(TAPE_COLOR, TAPE_LETTERS, ink), 0.3 + 0.15 * ink, 0.0003 * ink)
                    }
                };
                color[k] = srgb(c);
                orm[k] = [255, (rough.clamp(0.0, 1.0) * 255.0).round() as u8, 0, 255];
                height[k] = h as f32;
            }
        }
    }
    // The relief's normals: slopes over the print's texel size (the
    // webbing's at its scale).
    let mut normal = vec![MeshTextures::FLAT; n * n];
    for (region, kind) in kinds.iter().enumerate() {
        let r = layout.regions[region];
        let step = 2.0 / layout.density * if *kind == Print::Webbing { 1.0 / WEBBING_SCALE } else { 1.0 };
        for y in r.y + 1..r.y + r.h - 1 {
            for x in r.x + 1..r.x + r.w - 1 {
                let k = y * n + x;
                let su = f64::from(height[k + 1] - height[k - 1]) / step;
                let sv = f64::from(height[k + n] - height[k - n]) / step;
                normal[k] = encode_normal([-su as f32, sv as f32, 1.0]);
            }
        }
    }
    MeshTextures { size: n, color: vec![color], orm: vec![orm], normal: vec![normal] }
}

// ----------------------------------------------------------- on the GPU

/// The cockpit's meshes on the GPU.
pub struct CockpitMeshes {
    rim: MeshId,
    spokes: MeshId,
    boss: MeshId,
    marker: MeshId,
    panel: MeshId,
    dial: MeshId,
    glass: MeshId,
    trim: MeshId,
    column: MeshId,
    needle: MeshId,
    lens: MeshId,
    segment: MeshId,
    switches: MeshId,
    caps: MeshId,
    labels: MeshId,
    deflector: MeshId,
    deflector_trim: MeshId,
    straps: MeshId,
    buckle: MeshId,
    lever: MeshId,
    knob: MeshId,
    cg_height: f64,
    /// The gearbox's forward gears (the lever's gate).
    gears: usize,
    /// The rim, the webbing and the labels: textured with the cockpit's
    /// layer, or plain without it.
    suede: Material,
    webbing: Material,
    label: Material,
}

impl CockpitMeshes {
    /// The cockpit for an engine revving to `rev_limit` [rpm] (the dial's
    /// scale), a body `cg_height` up [m], a gearbox of `gears`, printed
    /// with `textures` (the cockpit's layer the car uploaded,
    /// `CarMeshes::cockpit_layers`; None: plain).
    pub fn new(renderer: &mut Renderer, rev_limit: f64, cg_height: f64, gears: usize, textures: Option<TextureLayers>) -> Result<Self, Box<dyn std::error::Error + Send + Sync>> {
        let p = parts(rev_limit);
        let ids = renderer.add_meshes(&[
            &p.rim,
            &p.spokes,
            &p.boss,
            &p.marker,
            &p.panel,
            &p.dial,
            &p.glass,
            &p.trim,
            &p.column,
            &p.needle,
            &p.lens,
            &p.segment,
            &p.switches,
            &p.caps,
            &p.labels,
            &p.deflector,
            &p.deflector_trim,
            &p.straps,
            &p.buckle,
            &p.lever,
            &p.knob,
        ])?;
        let [rim, spokes, boss, marker, panel, dial, glass, trim, column, needle, lens, segment, switches, caps, labels, deflector, deflector_trim, straps, buckle, lever, knob] = ids[..] else {
            return Err("cockpit: an id per mesh".into());
        };
        let printed = |plain: Material| match textures {
            Some(t) => Material::glossy([1.0; 3], 1.0).textured(t),
            None => plain,
        };
        Ok(Self {
            rim,
            spokes,
            boss,
            marker,
            panel,
            dial,
            glass,
            trim,
            column,
            needle,
            lens,
            segment,
            switches,
            caps,
            labels,
            deflector,
            deflector_trim,
            straps,
            buckle,
            lever,
            knob,
            cg_height,
            gears,
            suede: printed(SUEDE),
            webbing: printed(WEBBING_PLAIN),
            label: printed(LABEL_PLAIN),
        })
    }

    /// The cockpit posed from `s`, appended to `out`.
    pub fn instances(&self, s: &Snapshot, out: &mut Vec<MeshInstance>) {
        let q = s.orientation;
        let pose = s.pose();
        let lift = Vec3::new(0.0, 0.0, -self.cg_height);
        let world = |p: Vec3| pose.transform_point(p + lift);
        let fixed = |id, mat| MeshInstance::new(id, world(Vec3::ZERO), q, mat);
        out.push(fixed(self.panel, PANEL));
        out.push(fixed(self.dial, DIAL));
        out.push(fixed(self.trim, TRIM));
        out.push(fixed(self.switches, SWITCH_METAL));
        out.push(fixed(self.caps, STARTER_CAP));
        out.push(fixed(self.labels, self.label));
        out.push(fixed(self.deflector_trim, DEFLECTOR_TRIM));
        out.push(fixed(self.straps, self.webbing));
        out.push(fixed(self.buckle, SWITCH_METAL));
        let tilt = q * lever_tilt(s.gear, self.gears);
        out.push(MeshInstance::new(self.lever, world(LEVER_PIVOT), tilt, SWITCH_METAL));
        out.push(MeshInstance::new(self.knob, world(LEVER_PIVOT), tilt, KNOB));

        let wheel = wheel_pose(s.steering_wheel_angle);
        let (at, rot) = (world(wheel.translation), q * wheel.rotation);
        out.push(MeshInstance::new(self.column, at, q * column_frame(), COLUMN));
        out.push(MeshInstance::new(self.boss, at, q * column_frame(), BOSS));
        out.push(MeshInstance::new(self.rim, at, rot, self.suede));
        out.push(MeshInstance::new(self.spokes, at, rot, ANODISED));
        out.push(MeshInstance::new(self.marker, at, rot, MARKER));

        let (ty, tz, _) = TACH;
        out.push(MeshInstance::new(self.needle, world(Vec3::new(DASH_FACE, ty, tz)), q * dial_turn(needle_angle(s.rpm, s.rev_limit)), NEEDLE));
        for i in 0..10 {
            let mat = if light_lit(s.rpm, s.rev_limit, i) { Material::emissive(light_color(i)) } else { LENS_OFF };
            out.push(MeshInstance::new(self.lens, world(light_position(i)), q, mat));
        }
        let stopped = s.rpm < STOPPED_RPM;
        for (&(y, z), color) in WARNINGS.iter().zip(WARNING_COLORS) {
            let mat = if stopped { Material::emissive(color) } else { LENS_OFF };
            let mut inst = MeshInstance::new(self.lens, world(Vec3::new(DASH_FACE, y, z)), q, mat);
            inst.scale = Vec3::new(1.0, 0.7, 0.7);
            out.push(inst);
        }
        for (on, (centre, size)) in gear_pattern(s.gear).iter().zip(segment_boxes()) {
            let mut inst = MeshInstance::new(self.segment, world(centre), q, if *on { SEGMENT_ON } else { SEGMENT_OFF });
            inst.scale = size;
            out.push(inst);
        }
        out.push(fixed(self.glass, GAUGE_GLASS));
        out.push(fixed(self.deflector, DEFLECTOR));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::car_model::HELMET;
    use std::f64::consts::FRAC_PI_2 as QUARTER;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() < tol
    }

    #[test]
    fn every_part_is_closed_with_unit_outward_normals() {
        let p = parts(6800.0);
        for (name, m) in p.all() {
            assert!(m.triangle_count() > 0, "{name}: empty");
            assert!(m.signed_volume() > 0.0, "{name} inside out");
            assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
            assert!(m.max_normal_length_error() < 1e-5, "{name}: normals not unit");
            assert_eq!(m.degenerate_triangles(), 0, "{name}: degenerate triangles");
            assert_eq!(m.open_edges(), 0, "{name}: not closed");
            assert!(m.vertices.iter().all(|v| v.position.iter().chain(&v.normal).all(|c| c.is_finite())), "{name}: not finite");
        }
    }

    /// The rim turns by exactly the steering-wheel angle, counter-clockwise
    /// as the driver sees it when turning left.
    #[test]
    fn rim_angle_matches_the_steering_wheel_angle() {
        for angle in [-3.0, -1.6, -0.5, -0.01, 0.0, 0.01, 0.3, 1.5, 2.9] {
            let pose = wheel_pose(angle);
            let got = rim_angle(&pose);
            assert!(close(got, angle, 1e-12), "steering {angle}: rim at {got}");
            // The wheel turns about its column only: the hub stays put and
            // the rim stays in its plane.
            assert!((pose.translation - WHEEL_CENTRE).length() < 1e-15);
            let axis = wheel_mount().rotate(Vec3::X);
            assert!((pose.rotation.rotate(Vec3::X) - axis).length() < 1e-12);
        }
        // Sign as the driver sees it: project the marker into the driver's
        // view (looking +x from the eye, image right = -y). Turning left
        // takes the top of the rim to the left of the image and anti-
        // clockwise round the centre.
        let image = |angle: f64| {
            let p = wheel_pose(angle).transform_point(Vec3::new(0.0, 0.0, RIM_RADIUS)) - EYE;
            (-p.y / p.x, p.z / p.x)
        };
        let centre = {
            let c = WHEEL_CENTRE - EYE;
            (-c.y / c.x, c.z / c.x)
        };
        let (u0, _) = image(0.0);
        assert!(u0.abs() < 1e-12);
        let (u, _) = image(0.4);
        assert!(u < -0.01, "turning left moves the marker left in the view: {u}");
        // Image angle round the wheel's centre (up = 0, anticlockwise +)
        // grows with the steering angle.
        let screen_angle = |a: f64| {
            let (u, v) = image(a);
            (-(u - centre.0)).atan2(v - centre.1)
        };
        let mut last = screen_angle(-1.5);
        for k in -14..=15 {
            let a = 0.1 * f64::from(k);
            let s = screen_angle(a);
            assert!(s > last, "image angle must rise with the steering angle ({a})");
            last = s;
        }
        // A half turn either way puts the marker at the bottom.
        assert!((wheel_pose(PI).transform_point(Vec3::new(0.0, 0.0, RIM_RADIUS)).z - (WHEEL_CENTRE.z - RIM_RADIUS * COLUMN_TILT.cos())).abs() < 1e-12);
        assert!(close(rim_angle(&wheel_pose(QUARTER)), QUARTER, 1e-12));
    }

    /// A period racing wheel's size, clear of the driver and the cockpit
    /// sides, and placed so the driver sees the road over it, the shift
    /// lights over its top and the rev counter through it.
    #[test]
    fn wheel_and_dash_fit_the_cockpit_and_the_view() {
        let p = parts(6800.0);
        let diameter = 2.0 * (RIM_RADIUS + GRIP_RADIUS);
        assert!((0.25..=0.30).contains(&diameter), "wheel {diameter} m across");
        // The rim's extremes in the ground frame, turned any way.
        let (mut lo, mut hi) = (Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN));
        for k in 0..12 {
            let pose = wheel_pose(0.5 * f64::from(k));
            for v in p.rim.vertices.iter().chain(&p.spokes.vertices) {
                let q = pose.transform_point(Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2])));
                lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
            }
        }
        // Inside the cockpit's side walls (inner faces at 0.235 m) and well
        // ahead of the helmet, behind the dash.
        assert!(hi.y < 0.20 && lo.y > -0.20, "wheel {lo:?} .. {hi:?}");
        let (hc, hr) = HELMET;
        assert!(lo.x > hc.x + hr + 0.25, "wheel {} m from the helmet's front", lo.x - (hc.x + hr));
        assert!(hi.x < DASH_FACE - 0.1);
        // The column runs from the boss, which is ahead of the hub, to the
        // dash.
        let in_ground = |m: &Mesh| m.clone().transformed(column_frame(), WHEEL_CENTRE).bounds();
        let (_, column_hi) = in_ground(&p.column);
        assert!(column_hi.x > DASH_FACE && column_hi.x < 0.41, "column to {column_hi:?}");
        let ((boss_lo, boss_hi), (hub_lo, _)) = (in_ground(&p.boss), p.spokes.clone().transformed(wheel_mount(), WHEEL_CENTRE).bounds());
        assert!(boss_lo.x > WHEEL_CENTRE.x && boss_hi.x < 0.25 && boss_hi.y < 0.03 && boss_lo.y > -0.03, "boss {boss_lo:?} .. {boss_hi:?}");
        assert!(hub_lo.x < boss_lo.x);

        // Sight lines from the eye: the line to `target` misses the rim
        // (its distance from the rim's centre circle stays over the grip).
        let clear_of_rim = |target: Vec3, angle: f64| {
            let pose = wheel_pose(angle);
            (0..=400).all(|k| {
                let p = EYE + (target - EYE) * (f64::from(k) / 400.0);
                let local = pose.inverse_transform_point(p);
                let radial = local.y.hypot(local.z) - RIM_RADIUS;
                radial.hypot(local.x) > GRIP_RADIUS
            })
        };
        // Over the cowl's top edge (0.745 m at x 0.405): the road.
        let cowl_top = Vec3::new(0.405, 0.0, 0.745);
        for angle in [0.0, 1.0, -2.0] {
            assert!(clear_of_rim(cowl_top, angle), "the rim hides the road at {angle}");
        }
        // Every shift light over the rim.
        for i in 0..10 {
            assert!(clear_of_rim(light_position(i) - Vec3::new(0.006, 0.0, 0.0), 0.0), "light {i} hidden by the rim");
        }
        // The whole cluster over the rim at rest and over the scuttle (the
        // nose's top and its stripe, in front of the panel): its lowest
        // points, the rev counter's bezel and the digit's foot.
        let (ty, tz, tr) = TACH;
        let low = [
            Vec3::new(DASH_FACE - 0.005, ty, tz - tr - 0.007),
            Vec3::new(DASH_FACE - 0.005, ty + tr, tz),
            Vec3::new(DASH_FACE - 0.005, DIGIT.0, DIGIT.1 - DIGIT.3),
            Vec3::new(DASH_FACE - 0.005, WARNINGS[1].0, WARNINGS[1].1 - LENS_RADIUS),
        ];
        for target in low {
            assert!(clear_of_rim(target, 0.0), "{target:?} hidden by the rim");
            for k in 0..=100 {
                let p = EYE + (target - EYE) * (f64::from(k) / 100.0);
                if p.x > crate::car_model::SCUTTLE_X {
                    assert!(p.z > crate::car_model::nose_top(p.x), "{target:?} hidden by the nose at x {:.3}", p.x);
                }
            }
        }
        // The dash fits on the cowl's back (0.15 m half width, 0.45..0.745 m).
        let (plo, phi) = p.panel.bounds();
        assert!(phi.y <= 0.15 && plo.y >= -0.15 && plo.z >= 0.45 && phi.z <= 0.745 + 1e-6, "panel {plo:?} .. {phi:?}");
        for i in 0..10 {
            let l = light_position(i);
            assert!(l.y.abs() + LENS_RADIUS < 0.14 && l.z + LENS_RADIUS < phi.z);
        }
    }

    #[test]
    fn needle_and_lights_follow_the_rpm() {
        let limit = 6800.0;
        assert_eq!(tach_max(limit), 8000.0);
        assert!(close(needle_angle(0.0, limit), -0.75 * PI, 1e-12));
        assert!(close(needle_angle(8000.0, limit), 0.75 * PI, 1e-12));
        assert!(close(needle_angle(4000.0, limit), 0.0, 1e-12), "half scale straight up");
        assert_eq!(needle_angle(-50.0, limit), needle_angle(0.0, limit));
        assert_eq!(needle_angle(9000.0, limit), needle_angle(8000.0, limit));
        // Clockwise as the driver sees it: the needle's tip goes to the
        // driver's right (-y) as the revs rise past half scale.
        let tip = |rpm: f64| dial_turn(needle_angle(rpm, limit)).rotate(Vec3::Z);
        assert!(tip(1000.0).y > 0.0 && tip(7000.0).y < 0.0 && tip(4000.0).z > 0.99);
        // Lights come on left to right; all at the limiter.
        let lit = |rpm: f64| (0..10).filter(|&i| light_lit(rpm, limit, i)).count();
        assert_eq!(lit(3000.0), 0);
        let mut last = 0;
        for rpm in (4500..6800).step_by(50) {
            let n = lit(f64::from(rpm));
            assert!(n >= last);
            assert!((0..n as u32).all(|i| light_lit(f64::from(rpm), limit, i)), "left to right");
            last = n;
        }
        assert_eq!(lit(limit - 40.0), 10);
        assert!(light_position(0).y > light_position(9).y, "first light on the driver's left");
    }

    #[test]
    fn gear_digit_reads_the_gear() {
        let on = |g: i32| gear_pattern(g).iter().filter(|&&s| s).count();
        assert_eq!(on(0), 1, "neutral: a dash");
        assert_eq!(on(1), 2);
        assert_eq!(on(4), 4);
        assert_eq!(on(-1), 2, "reverse: r");
        // Segment b (upper right) is on the driver's right of segment f.
        let s = segment_boxes();
        assert!(s[1].0.y < s[5].0.y && s[0].0.z > s[6].0.z && s[6].0.z > s[3].0.z);
    }

    /// The lever moves through an H gate: first forward on the driver's
    /// left, second back from it, third forward one plane right; reverse
    /// a plane left of first; neutral upright. Its knob stays inside the
    /// cockpit's wall (inner face 0.235 m out) and below its top in every
    /// gear, for four forward gears or six.
    #[test]
    fn gear_lever_follows_an_h_gate() {
        let knob = |g: i32, gears: usize| LEVER_PIVOT + lever_tilt(g, gears).rotate(Vec3::new(0.0, 0.0, LEVER_LENGTH));
        let n = knob(0, 4);
        assert!(close(n.x, LEVER_PIVOT.x, 1e-12) && close(n.y, LEVER_PIVOT.y, 1e-12));
        let (g1, g2, g3, g4, r) = (knob(1, 4), knob(2, 4), knob(3, 4), knob(4, 4), knob(-1, 4));
        assert!(g1.x > n.x + 0.03 && g2.x < n.x - 0.03, "first forward, second back");
        assert!(close(g1.y, g2.y, 1e-9) && close(g3.y, g4.y, 1e-9), "a plane each");
        assert!(g1.y > n.y && g3.y < n.y && r.y > g1.y && r.x > n.x, "first left of third, reverse beyond first");
        for gears in [4, 6] {
            for g in -1..=gears as i32 {
                let k = knob(g, gears);
                assert!(k.y - KNOB_RADIUS > -0.235, "gear {g} of {gears}: knob through the wall at {k:?}");
                assert!(k.z + KNOB_RADIUS < 0.57, "gear {g} of {gears}: knob over the cockpit's side");
            }
        }
    }

    /// The switches and their labels lie on the dash panel, clear of the
    /// warning lamps and the gear digit, and the driver sees them over the
    /// rim; each label is the width of its name.
    #[test]
    fn switches_and_labels_fit_the_dash_and_the_view() {
        let p = parts(6800.0);
        let (plo, phi) = p.panel.bounds();
        for s in &SWITCHES {
            let w = tape_width(s.label);
            assert!((0.015..0.04).contains(&w), "{}: tape {w:.3} m", s.label);
            for (y, z) in [(s.y + 0.5 * w, s.z - TAPE_BELOW - 0.5 * TAPE_HEIGHT), (s.y - 0.5 * w, s.z + 0.008)] {
                // Inside the panel's superellipse (half sizes 0.14, 0.075).
                let (u, v) = ((y / 0.14).abs(), ((z - 0.67) / 0.075).abs());
                assert!(u.powi(4) + v.powi(4) < 0.95, "{}: ({y:.3}, {z:.3}) off the panel", s.label);
                assert!(y < phi.y && y > plo.y && z < phi.z && z > plo.z);
            }
            assert!(s.y.abs() - 0.5 * w > DIGIT.0.abs() + DIGIT.2 + 0.008 || s.y > 0.0, "{} over the digit", s.label);
            assert!(s.y.abs() - 0.5 * w > WARNINGS[0].0 + LENS_RADIUS || s.y < 0.0, "{} over the warning lamps", s.label);
        }
        let pose = wheel_pose(0.0);
        for s in &SWITCHES {
            let target = Vec3::new(DASH_FACE - 0.003, s.y, s.z - TAPE_BELOW);
            assert!(
                (0..=400).all(|k| {
                    let q = EYE + (target - EYE) * (f64::from(k) / 400.0);
                    let local = pose.inverse_transform_point(q);
                    (local.y.hypot(local.z) - RIM_RADIUS).hypot(local.x) > GRIP_RADIUS
                }),
                "{} hidden by the rim",
                s.label
            );
        }
    }

    /// The labels' tape carries its name: some of each label's texels are
    /// the letters' white, most the tape's black. The rim's suede is dark
    /// all over, the webbing red.
    #[test]
    fn the_cockpit_print_shows_names_suede_and_webbing() {
        let t = print_textures();
        t.check().unwrap();
        let layout = print_layout();
        let kinds: Vec<Print> = print_meshes().into_iter().map(|(p, _)| p).collect();
        for (region, kind) in kinds.iter().enumerate() {
            let r = layout.regions[region];
            let texels: Vec<[u8; 4]> = (r.y..r.y + r.h).flat_map(|y| (r.x..r.x + r.w).map(move |x| (x, y))).map(|(x, y)| t.color[0][y * layout.size + x]).collect();
            let light = texels.iter().filter(|c| c[0] > 150).count() as f64 / texels.len() as f64;
            match kind {
                Print::Label(k) => assert!((0.05..0.5).contains(&light), "{}: {light:.2} of the tape light", SWITCHES[*k].label),
                Print::Rim => assert!(light < 0.01, "suede {light:.3} light"),
                Print::Webbing => assert!(texels.iter().all(|c| c[0] > 2 * c[1]), "webbing not red"),
            }
        }
        // The deflector stands on the cowl and its trim tops it.
        let p = parts(6800.0);
        let (lo, hi) = p.deflector.bounds();
        assert!(lo.z < crate::car_model::cowl_top(0.45, 0.0) && hi.z > 0.77 && hi.z < 0.80, "deflector {lo:?} .. {hi:?}");
        assert!(lo.x > DASH_FACE && hi.y < 0.135 && lo.y > -0.135);
    }

    /// GPU smoke test: the wheel drawn from behind along its column, turned
    /// a quarter left and right: the marker is where the angle says.
    /// Needs a Direct3D 12 device and a desktop; without them it passes.
    #[test]
    fn steering_wheel_renders_turned_on_the_gpu() {
        let _gpu = apex_platform::gpu_lock::for_test();
        use apex_platform::window::Window;
        use apex_render::{Camera, Overlay, RenderOptions, Scene};
        let mut window = match Window::new("apex cockpit test", 240, 240) {
            Ok(w) => w,
            Err(e) => return eprintln!("skipped: no window ({e})"),
        };
        let mut renderer = match Renderer::new(window.hwnd(), 240, 240, &RenderOptions { msaa_samples: 4, auto_exposure: false, ..RenderOptions::default() }) {
            Ok(r) => r,
            Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
        };
        window.pump();
        let cg = 0.3;
        let cockpit = CockpitMeshes::new(&mut renderer, 6800.0, cg, 4, None).unwrap();
        let origin = Vec3::new(-2100.0, 3300.0, 12.0 + cg);
        // Looking down the column from 0.4 m behind the hub; vertical FOV
        // 0.9 rad over 240 px.
        let back = 0.4;
        let axis = wheel_mount().rotate(Vec3::X);
        let camera = Camera {
            position: origin + WHEEL_CENTRE - Vec3::new(0.0, 0.0, cg) - axis * back,
            orientation: wheel_mount(),
            vertical_fov: 0.9,
        };
        let px = 120.0 / (0.45f64.tan() * back);
        for angle in [QUARTER, -QUARTER, 0.0] {
            let snap = Snapshot { position: origin, steering_wheel_angle: angle, rpm: 3000.0, rev_limit: 6800.0, ..Default::default() };
            let mut meshes = Vec::new();
            cockpit.instances(&snap, &mut meshes);
            let overlay = Overlay::new();
            renderer.request_screenshot();
            renderer
                .render(&Scene { camera, boxes: &[], meshes: &meshes, paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: None, effects: Default::default() })
                .unwrap();
            let shot = renderer.take_screenshot().unwrap().expect("no screenshot");
            let at = |u: f64, v: f64| {
                let i = ((v.round() as u32 * shot.width + u.round() as u32) * 4) as usize;
                [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
            };
            // The marker at the angle: image up is the rim's top, image
            // left is +y, anti-clockwise as the driver sees it.
            let r = RIM_RADIUS * px;
            let (u, v) = (120.0 - r * angle.sin(), 120.0 - r * angle.cos());
            let marker = at(u, v);
            // Yellow, by its hue rather than a set brightness (the lighting
            // has moved on since this was written, APE-113): red and green
            // well above blue, and brighter than the dark rim can be.
            let yellow = i32::from(marker[0].min(marker[1])) - i32::from(marker[2]);
            assert!(yellow > 60 && marker[0] >= 90, "angle {angle}: marker {marker:?} at ({u:.0}, {v:.0})");
            // The opposite way round there is no marker (dark rim).
            let (u2, v2) = (120.0 + r * angle.sin(), 120.0 - r * angle.cos());
            if angle != 0.0 {
                let other = at(u2, v2);
                assert!(other.iter().all(|&c| c < 90), "angle {angle}: rim {other:?} at ({u2:.0}, {v2:.0})");
                assert!(marker[0] > other[0] + 40, "angle {angle}: marker {marker:?} no brighter than the rim {other:?}");
            }
        }
    }
}
