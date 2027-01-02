//! Mates that are added where the bodies are. Lengths are in millimeters.

use gerasim_core::geom::{D3, Part, V3};
use gerasim_core::shapes::*;
use gerasim_core::sim::*;
use glam::DQuat;
use std::f64::consts::{FRAC_PI_2, PI};

const PLASTIC: Mass = Mass::Density(1000.0);
/// How deep the bodies get into each other at a stop if they are not smaller than 10 mm.
const PLAY: f64 = 0.1;

fn run(sim: &mut Sim, seconds: f64) {
    for _ in 0..(seconds * RATE).round() as usize {
        sim.step();
    }
}

fn position(sim: &Sim, id: BodyId) -> D3 {
    sim.body(id).unwrap().position
}

fn block(center: V3, size: V3) -> Part {
    cuboid(center - size / 2.0, center + size / 2.0)
}

/// The axis of a body that is given in the world.
fn axis(sim: &Sim, body: BodyId, point: D3, direction: D3) -> Feature {
    let b = sim.body(body).unwrap();
    let back = b.rotation.conjugate();
    let (point, direction) = ((back * (point - b.position)).as_vec3(), (back * direction).as_vec3());
    Feature { body, point, direction, facing: false }
}

/// Both axes are given in the world.
fn mate(
    sim: &mut Sim,
    kind: MateKind,
    a: (BodyId, D3, D3),
    b: (BodyId, D3, D3),
    ratio: f64,
) -> Result<MateId, &'static str> {
    let [a, b] = [a, b].map(|(body, point, direction)| axis(sim, body, point, direction));
    sim.add_mate_in_place(kind, a, b, ratio)
}

fn hinge(sim: &mut Sim, a: BodyId, b: BodyId, point: D3, direction: D3) -> [MateId; 2] {
    [MateKind::Coaxial, MateKind::Coplanar]
        .map(|kind| mate(sim, kind, (a, point, direction), (b, point, direction), 0.0).unwrap())
}

/// The same with other points of the same axis and the same plane, which are that far away.
fn hinge_from_afar(sim: &mut Sim, [a, b]: [BodyId; 2], point: D3, direction: D3, far: f64) {
    let (along, across) = (point + direction * far, point + direction.any_orthonormal_vector() * far);
    for (kind, point) in [(MateKind::Coaxial, along), (MateKind::Coplanar, across)] {
        mate(sim, kind, (a, point, direction), (b, point, direction), 0.0).unwrap();
    }
}

/// The paths are given in the world.
fn guide(sim: &mut Sim, a: BodyId, b: BodyId, paths: Vec<Path>) -> Result<MateId, &'static str> {
    let back = sim.body(a).map(|a| (a.rotation.conjugate(), a.position)).unwrap();
    sim.add_path([a, b], (back.0 * -back.1, back.0), paths)
}

/// A rotation about an axis between two angles, rad, with the displacement along the axis per radian.
fn turning(point: D3, direction: D3, lo: f64, hi: f64, lead: f64) -> Path {
    let count = ((hi - lo) / FRAC_PI_2).ceil();
    let row = |i: i32| {
        let angle = lo + (hi - lo) * i as f64 / count;
        let turn = DQuat::from_axis_angle(direction, angle);
        (angle, point - turn * point + direction * (lead * angle), turn)
    };
    Path((0..=count as i32).map(row).collect())
}

fn sliding(direction: D3, lo: f64, hi: f64) -> Path {
    Path([lo, hi].map(|way| (way, direction * way, DQuat::IDENTITY)).to_vec())
}

/// How far the body has turned about the axis, rad.
fn angle(sim: &Sim, body: BodyId, direction: D3) -> f64 {
    let q = sim.body(body).unwrap().rotation;
    2.0 * (q.w.signum() * q.xyz().dot(direction)).atan2(q.w.abs())
}

/// Counts the full turns too.
#[derive(Default)]
struct Counter(f64);

impl Counter {
    fn follow(&mut self, angle: f64) -> f64 {
        self.0 += (angle - self.0 + PI).rem_euclid(2.0 * PI) - PI;
        self.0
    }
}

/// Spins a body, at a speed given in rad/s, about its center of mass.
fn spin(sim: &mut Sim, body: BodyId, spin: D3) {
    let state = sim.state(body).unwrap();
    sim.set_state(body, State { spin, last: (state.velocity, spin), ..state });
}

/// What is along Z is going to be along Y.
fn laid(mut parts: Vec<Part>) -> Vec<Part> {
    parts.iter_mut().flat_map(|p| &mut p.verts).for_each(|v| *v = V3::new(v.x, v.z, -v.y));
    parts
}

/// A pin that is too thick for its hole, with an arm that hits a lug of the base on its way down. The axis is along Y at the
/// height of 100.
fn tight_hinge() -> (Sim, BodyId, BodyId) {
    let mut sim = Sim::default();
    let lug = block(V3::new(0.0, 15.0, 12.0), V3::new(4.0, 4.0, 20.0));
    let base = laid(vec![plate_with_hole(10.0, 3.0, 0.0, 10.0, 48), lug]);
    let [base, arm] = [base, arm_shape()].map(|parts| sim.add_body(parts, PLASTIC, D3::Z * 100.0).unwrap());
    sim.set_fixed(base, true);
    (sim, base, arm)
}

/// Pulls a point of a body along a path, whose parameter is from 0 to 1, by the hand.
fn pull(sim: &mut Sim, body: BodyId, seconds: f64, path: impl Fn(f64) -> D3) {
    let steps = (seconds * RATE) as usize;
    let anchor = axis(sim, body, path(0.0), D3::Z).point;
    assert!(sim.grab(body, anchor));
    for i in 1..=steps {
        sim.move_grab(path(i as f64 / steps as f64));
        sim.step();
    }
    run(sim, 0.3);
    sim.release();
}

/// What is made by moving a quadrangle along a curve. There is a function that gives its corners at every place.
fn swept(steps: usize, range: (f64, f64), corner: impl Fn(f64, usize) -> D3) -> Part {
    let at = |i: usize, k: usize| corner(range.0 + (range.1 - range.0) * 0.5 * i as f64 / steps as f64, k);
    let mut part = Part::default();
    for (i, k) in (0..=steps).flat_map(|i| (0..4).map(move |k| (i, k))) {
        part.verts.push(at(2 * i, k).as_vec3());
        if i < steps {
            let chord = (at(2 * i, k) + at(2 * i + 2, k)) * 0.5;
            part.deviation = part.deviation.max(at(2 * i + 1, k).distance(chord) as f32);
            let [a, b] = [4 * i + k, 4 * i + (k + 1) % 4].map(|v| v as u32);
            part.tris.extend([[a, b, b + 4], [a, b + 4, a + 4]]);
        }
    }
    let n = 4 * steps as u32;
    part.tris.extend([[0, 2, 1], [0, 3, 2], [n, n + 1, n + 2], [n, n + 2, n + 3]]);
    // Out of the surface, whichever way the corners go around.
    let volume = |[a, b, c]: [u32; 3]| {
        let [a, b, c] = [a, b, c].map(|v| (part.verts[v as usize] - part.verts[0]).as_dvec3());
        a.dot(b.cross(c))
    };
    if part.tris.iter().copied().map(volume).sum::<f64>() < 0.0 {
        part.tris.iter_mut().for_each(|t| t.swap(0, 1));
    }
    part
}

/// Something fixed that holds the others.
fn frame(sim: &mut Sim) -> BodyId {
    let id =
        sim.add_body(vec![block(V3::ZERO, V3::splat(5.0))], PLASTIC, D3::new(0.0, 500.0, 300.0)).unwrap();
    sim.set_fixed(id, true);
    id
}

/// A disk on a hinge of the frame.
fn wheel(sim: &mut Sim, frame: BodyId, radius: f32, center: D3, direction: D3) -> BodyId {
    let turn = glam::Quat::from_rotation_arc(V3::Z, direction.as_vec3());
    let mut disk = cylinder(radius, -2.0, 2.0, 48);
    disk.verts.iter_mut().for_each(|v| *v = turn * *v);
    let id = sim.add_body(vec![disk], PLASTIC, center).unwrap();
    hinge(sim, frame, id, center, direction);
    id
}

const CENTER: D3 = D3::new(0.0, 0.0, 300.0);

/// The shapes may overlap, and the bodies stay where they are, unlike with the mates that the user makes.
#[test]
fn nothing_moves() {
    let (mut sim, base, arm) = tight_hinge();
    let pose = |sim: &Sim| sim.state(arm).unwrap().pose;
    let before = pose(&sim);
    let (point, direction) = (D3::Z * 100.0, D3::Y);
    let mates = hinge(&mut sim, base, arm, point, direction);
    assert!(sim.unsatisfied_mates().is_empty());
    let (a, b) = ((base, point, direction), (arm, point + D3::X * 0.1, direction));
    assert!(mate(&mut sim, MateKind::Coaxial, a, b, 0.0).is_err());
    assert!(mate(&mut sim, MateKind::Ball, a, a, 0.0).is_err());
    assert_eq!((pose(&sim), sim.mates().count()), (before, 2));
    mates.into_iter().for_each(|id| sim.remove_mate(id));
    let [a, b] = [base, arm].map(|id| axis(&sim, id, point, direction));
    assert!(sim.add_mate(MateKind::Ball, a, b).is_err());
    sim.add_mate(MateKind::Coaxial, a, b).unwrap();
    assert!(pose(&sim).0.distance(before.0) > 10.0);
}

/// The contacts that the mates bear are left out, and so are the ones where the shapes overlap. A stop is neither.
#[test]
fn tight_hinge_turns_up_to_stop() {
    for far in [None, Some(0.0), Some(-100.0), Some(2000.0)] {
        let (mut sim, base, arm) = tight_hinge();
        let (point, direction) = (D3::Z * 100.0, D3::Y);
        match far {
            None => _ = guide(&mut sim, base, arm, vec![turning(point, direction, -PI, PI, 0.0)]).unwrap(),
            Some(far) => hinge_from_afar(&mut sim, [base, arm], point, direction, far),
        }
        run(&mut sim, 3.0);
        // Both the arm and the lug are 4 mm wide, and they meet at the upper edge of the lug.
        let expected = FRAC_PI_2 - 2.0 * (2.0_f64 / 13.0).atan() + PLAY / 13.0;
        let angle = angle(&sim, arm, direction);
        assert!((angle - expected).abs() < 0.001, "{far:?}: {angle}, {expected}");
        assert!(sim.is_idle() && sim.unsatisfied_mates().is_empty());
    }
}

/// Parts that merely touch each other when they are mated do not overlap, so they still stop each other: an arm that lies on a
/// post from the outset, and the same if the post is next to something that really overlaps the arm.
#[test]
fn arm_stays_on_its_rest() {
    for with_overlap in [false, true] {
        let mut sim = Sim::default();
        let mut post = vec![cuboid(V3::new(90.0, -5.0, 0.0), V3::new(100.0, 5.0, 60.0))];
        if with_overlap {
            post.push(cuboid(V3::new(20.0, -6.0, 0.0), V3::new(90.0, 6.0, 58.0)));
            post.push(cuboid(V3::new(20.0, -6.0, 58.0), V3::new(30.0, 6.0, 60.5)));
        }
        let arm = vec![cuboid(V3::new(-5.0, -5.0, 60.0), V3::new(120.0, 5.0, 66.0))];
        let [post, arm] = [post, arm].map(|parts| sim.add_body(parts, PLASTIC, D3::Z * 100.0).unwrap());
        sim.set_fixed(post, true);
        hinge(&mut sim, post, arm, D3::Z * 163.0, D3::Y);
        run(&mut sim, 1.0);
        let angle = angle(&sim, arm, D3::Y);
        assert!((angle - PLAY / 100.0).abs() < 0.0001, "{with_overlap}: {angle}");
    }
}

/// A body that rests on another one is in it a little. This is no overlap of the file when another mate is added then.
#[test]
fn support_stays_when_mates_are_added() {
    for (size, first) in [(1.0, true), (1.0, false), (0.1, true), (5.0, true)] {
        let mut sim = Sim::default();
        let plate = vec![cuboid(V3::new(-10.0, -10.0, -4.0) * size, V3::new(10.0, 10.0, 0.0) * size)];
        let plate = sim.add_body(plate, PLASTIC, CENTER).unwrap();
        sim.set_fixed(plate, true);
        let slider = vec![cuboid(V3::new(-5.0, -5.0, 0.05) * size, V3::new(5.0, 5.0, 30.0) * size)];
        let slider = sim.add_body(slider, PLASTIC, CENTER).unwrap();
        let add = |sim: &mut Sim, kind: MateKind, direction: D3| {
            mate(sim, kind, (plate, CENTER, direction), (slider, CENTER, direction), 0.0).unwrap();
        };
        // The first one is added before it comes to rest or afterward.
        if first {
            add(&mut sim, MateKind::Coaxial, D3::Z);
        }
        run(&mut sim, 1.0);
        let height = position(&sim, slider).z;
        for (kind, direction) in
            [(MateKind::Coaxial, D3::Z), (MateKind::Parallel, D3::X), (MateKind::Parallel, D3::X)]
        {
            add(&mut sim, kind, direction);
            run(&mut sim, 1.0);
            let way = height - position(&sim, slider).z;
            assert!(way < PLAY + 0.01, "{size}, {first}, {kind:?}: {way}");
        }
    }
    // An arm that has got to its stop. Its mates are added one after the other, and replaced while nothing moves.
    let (mut sim, base, arm) = tight_hinge();
    let axes = |body| (body, D3::Z * 100.0, D3::Y);
    mate(&mut sim, MateKind::Coaxial, axes(base), axes(arm), 0.0).unwrap();
    run(&mut sim, 3.0);
    let stop = angle(&sim, arm, D3::Y);
    mate(&mut sim, MateKind::Coplanar, axes(base), axes(arm), 0.0).unwrap();
    for _ in 0..2 {
        run(&mut sim, 1.0);
        let now = angle(&sim, arm, D3::Y);
        assert!(stop > 1.0 && (now - stop).abs() < 0.002, "{stop}, {now}");
        sim.mates().collect::<Vec<_>>().into_iter().for_each(|id| sim.remove_mate(id));
        hinge(&mut sim, base, arm, D3::Z * 100.0, D3::Y);
    }
}

/// A flat slider on a base of the same width, with a wall at the end.
#[test]
fn slider_stops_at_wall() {
    let mut sim = Sim::default();
    let base = [[60.0, -5.0], [60.0, 20.0], [50.0, 20.0], [50.0, 0.0], [-20.0, 0.0], [-20.0, -5.0]];
    let (base, slider) = (extrude(&base, 10.0), cuboid(V3::new(0.0, -5.0, 0.0), V3::new(20.0, 5.0, 2.5)));
    let [base, slider] = [base, slider].map(|part| sim.add_body(vec![part], PLASTIC, CENTER).unwrap());
    sim.set_fixed(base, true);
    guide(&mut sim, base, slider, vec![sliding(D3::X, 0.0, 100.0)]).unwrap();
    let start = position(&sim, slider);
    pull(&mut sim, slider, 1.5, |t| CENTER + D3::new(10.0 + 60.0 * t, 0.0, 2.5));
    let way = (position(&sim, slider) - start).x;
    assert!((way - 30.0 - PLAY).abs() < 0.01, "{way}");
}

/// A round post stops another round shape although it is hit almost along the surface, where the directions of the facets matter
/// more than how deep the shapes get into each other.
#[test]
fn round_shapes_stop_at_shallow_angle() {
    let (length, distance) = (140.2 + PLAY, 200.0_f64);
    let mut sim = Sim::default();
    let post =
        sim.add_body(laid(vec![cylinder(30.0, -5.0, 5.0, 64)]), PLASTIC, CENTER + D3::X * distance).unwrap();
    sim.set_fixed(post, true);
    let center = CENTER + DQuat::from_rotation_y(-0.3) * D3::X * length;
    let arm = sim.add_body(laid(vec![cylinder(30.0, -5.0, 5.0, 64)]), PLASTIC, center).unwrap();
    guide(&mut sim, post, arm, vec![turning(CENTER, D3::Y, -50.0, 50.0, 0.0)]).unwrap();
    pull(&mut sim, arm, 1.0, |t| CENTER + DQuat::from_rotation_y(0.6 * t - 0.3) * D3::X * length);
    let angle = 0.3 - angle(&sim, arm, D3::Y);
    let expected = (length.powi(2) + distance.powi(2) - (60.0 - PLAY).powi(2)) / (2.0 * length * distance);
    assert!((angle - expected.acos()).abs() < 0.005, "{angle}, {}", expected.acos());

    // A slider that grazes the post.
    let mut sim = Sim::default();
    let start = CENTER + D3::new(-50.0, 59.88 - PLAY, 0.0);
    let [post, slider] = [CENTER, start]
        .map(|center| sim.add_body(vec![cylinder(30.0, -5.0, 5.0, 128)], PLASTIC, center).unwrap());
    sim.set_fixed(post, true);
    guide(&mut sim, post, slider, vec![sliding(D3::X, 0.0, 200.0)]).unwrap();
    pull(&mut sim, slider, 1.0, |t| start + D3::X * 100.0 * t);
    let place = position(&sim, slider).x;
    let expected = -((60.0 - PLAY).powi(2) - (59.88 - PLAY).powi(2)).sqrt();
    assert!((place - expected).abs() < 0.5, "{place}, {expected}");
}

/// Real parts get past each other with their play where the drawing is not exact, whereas the mates have none. So the parts that
/// they hold may graze each other by a tenth of a millimeter, or less if they are small, but a stop is still a stop. The mates of
/// the user are as they have always been.
#[test]
fn grazes_are_not_stops() {
    for (radius, depth, is_stop) in [
        (10.0, 0.09, false),
        (10.0, 0.3, true),
        (100.0, 0.09, false),
        (100.0, 0.3, true),
        (1.0, 0.009, false),
        (1.0, 0.09, true),
    ] {
        for by_user in [false, true] {
            let mut sim = Sim::default();
            let start = CENTER + D3::new(-1.5 * radius, 2.0 * radius - depth, 0.0);
            let shape = cylinder(radius as f32, -0.5 * radius as f32, 0.5 * radius as f32, 256);
            let [post, slider] =
                [CENTER, start].map(|center| sim.add_body(vec![shape.clone()], PLASTIC, center).unwrap());
            sim.set_fixed(post, true);
            if by_user {
                for direction in [D3::Y, D3::Z] {
                    let [a, b] = [post, slider].map(|id| axis(&sim, id, start, direction));
                    sim.add_mate(MateKind::Coplanar, a, b).unwrap();
                }
            } else {
                guide(&mut sim, post, slider, vec![sliding(D3::X, 0.0, 4.0 * radius)]).unwrap();
            }
            pull(&mut sim, slider, 1.0, |t| start + D3::X * 3.0 * radius * t);
            let place = position(&sim, slider).x / radius;
            let is_held = place < 0.0;
            assert_eq!(is_held, is_stop || by_user, "{radius}, {depth}, {by_user}: {place}");
        }
    }
}

/// A rod on a ball joint is pulled against the rim of its socket and led around it twice. So a contact that is as deep as the play
/// permits goes from one facet to the next one. The ball is a little too large for its cup, as in many drawings.
#[test]
fn rod_stays_within_its_socket() {
    let mut sim = Sim::default();
    let cup = cuboid(V3::new(-4.0, -4.0, -8.0), V3::new(4.0, 4.0, -2.8));
    let socket = sim.add_body(vec![plate_with_hole(20.0, 6.0, 5.0, 10.0, 24), cup], PLASTIC, CENTER).unwrap();
    sim.set_fixed(socket, true);
    let ball = cuboid(V3::splat(-3.0), V3::splat(3.0));
    let rod = sim.add_body(vec![cylinder(2.0, 0.0, 50.0, 24), ball], PLASTIC, CENTER).unwrap();
    mate(&mut sim, MateKind::Ball, (socket, CENTER, D3::Z), (rod, CENTER, D3::Z), 0.0).unwrap();
    let tip = axis(&sim, rod, CENTER + D3::Z * 50.0, D3::Z).point;
    assert!(sim.grab(rod, tip));
    for i in 0..1440 {
        let (turn, out) = (4.0 * PI * i as f64 / 1440.0, (i as f64 / 72.0).min(1.0));
        sim.move_grab(CENTER + D3::new(40.0 * out * turn.cos(), 40.0 * out * turn.sin(), 50.0 - 20.0 * out));
        sim.step();
        // It touches the rim at 21.4 degrees.
        let tilt = (sim.body(rod).unwrap().point(tip) - CENTER).angle_between(D3::Z).to_degrees();
        assert!(tilt < 23.0, "{i}: {tilt}");
    }
}

/// The corner of a blade that turns meets a coarse round surface close to the axis. The arm of this force is only a little longer
/// than what is taken for an error of the surface, and it gets shorter while the play lets the corner in.
#[test]
fn stop_close_to_axis_holds() {
    let mut sim = Sim::default();
    let post = translated(cylinder(3.775, -5.0, 5.0, 14), V3::new(0.4, -4.48, 0.0));
    let blade = cuboid(V3::new(-1.2, -0.445, 0.0), V3::new(1.2, 0.445, 12.0));
    let handle = cuboid(V3::new(0.0, -2.0, 10.0), V3::new(30.0, 2.0, 14.0));
    let [post, blade] =
        [vec![post], vec![blade, handle]].map(|parts| sim.add_body(parts, PLASTIC, CENTER).unwrap());
    sim.set_fixed(post, true);
    hinge(&mut sim, post, blade, CENTER, D3::Z);
    let grip = |way: f64| CENTER + DQuat::from_rotation_z(-way) * D3::X * 30.0 + D3::Z * 12.0;
    pull(&mut sim, blade, 2.0, grip);
    // They touch at 18.4 degrees, and the corner is as deep as the play permits at 24.3.
    let turned = -angle(&sim, blade, D3::Z).to_degrees();
    assert!(turned > 18.0 && turned < 26.5, "{turned}");
}

/// An arm hits the upper corner of a tilted block, which is only a little above the lower side of the arm. It is stopped but not
/// lifted, even though the corner is inside of it by the play then and the way out below is not much longer.
#[test]
fn low_corner_does_not_lift() {
    let blocks = [
        (0.28, 25.6, [5.65, 0.34, 3.43]),
        (0.26, 18.0, [1.62, 4.42, 0.44]),
        (0.23, 20.8, [0.14, 5.18, 5.39]),
        (0.2, 23.4, [3.58, 4.22, 4.52]),
    ];
    for (height, place, [a, b, c]) in blocks {
        let mut sim = Sim::default();
        let turn = DQuat::from_rotation_z(a) * DQuat::from_rotation_x(b) * DQuat::from_rotation_y(c);
        let mut block = block(V3::ZERO, V3::splat(10.0));
        block.verts.iter_mut().for_each(|v| *v = (turn * v.as_dvec3()).as_vec3());
        let top = block.verts.iter().copied().max_by(|a, b| a.z.total_cmp(&b.z)).unwrap();
        let block = translated(block, V3::new(place, -15.0, -2.0 + height) - top);
        let arm = cuboid(V3::new(0.0, -2.0, -2.0), V3::new(30.0, 2.0, 2.0));
        let [block, arm] = [block, arm].map(|part| sim.add_body(vec![part], PLASTIC, CENTER).unwrap());
        sim.set_fixed(block, true);
        hinge(&mut sim, block, arm, CENTER, D3::Z);
        let start = position(&sim, arm).z;
        pull(&mut sim, arm, 0.1, |way| CENTER + DQuat::from_rotation_z(-1.3 * way) * D3::X * 28.0);
        let (turned, lifted) = (-angle(&sim, arm, D3::Z), position(&sim, arm).z - start);
        assert!(turned > 0.3 && turned < 0.8, "{height}: {turned}");
        assert!(lifted.abs() < 0.01 && sim.unsatisfied_mates().is_empty(), "{height}: {lifted}");
    }
}

/// A taper of half a degree is not taken for an error of the round surface.
#[test]
fn tapered_shaft_stops() {
    for general in [false, true] {
        let mut sim = Sim::default();
        let plate = sim.add_body(vec![plate_with_hole(15.0, 5.0, 0.0, 5.0, 64)], PLASTIC, CENTER).unwrap();
        sim.set_fixed(plate, true);
        let mut shaft = cylinder(4.8, -20.0, 20.0, 64);
        shaft.verts.iter_mut().filter(|v| v.z > 0.0).for_each(|v| *v *= V3::new(5.2 / 4.8, 5.2 / 4.8, 1.0));
        let shaft = sim.add_body(vec![shaft], PLASTIC, CENTER + D3::Z * 15.0).unwrap();
        if general {
            let turn = turning(CENTER, D3::Z, -20.0, 20.0, 0.0);
            guide(&mut sim, plate, shaft, vec![sliding(D3::Z, -100.0, 10.0), turn]).unwrap();
        } else {
            let axis = |body| (body, CENTER, D3::Z);
            mate(&mut sim, MateKind::Coaxial, axis(plate), axis(shaft), 0.0).unwrap();
        }
        run(&mut sim, 1.0);
        // It is as wide as the hole in the middle, and wider by the play 10 mm above it, which has to be at the upper rim; the
        // mesh of the hole is a little wider.
        let depth = position(&sim, shaft).z - CENTER.z - 5.0 + PLAY / 0.01;
        assert!(depth.abs() < 1.5, "{general}: {depth}");
    }
}

/// A ball that is too large for its socket.
#[test]
fn ball_turns_in_all_directions() {
    let mut sim = Sim::default();
    let socket = sim.add_body(vec![plate_with_hole(10.0, 4.0, -3.0, 3.0, 48)], PLASTIC, CENTER).unwrap();
    sim.set_fixed(socket, true);
    let stick = vec![block(V3::ZERO, V3::splat(6.0)), block(V3::Z * 20.0, V3::new(3.0, 3.0, 40.0))];
    let stick = sim.add_body(stick, PLASTIC, CENTER).unwrap();
    mate(&mut sim, MateKind::Ball, (socket, CENTER, D3::Z), (stick, CENTER, D3::Z), 0.0).unwrap();
    let center = axis(&sim, stick, CENTER, D3::Z).point;
    let top = D3::Z * 40.0;
    for direction in [D3::X, D3::Y, D3::new(-1.0, -1.0, 0.0).normalize()] {
        let at = |sim: &Sim, t: f64| {
            let from = sim.body(stick).unwrap().point(center + V3::Z * 40.0) - CENTER;
            CENTER + from.lerp((top + direction * 20.0).normalize() * 40.0, t).normalize() * 40.0
        };
        let (from, to) = (at(&sim, 0.0), at(&sim, 1.0));
        pull(&mut sim, stick, 0.5, |t| CENTER + (from.lerp(to, t) - CENTER).normalize() * 40.0);
        let body = sim.body(stick).unwrap();
        assert!(body.point(center).distance(CENTER) < 0.01, "{}", body.point(center));
        assert!(
            body.point(center + V3::Z * 40.0).distance(to) < 2.0,
            "{}",
            body.point(center + V3::Z * 40.0)
        );
    }
}

/// The general mate behaves like the special ones, also as regards friction.
#[test]
fn paths_replace_other_mates() {
    let mut ways = vec![];
    for general in [false, true] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let wheel = sim.add_body(vec![cylinder(20.0, 0.0, 5.0, 48)], PLASTIC, CENTER).unwrap();
        if general {
            let paths = vec![sliding(D3::Z, -100.0, 20.0), turning(CENTER, D3::Z, -100.0, 100.0, 0.0)];
            guide(&mut sim, base, wheel, paths).unwrap();
        } else {
            let axis = |body| (body, CENTER, D3::Z);
            mate(&mut sim, MateKind::Coaxial, axis(base), axis(wheel), 0.0).unwrap();
        }
        spin(&mut sim, wheel, D3::Z * 20.0);
        let mut turns = Counter::default();
        for _ in 0..24 {
            sim.step();
            turns.follow(angle(&sim, wheel, D3::Z));
        }
        ways.push((turns.0, sim.state(wheel).unwrap().pose.0.z));
    }
    let [(a, za), (b, zb)] = ways[..] else { unreachable!() };
    assert!((a - b).abs() < 0.01 * a && (za - zb).abs() < 0.01 * (300.0 - za), "{ways:?}");
}

/// The ends of a path are stops. They neither throw the body back nor hold on to it.
#[test]
fn path_ends_with_stops() {
    for speed in [5.0, 90.0] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let wheel = sim.add_body(vec![cylinder(20.0, 0.0, 5.0, 48)], PLASTIC, CENTER).unwrap();
        guide(&mut sim, base, wheel, vec![turning(CENTER, D3::Z, -0.5, 1.0, 0.0)]).unwrap();
        spin(&mut sim, wheel, D3::Z * speed);
        let mut farthest = 0.0_f64;
        for _ in 0..240 {
            sim.step();
            farthest = farthest.max(angle(&sim, wheel, D3::Z));
        }
        let end = angle(&sim, wheel, D3::Z);
        assert!((farthest - 1.0).abs() < 0.001 && (end - 1.0).abs() < 0.001, "{speed}: {farthest}, {end}");
        let at = |angle: f64| CENTER + DQuat::from_rotation_z(angle) * D3::X * 20.0;
        pull(&mut sim, wheel, 0.5, |t| at(1.0 - t));
        assert!(angle(&sim, wheel, D3::Z).abs() < 0.03, "{}", angle(&sim, wheel, D3::Z));
        pull(&mut sim, wheel, 0.5, |t| at(-t));
        assert!((angle(&sim, wheel, D3::Z) + 0.5).abs() < 0.001, "{}", angle(&sim, wheel, D3::Z));
        assert!(sim.unsatisfied_mates().is_empty());
    }
}

/// A stop also holds a body that is carried around, which would fly off along a straight line otherwise.
#[test]
fn stop_holds_on_turntable() {
    for speed in [10.0, 20.0, 40.0] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let table = sim.add_body(vec![cylinder(70.0, -12.0, -8.0, 48)], Mass::Total(2000.0), CENTER).unwrap();
        hinge(&mut sim, base, table, CENTER, D3::Z);
        let start = CENTER + D3::X * 50.0;
        let slider = sim.add_body(vec![block(V3::ZERO, V3::splat(10.0))], PLASTIC, start).unwrap();
        // It begins at the outer stop.
        guide(&mut sim, table, slider, vec![sliding(D3::X, -10.0, 0.0)]).unwrap();
        for id in [table, slider] {
            let state = sim.state(id).unwrap();
            let (velocity, spin) = ((D3::Z * speed).cross(state.pose.0 - CENTER), D3::Z * speed);
            sim.set_state(id, State { velocity, spin, last: (velocity, spin), ..state });
        }
        for _ in 0..240 {
            sim.step();
            let off = position(&sim, slider).truncate().length() - 50.0;
            assert!(off.abs() < 0.01 && sim.unsatisfied_mates().is_empty(), "{speed}: {off}");
        }
    }
}

/// A long bar leans on the lower end of an inclined slot. However it is tilted there, this is no conflict.
#[test]
fn tilted_bar_is_no_conflict() {
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let bar = vec![block(V3::new(0.0, 0.0, -80.0), V3::new(6.0, 4.0, 200.0))];
    let bar = sim.add_body(bar, PLASTIC, CENTER).unwrap();
    let slot = DQuat::from_rotation_y(4.0_f64.to_radians()) * D3::X;
    let turn = turning(CENTER, D3::Y, -20.0, 20.0, 0.0);
    guide(&mut sim, base, bar, vec![sliding(slot, -20.0, 20.0), turn]).unwrap();
    run(&mut sim, 5.0);
    let tip = position(&sim, bar) - D3::Z * 100.0;
    let held = axis(&sim, bar, tip, D3::Z).point;
    assert!(sim.grab(bar, held));
    sim.move_grab(tip + D3::new(5.0, 0.0, -100.0));
    run(&mut sim, 2.0);
    for _ in 0..240 {
        sim.step();
        assert!(sim.unsatisfied_mates().is_empty());
    }
}

/// The phase of a screw is kept for any number of turns.
#[test]
fn helix_does_not_drift() {
    for lead in [1.0, 5.0] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let nut = sim.add_body(vec![cylinder(10.0, -5.0, 5.0, 48)], PLASTIC, CENTER).unwrap();
        guide(&mut sim, base, nut, vec![turning(CENTER, D3::Z, -40.0, 40.0, lead)]).unwrap();
        let mut turns = Counter::default();
        for _ in 0..1200 {
            sim.step();
            let (angle, height) = (turns.follow(angle(&sim, nut, D3::Z)), position(&sim, nut).z - CENTER.z);
            assert!((height - lead * angle).abs() < 0.005, "{lead}: {height}, {angle}");
        }
        assert!((turns.0 + 40.0).abs() < 0.01, "{lead}: {}", turns.0);
    }
}

/// A carriage follows a curved rail at any speed.
#[test]
fn rail_is_followed() {
    let curve = |q: f64| (D3::new(q, 20.0 * (q / 40.0).sin(), 0.0), (0.5 * (q / 40.0).cos()).atan());
    for speed in [200.0, 3000.0] {
        let (start, heading) = curve(0.0);
        let row = |i: i32| {
            let (place, angle) = curve(i as f64);
            let turn = DQuat::from_rotation_z(angle - heading);
            (i as f64, CENTER + place - start - turn * CENTER, turn)
        };
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let car = sim.add_body(vec![block(V3::ZERO, V3::new(20.0, 10.0, 5.0))], PLASTIC, CENTER).unwrap();
        guide(&mut sim, base, car, vec![Path((-100..=200).map(row).collect())]).unwrap();
        let velocity = D3::new(1.0, 0.5, 0.0).normalize() * speed;
        let state = sim.state(car).unwrap();
        sim.set_state(car, State { velocity, last: (velocity, D3::ZERO), ..state });
        for _ in 0..240 {
            sim.step();
            let place = position(&sim, car) - CENTER;
            let expected = curve(place.x);
            assert!(place.distance(expected.0) < 0.05, "{speed}: {place}, {}", expected.0);
            assert!((angle(&sim, car, D3::Z) - (expected.1 - heading)).abs() < 0.002, "{speed}: {place}");
        }
        // Friction stops it unless this is the end of the rail.
        let end = position(&sim, car).x;
        assert!(
            if speed > 1000.0 { (end - 200.0).abs() < 0.01 } else { end > 20.0 && end < 100.0 },
            "{speed}: {end}"
        );
    }
}

/// A bayonet: down and then around, and back again. It must not slip off the corner.
#[test]
fn path_has_sharp_corner() {
    let down = D3::Z * -15.0;
    let rows = [(0.0, D3::ZERO, 0.0), (15.0, down, 0.0), (35.0, down, FRAC_PI_2)];
    let path = Path(rows.map(|(value, shift, angle)| (value, shift, DQuat::from_rotation_z(angle))).to_vec());
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let plug = sim.add_body(vec![block(V3::ZERO, V3::new(40.0, 10.0, 10.0))], PLASTIC, CENTER).unwrap();
    guide(&mut sim, base, plug, vec![path]).unwrap();
    let side = CENTER + D3::X * 20.0;
    let around = |angle: f64| CENTER + down + DQuat::from_rotation_z(angle) * D3::X * 20.0;
    let expect = |sim: &Sim, height: f64, turn: f64| {
        let now = (position(sim, plug).z - CENTER.z, angle(sim, plug, D3::Z));
        assert!((now.0 - height).abs() < 0.02 && (now.1 - turn).abs() < 0.01, "{now:?}, {height}, {turn}");
    };
    pull(&mut sim, plug, 0.5, |t| side - D3::Z * 20.0 * t);
    expect(&sim, -15.0, 0.0);
    pull(&mut sim, plug, 0.5, |t| around(1.8 * t));
    expect(&sim, -15.0, FRAC_PI_2);
    pull(&mut sim, plug, 0.3, |t| around(FRAC_PI_2) + D3::Z * 10.0 * t);
    expect(&sim, -15.0, FRAC_PI_2);
    pull(&mut sim, plug, 0.5, |t| around(FRAC_PI_2 - 1.8 * t));
    expect(&sim, -15.0, 0.0);
    run(&mut sim, 1.0);
    expect(&sim, -15.0, 0.0);
    assert!(sim.grab(plug, axis(&sim, plug, side + down, D3::Z).point));
    sim.move_grab(side);
    run(&mut sim, 0.5);
    expect(&sim, 0.0, 0.0);
}

/// A pin in a curved slot, with a bar on it that turns freely: two motions that depend on each other.
#[test]
fn pin_follows_slot() {
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let bar = vec![block(V3::new(20.0, 0.0, 0.0), V3::new(50.0, 6.0, 4.0))];
    let bar = sim.add_body(bar, PLASTIC, CENTER).unwrap();
    let pin = axis(&sim, bar, CENTER, D3::Z).point;
    // An arc with the radius of 30 mm, which begins along Y.
    let slot = |way: f64| D3::new(30.0 * (1.0 - (way / 30.0).cos()), 30.0 * (way / 30.0).sin(), 0.0);
    let curve = Path((-40..=40).map(|i| (i as f64, slot(i as f64), DQuat::IDENTITY)).collect());
    guide(&mut sim, base, bar, vec![curve, turning(CENTER, D3::Z, -20.0, 20.0, 0.0)]).unwrap();
    let end = CENTER + D3::X * 40.0;
    assert!(sim.grab(bar, axis(&sim, bar, end, D3::Z).point));
    let (mut farthest, mut turned) = (0.0_f64, 0.0_f64);
    for i in 0..480 {
        let t = i as f64 / 480.0;
        sim.move_grab(end + D3::new(-20.0 * t, 60.0 * (t * PI).sin(), 0.0));
        sim.step();
        let place = sim.body(bar).unwrap().point(pin) - CENTER;
        let off = place.truncate().distance(glam::DVec2::X * 30.0) - 30.0;
        assert!(off.abs() < 0.02 && place.z.abs() < 0.01, "{off}, {place}");
        farthest = farthest.max(place.y.abs());
        turned = turned.max(angle(&sim, bar, D3::Z).abs());
    }
    assert!(farthest > 15.0 && turned > 0.3, "{farthest}, {turned}");
}

/// A bayonet is pushed in, turned, turned back, and drawn straight out again after a while, whatever its size is. It may be past
/// the corner by less than what can be seen then, and nothing turns it any farther.
#[test]
fn bayonet_gets_out() {
    for i in 0..60 {
        let (depth, length) = (5.0 + 0.33 * i as f64, 20.0 + 1.01 * (i * 7 % 60) as f64);
        let down = D3::Z * -depth;
        let rows = [(0.0, D3::ZERO, 0.0), (1.0, down, 0.0), (2.0, down, FRAC_PI_2)];
        let row = |(value, shift, angle): (f64, D3, f64)| {
            let turn = DQuat::from_rotation_z(angle);
            (value, CENTER + shift - turn * CENTER, turn)
        };
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let size = V3::new(length as f32, 5.0 + 0.34 * (i * 11 % 60) as f32, 10.0);
        let plug = sim.add_body(vec![block(V3::ZERO, size)], PLASTIC, CENTER).unwrap();
        guide(&mut sim, base, plug, vec![Path(rows.map(row).to_vec())]).unwrap();
        let side = CENTER + D3::X * (length / 2.0);
        let around = |angle: f64| CENTER + down + DQuat::from_rotation_z(angle) * D3::X * (length / 2.0);
        pull(&mut sim, plug, 0.5, |way| side - D3::Z * (depth + 5.0) * way);
        pull(&mut sim, plug, 0.5, |way| around(1.8 * way));
        pull(&mut sim, plug, 0.5, |way| around(FRAC_PI_2 - 1.8 * way));
        run(&mut sim, 0.5);
        assert!((position(&sim, plug).z - CENTER.z + depth).abs() < 0.02, "{depth}, {length}");
        assert!(sim.grab(plug, axis(&sim, plug, side + down, D3::Z).point));
        for i in 0..240 {
            sim.move_grab(side + down * (1.0 - i as f64 / 120.0).max(0.0));
            sim.step();
        }
        let left = position(&sim, plug).z - CENTER.z;
        assert!(left.abs() < 0.1, "{depth}, {length}: {left}");
    }
}

/// Two straight legs at any angle to each other. It does not matter which of them comes first in the table.
#[test]
fn corner_leads_either_way() {
    let leg = |degrees: f64| DQuat::from_rotation_y(degrees.to_radians()) * D3::X * 20.0;
    // The angles are below the horizon. The body begins at the corner and slides down the only leg that leads down, or begins
    // at the end of the first leg and gets as far as gravity takes it.
    for (first, second) in [
        (90.0, 0.0),
        (90.0, 180.0),
        (90.0, -89.99),
        (60.0, -30.0),
        (45.0, 180.0),
        (30.0, 0.01),
        (75.0, -45.0),
    ] {
        for reversed in [false, true] {
            let add = |start: D3| {
                let mut points = [leg(first), D3::ZERO, leg(second)];
                if reversed {
                    points.reverse();
                }
                let row = |(i, p): (usize, &D3)| ((i as f64 - 1.0) * 20.0, *p - start, DQuat::IDENTITY);
                let mut rows: Vec<_> = points.iter().enumerate().map(row).collect();
                let zero = rows.iter().find(|r| r.1.length() < 1.0e-9).unwrap().0;
                rows.iter_mut().for_each(|r| r.0 -= zero);
                let mut sim = Sim::default();
                let base = frame(&mut sim);
                let cube = vec![block(V3::ZERO, V3::splat(10.0))];
                let cube = sim.add_body(cube, PLASTIC, CENTER + start).unwrap();
                guide(&mut sim, base, cube, vec![Path(rows)]).unwrap();
                (sim, cube)
            };
            let (mut sim, cube) = add(D3::ZERO);
            run(&mut sim, 2.0);
            let end = position(&sim, cube) - CENTER;
            assert!(end.distance(leg(first)) < 0.01, "{first}, {second}, {reversed}: {end}");
            // Upside down, the second leg is the one to begin with unless it is level.
            if (1.0..179.0).contains(&-second) {
                let (mut sim, cube) = add(leg(second));
                for _ in 0..480 {
                    sim.step();
                    let place = position(&sim, cube) - CENTER;
                    let off = [leg(first), leg(second)].map(|end| {
                        let part = (place.dot(end) / end.length_squared()).clamp(0.0, 1.0);
                        place.distance(end * part)
                    });
                    assert!(off[0].min(off[1]) < 0.01, "{first}, {second}, {reversed}: {place}");
                }
                let end = position(&sim, cube) - CENTER;
                assert!(end.distance(leg(first)) < 0.01, "{first}, {second}, {reversed}: {end}");
            }
        }
    }
}

/// Two bodies and the path of the second one, which has walls.
struct Mechanism {
    fixed: Vec<Part>,
    moving: Vec<Part>,
    pose: Box<dyn Fn(f64) -> (D3, DQuat)>,
    range: (f64, f64),
    /// Whether it is a pin that turns as well.
    is_pin: bool,
    /// Where the hand takes it, and how far.
    handle: D3,
    target: f64,
}

/// Radius of the pins.
const PIN: f64 = 3.0;

/// A pin in a slot that has the shape of an S and an end.
fn slot(steps: usize, clearance: f64) -> Mechanism {
    let curve = |x: f64| D3::new(x, 20.0 * (x / 40.0).sin(), 0.0);
    let side = |sign: f64| {
        swept(steps, (-75.0, 62.0), move |x, k| {
            let (height, offset) = [(-5.0, 0.0), (5.0, 0.0), (5.0, 7.0), (-5.0, 7.0)][k];
            let across = D3::new(-0.5 * (x / 40.0).cos(), 1.0, 0.0).normalize();
            curve(x) + across * (sign * (PIN + clearance + offset)) + D3::Z * height
        })
    };
    // The curve is level there.
    let end = block((curve(20.0 * PI) + D3::X * 8.0).as_vec3(), V3::new(10.0, 16.0, 10.0));
    Mechanism {
        fixed: vec![side(1.0), side(-1.0), end],
        moving: vec![cylinder(PIN as f32, -5.5, 9.0, 48)],
        pose: Box::new(move |x| (curve(x), DQuat::IDENTITY)),
        range: (-70.0, 80.0),
        is_pin: true,
        handle: D3::Z * 9.0,
        target: 60.0,
    }
}

/// A carriage with rollers on both sides of a curved rail.
fn rail(steps: usize, clearance: f64) -> Mechanism {
    let curve = |x: f64| D3::new(x, 20.0 * (x / 40.0).sin(), 0.0);
    let turn = |x: f64| DQuat::from_rotation_z((0.5 * (x / 40.0).cos()).atan());
    let rail = swept(steps, (-90.0, 90.0), move |x, k| {
        let (height, offset) = [(-5.0, 4.0), (5.0, 4.0), (5.0, -4.0), (-5.0, -4.0)][k];
        curve(x) + turn(x) * D3::Y * offset + D3::Z * height
    });
    let roller = |side: f64| translated(cylinder(2.0, -4.0, 8.0, 32), (turn(0.0) * D3::Y * side).as_vec3());
    Mechanism {
        fixed: vec![rail],
        moving: vec![roller(6.0 + clearance), roller(-6.0 - clearance), cylinder(10.0, 6.0, 10.0, 32)],
        pose: Box::new(move |x| (curve(x), turn(x) * turn(0.0).conjugate())),
        range: (-85.0, 85.0),
        is_pin: false,
        handle: D3::Z * 10.0,
        target: 70.0,
    }
}

/// A drum with a groove that turns about a fixed pin and moves along its axis.
fn cam(steps: usize, clearance: f64) -> Mechanism {
    let rise = |turn: f64| D3::Z * (8.0 * (2.0 * turn).sin());
    let side = |sign: f64| {
        swept(steps, (-2.2, 2.2), move |turn, k| {
            let (radius, offset) = [(14.0, 0.0), (20.0, 0.0), (20.0, 6.0), (14.0, 6.0)][k];
            // Where the surface of the pin does not move across itself relative to the drum.
            let mut point = D3::X * radius;
            for _ in 0..50 {
                let across = D3::new(0.0, -16.0 * (2.0 * turn).cos(), point.x).normalize();
                let side = across * (sign * (PIN + clearance + offset));
                point = D3::new((radius * radius - side.y * side.y).sqrt(), side.y, side.z);
            }
            DQuat::from_rotation_z(turn) * (point + rise(turn))
        })
    };
    Mechanism {
        fixed: vec![radial(cylinder(PIN as f32, 14.5, 40.0, 48))],
        moving: vec![side(1.0), side(-1.0), cylinder(13.0, -20.0, 20.0, 48)],
        pose: Box::new(move |turn| (-rise(turn), DQuat::from_rotation_z(-turn))),
        range: (-2.0, 2.0),
        is_pin: false,
        handle: D3::new(0.0, 13.0, 20.0),
        target: 1.8,
    }
}

/// A pin in a slot of a tube, which goes down and then around.
fn bayonet(steps: usize, clearance: f64) -> Mechanism {
    let half = PIN + clearance;
    let at = |radius: f64, angle: f64, z: f64| DQuat::from_rotation_z(angle) * D3::X * radius + D3::Z * z;
    let corners = [(17.0, 0.0), (20.0, 0.0), (20.0, 6.0), (17.0, 6.0)];
    let down = |sign: f64, low: f64| {
        swept(1, (low, 10.0), move |z, k| at(corners[k].0, sign * (half + corners[k].1) / corners[k].0, z))
    };
    let around = |sign: f64, from: f64| {
        swept(steps, (from, 2.2), move |a, k| at(corners[k].0, a, -15.0 + sign * (half + corners[k].1)))
    };
    Mechanism {
        fixed: vec![
            down(-1.0, -15.0 - half),
            down(1.0, half - 15.0),
            around(1.0, half / 17.0),
            around(-1.0, -0.5),
        ],
        moving: vec![radial(cylinder(PIN as f32, 0.0, 22.0, 48)), cylinder(8.0, -5.0, 30.0, 48)],
        pose: Box::new(|way| (D3::Z * -way.min(15.0), DQuat::from_rotation_z((way - 15.0).max(0.0) / 20.0))),
        range: (0.0, 50.0),
        is_pin: false,
        handle: D3::X * 21.0,
        target: 45.0,
    }
}

/// What is along Z is going to be along X.
fn radial(part: Part) -> Part {
    Part { verts: part.verts.iter().map(|v| V3::new(v.z, v.x, v.y)).collect(), ..part }
}

/// Moves the second body by the hand, and tells how far it is from where it has to be, mm.
fn drive(
    Mechanism { fixed, moving, pose, range, is_pin, handle, .. }: &Mechanism,
    rows: i32,
    target: f64,
    is_uneven: bool,
) -> f64 {
    let mut sim = Sim::default();
    let [fixed, moving] = [fixed, moving].map(|parts| sim.add_body(parts.clone(), PLASTIC, CENTER).unwrap());
    sim.set_fixed(fixed, true);
    // The bayonet has a corner at 15.
    let even = (0..=rows).map(|i| range.0 + (range.1 - range.0) * i as f64 / rows as f64);
    let mut values: Vec<f64> = even.chain([0.0, if range.1 > 15.0 { 15.0 } else { 0.0 }]).collect();
    values.sort_by(f64::total_cmp);
    values.dedup_by(|a, b| (*a - *b).abs() < 1.0e-9);
    let row = |value: f64| (value, CENTER + pose(value).0 - pose(value).1 * CENTER, pose(value).1);
    let mut rows: Vec<_> = values.into_iter().map(row).collect();
    if is_uneven {
        // From one row to the next one, the values differ by 0.001 to 1000.
        let value =
            |k: i32| f64::from(k.signum()) * (1..=k.abs()).map(|i| 10.0_f64.powi(i * 3 % 7 - 3)).sum::<f64>();
        let zero = rows.iter().position(|r| r.0 == 0.0).unwrap() as i32;
        rows.iter_mut().zip(-zero..).for_each(|(row, k)| row.0 = value(k));
    }
    let mut paths = vec![Path(rows)];
    if *is_pin {
        paths.push(turning(CENTER, D3::Z, -20.0, 20.0, 0.0));
    }
    guide(&mut sim, fixed, moving, paths).unwrap();
    let hand = |value: f64| CENTER + pose(value).0 + pose(value).1 * *handle;
    let anchor = axis(&sim, moving, hand(0.0), D3::Z).point;
    pull(&mut sim, moving, 2.0, |t| hand(target * t));
    sim.body(moving).unwrap().point(anchor).distance(hand(target))
}

/// The walls that guide a part do not get in its way, whether they fit exactly, are a little too tight, or are made of few
/// facets, as long as they are along its path. What is across the path stops it.
#[test]
fn parts_move_between_walls() {
    type Make = fn(usize, f64) -> Mechanism;
    for (name, make) in [("slot", slot as Make), ("rail", rail), ("cam", cam), ("bayonet", bayonet)] {
        for (rows, steps) in [(30, 25), (30, 200), (150, 25), (150, 60), (150, 200)] {
            for clearance in [0.1, 0.0, -0.02] {
                let mechanism = make(steps, clearance);
                for is_uneven in [false, true] {
                    let off = drive(&mechanism, rows, mechanism.target, is_uneven);
                    assert!(
                        off < 0.5,
                        "{name}, {rows} rows, {steps} steps, {clearance} mm, {is_uneven}: {off} mm off"
                    );
                }
            }
        }
    }
    // The end of the slot is at 62.8 mm.
    let off = drive(&slot(60, 0.0), 150, 75.0, false);
    assert!((off - 12.2).abs() < 1.5, "{off}");
}

/// The values of a path only tell the order of the poses, so it does not matter how they are distributed.
#[test]
fn values_may_be_uneven() {
    for last in [5.0, 2.0, 1.01] {
        let mut sim = Sim::default();
        let wall = sim.add_body(vec![block(V3::ZERO, V3::new(4.0, 40.0, 40.0))], PLASTIC, CENTER).unwrap();
        sim.set_fixed(wall, true);
        let start = CENTER - D3::X * 30.0;
        let cube = sim.add_body(vec![block(V3::ZERO, V3::splat(14.0))], PLASTIC, start).unwrap();
        let rows = [(0.0, 0.0), (1.0, 60.0), (last, 300.0)];
        let path = Path(rows.map(|(value, way)| (value, D3::X * way, DQuat::IDENTITY)).to_vec());
        guide(&mut sim, wall, cube, vec![path]).unwrap();
        pull(&mut sim, cube, 1.0, |t| start + D3::X * 50.0 * t);
        let way = (position(&sim, cube) - start).x;
        assert!((way - 21.0 - PLAY).abs() < 0.01, "{last}: {way}");
    }
}

/// A block slides down a steep leg and continues along a gentle one. It does not matter which of them comes first in the table.
#[test]
fn corner_adds_no_energy() {
    let leg = |degrees: f64| DQuat::from_rotation_y(degrees.to_radians()) * D3::X * 40.0;
    for (first, second) in [(45.0, 5.0), (75.0, 30.0), (60.0, -10.0)] {
        for sign in [1.0, -1.0] {
            let mut rows = vec![(0.0, D3::ZERO), (sign, leg(first)), (2.0 * sign, leg(first) + leg(second))];
            rows.sort_by(|a: &(f64, D3), b| a.0.total_cmp(&b.0));
            let path = Path(rows.into_iter().map(|(value, place)| (value, place, DQuat::IDENTITY)).collect());
            let mut sim = Sim::default();
            let base = frame(&mut sim);
            let block = sim.add_body(vec![block(V3::ZERO, V3::splat(10.0))], PLASTIC, CENTER).unwrap();
            guide(&mut sim, base, block, vec![path]).unwrap();
            let mut last = f64::INFINITY;
            for i in 0..240 {
                sim.step();
                let state = sim.state(block).unwrap();
                // As a height.
                let energy = state.velocity.length_squared() / 2.0 / 9806.65 + state.pose.0.z;
                assert!(energy < last + 0.1, "{first}, {second}, {sign}, {i}: {last}, {energy}");
                last = energy;
            }
        }
    }
}

/// Whether a path has a sharp corner depends on the body that is moved and not on what the fixed one looks like and where it is. A
/// block goes down and then back and down while it turns. The fixed body is either small and on the axis of this rotation or large.
#[test]
fn corner_is_that_of_the_moving_body() {
    let bases = [(5.0, D3::new(0.0, 500.0, 0.0)), (300.0, D3::new(-250.0, 400.0, 200.0))];
    let speeds = bases.map(|(size, place)| {
        let mut sim = Sim::default();
        let base = sim.add_body(vec![block(V3::ZERO, V3::splat(size))], PLASTIC, CENTER + place).unwrap();
        sim.set_fixed(base, true);
        let block = sim.add_body(vec![block(V3::ZERO, V3::splat(10.0))], PLASTIC, CENTER).unwrap();
        let corner = D3::Z * -40.0;
        let end = corner + DQuat::from_rotation_y(5.0 * PI / 6.0) * D3::X * 40.0;
        let row = |value: f64, place: D3, turn: DQuat| (value, CENTER + place - turn * CENTER, turn);
        let turn = DQuat::from_rotation_y(PI / 6.0);
        let rows =
            vec![row(0.0, D3::ZERO, DQuat::IDENTITY), row(1.0, corner, DQuat::IDENTITY), row(2.0, end, turn)];
        guide(&mut sim, base, block, vec![Path(rows)]).unwrap();
        // It is just past the corner then.
        (0..26).for_each(|_| sim.step());
        sim.state(block).unwrap().velocity.length()
    });
    assert!((speeds[0] - speeds[1]).abs() < 0.02 * speeds[0], "{speeds:?}");
}

/// A bar hangs on a pin in a slot that is an arc. It comes to rest at the bottom even if the table has few rows, so that they are
/// at a considerable angle to each other.
#[test]
fn pin_rests_in_coarse_slot() {
    for (degrees, start) in [(5.0_f64, 0.9), (15.0, -1.1), (15.0, 0.3), (19.0, 0.7), (19.0, -0.4)] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let place = |a: f64| D3::new(a.sin(), 0.0, 1.0 - a.cos()) * 15.0;
        let pivot = CENTER + place(start);
        let bar = vec![block(V3::new(20.0, 0.0, 0.0), V3::new(50.0, 6.0, 4.0))];
        let bar = sim.add_body(bar, PLASTIC, pivot).unwrap();
        let mut angles: Vec<f64> = (-20..=20).map(|i| (i as f64 + 0.3) * degrees.to_radians()).collect();
        angles.retain(|a| a.abs() < 1.6);
        angles.push(start);
        angles.sort_by(f64::total_cmp);
        let row = |a: f64| (a - start, place(a) - place(start), DQuat::IDENTITY);
        let slot = Path(angles.into_iter().map(row).collect());
        guide(&mut sim, base, bar, vec![slot, turning(pivot, D3::Y, -20.0, 20.0, 0.0)]).unwrap();
        run(&mut sim, 30.0);
        assert!(sim.is_idle() && sim.unsatisfied_mates().is_empty(), "{degrees}, {start}");
    }
}

/// The tolerances that a bend needs end near it. Before it, a body stops at what is in its way, and does not feel the slope.
#[test]
fn bend_does_not_matter_far_from_it() {
    let row = |(value, x, z): (f64, f64, f64)| (value, D3::new(x, 0.0, z), DQuat::IDENTITY);
    let cube = |sim: &mut Sim| sim.add_body(vec![block(V3::ZERO, V3::splat(20.0))], PLASTIC, CENTER).unwrap();
    // The cube slides down a slight slope until it gets to a plate.
    let mut sim = Sim::default();
    let plate =
        sim.add_body(vec![block(V3::new(0.0, 0.0, -18.0), V3::new(600.0, 100.0, 10.0))], PLASTIC, CENTER);
    let plate = plate.unwrap();
    sim.set_fixed(plate, true);
    let slider = cube(&mut sim);
    let rows = [(0.0, 0.0, 0.0), (1.0, 200.0, -20.0), (2.0, 240.0, -12.0)].map(row).to_vec();
    guide(&mut sim, plate, slider, vec![Path(rows)]).unwrap();
    run(&mut sim, 1.0);
    let way = (position(&sim, slider) - CENTER).x;
    assert!((way - 30.0 - 10.0 * PLAY).abs() < 0.1, "{way}");
    // It rests on a level way, whose slope is 50 mm or 3 mm ahead.
    for ahead in [50.0, 3.0] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let slider = cube(&mut sim);
        let rows = [(-250.0, -250.0, 0.0), (0.0, 0.0, 0.0), (50.0, ahead, 0.0), (100.0, ahead + 48.0, -15.0)];
        guide(&mut sim, base, slider, vec![Path(rows.map(row).to_vec())]).unwrap();
        run(&mut sim, 1.0);
        let way = position(&sim, slider).distance(CENTER);
        assert!(way < 0.001, "{ahead}: {way}");
    }
}

/// Where a path bends depends on the body itself and not on how far it has come. An arc continues a straight way without a stop.
#[test]
fn long_path_has_no_bend() {
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let body = sim.add_body(vec![cylinder(10.0, -2.0, 2.0, 48)], PLASTIC, CENTER).unwrap();
    let pivot = D3::new(300.0, 50.0, 0.0);
    let arc = |angle: f64| {
        let turn = DQuat::from_rotation_z(angle);
        (300.0 + 50.0 * angle, CENTER + pivot - turn * (CENTER + D3::Y * 50.0), turn)
    };
    let rows =
        vec![(0.0, D3::ZERO, DQuat::IDENTITY), (300.0, D3::X * 300.0, DQuat::IDENTITY), arc(1.5), arc(3.0)];
    guide(&mut sim, base, body, vec![Path(rows)]).unwrap();
    let (state, velocity) = (sim.state(body).unwrap(), D3::X * 1000.0);
    sim.set_state(body, State { velocity, last: (velocity, D3::ZERO), ..state });
    run(&mut sim, 0.28);
    let before = sim.state(body).unwrap().velocity.length();
    run(&mut sim, 0.1);
    let after = sim.state(body).unwrap().velocity.length();
    assert!(position(&sim, body).y > 1.0 && after > 0.91 * before, "{before}, {after}");
}

/// The contact that stops a screw does not depend on where the origins of the bodies are, and which of them is the first one.
#[test]
fn stop_of_screw_works_anywhere() {
    for (far, is_first) in [(0.0, false), (250.0, false), (250.0, true)] {
        let mut sim = Sim::default();
        let start = CENTER + D3::new(far, 0.0, 7.0);
        let plate = |sim: &mut Sim| {
            let id =
                sim.add_body(vec![block(V3::ZERO, V3::new(600.0, 100.0, 10.0))], PLASTIC, CENTER).unwrap();
            sim.set_fixed(id, true);
            id
        };
        let screw = |sim: &mut Sim| sim.add_body(vec![cylinder(3.0, -1.0, 1.0, 48)], PLASTIC, start).unwrap();
        let first = is_first.then(|| screw(&mut sim));
        let plate = plate(&mut sim);
        let screw = first.unwrap_or_else(|| screw(&mut sim));
        // The smallest metric screws have a pitch of a quarter of a millimeter.
        let helix = turning(start, D3::Z, -40.0, 0.0, 0.25 / (2.0 * PI));
        guide(&mut sim, plate, screw, vec![helix]).unwrap();
        run(&mut sim, 6.0);
        let way = start.z - position(&sim, screw).z;
        // The play is a hundredth of the radius.
        assert!((way - 1.03).abs() < 0.01, "{far}, {is_first}: {way}");
    }
}

/// A large nut with a fine thread hardly moves along its axis while its rim is fast, but it still stops at the flange.
#[test]
fn large_nut_stops() {
    let mut sim = Sim::default();
    let flange = sim.add_body(vec![cylinder(70.0, -10.0, -5.1, 96)], PLASTIC, CENTER).unwrap();
    sim.set_fixed(flange, true);
    let nut = sim.add_body(vec![cylinder(60.0, -5.0, 5.0, 96)], PLASTIC, CENTER).unwrap();
    guide(&mut sim, flange, nut, vec![turning(CENTER, D3::Z, -40.0, 40.0, 0.25 / (2.0 * PI))]).unwrap();
    pull(&mut sim, nut, 2.0, |t| CENTER + DQuat::from_rotation_z(-6.0 * t) * D3::X * 60.0);
    let way = position(&sim, nut).z - CENTER.z;
    assert!((way + 0.1 + PLAY).abs() < 0.01, "{way}");
}

/// Nonsense is not accepted.
#[test]
fn invalid_paths_are_rejected() {
    let mut sim = Sim::default();
    let [a, b] =
        [0.0, 50.0].map(|x| sim.add_body(vec![block(V3::ZERO, V3::ONE)], PLASTIC, D3::X * x).unwrap());
    let row = |value: f64, way: f64| (value, D3::X * way, DQuat::IDENTITY);
    let half = Path(vec![row(0.0, 0.0), (1.0, D3::ZERO, DQuat::from_rotation_z(PI))]);
    for paths in [
        vec![],
        vec![Path(vec![row(0.0, 0.0)])],
        vec![Path(vec![row(1.0, 0.0), row(0.0, 1.0)])],
        vec![Path(vec![row(0.0, 0.0), row(1.0, 0.0)])],
        vec![Path(vec![row(1.0, 0.0), row(2.0, 1.0)])],
        vec![Path(vec![row(0.0, 1.0), row(1.0, 2.0)])],
        vec![Path(vec![row(0.0, 0.0), row(f64::NAN, 1.0)])],
        vec![half],
    ] {
        assert!(guide(&mut sim, a, b, paths.clone()).is_err(), "{paths:?}");
    }
}

/// The wheels turn at the right ratio wherever their axes are, and nothing drifts.
#[test]
fn wheels_turn_together() {
    for (kind, place, direction, ratio) in [
        (MateKind::Gear, D3::X * 60.0, D3::Y, -2.0),
        (MateKind::Gear, D3::X * 60.0, -D3::Y, 2.0),
        (MateKind::Gear, D3::X * 60.0, D3::Y, -0.05),
        // One of them is inside of the other.
        (MateKind::Gear, D3::X * 20.0, D3::Y, 3.0),
        (MateKind::Belt, D3::X * 100.0, D3::Y, 1.0),
        (MateKind::Belt, D3::X * 100.0, D3::Y, 1.5),
        (MateKind::Gear, D3::new(30.0, 30.0, 0.0), D3::X, 1.5),
        (MateKind::Gear, D3::new(30.0, 30.0, 0.0), D3::X, -1.5),
        // A worm.
        (MateKind::Gear, D3::Z * 40.0, D3::X, 0.05),
    ] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let a = wheel(&mut sim, base, 20.0, CENTER, D3::Y);
        let b = wheel(&mut sim, base, 15.0, CENTER + place, direction);
        mate(&mut sim, kind, (a, CENTER, D3::Y), (b, CENTER + place, direction), ratio).unwrap();
        spin(&mut sim, a, D3::Y * 20.0);
        let mut turns = [Counter::default(), Counter::default()];
        for _ in 0..240 {
            sim.step();
            let first = turns[0].follow(angle(&sim, a, D3::Y));
            let second = turns[1].follow(angle(&sim, b, direction));
            assert!((second - ratio * first).abs() < 0.0002, "{ratio}, {place}: {first}, {second}");
        }
        assert!(turns[0].0.abs() > 1.0, "{ratio}, {place}: {}", turns[0].0);
        assert!(sim.unsatisfied_mates().is_empty());
    }
}

/// Gears hold a load without creeping, and a rack moves along with its wheel.
#[test]
fn couplings_carry_load() {
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let large = wheel(&mut sim, base, 20.0, CENTER, D3::Y);
    let small = wheel(&mut sim, base, 10.0, CENTER + D3::X * 30.0, D3::Y);
    let level = CENTER - D3::Z * 20.0;
    let rack = vec![block(V3::new(7.0, 0.0, -2.5), V3::new(200.0, 5.0, 5.0))];
    let rack = sim.add_body(rack, Mass::Total(300.0), level).unwrap();
    guide(&mut sim, base, rack, vec![sliding(D3::X, -50.0, 50.0)]).unwrap();
    mate(&mut sim, MateKind::Gear, (large, CENTER, D3::Y), (small, CENTER + D3::X * 30.0, D3::Y), -2.0)
        .unwrap();
    mate(&mut sim, MateKind::Rack, (large, CENTER, D3::Y), (rack, level + D3::X * 3.0, D3::X), -20.0)
        .unwrap();
    let start = position(&sim, rack);
    let end = CENTER + D3::X * 30.0;
    pull(&mut sim, small, 1.0, |t| end + DQuat::from_rotation_y(2.0 * t) * D3::X * 10.0);
    let (first, second) = (angle(&sim, large, D3::Y), angle(&sim, small, D3::Y));
    let way = (position(&sim, rack) - start).x;
    assert!((second - 2.0).abs() < 0.1 && (second + 2.0 * first).abs() < 0.001, "{first}, {second}");
    assert!((way + 20.0 * first).abs() < 0.01, "{first}, {way}");
    // The hand pulls at the rack, and the small wheel is held.
    sim.set_fixed(small, true);
    assert!(sim.grab(rack, V3::ZERO));
    sim.move_grab(position(&sim, rack) + D3::X * 30.0);
    run(&mut sim, 0.5);
    let before = position(&sim, rack);
    run(&mut sim, 5.0);
    assert!(position(&sim, rack).distance(before) < 1.0e-4, "{}", position(&sim, rack) - before);
}

/// Something has to hold the axes, and wheels that have the same one do not roll on each other.
#[test]
fn wheels_need_different_axes() {
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let a = wheel(&mut sim, base, 20.0, CENTER, D3::Y);
    let b = wheel(&mut sim, base, 15.0, CENTER + D3::Y * 10.0, D3::Y);
    let axes = ((a, CENTER, D3::Y), (b, CENTER + D3::Y * 10.0, D3::Y));
    assert!(mate(&mut sim, MateKind::Gear, axes.0, axes.1, 2.0).is_err());
    assert!(mate(&mut sim, MateKind::Rack, axes.0, axes.1, 2.0).is_err());
    let moved = (b, CENTER + D3::X * 10.0, D3::Y);
    let (crossing, rack) = ((b, CENTER + D3::X * 10.0, D3::X), (b, CENTER + D3::X * 10.0, D3::Z));
    for (kind, other) in [
        (MateKind::Gear, moved),
        (MateKind::Gear, crossing),
        (MateKind::Belt, moved),
        (MateKind::Belt, crossing),
        (MateKind::Rack, rack),
    ] {
        for ratio in [0.0, f64::NAN, f64::INFINITY] {
            assert!(mate(&mut sim, kind, axes.0, other, ratio).is_err(), "{kind:?}, {ratio}");
        }
    }
}

/// A planet rolls on a wheel that is fixed while its axis is carried around.
#[test]
fn planet_rolls() {
    let mut sim = Sim::default();
    let sun = sim.add_body(vec![cylinder(20.0, -2.0, 2.0, 48)], PLASTIC, CENTER).unwrap();
    sim.set_fixed(sun, true);
    let carrier = sim
        .add_body(vec![block(V3::new(15.0, 0.0, 10.0), V3::new(40.0, 5.0, 5.0))], PLASTIC, CENTER)
        .unwrap();
    hinge(&mut sim, sun, carrier, CENTER, D3::Z);
    let center = CENTER + D3::X * 30.0;
    let planet = wheel(&mut sim, carrier, 10.0, center, D3::Z);
    mate(&mut sim, MateKind::Gear, (sun, CENTER, D3::Z), (planet, center, D3::Z), -2.0).unwrap();
    pull(&mut sim, carrier, 1.0, |t| CENTER + D3::Z * 12.5 + DQuat::from_rotation_z(t) * D3::X * 30.0);
    let (around, own) = (angle(&sim, carrier, D3::Z), angle(&sim, planet, D3::Z));
    assert!((around - 1.0).abs() < 0.05 && (own - 3.0 * around).abs() < 0.001, "{around}, {own}");
}

/// A wheel with straight teeth.
fn gear(teeth: u32, radius: f32, phase: f32) -> Part {
    shifted_gear(teeth, radius, phase, 0.0)
}

/// The same with teeth that are shifted outward by a part of the module.
fn shifted_gear(teeth: u32, radius: f32, phase: f32, shift: f32) -> Part {
    let (module, step) = (2.0 * radius / teeth as f32, std::f32::consts::TAU / teeth as f32);
    let mut part = Part { verts: vec![V3::Z * -2.0, V3::Z * 2.0], ..Part::default() };
    for z in [-2.0, 2.0] {
        for i in 0..teeth {
            let corners = [(-1.25, -0.36), (1.0, -0.11), (1.0, 0.11), (-1.25, 0.36)];
            part.verts.extend(corners.map(|(height, place)| {
                let (sin, cos) = (phase + step * (i as f32 + place)).sin_cos();
                V3::new(cos, sin, 0.0) * (radius + (height + shift) * module) + V3::Z * z
            }));
        }
    }
    let n = 4 * teeth;
    for i in 0..n {
        let j = (i + 1) % n;
        let [a, b, c, d] = [2 + i, 2 + j, 2 + n + i, 2 + n + j];
        part.tris.extend([[0, b, a], [1, c, d], [a, b, d], [a, d, c]]);
    }
    part
}

/// It does not matter whether the teeth fit, because the mate replaces them, and which points of the axes are given.
#[test]
fn teeth_do_not_interfere() {
    for (shift, far) in [(0.0, 0.0), (0.25, 0.0), (0.5, 0.0), (0.0, -200.0), (0.25, 2000.0)] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let center = CENTER + D3::X * 30.0;
        let phase = (0.5 + shift) * std::f32::consts::TAU / 10.0 + std::f32::consts::PI;
        let large = sim.add_body(vec![gear(20, 20.0, 0.0)], PLASTIC, CENTER).unwrap();
        let small = sim.add_body(vec![gear(10, 10.0, phase)], PLASTIC, center).unwrap();
        hinge_from_afar(&mut sim, [base, large], CENTER, D3::Z, far);
        hinge_from_afar(&mut sim, [base, small], center, D3::Z, -0.5 * far);
        let (first, second) = (CENTER + D3::Z * far, center - D3::Z * far);
        mate(&mut sim, MateKind::Gear, (large, first, D3::Z), (small, second, D3::Z), -2.0).unwrap();
        pull(&mut sim, large, 1.0, |t| CENTER - DQuat::from_rotation_z(1.5 * t) * D3::Y * 20.0);
        let (first, second) = (angle(&sim, large, D3::Z), angle(&sim, small, D3::Z));
        assert!(
            (first - 1.5).abs() < 0.1 && (second + 2.0 * first).abs() < 0.001,
            "{shift}, {far}: {first}, {second}"
        );
        assert!(sim.unsatisfied_mates().is_empty(), "{shift}, {far}");
    }
}

/// What is next to the teeth still stops the wheels and the rack, even if it pushes towards an axis.
#[test]
fn contacts_next_to_teeth_are_stops() {
    // A raised stop of the rack gets to the flange of its wheel.
    for flange in [20.0_f64, 14.0] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let pinion = vec![cylinder(10.0, -2.0, 2.0, 96), cylinder(flange as f32, 2.0, 6.0, 192)];
        let pinion = sim.add_body(pinion, PLASTIC, CENTER).unwrap();
        let bar = cuboid(V3::new(-60.0, -16.0, -2.0), V3::new(60.0, -10.1, 1.5));
        let stop = cuboid(V3::new(30.0, -16.0, -2.0), V3::new(34.0, -10.1, 5.0));
        let rack = sim.add_body(vec![bar, stop], PLASTIC, CENTER).unwrap();
        hinge(&mut sim, base, pinion, CENTER, D3::Z);
        guide(&mut sim, base, rack, vec![sliding(D3::X, -50.0, 50.0)]).unwrap();
        let level = CENTER - D3::Y * 10.0;
        mate(&mut sim, MateKind::Rack, (pinion, CENTER, D3::Z), (rack, level, D3::X), 10.0).unwrap();
        let start = position(&sim, rack);
        pull(&mut sim, rack, 1.0, |t| CENTER - D3::new(25.0 * t, 13.0, 0.0));
        let (way, expected) =
            (start.x - position(&sim, rack).x, 30.0 - ((flange - PLAY).powi(2) - 10.1_f64.powi(2)).sqrt());
        assert!((way - expected).abs() < 0.1, "{flange}: {way}, {expected}");
    }
    // A lug of a wheel gets to the flange of the other one.
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let center = CENTER + D3::X * 30.0;
    let lug = cuboid(V3::new(-2.0, -20.0, 2.0), V3::new(2.0, -12.0, 6.0));
    let large = sim.add_body(vec![cylinder(19.9, -2.0, 2.0, 96), lug], PLASTIC, CENTER).unwrap();
    let small = vec![cylinder(9.9, -2.0, 2.0, 96), cylinder(18.0, 3.0, 6.0, 192)];
    let small = sim.add_body(small, PLASTIC, center).unwrap();
    hinge(&mut sim, base, large, CENTER, D3::Z);
    hinge(&mut sim, base, small, center, D3::Z);
    mate(&mut sim, MateKind::Gear, (large, CENTER, D3::Z), (small, center, D3::Z), -2.0).unwrap();
    pull(&mut sim, large, 1.0, |t| CENTER - DQuat::from_rotation_z(1.5 * t) * D3::Y * 16.0);
    // The corner of the lug is ahead of its middle.
    let corner = 20.0_f64.hypot(2.0);
    let apart = ((corner.powi(2) + 900.0 - (18.0 - PLAY).powi(2)) / (60.0 * corner)).acos();
    let (turned, expected) = (angle(&sim, large, D3::Z), FRAC_PI_2 - apart - 0.1_f64.atan());
    assert!((turned - expected).abs() < 0.01, "{turned}, {expected}");
    // Two equal bevel wheels are on bodies with levers, which meet far from the teeth, after the same way as without the mate.
    let turned = [false, true].map(|is_geared| {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let start = PI / 3.0;
        let mut bar = block(V3::new(37.0, -30.0, 0.0), V3::new(66.0, 3.0, 3.0));
        bar.verts.iter_mut().for_each(|v| *v = glam::Quat::from_rotation_x(start as f32) * *v);
        let first = vec![radial(cylinder(10.0, -12.0, -10.0, 48)), bar];
        let first = sim.add_body(first, PLASTIC, CENTER).unwrap();
        let second =
            vec![cylinder(10.0, -12.0, -10.0, 48), block(V3::new(0.0, -35.0, 0.0), V3::new(3.0, 70.0, 3.0))];
        let second = sim.add_body(second, PLASTIC, CENTER).unwrap();
        hinge(&mut sim, base, first, CENTER, D3::X);
        hinge(&mut sim, base, second, CENTER, D3::Z);
        if is_geared {
            mate(&mut sim, MateKind::Gear, (first, CENTER, D3::X), (second, CENTER, D3::Z), -1.0).unwrap();
        } else {
            // Where the gear brings it.
            let (place, turn) = (position(&sim, second) - CENTER, DQuat::from_rotation_z(start));
            sim.set_pose(second, CENTER + turn * place, turn);
        }
        let at = |t: f64| DQuat::from_rotation_x(start - 2.0 * start * t) * D3::Y * -30.0;
        pull(&mut sim, first, 1.5, |t| CENTER + D3::X * 68.0 + at(t));
        -angle(&sim, first, D3::X)
    });
    assert!(turned[0] < 1.0 && (turned[0] - turned[1]).abs() < 0.01, "{turned:?}");
    // A cam on the shaft of a worm comes up next to the wheel and gets to a pin on the side of it, which stops it in the same way if
    // they are not geared.
    for reach in [14.0_f32, 20.0, 30.0] {
        let turned = [false, true].map(|is_geared| {
            let mut sim = Sim::default();
            let base = frame(&mut sim);
            let center = CENTER + D3::Z * 90.0;
            let cam = cuboid(V3::new(-2.0, -3.0, -reach), V3::new(2.0, 3.0, 0.0));
            let worm = vec![radial(cylinder(9.5, -40.0, 40.0, 48)), cam];
            let worm = sim.add_body(worm, PLASTIC, CENTER).unwrap();
            let mut wheel = laid(vec![cylinder(80.0, -5.0, 5.0, 192)]);
            wheel.push(cuboid(V3::new(-4.0, 5.0, -80.0), V3::new(4.0, 13.0, -70.0)));
            let wheel = sim.add_body(wheel, PLASTIC, center).unwrap();
            hinge(&mut sim, base, worm, CENTER, D3::X);
            hinge(&mut sim, base, wheel, center, D3::Y);
            if is_geared {
                let axes = ((worm, CENTER, D3::X), (wheel, center, D3::Y));
                mate(&mut sim, MateKind::Gear, axes.0, axes.1, 1.0 / 80.0).unwrap();
            }
            let at = |turn: f64| CENTER + D3::X * 40.0 + DQuat::from_rotation_x(turn) * D3::Y * 8.0;
            pull(&mut sim, worm, 1.0, |t| at(3.0 * t));
            angle(&sim, worm, D3::X)
        });
        assert!((1.5..2.5).contains(&turned[0]), "{reach}: {turned:?}");
        assert!((turned[0] - turned[1]).abs() < 0.02, "{reach}: {turned:?}");
    }
}

/// The teeth of a small pinion are the highest ones relative to its size, and they are often shifted outward, because they would be
/// undercut otherwise. Their tips belong to the teeth too.
#[test]
fn tips_of_small_pinion_do_not_interfere() {
    for (teeth, outward) in [(8_u32, 0.0), (8, 0.5), (10, 0.4), (12, 0.0)] {
        for shift in [0.0, 0.25, 0.5, 0.9] {
            let mut sim = Sim::default();
            let base = frame(&mut sim);
            let center = CENTER + D3::X * (16 + teeth) as f64;
            let phase = (0.5 + shift) * std::f32::consts::TAU / teeth as f32 + std::f32::consts::PI;
            let large = sim.add_body(vec![shifted_gear(16, 16.0, 0.0, -outward)], PLASTIC, CENTER).unwrap();
            let small = sim
                .add_body(vec![shifted_gear(teeth, teeth as f32, phase, outward)], PLASTIC, center)
                .unwrap();
            hinge(&mut sim, base, large, CENTER, D3::Z);
            hinge(&mut sim, base, small, center, D3::Z);
            let ratio = -16.0 / teeth as f64;
            mate(&mut sim, MateKind::Gear, (large, CENTER, D3::Z), (small, center, D3::Z), ratio).unwrap();
            // They turn freely, so nothing helps them past an obstacle.
            spin(&mut sim, large, D3::Z * 5.0);
            spin(&mut sim, small, D3::Z * 5.0 * ratio);
            run(&mut sim, 0.5);
            let turned = angle(&sim, large, D3::Z);
            assert!(turned > 1.0, "{teeth}, {outward}, {shift}: {turned}");
        }
    }
}

/// A wheel with teeth on the inside and the module of two.
fn ring(teeth: u32) -> Part {
    let (n, step, radius) = (4 * teeth, std::f32::consts::TAU / teeth as f32, teeth as f32);
    let mut part = Part::default();
    for i in 0..n {
        let (height, place) = [(2.5, -0.36), (-2.0, -0.11), (-2.0, 0.11), (2.5, 0.36)][i as usize % 4];
        let (sin, cos) = (step * ((i / 4) as f32 + place)).sin_cos();
        for (r, z) in [(height, -2.0), (height, 2.0), (6.0, -2.0), (6.0, 2.0)] {
            part.verts.push(V3::new((radius + r) * cos, (radius + r) * sin, z));
        }
        let [a, b, c, d] = [0, 1, 2, 3].map(|k| 4 * i + k);
        let [e, f, g, h] = [0, 1, 2, 3].map(|k| 4 * ((i + 1) % n) + k);
        part.tris.extend([[a, f, e], [a, b, f], [c, g, h], [c, h, d]]);
        part.tris.extend([[b, d, h], [b, h, f], [a, g, c], [a, e, g]]);
    }
    part
}

/// Same for a wheel that turns inside of another one. The module is two.
#[test]
fn inner_teeth_do_not_interfere() {
    for (outer, inner) in [(60, 40), (30, 10), (60, 18)] {
        for shift in [0.0, 0.25, 0.5] {
            let mut sim = Sim::default();
            let base = frame(&mut sim);
            let (center, ratio) = (CENTER + D3::X * (outer - inner) as f64, outer as f64 / inner as f64);
            let phase = (0.5 + shift) * std::f32::consts::TAU / inner as f32;
            let large = sim.add_body(vec![ring(outer)], PLASTIC, CENTER).unwrap();
            let small = sim.add_body(vec![gear(inner, inner as f32, phase)], PLASTIC, center).unwrap();
            hinge(&mut sim, base, large, CENTER, D3::Z);
            hinge(&mut sim, base, small, center, D3::Z);
            mate(&mut sim, MateKind::Gear, (large, CENTER, D3::Z), (small, center, D3::Z), ratio).unwrap();
            let rim = D3::Y * (outer as f64 + 5.0);
            pull(&mut sim, large, 1.0, |t| CENTER - DQuat::from_rotation_z(0.6 * t) * rim);
            let (first, second) = (angle(&sim, large, D3::Z), angle(&sim, small, D3::Z));
            assert!((first - 0.6).abs() < 0.05, "{outer}, {inner}, {shift}: {first}");
            assert!((second - ratio * first).abs() < 0.001, "{outer}, {inner}, {shift}: {first}, {second}");
        }
    }
}

/// A gearbox with three planets between the sun and the ring, whose teeth may not fit.
#[test]
fn planetary_gearbox_turns() {
    for shift in [0.0, 0.25, 0.5] {
        let mut sim = Sim::default();
        let outer = sim.add_body(vec![ring(60)], PLASTIC, CENTER).unwrap();
        sim.set_fixed(outer, true);
        let sun = sim.add_body(vec![gear(24, 24.0, 0.0)], PLASTIC, CENTER).unwrap();
        let carrier = sim.add_body(vec![cylinder(50.0, 5.0, 8.0, 48)], PLASTIC, CENTER).unwrap();
        hinge(&mut sim, outer, sun, CENTER, D3::Z);
        hinge(&mut sim, outer, carrier, CENTER, D3::Z);
        for turn in [0.0, 1.0, 2.0].map(|k| k * 2.0 * PI / 3.0) {
            let center = CENTER + DQuat::from_rotation_z(turn) * D3::X * 42.0;
            let phase = turn as f32 + (9.5 + shift) * std::f32::consts::TAU / 18.0;
            let planet = sim.add_body(vec![gear(18, 18.0, phase)], PLASTIC, center).unwrap();
            hinge(&mut sim, carrier, planet, center, D3::Z);
            for (wheel, ratio) in [(sun, -24.0 / 18.0), (outer, 60.0 / 18.0)] {
                mate(&mut sim, MateKind::Gear, (wheel, CENTER, D3::Z), (planet, center, D3::Z), ratio)
                    .unwrap();
            }
        }
        pull(&mut sim, sun, 1.5, |t| CENTER + DQuat::from_rotation_z(2.0 * t) * D3::X * 20.0);
        let (first, last) = (angle(&sim, sun, D3::Z), angle(&sim, carrier, D3::Z));
        assert!((first - 2.0).abs() < 0.1, "{shift}: {first}");
        assert!((last - first * 24.0 / 84.0).abs() < 0.001, "{shift}: {first}, {last}");
        assert!(sim.unsatisfied_mates().is_empty(), "{shift}");
    }
}

/// Same for a worm, which is much smaller than its wheel, so its thread is as high as the teeth of the latter.
#[test]
fn thread_of_worm_does_not_interfere() {
    // The shortest way between the axes gets to the middle of a tooth or exactly to an edge.
    for (shift, place) in [(0.0, 0.0), (0.25, 0.0), (0.5, 0.0), (0.75, 0.0), (0.0, 0.11), (0.25, -0.11)] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let center = CENTER + D3::Z * 90.0;
        // One thread with the module of two along X.
        let thread = swept(288, (-25.0, 25.0), |turn, k| {
            let (radius, width) = [(7.5, -2.26), (12.0, -0.69), (12.0, 0.69), (7.5, 2.26)][k];
            let along = D3::X * (turn + PI * (2.0 * shift - 1.0) + width);
            along + DQuat::from_rotation_x(turn) * D3::Z * radius
        });
        let worm = vec![thread, radial(cylinder(8.0, -40.0, 40.0, 48))];
        let worm = sim.add_body(worm, PLASTIC, CENTER).unwrap();
        // Straight teeth, which are only good enough for a drawing.
        let mut wheel = gear(80, 80.0, std::f32::consts::FRAC_PI_2 + place * std::f32::consts::TAU / 80.0);
        wheel.verts.iter_mut().for_each(|v| v.z *= 2.5);
        let wheel = sim.add_body(laid(vec![wheel]), PLASTIC, center).unwrap();
        hinge(&mut sim, base, worm, CENTER, D3::X);
        hinge(&mut sim, base, wheel, center, D3::Y);
        mate(&mut sim, MateKind::Gear, (worm, CENTER, D3::X), (wheel, center, D3::Y), 1.0 / 80.0).unwrap();
        let at = |turn: f64| CENTER + D3::X * 40.0 + DQuat::from_rotation_x(turn) * D3::Y * 8.0;
        pull(&mut sim, worm, 2.0, |t| at(6.0 * t));
        let (first, second) = (angle(&sim, worm, D3::X) + 2.0 * PI, angle(&sim, wheel, D3::Y));
        assert!((first - 6.0).abs() < 0.1, "{shift}, {place}: {first}");
        assert!((second - first / 80.0).abs() < 0.0001, "{shift}, {place}: {first}, {second}");
    }
}

/// The mate of two gears does not replace what holds their axes: whatever a wheel can do besides turning is still stopped by
/// the other one, no matter through how many bodies they are connected.
#[test]
fn geared_wheels_stop_each_other() {
    let side = CENTER + D3::X * 30.0;
    // A wheel slides down its shaft until it gets to the flange of the other one.
    for through_frame in [false, true] {
        let mut sim = Sim::default();
        let base = frame(&mut sim);
        let large = vec![cylinder(20.0, -5.0, 5.0, 48), cylinder(50.0, -10.0, -5.0, 48)];
        let large = sim.add_body(large, PLASTIC, CENTER).unwrap();
        hinge(&mut sim, base, large, CENTER, D3::Z);
        let small = sim.add_body(vec![cylinder(9.5, -2.0, 2.0, 48)], PLASTIC, side).unwrap();
        sim.set_fixed(large, !through_frame);
        let shaft = if through_frame { base } else { large };
        mate(&mut sim, MateKind::Coaxial, (shaft, side, D3::Z), (small, side, D3::Z), 0.0).unwrap();
        mate(&mut sim, MateKind::Gear, (large, CENTER, D3::Z), (small, side, D3::Z), -2.0).unwrap();
        run(&mut sim, 1.0);
        let height = position(&sim, small).z - CENTER.z;
        assert!((height + 3.0 + PLAY).abs() < 0.01, "{through_frame}: {height}");
    }
    // An arm that swings about another axis lets its wheel down onto the other one.
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let large = wheel(&mut sim, base, 20.0, CENTER, D3::Y);
    let (pivot, center) = (CENTER + D3::new(-40.0, 0.0, 31.0), CENTER + D3::Z * 31.0);
    let arm = vec![block(V3::new(20.0, 10.0, 0.0), V3::new(40.0, 4.0, 4.0))];
    let arm = sim.add_body(arm, PLASTIC, pivot).unwrap();
    hinge(&mut sim, base, arm, pivot, D3::Y);
    let small = wheel(&mut sim, arm, 10.0, center, D3::Y);
    mate(&mut sim, MateKind::Gear, (large, CENTER, D3::Y), (small, center, D3::Y), -2.0).unwrap();
    run(&mut sim, 2.0);
    let distance = position(&sim, small).distance(CENTER);
    assert!((distance - 30.0 + PLAY).abs() < 0.05, "{distance}");
}

/// The fingers of a gripper turn together and stop at each other, which the teeth have nothing to do with.
#[test]
fn geared_fingers_meet() {
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let finger = |side: f32| {
        vec![cylinder(10.0, -2.0, 2.0, 48), block(V3::new(side * 5.0, 30.0, 0.0), V3::new(4.0, 50.0, 4.0))]
    };
    let [left, right] = [-1.0, 1.0].map(|side| {
        let center = CENTER + D3::X * 10.0 * side;
        let id = sim.add_body(finger(side as f32), PLASTIC, center).unwrap();
        hinge(&mut sim, base, id, center, D3::Z);
        (id, center, D3::Z)
    });
    mate(&mut sim, MateKind::Gear, left, right, -1.0).unwrap();
    let at = |angle: f64| left.1 + DQuat::from_rotation_z(-angle) * D3::new(-5.0, 55.0, 0.0);
    pull(&mut sim, left.0, 0.5, |t| at(0.1 * t));
    let half = [left, right].map(|f| angle(&sim, f.0, D3::Z));
    assert!((half[0] + 0.1).abs() < 0.01 && (half[0] + half[1]).abs() < 0.001, "{half:?}");
    pull(&mut sim, left.0, 0.5, |t| at(0.1 + 0.5 * t));
    let closed = [left, right].map(|f| angle(&sim, f.0, D3::Z));
    // The inner corners of the tips have to come from 3 mm outside of the axes to 10 mm inside of them.
    let expected = (10.0 / 3.0_f64.hypot(55.0)).asin() + (3.0_f64 / 55.0).atan();
    assert!((closed[1] - expected).abs() < 0.005, "{closed:?}, {expected}");
    assert!((closed[0] + closed[1]).abs() < 0.01, "{closed:?}");
}

/// Copies everything in the same way as the saved scenes do. `build` makes the same bodies.
fn copy(sim: &Sim, build: impl Fn() -> Sim) -> Sim {
    let mut copy = build();
    for id in sim.bodies() {
        copy.set_state(id, sim.state(id).unwrap());
    }
    for id in sim.mates() {
        let state = serde_json::to_string(sim.mate(id).unwrap()).unwrap();
        copy.restore_mate(serde_json::from_str(&state).unwrap()).unwrap();
    }
    for (key, history) in sim.contact_history() {
        copy.restore_contacts(key, history.into_iter());
    }
    copy
}

fn arm_shape() -> Vec<Part> {
    laid(vec![cylinder(3.1, -5.0, 15.0, 48), block(V3::new(15.0, 0.0, 15.0), V3::new(36.0, 4.0, 4.0))])
}

fn wheel_shape() -> Vec<Part> {
    laid(vec![cylinder(10.0, -2.0, 2.0, 48), block(V3::new(5.0, 0.0, 3.0), V3::splat(2.0))])
}

/// An arm and a wheel on the same base, which are geared to each other. The hinge of the arm is tight, and the other one is a
/// path.
fn geared_arm() -> (Sim, [BodyId; 3]) {
    let (mut sim, base, arm) = tight_hinge();
    let (point, center) = (D3::Z * 100.0, D3::new(-30.0, 0.0, 100.0));
    let wheel = sim.add_body(wheel_shape(), PLASTIC, center).unwrap();
    hinge(&mut sim, base, arm, point, D3::Y);
    guide(&mut sim, base, wheel, vec![turning(center, D3::Y, -50.0, 50.0, 0.0)]).unwrap();
    mate(&mut sim, MateKind::Gear, (arm, point, D3::Y), (wheel, center, D3::Y), -3.0).unwrap();
    (sim, [base, arm, wheel])
}

/// The motion continues as if nothing has happened.
#[test]
fn mates_are_restored_in_motion() {
    let build = || {
        let (mut sim, _) = geared_arm();
        sim.mates().collect::<Vec<_>>().into_iter().for_each(|id| sim.remove_mate(id));
        sim
    };
    let (mut sim, [_, arm, wheel]) = geared_arm();
    run(&mut sim, 0.1);
    let mut copy = copy(&sim, build);
    assert!(angle(&sim, arm, D3::Y) > 0.1 && copy.unsatisfied_mates().is_empty());
    for _ in 0..240 {
        sim.step();
        copy.step();
        for id in [arm, wheel] {
            let off = position(&sim, id).distance(position(&copy, id));
            let turn = (angle(&sim, id, D3::Y) - angle(&copy, id, D3::Y)).abs();
            assert!(off < 0.01 && turn < 0.001, "{off}, {turn}");
        }
    }
    let angles = [arm, wheel].map(|id| angle(&copy, id, D3::Y));
    assert!((angles[0] - 1.2655 - PLAY / 13.0).abs() < 0.002, "{angles:?}");
    // The bodies are in each other by their play at the stop, which is not taken for an overlap that has always been there.
    let mut resting = crate::copy(&copy, build);
    run(&mut resting, 1.0);
    let after = [arm, wheel].map(|id| angle(&resting, id, D3::Y));
    assert!(
        (after[0] - angles[0]).abs() < 0.001 && (after[1] - angles[1]).abs() < 0.001,
        "{angles:?}, {after:?}"
    );
}

/// Everything that belongs to a mate goes along with its parts when the bodies are glued together and divided again.
#[test]
fn mates_stay_with_their_parts() {
    let (mut sim, [_, arm, wheel]) = geared_arm();
    run(&mut sim, 0.1);
    let start = [arm, wheel].map(|id| angle(&sim, id, D3::Y));
    // The parts of a body in the frame of the first one of those that it is glued to.
    let parts_of = |sim: &Sim, first: BodyId, id: BodyId, parts: Vec<Part>| -> Vec<Part> {
        let (origin, (shift, turn)) = (sim.body(id).unwrap().origin, sim.relation(first, id).unwrap());
        let place = |v: V3| (turn * (v + origin).as_dvec3() + shift).as_vec3();
        let placed = |p: Part| Part { verts: p.verts.iter().map(|v| place(*v)).collect(), ..p };
        parts.into_iter().map(placed).collect()
    };
    let group = |sources: &[BodyId], parts: Vec<Part>| {
        let densities = vec![1000.0; parts.len()];
        Group { sources: sources.to_vec(), parts, densities, fixed: false }
    };
    // The order of the parts changes too.
    let mut arm_parts = parts_of(&sim, arm, arm, arm_shape());
    arm_parts.reverse();
    let wheel_parts = parts_of(&sim, arm, wheel, wheel_shape());
    let all = group(&[arm, wheel], [wheel_parts.clone(), arm_parts.clone()].concat());
    let ends = [(0, 1, 0), (1, 1, 0), (2, 1, 0), (3, 0, 0), (3, 1, 0)];
    let whole = sim.regroup(vec![all], &ends).unwrap()[0];
    assert_eq!(sim.mate(3).unwrap().bodies, [whole; 2]);
    // The frame of the body that they have been glued to is that of the first one, but its middle is elsewhere.
    let shift = sim.body(whole).unwrap().origin;
    let shifted = |parts: Vec<Part>| parts.into_iter().map(|p| translated(p, shift)).collect();
    let groups = vec![group(&[whole], shifted(wheel_parts)), group(&[whole], shifted(arm_parts))];
    let ends = [(0, 1, 1), (1, 1, 1), (2, 1, 0), (3, 0, 1), (3, 1, 0)];
    let ids = sim.regroup(groups, &ends).unwrap();
    let (wheel, arm) = (ids[0], ids[1]);
    // Both of them have got the frame of the arm.
    assert!([arm, wheel].iter().all(|&id| (angle(&sim, id, D3::Y) - start[0]).abs() < 1.0e-6));
    assert!(sim.unsatisfied_mates().is_empty());
    run(&mut sim, 3.0);
    // The arm turns in spite of the overlap, its stop works, and the wheel turns along with it.
    let (arm, wheel) = (angle(&sim, arm, D3::Y), angle(&sim, wheel, D3::Y) + start[1] - start[0]);
    let off = (wheel + 3.0 * arm + PI).rem_euclid(2.0 * PI) - PI;
    assert!((arm - 1.2655 - PLAY / 13.0).abs() < 0.002 && off.abs() < 0.001, "{arm}, {wheel}");
}

/// The mates of the user respect the others, and whatever contradicts them is reported.
#[test]
fn other_mates_respect_them() {
    let mut sim = Sim::default();
    let base = frame(&mut sim);
    let cart = sim.add_body(vec![block(V3::ZERO, V3::splat(10.0))], PLASTIC, CENTER).unwrap();
    let path = guide(&mut sim, base, cart, vec![sliding(D3::X, -20.0, 20.0)]).unwrap();
    let wall = sim.add_body(vec![block(V3::ZERO, V3::splat(10.0))], PLASTIC, CENTER + D3::X * 100.0).unwrap();
    sim.set_fixed(wall, true);
    let face = |sim: &Sim, id: BodyId, side: D3| Feature {
        facing: true,
        ..axis(sim, id, position(sim, id) + side * 5.0, side)
    };
    // Within the reach of the path.
    let mate = sim.add_mate(MateKind::Coplanar, face(&sim, wall, -D3::X), face(&sim, cart, D3::X)).unwrap();
    sim.set_mate_distance(mate, 80.0);
    run(&mut sim, 0.5);
    assert!((position(&sim, cart) - CENTER - D3::X * 10.0).length() < 0.01, "{}", position(&sim, cart));
    assert!(sim.unsatisfied_mates().is_empty());
    sim.set_mate_distance(mate, 50.0);
    run(&mut sim, 6.0);
    assert!((position(&sim, cart) - CENTER - D3::X * 20.0).length() < 0.05, "{}", position(&sim, cart));
    assert_eq!(sim.unsatisfied_mates(), [mate]);
    sim.set_pose(cart, CENTER + D3::Y * 3.0, DQuat::IDENTITY);
    assert!(sim.unsatisfied_mates().contains(&path));
}
