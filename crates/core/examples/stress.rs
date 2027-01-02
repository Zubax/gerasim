//! Random scenes that look for the rare failures of contact detection: parts that get stuck inside of each other, and
//! the ones that are thrown away. To be run after every change of the contacts. Usage: stress [scenes of every kind]

use gerasim_core::contact::{Pose, intersect};
use gerasim_core::geom::{CollisionMesh, D3, Part, V3};
use gerasim_core::shapes::*;
use gerasim_core::sim::*;
use glam::DQuat;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

const PLASTIC: Mass = Mass::Density(1000.0);
/// Deepest overlap at the end of a scene that is not a failure, mm.
const DEPTH: f32 = 0.1;
/// The same while the hand pushes parts that are mated in place, which may graze each other by a third of this.
const PUSHED_DEPTH: f32 = 0.3;
/// Energy that a falling part may gain, mm^2/s^2. It has about ten million when it falls from a meter.
const ENERGY: f64 = 1000.0;

pub struct Random(u64);

impl Random {
    fn between(&mut self, a: f64, b: f64) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        a + (b - a) * ((self.0 >> 33) as f64 / (1_u64 << 31) as f64)
    }

    fn size(&mut self, a: f64, b: f64) -> f32 {
        self.between(a, b) as f32
    }

    fn index(&mut self, count: usize) -> usize {
        self.between(0.0, count as f64) as usize
    }

    /// Parts are often parallel to each other.
    fn rotation(&mut self) -> DQuat {
        let angles = D3::from([0; 3].map(|_| self.between(0.0, 4.0)));
        let angles = if self.index(2) == 0 { angles.floor() } else { angles } * FRAC_PI_2;
        DQuat::from_rotation_x(angles.x) * DQuat::from_rotation_y(angles.y) * DQuat::from_rotation_z(angles.z)
    }
}

/// Whether an edge of the first mesh, whose points are transformed as given, is deep in the second one.
fn is_deep(a: &CollisionMesh, b: &CollisionMesh, place: impl Fn(V3) -> V3, depth: f32) -> bool {
    let points = a.edges.iter().flat_map(|e| (1..8).map(|i| e.a.lerp(e.b, i as f32 / 8.0)));
    let (center, half) = b.bounds();
    // The ray that tells this may slip through between two triangles.
    let contains = |p| b.contains(p) && b.contains(p + V3::new(1.3, -0.7, 0.9) * 1.0e-4);
    points.map(place).any(|p| (p - center).abs().cmplt(half).all() && contains(p) && !b.is_near(p, depth))
}

/// Whether an edge of any of the bodies is inside of another one.
fn is_overlapping(sim: &Sim) -> bool {
    let bodies: Vec<_> = sim.bodies().filter_map(|id| sim.body(id)).collect();
    let deep = |a: &Body, b: &Body| {
        let place = |p| (b.rotation.conjugate() * (a.point(p) - b.position)).as_vec3();
        is_deep(&a.mesh, &b.mesh, place, DEPTH)
    };
    (0..bodies.len()).any(|i| (0..bodies.len()).any(|j| i != j && deep(bodies[i], bodies[j])))
}

fn run(sim: &mut Sim, seconds: f64) {
    for _ in 0..(seconds * RATE) as usize {
        if sim.is_idle() {
            break;
        }
        sim.step();
    }
}

/// Adds a part above everything that is there, turned in a random way.
fn drop(sim: &mut Sim, random: &mut Random, part: Vec<Part>, at: [f64; 2]) -> Option<BodyId> {
    let radius = |body: &Body| {
        let (center, half) = body.mesh.bounds();
        (center.length() + half.length()) as f64
    };
    let tops = sim.bodies().filter_map(|id| sim.body(id)).map(|b| b.position.z + radius(b));
    let top = tops.fold(0.0, f64::max);
    let id = sim.drop_body(part, PLASTIC, at, 0.0)?;
    let height = top + radius(sim.body(id)?);
    sim.set_pose(id, D3::new(at[0], at[1], height), random.rotation());
    Some(id)
}

fn some_part(random: &mut Random, scale: f64) -> Vec<Part> {
    let mut size = |a: f64, b: f64| random.size(a * scale, b * scale);
    let [a, b, c, wall] = [size(8.0, 25.0), size(8.0, 25.0), size(5.0, 25.0), size(1.0, 3.0)];
    match random.index(7) {
        0 => vec![cuboid(V3::ZERO, V3::new(a, b, c))],
        1 => vec![cylinder(a / 3.0, 0.0, b, 48)],
        2 => vec![plate_with_hole(a / 1.5, a / 4.0, 0.0, wall, 48)],
        3 => vec![extrude(&[[0.0, 0.0], [a, 0.0], [a, wall], [wall, wall], [wall, b], [0.0, b]], c)],
        4 => vec![extrude(&[[0.0, 0.0], [a, 0.0], [0.6 * a, 0.6 * b], [0.0, b]], c)],
        // Several solids.
        5 => enclosure(V3::new(a, b, c / 2.0), wall, 0.0),
        _ => vec![
            cuboid(V3::ZERO, V3::new(a, b, wall)),
            cuboid(V3::new(0.0, 0.0, wall), V3::new(wall, b, c)),
            cuboid(V3::new(a - wall, 0.0, wall), V3::new(a, b, c)),
        ],
    }
}

/// Various parts fall on top of each other, then the user moves them around.
fn pile(random: &mut Random) -> bool {
    let mut sim = Sim::default();
    let scale = [0.2, 1.0][random.index(2)];
    let ids: Vec<_> = (0..2 + random.index(3))
        .filter_map(|_| {
            let part = some_part(random, scale);
            let at = [0; 2].map(|_| random.between(-10.0, 10.0) * scale);
            let id = drop(&mut sim, random, part, at)?;
            run(&mut sim, 0.3);
            Some(id)
        })
        .collect();
    run(&mut sim, 5.0);
    for _ in 0..3 {
        let id = ids[random.index(ids.len())];
        let start = sim.body(id).unwrap().position;
        sim.grab(id, V3::ZERO);
        sim.grip(random.index(2) == 0);
        for i in 0..240 {
            if i % 40 == 0 {
                let shift = D3::from([20.0, 20.0, 8.0].map(|r| random.between(-r, r)));
                sim.move_grab((start + shift * scale).max(D3::new(f64::MIN, f64::MIN, 0.0)));
            }
            sim.step();
        }
        sim.release();
        run(&mut sim, 2.0);
    }
    !is_overlapping(&sim)
}

/// Small parts fall onto the corners between the solids that a board consists of.
fn board(random: &mut Random) -> bool {
    let mut parts = vec![cuboid(V3::new(-15.0, -10.0, 0.0), V3::new(15.0, 10.0, 1.6))];
    for _ in 0..5 {
        let lo = V3::new(random.size(-15.0, 8.0), random.size(-10.0, 5.0), 1.6);
        // Some of them are flush with the edge of the board.
        let lo = if random.index(2) == 0 { V3::new(-15.0, lo.y, lo.z) } else { lo };
        parts.push(cuboid(
            lo,
            lo + V3::new(random.size(2.0, 7.0), random.size(2.0, 5.0), random.size(1.0, 6.0)),
        ));
    }
    let mut sim = Sim::default();
    sim.drop_body(parts, PLASTIC, [0.0; 2], 2.0);
    for _ in 0..4 {
        let part = some_part(random, 0.2);
        let at = [random.between(-15.0, 15.0), random.between(-10.0, 10.0)];
        drop(&mut sim, random, part, at);
    }
    run(&mut sim, 6.0);
    !is_overlapping(&sim)
}

/// A cube falls into a groove with its edge down, possibly past the end of the groove, or is pushed there.
fn groove(random: &mut Random) -> bool {
    let mut sim = Sim::default();
    let top = 4.0 + 8.0 / [30.0_f32, 45.0, 60.0][random.index(3)].to_radians().tan();
    let profile = [[20.0, 0.0], [20.0, top], [8.0, top], [0.0, 4.0], [-8.0, top], [-20.0, top], [-20.0, 0.0]];
    let base = sim.drop_body(vec![extrude(&profile, 20.0)], PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(base, true);
    let cube = sim.drop_body(vec![cuboid(V3::splat(-6.0), V3::splat(6.0))], PLASTIC, [0.0; 2], 5.0).unwrap();
    let start = D3::new(random.between(-6.0, 6.0), random.between(-14.0, 14.0), top as f64 + 20.0);
    let turn = DQuat::from_rotation_y([FRAC_PI_4, random.between(-0.8, 0.8)][random.index(2)]);
    sim.set_pose(cube, start, turn);
    if random.index(2) == 0 {
        sim.grab(cube, V3::Z * 6.0);
        sim.grip(random.index(2) == 0);
        for i in 0..480 {
            let wobble = D3::new((i as f64 * 0.05).sin(), (i as f64 * 0.031).sin(), 0.0) * 2.0;
            sim.move_grab(
                D3::new(0.0, start.y, start.z - 0.08 * i as f64).max(D3::NEG_INFINITY.with_z(5.0)) + wobble,
            );
            sim.step();
        }
        sim.release();
    }
    run(&mut sim, 3.0);
    !is_overlapping(&sim)
}

/// Thin pins hit each other at full speed.
fn pins(random: &mut Random) -> bool {
    let size = [0.3, 0.5, 1.0][random.index(3)];
    let pin =
        |length: f32| vec![cuboid(-V3::new(size, length, size) / 2.0, V3::new(size, length, size) / 2.0)];
    let mut sim = Sim::default();
    let lower = sim.drop_body(pin(30.0), PLASTIC, [0.0; 2], 5.0).unwrap();
    sim.set_fixed(lower, true);
    let at = sim.body(lower).unwrap().position;
    sim.set_pose(lower, at, DQuat::from_rotation_y(random.between(0.0, FRAC_PI_2)));
    let upper = sim.drop_body(pin([30.0, 20.0, 5.0][random.index(3)]), PLASTIC, [0.0; 2], 0.0).unwrap();
    let across = DQuat::from_rotation_z([0.0, random.between(0.0, 3.0)][random.index(2)]);
    let start = at + D3::new(random.between(-1.0, 1.0) * size as f64, 0.0, random.between(3.0, 15.0));
    sim.set_pose(upper, start, across * DQuat::from_rotation_y(random.between(0.0, FRAC_PI_2)));
    (0..100).all(|_| {
        sim.step();
        let body = sim.body(upper).unwrap();
        body.velocity.length_squared() / 2.0 + 9806.65 * (body.position.z - start.z) < ENERGY
    })
}

/// An arm is mated to a body where it is, in any way, and the hand leads it against the obstacles that are a part of this body. It
/// may only overlap the block at the joint, as it does in many files.
fn mates(random: &mut Random) -> bool {
    let placed = |random: &mut Random, scale: f64, at: D3| -> Vec<Part> {
        let (mut parts, turn) = (some_part(random, scale), random.rotation());
        parts.iter_mut().flat_map(|p| &mut p.verts).for_each(|v| *v = (turn * v.as_dvec3() + at).as_vec3());
        parts
    };
    let reach = random.between(25.0, 60.0);
    let mut arm = placed(random, 1.0, D3::X * reach);
    arm.push(cuboid(V3::new(0.0, -2.0, -2.0), V3::new(reach as f32, 2.0, 2.0)));
    let mut base = vec![];
    for _ in 0..1 + random.index(3) {
        let [x, y, z] = [(-60.0, 90.0), (-60.0, 60.0), (-40.0, 40.0)].map(|(a, b)| random.between(a, b));
        base.extend(placed(random, 1.6, D3::new(x, y, z)));
    }
    let obstacles = CollisionMesh::new(&base);
    if intersect(
        &obstacles,
        &CollisionMesh::new(&arm),
        &Pose { rotation: Default::default(), translation: V3::ZERO },
    ) {
        return true;
    }
    let end = [-4.0, 1.0][random.index(2)];
    base.push(cuboid(V3::new(end - 5.0, -3.0, -3.0), V3::new(end, 3.0, 3.0)));

    let mut sim = Sim::default();
    let center = D3::Z * 300.0;
    let [base, arm] = [base, arm].map(|parts| sim.add_body(parts, PLASTIC, center).unwrap());
    sim.set_fixed(base, true);
    // Everything is about the joint.
    let origins = [base, arm].map(|id| sim.body(id).unwrap().origin);
    let radius = random.between(20.0, 60.0);
    let turn = Path((-12..=12).map(|i| (i as f64, D3::ZERO, DQuat::from_rotation_z(i as f64))).collect());
    let curve = |turn: f64| {
        let row = |i: i32| {
            let a = 0.05 * i as f64;
            let shift = D3::new(a.sin(), 1.0 - a.cos(), 0.0) * radius;
            (i as f64, shift, DQuat::from_rotation_z(turn * a))
        };
        Path((-40..=40).map(row).collect())
    };
    let axis = random.rotation() * D3::X;
    let slide = Path([-80.0, 80.0].map(|way| (way, axis * way, DQuat::IDENTITY)).to_vec());
    let mut mate = |kind: MateKind| {
        let [a, b] = [(base, origins[0]), (arm, origins[1])].map(|(body, point)| Feature {
            body,
            point,
            direction: V3::Z,
            facing: false,
        });
        sim.add_mate_in_place(kind, a, b, 0.0).unwrap();
    };
    let paths = match random.index(8) {
        0 => vec![slide],
        1 => vec![turn],
        2 => vec![curve(0.5)],
        3 => vec![curve(0.0), turn],
        kind => {
            let kinds = [MateKind::Ball, MateKind::Coaxial, MateKind::Coplanar];
            let kinds = if kind == 7 { &kinds[1..] } else { &kinds[kind - 4..kind - 3] };
            kinds.iter().for_each(|kind| mate(*kind));
            vec![]
        }
    };
    if !paths.is_empty() {
        sim.add_path([base, arm], (origins[0].as_dvec3(), DQuat::IDENTITY), paths).unwrap();
    }

    let mut held = center + D3::X * reach;
    let (mut goal, mut speed) = (held, 0.0);
    sim.grab(arm, origins[1] + V3::X * reach as f32);
    let is_outside = (0..720).all(|i| {
        if i % 120 == 0 {
            goal = center + random.rotation() * D3::X * random.between(20.0, 90.0);
            speed = random.between(0.2, 3.0);
        }
        held += (goal - held).clamp_length_max(speed);
        sim.move_grab(held);
        sim.step();
        let body = sim.body(arm).unwrap();
        // The mesh of the obstacles is not centered, unlike that of the body.
        let from_arm = |p: V3| (body.point(p) - center).as_vec3();
        let to_arm = |p: V3| (body.rotation.conjugate() * (p.as_dvec3() + center - body.position)).as_vec3();
        i % 4 > 0
            || !is_deep(&body.mesh, &obstacles, from_arm, PUSHED_DEPTH)
                && !is_deep(&obstacles, &body.mesh, to_arm, PUSHED_DEPTH)
    });
    // What it has hit does not keep it from where the mates hold it.
    sim.release();
    (0..30).for_each(|_| sim.step());
    is_outside && sim.unsatisfied_mates().is_empty()
}

type Scene = fn(&mut Random) -> bool;
pub const KINDS: [(&str, Scene); 5] =
    [("pile", pile), ("board", board), ("groove", groove), ("pins", pins), ("mates", mates)];

/// Runs the scenes of the given kind; returns the numbers of those that have failed.
pub fn failures(scene: Scene, count: u64) -> Vec<u64> {
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get() as u64);
    let run = |first: u64| {
        let numbers = (first..count).step_by(threads as usize);
        numbers
            .filter(|n| !scene(&mut Random((n + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15))))
            .collect::<Vec<_>>()
    };
    std::thread::scope(|scope| {
        let workers: Vec<_> = (0..threads).map(|first| scope.spawn(move || run(first))).collect();
        let mut failed: Vec<u64> = workers.into_iter().flat_map(|w| w.join().unwrap()).collect();
        failed.sort_unstable();
        failed
    })
}

fn main() {
    let count = std::env::args().nth(1).map_or(3000, |n| n.parse().expect("number of scenes"));
    let mut failed = false;
    for (name, scene) in KINDS {
        let start = std::time::Instant::now();
        let list = failures(scene, count);
        let time = start.elapsed().as_secs_f64();
        println!(
            "{name}: {} of {count} failed in {time:.1} s: {:?}",
            list.len(),
            &list[..list.len().min(10)]
        );
        failed |= !list.is_empty();
    }
    std::process::exit(failed as i32);
}
