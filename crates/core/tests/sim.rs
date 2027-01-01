//! End-to-end checks of the simulated behavior. Lengths are in millimeters.

use gerasim_core::contact::{Pose, intersect};
use gerasim_core::geom::{CollisionMesh, D3, Moments, Part, V3};
use gerasim_core::shapes::*;
use gerasim_core::sim::*;
use glam::{DQuat, Quat};

const PLASTIC: Mass = Mass::Density(1000.0);

fn block(x: f32, y: f32, z: f32) -> Vec<Part> {
    let h = V3::new(x, y, z) / 2.0;
    vec![cuboid(-h, h)]
}

fn run(sim: &mut Sim, seconds: f32) {
    for _ in 0..(seconds as f64 * RATE).round() as usize {
        sim.step();
    }
}

fn position(sim: &Sim, id: BodyId) -> D3 {
    sim.body(id).unwrap().position
}

#[test]
fn moments() {
    let m = Moments::of(&block(10.0, 20.0, 30.0));
    assert!((m.volume - 6000.0).abs() < 1e-3);
    assert!((m.inertia.x_axis.x - 6000.0 * (400.0 + 900.0) / 12.0).abs() < 1.0);
    let m = Moments::of(&[translated(cylinder(5.0, 0.0, 10.0, 720), V3::new(7.0, 0.0, 0.0))]);
    let volume = std::f64::consts::PI * 250.0;
    assert!((m.volume / volume - 1.0).abs() < 1e-4);
    assert!((m.com[0] - 7.0).abs() < 1e-4 && (m.com[2] - 5.0).abs() < 1e-4);
    assert!((m.inertia.z_axis.z / (volume * 12.5) - 1.0).abs() < 1e-3);
}

#[test]
fn mesh_features() {
    let mesh = CollisionMesh::new(&block(1.0, 1.0, 1.0));
    assert_eq!((mesh.tris.len(), mesh.edges.len(), mesh.verts.len()), (12, 12, 8));
    let mesh = CollisionMesh::new(&[plate_with_hole(5.0, 2.0, 0.0, 1.0, 16)]);
    // The edges along the hole are concave; both of its rims and the outer box are convex.
    assert_eq!(mesh.edges.len(), 16 * 2 + 16 * 2 + 4);
}

#[test]
fn falls_and_sleeps() {
    let mut sim = Sim::default();
    let id = sim.drop_body(block(30.0, 20.0, 10.0), PLASTIC, [5.0, 6.0], 40.0).unwrap();
    assert!((sim.body(id).unwrap().mass - 6.0).abs() < 1e-3);
    run(&mut sim, 4.0);
    assert!(position(&sim, id).distance(D3::new(5.0, 6.0, 5.0)) < 0.005, "{}", position(&sim, id));
    assert!(sim.is_idle());
}

#[test]
fn stacks_and_wakes_up() {
    let mut sim = Sim::default();
    let ids: Vec<_> =
        (0..5).map(|_| sim.drop_body(block(20.0, 20.0, 5.0), PLASTIC, [0.0; 2], 2.0).unwrap()).collect();
    run(&mut sim, 4.0);
    for (i, &id) in ids.iter().enumerate() {
        let p = position(&sim, id);
        assert!((p.z - 2.5 - 5.0 * i as f64).abs() < 0.01, "{i}: {p}");
        assert!(p.truncate().length() < 0.01, "{i}: {p}");
    }
    assert!(sim.is_idle());
    sim.remove_body(ids[0]);
    run(&mut sim, 2.0);
    assert!((position(&sim, ids[4]).z - 17.5).abs() < 0.01);
}

/// Turns the held body gradually, as the user does.
fn turn(sim: &mut Sim, rotation: D3) {
    let steps = (rotation.length() * 100.0).ceil();
    for _ in 0..steps as usize {
        sim.turn_grab(rotation / steps);
        sim.step();
    }
}

#[test]
fn hand_carries_and_complies() {
    let mut sim = Sim::default();
    let table = sim.drop_body(block(200.0, 200.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    run(&mut sim, 0.1);
    sim.set_fixed(table, true);
    let id = sim.drop_body(block(30.0, 20.0, 1.0), PLASTIC, [0.0; 2], 5.0).unwrap();
    assert!(!sim.grab(table, V3::ZERO));
    // Hold it by the corner: it hangs with the center of mass under the held point.
    let corner = V3::new(15.0, 10.0, 0.5);
    let target = D3::new(15.0, 10.0, 100.0);
    assert!(sim.grab(id, corner));
    sim.move_grab(target);
    run(&mut sim, 3.0);
    let point = sim.body(id).unwrap().point(corner);
    assert!(point.distance(target) < 0.05, "{point}");
    let below = target - D3::Z * corner.length() as f64;
    assert!(position(&sim, id).distance(below) < 0.5, "{}", position(&sim, id));
    // Lay it flat with a firm grip.
    let level = sim.body(id).unwrap().rotation.conjugate();
    turn(&mut sim, level.to_scaled_axis());
    run(&mut sim, 1.0);
    let p = position(&sim, id);
    assert!(p.distance(target - corner.as_dvec3()) < 0.05, "{p}");
    // Turn it.
    turn(&mut sim, D3::new(0.0, 0.0, std::f64::consts::FRAC_PI_2));
    run(&mut sim, 1.0);
    let x = sim.body(id).unwrap().rotation * D3::X;
    assert!(x.dot(D3::Y) > 0.999, "{x}");
    // Push hard against the table: it must stay on the surface.
    sim.move_grab(D3::new(0.0, 0.0, -100.0));
    let mut lowest = f64::INFINITY;
    for _ in 0..240 {
        sim.step();
        lowest = lowest.min(position(&sim, id).z);
    }
    assert!(lowest > 10.5 - 0.1, "{lowest}");
    sim.release();
    run(&mut sim, 3.0);
    assert!((position(&sim, id).z - 10.5).abs() < 0.02, "{}", position(&sim, id));
}

#[test]
fn board_fits_enclosure_by_hand() {
    let mut sim = Sim::default();
    let c = 0.1;
    let case =
        sim.drop_body(enclosure(V3::new(100.0, 80.0, 25.0), 2.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    run(&mut sim, 0.5);
    let board = block(100.0 - 2.0 * c, 80.0 - 2.0 * c, 1.6);
    let board = sim.drop_body(board, PLASTIC, [0.0; 2], 10.0).unwrap();
    assert!(sim.grab(board, V3::ZERO));
    sim.grip(true);
    // Slightly misaligned, moving down at the speed of the hand.
    sim.move_grab(D3::new(0.05, -0.05, 45.0));
    run(&mut sim, 0.5);
    sim.move_grab(D3::new(0.05, -0.05, 0.0));
    run(&mut sim, 0.5);
    sim.release();
    run(&mut sim, 2.0);
    let p = position(&sim, board) - position(&sim, case);
    let floor = position(&sim, case).z - 13.5 + 2.0;
    assert!((position(&sim, board).z - floor - 5.8).abs() < 0.05, "{p}, floor at {floor}");
    assert!(p.x.abs().max(p.y.abs()) < c as f64 + 0.005, "{p}");
}

#[test]
fn heavy_on_light() {
    let mut sim = Sim::default();
    let light = sim.drop_body(block(10.0, 10.0, 2.0), Mass::Total(0.1), [0.0; 2], 0.0).unwrap();
    let heavy = sim.drop_body(block(50.0, 50.0, 20.0), Mass::Total(10_000.0), [0.0; 2], 1.0).unwrap();
    run(&mut sim, 2.0);
    println!("light {} heavy {}", position(&sim, light).z, position(&sim, heavy).z);
    assert!((position(&sim, light).z - 1.0).abs() < 0.01);
    assert!((position(&sim, heavy).z - 12.0).abs() < 0.01);
}

#[test]
fn overlapping_bodies_do_not_explode() {
    let mut sim = Sim::default();
    let a = sim.drop_body(block(20.0, 20.0, 20.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    let b = sim.drop_body(block(20.0, 20.0, 20.0), PLASTIC, [50.0, 0.0], 0.0).unwrap();
    run(&mut sim, 0.5);
    sim.set_pose(b, D3::new(5.0, 3.0, 12.0), DQuat::IDENTITY);
    let mut fastest: f64 = 0.0;
    for _ in 0..480 {
        sim.step();
        for id in [a, b] {
            fastest = fastest.max(sim.body(id).unwrap().velocity.length());
        }
    }
    assert!(fastest < 250.0, "{fastest}");
}

#[test]
fn thin_foil() {
    let mut sim = Sim::default();
    let table = sim.drop_body(block(100.0, 100.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    let foil = sim.drop_body(block(30.0, 50.0, 0.025), PLASTIC, [0.0; 2], 20.0).unwrap();
    let load = sim.drop_body(block(20.0, 20.0, 20.0), PLASTIC, [3.0, 4.0], 20.0).unwrap();
    run(&mut sim, 2.0);
    let z = [table, foil, load].map(|id| position(&sim, id).z);
    assert!((z[1] - 10.0125).abs() < 0.005 && (z[2] - 20.025).abs() < 0.005, "{z:?}");
    assert!(sim.is_idle());
}

fn feature(body: BodyId, point: V3, direction: V3) -> Feature {
    Feature { body, point, direction, facing: true }
}

/// An axis as opposed to a face.
fn axis(body: BodyId, point: V3, direction: V3) -> Feature {
    Feature { facing: false, ..feature(body, point, direction) }
}

#[test]
fn hinge_made_of_mates() {
    let mut sim = Sim::default();
    let base = sim.drop_body(block(20.0, 20.0, 60.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    run(&mut sim, 0.2);
    sim.set_fixed(base, true);
    let arm = sim.drop_body(block(40.0, 5.0, 5.0), PLASTIC, [100.0, 0.0], 5.0).unwrap();
    // The axis is along Y at the top of the base; the arm hangs next to it.
    let (top, side) = (V3::new(0.0, 10.0, 25.0), V3::Y);
    let pivots = (axis(base, top, side), axis(arm, V3::new(-15.0, 0.0, 0.0), side));
    sim.add_mate(MateKind::Coaxial, pivots.0, pivots.1).unwrap();
    let faces = (feature(base, top, side), feature(arm, V3::new(0.0, -2.5, 0.0), -side));
    let mate = sim.add_mate(MateKind::Coplanar, faces.0, faces.1).unwrap();
    sim.set_mate_distance(mate, 1.0);
    let pivot = |sim: &Sim| sim.body(arm).unwrap().point(V3::new(-15.0, 0.0, 0.0));
    let expected = position(&sim, base) + D3::new(0.0, 10.0 + 1.0 + 2.5, 25.0);
    let (mut error, mut lowest, mut left): (f64, f64, f64) = (0.0, f64::INFINITY, 0.0);
    for i in 0..1200 {
        sim.step();
        let p = position(&sim, arm);
        lowest = lowest.min(p.z);
        left = left.min(p.x);
        if i > 2 {
            error = error.max(pivot(&sim).distance(expected));
        }
    }
    assert!(error < 0.05, "{error}");
    // Released horizontally, it swings through the bottom to the other side.
    assert!((lowest - (expected.z - 15.0)).abs() < 0.2, "{lowest}");
    assert!(left < -13.5, "{left}");
    // The mates disappear together with the body.
    sim.remove_body(arm);
    assert!(sim.mate(0).is_none() && sim.mate(1).is_none());
}

fn moved(parts: &[Part], shift: V3) -> Vec<Part> {
    let mut parts = parts.to_vec();
    parts.iter_mut().flat_map(|p| &mut p.verts).for_each(|v| *v += shift);
    parts
}

/// Splits a body of uniform density, whose parts are given in the coordinates of its model.
fn split(sim: &mut Sim, id: BodyId, groups: Vec<Vec<Part>>, mates: &[(MateId, usize, usize)]) -> Vec<BodyId> {
    let (density, origin) = (sim.densities(id)[0], sim.body(id).unwrap().origin);
    let fixed = sim.body(id).unwrap().fixed;
    let group = |parts: Vec<Part>| {
        let densities = vec![density; parts.len()];
        Group { sources: vec![id], densities, parts: moved(&parts, origin), fixed }
    };
    sim.regroup(groups.into_iter().map(group).collect(), mates).unwrap()
}

/// Joins bodies that consist of the given parts.
fn glue(sim: &mut Sim, bodies: Vec<(BodyId, Vec<Part>)>, mates: &[(MateId, usize, usize)]) -> BodyId {
    let sources: Vec<_> = bodies.iter().map(|(id, _)| *id).collect();
    let densities = sources.iter().flat_map(|&id| sim.densities(id)).collect();
    let fixed = sources.iter().any(|&id| sim.body(id).unwrap().fixed);
    let mut parts = vec![];
    for (id, own) in bodies {
        let (shift, turn) = sim.relation(sources[0], id).unwrap();
        for mut part in moved(&own, sim.body(id).unwrap().origin) {
            part.verts.iter_mut().for_each(|v| *v = (turn * v.as_dvec3() + shift).as_vec3());
            parts.push(part);
        }
    }
    sim.regroup(vec![Group { sources, parts, densities, fixed }], mates).unwrap()[0]
}

#[test]
fn glued_bodies_move_together() {
    let mut sim = Sim::default();
    let (large, small) = (block(20.0, 20.0, 20.0), block(10.0, 10.0, 10.0));
    let a = sim.drop_body(large.clone(), PLASTIC, [0.0; 2], 0.0).unwrap();
    let b = sim.drop_body(small.clone(), PLASTIC, [30.0, 0.0], 0.0).unwrap();
    run(&mut sim, 0.2);
    let both = glue(&mut sim, vec![(a, large.clone()), (b, small.clone())], &[]);
    // The first one was in the middle of its model.
    let anchor = sim.body(both).unwrap().origin;
    sim.grab(both, anchor);
    sim.grip(true);
    sim.move_grab(D3::new(0.0, 0.0, 80.0));
    run(&mut sim, 1.5);
    let body = sim.body(both).unwrap();
    let place = |p: V3| body.point(anchor + p);
    assert!(place(V3::ZERO).distance(D3::Z * 80.0) < 1.0, "{}", place(V3::ZERO));
    assert!((place(V3::new(30.0, 0.0, -5.0)).z - 75.0).abs() < 1.0);
    let mut second = small;
    second[0].verts.iter_mut().for_each(|v| *v += V3::new(30.0, 0.0, -5.0));
    let ids = split(&mut sim, both, vec![large, second], &[]);
    run(&mut sim, 1.0);
    let heights = ids.iter().map(|&id| position(&sim, id).z).collect::<Vec<_>>();
    assert!((heights[0] - 10.0).abs() < 0.05 && (heights[1] - 5.0).abs() < 0.05, "{heights:?}");
}

/// Joining keeps the momentum, and splitting gives the same parts again. Nothing jumps.
#[test]
fn gluing_is_the_opposite_of_splitting() {
    let shapes = [block(20.0, 10.0, 6.0), vec![cylinder(4.0, 0.0, 30.0, 24)], block(8.0, 8.0, 8.0)];
    let mut sim = Sim::default();
    let post = sim.drop_body(block(5.0, 5.0, 5.0), PLASTIC, [200.0, 0.0], 0.0).unwrap();
    let densities = [1000.0, 7850.0, 200.0];
    let mut ids = vec![];
    for (k, (shape, density)) in shapes.iter().zip(densities).enumerate() {
        let id = sim.drop_body(shape.clone(), Mass::Density(density), [0.0; 2], 0.0).unwrap();
        let k = k as f64;
        let turn = DQuat::from_scaled_axis(D3::new(0.3 * k, 1.0 - k, 0.5 * k));
        let pose = (D3::new(40.0 * k, 5.0 * k, 300.0 + 10.0 * k), turn);
        let (velocity, spin) = (D3::new(10.0 * k, -20.0, 30.0 - 25.0 * k), D3::new(k, 2.0, -k));
        sim.set_state(id, State { pose, past: pose, velocity, spin, last: (velocity, spin) });
        ids.push(id);
    }
    let outer = sim.add_mate(MateKind::Parallel, axis(post, V3::ZERO, V3::X), axis(ids[1], V3::Y, V3::Z));
    let inner = sim.add_mate(MateKind::Coaxial, axis(ids[0], V3::X, V3::X), axis(ids[1], V3::ZERO, V3::Z));
    let mates = [outer.unwrap(), inner.unwrap()];
    // Both ends of a mate in the world.
    let ends = |sim: &Sim, mate: MateId| {
        let mate = sim.mate(mate).unwrap();
        [0, 1].map(|k| {
            let body = sim.body(mate.bodies[k]).unwrap();
            (body.point(mate.points[k]), body.rotation * mate.axes[k].as_dvec3())
        })
    };
    let is_same = |a: [(D3, D3); 2], b: [(D3, D3); 2]| {
        a.iter().zip(&b).all(|(a, b)| a.0.distance(b.0) < 1.0e-4 && a.1.distance(b.1) < 1.0e-6)
    };
    let momentum = |sim: &Sim, ids: &[BodyId]| {
        let all = ids.iter().map(|&id| sim.momentum(id).unwrap());
        all.fold((D3::ZERO, D3::ZERO), |a, b| (a.0 + b.0, a.1 + b.1))
    };
    let points = [V3::ZERO, V3::X * 7.0, V3::new(1.0, 2.0, 3.0)].map(|p| p.as_dvec3());
    let world = |sim: &Sim, id: BodyId, (shift, turn): (D3, DQuat)| {
        let body = sim.body(id).unwrap();
        points.map(|p| body.position + body.rotation * (turn * p + shift))
    };
    let close = |a: &[[D3; 3]], b: &[[D3; 3]]| {
        a.iter().flatten().zip(b.iter().flatten()).all(|(a, b)| a.distance(*b) < 1.0e-4)
    };
    let own = (D3::ZERO, DQuat::IDENTITY);
    let before: Vec<_> = ids.iter().map(|&id| world(&sim, id, own)).collect();
    let (start, motion) = (mates.map(|m| ends(&sim, m)), momentum(&sim, &ids));
    let masses: Vec<_> = ids.iter().map(|&id| sim.body(id).unwrap().mass).collect();
    let frames: Vec<_> = ids.iter().map(|&id| sim.body(id).unwrap().origin).collect();

    let all = ids.iter().copied().zip(shapes.iter().cloned()).collect();
    let places: Vec<_> = ids.iter().map(|&id| sim.relation(ids[0], id).unwrap()).collect();
    let whole = glue(&mut sim, all, &[(mates[0], 1, 0), (mates[1], 0, 0), (mates[1], 1, 0)]);
    let origin = sim.body(whole).unwrap().origin.as_dvec3();
    let places: Vec<_> = places.into_iter().map(|(shift, turn)| (shift + origin, turn)).collect();
    let present: Vec<_> = places.iter().map(|&place| world(&sim, whole, place)).collect();
    assert!(close(&present, &before));
    let joint = momentum(&sim, &[whole]);
    assert!(joint.0.distance(motion.0) < 1.0e-6 * motion.0.length(), "{joint:?}, {motion:?}");
    assert!(joint.1.distance(motion.1) < 1.0e-6 * motion.1.length(), "{joint:?}, {motion:?}");
    assert!(mates.iter().zip(start).all(|(&m, start)| is_same(ends(&sim, m), start)));
    assert_eq!(sim.mate(mates[1]).unwrap().bodies, [whole; 2]);
    assert!(sim.unsatisfied_mates().is_empty());
    let total = sim.body(whole).unwrap().mass;
    assert!((total - masses.iter().sum::<f64>()).abs() < 1.0e-6 * total);

    let group = |(k, shape): (usize, &Vec<Part>)| {
        let (shift, turn) = places[k];
        let mut parts = moved(shape, frames[k]);
        let verts = parts.iter_mut().flat_map(|p| &mut p.verts);
        verts.for_each(|v| *v = (turn * v.as_dvec3() + shift).as_vec3());
        Group { sources: vec![whole], parts, densities: vec![densities[k]], fixed: false }
    };
    let groups = shapes.iter().enumerate().map(group).collect();
    let ids = sim.regroup(groups, &[(mates[0], 1, 1), (mates[1], 0, 0), (mates[1], 1, 1)]).unwrap();
    let after: Vec<_> = ids
        .iter()
        .zip(&places)
        .map(|(&id, &(shift, turn))| world(&sim, id, (shift + sim.body(id).unwrap().origin.as_dvec3(), turn)))
        .collect();
    assert!(close(&after, &before));
    let divided = momentum(&sim, &ids);
    assert!(divided.1.distance(motion.1) < 1.0e-6 * motion.1.length(), "{divided:?}, {motion:?}");
    for (&id, mass) in ids.iter().zip(masses) {
        assert!((sim.body(id).unwrap().mass - mass).abs() < 1.0e-6 * mass);
    }
    assert_eq!(sim.mate(mates[0]).unwrap().bodies, [post, ids[1]]);
    assert_eq!(sim.mate(mates[1]).unwrap().bodies, [ids[0], ids[1]]);
    assert!(mates.iter().zip(start).all(|(&m, start)| is_same(ends(&sim, m), start)));
}

/// The parts that have been pressed against each other when they were joined do not sink into each other after they have
/// been divided.
#[test]
fn glued_bodies_remember_their_contacts() {
    let mut tip = block(10.0, 10.0, 10.0);
    tip[0].verts.iter_mut().filter(|v| v.z < 0.0).for_each(|v| *v *= V3::new(0.3, 0.3, 1.0));
    let plate = block(60.0, 60.0, 1.0);
    for swapped in [false, true] {
        let mut sim = Sim::default();
        let below = sim.add_body(plate.clone(), PLASTIC, D3::Z * 40.0).unwrap();
        sim.set_fixed(below, true);
        let above = sim.add_body(tip.clone(), Mass::Total(1000.0), D3::Z * 45.6).unwrap();
        run(&mut sim, 0.5);
        let depth = 0.02;
        let history: Vec<_> = sim.contact_history().collect();
        sim.set_pose(above, position(&sim, above) - D3::Z * depth, sim.body(above).unwrap().rotation);
        for (key, contacts) in history {
            sim.restore_contacts(key, contacts.into_iter().map(|(p, n, dist)| (p, n, dist - depth as f32)));
        }
        let mut both = vec![(below, plate.clone()), (above, tip.clone())];
        if swapped {
            both.reverse();
        }
        let shift = sim.relation(both[0].0, both[1].0).unwrap().0.as_vec3();
        let shapes = [both[0].1.clone(), moved(&both[1].1, shift)];
        let whole = glue(&mut sim, both, &[]);
        // This is saved too, and does not accumulate.
        let inner = |sim: &Sim, id| sim.contact_history().find(|(key, _)| *key == [id; 2]).unwrap().1;
        let (first, count) = (inner(&sim, whole), inner(&sim, whole).len());
        sim.restore_contacts([whole; 2], first.into_iter());
        let (mut whole, mut shapes) = (whole, shapes);
        for _ in 0..5 {
            shapes = shapes.map(|s| moved(&s, sim.body(whole).unwrap().origin));
            let origin = sim.body(whole).unwrap().origin;
            let ids = split(&mut sim, whole, shapes.clone().map(|s| moved(&s, -origin)).into(), &[]);
            let first = sim.body(ids[0]).unwrap().origin;
            whole = glue(&mut sim, ids.iter().copied().zip(shapes.clone()).collect(), &[]);
            let length = inner(&sim, whole).len();
            assert!(length > 0 && length <= 2 * count, "{length} of {count}");
            // They are relative to the first one now.
            shapes = shapes.map(|s| moved(&s, first));
        }
        let ids = split(&mut sim, whole, shapes.into(), &[]);
        let [plate, tip] = if swapped { [ids[1], ids[0]] } else { [ids[0], ids[1]] };
        sim.set_fixed(tip, false);
        run(&mut sim, 1.0);
        let gap = position(&sim, tip).z - position(&sim, plate).z;
        assert!(gap > 5.4, "{swapped}: {gap}");
    }
}

/// Parts that are stacked stay where they are when they are joined, and when they are divided again.
#[test]
fn stacks_can_be_glued() {
    let mut sim = Sim::default();
    let plate = sim.drop_body(block(60.0, 60.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(plate, true);
    let shape = block(20.0, 20.0, 10.0);
    let ids: Vec<_> =
        (0..3).map(|_| sim.drop_body(shape.clone(), Mass::Total(500.0), [0.0; 2], 0.1).unwrap()).collect();
    run(&mut sim, 1.0);
    let heights: Vec<_> = ids.iter().map(|&id| position(&sim, id).z).collect();
    let places: Vec<_> = ids.iter().map(|&id| sim.relation(ids[0], id).unwrap().0.as_vec3()).collect();
    let whole = glue(&mut sim, ids.iter().map(|&id| (id, shape.clone())).collect(), &[]);
    run(&mut sim, 1.0);
    assert!((position(&sim, whole).z - heights[1]).abs() < 0.003, "{}, {heights:?}", position(&sim, whole));
    let groups = places.iter().map(|shift| {
        let mut part = shape.clone();
        part[0].verts.iter_mut().for_each(|v| *v += *shift);
        part
    });
    let ids = split(&mut sim, whole, groups.collect(), &[]);
    run(&mut sim, 1.0);
    for (&id, height) in ids.iter().zip(&heights) {
        assert!((position(&sim, id).z - height).abs() < 0.003, "{}, {heights:?}", position(&sim, id));
    }
}

/// Something thinner than the distance traveled per step must not jump over something equally thin.
#[test]
fn thin_pins_do_not_tunnel() {
    let mut sim = Sim::default();
    let post = sim.drop_body(block(1.0, 1.0, 30.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(post, true);
    let pin = sim.drop_body(block(1.0, 1.0, 20.0), PLASTIC, [-15.0, -15.0], 5.0).unwrap();
    sim.grab(pin, V3::ZERO);
    sim.move_grab(D3::new(15.0, 15.0, 15.0));
    let mut met = false;
    for _ in 0..240 {
        sim.step();
        let p = position(&sim, pin);
        let gap = p.x.abs().max(p.y.abs()) - 1.0;
        // Meeting exactly at the corners is noticed only when they overlap.
        assert!(gap > -0.3, "{p}");
        met |= gap < 0.1;
    }
    assert!(met);
}

/// It does not matter for the collision whether the target has been asleep.
#[test]
fn impact_wakes_up() {
    let speeds = [false, true].map(|asleep| {
        let mut sim = Sim::default();
        let target = sim.drop_body(block(20.0, 20.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        if asleep {
            run(&mut sim, 1.0);
            assert!(sim.is_idle());
        }
        let hammer = sim.drop_body(block(20.0, 20.0, 5.0), PLASTIC, [-24.0, 0.0], 0.0).unwrap();
        let state = sim.state(hammer).unwrap();
        sim.set_state(hammer, State { velocity: D3::X * 500.0, ..state });
        run(&mut sim, 0.05);
        sim.body(target).unwrap().velocity.x
    });
    assert!(speeds[0] > 100.0 && (speeds[0] / speeds[1] - 1.0).abs() < 0.05, "{speeds:?}");
}

#[test]
fn hand_does_not_levitate_loose_parts() {
    let mut sim = Sim::default();
    let a = sim.drop_body(block(20.0, 20.0, 20.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    let b = sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [50.0, 0.0], 30.0).unwrap();
    sim.add_mate(MateKind::Parallel, axis(a, V3::ZERO, V3::Z), axis(b, V3::ZERO, V3::Z)).unwrap();
    sim.grab(a, V3::ZERO);
    sim.move_grab(D3::new(0.0, 0.0, 60.0));
    run(&mut sim, 1.0);
    assert!((position(&sim, b).z - 5.0).abs() < 0.05, "{}", position(&sim, b));
    assert!((position(&sim, a).z - 60.0).abs() < 0.1, "{}", position(&sim, a));
}

/// Surfaces that are not closed become sheets 0.1 mm thick.
#[test]
fn open_surfaces() {
    // An open box together with a small solid far from it.
    let mut open = block(10.0, 10.0, 10.0).remove(0);
    open.tris.retain(|t| t.iter().any(|&i| open.verts[i as usize].z < 0.0));
    open.surface = true;
    open.solidify();
    let parts = vec![open, translated(cuboid(V3::splat(-2.5), V3::splat(2.5)), V3::new(0.0, 0.0, -60.0))];
    let m = Moments::of(&parts);
    assert!((m.volume - 50.0 - 125.0).abs() < 2.0, "{}", m.volume);
    let [x, y, z] = [m.inertia.x_axis.x, m.inertia.y_axis.y, m.inertia.z_axis.z];
    assert!(x > 0.0 && y > 0.0 && z > 0.0 && x + y >= z && y + z >= x && z + x >= y);
    let mut sim = Sim::default();
    let id = sim.drop_body(parts, PLASTIC, [0.0; 2], 50.0).unwrap();
    let start = position(&sim, id).z;
    run(&mut sim, 3.0);
    assert!(position(&sim, id).z < start - 40.0);
    assert!(sim.is_idle());

    // They can be touched from either side.
    for reversed in [false, true] {
        let (a, b) = (V3::new(-15.0, -15.0, 0.0), V3::new(15.0, 15.0, 0.0));
        let verts = vec![a, V3::new(b.x, a.y, 0.0), b, V3::new(a.x, b.y, 0.0)];
        let tris = if reversed { vec![[0, 2, 1], [0, 3, 2]] } else { vec![[0, 1, 2], [0, 2, 3]] };
        let sheet = Part { verts, tris, surface: true, ..Part::default() };
        let mut sim = Sim::default();
        let sheet = sim.drop_body(vec![sheet], PLASTIC, [0.0; 2], 20.0).unwrap();
        sim.set_fixed(sheet, true);
        let cube = sim.drop_body(block(4.0, 4.0, 4.0), PLASTIC, [3.0, 0.0], 5.0).unwrap();
        run(&mut sim, 1.0);
        let gap = position(&sim, cube).z - position(&sim, sheet).z;
        assert!((gap - 2.05).abs() < 0.01, "{reversed}: {gap}");
        // Nothing is left if the cut is at the surface, although it is thicker for the contacts.
        let z = position(&sim, sheet).z;
        let is_hit = |sim: &Sim| sim.raycast(D3::new(-10.0, 0.0, z + 9.0), -D3::Z).is_some();
        assert!(is_hit(&sim));
        sim.set_cuts(vec![(-D3::Z, z - 0.001)]);
        sim.set_masks(sheet, vec![1 | OPEN]);
        assert!(!is_hit(&sim));
        // It is whole up to a cut across it.
        sim.set_cuts(vec![(-D3::X, -10.02)]);
        assert!(!is_hit(&sim));
        sim.set_cuts(vec![(-D3::X, -9.98)]);
        assert!(is_hit(&sim));
    }

    // The thickness is the same everywhere, even next to a bend between faces of very different sizes.
    let (w, l, h) = (20.0, 10.0, 2.0);
    let verts = [[0.0, 0.0, 0.0], [w, 0.0, 0.0], [w, l, 0.0], [0.0, l, 0.0], [0.0, 0.0, h], [0.0, l, h]];
    let tris = vec![[0, 1, 2], [0, 2, 3], [0, 3, 5], [0, 5, 4]];
    let bent = Part { verts: verts.map(V3::from).to_vec(), tris, surface: true, ..Part::default() };
    let mut sim = Sim::default();
    let bent = sim.drop_body(vec![bent], PLASTIC, [0.0; 2], 5.0).unwrap();
    let (body, center) = (sim.body(bent).unwrap(), V3::new(0.0, l / 2.0 + 0.3, 0.0));
    let cast = |from: V3, along: D3| {
        let hit = sim.raycast(body.point(body.origin + center + from), along).unwrap();
        center + from + along.as_vec3() * hit.distance as f32
    };
    for z in [0.1, 0.5, 1.0, 1.9] {
        let [a, b] = [-1.0, 1.0].map(|x| cast(V3::new(5.0 * x, 0.0, z), D3::X * -x as f64).x);
        assert!((b - a - 0.1).abs() < 1.0e-3, "{z}: {a}, {b}");
    }

    // A closed surface may be inside out.
    let mut ball = cylinder(5.0, 0.0, 10.0, 32);
    ball.tris.iter_mut().for_each(|t| t.swap(0, 1));
    ball.surface = true;
    let mut sim = Sim::default();
    let id = sim.drop_body(vec![ball], PLASTIC, [0.0; 2], 5.0).unwrap();
    run(&mut sim, 1.0);
    assert!((position(&sim, id).z - 5.0).abs() < 0.01);
}

#[test]
fn thin_plate_settles() {
    let mut sim = Sim::default();
    let id = sim.drop_body(block(100.0, 60.0, 1.6), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_pose(id, D3::new(0.0, 0.0, 60.0), DQuat::from_rotation_y(0.52));
    run(&mut sim, 6.0);
    assert!(sim.is_idle());
    assert!((position(&sim, id).z - 0.8).abs() < 0.005, "{}", position(&sim, id));
}

/// Nominally identical diameters are the most common way to model a pin in a hole.
#[test]
fn pin_turns_in_hole_of_same_diameter() {
    for (interference, mated) in [(0.0, false), (0.0, true), (0.02, true)] {
        let mut sim = Sim::default();
        let n = segments(3.0, 0.005);
        // The hole and the pin are along Y.
        let turn = |p: Part| Part { verts: p.verts.iter().map(|v| V3::new(v.x, -v.z, v.y)).collect(), ..p };
        let base =
            sim.drop_body(vec![turn(plate_with_hole(10.0, 3.0, -5.0, 5.0, n))], PLASTIC, [0.0; 2], 40.0);
        let base = base.unwrap();
        sim.set_fixed(base, true);
        let pin = turn(cylinder(3.0 + interference, -5.5, 5.5, n + 8));
        let arm = vec![pin, cuboid(V3::new(-1.0, 5.5, -1.0), V3::new(30.0, 8.0, 1.0))];
        let arm = sim.drop_body(arm, PLASTIC, [100.0, 0.0], 40.0).unwrap();
        // The arm is not in its frame's center, hence the origin.
        let center = |sim: &Sim, id| sim.body(id).unwrap().point(sim.body(id).unwrap().origin);
        let shift = center(&sim, base) - center(&sim, arm);
        sim.set_pose(arm, position(&sim, arm) + shift, DQuat::IDENTITY);
        if mated {
            let origin = |id| sim.body(id).unwrap().origin;
            let (a, b) = (axis(base, origin(base), V3::Y), axis(arm, origin(arm), V3::Y));
            sim.add_mate(MateKind::Coaxial, a, b).unwrap();
        }
        let mut lowest = 0.0_f64;
        for _ in 0..240 {
            sim.step();
            let along = sim.body(arm).unwrap().rotation * D3::X;
            lowest = lowest.min(along.z);
        }
        assert!(lowest < -0.95, "{interference} {mated}: {lowest}");
        assert!(center(&sim, arm).with_y(0.0).distance(center(&sim, base).with_y(0.0)) < 0.02);
    }
}

/// The second part moves to the first one together with everything attached to it.
#[test]
fn mated_assembly_moves_as_a_whole() {
    let mut sim = Sim::default();
    let [a, b, c] =
        [0.0, 50.0, 100.0].map(|x| sim.drop_body(block(20.0, 20.0, 20.0), PLASTIC, [x, 0.0], 0.0).unwrap());
    let side = V3::new(10.0, 0.0, 0.0);
    sim.add_mate(MateKind::Coplanar, feature(b, side, V3::X), feature(c, -side, -V3::X)).unwrap();
    assert!((position(&sim, c).x - 70.0).abs() < 1e-6);
    let mate = sim.add_mate(MateKind::Coplanar, feature(a, side, V3::X), feature(b, -side, -V3::X)).unwrap();
    sim.set_mate_distance(mate, 5.0);
    let x = [a, b, c].map(|id| position(&sim, id).x);
    assert!((x[0]).abs() < 1e-6 && (x[1] - 25.0).abs() < 1e-6 && (x[2] - 45.0).abs() < 1e-6, "{x:?}");
}

/// Nothing may be left hanging in the air when its support goes away.
#[test]
fn support_goes_away() {
    let mut sim = Sim::default();
    let ids: Vec<_> =
        (0..3).map(|_| sim.drop_body(block(20.0, 20.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap()).collect();
    run(&mut sim, 1.0);
    sim.grab(ids[0], V3::ZERO);
    sim.grip(true);
    sim.move_grab(D3::new(0.0, 0.0, 50.0));
    run(&mut sim, 3.0);
    assert!((position(&sim, ids[2]).z - 60.0).abs() < 0.1, "{}", position(&sim, ids[2]));
    sim.release();
    run(&mut sim, 3.0);
    for (i, &id) in ids.iter().enumerate() {
        assert!((position(&sim, id).z - 2.5 - 5.0 * i as f64).abs() < 0.05, "{i}: {}", position(&sim, id));
    }
    assert!(sim.is_idle());
}

/// Two strips on edge that cross at a tiny angle.
#[test]
fn almost_parallel_edges() {
    for angle in [0.05_f64, 0.5, 5.0] {
        let mut sim = Sim::default();
        let lower = sim.drop_body(block(200.0, 0.5, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(lower, true);
        let upper = sim.drop_body(block(200.0, 0.5, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_pose(upper, D3::new(0.0, 0.0, 9.0), DQuat::from_rotation_z(angle.to_radians()));
        run(&mut sim, 0.05);
        assert!((position(&sim, upper).z - 7.5).abs() < 0.05, "{angle}: {}", position(&sim, upper));
    }
}

/// A coaxial mate must not disable the contacts that stop the axial motion.
#[test]
fn tapered_shaft_stops() {
    // The ratio of the diameters of the ends; the narrowest is a taper of only half a degree.
    for ratio in [1.5, 1.04] {
        let mut sim = Sim::default();
        let n = 64;
        let plate =
            sim.drop_body(vec![plate_with_hole(15.0, 5.0, 0.0, 5.0, n)], PLASTIC, [0.0; 2], 40.0).unwrap();
        sim.set_fixed(plate, true);
        let mut shaft = cylinder((10.0 / (1.0 + ratio)) as f32, -10.0, 10.0, n);
        shaft
            .verts
            .iter_mut()
            .filter(|v| v.z > 0.0)
            .for_each(|v| *v *= V3::new(ratio as f32, ratio as f32, 1.0));
        let shaft = sim.drop_body(vec![shaft], PLASTIC, [0.0; 2], 5.0).unwrap();
        sim.add_mate(MateKind::Coaxial, axis(plate, V3::ZERO, V3::Z), axis(shaft, V3::ZERO, V3::Z)).unwrap();
        run(&mut sim, 1.0);
        // It is as wide as the hole in the middle, which has to be at the upper rim.
        let depth = position(&sim, shaft).z - (position(&sim, plate).z + 2.5);
        // The error is that of the mesh, including the clearance added to the hole, over the slope.
        assert!(depth.abs() < 0.1 + 0.009 / ((ratio - 1.0) * 0.25), "{ratio}: {depth}");
    }
}

/// A rectangular pin selected by its end, and a round hole. Regardless of which way the pin has been
/// pointing, it has to get above the hole and fall into it.
#[test]
fn rectangular_pin_enters_round_hole() {
    for pointing_up in [false, true] {
        let mut sim = Sim::default();
        let socket =
            sim.drop_body(vec![plate_with_hole(5.0, 0.5, 0.0, 6.0, 32)], PLASTIC, [0.0; 2], 0.0).unwrap();
        // The pin has a head, so it is clear how deep it is.
        let pin = vec![
            cuboid(V3::new(-0.32, -0.32, 0.0), V3::new(0.32, 0.32, 5.0)),
            cuboid(V3::new(-2.0, -2.0, 5.0), V3::new(2.0, 2.0, 8.0)),
        ];
        let pin = sim.drop_body(pin, PLASTIC, [30.0, 0.0], 0.0).unwrap();
        if pointing_up {
            sim.set_pose(pin, position(&sim, pin), DQuat::from_rotation_x(std::f64::consts::PI));
        }
        run(&mut sim, 0.5);
        sim.set_fixed(socket, true);
        let end = feature(pin, V3::new(0.0, 0.0, -4.0), -V3::Z);
        sim.add_mate(MateKind::Coaxial, axis(socket, V3::ZERO, V3::Z), end).unwrap();
        assert!(position(&sim, pin).z > 6.0 + 4.0, "{}", position(&sim, pin));
        run(&mut sim, 1.0);
        let p = position(&sim, pin);
        // The head rests on the socket: the pin is 5 mm long and its center is 4 mm above the end.
        assert!(p.distance(D3::new(0.0, 0.0, 6.0 - 5.0 + 4.0)) < 0.01, "{pointing_up}: {p}");
        // Turned over, it does not fit from above but it is still coaxial.
        sim.flip_mate(0);
        let p = position(&sim, pin);
        assert!(p.truncate().length() < 1e-3 && p.z > 6.0, "{p}");
        assert!((sim.body(pin).unwrap().rotation * D3::Z).z < -0.99);
    }
}

/// Small parts tumble a lot after an impact, which must not help them get through.
#[test]
fn small_parts_do_not_fall_through() {
    let mut seed = 5_u64;
    let mut random = |lo: f64, hi: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((seed >> 33) as f64 / (1_u64 << 31) as f64)
    };
    let nut = plate_with_hole(2.75, 1.5, -1.2, 1.2, 24);
    for (k, part) in [block(3.0, 3.0, 1.0), vec![nut]].into_iter().cycle().take(300).enumerate() {
        let mut sim = Sim::default();
        let plate = sim.drop_body(block(120.0, 120.0, 2.0), PLASTIC, [0.0; 2], 40.0).unwrap();
        sim.set_fixed(plate, true);
        let part = sim.drop_body(part, PLASTIC, [0.0; 2], 150.0).unwrap();
        let turn = DQuat::from_scaled_axis(D3::from_array([(); 3].map(|_| random(-2.0, 2.0))));
        sim.set_pose(part, position(&sim, part), turn);
        for _ in 0..120 {
            sim.step();
            let p = position(&sim, part);
            assert!(p.z > 42.0 || p.truncate().abs().max_element() > 55.0, "{k}: {p}");
        }
    }
}

/// A pocket whose edges are rounded, with a coarse mesh. The floor itself is flat, so it must be exact.
#[test]
fn coarse_fillets() {
    for deviation in [0.01_f32, 0.1, 0.5] {
        // The profile is a quarter of a circle between the floor and the wall, extruded along Y.
        let (r, n) = (20.0_f32, segments(20.0, deviation).div_ceil(4));
        let mut profile = vec![[-60.0, 0.0]];
        for i in 0..=n {
            let (s, c) = (i as f32 / n as f32 * std::f32::consts::FRAC_PI_2).sin_cos();
            profile.push([40.0 + r * s, r - r * c]);
        }
        profile.extend([[60.0, 40.0], [70.0, 40.0], [70.0, -5.0], [-60.0, -5.0]]);
        let mut part = Part { deviation, ..Part::default() };
        let m = profile.len() as u32;
        part.verts
            .extend([-50.0, 50.0].iter().flat_map(|&y| profile.iter().map(move |p| V3::new(p[0], y, p[1]))));
        for i in 0..m {
            let j = (i + 1) % m;
            part.tris.extend([[i, j, j + m], [i, j + m, i + m]]);
            // The segments of the arc are one face, and everything else is flat.
            let face = if (1..=n).contains(&i) { 0 } else { i + 1 };
            part.faces.extend([face, face]);
        }
        // The caps are not needed here: nothing gets to the ends.
        let mut sim = Sim::default();
        let tray = sim.drop_body(vec![part], PLASTIC, [0.0; 2], 50.0).unwrap();
        sim.set_fixed(tray, true);
        let floor = position(&sim, tray).z - 22.5 + 5.0;
        let b = sim.drop_body(block(20.0, 20.0, 10.0), PLASTIC, [-20.0, 0.0], 0.0).unwrap();
        sim.set_pose(b, D3::new(-20.0, 0.0, floor + 15.0), DQuat::IDENTITY);
        run(&mut sim, 1.0);
        assert!(
            (position(&sim, b).z - floor - 5.0).abs() < 0.005,
            "{deviation}: {}",
            position(&sim, b).z - floor
        );
    }
}

/// A two-pin connector that is turned the wrong way. The second mate has to turn it into place.
#[test]
fn connector_with_two_pins() {
    let mut sim = Sim::default();
    let holes =
        [-1.27, 1.27].map(|x| translated(plate_with_hole(1.27, 0.5, 0.0, 6.0, 32), V3::new(x, 0.0, 0.0)));
    let socket = sim.drop_body(holes.to_vec(), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(socket, true);
    let pin = |x: f32| cuboid(V3::new(x - 0.32, -0.32, -3.0), V3::new(x + 0.32, 0.32, 2.0));
    let head = cuboid(V3::new(-2.5, -1.2, 2.0), V3::new(2.5, 1.2, 4.0));
    let plug = sim.drop_body(vec![pin(-1.27), pin(1.27), head], PLASTIC, [20.0, 0.0], 0.0).unwrap();
    sim.set_pose(plug, D3::new(20.0, 0.0, 10.0), DQuat::from_rotation_z(1.0));
    for x in [-1.27, 1.27] {
        // In the frame of the plug, whose center is half a millimeter above its origin.
        let end = feature(plug, V3::new(x, 0.0, -3.5), -V3::Z);
        sim.add_mate(MateKind::Coaxial, axis(socket, V3::new(x, 0.0, 0.0), V3::Z), end).unwrap();
        run(&mut sim, 0.5);
    }
    run(&mut sim, 1.5);
    let p = position(&sim, plug);
    // Five millimeters of the pins are below the head, which rests on the socket.
    assert!(p.distance(D3::new(0.0, 0.0, 6.0 - 1.5)) < 0.02, "{p}");
    assert!((sim.body(plug).unwrap().rotation * D3::X).x > 0.9999);
    assert!(sim.unsatisfied_mates().is_empty());
}

/// Alignment must not leave a part inside of another one or under the ground.
#[test]
fn coaxial_finds_free_space() {
    // The blocks have the same height, so their faces are in the same planes.
    let mut sim = Sim::default();
    let large = sim.drop_body(block(30.0, 30.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    let small = sim.drop_body(block(4.0, 4.0, 10.0), PLASTIC, [30.0, 0.0], 0.0).unwrap();
    let (top, bottom) = (V3::new(0.0, 0.0, 5.0), V3::new(0.0, 0.0, -5.0));
    sim.add_mate(MateKind::Coaxial, feature(large, top, V3::Z), feature(small, bottom, -V3::Z)).unwrap();
    run(&mut sim, 1.0);
    assert!((position(&sim, small).z - 15.0).abs() < 0.01, "{}", position(&sim, small));

    // There is no room under the plate.
    let mut sim = Sim::default();
    let plate = sim.drop_body(block(30.0, 30.0, 5.0), PLASTIC, [0.0; 2], 2.0).unwrap();
    sim.set_fixed(plate, true);
    let rod = sim.drop_body(vec![cylinder(3.0, -5.0, 5.0, 32)], PLASTIC, [40.0, 0.0], 0.0).unwrap();
    let under = feature(plate, V3::new(0.0, 0.0, -2.5), -V3::Z);
    sim.add_mate(MateKind::Coaxial, under, axis(rod, V3::ZERO, V3::Z)).unwrap();
    assert!(position(&sim, rod).z > 7.0 + 5.0, "{}", position(&sim, rod));
}

/// Copies the state in the same way as the saved scenes do. `build` makes the same bodies.
fn copy(sim: &Sim, bodies: usize, build: impl Fn() -> Sim) -> Sim {
    let mut copy = build();
    for id in 0..bodies as BodyId {
        copy.set_state(id, sim.state(id).unwrap());
        copy.set_fixed(id, sim.body(id).unwrap().fixed);
    }
    for id in sim.mates() {
        copy.restore_mate(sim.mate(id).unwrap().clone()).unwrap();
    }
    for (key, history) in sim.contact_history() {
        copy.restore_contacts(key, history.into_iter());
    }
    copy
}

/// The load is pressed so hard that its contacts would be taken for an overlap if their history was lost.
#[test]
fn restores() {
    let build = || {
        let mut sim = Sim::default();
        let table = sim.drop_body(block(100.0, 100.0, 5.0), PLASTIC, [0.0; 2], 30.0).unwrap();
        sim.drop_body(block(20.0, 20.0, 20.0), Mass::Total(100.0), [0.0; 2], 0.0).unwrap();
        sim.drop_body(block(40.0, 5.0, 5.0), PLASTIC, [200.0, 0.0], 0.0).unwrap();
        sim.set_fixed(table, true);
        sim
    };
    let mut sim = build();
    let [table, load, arm] = [0, 1, 2];
    let hinge = (axis(table, V3::new(50.0, 0.0, 0.0), V3::Y), axis(arm, V3::new(-18.0, 0.0, 0.0), V3::Y));
    sim.add_mate(MateKind::Coaxial, hinge.0, hinge.1).unwrap();
    run(&mut sim, 1.0);
    sim.grab(load, V3::ZERO);
    sim.move_grab(position(&sim, load) - D3::Z * 100.0);
    run(&mut sim, 0.5);
    let mut copy = copy(&sim, 3, build);
    run(&mut copy, 2.0);
    assert!((position(&copy, load).z - position(&copy, table).z - 12.5).abs() < 0.005);
    assert!(copy.unsatisfied_mates().is_empty());
}

/// A scene can be saved at any moment, including that of an impact on something thin.
#[test]
fn restores_motion() {
    let build = || {
        let mut sim = Sim::default();
        let plate = sim.drop_body(block(60.0, 60.0, 1.0), PLASTIC, [0.0; 2], 10.0).unwrap();
        sim.set_fixed(plate, true);
        sim.drop_body(block(30.0, 30.0, 30.0), PLASTIC, [0.0; 2], 2.0).unwrap();
        sim
    };
    let mut sim = build();
    for step in 0..60 {
        let mut copy = copy(&sim, 2, build);
        sim.step();
        copy.step();
        let error = position(&sim, 1).distance(position(&copy, 1));
        assert!(error < 1.0e-3, "{step}: {error}");
        run(&mut copy, 0.5);
        assert!((position(&copy, 1).z - 26.0).abs() < 0.01, "{step}: {}", position(&copy, 1));
    }
}

/// The contacts that carry load must survive the changes of the mates.
#[test]
fn mates_do_not_affect_contacts() {
    let mut sim = Sim::default();
    let plate = sim.drop_body(block(60.0, 60.0, 1.0), PLASTIC, [0.0; 2], 40.0).unwrap();
    sim.set_fixed(plate, true);
    // A pyramid standing on its tip.
    let mut punch = block(10.0, 10.0, 10.0);
    punch[0].verts.iter_mut().filter(|v| v.z < 0.0).for_each(|v| *v *= V3::new(0.01, 0.01, 1.0));
    let punch = sim.drop_body(punch, Mass::Total(5000.0), [0.0; 2], 0.0).unwrap();
    let up = |id| feature(id, V3::ZERO, V3::Z);
    let mate = sim.add_mate(MateKind::Parallel, up(plate), up(punch)).unwrap();
    run(&mut sim, 0.5);
    sim.grab(punch, V3::ZERO);
    sim.move_grab(position(&sim, punch) - D3::Z * 100.0);
    run(&mut sim, 0.5);
    sim.release();
    sim.remove_mate(mate);
    sim.add_mate(MateKind::Parallel, up(plate), up(punch)).unwrap();
    run(&mut sim, 1.0);
    let height = position(&sim, punch).z - position(&sim, plate).z;
    assert!(height > 5.4, "{height}");
}

/// An extruded polygon, or a hole of this shape in a round plate if the outer radius is given.
fn prism(profile: &[(V3, u32)], outer: Option<f32>, z: [f32; 2]) -> Part {
    let n = profile.len() as u32;
    let ring = |scale: Option<f32>, z: f32| {
        profile.iter().map(move |(p, _)| scale.map_or(*p, |r| p.normalize() * r) + V3::Z * z)
    };
    let mut part = Part { deviation: 0.02, ..Part::default() };
    let mut add = |tris: [[u32; 3]; 2], face: u32| {
        part.tris.extend(tris);
        part.faces.extend([face; 2]);
    };
    for i in 0..n {
        let (j, face) = ((i + 1) % n, profile[i as usize].1);
        let quad = |a: u32, b: u32, c: u32, d: u32| [[a, b, c], [a, c, d]];
        if outer.is_some() {
            // Inner bottom, inner top, outer bottom, outer top.
            add(quad(j, i, i + n, j + n), face);
            add(quad(i + 2 * n, j + 2 * n, j + 3 * n, i + 3 * n), 100);
            add(quad(i + n, i + 3 * n, j + 3 * n, j + n), 101);
            add(quad(i, j, j + 2 * n, i + 2 * n), 102);
        } else {
            add(quad(i, j, j + n, i + n), face);
            if i > 0 && j > 0 {
                add([[0, j, i], [n, i + n, j + n]], 101);
            }
        }
    }
    part.verts = ring(None, z[0]).chain(ring(None, z[1])).collect();
    if outer.is_some() {
        part.verts.extend(ring(outer, z[0]).chain(ring(outer, z[1])));
    }
    part
}

/// A mate must not let a keyed shaft turn in its socket.
#[test]
fn keyed_shaft_does_not_turn() {
    // The arc is the face 0, and the flat is the face 1.
    let profile = |r: f32, flat: f32| -> Vec<(V3, u32)> {
        let half = (flat / r).acos();
        let n = 60;
        let angle = |i: u32| half + (std::f32::consts::TAU - 2.0 * half) * i as f32 / n as f32;
        (0..=n).map(|i| (V3::new(r * angle(i).cos(), r * angle(i).sin(), 0.0), (i == n) as u32)).collect()
    };
    for mated in [false, true] {
        let mut sim = Sim::default();
        let socket = prism(&profile(10.05, 8.05), Some(20.0), [0.0, 10.0]);
        let socket = sim.drop_body(vec![socket], PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(socket, true);
        let shaft =
            sim.drop_body(vec![prism(&profile(10.0, 8.0), None, [0.0, 20.0])], PLASTIC, [0.0; 2], 0.0);
        let shaft = shaft.unwrap();
        let origins = [socket, shaft].map(|id| sim.body(id).unwrap().origin);
        sim.set_pose(
            shaft,
            sim.body(socket).unwrap().point(origins[0]) - origins[1].as_dvec3(),
            DQuat::IDENTITY,
        );
        if mated {
            let [a, b] = [axis(socket, origins[0], V3::Z), axis(shaft, origins[1], V3::Z)];
            sim.add_mate(MateKind::Coaxial, a, b).unwrap();
        }
        run(&mut sim, 0.2);
        sim.grab(shaft, V3::ZERO);
        turn(&mut sim, D3::Z);
        run(&mut sim, 0.5);
        let x = sim.body(shaft).unwrap().rotation * D3::X;
        assert!(x.y > 0.002 && x.y < 0.05, "mated {mated}: {x}");
    }
}

/// A large turn is given by a single command.
#[test]
fn quarter_turn() {
    let mut sim = Sim::default();
    let id = sim.drop_body(block(30.0, 20.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.grab(id, V3::ZERO);
    sim.move_grab(D3::Z * 50.0);
    run(&mut sim, 0.5);
    sim.turn_grab(D3::Z * std::f64::consts::FRAC_PI_2);
    run(&mut sim, 1.0);
    let x = sim.body(id).unwrap().rotation * D3::X;
    assert!(x.y > 0.999, "{x}");
}

/// Closed shells are solid even if there are open ones next to them in the same surface model.
#[test]
fn mixed_shells() {
    let mut part = cuboid(V3::ZERO, V3::splat(10.0));
    let sheet = [[20.0, 0.0], [30.0, 0.0], [30.0, 10.0], [20.0, 10.0]];
    part.verts.extend(sheet.map(|[x, y]| V3::new(x, y, 0.0)));
    part.tris.extend([[8, 9, 10], [8, 10, 11]]);
    part.surface = true;
    part.solidify();
    let volume = Moments::of(&[part]).volume;
    assert!((volume - 1010.0).abs() < 0.1, "{volume}");
}

/// The faces are almost parallel, so they do meet, but very far away.
#[test]
fn mates_do_not_teleport() {
    let mut sim = Sim::default();
    let plate =
        sim.drop_body(vec![plate_with_hole(10.0, 1.5, 0.0, 6.0, 32)], PLASTIC, [0.0; 2], 10.0).unwrap();
    let head = cuboid(V3::new(-4.0, -4.0, 5.0), V3::new(4.0, 4.0, 8.0));
    let pin = sim.drop_body(vec![head, cylinder(1.3, 0.0, 5.0, 24)], PLASTIC, [70.0, 0.0], 0.0).unwrap();
    let bracket = vec![
        cuboid(V3::ZERO, V3::new(20.0, 20.0, 5.0)),
        cuboid(V3::new(0.0, 0.0, 5.0), V3::new(5.0, 20.0, 20.0)),
    ];
    let bracket = sim.drop_body(bracket, PLASTIC, [0.0, 40.0], 10.0).unwrap();
    run(&mut sim, 2.0);
    sim.set_fixed(plate, true);
    let origin = |sim: &Sim, id: BodyId| sim.body(id).unwrap().origin;
    let (hole, shaft) = (axis(plate, origin(&sim, plate), V3::Z), axis(pin, origin(&sim, pin), V3::Z));
    sim.add_mate(MateKind::Coaxial, hole, shaft).unwrap();
    run(&mut sim, 2.0);
    // Whatever errors remain after settling, exaggerate them.
    let b = sim.body(bracket).unwrap();
    let (p, q) = (b.position, DQuat::from_rotation_x(1.0e-6) * b.rotation);
    sim.set_pose(bracket, p, q);
    let side = feature(bracket, origin(&sim, bracket) + V3::new(10.0, 0.0, 2.0), -V3::Y);
    let other = feature(pin, origin(&sim, pin) + V3::new(0.0, 4.0, 6.0), V3::Y);
    sim.add_mate(MateKind::Coplanar, side, other).unwrap();
    for id in [pin, bracket] {
        assert!(position(&sim, id).length() < 200.0, "{}", position(&sim, id));
    }
    run(&mut sim, 1.0);
    // The plate is in the way.
    assert_eq!(sim.unsatisfied_mates(), [1]);
}

/// The pin cannot be turned over because of the other mate, so it has to approach by its other end.
#[test]
fn blocked_turn_is_harmless() {
    let mut sim = Sim::default();
    let socket =
        sim.drop_body(vec![plate_with_hole(5.0, 0.5, 0.0, 6.0, 32)], PLASTIC, [0.0; 2], 0.0).unwrap();
    let head = cuboid(V3::new(-2.0, -2.0, 0.0), V3::new(2.0, 2.0, 3.0));
    let pin = vec![head, cuboid(V3::new(-0.32, -0.32, 3.0), V3::new(0.32, 0.32, 8.0))];
    let pin = sim.drop_body(pin, PLASTIC, [30.0, 0.0], 0.0).unwrap();
    run(&mut sim, 0.6);
    sim.set_fixed(socket, true);
    let end = feature(pin, V3::new(0.0, 0.0, 4.0), V3::Z);
    sim.add_mate(MateKind::Parallel, feature(socket, V3::new(0.0, 0.0, 3.0), V3::Z), end).unwrap();
    run(&mut sim, 0.6);
    sim.add_mate(MateKind::Coaxial, axis(socket, V3::ZERO, V3::Z), end).unwrap();
    let p = position(&sim, pin);
    assert!(p.z > 6.0 + 4.0 && p.truncate().length() < 0.01, "{p}");
    let mut fastest = 0.0_f64;
    for _ in 0..480 {
        sim.step();
        fastest = fastest.max(sim.body(pin).unwrap().velocity.length());
    }
    assert!(fastest < 250.0, "{fastest}");
    assert!(sim.unsatisfied_mates().is_empty());
    let up = sim.body(pin).unwrap().rotation * D3::Z;
    assert!(up.z > 0.999, "{up}");
}

/// Sliding along a horizontal axle cannot lift the wheel, so there is no reason to move it to the other side.
#[test]
fn wheel_on_low_axle() {
    let mut sim = Sim::default();
    // The axle is along the Y axis at the height of 10 mm, in front of the block.
    let mut axle = cylinder(3.0, 0.0, 12.0, 48);
    axle.verts.iter_mut().for_each(|v| *v = V3::new(v.x, -v.z, v.y));
    let block = vec![cuboid(V3::new(-20.0, 0.0, -10.0), V3::new(20.0, 30.0, 10.0)), axle];
    let block = sim.drop_body(block, PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(block, true);
    let wheel =
        sim.drop_body(vec![plate_with_hole(20.0, 3.1, 0.0, 6.0, 48)], PLASTIC, [80.0, -15.0], 0.0).unwrap();
    let origin = sim.body(block).unwrap().origin;
    let axle = axis(block, origin + V3::new(0.0, -6.0, 0.0), V3::Y);
    sim.add_mate(MateKind::Coaxial, axle, axis(wheel, V3::ZERO, V3::Z)).unwrap();
    assert!(position(&sim, wheel).y < 0.0, "{}", position(&sim, wheel));
}

/// Parts of the same nominal size fit into each other in spite of the holes being polygons.
#[test]
fn close_fit_can_be_inserted() {
    for radius in [0.5_f32, 1.5, 5.0, 30.0] {
        for (clearance, extra) in [(0.0, 0), (0.0, 8), (0.01, 0), (0.01, 8), (0.02, 0)] {
            for mated in [false, true] {
                let mut sim = Sim::default();
                let (n, h) = (segments(radius, 0.005), 2.0 * radius);
                let plate = vec![plate_with_hole(2.0 * radius, radius, 0.0, h, n)];
                let plate = sim.drop_body(plate, PLASTIC, [0.0; 2], 0.0).unwrap();
                sim.set_fixed(plate, true);
                let head = cylinder(1.5 * radius, h, 1.2 * h, n);
                let pin = vec![cylinder(radius - clearance, 0.0, h, n + extra), head];
                let pin = sim.drop_body(pin, PLASTIC, [10.0 * radius as f64, 0.0], 0.0).unwrap();
                if mated {
                    let shaft = axis(pin, V3::ZERO, V3::Z);
                    sim.add_mate(MateKind::Coaxial, axis(plate, V3::ZERO, V3::Z), shaft).unwrap();
                } else {
                    sim.set_pose(pin, D3::Z * (h + 0.6 * h + 0.5) as f64, DQuat::IDENTITY);
                }
                run(&mut sim, 1.0);
                let error = position(&sim, pin).z - 0.6 * h as f64;
                assert!(error.abs() < 0.01, "{radius} - {clearance}, +{extra}, mated {mated}: {error}");
            }
        }
    }
}

/// The hand is strong enough for the contents of what it holds.
#[test]
fn loaded_tray_can_be_lifted() {
    for firm in [false, true] {
        let mut sim = Sim::default();
        let tray =
            sim.drop_body(enclosure(V3::new(60.0, 60.0, 10.0), 2.0, 0.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        let load = sim.drop_body(block(30.0, 30.0, 20.0), Mass::Total(500.0), [0.0; 2], 0.0).unwrap();
        run(&mut sim, 1.0);
        let start = position(&sim, tray);
        assert!(sim.grab(tray, V3::new(0.0, 0.0, 6.0)));
        sim.grip(firm);
        sim.move_grab(start + D3::Z * 50.0);
        run(&mut sim, 1.0);
        let [tray, load] = [tray, load].map(|id| position(&sim, id).z);
        assert!(tray > start.z + 40.0 && load > tray, "{firm}: {tray}, {load}");
    }
}

/// If the held part is stuck, turning it must not accumulate.
#[test]
fn blocked_turn_does_not_accumulate() {
    let mut sim = Sim::default();
    let case =
        sim.drop_body(enclosure(V3::new(100.0, 60.0, 20.0), 2.0, 0.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(case, true);
    let board = sim.drop_body(block(98.0, 58.0, 1.6), PLASTIC, [0.0; 2], 1.0).unwrap();
    sim.set_pose(board, D3::Z * 6.0, DQuat::IDENTITY);
    run(&mut sim, 0.5);
    sim.grab(board, V3::ZERO);
    turn(&mut sim, D3::Z * 2.4);
    sim.move_grab(D3::Z * 80.0);
    run(&mut sim, 1.0);
    let x = sim.body(board).unwrap().rotation * D3::X;
    assert!(x.y.atan2(x.x).abs() < 0.4, "{x}");
}

/// Everything must come to rest, otherwise the computer would be busy forever.
#[test]
fn piles_fall_asleep() {
    let mut seed = 1_u64;
    let mut random = |range: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        range * ((seed >> 33) as f64 / (1_u64 << 30) as f64 - 1.0)
    };
    let mut awake = vec![];
    for k in 0..100 {
        let mut sim = Sim::default();
        for i in 0..3 + k % 10 {
            let parts = match i % 5 {
                0 => block(20.0, 12.0, 6.0),
                1 => vec![cylinder(5.0, -8.0, 8.0, 48)],
                2 => vec![plate_with_hole(9.0, 5.0, -1.5, 1.5, 48)],
                3 => vec![cylinder(3.0, -1.0, 1.0, 32), cylinder(1.5, 1.0, 12.0, 32)],
                _ => vec![
                    cuboid(V3::new(-15.0, -1.0, -5.0), V3::new(15.0, 0.0, 5.0)),
                    cuboid(V3::new(-15.0, 0.0, -5.0), V3::new(-14.0, 10.0, 5.0)),
                ],
            };
            let id = sim.drop_body(parts, PLASTIC, [random(20.0), random(20.0)], 6.0).unwrap();
            let turn = DQuat::from_scaled_axis(D3::new(random(2.0), random(2.0), random(2.0)));
            let position = position(&sim, id) + D3::Z * 8.0;
            sim.set_pose(id, position, turn);
        }
        let steps = (0..(20.0 * RATE) as usize).take_while(|_| {
            sim.step();
            !sim.is_idle()
        });
        steps.count();
        if !sim.is_idle() {
            awake.push(k);
        }
    }
    // Something may still be sliding very slowly.
    assert!(awake.len() < 2, "{awake:?}");
}

/// Rounding and integration errors must not accelerate mated parts, and friction stops them eventually.
#[test]
fn hinge_loses_energy() {
    for length in [10.0_f32, 16.0, 40.0] {
        let mut sim = Sim::default();
        let base = sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [0.0; 2], 100.0).unwrap();
        sim.set_fixed(base, true);
        let link = sim.drop_body(block(length, 4.0, 2.0), PLASTIC, [0.0, 20.0], 100.0).unwrap();
        let end = V3::new(0.5 - length / 2.0, 0.0, 0.0);
        sim.add_mate(MateKind::Coaxial, axis(base, V3::ZERO, V3::Y), axis(link, end, V3::Y)).unwrap();
        let energy = |sim: &Sim| {
            let b = sim.body(link).unwrap();
            // The square of the radius of gyration about the axis of the hinge.
            let square = (length as f64 / 2.0 - 0.5).powi(2) + (length as f64).powi(2) / 12.0;
            9806.65 * b.position.z + 0.5 * b.spin.length_squared() * square
        };
        let mut previous = energy(&sim);
        for second in 0..20 {
            run(&mut sim, 1.0);
            let now = energy(&sim);
            assert!(now < previous + 20.0, "{length}, {second}: {previous} to {now}");
            previous = now;
        }
        assert!(sim.is_idle(), "{length}: {}", sim.body(link).unwrap().spin);
    }
}

/// Fast tiny parts do not pass through thin sheets.
#[test]
fn chips_do_not_tunnel() {
    let mut seed = 7_u64;
    let mut random = |range: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        range * ((seed >> 33) as f64 / (1_u64 << 30) as f64 - 1.0)
    };
    let mut lost = 0;
    for k in 0..400 {
        let mut sim = Sim::default();
        let sheet = sim.drop_body(block(60.0, 60.0, 1.0), PLASTIC, [0.0; 2], 30.0).unwrap();
        sim.set_fixed(sheet, true);
        let chip = if k % 2 == 0 { block(3.0, 2.0, 1.0) } else { block(1.0, 0.5, 0.35) };
        let chip = sim.drop_body(chip, PLASTIC, [0.0; 2], 20.0).unwrap();
        let rotation = DQuat::from_scaled_axis(D3::new(random(3.0), random(3.0), random(3.0)));
        let pose = (D3::new(random(5.0), random(5.0), 45.0 + random(5.0)), rotation);
        let spin = D3::new(random(20.0), random(20.0), random(20.0));
        let velocity = D3::Z * -4400.0;
        sim.set_state(chip, State { pose, past: pose, velocity, spin, last: (velocity, spin) });
        // It may slide off the edge later.
        lost += (0..24).any(|_| {
            sim.step();
            let p = position(&sim, chip);
            p.z < 30.0 && p.x.abs().max(p.y.abs()) < 25.0
        }) as u32;
    }
    assert_eq!(lost, 0);
}

/// The order of the bodies in a mate does not matter, even if the points are far from each other.
#[test]
fn distant_coaxial_mate_is_stiff() {
    for swapped in [false, true] {
        let mut sim = Sim::default();
        let base = sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [0.0; 2], 50.0).unwrap();
        sim.set_fixed(base, true);
        let arm = sim.drop_body(block(10.0, 3.0, 3.0), PLASTIC, [0.0, 30.0], 50.0).unwrap();
        let height = position(&sim, base).z;
        sim.set_pose(arm, D3::new(100.0, 0.0, height), DQuat::IDENTITY);
        let (a, b) = (axis(base, V3::ZERO, V3::X), axis(arm, V3::ZERO, V3::X));
        let (a, b) = if swapped { (b, a) } else { (a, b) };
        sim.add_mate(MateKind::Coaxial, a, b).unwrap();
        run(&mut sim, 5.0);
        let p = position(&sim, arm);
        assert!((p.z - height).abs() < 0.01 && (p.x - 100.0).abs() < 0.5, "{swapped}: {p}");
    }
}

/// A long arm is held by one of its ends in a shallow slot, which creates large forces there.
#[test]
fn mates_do_not_release_lever() {
    let mut sim = Sim::default();
    let wall = vec![
        cuboid(V3::new(-10.0, -10.0, 0.0), V3::new(0.0, 10.0, 60.0)),
        cuboid(V3::new(0.0, -10.0, 0.0), V3::new(10.0, 10.0, 40.0)),
        cuboid(V3::new(0.0, -10.0, 45.02), V3::new(10.0, 10.0, 60.0)),
    ];
    let wall = sim.drop_body(wall, PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(wall, true);
    let arm = sim.drop_body(block(100.0, 8.0, 5.0), Mass::Total(300.0), [60.0, 0.0], 100.0).unwrap();
    // The slot starts in the middle of the wall.
    sim.set_pose(arm, D3::new(50.1, 0.0, 42.51), DQuat::IDENTITY);
    run(&mut sim, 1.0);
    let up = |id| feature(id, V3::ZERO, V3::Z);
    for kind in [MateKind::Parallel; 2] {
        let mate = sim.add_mate(kind, up(wall), up(arm)).unwrap();
        run(&mut sim, 0.3);
        assert!(position(&sim, arm).z > 42.0, "{kind:?}: {}", position(&sim, arm));
        sim.remove_mate(mate);
        run(&mut sim, 0.3);
        assert!(position(&sim, arm).z > 42.0, "without {kind:?}: {}", position(&sim, arm));
    }
}

/// It does not matter which part is selected first, even if one of them is much larger.
#[test]
fn mates_are_symmetric() {
    for kind in [MateKind::Parallel, MateKind::Coplanar] {
        for swapped in [false, true] {
            let mut sim = Sim::default();
            let plate = sim.drop_body(block(300.0, 80.0, 10.0), PLASTIC, [0.0; 2], 20.0).unwrap();
            sim.set_fixed(plate, true);
            let cube = sim.drop_body(block(2.0, 2.0, 2.0), PLASTIC, [120.0, 0.0], 0.0).unwrap();
            run(&mut sim, 0.6);
            let start = position(&sim, cube);
            let top = feature(plate, V3::new(0.0, 0.0, 5.0), V3::Z);
            let bottom = feature(cube, V3::new(0.0, 0.0, -1.0), -V3::Z);
            let (a, b) = if swapped { (bottom, top) } else { (top, bottom) };
            sim.add_mate(kind, a, b).unwrap();
            run(&mut sim, 2.0);
            let moved = position(&sim, cube).distance(start);
            assert!(moved < 0.01, "{kind:?} {swapped}: {moved}");
        }
    }
}

/// If something is in the way of a mate, it must be reported instead of being passed through.
#[test]
fn mates_reveal_interference() {
    for boss in [0.5_f32, 1.2, 5.0] {
        let mut sim = Sim::default();
        let base = vec![
            cuboid(V3::new(-30.0, -30.0, 0.0), V3::new(30.0, 30.0, 5.0)),
            cuboid(V3::new(-5.0, -5.0, 5.0), V3::new(5.0, 5.0, 5.0 + boss)),
        ];
        let base = sim.drop_body(base, PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let cube = sim.drop_body(block(20.0, 20.0, 10.0), PLASTIC, [0.0; 2], 30.0).unwrap();
        let flat = sim.body(base).unwrap().origin + V3::new(20.0, 20.0, 5.0);
        let bottom = feature(cube, V3::new(0.0, 0.0, -5.0), -V3::Z);
        let mate = sim.add_mate(MateKind::Coplanar, feature(base, flat, V3::Z), bottom).unwrap();
        run(&mut sim, 2.0);
        let height = position(&sim, cube).z - 10.0;
        assert!((height - boss as f64).abs() < 0.02, "{boss}: {height}");
        assert_eq!(sim.unsatisfied_mates(), [mate]);
    }
}

/// Whatever is attached to the mated part, or just happens to be there, is an obstacle as well.
#[test]
fn coaxial_avoids_other_parts() {
    let mut sim = Sim::default();
    let plate = sim.drop_body(block(60.0, 60.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(plate, true);
    let large = sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    run(&mut sim, 0.6);
    let up = |id, z: f32| feature(id, V3::Z * z, V3::Z * z.signum());
    sim.set_fixed(large, true);
    let small = sim.drop_body(block(8.0, 8.0, 8.0), PLASTIC, [50.0, 0.0], 0.0).unwrap();
    sim.add_mate(MateKind::Coaxial, up(plate, 2.5), up(small, -4.0)).unwrap();
    run(&mut sim, 2.0);
    let p = position(&sim, small);
    assert!((p.z - 19.0).abs() < 0.01 && p.truncate().length() < 0.01, "{p}");
}

/// A sleeping mechanism has to react to a small load.
#[test]
fn balanced_beam_tips() {
    let mut sim = Sim::default();
    let post = sim.drop_body(block(5.0, 5.0, 60.0), PLASTIC, [0.0, 20.0], 0.0).unwrap();
    sim.set_fixed(post, true);
    let beam = sim.drop_body(block(120.0, 10.0, 4.0), Mass::Total(100.0), [0.0; 2], 80.0).unwrap();
    let pivot = axis(post, V3::new(0.0, 0.0, 25.0), V3::Y);
    sim.add_mate(MateKind::Coaxial, pivot, axis(beam, V3::ZERO, V3::Y)).unwrap();
    run(&mut sim, 1.0);
    assert!(sim.is_idle());
    sim.drop_body(block(5.0, 5.0, 5.0), Mass::Total(0.5), [50.0, 0.0], 0.1).unwrap();
    run(&mut sim, 5.0);
    let x = sim.body(beam).unwrap().rotation * D3::X;
    assert!(x.z.abs() > 0.1, "{x}");
}

/// Mates that do not define the height must not leave anything under the ground.
#[test]
fn parallel_stays_above_ground() {
    let mut sim = Sim::default();
    let plate =
        sim.drop_body(vec![plate_with_hole(20.0, 3.0, 0.0, 10.0, 48)], PLASTIC, [0.0; 2], 0.0).unwrap();
    let rod = sim.drop_body(vec![cylinder(5.0, -100.0, 100.0, 48)], PLASTIC, [80.0, 0.0], 0.0).unwrap();
    sim.set_pose(rod, D3::new(80.0, 0.0, 5.0), DQuat::from_rotation_x(std::f64::consts::FRAC_PI_2));
    for point in [0.0, 100.0] {
        let shaft = axis(rod, V3::Z * point, V3::Z);
        let mate = sim.add_mate(MateKind::Parallel, axis(plate, V3::ZERO, V3::Z), shaft).unwrap();
        assert!((position(&sim, rod).z - 100.0).abs() < 0.1, "{point}: {}", position(&sim, rod));
        sim.remove_mate(mate);
        sim.set_pose(rod, D3::new(80.0, 0.0, 5.0), DQuat::from_rotation_x(std::f64::consts::FRAC_PI_2));
    }
}

/// The deepest overlap of the vertices of one of the bodies with the other one, mm.
fn overlap(sim: &Sim, a: BodyId, b: BodyId) -> f32 {
    let (a, b) = (sim.body(a).unwrap(), sim.body(b).unwrap());
    let inside = |v: &V3| {
        let p = (b.rotation.conjugate() * (a.point(*v) - b.position)).as_vec3();
        let depth = (0..60).map(|k| 0.001 * 1.2_f32.powi(k)).find(|&d| b.mesh.is_near(p, d));
        // The ray used by this test may pass through an edge, so check twice.
        let inside = [V3::ZERO, V3::new(1.0e-3, -2.0e-3, 1.5e-3)].iter().all(|&d| b.mesh.contains(p + d));
        depth.filter(|_| inside).unwrap_or(0.0)
    };
    a.mesh.verts.iter().map(inside).fold(0.0, f32::max)
}

/// The rims of a pin and its hole cross each other at many places while the user is looking for the hole. The
/// contacts pass from one edge to another all the time, and none of them may be lost.
#[test]
fn hunting_for_a_hole() {
    for (washer, clearance) in [(false, 0.1), (true, 0.1), (false, -0.05), (true, -0.05)] {
        for k in 0..15 {
            let mut seed = 1000 + k as u64;
            let mut random = |range: f64| {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                range * ((seed >> 33) as f64 / (1_u64 << 30) as f64 - 1.0)
            };
            let (r, n) = (8.0, segments(8.0, 0.01));
            let hole = |h: f32| vec![plate_with_hole(1.5 * r, r + clearance, 0.0, h, n)];
            let pin = || vec![cylinder(r, 0.0, 40.0, n)];
            let mut sim = Sim::default();
            let (base, tool) = if washer { (pin(), hole(4.0)) } else { (hole(16.0), pin()) };
            let base = sim.drop_body(base, Mass::Density(7800.0), [0.0; 2], 0.0).unwrap();
            sim.set_fixed(base, true);
            let tool = sim.drop_body(tool, Mass::Density(7800.0), [0.0; 2], 3.0).unwrap();
            let start = position(&sim, tool);
            let tilt = DQuat::from_scaled_axis(D3::new(random(0.08), random(0.08), random(3.0)));
            sim.set_pose(tool, start + D3::Z, tilt);
            sim.grab(tool, V3::ZERO);
            sim.grip(k % 3 > 0);
            for step in 0..600 {
                if step % 60 == 0 {
                    sim.move_grab(start + D3::new(random(2.4), random(2.4), -6.0 + random(4.0)));
                }
                sim.step();
                if step % 4 == 0 {
                    let depth = overlap(&sim, base, tool).max(overlap(&sim, tool, base));
                    assert!(depth < 0.1, "washer {washer}, {clearance}, {k}, step {step}: {depth}");
                }
            }
        }
    }
}

/// Two mates that can only be satisfied together by an interference must not hide it, whatever the order is.
#[test]
fn oversized_pin_is_reported() {
    for coplanar_first in [false, true] {
        let mut sim = Sim::default();
        let plate =
            sim.drop_body(vec![plate_with_hole(20.0, 2.0, 0.0, 8.0, 48)], PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(plate, true);
        let pin = vec![cylinder(2.1, 0.0, 6.0, 48), cylinder(4.0, 6.0, 8.0, 48)];
        let pin = sim.drop_body(pin, PLASTIC, [40.0, 0.0], 0.0).unwrap();
        let faces =
            (feature(plate, V3::new(10.0, 0.0, 4.0), V3::Z), feature(pin, V3::new(3.0, 0.0, 2.0), -V3::Z));
        let axes = (axis(plate, V3::ZERO, V3::Z), axis(pin, V3::ZERO, V3::Z));
        for coplanar in [coplanar_first, !coplanar_first] {
            let (kind, (a, b)) =
                if coplanar { (MateKind::Coplanar, faces) } else { (MateKind::Coaxial, axes) };
            sim.add_mate(kind, a, b).unwrap();
            run(&mut sim, 1.0);
        }
        assert!(!sim.unsatisfied_mates().is_empty(), "coplanar first: {coplanar_first}");
    }
}

/// The opposite sides of thin parts are close to each other, but they are not in contact.
#[test]
fn thin_plates_stack() {
    for thickness in [0.05_f32, 0.2] {
        for lift in [0.4, 5.0, 50.0] {
            let mut sim = Sim::default();
            let plate = || block(10.0, 10.0, thickness);
            let ids = [0.0, lift].map(|z| sim.drop_body(plate(), PLASTIC, [0.0; 2], z).unwrap());
            run(&mut sim, 1.0);
            let [a, b] = ids.map(|id| position(&sim, id).z / thickness as f64);
            assert!((a - 0.5).abs() < 0.05 && (b - 1.5).abs() < 0.05, "{thickness}, {lift}: {a}, {b}");
        }
    }
}

/// A flipped mate may have no solution above the ground.
#[test]
fn flip_stays_above_ground() {
    let mut sim = Sim::default();
    let plate = sim.drop_body(block(30.0, 30.0, 2.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(plate, true);
    let cube = sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [40.0, 0.0], 0.0).unwrap();
    let (a, b) = (feature(plate, V3::Z, V3::Z), feature(cube, V3::Z * 5.0, V3::Z));
    let mate = sim.add_mate(MateKind::Coplanar, a, b).unwrap();
    run(&mut sim, 0.5);
    sim.flip_mate(mate);
    for _ in 0..480 {
        sim.step();
        assert!(position(&sim, cube).z > 4.9, "{}", position(&sim, cube));
    }
}

/// The corners of these solids are made of the same faces, unlike those of several boxes put together.
#[test]
fn concave_corners_hold() {
    let mut seed = 3_u64;
    let mut random = |range: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        range * ((seed >> 33) as f64 / (1_u64 << 30) as f64 - 1.0)
    };
    // The solids must not be inside out.
    let vee = extrude(&[[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [0.0, 0.0], [-1.0, 1.0]], 1.0);
    for (part, p) in [(vee, V3::new(0.0, 0.0, -0.5)), (tray(2.0, 1.0, 1.0), V3::new(0.0, 0.0, -0.5))] {
        assert!(CollisionMesh::new(&[part]).contains(p));
    }
    // A square bar in a V-block, on its edge.
    for degrees in [90.0_f32, 100.0, 120.0] {
        let slope = (degrees / 2.0).to_radians().tan().recip();
        let profile =
            [[-30.0, -25.0], [30.0, -25.0], [30.0, 30.0 * slope], [0.0, 0.0], [-30.0, 30.0 * slope]];
        for k in 0..20 {
            let mut sim = Sim::default();
            let vee = sim.drop_body(vec![extrude(&profile, 60.0)], PLASTIC, [0.0; 2], 0.0).unwrap();
            sim.set_fixed(vee, true);
            let bottom = sim.body(vee).unwrap().point(sim.body(vee).unwrap().origin).z;
            let bar = sim.drop_body(block(10.0, 40.0, 10.0), PLASTIC, [0.0; 2], 60.0).unwrap();
            let turn = DQuat::from_rotation_y(std::f64::consts::FRAC_PI_4 + random(0.1));
            let turn = DQuat::from_rotation_z(random(0.05)) * turn * DQuat::from_rotation_x(random(0.05));
            sim.set_pose(bar, D3::new(random(3.0), 0.0, bottom + 40.0 + random(5.0)), turn);
            run(&mut sim, 2.0);
            let depth = overlap(&sim, vee, bar).max(overlap(&sim, bar, vee));
            assert!(depth < 0.05, "{degrees}, {k}: {depth} at {}", position(&sim, bar) - D3::Z * bottom);
        }
    }
    // A pointed punch in the corner of a tray, which is either milled or put together from boxes.
    for milled in [true, false] {
        for k in 0..20 {
            let tray = if milled {
                vec![tray(30.0, 5.0, 20.0)]
            } else {
                enclosure(V3::new(60.0, 60.0, 20.0), 5.0, 0.0)
            };
            let mut sim = Sim::default();
            let tray = sim.drop_body(tray, PLASTIC, [0.0; 2], 0.0).unwrap();
            sim.set_fixed(tray, true);
            let mut punch = cylinder(3.0, 0.0, 40.0, 24);
            punch.verts.iter_mut().filter(|v| v.z < 1.0).for_each(|v| *v *= V3::new(0.01, 0.01, 1.0));
            let punch = sim.drop_body(vec![punch], PLASTIC, [0.0; 2], 30.0).unwrap();
            let start = D3::new(25.0 + random(1.0), 25.0 + random(1.0), 30.0);
            sim.set_pose(punch, start, DQuat::from_scaled_axis(D3::new(random(0.1), random(0.1), 0.0)));
            sim.grab(punch, V3::ZERO);
            sim.grip(true);
            for step in 0..480 {
                if step % 60 == 0 {
                    sim.move_grab(D3::new(27.0 + random(2.0), 27.0 + random(2.0), 24.0 + random(1.5)));
                }
                sim.step();
            }
            let depth = overlap(&sim, tray, punch).max(overlap(&sim, punch, tray));
            assert!(depth < 0.1, "milled {milled}, {k}: {depth} at {}", position(&sim, punch));
        }
    }
}

/// A square tray with the given half-width of the cavity, thickness of the walls, and depth.
fn tray(half: f32, wall: f32, depth: f32) -> Part {
    let ring = |r: f32, z: f32| [[-r, -r], [r, -r], [r, r], [-r, r]].map(|[x, y]| V3::new(x, y, z));
    let outer = half + wall;
    let rings = [ring(outer, -wall), ring(outer, depth), ring(half, depth), ring(half, 0.0)];
    let mut part = Part { verts: rings.concat(), ..Part::default() };
    for level in 0..3 {
        for i in 0..4 {
            let [a, b] = [4 * level + i, 4 * level + (i + 1) % 4];
            part.tris.extend([[a, b, b + 4], [a, b + 4, a + 4]]);
            part.faces.extend([if level == 1 { 50 } else { a }; 2]);
        }
    }
    part.tris.extend([[0, 2, 1], [0, 3, 2], [12, 13, 14], [12, 14, 15]]);
    part.faces.extend([60, 60, 61, 61]);
    part
}

/// An overlap that is there by design at one place does not justify another one elsewhere.
#[test]
fn initial_overlap_does_not_hide_interference() {
    let mut sim = Sim::default();
    let base = vec![
        cuboid(V3::new(-40.0, -20.0, 0.0), V3::new(40.0, 20.0, 5.0)),
        cuboid(V3::new(-30.0, -5.0, 5.0), V3::new(-20.0, 5.0, 11.0)),
        cuboid(V3::new(20.0, -5.0, 5.0), V3::new(30.0, 5.0, 9.0)),
    ];
    let base = sim.drop_body(base, PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(base, true);
    let origin = sim.body(base).unwrap().origin;
    let lid = sim.drop_body(block(70.0, 30.0, 4.0), PLASTIC, [0.0; 2], 30.0).unwrap();
    sim.set_pose(lid, D3::new(0.0, 0.0, 11.0 + 2.0 - 0.05), DQuat::IDENTITY);
    let flat = feature(base, origin + V3::new(0.0, 15.0, 5.0), V3::Z);
    let mate = sim.add_mate(MateKind::Coplanar, flat, feature(lid, -V3::Z * 2.0, -V3::Z)).unwrap();
    run(&mut sim, 2.0);
    assert!(position(&sim, lid).z > 11.0, "{}", position(&sim, lid));
    assert_eq!(sim.unsatisfied_mates(), [mate]);
}

/// The axis is too close to the ground.
#[test]
fn coaxial_stays_above_ground() {
    let mut sim = Sim::default();
    let mut rod = cylinder(2.0, 0.0, 30.0, 32);
    rod.verts.iter_mut().for_each(|v| *v = V3::new(v.x, -v.z, v.y));
    let base = sim.drop_body(vec![rod], PLASTIC, [0.0; 2], 3.0).unwrap();
    sim.set_fixed(base, true);
    let part = sim.drop_body(block(40.0, 40.0, 10.0), PLASTIC, [60.0, 0.0], 0.0).unwrap();
    let mate =
        sim.add_mate(MateKind::Coaxial, axis(base, V3::ZERO, V3::Y), axis(part, V3::ZERO, V3::Z)).unwrap();
    for _ in 0..720 {
        sim.step();
        let b = sim.body(part).unwrap();
        let lowest = b.mesh.verts.iter().map(|&v| b.point(v).z).fold(f64::INFINITY, f64::min);
        assert!(lowest > -0.1, "{lowest}");
    }
    assert_eq!(sim.unsatisfied_mates(), [mate]);
}

/// The clearance of the holes must not exceed the accuracy that the user has asked for.
#[test]
fn fine_mesh_reveals_interference() {
    for (radius, passes) in [(1.0015_f32, false), (0.9985, true)] {
        let mut sim = Sim::default();
        let n = segments(1.0, 0.0001);
        let plate =
            sim.drop_body(vec![plate_with_hole(5.0, 1.0, 0.0, 3.0, n)], PLASTIC, [0.0; 2], 20.0).unwrap();
        sim.set_fixed(plate, true);
        let pin = sim.drop_body(vec![cylinder(radius, 0.0, 10.0, n)], PLASTIC, [0.0; 2], 0.5).unwrap();
        run(&mut sim, 1.0);
        assert_eq!(position(&sim, pin).z < 20.0, passes, "{radius}: {}", position(&sim, pin));
    }
}

/// What does not move has no contacts.
#[test]
fn fixed_bodies_have_no_contacts() {
    let mut sim = Sim::default();
    let cube = sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    run(&mut sim, 1.0);
    assert!(!sim.contacts().is_empty());
    sim.set_fixed(cube, true);
    assert!(sim.contacts().is_empty());
}

/// Whatever is held by a mate stops by itself, and does not start moving either.
#[test]
fn mated_parts_stop() {
    // A shaft in a horizontal hole, a lid at a distance from the base, and a hinge that turns horizontally.
    for (kind, axis_of_mate, velocity, spin) in [
        (MateKind::Coaxial, V3::X, D3::X * 244.0, D3::X * 5.0),
        (MateKind::Coplanar, V3::Z, D3::new(30.0, 20.0, 0.0), D3::Z * 1.5),
        (MateKind::Coaxial, V3::Z, D3::ZERO, D3::Z * 10.0),
    ] {
        let mut sim = Sim::default();
        let base = sim.drop_body(block(20.0, 20.0, 20.0), PLASTIC, [0.0; 2], 50.0).unwrap();
        sim.set_fixed(base, true);
        let part = sim.drop_body(block(40.0, 10.0, 10.0), PLASTIC, [0.0, 0.0], 40.0).unwrap();
        let (a, b) = (feature(base, V3::ZERO, axis_of_mate), feature(part, V3::ZERO, axis_of_mate));
        let mate = match kind {
            MateKind::Coplanar => sim.add_mate(kind, a, b).unwrap(),
            _ => sim.add_mate(kind, Feature { facing: false, ..a }, Feature { facing: false, ..b }).unwrap(),
        };
        if kind == MateKind::Coplanar {
            sim.set_mate_distance(mate, 50.0);
        }
        run(&mut sim, 0.5);
        let mut state = sim.state(part).unwrap();
        (state.velocity, state.spin) = (velocity, spin);
        let start = state.pose.0;
        sim.set_state(part, state);
        run(&mut sim, 8.0);
        assert!(sim.is_idle(), "{kind:?} {axis_of_mate}: {:?}", sim.state(part));
        if axis_of_mate != V3::Z || kind == MateKind::Coplanar {
            let distance = position(&sim, part).distance(start);
            assert!(distance < 300.0, "{kind:?}: {distance}");
        }
    }
}

/// The parts that only touch each other do not overlap.
#[test]
fn touching_is_not_overlapping() {
    use gerasim_core::contact::{Pose, intersect};
    let plate = CollisionMesh::new(&block(100.0, 100.0, 5.0));
    let rod = CollisionMesh::new(&[cylinder(3.0, -40.0, 40.0, 48)]);
    for (depth, expected) in [(-0.001_f32, false), (0.0003, false), (0.001, false), (0.1, true)] {
        for k in 0..200 {
            // The rod leans on the edge of the plate.
            let tilt = 0.01 + 0.004 * k as f32;
            let rotation = glam::Quat::from_rotation_z(0.013 * k as f32)
                * glam::Quat::from_rotation_y(std::f32::consts::FRAC_PI_2 + tilt);
            let along = rotation * V3::Z;
            // It has to go down outside of the plate.
            if along.x < 0.3 {
                continue;
            }
            // Perpendicular to both the rod and the edge.
            let up = along.cross(V3::Y).normalize();
            let up = up * up.z.signum();
            let translation = V3::new(50.0, 0.0, 2.5) + up * (3.0 - depth) + along * 5.0;
            let found = intersect(&plate, &rod, &Pose { rotation, translation });
            assert_eq!(found, expected, "{depth}, {k}");
        }
    }
}

/// The direction of an axis is arbitrary, so it must not prevent the next mate from being satisfied.
#[test]
fn bolt_standing_on_its_head() {
    let mut sim = Sim::default();
    let plate =
        sim.drop_body(vec![plate_with_hole(20.0, 2.6, 0.0, 6.0, 48)], PLASTIC, [0.0; 2], 30.0).unwrap();
    sim.set_fixed(plate, true);
    let bolt = vec![cylinder(4.5, 0.0, 4.0, 48), cylinder(2.5, 4.0, 20.0, 48)];
    let bolt = sim.drop_body(bolt, PLASTIC, [50.0, 0.0], 0.0).unwrap();
    run(&mut sim, 0.6);
    let shank = axis(bolt, V3::Z * 3.0, V3::Z);
    sim.add_mate(MateKind::Coaxial, axis(plate, V3::ZERO, V3::Z), shank).unwrap();
    run(&mut sim, 0.5);
    let (top, seat) = (V3::new(10.0, 0.0, 3.0), V3::new(3.5, 0.0, -6.0));
    sim.add_mate(MateKind::Coplanar, feature(plate, top, V3::Z), feature(bolt, seat, V3::Z)).unwrap();
    run(&mut sim, 1.0);
    let p = position(&sim, bolt);
    assert!(sim.unsatisfied_mates().is_empty(), "{:?} at {p}", sim.unsatisfied_mates());
    // The head is on top of the plate.
    assert!(p.truncate().length() < 0.01 && (p.z - 30.0).abs() < 0.05, "{p}");
}

/// The bosses begin in the very plane where the lid is going to be.
#[test]
fn flush_bosses_are_obstacles() {
    let mut sim = Sim::default();
    let mut base = vec![cuboid(V3::new(-50.0, -40.0, 0.0), V3::new(50.0, 40.0, 4.0))];
    for k in 0..40 {
        let p = V3::new(-45.0 + 12.0 * (k % 8) as f32, -30.0 + 14.0 * (k / 8) as f32, 4.0);
        base.push(cuboid(p, p + V3::new(3.0, 3.0, 2.0)));
    }
    let base = sim.drop_body(base, PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(base, true);
    let origin = sim.body(base).unwrap().origin;
    let top = |x: f32, y: f32| feature(base, origin + V3::new(x, y, 4.0), V3::Z);
    // One of the lids covers a boss, and the other one fits between them.
    for (size, x, expected) in [(8.0, -43.5, false), (6.0, -37.5, true)] {
        let lid = sim.drop_body(block(size, size, 5.0), PLASTIC, [x, -28.5], 20.0).unwrap();
        let mate =
            sim.add_mate(MateKind::Coplanar, top(0.0, 0.0), feature(lid, -V3::Z * 2.5, -V3::Z)).unwrap();
        run(&mut sim, 1.0);
        assert_eq!(!sim.unsatisfied_mates().contains(&mate), expected, "{size}: {}", position(&sim, lid));
        sim.remove_body(lid);
    }
}

/// The hand accelerates a part so quickly that it could pass through something thin in a single step.
#[test]
fn hand_does_not_tunnel() {
    for k in 0..40 {
        let mut sim = Sim::default();
        let post = sim.drop_body(block(0.5, 0.5, 20.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(post, true);
        let pin = sim.drop_body(block(0.5, 0.5, 20.0), PLASTIC, [5.0, 0.0], 0.0).unwrap();
        let angle = 0.7 + 0.004 * k as f64;
        let away = D3::new(angle.cos(), angle.sin(), 0.0);
        let start = D3::new(0.0, 0.0, 12.0) - away * (0.72 + 0.002 * k as f64);
        sim.set_pose(pin, start, DQuat::IDENTITY);
        sim.grab(pin, V3::ZERO);
        sim.grip(true);
        run(&mut sim, 0.1);
        sim.move_grab(start + away * 10.0);
        let mut previous = position(&sim, pin);
        for _ in 0..60 {
            sim.step();
            // It may go around the post, but not through it.
            let now = position(&sim, pin);
            for i in 0..=20 {
                let p = previous.lerp(now, i as f64 / 20.0);
                assert!(p.x.abs().max(p.y.abs()) > 0.45, "{k}: {previous} to {now}");
            }
            previous = now;
        }
    }
}

/// Something round in a hole that is slightly larger does not wobble forever.
#[test]
fn clearances_calm_down() {
    for (radius, gap, segments) in [(5.0, 0.5, 400), (20.0, 0.5, 200), (28.0, 0.1, 600)] {
        let mut sim = Sim::default();
        let plate = vec![plate_with_hole(50.0, radius + gap, -3.0, 3.0, segments)];
        let plate = sim.drop_body(plate, PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(plate, true);
        let (center, turn) = (D3::Z * 100.0, DQuat::from_rotation_x(std::f64::consts::FRAC_PI_2));
        sim.set_pose(plate, center, turn);
        let shaft = vec![cylinder(radius, -10.0, 10.0, segments)];
        let shaft = sim.drop_body(shaft, PLASTIC, [200.0, 0.0], 0.0).unwrap();
        sim.set_pose(shaft, center + D3::new(0.6, 0.0, -0.7) * gap as f64, turn);
        run(&mut sim, 1.5);
        let shift = position(&sim, shaft) - center;
        assert!((shift.length() - gap as f64).abs() < 0.02, "{radius}, {gap}: {shift}");
        assert!(sim.is_idle(), "{radius}, {gap}: {}", sim.body(shaft).unwrap().velocity);
    }
}

/// The parts of a mechanism with loose pins do not swing forever.
#[test]
fn levers_calm_down() {
    let along_y = |p: Part| Part { verts: p.verts.iter().map(|v| V3::new(v.x, -v.z, v.y)).collect(), ..p };
    let (radius, gap) = (1.5_f32, 0.5_f32);
    for (deviation, length) in [(0.005_f32, 60.0_f32), (0.01, 15.0), (0.05, 15.0)] {
        let n = segments(radius, deviation);
        let mut sim = Sim::default();
        let pin = vec![along_y(cylinder(radius, -10.0, 10.0, n))];
        let pin = sim.drop_body(pin, PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(pin, true);
        sim.set_pose(pin, D3::Z * 200.0, DQuat::IDENTITY);
        let hub = along_y(plate_with_hole(radius + 3.0, radius + gap, -4.0, 4.0, n));
        let bar = cuboid(V3::new(-2.0, -4.0, -radius - length), V3::new(2.0, 4.0, -radius - 1.5));
        let lever = sim.drop_body(vec![hub, bar], PLASTIC, [0.0; 2], 0.0).unwrap();
        let turn = DQuat::from_rotation_y(20.0_f64.to_radians());
        let origin = sim.body(lever).unwrap().origin.as_dvec3();
        sim.set_pose(lever, D3::Z * (200.0 - gap as f64) - turn * origin, turn);
        run(&mut sim, 6.0);
        assert!(sim.is_idle(), "{deviation}, {length}");
    }
}

/// Both a lever and its pin are loose.
#[test]
fn hinges_calm_down() {
    let along_y = |p: Part| Part { verts: p.verts.iter().map(|v| V3::new(v.x, -v.z, v.y)).collect(), ..p };
    for (gap, deviation) in [(0.1_f32, 0.01_f32), (0.05, 0.01), (0.2, 0.002)] {
        let n = segments(2.0, deviation);
        let mut sim = Sim::default();
        let knuckle = |a, b| along_y(plate_with_hole(4.0, 2.0, a, b, n));
        let head = |a, b| along_y(cylinder(3.0, a, b, 32));
        let mut add = |parts: Vec<Part>| {
            let id = sim.drop_body(parts, PLASTIC, [0.0; 2], 0.0).unwrap();
            let center = -sim.body(id).unwrap().origin.as_dvec3();
            sim.set_pose(id, D3::Z * 50.0 + center, DQuat::IDENTITY);
            id
        };
        let base = add(vec![knuckle(-15.0, -5.2), knuckle(5.2, 15.0)]);
        add(vec![along_y(cylinder(2.0 - gap, -16.0, 16.0, n)), head(-17.0, -16.0), head(16.0, 17.0)]);
        add(vec![knuckle(-5.0, 5.0), cuboid(V3::new(4.0, -5.0, -1.0), V3::new(40.0, 5.0, 1.0))]);
        sim.set_fixed(base, true);
        run(&mut sim, 8.0);
        assert!(sim.is_idle(), "{gap}, {deviation}");
    }
}

/// The facets of small round parts are narrower than what the parts pass during a step.
#[test]
fn round_parts_do_not_jump_over_edges() {
    let along_x = |p: Part| Part { verts: p.verts.iter().map(|v| V3::new(v.z, v.y, -v.x)).collect(), ..p };
    let mut failed = vec![];
    for k in 0..400 {
        let overlap = 0.05 + 0.3 * (k as f64 * 0.618).fract();
        let mut sim = Sim::default();
        let base = sim.drop_body(block(4.0, 4.0, 4.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let bar = sim.drop_body(vec![along_x(cylinder(0.4, -3.0, 3.0, 64))], PLASTIC, [0.0; 2], 0.0);
        let bar = bar.unwrap();
        // It falls next to the block, but not far enough from it.
        let start = D3::new(0.3, 2.0 + 0.4 - overlap, 10.0 + 30.0 * (k as f64 * 0.414).fract());
        let (pose, velocity) = ((start, DQuat::IDENTITY), D3::Z * -600.0);
        sim.set_state(bar, State { pose, past: pose, velocity, spin: D3::ZERO, last: (velocity, D3::ZERO) });
        for _ in 0..120 {
            sim.step();
            // The distance from the axis of the bar to the block.
            let p = position(&sim, bar) - position(&sim, base);
            let gap = D3::new(0.0, (p.y.abs() - 2.0).max(0.0), (p.z.abs() - 2.0).max(0.0)).length();
            if gap < 0.3 {
                failed.push((k, gap));
                break;
            }
        }
    }
    assert!(failed.is_empty(), "{failed:.2?}");
}

/// How deep the edges of the first body are inside of the second one, roughly.
fn depth(sim: &Sim, a: BodyId, b: BodyId) -> f32 {
    let (a, b) = (sim.body(a).unwrap(), sim.body(b).unwrap());
    let to_b = |p: V3| (b.rotation.conjugate() * (a.point(p) - b.position)).as_vec3();
    let points = a.mesh.edges.iter().flat_map(|e| (0..=8).map(|i| e.a.lerp(e.b, i as f32 / 8.0)));
    let deeper = |p: V3, depth: f32| b.mesh.contains(p) && !b.mesh.is_near(p, depth);
    let steps = [0.002, 0.005, 0.01, 0.03, 0.05, 0.1, 0.2];
    points.map(to_b).fold(0.0, |worst, p| {
        steps.into_iter().filter(|d| *d > worst).take_while(|d| deeper(p, *d)).last().unwrap_or(worst)
    })
}

/// What slides along one of the sides of a groove must notice the other side in time.
#[test]
fn sliding_parts_stop_in_corners() {
    let top = 4.0 + 8.0 / 3.0_f32.sqrt();
    let profile = [[20.0, 0.0], [20.0, top], [8.0, top], [0.0, 4.0], [-8.0, top], [-20.0, top], [-20.0, 0.0]];
    let mut worst = 0.0_f32;
    for k in 0..60 {
        let mut sim = Sim::default();
        let base = sim.drop_body(vec![extrude(&profile, 20.0)], PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let cube = sim.drop_body(block(12.0, 12.0, 12.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        let turn = DQuat::from_rotation_y(std::f64::consts::FRAC_PI_4);
        let [x, y] = [k as f64 * 0.618, k as f64 * 0.414].map(|t| t.fract() * 2.0 - 1.0);
        sim.set_pose(cube, D3::new(6.0 * x, 4.0 + 12.0 * y, 30.0), turn);
        for _ in 0..240 {
            sim.step();
            worst = worst.max(depth(&sim, cube, base));
        }
    }
    assert!(worst < 0.05, "{worst}");
}

/// The same if the sides are separate solids, so that a part of the floor is hidden under the ramp.
#[test]
fn sliding_parts_stop_in_corners_between_solids() {
    let mut worst = 0.0_f32;
    for k in 0..60 {
        let floor = cuboid(V3::new(-30.0, -15.0, 0.0), V3::new(30.0, 15.0, 4.0));
        let ramp = extrude(&[[0.0, 4.0], [15.0, 4.0], [30.0, 4.0], [30.0, 34.0]], 30.0);
        let mut sim = Sim::default();
        let base = sim.drop_body(vec![floor, ramp], PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let cube = sim.drop_body(block(6.0, 6.0, 6.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        let turn = DQuat::from_rotation_y(-std::f64::consts::FRAC_PI_4);
        let base_body = sim.body(base).unwrap();
        let corner = base_body.point(base_body.origin) + D3::Z * 4.0;
        let along = 5.0 + 20.0 * (k as f64 * 0.618).fract();
        sim.set_pose(cube, corner + turn * D3::new(along, 0.0, 3.001), turn);
        for _ in 0..100 {
            sim.step();
            worst = worst.max(depth(&sim, cube, base));
        }
    }
    assert!(worst < 0.05, "{worst}");
}

/// Parts that tumble over a post do not sink into it, since the normals of the contacts turn with the parts.
#[test]
fn tumbling_parts_do_not_sink() {
    let mut failed = vec![];
    for k in 0..2000 {
        let mut worst = 0.0_f32;
        let mut seed = 1000 + k as u64;
        let mut random = |range: f64| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            range * ((seed >> 33) as f64 / (1_u64 << 30) as f64 - 1.0)
        };
        let scale = [1.0, 5.0][k % 2];
        let mut sim = Sim::default();
        let mut size = || (scale * (4.0 + random(2.0))) as f32;
        let mut parts = [block(size(), size(), 1.5), block(1.0, 1.0, 10.0)];
        // The one that moves may be the first or the second one of the pair.
        let order = [[0, 1], [1, 0]][k / 2 % 2];
        let mut ids = [0; 2];
        for i in order {
            ids[i] = sim.drop_body(std::mem::take(&mut parts[i]), PLASTIC, [0.0; 2], 0.0).unwrap();
        }
        let [plate, post] = ids;
        sim.set_pose(post, D3::Z * 60.0, DQuat::IDENTITY);
        sim.set_fixed(post, true);
        let start = D3::new(random(2.0), random(2.0), 60.0 + 5.0 + 1.0 + 5.0 * scale);
        let turn = DQuat::from_scaled_axis(D3::new(random(3.0), random(3.0), random(3.0)));
        let spin = D3::new(random(1.0), random(1.0), random(1.0)) * 40.0 / scale;
        let pose = (start, turn);
        sim.set_state(plate, State { pose, past: pose, velocity: D3::ZERO, spin, last: (D3::ZERO, spin) });
        for _ in 0..60 {
            sim.step();
            worst = worst.max(depth(&sim, plate, post).max(depth(&sim, post, plate)));
        }
        if worst >= 0.01 {
            failed.push((k, worst));
        }
    }
    assert!(failed.is_empty(), "{failed:.3?}");
}

/// The ground must be noticed in time by something thin that turns quickly after the first impact.
#[test]
fn thin_parts_do_not_sink_into_the_ground() {
    let mut worst = 0.0_f64;
    for k in 0..400 {
        let mut sim = Sim::default();
        let id = sim.drop_body(block(5.0, 5.0, 0.2), PLASTIC, [0.0; 2], 0.0).unwrap();
        let random = |x: f64| (k as f64 * x).fract();
        let axis = DQuat::from_rotation_z(std::f64::consts::TAU * random(0.618)) * D3::X;
        let turn = DQuat::from_axis_angle(axis, 0.1 + 1.4 * random(0.414));
        sim.set_pose(id, D3::Z * (8.0 + 10.0 * random(0.732)), turn);
        for _ in 0..60 {
            sim.step();
            let body = sim.body(id).unwrap();
            let low = body.mesh.verts.iter().map(|v| body.point(*v).z).fold(f64::INFINITY, f64::min);
            worst = worst.max(-low);
        }
    }
    // The impacts are not quite accurate, but it does not get below the ground entirely.
    assert!(worst < 0.15, "{worst}");
}

/// What fits into an opening does not get wedged at the bevel of its edge.
#[test]
fn parts_fall_through_tight_openings() {
    let mut stuck = vec![];
    for k in 0..400 {
        let random = |x: f64| (k as f64 * x).fract();
        let (gap, bevel) = (0.003 + 0.04 * random(0.732), [0.5, 2.0][k % 2]);
        let profile = [[-10.0, 0.0], [0.0, 0.0], [0.0, 15.0 - bevel], [-bevel, 15.0], [-10.0, 15.0]];
        let width = 6.0 + 2.0 * gap as f32;
        let wall = cuboid(V3::new(width, -10.0, 0.0), V3::new(width + 5.0, 10.0, 15.0));
        let mut sim = Sim::default();
        let base = sim.drop_body(vec![extrude(&profile, 20.0), wall], PLASTIC, [0.0; 2], 30.0).unwrap();
        sim.set_fixed(base, true);
        let part = sim.drop_body(block(6.0, 12.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        let base = sim.body(base).unwrap();
        let origin = base.point(base.origin);
        let at = origin + D3::new(3.0 + gap, 0.0, 17.6 + 20.0 * random(0.618));
        sim.set_pose(part, at, DQuat::IDENTITY);
        run(&mut sim, 0.16);
        let height = position(&sim, part).z - origin.z;
        if height > 0.0 {
            stuck.push((k, gap, height));
        }
    }
    assert!(stuck.is_empty(), "{stuck:.3?}");
}

/// The normal between edges that are almost parallel may turn a lot although the edges themselves hardly move.
#[test]
fn almost_parallel_edges_do_not_push() {
    for spin in [-0.3, 0.3] {
        let mut sim = Sim::default();
        let rail = |sim: &mut Sim| sim.drop_body(block(10.0, 10.0, 8.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        let [fixed, moving] = [rail(&mut sim), rail(&mut sim)];
        let turn = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_4);
        sim.set_pose(fixed, D3::Z * 40.0, turn);
        sim.set_fixed(fixed, true);
        // The edges face each other, and the gap between them is larger than what the ends move by.
        let position = D3::new(10.0 * 2.0_f64.sqrt() + 0.04, 0.0, 40.0);
        let pose = (position, DQuat::from_rotation_x(0.001) * turn);
        let (velocity, spin) = (D3::Y * 200.0, D3::Y * spin);
        sim.set_state(moving, State { pose, past: pose, velocity, spin, last: (velocity, spin) });
        sim.step();
        let speed = sim.body(moving).unwrap().velocity.x;
        // They pass so close to each other that they may touch, but not more than that.
        assert!(speed.abs() < 40.0, "{speed}");
    }
}

/// Neither the number of the bodies nor how the steps are divided affects how fast they fall.
#[test]
fn many_bodies_fall_freely() {
    let mut sim = Sim::default();
    let wall = sim.drop_body(block(5.0, 200.0, 400.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(wall, true);
    // The tray falls right next to the wall, so the steps have to be divided more and more.
    let tray = sim.drop_body(block(110.0, 110.0, 4.0), PLASTIC, [57.53, 0.0], 0.0).unwrap();
    sim.set_pose(tray, D3::new(57.53, 0.0, 390.0), DQuat::IDENTITY);
    for k in 0..110 {
        let id = sim.drop_body(block(6.0, 6.0, 6.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        let at = D3::new(12.0 + 9.0 * (k % 11) as f64, -45.0 + 9.0 * (k / 11) as f64, 390.0 + 5.0);
        sim.set_pose(id, at, DQuat::IDENTITY);
    }
    for k in 1..=48 {
        sim.step();
        let (speed, expected) = (-sim.body(tray).unwrap().velocity.z, 9806.65 * k as f64 / RATE);
        // There is a little resistance.
        assert!(speed > 0.98 * expected && speed < 1.001 * expected, "{k}: {speed}, {expected}");
    }
}

/// The impact of something heavy must not push a light shim into it.
#[test]
fn heavy_part_lands_on_a_shim() {
    for lift in [0.05, 0.145, 1.0, 20.0] {
        let mut sim = Sim::default();
        let shim = sim.drop_body(block(10.0, 10.0, 0.1), PLASTIC, [0.0; 2], 0.0).unwrap();
        run(&mut sim, 0.1);
        let cube = sim.drop_body(block(50.0, 50.0, 50.0), Mass::Total(1000.0), [0.0; 2], 0.0).unwrap();
        sim.set_pose(cube, D3::Z * (25.1 + lift), DQuat::IDENTITY);
        for k in 0..60 {
            sim.step();
            let gap = position(&sim, cube).z - 25.0 - position(&sim, shim).z - 0.05;
            assert!(gap > -0.004, "{lift}, {k}: {gap}");
        }
    }
}

/// What is next to a thin wall does not hang on whatever is behind it.
#[test]
fn thin_walls_do_not_support_from_behind() {
    // The flange is behind the wall.
    let profile = [
        [0.0, 0.0],
        [0.1, 0.0],
        [0.1, 10.0],
        [8.0, 10.0],
        [8.0, 10.1],
        [0.1, 10.1],
        [0.1, 20.0],
        [0.0, 20.0],
    ];
    let mut sim = Sim::default();
    let bracket = sim.drop_body(vec![extrude(&profile, 20.0)], PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(bracket, true);
    let (center, half) = sim.body(bracket).unwrap().mesh.bounds();
    let low = position(&sim, bracket) + (center - half).as_dvec3();
    let blade = sim.drop_body(block(0.08, 10.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(bracket, false);
    let lifted = position(&sim, bracket) + D3::Z * 40.0;
    sim.set_pose(bracket, lifted, DQuat::IDENTITY);
    sim.set_fixed(bracket, true);
    // The lower edge starts above the flange.
    let at = D3::new(low.x - 0.02 - 0.04, position(&sim, bracket).y, low.z + 40.0 + 10.1 + 1.0 + 2.5);
    sim.set_pose(blade, at, DQuat::IDENTITY);
    let start = position(&sim, blade).z;
    run(&mut sim, 0.08);
    let fallen = start - position(&sim, blade).z;
    assert!(fallen > 0.9 * 0.5 * 9806.65 * 0.08 * 0.08, "{fallen}");
}

/// A body may consist of several solids; the faces between them are not there.
#[test]
fn seams_do_not_stop_what_lands() {
    let blocks = || {
        vec![
            cuboid(V3::new(-20.0, -20.0, 0.0), V3::new(0.0, 20.0, 10.0)),
            cuboid(V3::new(0.0, -20.0, 0.0), V3::new(20.0, 20.0, 10.0)),
        ]
    };
    for k in 0..60 {
        let mut sim = Sim::default();
        let base = sim.drop_body(blocks(), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let plate = sim.drop_body(block(6.0, 6.0, 1.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        let turn = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_4);
        let ahead = 3.0 * 2.0_f64.sqrt() + 0.2 * (k as f64 * 0.618).fract();
        let above = 0.01 + 0.1 * (k as f64 * 0.414).fract();
        let pose = (D3::new(-ahead, 0.0, 10.5 + above), turn);
        let velocity = D3::new(170.0, 0.0, -60.0);
        sim.set_state(
            plate,
            State { pose, past: pose, velocity, spin: D3::ZERO, last: (velocity, D3::ZERO) },
        );
        for _ in 0..6 {
            sim.step();
        }
        // The friction cannot stop it so quickly.
        let speed = sim.body(plate).unwrap().velocity.x;
        assert!(speed > 60.0, "{k}: {speed}");
    }
}

/// An additional mate must not turn over anything else, even if it could be satisfied this way.
#[test]
fn new_mate_respects_undirected_ones() {
    let mut sim = Sim::default();
    let shaft = sim.drop_body(vec![cylinder(3.0, -20.0, 20.0, 48)], PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(shaft, true);
    let gear =
        sim.drop_body(vec![plate_with_hole(15.0, 3.1, -3.0, 3.0, 48)], PLASTIC, [50.0, 0.0], 0.0).unwrap();
    sim.add_mate(MateKind::Coaxial, axis(shaft, V3::ZERO, V3::Z), axis(gear, V3::ZERO, V3::Z)).unwrap();
    run(&mut sim, 1.0);
    let plate = sim.drop_body(block(20.0, 20.0, 4.0), PLASTIC, [100.0, 0.0], 0.0).unwrap();
    run(&mut sim, 0.6);
    let (bottom, top) = (feature(plate, -V3::Z * 2.0, -V3::Z), feature(gear, V3::Z * 3.0, V3::Z));
    sim.add_mate(MateKind::Coplanar, bottom, top).unwrap();
    for _ in 0..720 {
        sim.step();
        for id in [gear, plate] {
            let speed = sim.body(id).unwrap().velocity.length();
            assert!(speed < 700.0, "{id}: {speed}");
        }
    }
    assert!(sim.unsatisfied_mates().is_empty(), "{:?}", sim.unsatisfied_mates());
}

/// A mate that cannot be satisfied neither throws the parts away nor moves them forever.
#[test]
fn impossible_mates_give_up() {
    for k in 0..12 {
        let mut sim = Sim::default();
        let plate = sim.drop_body(block(60.0, 60.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(plate, true);
        let tray =
            sim.drop_body(enclosure(V3::new(50.0, 50.0, 20.0), 3.0, 0.0), PLASTIC, [80.0, 0.0], 0.0).unwrap();
        let bolt = vec![cylinder(3.0, 0.0, 20.0, 32), cylinder(5.0, 20.0, 24.0, 32)];
        let bolt = sim.drop_body(bolt, PLASTIC, [-60.0, 7.0 * k as f64], 0.0).unwrap();
        run(&mut sim, 0.6);
        let end = feature(bolt, -V3::Z * 12.0, -V3::Z);
        sim.add_mate(MateKind::Coplanar, feature(plate, V3::Z * 5.0, V3::Z), end).unwrap();
        run(&mut sim, 0.1 * k as f32);
        let start = position(&sim, bolt);
        // The wall of the tray is perpendicular to the plate up to an error.
        let wall = feature(tray, V3::new(28.0, 0.0, 0.0), V3::X);
        sim.add_mate(MateKind::Coplanar, wall, end).unwrap();
        run(&mut sim, 12.0);
        let distance = position(&sim, bolt).distance(start);
        assert!(distance < 700.0 && sim.is_idle(), "{k}: {distance}");
        assert!(sim.is_idle(), "{k}");
        assert!(!sim.unsatisfied_mates().is_empty(), "{k}");
    }
}

/// The same actions always give exactly the same result.
#[test]
fn repeatable() {
    let result = || {
        let mut sim = Sim::default();
        let tray =
            sim.drop_body(enclosure(V3::new(60.0, 60.0, 10.0), 2.0, 0.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        for k in 0..9 {
            let at = [-18.0 + 18.0 * (k % 3) as f64, -18.0 + 18.0 * (k / 3) as f64];
            sim.drop_body(block(9.0 + k as f32 * 0.3, 8.0, 5.0), PLASTIC, at, 1.0).unwrap();
        }
        run(&mut sim, 0.5);
        sim.grab(tray, V3::new(5.0, 0.0, 6.0));
        sim.move_grab(D3::new(20.0, 10.0, 60.0));
        run(&mut sim, 1.0);
        sim.bodies().map(|id| position(&sim, id)).collect::<Vec<_>>()
    };
    let first = result();
    assert!((0..5).all(|_| result() == first));
    // The number of the threads does not matter either.
    gerasim_core::pool::spawn(3);
    assert!((0..5).all(|_| result() == first));
}

/// The faces of these solids are in the same planes, so none of the edges passes through the inside of a face.
#[test]
fn aligned_blocks_are_obstacles() {
    let mut sim = Sim::default();
    let block = || block(10.0, 10.0, 20.0);
    let fixed = sim.drop_body(block(), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(fixed, true);
    let moving = sim.drop_body(block(), PLASTIC, [40.0, 0.0], 19.0).unwrap();
    let (top, bottom) = (feature(fixed, V3::Z * 10.0, V3::Z), feature(moving, -V3::Z * 10.0, -V3::Z));
    sim.add_mate(MateKind::Coaxial, top, bottom).unwrap();
    run(&mut sim, 1.5);
    assert!((position(&sim, moving).z - 30.0).abs() < 0.01, "{}", position(&sim, moving));
}

/// The pin is wider than its hole by a few micrometers, which is a lot for a fine mesh.
#[test]
fn fine_interference_blocks_mates() {
    for (radius, fits) in [(2.004_f32, false), (1.998, true)] {
        let mut sim = Sim::default();
        let n = segments(2.0, 0.0002);
        let plate =
            sim.drop_body(vec![plate_with_hole(10.0, 2.0, 0.0, 10.0, n)], PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(plate, true);
        let pin = sim.drop_body(vec![cylinder(radius, 0.0, 10.0, n)], PLASTIC, [30.0, 0.0], 0.0).unwrap();
        sim.add_mate(MateKind::Coaxial, axis(plate, V3::ZERO, V3::Z), axis(pin, V3::ZERO, V3::Z)).unwrap();
        run(&mut sim, 1.0);
        let height = position(&sim, pin).z;
        assert!((height - if fits { 5.0 } else { 15.0 }).abs() < 0.05, "{radius}: {height}");
    }
}

/// A part that is pulled by a mate falls when the mate gives up, and the mate works again after it is corrected.
#[test]
fn obstructed_mate_gives_up() {
    let mut sim = Sim::default();
    let ceiling = vec![
        cuboid(V3::new(-20.0, -20.0, 0.0), V3::new(20.0, 20.0, 5.0)),
        cuboid(V3::new(-5.0, -5.0, -0.5), V3::new(5.0, 5.0, 0.0)),
    ];
    let ceiling = sim.drop_body(ceiling, PLASTIC, [0.0; 2], 40.0).unwrap();
    sim.set_fixed(ceiling, true);
    let bottom = sim.body(ceiling).unwrap().origin + V3::new(15.0, 0.0, 0.0);
    let part = sim.drop_body(block(20.0, 20.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_pose(part, D3::new(0.0, 0.0, 34.0), DQuat::IDENTITY);
    let mate =
        sim.add_mate(MateKind::Coplanar, feature(ceiling, bottom, -V3::Z), feature(part, V3::Z * 5.0, V3::Z));
    let mate = mate.unwrap();
    run(&mut sim, 1.0);
    assert!((position(&sim, part).z - 35.0).abs() < 0.05, "{}", position(&sim, part));
    assert!(!sim.is_idle());
    run(&mut sim, 6.0);
    assert!(sim.is_idle() && (position(&sim, part).z - 5.0).abs() < 0.05, "{}", position(&sim, part));
    assert_eq!(sim.unsatisfied_mates(), [mate]);
    sim.set_mate_distance(mate, 1.0);
    run(&mut sim, 2.0);
    assert!(sim.unsatisfied_mates().is_empty(), "{}", position(&sim, part));
}

/// The contacts are known right after a scene has been restored.
#[test]
fn refresh_finds_contacts() {
    let build = || {
        let mut sim = Sim::default();
        sim.drop_body(block(20.0, 20.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.drop_body(block(10.0, 10.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim
    };
    let mut sim = build();
    run(&mut sim, 0.3);
    let mut copy = copy(&sim, 2, build);
    assert!(copy.contacts().is_empty());
    let before = copy.state(1).unwrap();
    copy.refresh();
    assert_eq!(copy.contacts().len(), sim.contacts().len());
    assert_eq!(
        (copy.state(1).unwrap().pose, copy.state(1).unwrap().velocity),
        (before.pose, before.velocity)
    );
}

/// Hundreds of tiny parts fall together with something heavy without touching it. The impact has to reach all of
/// them, and it must not take forever.
#[test]
fn board_with_loose_chips() {
    let mut sim = Sim::default();
    let board = sim.add_body(block(100.0, 60.0, 2.0), PLASTIC, D3::Z * 30.0).unwrap();
    let mut chips = vec![];
    for k in 0..300 {
        let at = D3::new(-45.0 + 4.5 * (k % 20) as f64, -28.0 + 4.0 * (k / 20) as f64, 31.0 + 0.4 + 0.15);
        chips.push(sim.add_body(block(1.6, 0.8, 0.8), Mass::Total(0.0002), at).unwrap());
    }
    let mut iterations = 0;
    for _ in 0..360 {
        sim.step();
        iterations += sim.stats.iterations;
        for &id in &chips {
            assert!(sim.body(id).unwrap().velocity.length() < 1000.0, "{id}");
        }
    }
    let top = position(&sim, board).z + 1.0;
    for &id in &chips {
        let p = position(&sim, id);
        assert!((p.z - top - 0.4).abs() < 0.01, "{id}: {p}, {top}");
    }
    assert!(iterations < 20_000, "{iterations}");
}

/// A pin that is too wide must stay out of the hole however coarse the meshes are, wherever it comes from.
#[test]
fn coarse_mesh_reveals_interference() {
    for (radius, excess, deviation) in
        [(0.5_f32, 0.01, 0.005), (0.5, 0.01, 0.002), (2.0, 0.02, 0.01), (5.0, 0.06, 0.05), (5.0, 0.12, 0.1)]
    {
        for extra in [0, 1, 7] {
            for start in [0.0, 30.0] {
                let mut sim = Sim::default();
                let n = segments(radius, deviation);
                let h = 10.0;
                let part = |p: Part| vec![Part { deviation, ..p }];
                let plate = part(plate_with_hole(2.0 * radius + 5.0, radius, 0.0, h, n));
                let plate = sim.drop_body(plate, PLASTIC, [0.0; 2], 0.0).unwrap();
                sim.set_fixed(plate, true);
                let pin = part(cylinder(radius + excess, 0.0, h, n + extra));
                let pin = sim.drop_body(pin, PLASTIC, [40.0, 0.0], start).unwrap();
                let (hole, pin_axis) = (axis(plate, V3::ZERO, V3::Z), axis(pin, V3::ZERO, V3::Z));
                sim.add_mate(MateKind::Coaxial, hole, pin_axis).unwrap();
                run(&mut sim, 1.5);
                let height = position(&sim, pin).z;
                let case = format!("{radius} + {excess}, {deviation}, +{extra}, from {start}");
                assert!((height - 1.5 * h as f64).abs() < 0.05, "{case}: {height}");
            }
        }
    }
}

/// A pin enters a hole of the same size regardless of the accuracy of the meshes.
#[test]
fn fine_mesh_lets_pin_in() {
    for deviation in [0.002_f32, 0.001, 0.0005, 0.0002] {
        let mut sim = Sim::default();
        let n = segments(2.0, deviation);
        let part = |p: Part| vec![Part { deviation, ..p }];
        let plate = part(plate_with_hole(5.0, 2.0, 0.0, 3.0, n));
        let plate = sim.drop_body(plate, PLASTIC, [0.0; 2], 20.0).unwrap();
        sim.set_fixed(plate, true);
        let pin = sim.drop_body(part(cylinder(2.0, 0.0, 10.0, n)), PLASTIC, [0.0; 2], 0.5).unwrap();
        run(&mut sim, 1.0);
        assert!(position(&sim, pin).z < 20.0, "{deviation}: {}", position(&sim, pin));
    }
}

/// A mate that has given up does not try again because of something that is not related to it.
#[test]
fn unrelated_changes_do_not_restart_mates() {
    let mut sim = Sim::default();
    let ceiling = sim.drop_body(block(40.0, 40.0, 5.0), PLASTIC, [0.0; 2], 40.0).unwrap();
    // There is no room for the part between this one and the ceiling.
    let obstacle = sim.drop_body(block(30.0, 5.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_pose(obstacle, D3::Z * 35.0, DQuat::IDENTITY);
    let other = sim.drop_body(block(5.0, 5.0, 5.0), PLASTIC, [60.0, 0.0], 0.0).unwrap();
    for id in [ceiling, obstacle] {
        sim.set_fixed(id, true);
    }
    let part = sim.drop_body(block(20.0, 20.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_pose(part, D3::new(0.0, 0.0, 5.0), DQuat::IDENTITY);
    let faces = (feature(ceiling, -V3::Z * 2.5, -V3::Z), feature(part, V3::Z * 5.0, V3::Z));
    let mate = sim.add_mate(MateKind::Coplanar, faces.0, faces.1).unwrap();
    sim.set_pose(part, D3::new(0.0, 0.0, 5.0), DQuat::IDENTITY);
    sim.set_mate_distance(mate, 0.0);
    run(&mut sim, 1.0);
    assert!(position(&sim, part).z > 15.0, "{}", position(&sim, part));
    run(&mut sim, 6.0);
    let on_floor = |sim: &Sim| (position(sim, part).z - 5.0).abs() < 0.05;
    assert!(on_floor(&sim) && sim.is_idle(), "{}", position(&sim, part));

    // The state survives saving and loading.
    let saved = sim.mate(mate).unwrap().clone();
    sim.remove_mate(mate);
    let mate = sim.restore_mate(saved).unwrap();
    run(&mut sim, 0.5);
    assert!(on_floor(&sim), "{}", position(&sim, part));

    let density = sim.densities(other)[0] * 5.0 / sim.body(other).unwrap().mass;
    sim.set_densities(other, &[density]);
    assert!(sim.grab(other, V3::ZERO));
    run(&mut sim, 0.5);
    sim.release();
    assert!(on_floor(&sim), "{}", position(&sim, part));

    // It tries again if it is changed itself, gives up again no matter what happens elsewhere, and notices that
    // the obstacle has gone.
    sim.set_mate_distance(mate, 0.5);
    for k in 0..7 {
        run(&mut sim, 1.0);
        sim.set_fixed(other, k % 2 == 0);
    }
    run(&mut sim, 1.0);
    assert!(on_floor(&sim) && sim.is_idle(), "{}", position(&sim, part));
    sim.remove_body(obstacle);
    run(&mut sim, 2.0);
    assert!(sim.unsatisfied_mates().is_empty(), "{}", position(&sim, part));
}

/// Friction forces that make a pure torque wake up a sleeping mechanism.
#[test]
fn torque_wakes_up_platform() {
    for wait in [0.1, 3.0] {
        let mut sim = Sim::default();
        let base = sim.drop_body(block(2.0, 2.0, 20.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let platform = sim.drop_body(block(60.0, 60.0, 5.0), PLASTIC, [0.0; 2], 10.0).unwrap();
        let hinge = |id| axis(id, V3::ZERO, V3::Z);
        sim.add_mate(MateKind::Coaxial, hinge(base), hinge(platform)).unwrap();
        let load = sim.drop_body(block(20.0, 20.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        run(&mut sim, 1.0);
        assert!(sim.grab(load, V3::ZERO));
        sim.grip(true);
        sim.move_grab(position(&sim, load) - D3::Z * 20.0);
        run(&mut sim, wait);
        turn(&mut sim, D3::Z * 0.5);
        run(&mut sim, 1.0);
        let angle = |id| sim.body(id).unwrap().rotation.to_scaled_axis().z;
        let [platform, load] = [platform, load].map(angle);
        // The pivot has some friction, so they do not get all the way.
        assert!(platform > 0.2 && (platform - load).abs() < 0.01, "{wait}: {platform}, {load}");
    }
}

/// The bolt is longer than the plate is thick, so both have to be raised along with what lies on them.
#[test]
fn loose_parts_make_room_above_ground() {
    for on_head in [false, true] {
        for coaxial_first in [false, true] {
            for fixed in [false, true] {
                let mut sim = Sim::default();
                let plate = vec![plate_with_hole(20.0, 2.6, 0.0, 6.0, 48)];
                let plate = sim.drop_body(plate, PLASTIC, [0.0; 2], 0.0).unwrap();
                let bolt = vec![cylinder(4.5, 0.0, 4.0, 48), cylinder(2.5, 4.0, 20.0, 48)];
                let bolt = sim.drop_body(bolt, PLASTIC, [50.0, 0.0], 0.0).unwrap();
                if !on_head {
                    let turn = DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2);
                    sim.set_pose(bolt, D3::new(50.0, 0.0, 4.5), turn);
                }
                let load = sim.drop_body(block(5.0, 5.0, 5.0), PLASTIC, [14.0, 14.0], 0.0).unwrap();
                run(&mut sim, 1.0);
                sim.set_fixed(plate, fixed);
                let (p, b) = (sim.body(plate).unwrap().origin, sim.body(bolt).unwrap().origin);
                for k in 0..2 {
                    if (k == 0) == coaxial_first {
                        let shank = axis(bolt, b + V3::Z * 10.0, V3::Z);
                        sim.add_mate(MateKind::Coaxial, axis(plate, V3::ZERO, V3::Z), shank).unwrap();
                    } else {
                        let top = feature(plate, p + V3::new(10.0, 0.0, 6.0), V3::Z);
                        let head = feature(bolt, b + V3::new(3.5, 0.0, 4.0), V3::Z);
                        sim.add_mate(MateKind::Coplanar, top, head).unwrap();
                    }
                    run(&mut sim, 1.0);
                }
                let case = format!("on head {on_head}, coaxial first {coaxial_first}, fixed {fixed}");
                // The ground is really in the way if the plate cannot move.
                assert_eq!(sim.unsatisfied_mates().is_empty(), !fixed, "{case}");
                let [plate, load] = [plate, load].map(|id| position(&sim, id).z);
                let expected = if fixed { 3.0 } else { 13.0 };
                assert!((plate - expected).abs() < 0.1, "{case}: {plate}");
                assert!((load - plate - 5.5).abs() < 0.1, "{case}: {load}, {plate}");
            }
        }
    }
}

/// The board lies upside down, and only its faces tell that; the holes have no direction.
#[test]
fn several_undirected_mates_turn_over() {
    let mut sim = Sim::default();
    let mut case = enclosure(V3::new(60.0, 40.0, 15.0), 2.0, 0.0);
    for x in [-20.0, 20.0] {
        case.push(translated(cylinder(3.0, 0.0, 5.0, 40), V3::X * x));
        case.push(translated(cylinder(1.3, 5.0, 9.0, 40), V3::X * x));
    }
    let case = sim.drop_body(case, PLASTIC, [0.0; 2], 0.0).unwrap();
    let half = |x: f32| translated(plate_with_hole(10.0, 1.5, 0.0, 1.6, 40), V3::X * x);
    let middle = cuboid(V3::new(-10.0, -10.0, 0.0), V3::new(10.0, 10.0, 1.6));
    let board = sim.drop_body(vec![half(-20.0), half(20.0), middle], PLASTIC, [90.0, 0.0], 0.0).unwrap();
    let over = DQuat::from_rotation_x(std::f64::consts::PI);
    sim.set_pose(board, position(&sim, board) + D3::Z, over);
    run(&mut sim, 1.0);
    let (c, b) = (sim.body(case).unwrap().origin, sim.body(board).unwrap().origin);
    for x in [-20.0, 20.0] {
        let hole = axis(board, b + V3::new(x, 0.0, 0.8), V3::Z);
        sim.add_mate(MateKind::Coaxial, axis(case, c + V3::new(x, 0.0, 7.0), V3::Z), hole).unwrap();
        run(&mut sim, 1.0);
    }
    let bottom = feature(board, b + V3::new(5.0, 0.0, 0.0), -V3::Z);
    sim.add_mate(MateKind::Coplanar, feature(case, c + V3::new(22.5, 0.0, 5.0), V3::Z), bottom).unwrap();
    run(&mut sim, 1.0);
    assert!(sim.unsatisfied_mates().is_empty());
    let height = sim.body(board).unwrap().point(b).z - sim.body(case).unwrap().point(c).z;
    assert!((height - 5.0).abs() < 0.01, "{height}");
}

/// A thin sheet that is pushed sideways against a post must not sink into what the post stands on.
#[test]
fn sheet_does_not_sink_next_to_post() {
    for firm in [false, true] {
        for k in 0..20 {
            let mut sim = Sim::default();
            let base = vec![
                cuboid(V3::new(-60.0, -40.0, -5.0), V3::new(60.0, 40.0, 0.0)),
                cylinder(3.0, 0.0, 4.0, 40),
            ];
            let base = sim.drop_body(base, PLASTIC, [0.0; 2], 0.0).unwrap();
            sim.set_fixed(base, true);
            let top = sim.body(base).map(|b| b.point(b.origin)).unwrap();
            let sheet = sim.drop_body(block(20.0, 14.0, 0.1), PLASTIC, [-30.0, 0.0], 30.0).unwrap();
            let start = top + D3::new(-20.0, (k % 7) as f64 - 3.0, 0.1);
            sim.set_pose(sheet, start, DQuat::from_rotation_z((k as f64 - 9.5) * 0.06));
            run(&mut sim, 0.4);
            let anchor = V3::new(-6.0, 0.0, 0.05);
            sim.grab(sheet, anchor);
            sim.grip(firm);
            let from = sim.body(sheet).unwrap().point(anchor);
            for i in 0..480 {
                sim.move_grab(from + D3::X * (i as f64 / 480.0 * 14.0));
                sim.step();
                let b = sim.body(sheet).unwrap();
                let lowest = b.mesh.verts.iter().map(|&v| b.point(v).z).fold(f64::INFINITY, f64::min);
                assert!(lowest - top.z > -0.01, "{k}, {firm}: {}", lowest - top.z);
            }
        }
    }
}

/// The edges of the overlapping solids are exactly aligned, so they do not pass through the faces of each other.
#[test]
fn aligned_overlap_is_not_missed() {
    // The solids coincide in the end.
    for depth in [0.003, 0.005, 0.02, 0.5, 10.0] {
        let mut sim = Sim::default();
        let base = sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let cube = sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [30.0, 0.0], 0.0).unwrap();
        sim.set_pose(cube, D3::new(30.0, 0.0, 15.0 - depth), DQuat::IDENTITY);
        let faces = (feature(base, V3::Z * 5.0, V3::Z), feature(cube, V3::Z * -5.0, -V3::Z));
        sim.add_mate(MateKind::Coaxial, faces.0, faces.1).unwrap();
        run(&mut sim, 2.0);
        assert!((position(&sim, cube).z - 15.0).abs() < 0.01, "{depth}: {}", position(&sim, cube));
    }
}

/// The obstacle is so low that the mate almost holds, but it is not enforced anymore.
#[test]
fn mate_that_gave_up_is_reported() {
    let mut sim = Sim::default();
    let base = vec![
        cuboid(V3::new(-20.0, -20.0, 0.0), V3::new(20.0, 20.0, 5.0)),
        cuboid(V3::new(-10.0, -10.0, 5.0), V3::new(10.0, 10.0, 5.03)),
    ];
    let base = sim.drop_body(base, PLASTIC, [0.0; 2], 0.0).unwrap();
    sim.set_fixed(base, true);
    let lid = sim.drop_body(block(30.0, 30.0, 5.0), PLASTIC, [0.0; 2], 10.0).unwrap();
    let top = feature(base, sim.body(base).unwrap().origin + V3::new(15.0, 0.0, 5.0), V3::Z);
    let mate = sim.add_mate(MateKind::Coplanar, top, feature(lid, V3::Z * -2.5, -V3::Z)).unwrap();
    run(&mut sim, 7.0);
    assert!((position(&sim, lid).z - 7.53).abs() < 0.005, "{}", position(&sim, lid));
    assert_eq!(sim.unsatisfied_mates(), [mate]);
}

/// An edge lies in a crease and extends beyond its end, where the adjacent edges support it one by one.
#[test]
fn edge_does_not_sink_at_the_end_of_a_crease() {
    // A groove with an angle of 120 degrees, whose bottom is in the middle.
    let top = 4.0 + 8.0 / 3.0_f32.sqrt();
    let [left, right] = [[-8.0, top], [8.0, top]];
    let rest = [[-20.0, top], [-20.0, 0.0]];
    let profile = [&[[20.0, 0.0], [20.0, top], right, [0.0, 4.0], left][..], &rest].concat();
    let groove = extrude(&profile, 20.0);
    for k in 0..100 {
        let [x, y] = [k as f64 * 0.618, k as f64 * 0.414].map(|t| t.fract() * 2.0 - 1.0);
        let mut sim = Sim::default();
        let base = sim.drop_body(vec![groove.clone()], PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let cube = sim.drop_body(block(12.0, 12.0, 12.0), PLASTIC, [6.0 * x, 13.0 * y], 0.0).unwrap();
        let turn = DQuat::from_rotation_y(std::f64::consts::FRAC_PI_4);
        sim.set_pose(cube, D3::new(6.0 * x, 13.0 * y, 28.0), turn);
        run(&mut sim, 3.0);
        // The tips of the cube must not be inside of the other part.
        let (cube, base) = (sim.body(cube).unwrap(), sim.body(base).unwrap());
        let to_base = |p: V3| (base.rotation.conjugate() * (cube.point(p) - base.position)).as_vec3();
        let points = cube.mesh.edges.iter().flat_map(|e| (0..=8).map(|i| e.a.lerp(e.b, i as f32 / 8.0)));
        for p in points.map(to_base) {
            let sunk = base.mesh.contains(p) && !base.mesh.is_near(p, 0.05);
            assert!(!sunk, "{k}: {x}, {y}, {p}, {}", cube.position);
        }
    }
}

/// The faces between adjacent solids of the same body are not there.
#[test]
fn seams_do_not_catch() {
    let halves = || {
        let (a, b) = (V3::new(-40.0, -40.0, 0.0), V3::new(40.0, 40.0, 5.0));
        vec![cuboid(a, V3::new(0.0, b.y, b.z)), cuboid(V3::new(0.0, a.y, a.z), b)]
    };
    // A plate slides down a slope.
    let mut sim = Sim::default();
    let base = sim.drop_body(halves(), PLASTIC, [0.0; 2], 60.0).unwrap();
    let plate = sim.drop_body(block(20.0, 20.0, 3.0), PLASTIC, [-20.0, 0.0], 0.0).unwrap();
    sim.set_fixed(base, true);
    let (center, turn) = (position(&sim, base), DQuat::from_rotation_y(0.5));
    sim.set_pose(base, center, turn);
    sim.set_pose(plate, center + turn * D3::new(-25.0, 0.0, 4.05), turn);
    run(&mut sim, 1.0);
    let along = (turn.conjugate() * (position(&sim, plate) - center)).x;
    assert!(along > 40.0, "{along}");

    // A plate is dragged by hand.
    for firm in [false, true] {
        let mut sim = Sim::default();
        let base = sim.drop_body(halves(), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        let plate = sim.drop_body(block(20.0, 20.0, 3.0), PLASTIC, [-20.0, 0.0], 0.1).unwrap();
        run(&mut sim, 0.5);
        sim.grab(plate, V3::Z * 1.5);
        sim.grip(firm);
        let start = position(&sim, plate) + D3::Z * 1.5;
        for i in 0..720 {
            sim.move_grab(start + D3::X * (i as f64 / 12.0).min(40.0));
            sim.step();
            let height = position(&sim, plate).z;
            assert!((height - 6.5).abs() < 0.01, "{firm}: {height}");
        }
        assert!((position(&sim, plate).x - 20.0).abs() < 0.2, "{firm}: {}", position(&sim, plate));
    }

    // A pin goes along the wall of a hole through two plates, but not through a smaller hole.
    for (radius, passes) in [(4.0, true), (3.9, false)] {
        let mut sim = Sim::default();
        let plates =
            vec![plate_with_hole(12.0, radius, 0.0, 6.0, 64), plate_with_hole(12.0, 4.0, 6.0, 12.0, 64)];
        let plates = sim.drop_body(plates, PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(plates, true);
        let pin = sim.drop_body(vec![cylinder(3.98, 0.0, 20.0, 64)], PLASTIC, [0.0; 2], 1.0).unwrap();
        sim.grab(pin, V3::Z * 9.0);
        let start = sim.body(pin).unwrap().point(V3::Z * 9.0);
        for i in 0..960 {
            sim.move_grab(start + D3::new(0.5, 0.0, -13.0 * (i as f64 / 480.0).min(1.0)));
            sim.step();
        }
        let bottom = sim.body(pin).unwrap().point(V3::Z * -10.0).z;
        assert!((bottom - if passes { 0.0 } else { 6.0 }).abs() < 0.1, "{radius}: {bottom}");
    }
}

/// A force that grows slowly wakes up a sleeping body even if something else is ready to sleep all the time.
#[test]
fn slow_push_wakes_up() {
    let mut sim = Sim::default();
    let tower = sim.drop_body(block(10.0, 10.0, 60.0), Mass::Total(1000.0), [0.0; 2], 0.0).unwrap();
    let pusher = sim.drop_body(block(10.0, 10.0, 10.0), Mass::Total(90.0), [-40.0, 0.0], 0.0).unwrap();
    let base = sim.drop_body(block(20.0, 20.0, 5.0), Mass::Total(10.0), [-40.0, 100.0], 0.0).unwrap();
    sim.add_mate(MateKind::Parallel, axis(base, V3::ZERO, V3::Z), axis(pusher, V3::ZERO, V3::Z)).unwrap();
    sim.grab(pusher, V3::ZERO);
    sim.grip(true);
    let start = D3::new(-12.0, 0.0, 52.0);
    sim.move_grab(start);
    run(&mut sim, 5.0);
    assert!(sim.body(tower).unwrap().asleep);
    for i in 0..1440 {
        sim.move_grab(start + D3::X * (i as f64 * 5.0 / RATE).min(20.0));
        sim.step();
    }
    let up = sim.body(tower).unwrap().rotation * D3::Z;
    assert!(up.z < 0.5, "{up}");
}

/// Thin pins that hit each other at full speed must not be thrown away.
#[test]
fn thin_pins_do_not_gain_energy() {
    for k in 0..400 {
        let [x, a, b] = match k {
            0 => [0.633, 0.5, 0.667],
            _ => [0.618, 0.414, 0.732].map(|t| (k as f64 * t).fract()),
        };
        let size = [0.3_f32, 0.6, 1.0][k % 3];
        let turn = |t: f64| DQuat::from_rotation_y(t * std::f64::consts::FRAC_PI_2);
        let mut sim = Sim::default();
        let lower = sim.drop_body(block(size, 30.0, size), PLASTIC, [0.0; 2], 5.0).unwrap();
        sim.set_fixed(lower, true);
        let at = position(&sim, lower);
        sim.set_pose(lower, at, turn(a));
        let upper = sim.drop_body(block(size, 30.0, size), PLASTIC, [0.0; 2], 0.0).unwrap();
        let start = at + D3::new((2.0 * x - 1.0) * size as f64, 0.0, 12.0);
        sim.set_pose(upper, start, turn(b));
        for _ in 0..60 {
            sim.step();
            let body = sim.body(upper).unwrap();
            let energy = body.velocity.length_squared() / 2.0 + 9806.65 * (body.position.z - start.z);
            assert!(energy < 1000.0, "{k}: {size}, {x}, {a}, {b}: {energy}");
        }
    }
}

/// Compares the overlap test with the exact answer for shapes made of boxes, whose faces, edges, and diagonals are
/// aligned with each other in all possible ways. Random placements would never find these cases.
#[test]
fn aligned_shapes_overlap() {
    type Boxes = Vec<[[f32; 3]; 2]>;
    // Some of them are single solids, and the others consist of several ones.
    let solids = |boxes: &Boxes| boxes.iter().map(|[lo, hi]| cuboid((*lo).into(), (*hi).into())).collect();
    let cube: Boxes = vec![[[-5.0; 3], [5.0; 3]]];
    let slab: Boxes = vec![[[-8.0, -3.0, -1.0], [8.0, 3.0, 1.0]]];
    let step: Boxes = vec![[[-6.0, -5.0, -4.0], [6.0, 5.0, 0.0]], [[-6.0, -5.0, 0.0], [0.0, 5.0, 4.0]]];
    let angle = extrude(&[[-6.0, -4.0], [6.0, -4.0], [6.0, 0.0], [0.0, 0.0], [0.0, 4.0], [-6.0, 4.0]], 10.0);
    let shapes: Vec<(&str, Vec<Part>, &Boxes)> = vec![
        ("cube", solids(&cube), &cube),
        ("slab", solids(&slab), &slab),
        ("two solids", solids(&step), &step),
        ("angle", vec![angle], &step),
    ];
    let meshes: Vec<_> = shapes.iter().map(|(_, parts, _)| CollisionMesh::new(parts)).collect();
    let quarter = std::f32::consts::FRAC_PI_2;
    let turns = [
        Quat::IDENTITY,
        Quat::from_rotation_x(quarter),
        Quat::from_rotation_y(quarter),
        Quat::from_rotation_z(quarter),
        Quat::from_rotation_z(2.0 * quarter),
        Quat::from_rotation_x(quarter) * Quat::from_rotation_y(quarter),
    ];
    let mut counts = [0; 2];
    for (i, (name1, _, boxes1)) in shapes.iter().enumerate() {
        for (j, (name2, _, boxes2)) in shapes.iter().enumerate() {
            for turn in turns {
                let turned = |b: &[[f32; 3]; 2]| {
                    let [a, b] = b.map(|p| (turn * V3::from(p)).round());
                    [a.min(b), a.max(b)]
                };
                let boxes1: Vec<_> = boxes1.iter().map(|b| b.map(V3::from)).collect();
                let boxes2: Vec<_> = boxes2.iter().map(turned).collect();
                // The faces coincide, barely touch, or almost do.
                let offsets = [0, 1, 2].map(|k| {
                    let ends = |b: &Vec<[V3; 2]>| b.iter().flatten().map(|p| p[k]).collect::<Vec<_>>();
                    let (a, b) = (ends(&boxes1), ends(&boxes2));
                    let mut all: Vec<f32> = a.iter().flat_map(|a| b.iter().map(move |b| a - b)).collect();
                    all.sort_by(f32::total_cmp);
                    all.dedup();
                    let near = all.iter().flat_map(|x| [-0.006, -0.001, 0.0, 0.001, 0.006].map(|d| x + d));
                    near.chain([0.7]).collect::<Vec<_>>()
                });
                let total = offsets.iter().map(Vec::len).product::<usize>();
                // There are too many combinations, so skip some of them in an irregular manner.
                for n in (0..total).step_by((total / 1500).max(1) | 1) {
                    let [nx, ny] = [offsets[0].len(), offsets[1].len()];
                    let shift = V3::new(offsets[0][n % nx], offsets[1][n / nx % ny], offsets[2][n / nx / ny]);
                    let depth = |a: &[V3; 2], b: &[V3; 2]| {
                        (a[1].min(b[1] + shift) - a[0].max(b[0] + shift)).min_element()
                    };
                    let depths = boxes1.iter().flat_map(|a| boxes2.iter().map(move |b| depth(a, b)));
                    let depth = depths.fold(f32::NEG_INFINITY, f32::max);
                    if (0.0015..0.005).contains(&depth) {
                        continue; // It may be considered either way.
                    }
                    let pose = Pose { rotation: turn, translation: shift };
                    let found = intersect(&meshes[i], &meshes[j], &pose);
                    counts[found as usize] += 1;
                    assert_eq!(found, depth > 0.0015, "{name1}, {name2}, {turn}, {shift}: {depth}");
                }
            }
        }
    }
    assert!(counts.iter().all(|&n| n > 5000), "{counts:?}");
}

/// Saving and restoring does not change what happens next, neither in the air nor in contact.
#[test]
fn restored_scene_continues_in_the_same_way() {
    let build = || {
        let mut sim = Sim::default();
        let base = sim.drop_body(block(60.0, 60.0, 5.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        sim.set_fixed(base, true);
        sim.drop_body(block(30.0, 40.0, 5.0), PLASTIC, [0.0; 2], 15.0).unwrap();
        sim.drop_body(block(10.0, 10.0, 10.0), PLASTIC, [12.0, 0.0], 5.0).unwrap();
        sim
    };
    let mut worst = 0.0_f64;
    for steps in (1..200).step_by(3) {
        let mut sim = build();
        for _ in 0..steps {
            sim.step();
        }
        let mut copy = copy(&sim, 3, build);
        // This is what the application does.
        copy.refresh();
        for _ in 0..24 {
            sim.step();
            copy.step();
        }
        for id in [1, 2] {
            let [a, b] = [&sim, &copy].map(|s| s.state(id).unwrap());
            let error = a.pose.0.distance(b.pose.0) + 10.0 * a.pose.1.angle_between(b.pose.1);
            worst = worst.max(error);
        }
    }
    assert!(worst < 1.0e-3, "{worst}");
}

/// The bodies made by splitting another one move just as their parts did, and the mates stay with their parts.
#[test]
fn split_body_keeps_moving() {
    let parts = || {
        vec![
            cuboid(V3::new(-30.0, -5.0, 0.0), V3::new(0.0, 5.0, 10.0)),
            cuboid(V3::new(0.0, -5.0, 0.0), V3::new(30.0, 5.0, 10.0)),
            cuboid(V3::new(-3.0, -3.0, 10.0), V3::new(3.0, 3.0, 20.0)),
        ]
    };
    let mut sim = Sim::default();
    let whole = sim.add_body(parts(), Mass::Total(100.0), D3::Z * 200.0).unwrap();
    let arm = sim.drop_body(block(5.0, 5.0, 5.0), PLASTIC, [100.0, 0.0], 0.0).unwrap();
    let origin = sim.body(whole).unwrap().origin;
    let end = axis(whole, origin + V3::new(30.0, 0.0, 5.0), V3::X);
    let kept = sim.add_mate(MateKind::Coaxial, axis(arm, V3::ZERO, V3::X), end).unwrap();
    let lost =
        sim.add_mate(MateKind::Parallel, axis(arm, V3::ZERO, V3::Y), axis(whole, V3::ZERO, V3::Y)).unwrap();
    run(&mut sim, 0.05);
    let mut state = sim.state(whole).unwrap();
    (state.velocity, state.spin) = (D3::new(10.0, 0.0, -50.0), D3::new(0.5, 1.0, 2.0));
    sim.set_state(whole, state);
    let old = sim.body(whole).unwrap();
    // A point of every part, and where it is going to be soon.
    let (com, dt) =
        (old.position + old.rotation * Moments::of(&parts()).com + old.rotation * origin.as_dvec3(), 1.0e-3);
    let move_on = |p: D3, v: D3, w: D3, com: D3| p + (v + w.cross(p - com)) * dt;
    let corners = [V3::new(-30.0, 5.0, 10.0), V3::new(30.0, 5.0, 0.0), V3::new(3.0, 3.0, 20.0)];
    let before = corners.map(|p| move_on(old.point(p + origin), state.velocity, state.spin, com));

    let groups = parts().into_iter().map(|p| vec![p]).collect();
    let ids = split(&mut sim, whole, groups, &[(kept, 1, 1)]);
    assert!(sim.body(whole).is_none() && sim.mate(lost).is_none());
    let mass: f64 = ids.iter().map(|&id| sim.body(id).unwrap().mass).sum();
    assert!((mass - 100.0).abs() < 1.0e-6, "{mass}");
    for ((&id, corner), before) in ids.iter().zip(corners).zip(before) {
        let body = sim.body(id).unwrap();
        let state = sim.state(id).unwrap();
        // They are symmetric.
        let after =
            move_on(body.point(corner + origin + body.origin), state.velocity, state.spin, body.position);
        assert!(after.distance(before) < 1.0e-4, "{id}: {after}, {before}");
    }
    let mate = sim.mate(kept).unwrap();
    assert_eq!(mate.bodies, [arm, ids[1]]);
    let half = sim.body(ids[1]).unwrap();
    assert!((mate.points[1] - half.origin - origin).distance(V3::new(30.0, 0.0, 5.0)) < 1.0e-4);
}

/// The parts must not sink into the plate that they have been pressed against, no matter which one was added first.
#[test]
fn split_body_keeps_contacts() {
    // Two pyramids standing on their tips, and another one between them that keeps the balance.
    let parts = || {
        [V3::new(-10.0, -6.0, 0.0), V3::new(10.0, -6.0, 0.0), V3::new(0.0, 12.0, 0.0)].map(|at| {
            let mut part = block(10.0, 10.0, 10.0).remove(0);
            part.verts.iter_mut().filter(|v| v.z < 0.0).for_each(|v| *v *= V3::new(0.01, 0.01, 1.0));
            part.verts.iter_mut().for_each(|v| *v += at);
            part
        })
    };
    for plate_first in [true, false] {
        let mut sim = Sim::default();
        let add_plate = |sim: &mut Sim| {
            let plate = sim.add_body(block(60.0, 60.0, 1.0), PLASTIC, D3::Z * 40.0).unwrap();
            sim.set_fixed(plate, true);
        };
        if plate_first {
            add_plate(&mut sim);
        }
        let punch = sim.add_body(parts().into(), Mass::Total(15000.0), D3::Z * 45.6).unwrap();
        if !plate_first {
            add_plate(&mut sim);
        }
        run(&mut sim, 0.5);
        // As if something heavy had just hit it.
        let depth = 0.02;
        let history: Vec<_> = sim.contact_history().collect();
        sim.set_pose(punch, position(&sim, punch) - D3::Z * depth, sim.body(punch).unwrap().rotation);
        for (key, contacts) in history {
            sim.restore_contacts(key, contacts.into_iter().map(|(p, n, dist)| (p, n, dist - depth as f32)));
        }
        let ids = split(&mut sim, punch, parts().map(|p| vec![p]).into(), &[]);
        run(&mut sim, 1.0);
        for id in ids {
            let z = position(&sim, id).z;
            assert!(z > 42.0, "plate first: {plate_first}, {z}");
        }
    }
}

/// A support that has been removed and added again supports the same as before.
#[test]
fn contacts_can_be_restored_in_another_order() {
    let mut sim = Sim::default();
    let add_plate = |sim: &mut Sim| {
        let plate = sim.add_body(block(60.0, 60.0, 1.0), PLASTIC, D3::Z * 40.0).unwrap();
        sim.set_fixed(plate, true);
        plate
    };
    let plate = add_plate(&mut sim);
    let mut tip = block(10.0, 10.0, 10.0);
    tip[0].verts.iter_mut().filter(|v| v.z < 0.0).for_each(|v| *v *= V3::new(0.1, 0.1, 1.0));
    let tip = sim.add_body(tip, PLASTIC, D3::Z * 45.6).unwrap();
    run(&mut sim, 0.5);
    let depth = 0.02;
    let history: Vec<_> = sim.contact_history().collect();
    assert_eq!(history[0].0, [plate, tip]);
    sim.remove_body(plate);
    let plate = add_plate(&mut sim);
    sim.set_pose(tip, position(&sim, tip) - D3::Z * depth, sim.body(tip).unwrap().rotation);
    for (_, contacts) in history {
        let deeper = contacts.into_iter().map(|(p, n, dist)| (p, n, dist - depth as f32));
        sim.restore_contacts([plate, tip], deeper);
    }
    run(&mut sim, 1.0);
    assert!(position(&sim, tip).z > 45.4, "{}", position(&sim, tip));
}

/// The solid that the ray begins in is not visible, unless it is hollow.
#[test]
fn rays_leave_solids() {
    let mut sim = Sim::default();
    let ahead = sim.add_body(block(10.0, 10.0, 10.0), PLASTIC, D3::X * 50.0).unwrap();
    let around = sim.add_body(block(10.0, 10.0, 10.0), PLASTIC, D3::ZERO).unwrap();
    for masks in [0, 1] {
        // Neither of the cuts removes anything.
        sim.set_cuts(vec![(D3::X, 100.0)]);
        [ahead, around].iter().for_each(|id| sim.set_masks(*id, vec![masks]));
        let hit = sim.raycast(D3::ZERO, D3::X).unwrap();
        assert!(hit.body == ahead && (hit.distance - 45.0).abs() < 1.0e-4, "{}", hit.distance);
        assert!(sim.raycast(D3::ZERO, -D3::X).is_none());
    }
    sim.set_masks(around, vec![OPEN]);
    assert_eq!(sim.raycast(D3::ZERO, D3::X).unwrap().body, around);
}

/// Rays pass through what is hidden or cut away.
#[test]
fn rays_respect_cuts() {
    let mut sim = Sim::default();
    let parts =
        vec![cuboid(V3::new(-10.0, -10.0, 0.0), V3::new(0.0, 10.0, 10.0)), cuboid(V3::ZERO, V3::splat(10.0))];
    let id = sim.add_body(parts, PLASTIC, D3::ZERO).unwrap();
    let cast = |sim: &Sim, x: f64, y: f64| {
        let hit = sim.raycast(D3::new(x, y, 50.0), -D3::Z)?;
        Some((hit.source[0], (50.0 - hit.distance).round(), hit.on_cut))
    };
    assert_eq!(cast(&sim, -5.0, 5.0), Some((0, 10.0, false)));
    // Everything above 4 is cut from the first part.
    sim.set_cuts(vec![(-D3::Z, 4.0), (D3::X, -5.0)]);
    sim.set_masks(id, vec![1, 0]);
    assert_eq!([cast(&sim, -5.0, 5.0), cast(&sim, 5.0, 5.0)], [Some((0, 4.0, true)), Some((1, 10.0, false))]);
    // The second part is only left where x is above 5.
    sim.set_masks(id, vec![HIDDEN, 2]);
    assert_eq!([-5.0, 3.0, 7.0].map(|x| cast(&sim, x, 5.0)), [None, None, Some((1, 10.0, false))]);
    // A slab in the middle, whose own faces are cut away.
    sim.set_cuts(vec![(-D3::Z, 6.0), (D3::Z, -4.0)]);
    sim.set_masks(id, vec![3, HIDDEN]);
    assert_eq!([cast(&sim, -5.0, 5.0), cast(&sim, 5.0, 5.0)], [Some((0, 6.0, true)), None]);
    let hit = sim.raycast(D3::new(-5.0, 5.0, -50.0), D3::Z).unwrap();
    assert!((hit.distance - 54.0).abs() < 1.0e-4 && hit.on_cut, "{}", hit.distance);
    // An empty shell is seen from the inside.
    sim.set_masks(id, vec![3 | OPEN, HIDDEN]);
    assert_eq!(cast(&sim, -5.0, 5.0), None);
    sim.set_masks(id, vec![1 | OPEN, HIDDEN]);
    assert_eq!(cast(&sim, -5.0, 5.0), Some((0, 0.0, false)));
    sim.set_masks(id, vec![3, HIDDEN]);
    // Nothing is left between the cuts.
    sim.set_cuts(vec![(-D3::Z, 4.0), (D3::Z, -6.0)]);
    assert_eq!(cast(&sim, -5.0, 5.0), None);
    // From the side, it is seen through the cut.
    sim.set_cuts(vec![(-D3::Z, 4.0), (D3::X, -5.0)]);
    sim.set_masks(id, vec![HIDDEN, 2]);
    let hit = sim.raycast(D3::new(-50.0, 5.0, 5.0), D3::X).unwrap();
    assert!((hit.distance - 55.0).abs() < 1.0e-4 && hit.on_cut, "{}", hit.distance);
}

/// Long edges that are almost parallel cross each other far from their middles.
#[test]
fn long_edges_meet() {
    for swap in [false, true] {
        let mut sim = Sim::default();
        let mut rail =
            |length: f32| sim.drop_body(block(length, 20.0, 20.0), PLASTIC, [0.0; 2], 0.0).unwrap();
        let ids = if swap { [rail(1500.0), rail(2000.0)] } else { [rail(2000.0), rail(1500.0)] };
        let [lower, upper] = if swap { [ids[1], ids[0]] } else { ids };
        sim.set_fixed(lower, true);
        let (edge, half) = (DQuat::from_rotation_x(std::f64::consts::FRAC_PI_4), 10.0 * 2.0_f64.sqrt());
        sim.set_pose(lower, D3::Z * 100.0, edge);
        let start = D3::new(700.0, 0.0, 100.0 + 2.0 * half + 0.1);
        sim.set_pose(upper, start, DQuat::from_rotation_z(0.05_f64.to_radians()) * edge);
        sim.grab(upper, V3::ZERO);
        sim.grip(true);
        sim.move_grab(start - D3::Z * 0.22);
        run(&mut sim, 0.5);
        let depth = 100.0 + 2.0 * half - position(&sim, upper).z;
        assert!(depth < 0.01, "{swap}: {depth}");
    }
}

/// The friction of a light part does not depend on how heavy the one under it is.
#[test]
fn friction_is_limited() {
    let distance = |density: f64| {
        let mut sim = Sim::default();
        let plate = sim.drop_body(block(100.0, 100.0, 10.0), Mass::Density(density), [0.0; 2], 0.0).unwrap();
        run(&mut sim, 0.1);
        let slider = sim.drop_body(block(10.0, 10.0, 1.0), Mass::Density(1.0e4), [0.0; 2], 0.0).unwrap();
        let start = D3::new(-30.0, 0.0, position(&sim, plate).z + 5.5 + 0.75);
        let (pose, velocity) = ((start, DQuat::IDENTITY), D3::X * 400.0);
        let last = (velocity, D3::ZERO);
        sim.set_state(slider, State { pose, past: pose, velocity, spin: D3::ZERO, last });
        run(&mut sim, 1.0);
        position(&sim, slider).x - start.x
    };
    let [light, heavy] = [1.0e3, 1.0e4].map(distance);
    assert!((light - heavy).abs() < 0.5, "{light}, {heavy}");
}

/// A part that is pulled gently does not tremble because of the friction.
#[test]
fn friction_is_steady() {
    let mut sim = Sim::default();
    let plate = sim.drop_body(block(10.0, 10.0, 1.0), Mass::Density(1.0e4), [0.0; 2], 0.0).unwrap();
    run(&mut sim, 0.3);
    let point = position(&sim, plate) + D3::Z * 0.5;
    sim.grab(plate, V3::Z * 0.5);
    sim.move_grab(point + D3::X * 0.2);
    run(&mut sim, 0.05);
    let speeds: Vec<f64> = (0..20)
        .map(|_| {
            sim.step();
            sim.body(plate).unwrap().velocity.x
        })
        .collect();
    let turns = speeds.windows(2).filter(|w| w[0] * w[1] < 0.0 && w[0].abs() > 1.0e-3).count();
    assert!(turns < 3, "{speeds:.4?}");
}

/// Nearly all of the features of two dense shapes are on the way of each other if they are fast, and there may be billions
/// of such pairs. Only the closest ones are considered then, and the shapes still do not get through each other.
#[test]
fn dense_shapes_in_fast_motion() {
    let start = std::time::Instant::now();
    let mut sim = Sim::default();
    let drum = || vec![cylinder(20.0, 0.0, 40.0, 5000)];
    let resting = sim.add_body(drum(), PLASTIC, D3::ZERO).unwrap();
    sim.set_fixed(resting, true);
    let id = sim.add_body(drum(), PLASTIC, D3::new(0.0, 0.0, 60.0)).unwrap();
    let state = sim.state(id).unwrap();
    let (velocity, spin) = (D3::Z * -4400.0, D3::new(0.0, 0.0, 90.0));
    sim.set_state(id, State { velocity, spin, last: (velocity, spin), ..state });
    run(&mut sim, 0.1);
    let height = position(&sim, id).z;
    assert!(height > 59.9, "it has come to {height:.1} mm");
    let elapsed = start.elapsed().as_secs_f32();
    assert!(elapsed < 20.0, "{elapsed:.1} s");
}

/// Disks that are made of thousands of slivers are next to each other, but what bears the load are the blocks.
#[test]
fn dense_shapes_at_rest() {
    let mut sim = Sim::default();
    let stand = |height: f32| {
        let disk = translated(cylinder(10.0, 0.0, height, 5000), V3::new(30.0, 0.0, 0.0));
        vec![cuboid(V3::new(-15.0, -15.0, 0.0), V3::new(15.0, 15.0, 10.0)), disk]
    };
    let lower = sim.add_body(stand(9.9), PLASTIC, D3::ZERO).unwrap();
    sim.set_fixed(lower, true);
    let upper = sim.add_body(stand(10.0), PLASTIC, D3::new(0.0, 0.0, 10.0)).unwrap();
    let height = position(&sim, upper).z;
    run(&mut sim, 0.05);
    let sunk = height - position(&sim, upper).z;
    assert!(sunk < 0.02, "it has sunk by {sunk:.3} mm");
}

/// There is no second chance to find the contact if the disks are this thin.
#[test]
fn thin_dense_disks_do_not_merge() {
    let mut sim = Sim::default();
    let disk = || vec![cylinder(10.0, 0.0, 0.05, 3400)];
    let lower = sim.add_body(disk(), PLASTIC, D3::new(0.0, 0.0, 50.0)).unwrap();
    sim.set_fixed(lower, true);
    let upper = sim.add_body(disk(), PLASTIC, D3::new(0.0, 0.0, 130.05)).unwrap();
    run(&mut sim, 1.0);
    let height = position(&sim, upper).z - position(&sim, lower).z;
    assert!(height > 0.045, "{height:.3} mm above the other one");
}

/// The fast motion is along the disks, and the slow one across them must not be neglected because of it.
#[test]
fn thin_spinning_disks_do_not_merge() {
    let mut sim = Sim::default();
    let disk = || vec![cylinder(200.0, 0.0, 0.05, 650)];
    let lower = sim.add_body(disk(), PLASTIC, D3::new(0.0, 0.0, 49.95)).unwrap();
    sim.set_fixed(lower, true);
    let upper = sim.add_body(disk(), PLASTIC, D3::new(0.0, 0.0, 50.19)).unwrap();
    let (velocity, spin) = (D3::Z * -950.0, D3::Z * 90.0);
    let state = sim.state(upper).unwrap();
    sim.set_state(upper, State { velocity, spin, last: (velocity, spin), ..state });
    run(&mut sim, 1.0);
    let height = position(&sim, upper).z - position(&sim, lower).z;
    assert!(height > 0.045, "{height:.3} mm above the other one");
}
