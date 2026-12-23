//! Tight-clearance scenes that verify the accuracy and measure the speed. Usage: spike [scene]

use gerasim_core::geom::{D3, Part, V3};
use gerasim_core::shapes::*;
use gerasim_core::sim::*;
use glam::DQuat;
use std::time::Instant;

fn add(sim: &mut Sim, parts: Vec<Part>, at: D3, turn: D3, fixed: bool) -> BodyId {
    // The parts are symmetric or centered, so the frame of the model is that of the body plus an offset.
    let id = sim.drop_body(parts, Mass::Density(1000.0), [0.0; 2], 0.0).unwrap();
    let rotation = DQuat::from_scaled_axis(turn);
    let center = -sim.body(id).unwrap().origin.as_dvec3();
    sim.set_pose(id, at + rotation * center, rotation);
    sim.set_fixed(id, fixed);
    id
}

/// Runs the scene; `error` returns the violation of the ideal geometry, mm, for the pose of the model.
fn run(name: &str, sim: &mut Sim, id: BodyId, seconds: f64, error: impl Fn(D3, DQuat) -> f64) {
    let steps = (seconds * RATE) as usize;
    let (mut worst, mut when, mut late, mut slowest, mut contacts) = (0.0_f64, 0.0, 0.0_f64, 0.0_f64, 0);
    let (mut iterations, mut most, mut failures) = (0, 0, 0);
    let mut active = 0;
    let mut busy = 0.0;
    for i in 0..steps {
        if sim.is_idle() {
            break;
        }
        active += 1;
        let t = Instant::now();
        sim.step();
        let t = t.elapsed().as_secs_f64();
        busy += t;
        slowest = slowest.max(t);
        contacts = contacts.max(sim.num_contacts);
        iterations += sim.stats.iterations;
        most = most.max(sim.stats.iterations);
        failures += !sim.stats.converged as u32;
        let b = sim.body(id).unwrap();
        let e = error(b.point(b.origin), b.rotation);
        if e > worst {
            (worst, when) = (e, i as f64 / RATE);
        }
        if i > steps / 2 {
            late = late.max(e);
        }
    }
    let b = sim.body(id).unwrap();
    println!(
        "{name}: at {:.4} mm, max error {worst:.4} at {when:.3} s, late {late:.4}, active {:.2} s, contacts {contacts}, \
         iterations avg {:.1} max {most} failed {failures}, step avg {:.0} us max {:.0} us",
        b.point(b.origin),
        active as f64 / RATE,
        iterations as f64 / active as f64,
        busy / active as f64 * 1e6,
        slowest * 1e6
    );
}

fn main() {
    let only = std::env::args().nth(1).unwrap_or_default();
    let on = |n: &str| n.starts_with(&only);

    if on("box") {
        let mut s = Sim::default();
        add(&mut s, vec![cuboid(V3::new(-50., -50., 0.), V3::new(50., 50., 10.))], D3::ZERO, D3::ZERO, true);
        let b = add(
            &mut s,
            vec![cuboid(V3::splat(-10.), V3::splat(10.))],
            D3::new(0., 0., 60.),
            D3::new(0.3, 0.2, 0.1),
            false,
        );
        run("box", &mut s, b, 4.0, |p, q| {
            let reach = 10.0 * D3::AXES.iter().map(|&a| (q * a).z.abs()).sum::<f64>();
            10.0 - (p.z - reach)
        });
    }

    for c in [0.1, 0.05, 0.02] {
        let name = format!("peg {c}");
        if on(&name) {
            let mut s = Sim::default();
            let n = segments(3.0, 0.002);
            add(&mut s, vec![plate_with_hole(10., 3., 0., 10., n)], D3::ZERO, D3::ZERO, true);
            let peg = vec![cylinder(3.0 - c, -10., 10., n)];
            let c = c as f64;
            let peg = add(&mut s, peg, D3::new(0.8 * c, 0.0, 25.0), D3::new(0.0, 0.0, 0.05), false);
            run(&name, &mut s, peg, 4.0, |p, q| {
                // Radial overshoot of the axis at both ends of the hole that the peg has reached.
                let axis = q * D3::Z;
                let mut e = -(p.z - 10.0 * axis.z.abs());
                for z in [0.0, 10.0] {
                    let k = (z - p.z) / axis.z;
                    if k.abs() < 10.0 {
                        e = e.max((p + axis * k).truncate().length() - c);
                    }
                }
                e
            });
        }
    }

    if on("enclosure") {
        let mut s = Sim::default();
        let c = 0.1;
        add(&mut s, enclosure(V3::new(100.0, 80.0, 25.0), 2.0, 5.0), D3::new(0., 0., 2.), D3::ZERO, true);
        let (x, y) = (50.0 - c, 40.0 - c);
        let board = vec![cuboid(V3::new(-x, -y, -0.8), V3::new(x, y, 0.8))];
        let b = add(&mut s, board, D3::new(0.05, 0.05, 130.0), D3::ZERO, false);
        let (x, y) = (x as f64, y as f64);
        run("enclosure", &mut s, b, 4.0, |p, q| {
            let mut e = 0.0_f64;
            for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
                let w = q * D3::new(sx * x, sy * y, -0.8) + p;
                if w.z < 27.0 {
                    e = e.max(w.x.abs() - 50.0).max(w.y.abs() - 40.0);
                }
                e = e.max(7.0 - (q * D3::new(sx * 45.0, sy * 35.0, -0.8) + p).z);
            }
            e
        });
    }

    if on("shim") {
        let mut s = Sim::default();
        s.drop_body(
            vec![cuboid(V3::new(-5., -5., -1.), V3::new(5., 5., 1.))],
            Mass::Total(0.1),
            [0.0; 2],
            0.1,
        );
        let load = vec![cuboid(V3::new(-25., -25., -10.), V3::new(25., 25., 10.))];
        let load = s.drop_body(load, Mass::Total(1000.0), [0.0; 2], 2.0).unwrap();
        run("shim", &mut s, load, 4.0, |p, _| 12.0 - p.z);
    }

    if on("hinge") {
        let mut s = Sim::default();
        let c = 0.1;
        let n = segments(2.0, 0.002);
        // The pin is along Y; the knuckles alternate between the fixed base and the swinging arm.
        let turn = |p: Part| Part { verts: p.verts.iter().map(|v| V3::new(v.x, -v.z, v.y)).collect(), ..p };
        let knuckle = |a, b| turn(plate_with_hole(4.0, 2.0, a, b, n));
        let at = D3::new(0.0, 0.0, 50.0);
        add(&mut s, vec![knuckle(-15.0, -5.2), knuckle(5.2, 15.0)], at, D3::ZERO, true);
        let head = |a, b| turn(cylinder(3.0, a, b, 32));
        let pin = vec![turn(cylinder(2.0 - c, -16.0, 16.0, n)), head(-17.0, -16.0), head(16.0, 17.0)];
        add(&mut s, pin, at, D3::ZERO, false);
        let arm = vec![knuckle(-5.0, 5.0), cuboid(V3::new(4.0, -5.0, -1.0), V3::new(40.0, 5.0, 1.0))];
        let arm = add(&mut s, arm, at, D3::ZERO, false);
        run("hinge", &mut s, arm, 6.0, |p, _| {
            // The arm hangs on the pin, which hangs on the base: twice the clearance.
            let d = p - at;
            (d.with_y(0.0).length() - 0.2).max(d.y.abs() - 0.2)
        });
    }
}
