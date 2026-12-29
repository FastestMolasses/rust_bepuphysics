//! Prints how long a step of 3,000 boxes takes, and a hash of where they end up.
//!
//! The hash must be the same for every thread count. A change that is not meant to alter the
//! simulation must not alter the hash either.
#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../../tests/common/mod.rs"]
mod common;

use common::*;
use glam::Vec3;
use rust_bepuphysics::physics::collidables::box_shape::Box as BoxShape;
use rust_bepuphysics::physics::solve_description::SolveDescription;
use rust_bepuphysics::utilities::thread_dispatcher::ThreadDispatcher;
use std::time::Instant;

fn pile() -> TestSim {
    let solve = SolveDescription::with_defaults(8, 1);
    let mut sim = TestSim::with_config(Vec3::new(0.0, -10.0, 0.0), solve, 1.0);
    sim.simulation.deterministic = true;
    sim.add_static_box(80.0, 1.0, 80.0, Vec3::new(0.0, -0.5, 0.0));
    for i in 0..3000 {
        let (x, y, z) = ((i % 16) as f32, (i / 256) as f32, (i / 16 % 16) as f32);
        let shape = BoxShape::new(0.6 + (i % 5) as f32 * 0.1, 0.8, 0.9);
        let position = Vec3::new(x * 1.05 + y * 0.13, 0.5 + y * 0.95, z * 1.05);
        sim.add_dynamic(&shape, position, 1.0 + (i % 7) as f32);
    }
    sim
}

fn main() {
    for threads in [1, 4, 7] {
        let dispatcher = ThreadDispatcher::new(threads, 16384);
        let mut times = Vec::new();
        let mut hash = 0;
        for _ in 0..8 {
            let mut sim = pile();
            for step in 0..150 {
                let start = Instant::now();
                sim.simulation.timestep(1.0 / 60.0, Some(&dispatcher));
                if step >= 10 {
                    times.push(start.elapsed().as_secs_f64() * 1e3);
                }
            }
            hash = sim
                .snapshot()
                .iter()
                .fold(0xcbf2_9ce4_8422_2325_u64, |hash, body| {
                    body.position.to_array().iter().fold(hash, |hash, value| {
                        (hash ^ u64::from(value.to_bits())).wrapping_mul(0x100_0000_01b3)
                    })
                });
            sim.dispose_and_check_pool();
        }
        times.sort_by(f64::total_cmp);
        let at = |share: f64| times[(times.len() as f64 * share) as usize];
        println!(
            "threads {threads}: p10 {:.3} ms, median {:.3} ms, hash {hash:016x}",
            at(0.1),
            at(0.5)
        );
    }
}
