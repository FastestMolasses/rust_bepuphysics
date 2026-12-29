//! Many islands that sleep, wake, and lose bodies while several threads work on them. Made for
//! ThreadSanitizer: `RUSTFLAGS=-Zsanitizer=thread cargo test -Zbuild-std --target <host> --test threads`.
#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../tests/common/mod.rs"]
mod common;

use common::*;
use glam::Vec3;
use rust_bepuphysics::physics::collidables::box_shape::Box as BoxShape;
use rust_bepuphysics::physics::collidables::sphere::Sphere;
use rust_bepuphysics::physics::solve_description::SolveDescription;
use rust_bepuphysics::utilities::thread_dispatcher::{IThreadDispatcher, ThreadDispatcher};

const DT: f32 = 1.0 / 60.0;

/// What the run did, so that a test which stopped doing anything fails.
#[derive(Debug, Default, PartialEq)]
struct Seen {
    most_asleep: usize,
    woken: usize,
    most_batches: i32,
}

/// Stacks of three boxes fall asleep. Then rows of them are hit, and some lose their middle box while
/// they sleep and others while they are awake.
fn run(threads: i32, fallback: i32, rounds: usize) -> (Vec<[u32; 3]>, Seen) {
    let dispatcher = ThreadDispatcher::new(threads, 16384);
    let mut solve = SolveDescription::with_defaults(2, 2);
    solve.fallback_batch_threshold = fallback;
    let mut sim = TestSim::with_config(-10.0 * Vec3::Y, solve, 1.0);
    sim.simulation.deterministic = true;
    let sleeper = unsafe { &mut *sim.simulation.sleeper };
    sleeper.tested_fraction_per_frame = 1.0;
    sleeper.target_slept_fraction = 1.0;
    sleeper.target_traversed_fraction = 1.0;
    sim.add_static_box(200.0, 1.0, 200.0, -0.5 * Vec3::Y);

    let bodies = sim.simulation.bodies;
    let mut stacks = Vec::new();
    for i in 0..100 {
        let at = Vec3::new((i % 10) as f32 * 2.5, 0.0, (i / 10) as f32 * 2.5);
        let stack = [0, 1, 2].map(|level| {
            let place = at + (0.5 + 0.99 * level as f32) * Vec3::Y;
            sim.add_dynamic(&BoxShape::new(1.0, 1.0, 1.0), place, 1.0)
        });
        for body in stack {
            let reference = unsafe { (*bodies).get_body_reference(body) };
            reference.activity_mut().minimum_timesteps_under_threshold = 4;
            reference.activity_mut().sleep_threshold = 0.05;
        }
        stacks.push(stack);
    }

    let awake = |body| unsafe { (*bodies).get_body_reference(body) }.awake();
    let mut kept: Vec<_> = stacks.iter().flatten().copied().collect();
    let mut seen = Seen::default();
    for round in 0..rounds {
        for _ in 0..30 {
            sim.simulation.timestep(DT, Some(&dispatcher));
            let batches = unsafe { (*sim.simulation.solver).active_set() }.batches.count;
            seen.most_batches = seen.most_batches.max(batches);
        }
        let asleep: Vec<bool> = kept.iter().map(|&body| !awake(body)).collect();
        seen.most_asleep = seen.most_asleep.max(asleep.iter().filter(|&&is| is).count());

        // One heavy ball for every other stack of this round, so that many islands wake in one step.
        let balls: Vec<_> = (0..50)
            .map(|i| {
                let stack = 2 * i + round % 2;
                let at = Vec3::new((stack % 10) as f32 * 2.5, 3.9, (stack / 10) as f32 * 2.5);
                let ball = sim.add_dynamic(&Sphere::new(0.5), at, 4.0);
                let reference = unsafe { (*bodies).get_body_reference(ball) };
                reference.velocity_mut().linear = Vec3::new(1.0, -12.0, 0.5);
                ball
            })
            .collect();
        for _ in 0..8 {
            sim.simulation.timestep(DT, Some(&dispatcher));
        }
        let was_asleep = kept.iter().zip(&asleep).filter(|&(_, &is)| is);
        seen.woken += was_asleep.filter(|&(&body, _)| awake(body)).count();

        for (i, stack) in stacks.iter().enumerate() {
            if i % 10 == round && kept.contains(&stack[1]) {
                unsafe { (*bodies).remove(stack[1]) };
                kept.retain(|&body| body != stack[1]);
            }
        }
        for ball in balls {
            unsafe { (*bodies).remove(ball) };
        }
    }
    let places = kept
        .iter()
        .map(|&body| {
            let state = sim.body_state(body);
            assert!(state.is_finite(), "{state:?}");
            state.position.to_array().map(f32::to_bits)
        })
        .collect();
    #[cfg(debug_assertions)]
    for worker in 0..threads {
        // SAFETY: The step joined all workers.
        unsafe { dispatcher.worker_pool(worker) }.assert_empty();
    }
    sim.dispose_and_check_pool();
    (places, seen)
}

#[test]
#[cfg_attr(miri, ignore = "Too slow to interpret")]
fn islands_sleep_wake_and_shrink_on_many_threads() {
    // With one ordinary batch, most contacts are in the fallback batch.
    for fallback in [64, 1] {
        let (alone, seen) = run(1, fallback, 4);
        assert!(seen.most_asleep > 100 && seen.woken > 50, "{seen:?}");
        assert!(fallback == 64 || seen.most_batches == 2, "{seen:?}");
        for threads in [2, 6] {
            let (places, same) = run(threads, fallback, 4);
            assert_eq!(seen, same, "{threads} threads, fallback {fallback}");
            assert!(alone == places, "{threads} threads move bodies elsewhere, fallback {fallback}");
        }
    }
}
