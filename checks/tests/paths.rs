//! Paths that the small simulations in `single_body.rs` do not reach.
#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../tests/common/mod.rs"]
mod common;

use common::*;
use glam::Vec3;
use rust_bepuphysics::physics::collidables::box_shape::{Box as BoxShape, BoxWide};
use rust_bepuphysics::physics::collidables::shape::{IConvexShape, IShapeWide};
use rust_bepuphysics::physics::collidables::sphere::Sphere;
use rust_bepuphysics::physics::solve_description::SolveDescription;
use rust_bepuphysics::utilities::quaternion_wide::QuaternionWide;
use rust_bepuphysics::utilities::thread_dispatcher::ThreadDispatcher;
use rust_bepuphysics::utilities::vector::Vector;
use rust_bepuphysics::utilities::vector3_wide::Vector3Wide;

const DT: f32 = 1.0 / 60.0;

/// A box that is thin in any direction sweeps the most when it spins.
#[test]
fn box_expansion_uses_the_thinnest_side() {
    for size in [[0.1, 1.0, 2.0], [2.0, 0.1, 1.0], [1.0, 2.0, 0.1]] {
        let shape = BoxShape::new(size[0], size[1], size[2]);
        let [x, y, z] = size.map(|side| 0.5 * side);
        let radius = (x * x + y * y + z * z).sqrt();
        let expansion = radius - x.min(y).min(z);

        let (mut scalar_radius, mut scalar_expansion) = (0.0, 0.0);
        shape.compute_angular_expansion_data(&mut scalar_radius, &mut scalar_expansion);
        assert!((scalar_radius - radius).abs() < 1e-5, "{size:?}");
        assert!(
            (scalar_expansion - expansion).abs() < 1e-5,
            "{size:?}: {scalar_expansion} instead of {expansion}"
        );

        let mut wide = BoxWide::default();
        wide.broadcast(&shape);
        let mut orientation = QuaternionWide::default();
        orientation.w = Vector::<f32>::splat(1.0);
        let (mut wide_radius, mut wide_expansion) = Default::default();
        let (mut min, mut max) = (Vector3Wide::default(), Vector3Wide::default());
        wide.get_bounds(
            &mut orientation,
            Vector::<f32>::LEN as i32,
            &mut wide_radius,
            &mut wide_expansion,
            &mut min,
            &mut max,
        );
        assert!((wide_radius[0] - radius).abs() < 1e-5, "{size:?}");
        assert!(
            (wide_expansion[0] - expansion).abs() < 1e-5,
            "{size:?}: {} instead of {expansion}",
            wide_expansion[0]
        );
    }
}

/// With one ordinary batch, most contacts of a chain land in the fallback batch, whose bundles
/// have holes in the middle and move when bodies leave. Under Miri this needs
/// `--features glam/core-simd` and `-Zmiri-disable-stacked-borrows`: removing a body with contacts
/// still breaks the aliasing rules, because `Bodies` and `Solver` point at each other.
#[test]
fn fallback_batch() {
    let mut solve = SolveDescription::with_defaults(2, 1);
    solve.fallback_batch_threshold = 1;
    let mut sim = TestSim::with_config(Vec3::ZERO, solve, 1.0);
    let chain: Vec<_> = (0..7)
        .map(|i| sim.add_dynamic(&Sphere::new(0.5), 0.98 * i as f32 * Vec3::X, 1.0))
        .collect();
    let solver = sim.simulation.solver;
    sim.step_n(2, DT);
    let batches = unsafe { (*solver).active_set().batches.count };
    assert_eq!(batches, 2, "The fallback batch must be in use");
    unsafe { (*solver).scale_active_accumulated_impulses(0.5) };
    for removed in [2, 5] {
        unsafe { (*sim.simulation.bodies).remove(chain[removed]) };
        sim.step(DT);
    }
    for kept in [0, 1, 3, 4, 6] {
        let state = sim.body_state(chain[kept]);
        assert!(state.is_finite() && state.speed() < 5.0, "{state:?}");
    }
    sim.dispose_and_check_pool();
}

/// Run this one under ThreadSanitizer too.
#[test]
#[cfg_attr(miri, ignore = "Too slow to interpret")]
fn threads_do_not_change_the_result() {
    let run = |threads| {
        let dispatcher = ThreadDispatcher::new(threads, 16384);
        let solve = SolveDescription::with_defaults(4, 1);
        let mut sim = TestSim::with_config(Vec3::new(0.0, -10.0, 0.0), solve, 1.0);
        sim.simulation.deterministic = true;
        sim.add_static_box(40.0, 1.0, 40.0, Vec3::new(0.0, -0.5, 0.0));
        for i in 0..400 {
            let (x, y, z) = ((i % 8) as f32, (i / 64) as f32, (i / 8 % 8) as f32);
            let shape = BoxShape::new(0.6 + (i % 5) as f32 * 0.1, 0.8, 0.9);
            let position = Vec3::new(x * 1.05 + y * 0.13, 0.5 + y * 0.95, z * 1.05);
            sim.add_dynamic(&shape, position, 1.0);
        }
        for _ in 0..40 {
            sim.simulation.timestep(DT, Some(&dispatcher));
        }
        let positions: Vec<_> = sim.snapshot().iter().map(|body| body.position).collect();
        sim.dispose_and_check_pool();
        positions
    };
    assert_eq!(run(1), run(6));
}

/// When many pairs separate at once, the list of removed pairs outgrows its first block, which must go
/// back to the pool that it came from.
#[test]
#[cfg_attr(miri, ignore = "Too slow to interpret")]
fn many_pairs_separate_at_once() {
    for (threads, deterministic) in [(1, false), (1, true), (4, false), (4, true)] {
        let dispatcher = ThreadDispatcher::new(threads, 16384);
        let solve = SolveDescription::with_defaults(2, 1);
        let mut sim = TestSim::with_config(Vec3::ZERO, solve, 1.0);
        sim.simulation.deterministic = deterministic;
        for i in 0..1000 {
            let (x, y, z) = ((i % 10) as f32, (i / 100) as f32, (i / 10 % 10) as f32);
            sim.add_dynamic(&Sphere::new(0.5), 0.98 * Vec3::new(x, y, z), 1.0);
        }
        for _ in 0..3 {
            for scale in [1.0, 3.0, 1.0 / 3.0] {
                let bodies = unsafe { (*sim.simulation.bodies).active_set_mut() };
                for i in 0..bodies.count {
                    bodies.dynamics_state.get_mut(i).motion.pose.position *= scale;
                }
                sim.simulation.timestep(DT, Some(&dispatcher));
            }
        }
        assert_all_finite(&sim.snapshot(), "after separating");
        sim.dispose_and_check_pool();
    }
}
