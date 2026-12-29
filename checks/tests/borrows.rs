//! Small scenes in which one object is reached in two ways at once: through its owner, and through a
//! pointer that another object keeps. Made for Miri with Tree Borrows.
#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../tests/common/mod.rs"]
mod common;

use common::TestSim;
use glam::{Quat, Vec3};
use rust_bepuphysics::physics::{
    body_description::{BodyActivityDescription, BodyDescription},
    body_properties::{BodyInertia, RigidPose},
    collidables::{collidable::ContinuousDetection, shapes::Shapes, sphere::Sphere},
    handles::BodyHandle,
    solve_description::SolveDescription,
};
use rust_bepuphysics::utilities::thread_dispatcher::ThreadDispatcher;
const DT: f32 = 1.0 / 60.0;

fn scene(gravity: f32) -> TestSim {
    TestSim::with_config(gravity * Vec3::Y, SolveDescription::with_defaults(1, 1), 1.)
}

fn add(sim: &mut TestSim, at: Vec3, velocity: Vec3, ccd: bool) -> BodyHandle {
    unsafe {
        let shapes = &mut *sim.simulation.shapes.cast::<Shapes>();
        let mut d = BodyDescription::create_convex_dynamic_no_velocity(
            RigidPose::new(at, Quat::IDENTITY),
            1.,
            shapes,
            &Sphere::new(0.5),
        );
        d.velocity.linear = velocity;
        d.activity = BodyActivityDescription::new(1., 1);
        if ccd {
            d.collidable.continuity = ContinuousDetection::continuous_default();
            d.collidable.maximum_speculative_margin = 0.01;
        }
        (*sim.simulation.bodies).add(&d)
    }
}

/// Whether a body is awake.
fn awake(sim: &TestSim, h: BodyHandle) -> bool {
    unsafe { (*sim.simulation.bodies).get_body_reference(h).awake() }
}

#[test]
fn fast_pairs_on_two_workers() {
    let dispatcher = ThreadDispatcher::new(2, 16384);
    let mut sim = scene(0.);
    for i in 0..20 {
        let x = 3. * i as f32;
        add(&mut sim, Vec3::new(x, 0., 0.), 100. * Vec3::Y, true);
        add(&mut sim, Vec3::new(x, 2., 0.), -100. * Vec3::Y, true);
    }
    // The balls would pass through each other within a step if nothing swept them.
    let bodies: Vec<_> = (0..40).map(BodyHandle).collect();
    for _ in 0..2 {
        sim.simulation.timestep(DT, Some(&dispatcher));
    }
    for pair in bodies.chunks(2) {
        let [low, high] = [pair[0], pair[1]].map(|body| sim.body_state(body).position.y);
        assert!(low < high, "{low} {high}");
    }
    sim.dispose_and_check_pool();
}

#[test]
fn removing_a_static_wakes_a_body_and_moves_a_static() {
    let mut sim = scene(0.);
    sim.add_static_box(1., 1., 1., Vec3::ZERO);
    let b = add(&mut sim, 0.99 * Vec3::Y, Vec3::ZERO, false);
    unsafe { (*sim.simulation.bodies).get_body_reference(b).set_awake(false) };
    assert!(!awake(&sim, b));
    sim.add_static_box(1., 1., 1., 50. * Vec3::X);
    unsafe { (*sim.simulation.statics).remove_at(0) };
    assert!(awake(&sim, b));
    sim.step(DT);
    sim.dispose_and_check_pool();
}

#[test]
fn a_body_with_two_contacts_becomes_kinematic() {
    let mut sim = scene(0.);
    sim.add_static_box(1., 1., 1., -0.99 * Vec3::Y);
    sim.add_static_box(1., 1., 1., 0.99 * Vec3::Y);
    let b = add(&mut sim, Vec3::ZERO, Vec3::ZERO, false);
    sim.step(DT);
    unsafe {
        assert_eq!((*sim.simulation.solver).count_constraints(), 2);
        (*sim.simulation.bodies).set_local_inertia(b, &BodyInertia::default());
        assert_eq!((*sim.simulation.solver).count_constraints(), 0);
    }
    sim.step(DT);
    sim.dispose_and_check_pool();
}

fn islands(deterministic: bool) {
    let dispatcher = ThreadDispatcher::new(2, 16384);
    let mut sim = scene(0.);
    sim.simulation.deterministic = deterministic;
    let mut bodies = Vec::new();
    for i in 0..4 {
        let x = 3. * i as f32;
        bodies.push(add(&mut sim, Vec3::new(x, 0., 0.), Vec3::ZERO, false));
        bodies.push(add(&mut sim, Vec3::new(x, 0.99, 0.), Vec3::ZERO, false));
    }
    let mut asleep = 0;
    for _ in 0..12 {
        sim.simulation.timestep(DT, Some(&dispatcher));
        asleep = bodies.iter().filter(|&&b| !awake(&sim, b)).count();
        if asleep == 8 {
            break;
        }
    }
    assert!(asleep >= 4);
    for i in 0..4 {
        add(&mut sim, Vec3::new(3. * i as f32, -0.99, 0.), 2. * Vec3::Y, false);
    }
    for _ in 0..2 {
        sim.simulation.timestep(DT, Some(&dispatcher));
    }
    let asleep = bodies.iter().filter(|&&b| !awake(&sim, b)).count();
    assert_eq!(asleep, 0);
    sim.dispose_and_check_pool();
}

#[test]
fn contacts_wake_islands_on_two_workers_in_order() {
    islands(true);
}

#[test]
fn contacts_wake_islands_on_two_workers_in_any_order() {
    islands(false);
}

#[test]
fn a_full_batch_of_bounds_is_computed_while_bodies_are_added() {
    let mut sim = scene(0.);
    for i in 0..17 {
        add(&mut sim, 3. * i as f32 * Vec3::X, Vec3::ZERO, false);
    }
    sim.step(DT);
    sim.dispose_and_check_pool();
}

#[test]
fn a_contact_wakes_an_island_on_one_thread() {
    let mut sim = scene(0.);
    let a = add(&mut sim, Vec3::ZERO, Vec3::ZERO, false);
    let b = add(&mut sim, 0.99 * Vec3::Y, Vec3::ZERO, false);
    sim.step(DT);
    unsafe { (*sim.simulation.bodies).get_body_reference(a).set_awake(false) };
    assert!(!awake(&sim, b));
    add(&mut sim, -0.99 * Vec3::Y, 2. * Vec3::Y, false);
    sim.step(DT);
    assert!(awake(&sim, a) && awake(&sim, b));
    sim.step(DT);
    sim.dispose_and_check_pool();
}
