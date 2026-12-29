//! The smallest simulations, small enough for Miri to step through.
#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../tests/common/mod.rs"]
mod common;

use common::*;
use glam::Vec3;
use rust_bepuphysics::physics::collidables::box_shape::Box as BoxShape;

#[test]
fn a_box_falls() {
    let mut sim = TestSim::new();
    let body = sim.add_dynamic(&BoxShape::new(1.0, 1.0, 1.0), Vec3::new(0.0, 5.0, 0.0), 1.0);
    sim.step_n(3, 1.0 / 60.0);
    let state = sim.body_state(body);
    assert!(state.is_finite() && state.position.y < 5.0, "{state:?}");
    sim.dispose_and_check_pool();
}

#[test]
fn a_box_lands_on_a_static_box() {
    let mut sim = TestSim::new();
    sim.add_static_box(10.0, 1.0, 10.0, Vec3::new(0.0, -0.5, 0.0));
    let body = sim.add_dynamic(
        &BoxShape::new(1.0, 1.0, 1.0),
        Vec3::new(0.0, 0.52, 0.0),
        1.0,
    );
    sim.step_n(10, 1.0 / 60.0);
    let state = sim.body_state(body);
    assert!((state.position.y - 0.5).abs() < 0.05, "{state:?}");
    sim.dispose_and_check_pool();
}

use rust_bepuphysics::physics::collidables::capsule::Capsule;
use rust_bepuphysics::physics::collidables::sphere::Sphere;
use rust_bepuphysics::physics::solve_description::SolveDescription;

const DT: f32 = 1.0 / 60.0;

#[test]
fn sphere_on_floor() {
    let mut sim = TestSim::new();
    sim.add_static_box(10.0, 1.0, 10.0, -0.5 * Vec3::Y);
    let ball = sim.add_dynamic(&Sphere::new(0.5), 0.5 * Vec3::Y, 1.0);
    sim.step_n(3, DT);
    let state = sim.body_state(ball);
    assert!(
        state.is_finite() && state.position.y >= 0.499 && state.speed() < 0.01,
        "{state:?}"
    );
    sim.dispose_and_check_pool();
}

#[test]
fn capsule_on_floor() {
    let mut sim = TestSim::new();
    sim.add_static_box(10.0, 1.0, 10.0, -0.5 * Vec3::Y);
    let capsule = sim.add_dynamic(&Capsule::new(0.25, 1.0), 0.75 * Vec3::Y, 1.0);
    sim.step_n(3, DT);
    let state = sim.body_state(capsule);
    assert!(
        state.is_finite() && state.position.y >= 0.749 && state.speed() < 0.01,
        "{state:?}"
    );
    sim.dispose_and_check_pool();
}

#[test]
fn two_stacked_boxes() {
    let mut sim = TestSim::new();
    sim.add_static_box(10.0, 1.0, 10.0, -0.5 * Vec3::Y);
    let shape = BoxShape::new(1.0, 1.0, 1.0);
    let lower = sim.add_dynamic(&shape, 0.5 * Vec3::Y, 1.0);
    let upper = sim.add_dynamic(&shape, 1.5 * Vec3::Y, 1.0);
    sim.step_n(3, DT);
    for (body, height) in [(lower, 0.5), (upper, 1.5)] {
        let state = sim.body_state(body);
        assert!(
            state.is_finite() && (state.position.y - height).abs() < 0.005,
            "{state:?}"
        );
    }
    sim.dispose_and_check_pool();
}

#[test]
fn a_body_sleeps_and_wakes() {
    let mut sim = TestSim::with_config(Vec3::ZERO, SolveDescription::with_defaults(1, 1), 1.0);
    let body = sim.add_dynamic(&Sphere::new(0.5), Vec3::Y, 1.0);
    let bodies = sim.simulation.bodies;
    let reference = || unsafe { (*bodies).get_body_reference(body) };
    reference().activity_mut().minimum_timesteps_under_threshold = 1;
    assert!(reference().awake());
    sim.step_n(3, DT);
    assert!(!reference().awake());
    reference().set_awake(true);
    assert!(reference().awake());
    sim.step(DT);
    assert_eq!(sim.body_state(body).position, Vec3::Y);
    sim.dispose_and_check_pool();
}

#[test]
fn remove_and_replace_a_body() {
    let mut sim = TestSim::new();
    let sphere = Sphere::new(0.5);
    let first = sim.add_dynamic(&sphere, Vec3::ZERO, 1.0);
    let survivor = sim.add_dynamic(&sphere, 4.0 * Vec3::Y, 1.0);
    sim.step(DT);
    unsafe {
        (*sim.simulation.bodies).remove(first);
        assert!(!(*sim.simulation.bodies).body_exists(first));
    }
    sim.step(DT);
    let last = sim.add_dynamic(&sphere, 8.0 * Vec3::Y, 1.0);
    sim.step(DT);
    let a = sim.body_state(survivor);
    let b = sim.body_state(last);
    assert!(
        a.is_finite() && (3.97..4.0).contains(&a.position.y),
        "{a:?}"
    );
    assert!(
        b.is_finite() && (7.99..8.0).contains(&b.position.y),
        "{b:?}"
    );
    sim.dispose_and_check_pool();
}
