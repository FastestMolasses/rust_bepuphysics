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
