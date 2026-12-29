#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../tests/common/mod.rs"]
mod common;

use common::TestSim;
use glam::Vec3;
use rust_bepuphysics::physics::{
    collidables::sphere::Sphere,
    constraints::{
        center_distance_constraint::CenterDistanceConstraint, spring_settings::SpringSettings,
    },
    solve_description::SolveDescription,
};
use rust_bepuphysics::utilities::{
    collections::quicklist::QuickList, thread_dispatcher::ThreadDispatcher,
};

const DT: f32 = 1. / 60.;

fn joint(distance: f32) -> CenterDistanceConstraint {
    CenterDistanceConstraint {
        target_distance: distance,
        spring_settings: SpringSettings::new(20., 1.),
    }
}

#[test]
fn split_gather_jobs() {
    let dispatcher = ThreadDispatcher::new(2, 16384);
    let mut sim = TestSim::with_config(-Vec3::Y, SolveDescription::with_defaults(1, 1), 1.);
    // Gather and wake both use floor(count / 64) jobs.
    let chain: Vec<_> = (0..128)
        .map(|i| sim.add_dynamic(&Sphere::new(0.25), Vec3::X * i as f32, 1.))
        .collect();
    let s = &mut sim.simulation;
    // SAFETY: The chain is active and exclusively owned. Each dispatch joins
    // before we read the new locations or reuse the scratch list.
    unsafe {
        for pair in chain.windows(2) {
            (*s.solver).add_two_body(pair[0], pair[1], &joint(1.));
        }
        let mut indices = QuickList::with_capacity(1, &mut *s.buffer_pool);
        indices.add_unsafely((*s.bodies).handle_to_location.get(chain[0].0).index);
        (*s.sleeper).sleep_bodies(&mut indices, Some(&dispatcher), true);
        let set = (*s.bodies).handle_to_location.get(chain[127].0).set_index;
        assert!(set > 0);
        assert_eq!((*s.bodies).sets.get(set).count, 128);
        indices.count = 0;
        indices.add_unsafely(set);
        (*s.awakener).awaken_sets(&mut indices, Some(&dispatcher));
        indices.dispose(&mut *s.buffer_pool);
        assert_eq!((*s.bodies).active_set().count, 128);
        assert_eq!((*s.solver).count_constraints(), 127);
    }
    sim.step(DT);
    for (i, body) in sim.snapshot().iter().enumerate() {
        assert_eq!(body.position.x, i as f32);
        assert!((body.linear.y + DT).abs() < 1e-6);
    }
    sim.dispose_and_check_pool();
}

#[test]
fn move_to_vacated_batch() {
    let dispatcher = ThreadDispatcher::new(2, 16384);
    let mut sim = TestSim::with_config(Vec3::ZERO, SolveDescription::with_defaults(1, 1), 1.);
    let [a, b, c] = [0., 1., 2.25].map(|x| sim.add_dynamic(&Sphere::new(0.2), x * Vec3::X, 1.));
    let s = &mut sim.simulation;
    // SAFETY: The idle solver owns both live joints. Compression joins before
    // the location is read again, and only the first handle is removed.
    unsafe {
        let first = (*s.solver).add_two_body(a, b, &joint(1.));
        let second = (*s.solver).add_two_body(b, c, &joint(1.));
        assert_eq!(
            (*s.solver).handle_to_constraint.get(second.0).batch_index,
            1
        );
        (*s.solver).remove(first);
        (*s.solver_batch_compressor).compress(&mut *s.buffer_pool, Some(&dispatcher), true);
        assert_eq!(
            (*s.solver).handle_to_constraint.get(second.0).batch_index,
            0
        );
    }
    sim.step(DT);
    assert!(sim.body_state(b).linear.x > 0.);
    assert!(sim.body_state(c).linear.x < 0.);
    assert_eq!(sim.body_state(a).speed(), 0.);
    sim.dispose_and_check_pool();
}

#[test]
fn new_contact_joins_islands() {
    let mut sim = TestSim::with_config(Vec3::ZERO, SolveDescription::with_defaults(2, 1), 1.);
    let [a, b, c, d] =
        [-2., 0., 0.98, 2.98].map(|x| sim.add_dynamic(&Sphere::new(0.5), x * Vec3::X, 1.));
    let bodies = sim.simulation.bodies;
    // SAFETY: Each joint connects two live bodies. Sleeping the second pair
    // leaves the first active until contact wakes the second.
    unsafe {
        (*sim.simulation.solver).add_two_body(a, b, &joint(2.));
        (*sim.simulation.solver).add_two_body(c, d, &joint(2.));
        (*bodies).get_body_reference(d).set_awake(false);
        assert!(!(*bodies).get_body_reference(c).awake());
        assert!((*bodies).get_body_reference(a).awake());
    }
    sim.step(DT);
    assert!(sim.body_state(b).linear.x < 0. && sim.body_state(c).linear.x > 0.);
    // SAFETY: The step joined. Resolve references anew after each set move.
    unsafe {
        assert!((*bodies).get_body_reference(d).awake());
        (*bodies).get_body_reference(a).set_awake(false);
        assert!(!(*bodies).get_body_reference(d).awake());
        (*bodies).get_body_reference(d).set_awake(true);
        assert!((*bodies).get_body_reference(a).awake());
    }
    sim.dispose_and_check_pool();
}
