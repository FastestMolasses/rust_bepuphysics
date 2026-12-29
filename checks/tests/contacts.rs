#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../tests/common/mod.rs"]
mod common;

use common::TestSim;
use glam::{Quat, Vec3};
use rust_bepuphysics::physics::{
    collidables::{shapes::Shapes, sphere::Sphere},
    solve_description::SolveDescription,
};
const DT: f32 = 1.0 / 60.0;

use rust_bepuphysics::physics::{
    body_properties::RigidPose,
    collidables::{
        big_compound::BigCompound,
        compound::{Compound, CompoundChild},
        convex_hull::ConvexHull,
        cylinder::Cylinder,
        mesh::Mesh,
        triangle::Triangle,
        typed_index::TypedIndex,
    },
    constraints::{
        center_distance_constraint::CenterDistanceConstraint, spring_settings::SpringSettings,
    },
    static_description::StaticDescription,
};
use rust_bepuphysics::utilities::thread_dispatcher::{IThreadDispatcher, ThreadDispatcher};

fn contact(build: impl FnOnce(&mut TestSim) -> (TypedIndex, f32)) {
    let mut sim = TestSim::with_config(-10.0 * Vec3::Y, SolveDescription::with_defaults(2, 1), 1.0);
    let (shape, top) = build(&mut sim);
    let floor = StaticDescription::with_discrete(RigidPose::new(Vec3::ZERO, Quat::IDENTITY), shape);
    // SAFETY: The test exclusively owns the simulation and registered this shape.
    let ground = unsafe { (*sim.simulation.statics).add(&floor) };
    let ball = sim.add_dynamic(&Sphere::new(0.5), Vec3::Y * (top + 0.48), 1.0);
    sim.step_n(2, DT);
    let supported = sim.body_state(ball);
    assert!(
        supported.is_finite() && supported.position.y > top + 0.48,
        "{supported:?}"
    );
    // SAFETY: Both handles are live and no workers are running. Removing the
    // static leaves the contact for the next freshness pass to retire.
    unsafe {
        assert_eq!((*sim.simulation.solver).count_constraints(), 1);
        (*sim.simulation.statics).remove(ground);
    }
    sim.step(DT);
    let falling = sim.body_state(ball);
    assert!((falling.linear.y - supported.linear.y + 10.0 * DT).abs() < 1e-4);
    // SAFETY: No remaining collidable uses this shape. Return its owned buffers once.
    unsafe {
        assert_eq!((*sim.simulation.solver).count_constraints(), 0);
        (*sim.simulation.shapes.cast::<Shapes>())
            .remove_and_dispose(&shape, &mut *sim.simulation.buffer_pool);
    }
    sim.dispose_and_check_pool();
}

fn face() -> Triangle {
    Triangle::new(
        Vec3::new(-2., 0., -2.),
        Vec3::new(2., 0., -2.),
        Vec3::new(0., 0., 2.),
    )
}

#[test]
fn cylinder() {
    // SAFETY: Setup owns the live shape registry.
    contact(|sim| unsafe {
        (
            (*sim.simulation.shapes.cast::<Shapes>()).add(&Cylinder::new(1., 1.)),
            0.5,
        )
    });
}

#[test]
fn triangle() {
    // SAFETY: Setup owns the live shape registry.
    contact(|sim| unsafe { ((*sim.simulation.shapes.cast::<Shapes>()).add(&face()), 0.) });
}

#[test]
fn convex_hull() {
    // SAFETY: The simulation owns the pool and the registry takes the hull's storage.
    contact(|sim| unsafe {
        let points = [
            Vec3::X,
            Vec3::NEG_X,
            Vec3::Y,
            Vec3::NEG_Y,
            Vec3::Z,
            Vec3::NEG_Z,
        ];
        let (hull, _) = ConvexHull::new(&points, &mut *sim.simulation.buffer_pool);
        (
            (*sim.simulation.shapes.cast::<Shapes>()).add_convex_hull(&hull),
            1.,
        )
    });
}

fn compound_floor(big: bool) {
    // SAFETY: Both children are initialized and registered before building the
    // compound. It owns the child buffer until removal.
    contact(|sim| unsafe {
        let shapes = &mut *sim.simulation.shapes.cast::<Shapes>();
        let child = shapes.add(&Sphere::new(0.5));
        let pool = sim.simulation.buffer_pool;
        let mut children = (*pool).take::<CompoundChild>(2);
        for (i, x) in [0., 2.].into_iter().enumerate() {
            let pose = RigidPose::new(x * Vec3::X, Quat::IDENTITY);
            *children.get_mut(i as i32) = CompoundChild::new(&pose, child);
        }
        let shape = if big {
            let compound = BigCompound::new(children, shapes, &mut *pool);
            shapes.add_big_compound(&compound)
        } else {
            shapes.add_compound(&Compound::new(children))
        };
        (shape, 0.5)
    });
}

#[test]
fn compound() {
    compound_floor(false);
}

#[test]
fn big_compound() {
    compound_floor(true);
}

#[test]
fn mesh() {
    // SAFETY: Mesh takes the initialized triangle buffer from the simulation pool.
    contact(|sim| unsafe {
        let pool = sim.simulation.buffer_pool;
        let mut triangles = (*pool).take::<Triangle>(1);
        *triangles.get_mut(0) = face();
        let surface = Mesh::new(triangles, Vec3::ONE, &mut *pool);
        (
            (*sim.simulation.shapes.cast::<Shapes>()).add_mesh(&surface),
            0.,
        )
    });
}

#[test]
fn connected_island() {
    remove_from_island(false);
}

#[test]
fn remove_sleeping_body() {
    remove_from_island(true);
}

fn remove_from_island(remove_asleep: bool) {
    let mut sim = TestSim::with_config(Vec3::ZERO, SolveDescription::with_defaults(2, 1), 1.0);
    let a = sim.add_dynamic(&Sphere::new(0.5), Vec3::ZERO, 1.);
    let b = sim.add_dynamic(&Sphere::new(0.5), (1. - f32::EPSILON) * Vec3::X, 1.);
    let solver = sim.simulation.solver;
    let bodies = sim.simulation.bodies;
    let joint = CenterDistanceConstraint {
        target_distance: 1.,
        spring_settings: SpringSettings::new(20., 1.),
    };
    // SAFETY: The test exclusively owns both active bodies and their solver.
    let handle = unsafe { (*solver).add_two_body(a, b, &joint) };
    sim.step(DT);
    // SAFETY: Both handles remain live until the final removal. Resolve each
    // reference anew after moving the island between sets.
    unsafe {
        assert_eq!((*solver).count_constraints(), 2);
        (*bodies).get_body_reference(a).set_awake(false);
        assert!(!(*bodies).get_body_reference(b).awake());
        (*bodies).get_body_reference(b).set_awake(true);
        assert!((*bodies).get_body_reference(a).awake());
    }
    sim.step(DT);
    assert!(
        (sim.body_state(a)
            .position
            .distance(sim.body_state(b).position)
            - 1.)
            .abs()
            < 1e-5
    );
    // SAFETY: Removal owns both the live joint and contact. Only b survives.
    unsafe {
        if remove_asleep {
            (*bodies).get_body_reference(a).set_awake(false);
            assert!(!(*bodies).get_body_reference(b).awake());
        }
        (*bodies).remove(a);
        assert!((*bodies).get_body_reference(b).awake());
        assert!(!(*solver).constraint_exists(handle));
        assert_eq!((*solver).count_constraints(), 0);
    }
    sim.step(DT);
    assert!(sim.body_state(b).speed() < 1e-4);
    sim.dispose_and_check_pool();
}

#[test]
fn remove_sleeping_joint() {
    let mut sim = TestSim::with_config(-Vec3::Y, SolveDescription::with_defaults(1, 1), 1.);
    let a = sim.add_dynamic(&Sphere::new(0.25), Vec3::ZERO, 1.);
    let b = sim.add_dynamic(&Sphere::new(0.25), Vec3::X, 1.);
    let solver = sim.simulation.solver;
    let bodies = sim.simulation.bodies;
    let joint = CenterDistanceConstraint {
        target_distance: 1.,
        spring_settings: SpringSettings::new(20., 1.),
    };
    // SAFETY: Both handles and the joint belong to this idle simulation.
    unsafe {
        let handle = (*solver).add_two_body(a, b, &joint);
        (*bodies).get_body_reference(a).set_awake(false);
        assert!(!(*bodies).get_body_reference(b).awake());
        (*solver).remove(handle);
        assert!(!(*solver).constraint_exists(handle));
    }
    sim.step(DT);
    for state in sim.snapshot() {
        assert!((state.linear.y + DT).abs() < 1e-5);
    }
    sim.dispose_and_check_pool();
}

#[test]
fn two_workers() {
    let dispatcher = ThreadDispatcher::new(2, 16384);
    let mut sim = TestSim::with_config(-10. * Vec3::Y, SolveDescription::with_defaults(1, 1), 1.);
    sim.simulation.deterministic = true;
    sim.add_static_box(20., 1., 10., -0.5 * Vec3::Y);
    for i in 0..5 {
        sim.add_dynamic(&Sphere::new(0.5), Vec3::new(1.2 * i as f32, 0.48, 0.), 1.);
    }
    for _ in 0..2 {
        sim.simulation.timestep(DT, Some(&dispatcher));
        #[cfg(debug_assertions)]
        for i in 0..dispatcher.thread_count() {
            // SAFETY: The step joined all workers. The borrow ends before the next step.
            unsafe { dispatcher.worker_pool(i) }.assert_empty();
        }
    }
    for state in sim.snapshot() {
        assert!(state.is_finite() && state.position.y > 0.48, "{state:?}");
    }
    sim.dispose_and_check_pool();
}

fn surface_pair(mesh_floor: bool, mesh_body: bool) {
    let mut sim = TestSim::with_config(Vec3::ZERO, SolveDescription::with_defaults(2, 1), 1.);
    let make = |mesh: bool, moving: bool| {
        // SAFETY: The test owns the registry and pool. Each shape takes
        // ownership of one initialized buffer and outlives its collidable.
        unsafe {
            let pool = sim.simulation.buffer_pool;
            let shapes = &mut *sim.simulation.shapes.cast::<Shapes>();
            if mesh {
                let mut triangles = (*pool).take::<Triangle>(1);
                *triangles.get_mut(0) = if moving {
                    // A downward facing triangle with one low corner.
                    Triangle::new(
                        Vec3::new(-0.4, 0.1, -0.3),
                        Vec3::new(0., -0.2, 0.6),
                        Vec3::new(0.4, 0.1, -0.3),
                    )
                } else {
                    face()
                };
                shapes.add_mesh(&Mesh::new(triangles, Vec3::ONE, &mut *pool))
            } else {
                let mut children = (*pool).take::<CompoundChild>(1);
                *children.get_mut(0) = CompoundChild::new(
                    &RigidPose::new(Vec3::ZERO, Quat::IDENTITY),
                    shapes.add(&Sphere::new(0.5)),
                );
                shapes.add_compound(&Compound::new(children))
            }
        }
    };
    let floor = make(mesh_floor, false);
    let moving = make(mesh_body, true);
    let height = (if mesh_floor { 0. } else { 0.5 }) + (if mesh_body { 0.2 } else { 0.5 });
    let ball = sim.add_dynamic(&Sphere::new(0.5), Vec3::Y * (height - 0.02), 1.);
    // SAFETY: Setup owns both collidables. The moving shape uses the sphere's
    // inertia and starts slightly embedded in the upward facing surface.
    let ground = unsafe {
        (*sim.simulation.bodies).get_body_reference(ball).set_shape(moving);
        (*sim.simulation.statics).add(&StaticDescription::with_discrete(
            RigidPose::new(Vec3::ZERO, Quat::IDENTITY), floor,
        ))
    };
    sim.step(DT);
    let state = sim.body_state(ball);
    assert!(state.is_finite() && state.linear.y > 0., "{state:?}");
    // SAFETY: Remove both collidables before releasing their private shapes.
    unsafe {
        (*sim.simulation.bodies).remove(ball);
        (*sim.simulation.statics).remove(ground);
        for shape in [moving, floor] {
            (*sim.simulation.shapes.cast::<Shapes>())
                .remove_and_dispose(&shape, &mut *sim.simulation.buffer_pool);
        }
    }
    sim.dispose_and_check_pool();
}

#[test]
fn mesh_mesh() {
    surface_pair(true, true);
}

#[test]
fn mesh_compound() {
    surface_pair(true, false);
}

#[test]
fn compound_compound() {
    surface_pair(false, false);
}
