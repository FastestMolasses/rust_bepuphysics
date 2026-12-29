//! A small simulation wrapper for the integration tests.
#![allow(dead_code)] // Each test file uses a different part.

use glam::{Quat, Vec3};
use rust_bepuphysics::physics::body_description::BodyDescription;
use rust_bepuphysics::physics::body_properties::{BodyInertiaWide, BodyVelocityWide, RigidPose};
use rust_bepuphysics::physics::collidables::box_shape::Box as BoxShape;
use rust_bepuphysics::physics::collidables::collidable_reference::{
    CollidableMobility, CollidableReference,
};
use rust_bepuphysics::physics::collidables::shape::IConvexShape;
use rust_bepuphysics::physics::collidables::shapes::Shapes;
use rust_bepuphysics::physics::collision_detection::contact_manifold::{
    ConvexContactManifold, IContactManifold,
};
use rust_bepuphysics::physics::collision_detection::narrow_phase_callbacks::{
    INarrowPhaseCallbacks, PairMaterialProperties,
};
use rust_bepuphysics::physics::collision_detection::pair_cache::CollidablePair;
use rust_bepuphysics::physics::constraints::spring_settings::SpringSettings;
use rust_bepuphysics::physics::handles::BodyHandle;
use rust_bepuphysics::physics::pose_integration::{
    AngularIntegrationMode, IPoseIntegratorCallbacks,
};
use rust_bepuphysics::physics::simulation::Simulation;
use rust_bepuphysics::physics::solve_description::SolveDescription;
use rust_bepuphysics::physics::static_description::StaticDescription;
use rust_bepuphysics::utilities::memory::buffer_pool::BufferPool;
use rust_bepuphysics::utilities::quaternion_wide::QuaternionWide;
use rust_bepuphysics::utilities::vector::Vector;
use rust_bepuphysics::utilities::vector3_wide::Vector3Wide;

struct Gravity(Vec3);

impl IPoseIntegratorCallbacks for Gravity {
    fn angular_integration_mode(&self) -> AngularIntegrationMode {
        AngularIntegrationMode::Nonconserving
    }
    fn allow_substeps_for_unconstrained_bodies(&self) -> bool {
        false
    }
    fn integrate_velocity_for_kinematics(&self) -> bool {
        false
    }
    unsafe fn initialize(&mut self, _simulation: *mut u8) {}
    fn prepare_for_integration(&mut self, _dt: f32) {}
    fn integrate_velocity(
        &self,
        _body_indices: Vector<i32>,
        _position: Vector3Wide,
        _orientation: QuaternionWide,
        _local_inertia: BodyInertiaWide,
        _integration_mask: Vector<i32>,
        _worker_index: i32,
        dt: Vector<f32>,
        velocity: &mut BodyVelocityWide,
    ) {
        velocity.linear.x += Vector::<f32>::splat(self.0.x) * dt;
        velocity.linear.y += Vector::<f32>::splat(self.0.y) * dt;
        velocity.linear.z += Vector::<f32>::splat(self.0.z) * dt;
    }
}

struct Contacts {
    friction: f32,
    max_recovery_velocity: f32,
    spring: SpringSettings,
}

impl INarrowPhaseCallbacks for Contacts {
    fn initialize(&mut self, _simulation: *mut Simulation) {}

    fn allow_contact_generation(
        &self,
        _worker_index: i32,
        a: CollidableReference,
        b: CollidableReference,
        _speculative_margin: &mut f32,
    ) -> bool {
        // Contacts can only move dynamic bodies; any other pair would be pure cost.
        a.mobility() == CollidableMobility::Dynamic || b.mobility() == CollidableMobility::Dynamic
    }

    fn configure_contact_manifold<TManifold: IContactManifold>(
        &self,
        _worker_index: i32,
        _pair: CollidablePair,
        _manifold: &mut TManifold,
        material: &mut PairMaterialProperties,
    ) -> bool {
        material.friction_coefficient = self.friction;
        material.maximum_recovery_velocity = self.max_recovery_velocity;
        material.spring_settings = self.spring;
        true
    }

    fn allow_contact_generation_for_children(
        &self,
        _worker_index: i32,
        _pair: CollidablePair,
        _child_index_a: i32,
        _child_index_b: i32,
    ) -> bool {
        true
    }

    fn configure_child_contact_manifold(
        &self,
        _worker_index: i32,
        _pair: CollidablePair,
        _child_index_a: i32,
        _child_index_b: i32,
        _manifold: &mut ConvexContactManifold,
    ) -> bool {
        true
    }

    fn dispose(&mut self) {}
}

/// Position and velocity of one body at one moment.
#[derive(Clone, Copy, Debug)]
pub struct BodyState {
    pub position: Vec3,
    pub linear: Vec3,
    pub angular: Vec3,
}

impl BodyState {
    pub fn is_finite(&self) -> bool {
        self.position.is_finite() && self.linear.is_finite() && self.angular.is_finite()
    }

    pub fn speed(&self) -> f32 {
        self.linear.length()
    }
}

/// A single-threaded simulation that remembers its bodies in the order they were added.
pub struct TestSim {
    pub simulation: Box<Simulation>,
    pool: *mut BufferPool,
    bodies: Vec<BodyHandle>,
}

impl TestSim {
    pub fn new() -> Self {
        Self::with_config(
            Vec3::new(0.0, -10.0, 0.0),
            SolveDescription::with_defaults(8, 1),
            1.0,
        )
    }

    pub fn with_config(gravity: Vec3, solve: SolveDescription, friction: f32) -> Self {
        let pool = Box::into_raw(Box::new(BufferPool::new_default()));
        let contacts = Contacts {
            friction,
            max_recovery_velocity: 2.0,
            spring: SpringSettings::new(30.0, 1.0),
        };
        let simulation = unsafe {
            Simulation::create(pool, contacts, Gravity(gravity), solve, None, None, None)
        };
        Self {
            simulation,
            pool,
            bodies: Vec::new(),
        }
    }

    fn shapes(&mut self) -> &mut Shapes {
        unsafe { &mut *self.simulation.shapes.cast::<Shapes>() }
    }

    pub fn add_static_box(&mut self, width: f32, height: f32, length: f32, position: Vec3) {
        let shape = self.shapes().add(&BoxShape::new(width, height, length));
        let pose = RigidPose::new(position, Quat::IDENTITY);
        let description = StaticDescription::with_discrete(pose, shape);
        unsafe { &mut *self.simulation.statics }.add(&description);
    }

    pub fn add_dynamic<S: IConvexShape + Copy + Default + 'static>(
        &mut self,
        shape: &S,
        position: Vec3,
        mass: f32,
    ) -> BodyHandle {
        let pose = RigidPose::new(position, Quat::IDENTITY);
        let description =
            BodyDescription::create_convex_dynamic_no_velocity(pose, mass, self.shapes(), shape);
        let handle = unsafe { &mut *self.simulation.bodies }.add(&description);
        self.bodies.push(handle);
        handle
    }

    pub fn step(&mut self, dt: f32) {
        unsafe { self.simulation.timestep(dt, None) };
    }

    pub fn step_n(&mut self, count: usize, dt: f32) {
        for _ in 0..count {
            self.step(dt);
        }
    }

    pub fn body_state(&self, handle: BodyHandle) -> BodyState {
        let bodies = unsafe { &*self.simulation.bodies };
        let location = bodies.handle_to_location.get(handle.0);
        let set = bodies.sets.get(location.set_index);
        let motion = &set.dynamics_state.get(location.index).motion;
        BodyState {
            position: motion.pose.position,
            linear: motion.velocity.linear,
            angular: motion.velocity.angular,
        }
    }

    /// Every body, in the order it was added.
    pub fn snapshot(&self) -> Vec<BodyState> {
        self.bodies.iter().map(|&b| self.body_state(b)).collect()
    }

    /// Disposes the simulation and fails if it did not give all its memory back.
    pub fn dispose_and_check_pool(mut self) {
        // SAFETY: Consuming the test fixture excludes further simulation use.
        unsafe { self.simulation.dispose() };
        // SAFETY: with_config transferred this box once and disposal released all users.
        let mut pool = unsafe { Box::from_raw(self.pool) };
        pool.assert_empty();
        pool.clear();
    }
}

pub fn assert_all_finite(states: &[BodyState], when: &str) {
    for (i, state) in states.iter().enumerate() {
        assert!(
            state.is_finite(),
            "{when}: body {i} is not finite: {state:?}"
        );
    }
}

pub fn assert_above(states: &[BodyState], height: f32, when: &str) {
    for (i, state) in states.iter().enumerate() {
        assert!(
            state.position.y > height,
            "{when}: body {i} is below {height}: {state:?}"
        );
    }
}

pub fn assert_at_rest(states: &[BodyState], linear: f32, angular: f32, when: &str) {
    for (i, state) in states.iter().enumerate() {
        assert!(
            state.linear.length() < linear && state.angular.length() < angular,
            "{when}: body {i} still moves: {state:?}"
        );
    }
}
