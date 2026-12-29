//! Workers share one callback instance. A counter built with Cell would race.
//!
//! ```compile_fail,E0277
//! use std::cell::Cell;
//! use rust_bepuphysics::physics::{
//!     collidables::collidable_reference::CollidableReference,
//!     collision_detection::{
//!         contact_manifold::{IContactManifold, ConvexContactManifold},
//!         narrow_phase_callbacks::{INarrowPhaseCallbacks, PairMaterialProperties},
//!         pair_cache::CollidablePair,
//!     },
//!     simulation::Simulation,
//! };
//! struct CountPairs(Cell<u32>);
//! impl INarrowPhaseCallbacks for CountPairs {
//!     fn allow_contact_generation(&self, _: i32, _: CollidableReference,
//!         _: CollidableReference, _: &mut f32) -> bool {
//!         self.0.set(self.0.get() + 1);
//!         true
//!     }
//!     fn initialize(&mut self, _: *mut Simulation) {}
//!     fn dispose(&mut self) {}
//!     fn configure_contact_manifold<M: IContactManifold>(&self, _: i32,
//!         _: CollidablePair, _: &mut M, _: &mut PairMaterialProperties) -> bool { true }
//!     fn allow_contact_generation_for_children(&self, _: i32, _: CollidablePair,
//!         _: i32, _: i32) -> bool { true }
//!     fn configure_child_contact_manifold(&self, _: i32, _: CollidablePair,
//!         _: i32, _: i32, _: &mut ConvexContactManifold) -> bool { true }
//! }
//! ```
//!
//! Both callback bounds alone must allow sharing.
//!
//! ```
//! use rust_bepuphysics::physics::{
//!     collision_detection::narrow_phase_callbacks::INarrowPhaseCallbacks,
//!     pose_integration::IPoseIntegratorCallbacks,
//! };
//! fn shared<T: Sync>() {}
//! fn callbacks<N: INarrowPhaseCallbacks, P: IPoseIntegratorCallbacks>() {
//!     shared::<N>();
//!     shared::<P>();
//! }
//! ```
