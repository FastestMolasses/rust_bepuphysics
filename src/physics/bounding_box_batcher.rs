// Translated from BepuPhysics/BoundingBoxBatcher.cs (namespace BepuPhysics)

use crate::physics::bodies::Bodies;
use crate::physics::body_properties::{BodyVelocity, MotionState, RigidPose};
use crate::physics::bounding_box_helpers::BoundingBoxHelpers;
use crate::physics::collidables::shape::{
    initialize_internal_allocation, ICompoundShape, IConvexShape, IDisposableShape,
    INonConvexBounds, IShapeWide, WideAllocationScratch,
};
use crate::physics::collidables::shapes::{
    CompoundShapeBatch, ConvexShapeBatch, HomogeneousCompoundShapeBatch, ShapeBatch, Shapes,
};
use crate::physics::collidables::typed_index::TypedIndex;
use crate::physics::collision_detection::broad_phase::BroadPhase;
use crate::utilities::bounding_box::BoundingBox;
use crate::utilities::memory::buffer::Buffer;
use crate::utilities::memory::buffer_pool::BufferPool;
use crate::utilities::quaternion_wide::QuaternionWide;
use crate::utilities::vector::{HwMinMax, Vector};
use crate::utilities::vector3_wide::Vector3Wide;
use glam::Vec3;
use std::mem::MaybeUninit;
use std::simd::prelude::*;

use crate::physics::body_properties::BodyVelocityWide;
use std::simd::Select;

const VECTOR_WIDTH: usize = crate::utilities::vector::VECTOR_WIDTH;

/// Continuation data for a bounding box computation.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct BoundsContinuation {
    packed: u32,
}

impl BoundsContinuation {
    /// Gets the body index from the continuation.
    #[inline(always)]
    pub fn body_index(&self) -> i32 {
        (self.packed & 0x7FFFFFFF) as i32
    }

    /// Returns true if this continuation is for a compound child shape.
    #[inline(always)]
    pub fn compound_child(&self) -> bool {
        (self.packed & (1u32 << 31)) > 0
    }

    /// Creates a continuation for a top-level body.
    pub fn create_continuation(body_index: i32) -> Self {
        debug_assert!(body_index >= 0);
        Self {
            packed: body_index as u32,
        }
    }

    /// Creates a continuation for a compound child shape.
    pub fn create_compound_child_continuation(compound_body_index: i32) -> Self {
        debug_assert!(compound_body_index >= 0);
        Self {
            packed: (1u32 << 31) | (compound_body_index as u32),
        }
    }
}

/// A single bounding box computation instance.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct BoundingBoxInstance {
    pub shape_index: i32,
    pub continuation: BoundsContinuation,
}

/// A batch of bounding box computations for a single shape type.
#[derive(Default)]
pub struct BoundingBoxBatch {
    pub shape_indices: Buffer<i32>,
    pub continuations: Buffer<BoundsContinuation>,
    pub motion_states: Buffer<MotionState>,
    pub count: i32,
}

impl BoundingBoxBatch {
    pub fn allocated(&self) -> bool {
        self.shape_indices.allocated()
    }

    pub fn new(pool: &mut BufferPool, initial_capacity: i32) -> Self {
        let shape_indices = pool.take(initial_capacity);
        let continuations = pool.take(initial_capacity);
        let motion_states = pool.take(initial_capacity);
        Self {
            shape_indices,
            continuations,
            motion_states,
            count: 0,
        }
    }

    pub(crate) fn add(
        &mut self,
        shape_index: i32,
        pose: RigidPose,
        velocity: BodyVelocity,
        continuation: BoundsContinuation,
    ) {
        *self.shape_indices.get_mut(self.count) = shape_index;
        *self.continuations.get_mut(self.count) = continuation;
        let motion_state = self.motion_states.get_mut(self.count);
        motion_state.pose = pose;
        motion_state.velocity = velocity;
        self.count += 1;
    }

    pub fn dispose(&mut self, pool: &mut BufferPool) {
        if self.allocated() {
            pool.return_buffer(&mut self.shape_indices);
            pool.return_buffer(&mut self.continuations);
            pool.return_buffer(&mut self.motion_states);
            self.count = 0;
        }
    }
}

/// Batches bounding box computations across shape types and flushes them to the broad phase.
pub struct BoundingBoxBatcher {
    pub(crate) pool: *mut BufferPool,
    pub(crate) shapes: *mut Shapes,
    pub(crate) bodies: *mut Bodies,
    pub(crate) broad_phase: *mut BroadPhase,
    pub(crate) dt: f32,

    minimum_batch_index: i32,
    maximum_batch_index: i32,
    batches: Buffer<BoundingBoxBatch>,
}

pub const COLLIDABLES_PER_FLUSH: i32 = 16;

impl BoundingBoxBatcher {
    pub unsafe fn new(
        bodies: *mut Bodies,
        shapes: *mut Shapes,
        broad_phase: *mut BroadPhase,
        pool: *mut BufferPool,
        dt: f32,
    ) -> Self {
        let pool_ref = unsafe { &mut *pool };
        let shapes_ref = unsafe { &*shapes };
        let span = shapes_ref.registered_type_span() as i32;
        let mut batches: Buffer<BoundingBoxBatch> = pool_ref.take_at_least(span);
        batches.clear(0, span);
        Self {
            pool,
            shapes,
            bodies,
            broad_phase,
            dt,
            minimum_batch_index: span,
            maximum_batch_index: -1,
            batches,
        }
    }

    /// Executes a batch of convex shape bounding box computations using SIMD-width bundles.
    pub unsafe fn execute_convex_batch<TShape: IConvexShape + Copy + Default + 'static>(
        &mut self,
        shape_batch: &ConvexShapeBatch<TShape>,
    ) {
        // Bounds arithmetic reads the entire vector even on the first partial bundle.
        // Zero extents are finite here, and only active lanes are scattered.
        let mut shape_wide = TShape::Wide::default();
        // The allocation storage must outlive shape_wide.
        let mut alloc_scratch = MaybeUninit::<WideAllocationScratch>::uninit();
        let _spilled =
            initialize_internal_allocation(&mut shape_wide, &mut alloc_scratch, self.pool);

        let batch = self.batches.get(shape_batch.type_id());
        let shape_indices = &batch.shape_indices;
        let continuations = &batch.continuations;
        // Prediction partitions bodies by bundle. Only the current body's collidable
        // and leaf bounds are writable; the set and tree descriptors are shared.
        let active_set = (*self.bodies).active_set();
        let dt_wide = Vector::<f32>::splat(self.dt);
        let broad_phase = &*self.broad_phase;

        let mut minimum_margin_span = [0.0f32; VECTOR_WIDTH];
        let mut maximum_margin_span = [0.0f32; VECTOR_WIDTH];
        let mut allow_expansion_beyond_span = [0i32; VECTOR_WIDTH];

        let mut bundle_start_index = 0i32;
        while bundle_start_index < batch.count {
            let mut count_in_bundle = batch.count - bundle_start_index;
            if count_in_bundle > VECTOR_WIDTH as i32 {
                count_in_bundle = VECTOR_WIDTH as i32;
            }

            // Gather shapes and collidable margins into the wide bundle.
            for inner_index in 0..count_in_bundle {
                let index_in_batch = bundle_start_index + inner_index;
                let shape_index = *shape_indices.get(index_in_batch);
                let shape = shape_batch.get(shape_index as usize);
                shape_wide.write_slot(inner_index as usize, shape);
                let collidable = active_set
                    .collidables
                    .get(continuations.get(index_in_batch).body_index());
                minimum_margin_span[inner_index as usize] = collidable.minimum_speculative_margin;
                maximum_margin_span[inner_index as usize] = collidable.maximum_speculative_margin;
                allow_expansion_beyond_span[inner_index as usize] = if collidable
                    .continuity
                    .allow_expansion_beyond_speculative_margin()
                {
                    -1i32 // all-ones mask
                } else {
                    0i32
                };
            }

            // Transpose AOS motion states into SOA wide bundles.
            let motion_slice = batch
                .motion_states
                .slice_offset(bundle_start_index, count_in_bundle);
            let mut positions = MaybeUninit::<Vector3Wide>::uninit();
            let mut orientations = MaybeUninit::<QuaternionWide>::uninit();
            let mut velocities = MaybeUninit::<BodyVelocityWide>::uninit();
            Bodies::transpose_motion_states(
                &motion_slice,
                &mut *positions.as_mut_ptr(),
                &mut *orientations.as_mut_ptr(),
                &mut *velocities.as_mut_ptr(),
            );
            let positions = positions.assume_init();
            let mut orientations = orientations.assume_init();
            let velocities = velocities.assume_init();

            // Compute bounds from the wide shape bundle.
            let mut maximum_radius = Vector::<f32>::default();
            let mut maximum_angular_expansion = Vector::<f32>::default();
            let mut bundle_min = Vector3Wide::default();
            let mut bundle_max = Vector3Wide::default();
            shape_wide.get_bounds(
                &mut orientations,
                count_in_bundle,
                &mut maximum_radius,
                &mut maximum_angular_expansion,
                &mut bundle_min,
                &mut bundle_max,
            );

            // Compute angular bounds expansion and speculative margin (wide).
            let angular_bounds_expansion = BoundingBoxHelpers::get_angular_bounds_expansion_wide(
                velocities.angular.length(),
                dt_wide,
                maximum_radius,
                maximum_angular_expansion,
            );
            let mut speculative_margin =
                velocities.linear.length() * dt_wide + angular_bounds_expansion;

            let minimum_speculative_margin = Vector::<f32>::from_array(minimum_margin_span);
            let maximum_speculative_margin = Vector::<f32>::from_array(maximum_margin_span);
            let allow_expansion_beyond_speculative_margin =
                Vector::<i32>::from_array(allow_expansion_beyond_span);
            speculative_margin = minimum_speculative_margin
                .hw_max(maximum_speculative_margin.hw_min(speculative_margin));
            let f32_max_wide = Vector::<f32>::splat(f32::MAX);
            // ConditionalSelect: if mask bit is set (all-ones = -1), pick f32::MAX, else speculative_margin.
            let maximum_bounds_expansion = Vector::<i32>::from(
                allow_expansion_beyond_speculative_margin
                    .simd_ne(Vector::<i32>::splat(0))
                    .select(
                        f32_max_wide.to_bits().cast(),
                        speculative_margin.to_bits().cast(),
                    ),
            );
            let maximum_bounds_expansion =
                Vector::<f32>::from_bits(maximum_bounds_expansion.cast());

            // Compute bounds expansion from linear velocity + angular expansion.
            let mut min_expansion = Vector3Wide::default();
            let mut max_expansion = Vector3Wide::default();
            BoundingBoxHelpers::get_bounds_expansion_wide(
                &velocities.linear,
                dt_wide,
                angular_bounds_expansion,
                &mut min_expansion,
                &mut max_expansion,
            );
            // Clamp expansion to maximum allowed.
            let neg_max = -maximum_bounds_expansion;
            let clamped_min = Vector3Wide::max_scalar_new(&neg_max, &min_expansion);
            let clamped_max =
                Vector3Wide::min_scalar_new(&maximum_bounds_expansion, &max_expansion);
            min_expansion = clamped_min;
            max_expansion = clamped_max;

            // Apply position offsets.
            bundle_min = positions + (bundle_min + min_expansion);
            bundle_max = positions + (bundle_max + max_expansion);

            // Scatter results back per-body.
            for inner_index in 0..count_in_bundle {
                let continuation = *continuations.get(bundle_start_index + inner_index);
                let collidable = &mut *active_set.collidables.get_ptr(continuation.body_index()).cast_mut();
                let (min_ptr, max_ptr) =
                    broad_phase.get_active_bounds_pointers(collidable.broad_phase_index);

                if continuation.compound_child() {
                    collidable.speculative_margin = collidable
                        .speculative_margin
                        .hw_max(speculative_margin[inner_index as usize]);
                    let new_min = Vec3::new(
                        bundle_min.x[inner_index as usize],
                        bundle_min.y[inner_index as usize],
                        bundle_min.z[inner_index as usize],
                    );
                    let new_max = Vec3::new(
                        bundle_max.x[inner_index as usize],
                        bundle_max.y[inner_index as usize],
                        bundle_max.z[inner_index as usize],
                    );
                    BoundingBox::create_merged(
                        *min_ptr,
                        *max_ptr,
                        new_min,
                        new_max,
                        &mut *min_ptr,
                        &mut *max_ptr,
                    );
                } else {
                    collidable.speculative_margin = speculative_margin[inner_index as usize];
                    *min_ptr = Vec3::new(
                        bundle_min.x[inner_index as usize],
                        bundle_min.y[inner_index as usize],
                        bundle_min.z[inner_index as usize],
                    );
                    *max_ptr = Vec3::new(
                        bundle_max.x[inner_index as usize],
                        bundle_max.y[inner_index as usize],
                        bundle_max.z[inner_index as usize],
                    );
                }
            }

            bundle_start_index += VECTOR_WIDTH as i32;
        }
    }

    /// Executes a batch of homogeneous compound shape bounding box computations.
    /// For shapes like Mesh where all children are the same type and the shape computes
    /// its own overall bounds directly.
    pub unsafe fn execute_homogeneous_compound_batch<TShape>(
        &mut self,
        shape_batch: &HomogeneousCompoundShapeBatch<TShape>,
    ) where
        TShape: IDisposableShape
            + INonConvexBounds
            + crate::physics::collidables::shape::IShape
            + Copy
            + Default
            + 'static,
    {
        let batch = self.batches.get(shape_batch.type_id());
        // Prediction partitions bodies by bundle. Only the current body's collidable
        // and leaf bounds are writable; the set and tree descriptors are shared.
        let active_set = (*self.bodies).active_set();
        let broad_phase = &*self.broad_phase;

        for i in 0..batch.count {
            let shape_index = *batch.shape_indices.get(i);
            let motion_state = batch.motion_states.get(i);
            let continuation = *batch.continuations.get(i);
            let body_index = continuation.body_index();
            let collidable = &mut *active_set.collidables.get_ptr(body_index).cast_mut();

            let shape = shape_batch.get(shape_index as usize);
            let mut min = Vec3::ZERO;
            let mut max = Vec3::ZERO;
            shape.compute_bounds_by_orientation(motion_state.pose.orientation, &mut min, &mut max);

            // Compute angular expansion from bounding box extents (simplified for non-convex).
            let abs_min = min.abs();
            let abs_max = max.abs();
            let max_components = abs_min.hw_max(abs_max);
            let maximum_radius = max_components.length();
            let min_components = abs_min.hw_min(abs_max);
            let minimum_radius = min_components.x.hw_min(min_components.y.hw_min(min_components.z));
            let maximum_angular_expansion = maximum_radius - minimum_radius;

            let angular_bounds_expansion = BoundingBoxHelpers::get_angular_bounds_expansion(
                motion_state.velocity.angular.length(),
                self.dt,
                maximum_radius,
                maximum_angular_expansion,
            );
            let mut speculative_margin =
                motion_state.velocity.linear.length() * self.dt + angular_bounds_expansion;
            speculative_margin = collidable
                .minimum_speculative_margin
                .hw_max(collidable.maximum_speculative_margin.hw_min(speculative_margin));
            collidable.speculative_margin = speculative_margin;

            let maximum_allowed_expansion = if collidable
                .continuity
                .allow_expansion_beyond_speculative_margin()
            {
                f32::MAX
            } else {
                speculative_margin
            };

            let mut min_expansion = Vec3::ZERO;
            let mut max_expansion = Vec3::ZERO;
            BoundingBoxHelpers::get_bounds_expansion_scalar(
                motion_state.velocity.linear,
                self.dt,
                angular_bounds_expansion,
                &mut min_expansion,
                &mut max_expansion,
            );
            let max_exp_vec = Vec3::splat(maximum_allowed_expansion);
            min_expansion = (-max_exp_vec).hw_max(min_expansion);
            max_expansion = max_exp_vec.hw_min(max_expansion);

            let (min_ptr, max_ptr) =
                broad_phase.get_active_bounds_pointers(collidable.broad_phase_index);
            *min_ptr = motion_state.pose.position + (min + min_expansion);
            *max_ptr = motion_state.pose.position + (max + max_expansion);
        }
    }

    /// Executes a batch of compound shape bounding box computations.
    /// For shapes like Compound and BigCompound where children are different types.
    /// Initializes bounds to empty then dispatches each child back through the batcher.
    pub unsafe fn execute_compound_batch<TShape>(
        &mut self,
        shape_batch: &CompoundShapeBatch<TShape>,
    ) where
        TShape:
            ICompoundShape + crate::physics::collidables::shape::IShape + Copy + Default + 'static,
    {
        let batcher_ptr = self as *mut BoundingBoxBatcher;
        let batch = self.batches.get(shape_batch.type_id());
        // Prediction partitions bodies by bundle. Only the current body's collidable
        // and leaf bounds are writable; the set and tree descriptors are shared.
        let active_set = (*self.bodies).active_set();
        let broad_phase = &*self.broad_phase;

        for i in 0..batch.count {
            let shape_index = *batch.shape_indices.get(i);
            let body_index = batch.continuations.get(i).body_index();
            let motion_state = *batch.motion_states.get(i);
            let collidable = &mut *active_set.collidables.get_ptr(body_index).cast_mut();

            // Initialize bounds to empty and speculative margin to 0 — children will merge into these.
            collidable.speculative_margin = 0.0;
            let (min_ptr, max_ptr) =
                broad_phase.get_active_bounds_pointers(collidable.broad_phase_index);
            *min_ptr = Vec3::splat(f32::MAX);
            *max_ptr = Vec3::splat(-f32::MAX);

            // Dispatch each child shape back through the batcher.
            let shape = shape_batch.get(shape_index as usize);
            shape.add_child_bounds_to_batcher(
                &mut *batcher_ptr,
                &motion_state.pose,
                &motion_state.velocity,
                body_index,
            );
        }
    }

    #[inline(always)]
    fn add_internal(
        &mut self,
        shape_index: TypedIndex,
        pose: RigidPose,
        velocity: BodyVelocity,
        continuation: BoundsContinuation,
    ) {
        let type_index = shape_index.type_id();
        debug_assert!(type_index >= 0 && type_index < self.batches.len());
        let batch_slot = self.batches.get_mut(type_index);
        if !batch_slot.allocated() {
            let pool = unsafe { &mut *self.pool };
            *batch_slot = BoundingBoxBatch::new(pool, COLLIDABLES_PER_FLUSH);
            if type_index < self.minimum_batch_index {
                self.minimum_batch_index = type_index;
            }
            if type_index > self.maximum_batch_index {
                self.maximum_batch_index = type_index;
            }
        }
        batch_slot.add(shape_index.index(), pose, velocity, continuation);
        if batch_slot.count == COLLIDABLES_PER_FLUSH {
            unsafe {
                let shapes = &*self.shapes;
                let batcher_ptr = self as *mut BoundingBoxBatcher;
                if let Some(shape_batch) = shapes.get_batch(type_index as usize) {
                    shape_batch.compute_bounds_for_batcher(&mut *batcher_ptr);
                }
                (*batcher_ptr).batches.get_mut(type_index).count = 0;
            }
        }
    }

    /// Adds a body to be processed for bounding box computation.
    ///
    /// Takes the shape and not the collidable, because a full batch is computed right here and writes the
    /// collidables of its bodies, this one included.
    #[inline(always)]
    pub fn add(
        &mut self,
        body_index: i32,
        pose: &RigidPose,
        velocity: &BodyVelocity,
        shape: TypedIndex,
    ) {
        if shape.exists() {
            self.add_internal(
                shape,
                *pose,
                *velocity,
                BoundsContinuation::create_continuation(body_index),
            );
        }
    }

    /// Adds a compound child shape for bounding box computation.
    pub fn add_compound_child(
        &mut self,
        body_index: i32,
        shape_index: TypedIndex,
        pose: &RigidPose,
        velocity: &BodyVelocity,
    ) {
        self.add_internal(
            shape_index,
            *pose,
            *velocity,
            BoundsContinuation::create_compound_child_continuation(body_index),
        );
    }

    /// Flushes all remaining batched bounding box computations.
    #[inline(always)]
    pub fn flush(&mut self) {
        let pool = unsafe { &mut *self.pool };
        // Process from highest to lowest to handle compound shapes first.
        let mut i = self.maximum_batch_index;
        while i >= self.minimum_batch_index {
            let batch_count = self.batches.get(i).count;
            if batch_count > 0 {
                unsafe {
                    let shapes = &*self.shapes;
                    let batcher_ptr = self as *mut BoundingBoxBatcher;
                    if let Some(shape_batch) = shapes.get_batch(i as usize) {
                        shape_batch.compute_bounds_for_batcher(&mut *batcher_ptr);
                    }
                }
            }
            self.batches.get_mut(i).dispose(pool);
            i -= 1;
        }
        pool.return_buffer(&mut self.batches);
    }
}
