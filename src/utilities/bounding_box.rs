use crate::utilities::bounding_sphere::BoundingSphere;
use crate::utilities::vector::HwMinMax;
use glam::Vec4Swizzles;
use glam::{Vec3, Vec4};
use std::mem::MaybeUninit;
use std::simd::cmp::SimdPartialOrd;
use std::simd::Simd;

use super::containment_type::ContainmentType;

/// Represents a bounding box as two `Vec4` values to avoid complexity associated with a `Vec3`'s empty SIMD lane.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct BoundingBox4 {
    /// Location with the lowest X, Y, and Z coordinates in the axis-aligned bounding box. W lane is undefined.
    pub min: Vec4,
    /// Location with the highest X, Y, and Z coordinates in the axis-aligned bounding box. W lane is undefined.
    pub max: Vec4,
}

impl std::fmt::Display for BoundingBox4 {
    /// Creates a string representation of the bounding box.
    #[inline(always)]
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "({}, {})", self.min.xyz(), self.max.xyz())
    }
}

/// Provides simple axis-aligned bounding box functionality.
/// Layout matches C# `[StructLayout(LayoutKind.Explicit, Size = 32)]` with
/// `[FieldOffset(0)] Min` and `[FieldOffset(16)] Max`.
/// `align(16)` ensures the struct can be safely reinterpreted as `BoundingBox4`
/// (which uses `Vec4` / `__m128` requiring 16-byte alignment on x86_64).
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug)]
pub struct BoundingBox {
    /// Location with the lowest X, Y, and Z coordinates in the axis-aligned bounding box.
    pub min: Vec3,
    /// Padding to place `max` at byte offset 16 (matching C# `[FieldOffset(16)]`).
    pub _pad0: f32,
    /// Location with the highest X, Y, and Z coordinates in the axis-aligned bounding box.
    pub max: Vec3,
    /// Padding to bring total struct size to 32 bytes (matching C# `[StructLayout(Size = 32)]`).
    pub _pad1: f32,
}

const _: () = {
    assert!(std::mem::offset_of!(BoundingBox, min) == 0);
    assert!(std::mem::offset_of!(BoundingBox, max) == 16);
    assert!(std::mem::size_of::<BoundingBox>() == 32);
};

impl Default for BoundingBox {
    fn default() -> Self {
        Self {
            min: Vec3::ZERO,
            _pad0: 0.0,
            max: Vec3::ZERO,
            _pad1: 0.0,
        }
    }
}

impl BoundingBox {
    /// Constructs a bounding box from the specified minimum and maximum.
    #[inline(always)]
    pub fn new(min: Vec3, max: Vec3) -> Self {
        Self {
            min,
            _pad0: 0.0,
            max,
            _pad1: 0.0,
        }
    }

    /// Checks if two structures with memory layouts equivalent to the `BoundingBox` intersect.
    /// The referenced values must not be in unpinned managed memory.
    #[inline(always)]
    pub unsafe fn intersects_unsafe<TA, TB>(bbox_a: &TA, bbox_b: &TB) -> bool
    where
        TA: Sized + Copy,
        TB: Sized + Copy,
    {
        // This is a weird function. We're directly interpreting the memory of an incoming type as a vector where we assume the min/max layout matches the BoundingBox.
        // Happens to be convenient!
        debug_assert!(std::mem::size_of::<TA>() == 32 && std::mem::size_of::<TB>() == 32);

        let a_ptr = bbox_a as *const TA as *const f32;
        let b_ptr = bbox_b as *const TB as *const f32;

        let a_min = Simd::<f32, 4>::from_array(*(a_ptr as *const [f32; 4]));
        let a_max = Simd::<f32, 4>::from_array(*(a_ptr.add(4) as *const [f32; 4]));
        let b_min = Simd::<f32, 4>::from_array(*(b_ptr as *const [f32; 4]));
        let b_max = Simd::<f32, 4>::from_array(*(b_ptr.add(4) as *const [f32; 4]));

        let no_intersection =
            SimdPartialOrd::simd_lt(a_max, b_min) | SimdPartialOrd::simd_lt(b_max, a_min);
        // Check only xyz components (ignore w)
        (no_intersection.to_bitmask() & 0b111) == 0
    }

    /// Determines if a bounding box intersects another bounding box.
    #[inline(always)]
    pub fn intersects(a: Self, b: Self) -> bool {
        unsafe { Self::intersects_unsafe(&a, &b) }
    }

    /// Determines if a bounding box intersects another bounding box.
    #[inline(always)]
    pub fn intersects_bounds(min_a: Vec3, max_a: Vec3, min_b: Vec3, max_b: Vec3) -> bool {
        let max_a = Simd::<f32, 4>::from_array([max_a.x, max_a.y, max_a.z, 0.0]);
        let min_b = Simd::<f32, 4>::from_array([min_b.x, min_b.y, min_b.z, 0.0]);
        let max_b = Simd::<f32, 4>::from_array([max_b.x, max_b.y, max_b.z, 0.0]);
        let min_a = Simd::<f32, 4>::from_array([min_a.x, min_a.y, min_a.z, 0.0]);

        let no_intersection = max_a.simd_lt(min_b) | max_b.simd_lt(min_a);
        // Check only xyz components (ignore w)
        (no_intersection.to_bitmask() & 0b111) == 0
    }

    /// Computes the volume of the bounding box.
    #[inline(always)]
    pub fn compute_volume(bbox: &Self) -> f32 {
        let diagonal = bbox.max - bbox.min;
        diagonal.x * diagonal.y * diagonal.z
    }

    /// Computes a bounding box which contains two other bounding boxes.
    #[inline(always)]
    pub fn create_merged(
        min_a: Vec3,
        max_a: Vec3,
        min_b: Vec3,
        max_b: Vec3,
        min: &mut Vec3,
        max: &mut Vec3,
    ) {
        *min = min_a.hw_min(min_b);
        *max = max_a.hw_max(max_b);
    }

    /// Computes a bounding box which contains two other bounding boxes.
    #[inline(always)]
    pub fn create_merged_boxes(a: Self, b: Self, merged: &mut Self) {
        Self::create_merged(a.min, a.max, b.min, b.max, &mut merged.min, &mut merged.max);
    }

    /// Merges two structures with memory layouts equivalent to the `BoundingBox`.
    /// The referenced values must not be in unpinned managed memory.
    /// Any data in the empty slots is preserved.
    #[inline(always)]
    pub unsafe fn create_merged_unsafe_with_preservation<TA, TB>(
        bounding_box_a: &TA,
        bounding_box_b: &TB,
        merged: &mut MaybeUninit<TA>,
    ) where
        TA: Sized + Copy,
        TB: Sized + Copy,
    {
        debug_assert!(std::mem::size_of::<TA>() == 32 && std::mem::size_of::<TB>() == 32);

        #[cfg(target_arch = "x86_64")]
        unsafe {
            use std::arch::x86_64::*;

            let a_ptr = bounding_box_a as *const TA as *const f32;
            let b_ptr = bounding_box_b as *const TB as *const f32;
            let result_ptr = merged.as_mut_ptr() as *mut f32;

            // Use unaligned loads/stores since TA/TB may be NodeChild (4-byte aligned).
            let a_min = _mm_loadu_ps(a_ptr);
            let a_max = _mm_loadu_ps(a_ptr.add(4));
            let b_min = _mm_loadu_ps(b_ptr);
            let b_max = _mm_loadu_ps(b_ptr.add(4));

            // Compute min and max
            let min = _mm_min_ps(a_min, b_min);
            let max = _mm_max_ps(a_max, b_max);

            // Load current result values to preserve w component
            let current_min = _mm_loadu_ps(result_ptr);
            let current_max = _mm_loadu_ps(result_ptr.add(4));

            // Blend the results - preserve W component (mask: 0b1000 = 8).
            // cfg(target_feature) rather than is_x86_feature_detected! so the check folds away.
            #[cfg(target_feature = "sse4.1")]
            let (result_min, result_max) = (
                _mm_blend_ps(min, current_min, 8),
                _mm_blend_ps(max, current_max, 8),
            );
            #[cfg(not(target_feature = "sse4.1"))]
            let (result_min, result_max) = {
                // Lane mask (-1,-1,-1,0) as float bits.
                let mask = _mm_castsi128_ps(_mm_set_epi32(0, -1, -1, -1));
                (
                    _mm_or_ps(_mm_and_ps(min, mask), _mm_andnot_ps(mask, current_min)),
                    _mm_or_ps(_mm_and_ps(max, mask), _mm_andnot_ps(mask, current_max)),
                )
            };

            // Store results
            _mm_storeu_ps(result_ptr, result_min);
            _mm_storeu_ps(result_ptr.add(4), result_max);
        }

        #[cfg(target_arch = "aarch64")]
        unsafe {
            use std::arch::aarch64::*;

            let a_ptr = bounding_box_a as *const TA as *const f32;
            let b_ptr = bounding_box_b as *const TB as *const f32;
            let result_ptr = merged.as_mut_ptr() as *mut f32;

            // Load vectors
            let a_min = vld1q_f32(a_ptr);
            let a_max = vld1q_f32(a_ptr.add(4));
            let b_min = vld1q_f32(b_ptr);
            let b_max = vld1q_f32(b_ptr.add(4));

            // Compute min and max
            let min = crate::utilities::vector::neon_min(a_min, b_min);
            let max = crate::utilities::vector::neon_max(a_max, b_max);

            // Load current result values to preserve w component
            let current_min = vld1q_f32(result_ptr);
            let current_max = vld1q_f32(result_ptr.add(4));

            // Create blend mask (true for xyz, false for w)
            let mask = vld1q_f32(
                [
                    f32::from_bits(u32::MAX),
                    f32::from_bits(u32::MAX),
                    f32::from_bits(u32::MAX),
                    0.0,
                ]
                .as_ptr(),
            );

            // Blend results preserving W component
            let result_min = vbslq_f32(vreinterpretq_u32_f32(mask), min, current_min);
            let result_max = vbslq_f32(vreinterpretq_u32_f32(mask), max, current_max);

            // Store results
            vst1q_f32(result_ptr, result_min);
            vst1q_f32(result_ptr.add(4), result_max);
        }

        #[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
        unsafe {
            let a_ptr = bounding_box_a as *const TA as *const f32;
            let b_ptr = bounding_box_b as *const TB as *const f32;
            let result_ptr = merged.as_mut_ptr() as *mut f32;

            // Load into SIMD vectors
            let a_min = Simd::<f32, 4>::from_array(*(a_ptr as *const [f32; 4]));
            let a_max = Simd::<f32, 4>::from_array(*(a_ptr.add(4) as *const [f32; 4]));
            let b_min = Simd::<f32, 4>::from_array(*(b_ptr as *const [f32; 4]));
            let b_max = Simd::<f32, 4>::from_array(*(b_ptr.add(4) as *const [f32; 4]));

            // Compute min and max
            let current_min = Simd::<f32, 4>::from_array(*(result_ptr as *const [f32; 4]));
            let current_max = Simd::<f32, 4>::from_array(*(result_ptr.add(4) as *const [f32; 4]));
            let min = a_min.hw_min(b_min);
            let max = a_max.hw_max(b_max);
            let mask = std::simd::Mask::<i32, 4>::from_array([true, true, true, false]);

            // Use load_select to blend the results while preserving the W component
            let min_ptr = core::ptr::addr_of!(min) as *const f32;
            let max_ptr = core::ptr::addr_of!(max) as *const f32;
            let result_min = Simd::load_select_ptr(min_ptr, mask, current_min);
            let result_max = Simd::load_select_ptr(max_ptr, mask, current_max);

            // Store results
            *(result_ptr as *mut [f32; 4]) = result_min.to_array();
            *(result_ptr.add(4) as *mut [f32; 4]) = result_max.to_array();
        }
    }

    /// Merges two structures with memory layouts equivalent to the `BoundingBox`.
    /// The referenced values must not be in unpinned managed memory.
    /// Any data in the empty slots is not preserved.
    #[inline(always)]
    pub unsafe fn create_merged_unsafe<TA, TB>(
        bounding_box_a: &TA,
        bounding_box_b: &TB,
        merged: &mut MaybeUninit<TA>,
    ) where
        TA: Sized + Copy,
        TB: Sized + Copy,
    {
        debug_assert!(std::mem::size_of::<TA>() == 32 && std::mem::size_of::<TB>() == 32);

        #[cfg(target_arch = "x86_64")]
        unsafe {
            use std::arch::x86_64::*;

            let a_ptr = bounding_box_a as *const TA as *const f32;
            let b_ptr = bounding_box_b as *const TB as *const f32;
            let result_ptr = merged.as_mut_ptr() as *mut f32;

            // Use unaligned loads/stores since TA/TB may be NodeChild (4-byte aligned).
            let a_min = _mm_loadu_ps(a_ptr);
            let a_max = _mm_loadu_ps(a_ptr.add(4));
            let b_min = _mm_loadu_ps(b_ptr);
            let b_max = _mm_loadu_ps(b_ptr.add(4));

            let min = _mm_min_ps(a_min, b_min);
            let max = _mm_max_ps(a_max, b_max);

            _mm_storeu_ps(result_ptr, min);
            _mm_storeu_ps(result_ptr.add(4), max);
        }

        #[cfg(target_arch = "aarch64")]
        unsafe {
            use std::arch::aarch64::*;

            let a_ptr = bounding_box_a as *const TA as *const f32;
            let b_ptr = bounding_box_b as *const TB as *const f32;
            let result_ptr = merged.as_mut_ptr() as *mut f32;

            let a_min = vld1q_f32(a_ptr);
            let a_max = vld1q_f32(a_ptr.add(4));
            let b_min = vld1q_f32(b_ptr);
            let b_max = vld1q_f32(b_ptr.add(4));

            let min = crate::utilities::vector::neon_min(a_min, b_min);
            let max = crate::utilities::vector::neon_max(a_max, b_max);

            vst1q_f32(result_ptr, min);
            vst1q_f32(result_ptr.add(4), max);
        }

        #[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
        unsafe {
            let a_ptr = bounding_box_a as *const TA as *const f32;
            let b_ptr = bounding_box_b as *const TB as *const f32;
            let result_ptr = merged.as_mut_ptr() as *mut f32;

            let a_min = Simd::<f32, 4>::from_array(*(a_ptr as *const [f32; 4]));
            let a_max = Simd::<f32, 4>::from_array(*(a_ptr.add(4) as *const [f32; 4]));
            let b_min = Simd::<f32, 4>::from_array(*(b_ptr as *const [f32; 4]));
            let b_max = Simd::<f32, 4>::from_array(*(b_ptr.add(4) as *const [f32; 4]));

            let min = a_min.hw_min(b_min);
            let max = a_max.hw_max(b_max);

            // Store results
            *(result_ptr as *mut [f32; 4]) = min.to_array();
            *(result_ptr.add(4) as *mut [f32; 4]) = max.to_array();
        }
    }

    /// Determines if a bounding box intersects a bounding sphere.
    #[inline(always)]
    pub fn intersects_sphere(&self, sphere: &BoundingSphere) -> bool {
        let offset = sphere.center - sphere.center.hw_max(self.min).hw_min(self.max);
        offset.dot(offset) <= sphere.radius * sphere.radius
    }

    #[inline(always)]
    pub fn contains(&self, bounding_box: &BoundingBox) -> ContainmentType {
        if self.max.x < bounding_box.min.x
            || self.min.x > bounding_box.max.x
            || self.max.y < bounding_box.min.y
            || self.min.y > bounding_box.max.y
            || self.max.z < bounding_box.min.z
            || self.min.z > bounding_box.max.z
        {
            ContainmentType::Disjoint
        } else if self.min.x <= bounding_box.min.x
            && self.max.x >= bounding_box.max.x
            && self.min.y <= bounding_box.min.y
            && self.max.y >= bounding_box.max.y
            && self.min.z <= bounding_box.min.z
            && self.max.z >= bounding_box.max.z
        {
            ContainmentType::Contains
        } else {
            ContainmentType::Intersects
        }
    }

    /// Creates the smallest possible bounding box that contains a list of points.
    pub fn create_from_points(points: &[Vec3]) -> Self {
        if points.is_empty() {
            panic!("Cannot construct a bounding box from an empty list.");
        }
        let mut aabb = BoundingBox {
            min: points[0],
            _pad0: 0.0,
            max: points[0],
            _pad1: 0.0,
        };
        for point in points.iter().skip(1) {
            aabb.min = point.hw_min(aabb.min);
            aabb.max = point.hw_max(aabb.max);
        }
        aabb
    }

    /// Creates a bounding box from a bounding sphere.
    #[inline(always)]
    pub fn create_from_sphere(bounding_sphere: &BoundingSphere, bounding_box: &mut Self) {
        let radius = Vec3::splat(bounding_sphere.radius);
        bounding_box.min = bounding_sphere.center - radius;
        bounding_box.max = bounding_sphere.center + radius;
    }
}

impl std::fmt::Display for BoundingBox {
    /// Creates a string representation of the bounding box.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "({}, {})", self.min, self.max)
    }
}
