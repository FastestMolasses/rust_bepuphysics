pub mod contact_constraint_description;
pub mod contact_convex_common;
pub mod contact_convex_descriptions;
pub mod contact_convex_types;
pub mod contact_nonconvex_common;
pub mod contact_nonconvex_descriptions;
pub mod contact_nonconvex_types;
pub mod penetration_limit;
pub mod penetration_limit_one_body;
pub mod solver_contact_data_extractor;
pub mod tangent_friction;
pub mod tangent_friction_one_body;
pub mod twist_friction;
pub mod twist_friction_one_body;

// Overlap jobs own individual lanes, including when two contacts share a SIMD bundle.
// The caller supplies a valid component pointer and a lane within the vector.
#[inline(always)]
unsafe fn write_scalar(target: *mut crate::utilities::vector::Vector<f32>, lane: usize, value: f32) {
    *target.cast::<f32>().add(lane) = value;
}

#[inline(always)]
unsafe fn write_vector(
    target: *mut crate::utilities::vector3_wide::Vector3Wide,
    lane: usize,
    value: glam::Vec3,
) {
    write_scalar(&raw mut (*target).x, lane, value.x);
    write_scalar(&raw mut (*target).y, lane, value.y);
    write_scalar(&raw mut (*target).z, lane, value.z);
}
