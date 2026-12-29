// Translated from BepuPhysics/Constraints/Contact/ContactNonconvexTypes.cs
// Nonconvex contact constraint description structs — scalar form for scatter/gather to/from SIMD type batches.

use crate::physics::collision_detection::narrow_phase_callbacks::PairMaterialProperties;
use crate::physics::constraints::contact::contact_constraint_description::{
    INonconvexOneBodyContactConstraintDescription, INonconvexTwoBodyContactConstraintDescription,
    NonconvexConstraintContactData, NonconvexOneBodyManifoldConstraintProperties,
    NonconvexTwoBodyManifoldConstraintProperties,
};
use crate::physics::constraints::contact::contact_nonconvex_common::NonconvexContactPrestepData;
use crate::physics::constraints::contact::contact_nonconvex_types::*;
use crate::utilities::gather_scatter::GatherScatter;
use crate::utilities::vector3_wide::Vector3Wide;
use glam::Vec3;

// ============================================================================
// Helper: copy nonconvex contact data from description into SIMD prestep
// ============================================================================

/// Copies per-contact nonconvex data from scalar description contacts into SIMD prestep contacts.
#[inline(always)]
unsafe fn copy_contact_data_to_prestep(
    contact_count: i32,
    inner_index: usize,
    source_contacts: *const NonconvexConstraintContactData,
    target_contacts: *mut NonconvexContactPrestepData,
) {
    for i in 0..contact_count as isize {
        let source = &*source_contacts.offset(i);
        let target = target_contacts.offset(i);
        super::write_vector(&raw mut (*target).offset, inner_index, source.offset_a);
        super::write_scalar(&raw mut (*target).depth, inner_index, source.penetration_depth);
        super::write_vector(&raw mut (*target).normal, inner_index, source.normal);
    }
}

/// Copies per-contact nonconvex data from SIMD prestep contacts into scalar description contacts.
#[inline(always)]
unsafe fn copy_contact_data_from_prestep(
    contact_count: i32,
    inner_index: usize,
    source_contacts: *const NonconvexContactPrestepData,
    target_contacts: *mut NonconvexConstraintContactData,
) {
    for i in 0..contact_count as isize {
        let source = &*source_contacts.offset(i);
        let target = &mut *target_contacts.offset(i);
        Vector3Wide::read_slot(&source.offset, inner_index, &mut target.offset_a);
        target.penetration_depth = *GatherScatter::get(&source.depth, inner_index);
        Vector3Wide::read_slot(&source.normal, inner_index, &mut target.normal);
    }
}

// ============================================================================
// Macros for generating nonconvex contact descriptions
// ============================================================================

/// Generate a nonconvex two-body contact constraint description struct.
macro_rules! impl_nonconvex_two_body_description {
    ($name:ident, $prestep:ty, $type_processor:ty, $count:expr, [$($contact_field:ident),+]) => {
        #[repr(C)]
        #[derive(Clone, Copy, Debug, Default)]
        pub struct $name {
            pub common: NonconvexTwoBodyManifoldConstraintProperties,
            $(pub $contact_field: NonconvexConstraintContactData,)+
        }

        impl $name {
            pub const CONSTRAINT_TYPE_ID: i32 = <$type_processor>::BATCH_TYPE_ID;
            pub const CONTACT_COUNT: i32 = $count;

            /// Scatters this scalar description into a SIMD-width prestep data bundle.
            pub fn apply_description(
                &self,
                prestep_bundle: &mut $prestep,
                _bundle_index: usize,
                inner_index: usize,
            ) {
                // SAFETY: The caller lends the complete bundle for this write.
                unsafe { self.write_lane(prestep_bundle, inner_index) }
            }

            /// The caller owns this lane of a live, correctly typed prestep bundle.
            #[inline(always)]
            pub(crate) unsafe fn write_lane(&self, bundle: *mut $prestep, lane: usize) {
                super::write_vector(&raw mut (*bundle).offset_b, lane, self.common.offset_b);
                let material = &raw mut (*bundle).material_properties;
                super::write_scalar(&raw mut (*material).friction_coefficient, lane, self.common.friction_coefficient);
                super::write_scalar(&raw mut (*material).spring_settings.angular_frequency, lane, self.common.spring_settings.angular_frequency);
                super::write_scalar(&raw mut (*material).spring_settings.twice_damping_ratio, lane, self.common.spring_settings.twice_damping_ratio);
                super::write_scalar(&raw mut (*material).maximum_recovery_velocity, lane, self.common.maximum_recovery_velocity);
                copy_contact_data_to_prestep(
                    $count, lane, &raw const self.contact0, &raw mut (*bundle).contact0,
                );
            }

            /// Reads a scalar description from a SIMD-width prestep data bundle.
            pub fn build_description(
                prestep_bundle: &$prestep,
                _bundle_index: usize,
                inner_index: usize,
                description: &mut $name,
            ) {
                Vector3Wide::read_slot(&prestep_bundle.offset_b, inner_index, &mut description.common.offset_b);
                unsafe {
                    description.common.friction_coefficient =
                        *GatherScatter::get(&prestep_bundle.material_properties.friction_coefficient, inner_index);
                    description.common.spring_settings.angular_frequency =
                        *GatherScatter::get(&prestep_bundle.material_properties.spring_settings.angular_frequency, inner_index);
                    description.common.spring_settings.twice_damping_ratio =
                        *GatherScatter::get(&prestep_bundle.material_properties.spring_settings.twice_damping_ratio, inner_index);
                    description.common.maximum_recovery_velocity =
                        *GatherScatter::get(&prestep_bundle.material_properties.maximum_recovery_velocity, inner_index);
                    copy_contact_data_from_prestep(
                        $count,
                        inner_index,
                        &prestep_bundle.contact0 as *const NonconvexContactPrestepData,
                        &mut description.contact0 as *mut NonconvexConstraintContactData,
                    );
                }
            }

            /// Copies shared manifold-wide properties (offsetB, material) into this description.
            #[inline(always)]
            pub fn copy_manifold_wide_properties(&mut self, offset_b: &Vec3, material: &PairMaterialProperties) {
                self.common.offset_b = *offset_b;
                self.common.friction_coefficient = material.friction_coefficient;
                self.common.spring_settings = material.spring_settings;
                self.common.maximum_recovery_velocity = material.maximum_recovery_velocity;
            }

            #[inline(always)]
            pub fn get_first_contact(&self) -> &NonconvexConstraintContactData {
                &self.contact0
            }
            #[inline(always)]
            pub fn get_first_contact_mut(&mut self) -> &mut NonconvexConstraintContactData {
                &mut self.contact0
            }
        }

        impl INonconvexTwoBodyContactConstraintDescription for $name {
            #[inline(always)]
            fn contact_count() -> i32 {
                <$name>::CONTACT_COUNT
            }
            #[inline(always)]
            fn copy_manifold_wide_properties(&mut self, offset_b: &Vec3, material: &PairMaterialProperties) {
                <$name>::copy_manifold_wide_properties(self, offset_b, material)
            }
            #[inline(always)]
            fn get_common_properties(&self) -> &NonconvexTwoBodyManifoldConstraintProperties {
                &self.common
            }
            #[inline(always)]
            fn get_common_properties_mut(&mut self) -> &mut NonconvexTwoBodyManifoldConstraintProperties {
                &mut self.common
            }
            #[inline(always)]
            fn get_first_contact(&self) -> &NonconvexConstraintContactData {
                <$name>::get_first_contact(self)
            }
            #[inline(always)]
            fn get_first_contact_mut(&mut self) -> &mut NonconvexConstraintContactData {
                <$name>::get_first_contact_mut(self)
            }
        }
    };
}

/// Generate a nonconvex one-body contact constraint description struct.
macro_rules! impl_nonconvex_one_body_description {
    ($name:ident, $prestep:ty, $type_processor:ty, $count:expr, [$($contact_field:ident),+]) => {
        #[repr(C)]
        #[derive(Clone, Copy, Debug, Default)]
        pub struct $name {
            pub common: NonconvexOneBodyManifoldConstraintProperties,
            $(pub $contact_field: NonconvexConstraintContactData,)+
        }

        impl $name {
            pub const CONSTRAINT_TYPE_ID: i32 = <$type_processor>::BATCH_TYPE_ID;
            pub const CONTACT_COUNT: i32 = $count;

            /// Scatters this scalar description into a SIMD-width prestep data bundle.
            pub fn apply_description(
                &self,
                prestep_bundle: &mut $prestep,
                _bundle_index: usize,
                inner_index: usize,
            ) {
                // SAFETY: The caller lends the complete bundle for this write.
                unsafe { self.write_lane(prestep_bundle, inner_index) }
            }

            /// The caller owns this lane of a live, correctly typed prestep bundle.
            #[inline(always)]
            pub(crate) unsafe fn write_lane(&self, bundle: *mut $prestep, lane: usize) {
                let material = &raw mut (*bundle).material_properties;
                super::write_scalar(&raw mut (*material).friction_coefficient, lane, self.common.friction_coefficient);
                super::write_scalar(&raw mut (*material).spring_settings.angular_frequency, lane, self.common.spring_settings.angular_frequency);
                super::write_scalar(&raw mut (*material).spring_settings.twice_damping_ratio, lane, self.common.spring_settings.twice_damping_ratio);
                super::write_scalar(&raw mut (*material).maximum_recovery_velocity, lane, self.common.maximum_recovery_velocity);
                copy_contact_data_to_prestep(
                    $count, lane, &raw const self.contact0, &raw mut (*bundle).contact0,
                );
            }

            /// Reads a scalar description from a SIMD-width prestep data bundle.
            pub fn build_description(
                prestep_bundle: &$prestep,
                _bundle_index: usize,
                inner_index: usize,
                description: &mut $name,
            ) {
                description.common.friction_coefficient =
                    unsafe { *GatherScatter::get(&prestep_bundle.material_properties.friction_coefficient, inner_index) };
                description.common.spring_settings.angular_frequency =
                    unsafe { *GatherScatter::get(&prestep_bundle.material_properties.spring_settings.angular_frequency, inner_index) };
                description.common.spring_settings.twice_damping_ratio =
                    unsafe { *GatherScatter::get(&prestep_bundle.material_properties.spring_settings.twice_damping_ratio, inner_index) };
                description.common.maximum_recovery_velocity =
                    unsafe { *GatherScatter::get(&prestep_bundle.material_properties.maximum_recovery_velocity, inner_index) };
                unsafe {
                    copy_contact_data_from_prestep(
                        $count,
                        inner_index,
                        &prestep_bundle.contact0 as *const NonconvexContactPrestepData,
                        &mut description.contact0 as *mut NonconvexConstraintContactData,
                    );
                }
            }

            /// Copies shared manifold-wide properties (material only, no offsetB for one body) into this description.
            #[inline(always)]
            pub fn copy_manifold_wide_properties(&mut self, material: &PairMaterialProperties) {
                self.common.friction_coefficient = material.friction_coefficient;
                self.common.spring_settings = material.spring_settings;
                self.common.maximum_recovery_velocity = material.maximum_recovery_velocity;
            }

            #[inline(always)]
            pub fn get_first_contact(&self) -> &NonconvexConstraintContactData {
                &self.contact0
            }
            #[inline(always)]
            pub fn get_first_contact_mut(&mut self) -> &mut NonconvexConstraintContactData {
                &mut self.contact0
            }
        }

        impl INonconvexOneBodyContactConstraintDescription for $name {
            #[inline(always)]
            fn contact_count() -> i32 {
                <$name>::CONTACT_COUNT
            }
            #[inline(always)]
            fn copy_manifold_wide_properties(&mut self, material: &PairMaterialProperties) {
                <$name>::copy_manifold_wide_properties(self, material)
            }
            #[inline(always)]
            fn get_common_properties(&self) -> &NonconvexOneBodyManifoldConstraintProperties {
                &self.common
            }
            #[inline(always)]
            fn get_common_properties_mut(&mut self) -> &mut NonconvexOneBodyManifoldConstraintProperties {
                &mut self.common
            }
            #[inline(always)]
            fn get_first_contact(&self) -> &NonconvexConstraintContactData {
                <$name>::get_first_contact(self)
            }
            #[inline(always)]
            fn get_first_contact_mut(&mut self) -> &mut NonconvexConstraintContactData {
                <$name>::get_first_contact_mut(self)
            }
        }
    };
}

// ============================================================================
// Concrete description types — Nonconvex Two-Body
// ============================================================================

impl_nonconvex_two_body_description!(
    Contact2Nonconvex,
    Contact2NonconvexPrestepData,
    Contact2NonconvexTypeProcessor,
    2,
    [contact0, contact1]
);

impl_nonconvex_two_body_description!(
    Contact3Nonconvex,
    Contact3NonconvexPrestepData,
    Contact3NonconvexTypeProcessor,
    3,
    [contact0, contact1, contact2]
);

impl_nonconvex_two_body_description!(
    Contact4Nonconvex,
    Contact4NonconvexPrestepData,
    Contact4NonconvexTypeProcessor,
    4,
    [contact0, contact1, contact2, contact3]
);

// ============================================================================
// Concrete description types — Nonconvex One-Body
// ============================================================================

impl_nonconvex_one_body_description!(
    Contact2NonconvexOneBody,
    Contact2NonconvexOneBodyPrestepData,
    Contact2NonconvexOneBodyTypeProcessor,
    2,
    [contact0, contact1]
);

impl_nonconvex_one_body_description!(
    Contact3NonconvexOneBody,
    Contact3NonconvexOneBodyPrestepData,
    Contact3NonconvexOneBodyTypeProcessor,
    3,
    [contact0, contact1, contact2]
);

impl_nonconvex_one_body_description!(
    Contact4NonconvexOneBody,
    Contact4NonconvexOneBodyPrestepData,
    Contact4NonconvexOneBodyTypeProcessor,
    4,
    [contact0, contact1, contact2, contact3]
);
