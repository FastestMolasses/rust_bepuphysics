#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../tests/common/mod.rs"]
mod common;

use common::TestSim;
use glam::{Quat, Vec3};
use rust_bepuphysics::physics::{collidables::sphere::Sphere, solve_description::SolveDescription};
const DT: f32 = 1.0 / 60.0;

use rust_bepuphysics::physics::constraints::{
    constraint_description::IConstraintDescription, motor_settings::MotorSettings,
    servo_settings::ServoSettings, spring_settings::SpringSettings,
};

// The separated spheres can exchange momentum only through the constraint.
// Give the first body both linear and angular motion to exercise each axis.
fn exercise<D: IConstraintDescription>(arity: usize, description: D) {
    let mut sim = TestSim::with_config(Vec3::ZERO, SolveDescription::with_defaults(2, 1), 1.);
    let handles: Vec<_> = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
        .into_iter()
        .take(arity)
        .map(|p| sim.add_dynamic(&Sphere::new(0.25), p, 1.))
        .collect();
    let solver = sim.simulation.solver;
    // SAFETY: The test owns the active bodies, uses the registered type with
    // its declared arity, and releases the borrows before stepping.
    let handle = unsafe {
        let a = (*sim.simulation.bodies).get_body_reference(handles[0]);
        a.velocity_mut().linear = Vec3::new(-0.5, 0.2, 0.1);
        a.velocity_mut().angular = Vec3::new(0.2, -0.3, 0.4);
        (*solver).add(&handles, D::constraint_type_id(), |batch, bundle, lane| {
            description.apply_description(batch, bundle, lane);
        })
    };
    let before = sim.body_state(handles[0]);
    sim.step(DT);
    let after = sim.body_state(handles[0]);
    assert!(sim.snapshot().iter().all(|state| state.is_finite()));
    assert!(
        after.linear.distance(before.linear) + after.angular.distance(before.angular) > 1e-5,
        "no response to {}: {after:?}",
        std::any::type_name::<D>()
    );
    // SAFETY: The constraint is live, has type D and belongs to this solver.
    unsafe {
        let read = (*solver).get_description_by_handle::<D>(handle);
        (*solver).apply_description(handle, &read);
        (*solver).remove(handle);
        assert!(!(*solver).constraint_exists(handle));
    }
    sim.dispose_and_check_pool();
}

fn spring() -> SpringSettings {
    SpringSettings::new(15., 1.)
}
fn motor() -> MotorSettings {
    MotorSettings::new(20., 0.01)
}
fn servo() -> ServoSettings {
    ServoSettings::new(3., 0., 20.)
}

#[test]
fn angular_axis_gear_motor() {
    use rust_bepuphysics::physics::constraints::angular_axis_gear_motor::AngularAxisGearMotor;
    exercise(
        2,
        AngularAxisGearMotor {
            local_axis_a: Vec3::X,
            velocity_scale: 1.,
            settings: motor(),
        },
    );
}

#[test]
fn angular_axis_motor() {
    use rust_bepuphysics::physics::constraints::angular_axis_motor::AngularAxisMotor;
    exercise(
        2,
        AngularAxisMotor {
            local_axis_a: Vec3::X,
            target_velocity: 1.,
            settings: motor(),
        },
    );
}

#[test]
fn angular_hinge() {
    use rust_bepuphysics::physics::constraints::angular_hinge::AngularHinge;
    exercise(
        2,
        AngularHinge {
            local_hinge_axis_a: Vec3::Y,
            local_hinge_axis_b: Vec3::Y,
            spring_settings: spring(),
        },
    );
}

#[test]
fn angular_motor() {
    use rust_bepuphysics::physics::constraints::angular_motor::AngularMotor;
    exercise(
        2,
        AngularMotor {
            target_velocity_local_a: Vec3::X,
            settings: motor(),
        },
    );
}

#[test]
fn angular_servo() {
    use rust_bepuphysics::physics::constraints::angular_servo::AngularServo;
    exercise(
        2,
        AngularServo {
            target_relative_rotation_local_a: Quat::IDENTITY,
            spring_settings: spring(),
            servo_settings: servo(),
        },
    );
}

#[test]
fn angular_swivel_hinge() {
    use rust_bepuphysics::physics::constraints::angular_swivel_hinge::AngularSwivelHinge;
    exercise(
        2,
        AngularSwivelHinge {
            local_swivel_axis_a: Vec3::Z,
            local_hinge_axis_b: Vec3::Y,
            spring_settings: spring(),
        },
    );
}

#[test]
fn area_constraint() {
    use rust_bepuphysics::physics::constraints::area_constraint::AreaConstraint;
    exercise(
        3,
        AreaConstraint {
            target_scaled_area: 0.8,
            spring_settings: spring(),
        },
    );
}

#[test]
fn ball_socket() {
    use rust_bepuphysics::physics::constraints::ball_socket::BallSocket;
    exercise(
        2,
        BallSocket {
            local_offset_a: Vec3::ZERO,
            local_offset_b: Vec3::ZERO,
            spring_settings: spring(),
        },
    );
}

#[test]
fn ball_socket_motor() {
    use rust_bepuphysics::physics::constraints::ball_socket_motor::BallSocketMotor;
    exercise(
        2,
        BallSocketMotor {
            local_offset_b: Vec3::ZERO,
            target_velocity_local_a: Vec3::X,
            settings: motor(),
        },
    );
}

#[test]
fn ball_socket_servo() {
    use rust_bepuphysics::physics::constraints::ball_socket_servo::BallSocketServo;
    exercise(
        2,
        BallSocketServo {
            local_offset_a: Vec3::ZERO,
            local_offset_b: Vec3::ZERO,
            spring_settings: spring(),
            servo_settings: servo(),
        },
    );
}

#[test]
fn center_distance_constraint() {
    use rust_bepuphysics::physics::constraints::center_distance_constraint::CenterDistanceConstraint;
    exercise(
        2,
        CenterDistanceConstraint {
            target_distance: 0.8,
            spring_settings: spring(),
        },
    );
}

#[test]
fn center_distance_limit() {
    use rust_bepuphysics::physics::constraints::center_distance_limit::CenterDistanceLimit;
    exercise(
        2,
        CenterDistanceLimit {
            minimum_distance: 0.2,
            maximum_distance: 0.8,
            spring_settings: spring(),
        },
    );
}

#[test]
fn distance_limit() {
    use rust_bepuphysics::physics::constraints::distance_limit::DistanceLimit;
    exercise(
        2,
        DistanceLimit {
            local_offset_a: Vec3::ZERO,
            local_offset_b: Vec3::ZERO,
            minimum_distance: 0.2,
            maximum_distance: 0.8,
            spring_settings: spring(),
        },
    );
}

#[test]
fn distance_servo() {
    use rust_bepuphysics::physics::constraints::distance_servo::DistanceServo;
    exercise(
        2,
        DistanceServo {
            local_offset_a: Vec3::ZERO,
            local_offset_b: Vec3::ZERO,
            target_distance: 0.8,
            servo_settings: servo(),
            spring_settings: spring(),
        },
    );
}

#[test]
fn hinge() {
    use rust_bepuphysics::physics::constraints::hinge::Hinge;
    exercise(
        2,
        Hinge {
            local_offset_a: Vec3::ZERO,
            local_hinge_axis_a: Vec3::Y,
            local_offset_b: Vec3::ZERO,
            local_hinge_axis_b: Vec3::Y,
            spring_settings: spring(),
        },
    );
}

#[test]
fn linear_axis_limit() {
    use rust_bepuphysics::physics::constraints::linear_axis_limit::LinearAxisLimit;
    exercise(
        2,
        LinearAxisLimit {
            local_offset_a: Vec3::ZERO,
            local_offset_b: Vec3::ZERO,
            local_axis: Vec3::X,
            minimum_offset: -0.2,
            maximum_offset: 0.8,
            spring_settings: spring(),
        },
    );
}

#[test]
fn linear_axis_motor() {
    use rust_bepuphysics::physics::constraints::linear_axis_motor::LinearAxisMotor;
    exercise(
        2,
        LinearAxisMotor {
            local_offset_a: Vec3::ZERO,
            local_offset_b: Vec3::ZERO,
            local_axis: Vec3::X,
            target_velocity: 1.,
            settings: motor(),
        },
    );
}

#[test]
fn linear_axis_servo() {
    use rust_bepuphysics::physics::constraints::linear_axis_servo::LinearAxisServo;
    exercise(
        2,
        LinearAxisServo {
            local_offset_a: Vec3::ZERO,
            local_offset_b: Vec3::ZERO,
            local_plane_normal: Vec3::X,
            target_offset: 0.8,
            servo_settings: servo(),
            spring_settings: spring(),
        },
    );
}

#[test]
fn one_body_angular_motor() {
    use rust_bepuphysics::physics::constraints::one_body_angular_motor::OneBodyAngularMotor;
    exercise(
        1,
        OneBodyAngularMotor {
            target_velocity: Vec3::X,
            settings: motor(),
        },
    );
}

#[test]
fn one_body_angular_servo() {
    use rust_bepuphysics::physics::constraints::one_body_angular_servo::OneBodyAngularServo;
    exercise(
        1,
        OneBodyAngularServo {
            target_orientation: Quat::IDENTITY,
            spring_settings: spring(),
            servo_settings: servo(),
        },
    );
}

#[test]
fn one_body_linear_motor() {
    use rust_bepuphysics::physics::constraints::one_body_linear_motor::OneBodyLinearMotor;
    exercise(
        1,
        OneBodyLinearMotor {
            local_offset: Vec3::ZERO,
            target_velocity: Vec3::X,
            settings: motor(),
        },
    );
}

#[test]
fn one_body_linear_servo() {
    use rust_bepuphysics::physics::constraints::one_body_linear_servo::OneBodyLinearServo;
    exercise(
        1,
        OneBodyLinearServo {
            local_offset: Vec3::ZERO,
            target: Vec3::Y,
            spring_settings: spring(),
            servo_settings: servo(),
        },
    );
}

#[test]
fn point_on_line_servo() {
    use rust_bepuphysics::physics::constraints::point_on_line_servo::PointOnLineServo;
    exercise(
        2,
        PointOnLineServo {
            local_offset_a: Vec3::ZERO,
            local_offset_b: Vec3::ZERO,
            local_direction: Vec3::Y,
            servo_settings: servo(),
            spring_settings: spring(),
        },
    );
}

#[test]
fn swing_limit() {
    use rust_bepuphysics::physics::constraints::swing_limit::SwingLimit;
    exercise(
        2,
        SwingLimit {
            axis_local_a: Vec3::X,
            axis_local_b: Vec3::Y,
            minimum_dot: 0.3,
            spring_settings: spring(),
        },
    );
}

#[test]
fn swivel_hinge() {
    use rust_bepuphysics::physics::constraints::swivel_hinge::SwivelHinge;
    exercise(
        2,
        SwivelHinge {
            local_offset_a: Vec3::ZERO,
            local_swivel_axis_a: Vec3::Z,
            local_offset_b: Vec3::ZERO,
            local_hinge_axis_b: Vec3::Y,
            spring_settings: spring(),
        },
    );
}

#[test]
fn twist_limit() {
    use rust_bepuphysics::physics::constraints::twist_limit::TwistLimit;
    exercise(
        2,
        TwistLimit {
            local_basis_a: Quat::IDENTITY,
            local_basis_b: Quat::from_rotation_z(0.5),
            minimum_angle: -0.2,
            maximum_angle: 0.2,
            spring_settings: spring(),
        },
    );
}

#[test]
fn twist_motor() {
    use rust_bepuphysics::physics::constraints::twist_motor::TwistMotor;
    exercise(
        2,
        TwistMotor {
            local_axis_a: Vec3::X,
            local_axis_b: Vec3::X,
            target_velocity: 1.,
            settings: motor(),
        },
    );
}

#[test]
fn twist_servo() {
    use rust_bepuphysics::physics::constraints::twist_servo::TwistServo;
    exercise(
        2,
        TwistServo {
            local_basis_a: Quat::IDENTITY,
            local_basis_b: Quat::from_rotation_z(0.5),
            target_angle: 0.1,
            spring_settings: spring(),
            servo_settings: servo(),
        },
    );
}

#[test]
fn volume_constraint() {
    use rust_bepuphysics::physics::constraints::volume_constraint::VolumeConstraint;
    exercise(
        4,
        VolumeConstraint {
            target_scaled_volume: 0.8,
            spring_settings: spring(),
        },
    );
}

#[test]
fn weld() {
    use rust_bepuphysics::physics::constraints::weld::Weld;
    exercise(
        2,
        Weld {
            local_offset: Vec3::ZERO,
            local_orientation: Quat::IDENTITY,
            spring_settings: spring(),
        },
    );
}
