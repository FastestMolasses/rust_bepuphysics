//! cargo run --offline --release --bin random_scenes -- FIRST_SEED SCENES SECONDS
//! A zero limit means unlimited. To replay a reduction, append the printed
//! comma-separated operation indices as a fourth argument.
#![feature(portable_simd)]
#![feature(generic_const_exprs)]

#[path = "../../../tests/common/mod.rs"]
mod common;

use common::TestSim;
use glam::{Quat, Vec3};
use rust_bepuphysics::physics::{
    body_description::{BodyActivityDescription, BodyDescription},
    body_properties::{BodyVelocity, RigidPose},
    collidables::{
        big_compound::BigCompound,
        box_shape::Box as Cuboid,
        capsule::Capsule,
        collidable::ContinuousDetection,
        collidable_description::CollidableDescription,
        compound::{Compound, CompoundChild},
        convex_hull::ConvexHull,
        cylinder::Cylinder,
        mesh::Mesh,
        shape::IConvexShape,
        shapes::Shapes,
        sphere::Sphere,
        triangle::Triangle,
        typed_index::TypedIndex,
    },
    collision_detection::broad_phase::BroadPhase,
    constraints::{
        ball_socket::BallSocket, center_distance_constraint::CenterDistanceConstraint,
        center_distance_limit::CenterDistanceLimit, spring_settings::SpringSettings,
    },
    handles::{BodyHandle, ConstraintHandle, StaticHandle},
    simulation::Simulation,
    solve_description::SolveDescription,
    static_description::StaticDescription,
};
use rust_bepuphysics::utilities::thread_dispatcher::{IThreadDispatcher, ThreadDispatcher};
use std::{
    collections::BTreeMap,
    env,
    process::{self, Command},
    time::{Duration, Instant},
};

struct Rng(u64);
impl Rng {
    fn pick(&mut self, n: usize) -> usize {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 32) as usize % n
    }
    fn signed(&mut self) -> f32 {
        self.pick(2001) as f32 * 0.001 - 1.
    }
    fn vector(&mut self) -> Vec3 {
        Vec3::new(self.signed(), self.signed(), self.signed())
    }
}

// Logical IDs never get reused, even if the simulation recycles a handle.
// Deleting an operation during reduction makes its dependents no-ops.
#[derive(Clone, Copy, Debug)]
enum Op {
    Body(usize, usize, Vec3, Vec3, bool, bool),
    Static(usize, usize, Vec3),
    Joint(usize, usize, usize, usize),
    RemoveBody(usize),
    RemoveStatic(usize),
    RemoveJoint(usize),
    Shape(usize, usize),
    Velocity(usize, Vec3, Vec3),
    Awake(usize, bool),
    Step,
}
use Op::*;

fn plan(seed: u64) -> (i32, Vec<Op>) {
    let mut r = Rng(seed);
    let substeps = 1 + r.pick(4) as i32;
    let mut ops = vec![
        Static(0, 9, -0.5 * Vec3::Y),
        Static(1, 7, Vec3::new(0., 0.08, 0.)),
        Static(2, 8, Vec3::new(3., 0.08, 0.)),
    ];
    let n = if r.pick(24) == 0 {
        260
    } else {
        14 + r.pick(35)
    };
    let mut live: Vec<_> = (0..n).collect();
    let spacing = 0.88 + r.signed() * 0.11;
    for i in 0..n {
        let shape = if i < 7 { i } else { r.pick(7) };
        let base = Vec3::new(
            (i % 7) as f32 - 2.,
            (i / 28) as f32,
            ((i / 7) % 4) as f32 - 1.,
        );
        let position = base * spacing + Vec3::Y * 0.44 + r.vector() * 0.08;
        let ccd = i % 9 == 0;
        let velocity = if ccd {
            r.vector() - Vec3::Y * 35.
        } else {
            r.vector() * 1.5
        };
        ops.push(Body(i, shape, position, velocity, i % 13 == 6, ccd));
    }
    for j in 0..4 {
        let a = j * 2;
        ops.push(Joint(j, a, a + 1, r.pick(3)));
    }
    let mut next = n;
    let mut joints = vec![0, 1, 2, 3];
    let mut next_joint = 4;
    let mut statics = vec![1, 2];
    let mut next_static = 3;
    for frame in 0..(12 + r.pick(14)) {
        ops.push(Step);
        let id = live[r.pick(live.len())];
        match frame % 5 {
            0 => {
                let p = Vec3::new(2., 1.5, 0.) + r.vector();
                ops.push(Body(next, r.pick(7), p, r.vector() * 3., false, true));
                live.push(next);
                next += 1;
                ops.push(Static(next_static, r.pick(9), Vec3::X + r.vector()));
                statics.push(next_static);
                next_static += 1;
            }
            1 => {
                ops.push(Shape(id, r.pick(7)));
                ops.push(Velocity(id, r.vector() * 5., r.vector() * 3.));
            }
            2 => {
                let a = if frame == 2 { 0 } else { id };
                let b = live
                    .iter()
                    .copied()
                    .cycle()
                    .skip(r.pick(live.len()))
                    .find(|&b| b != a && !(b < n && b % 13 == 6))
                    .unwrap();
                ops.push(Joint(next_joint, a, b, r.pick(3)));
                joints.push(next_joint);
                next_joint += 1;
                ops.push(Awake(a, false));
                ops.push(Step);
                ops.push(Awake(a, true));
            }
            3 => {
                ops.push(RemoveJoint(joints.swap_remove(r.pick(joints.len()))));
                ops.push(RemoveStatic(statics.swap_remove(r.pick(statics.len()))));
            }
            _ => ops.push(RemoveBody(live.swap_remove(r.pick(live.len())))),
        }
    }
    ops.push(Step);
    (substeps, ops)
}

fn shapes_for_scene(s: &mut Simulation) -> [TypedIndex; 10] {
    // SAFETY: Setup owns the registry and its pool. Every nonconvex
    // buffer is initialized here, transferred once and freed after use.
    unsafe {
        let shapes = &mut *s.shapes.cast::<Shapes>();
        let pool = s.buffer_pool;
        let ball = shapes.add(&Sphere::new(0.44));
        let child = shapes.add(&Sphere::new(0.27));
        let cube = shapes.add(&Cuboid::new(0.86, 0.84, 0.82));
        let capsule = shapes.add(&Capsule::new(0.3, 0.38));
        let cylinder = shapes.add(&Cylinder::new(0.4, 0.9));
        let points = [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::X, -Vec3::Y, -Vec3::Z].map(|v| v * 0.52);
        let (hull, _) = ConvexHull::new(&points, &mut *pool);
        let hull = shapes.add_convex_hull(&hull);
        let children = || {
            let mut list = (*pool).take::<CompoundChild>(2);
            for (i, x) in [-0.28, 0.28].into_iter().enumerate() {
                *list.get_mut(i as i32) =
                    CompoundChild::new(&RigidPose::new(x * Vec3::X, Quat::IDENTITY), child);
            }
            list
        };
        let compound = shapes.add_compound(&Compound::new(children()));
        let big = BigCompound::new(children(), shapes, &mut *pool);
        let big = shapes.add_big_compound(&big);
        let a = Vec3::new(-1., 0., -1.);
        let b = Vec3::new(1., 0., -1.);
        let c = Vec3::new(1., 0., 1.);
        let d = Vec3::new(-1., 0., 1.);
        let face = Triangle::new(a, b, c);
        let triangle = shapes.add(&face);
        let mut faces = (*pool).take::<Triangle>(2);
        *faces.get_mut(0) = face;
        *faces.get_mut(1) = Triangle::new(a, c, d);
        let mesh = shapes.add_mesh(&Mesh::new(faces, Vec3::ONE, &mut *pool));
        let ground = shapes.add(&Cuboid::new(30., 1., 30.));
        [
            ball, cube, capsule, cylinder, hull, compound, big, triangle, mesh, ground,
        ]
    }
}

type Frame = Vec<(usize, [u32; 13])>;

#[derive(Default)]
struct Handles {
    bodies: BTreeMap<usize, BodyHandle>,
    statics: BTreeMap<usize, StaticHandle>,
    joints: BTreeMap<usize, (ConstraintHandle, usize, usize)>,
}

impl Handles {
    fn apply(&mut self, s: &mut Simulation, shapes: &[TypedIndex], op: Op) {
        // SAFETY: Edits only run between joined steps on this simulation.
        // The maps contain live handles, and body removal retires its joints.
        // Each joint has two distinct endpoints including at least one dynamic.
        unsafe {
            match op {
                Body(id, k, p, v, kinematic, ccd) => {
                    let mut collidable = CollidableDescription::from(shapes[k]);
                    if ccd {
                        collidable.continuity = ContinuousDetection::continuous_default();
                        collidable.maximum_speculative_margin = 0.02;
                    }
                    let pose = RigidPose::new(p, Quat::from_rotation_y(v.x));
                    let mut velocity = BodyVelocity::default();
                    velocity.linear = v;
                    let activity = BodyActivityDescription::new(0.01, 5);
                    let desc = if kinematic {
                        BodyDescription::create_kinematic(pose, velocity, collidable, activity)
                    } else {
                        // Use a common positive inertia so shape changes keep mass properties.
                        BodyDescription::create_dynamic(
                            pose,
                            velocity,
                            Sphere::new(0.45).compute_inertia(1.),
                            collidable,
                            activity,
                        )
                    };
                    self.bodies.insert(id, (*s.bodies).add(&desc));
                }
                Static(id, k, p) => {
                    let desc = StaticDescription::with_discrete(
                        RigidPose::new(p, Quat::IDENTITY),
                        shapes[k],
                    );
                    self.statics.insert(id, (*s.statics).add(&desc));
                }
                Joint(id, i, j, k) => {
                    let (Some(&a), Some(&b)) = (self.bodies.get(&i), self.bodies.get(&j)) else {
                        return;
                    };
                    let pa = *(*s.bodies).get_body_reference(a).pose();
                    let pb = *(*s.bodies).get_body_reference(b).pose();
                    let delta = pb.position - pa.position;
                    let d = delta.length();
                    let spring = SpringSettings::new(10., 1.);
                    let h = match k {
                        0 => (*s.solver).add_two_body(
                            a,
                            b,
                            &CenterDistanceConstraint {
                                target_distance: d,
                                spring_settings: spring,
                            },
                        ),
                        1 => (*s.solver).add_two_body(
                            a,
                            b,
                            &CenterDistanceLimit::new(0.9 * d, 1.1 * d, spring),
                        ),
                        _ => (*s.solver).add_two_body(
                            a,
                            b,
                            &BallSocket {
                                local_offset_a: pa.orientation.conjugate() * (delta * 0.5),
                                local_offset_b: pb.orientation.conjugate() * (delta * -0.5),
                                spring_settings: spring,
                            },
                        ),
                    };
                    self.joints.insert(id, (h, i, j));
                }
                RemoveJoint(id) => {
                    if let Some((h, _, _)) = self.joints.remove(&id) {
                        (*s.solver).remove(h);
                    }
                }
                RemoveStatic(id) => {
                    if let Some(h) = self.statics.remove(&id) {
                        (*s.statics).remove(h);
                    }
                }
                RemoveBody(id) => {
                    if let Some(h) = self.bodies.remove(&id) {
                        self.joints.retain(|_, &mut (_, a, b)| a != id && b != id);
                        (*s.bodies).remove(h);
                    }
                }
                Shape(id, k) => {
                    if let Some(&h) = self.bodies.get(&id) {
                        (*s.bodies).set_shape(h, shapes[k]);
                    }
                }
                Velocity(id, v, w) => {
                    if let Some(&h) = self.bodies.get(&id) {
                        let body = (*s.bodies).get_body_reference(h);
                        body.set_awake(true);
                        let vel = body.velocity_mut();
                        vel.linear = v;
                        vel.angular = w;
                    }
                }
                Awake(id, value) => {
                    if let Some(&h) = self.bodies.get(&id) {
                        (*s.bodies).get_body_reference(h).set_awake(value);
                    }
                }
                Step => unreachable!(),
            }
        }
    }

    fn check(&self, s: &Simulation) -> Frame {
        // SAFETY: The step joined all workers. Only read live elements in
        // allocated sets, checking both mappings before reading motion data.
        unsafe {
            let bp = &*s.broad_phase.cast::<BroadPhase>();
            bp.active_tree.validate();
            bp.static_tree.validate();
            let bodies = &*s.bodies;
            let mut total = 0;
            for i in 0..bodies.sets.len() {
                let set = bodies.sets.get(i);
                if !set.allocated() {
                    continue;
                }
                total += set.count as usize;
                for j in 0..set.count {
                    let h = *set.index_to_handle.get(j);
                    assert!((0..bodies.handle_to_location.len()).contains(&h.0));
                    let loc = bodies.handle_to_location.get(h.0);
                    assert_eq!((loc.set_index, loc.index), (i, j));
                }
            }
            assert_eq!(total, self.bodies.len());
            let statics = &*s.statics;
            assert_eq!(self.statics.len(), statics.count as usize);
            for &h in self.statics.values() {
                assert!(statics.static_exists(h));
                let i = *statics.handle_to_index.get(h.0);
                assert!((0..statics.count).contains(&i));
                assert_eq!(*statics.index_to_handle.get(i), h);
            }
            for &(joint, _, _) in self.joints.values() {
                assert!((*s.solver).constraint_exists(joint));
            }
            self.bodies
                .iter()
                .map(|(&id, &h)| {
                    assert!(bodies.body_exists(h));
                    let loc = bodies.handle_to_location.get(h.0);
                    assert!((0..bodies.sets.len()).contains(&loc.set_index));
                    let set = bodies.sets.get(loc.set_index);
                    assert!(set.allocated() && (0..set.count).contains(&loc.index));
                    assert_eq!(*set.index_to_handle.get(loc.index), h);
                    let m = &set.dynamics_state.get(loc.index).motion;
                    let mut values = [0.; 13];
                    values[..3].copy_from_slice(&m.pose.position.to_array());
                    values[3..7].copy_from_slice(&m.pose.orientation.to_array());
                    values[7..10].copy_from_slice(&m.velocity.linear.to_array());
                    values[10..].copy_from_slice(&m.velocity.angular.to_array());
                    assert!(values.iter().all(|x| x.is_finite()), "body {id} {values:?}");
                    (id, values.map(f32::to_bits))
                })
                .collect()
        }
    }
}

fn run(substeps: i32, ops: &[Op], keep: &[usize]) {
    let mut reference = Vec::new();
    for threads in [1, 2, 4, 7] {
        let dispatcher = ThreadDispatcher::new(threads, 16384);
        let mut sim = TestSim::with_config(
            -10. * Vec3::Y,
            SolveDescription::with_defaults(3, substeps),
            0.7,
        );
        let s = &mut sim.simulation;
        s.deterministic = true;
        let shapes = shapes_for_scene(s);
        let mut handles = Handles::default();
        let mut step = 0;
        for &i in keep {
            if matches!(ops[i], Step) {
                s.timestep(1. / 60., Some(&dispatcher));
                let actual = handles.check(s);
                if threads == 1 {
                    reference.push(actual);
                } else {
                    let expected = &reference[step];
                    assert_eq!(actual.len(), expected.len());
                    for (a, b) in actual.iter().zip(expected) {
                        assert_eq!(a, b, "step {step} threads {threads} operation {i}");
                    }
                }
                step += 1;
            } else {
                handles.apply(s, &shapes, ops[i]);
            }
        }
        // SAFETY: The last dispatch has joined. Retire collidables before
        // returning their shared shapes, and each owned allocation only once.
        unsafe {
            for h in handles.bodies.into_values() {
                (*s.bodies).remove(h);
            }
            for h in handles.statics.into_values() {
                (*s.statics).remove(h);
            }
            for k in [8, 6, 5, 4] {
                (*s.shapes.cast::<Shapes>()).remove_and_dispose(&shapes[k], &mut *s.buffer_pool);
            }
        }
        sim.dispose_and_check_pool();
        for i in 0..threads {
            // SAFETY: No tasks remain and the dispatcher still owns the pools.
            unsafe { dispatcher.worker_pool(i) }.assert_empty();
        }
    }
}

fn indices(keep: &[usize]) -> String {
    keep.iter()
        .map(usize::to_string)
        .collect::<Vec<_>>()
        .join(",")
}

fn attempt(seed: u64, keep: &[usize]) -> Result<(), (String, String)> {
    // Isolate worker panics, aborts and hangs so reduction can continue.
    let output = Command::new(env::current_exe().unwrap())
        .arg("--trial")
        .arg(seed.to_string())
        .arg(indices(keep))
        .output()
        .unwrap();
    if output.status.success() {
        return Ok(());
    }
    let detail = String::from_utf8_lossy(&output.stderr).into_owned();
    let signature = detail
        .lines()
        .find_map(|l| l.strip_prefix("failure "))
        .map(str::to_owned)
        .unwrap_or_else(|| output.status.to_string());
    Err((signature, detail))
}

fn shrink(mut keep: Vec<usize>, fails: impl Fn(&[usize]) -> bool) -> Vec<usize> {
    // Delta debugging down to individual operations. Repeat after a
    // successful deletion, since other operations can become redundant.
    let mut chunks = 2;
    while !keep.is_empty() {
        let size = keep.len().div_ceil(chunks);
        let mut reduced = false;
        for start in (0..keep.len()).step_by(size) {
            let mut trial = keep.clone();
            trial.drain(start..(start + size).min(keep.len()));
            if fails(&trial) {
                keep = trial;
                chunks = chunks.saturating_sub(1).max(2);
                reduced = true;
                break;
            }
        }
        if !reduced {
            if size == 1 {
                break;
            }
            chunks *= 2;
        }
    }
    keep
}

#[test]
fn reduction_preserves_required_operations() {
    let original: Vec<_> = (0..101).collect();
    assert_eq!(parse_indices(&indices(&original), 101), original);
    let reduced = shrink(original, |xs| [0, 42, 100].iter().all(|i| xs.contains(i)));
    assert_eq!(reduced, [0, 42, 100]);
}

#[test]
fn replay_with_deleted_bodies_and_joints() {
    let (substeps, ops) = plan(1);
    let keep: Vec<_> = (0..ops.len())
        .filter(|&i| {
            !matches!(ops[i],
        Body(id, ..) if id % 2 == 0)
        })
        .collect();
    run(substeps, &ops, &keep);
}

fn parse_indices(s: &str, len: usize) -> Vec<usize> {
    let ids: Vec<usize> = s
        .split(',')
        .filter(|x| !x.is_empty())
        .map(|x| x.parse().unwrap())
        .collect();
    assert!(ids.windows(2).all(|pair| pair[0] < pair[1]));
    assert!(ids.iter().all(|&i| i < len));
    ids
}

fn main() {
    let args: Vec<_> = env::args().collect();
    if args.get(1).is_some_and(|x| x == "--trial") {
        std::panic::set_hook(Box::new(|p| {
            if let Some(loc) = p.location() {
                eprintln!("failure {loc}");
            }
            eprintln!("{p}");
            process::exit(1);
        }));
        std::thread::spawn(|| {
            std::thread::sleep(Duration::from_secs(30));
            eprintln!("failure timeout");
            process::exit(2);
        });
        let (substeps, ops) = plan(args[2].parse().unwrap());
        run(substeps, &ops, &parse_indices(&args[3], ops.len()));
        return;
    }
    assert!(
        (4..=5).contains(&args.len()),
        "FIRST_SEED SCENES SECONDS [INDICES]"
    );
    let first: u64 = args[1].parse().unwrap();
    let limit: u64 = args[2].parse().unwrap();
    let seconds: u64 = args[3].parse().unwrap();
    let start = Instant::now();
    let mut scenes = 0;
    let mut steps = 0;
    while (limit == 0 || scenes < limit) && (seconds == 0 || start.elapsed().as_secs() < seconds) {
        let seed = first.wrapping_add(scenes);
        let (substeps, ops) = plan(seed);
        let keep = args
            .get(4)
            .map(|x| parse_indices(x, ops.len()))
            .unwrap_or_else(|| (0..ops.len()).collect());
        if let Err((failure, detail)) = attempt(seed, &keep) {
            eprintln!(
                "seed {seed} substeps {substeps} after {scenes} scenes {steps} steps {:.2}s\n{failure}\n{detail}",
                start.elapsed().as_secs_f64()
            );
            let reproduces =
                |trial: &[usize]| attempt(seed, trial).is_err_and(|(key, _)| key == failure);
            let small = shrink(keep, reproduces);
            if !reproduces(&small) {
                eprintln!("Failure was intermittent on replay");
            }
            eprintln!("replay {seed} 1 0 '{}'", indices(&small));
            for i in small {
                eprintln!("{i} {:?}", ops[i]);
            }
            process::exit(1);
        }
        steps += keep.iter().filter(|&&i| matches!(ops[i], Step)).count();
        scenes += 1;
        if scenes % 500 == 0 {
            println!(
                "{scenes} scenes {steps} steps {:.2}s",
                start.elapsed().as_secs_f64()
            );
        }
    }
    println!(
        "first {first} completed {scenes} scenes {steps} steps {:.2}s",
        start.elapsed().as_secs_f64()
    );
}
