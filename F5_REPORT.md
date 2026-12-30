# Parallel physics checks

## Tree update and public API

* Repository-wide call-site search found only `BroadPhase::update2` in the simulation. Removed the unused, racing `BroadPhase::update` path and its `old_refit_and_refine` reproducer. The other three tests remain.
* Removed the public tree modules `tree_multithreaded_refit_refine` and `tree_binned_refine`, including `RefitAndRefineMultithreadedContext`, `BinnedResources` and their members. Removed `Tree::{refit_and_refine, create_binned_resources, binned_refine, collect_subtrees, validate_staging}` and the private scheduling and heap implementation.
* Refinement tasks formerly made simultaneous exclusive references to the shared context and tree, including an exclusive reference derived from a shared one. They now share immutable descriptors. A task borrows only its staging range and writes each output node and child link once. Worker pool borrows end before nested work can run on that worker. The existing public signatures of the task-stack methods are unchanged.
* Miri caught a root read racing a subtree write with a 16-leaf tree. A subtree size covering the whole tree bypassed the root traversal's size threshold. The parallel path caps it one leaf below the tree size. If a cursor inside a subtree wraps, the first and last selected targets could also coincide. Collection now drops that duplicate. An empty dispatch returns without scheduling a stop continuation that no task could complete.
* The two changed callback declarations are `pub trait INarrowPhaseCallbacks: Sync` and `pub trait IPoseIntegratorCallbacks: Sync`. Previously an implementation could mutate a shared `Cell` from several workers. All implementors, including those used on a single thread, now require Sync. Method and constructor signatures are unchanged. The built-in `DefaultNarrowPhaseCallbacks` implements Sync because shared access only reads group data and its filter requires Sync. Both the rejection example and a positive bound check run in the checks doctests. The optional Bevy library check passed.

## Paths exercised

* `tree_open` adds seven workers, 256 leaves, small concurrent refinements, nested reification, both root selection strategies, a wrapping cursor, whole-tree sizes and an empty set of targets.
* `contacts` adds mesh against mesh, mesh against compound and compound against compound. Each checks that penetration produces upward motion.
* `islands` checks a 128-body chain sleeping and waking on two workers, a joint moving from batch 1 to a vacated batch 0 and pulling its endpoints together, and contact joining two constrained pairs so sleeping or waking one end moves the whole island. Both gather and wake use integer division by 64 for the body job count.

## Native random scenes

From `checks`, run `cargo run --offline --release --bin random_scenes -- FIRST_SEED SCENES SECONDS`. The first limit reached stops the run after the current scene. Zero disables that limit. Each scene runs the same generated edits on fresh simulations with 1, 2, 4 and 7 workers. The runner compares all 13 floating-point components of body pose and velocity by bit pattern at every step, including sleeping bodies. It checks finiteness, both directions of the body location mapping, live statics and joints, and both broad-phase trees. At disposal it checks the simulation pool and every worker pool.

* Each seed starts with 14–48 bodies or occasionally 260 to reach threaded broad-phase updates. Shapes include sphere, box, capsule, cylinder, octahedral convex hull, compound, big compound, triangle and mesh. Triangle and mesh are static surfaces. Dynamic bodies use a common positive sphere inertia. The scene includes moving kinematics, fast continuous bodies, gravity and one to four substeps.
* Joint choices are ball socket, center distance and center distance limit. Edits add and remove bodies, statics and joints, replace body shapes, change linear and angular velocities, and force connected bodies asleep and awake. The logical IDs in the script are independent of handle recycling.
* A separate process runs each seed. A panic on any worker, abnormal exit or a 30-second watchdog timeout fails the trial. The reducer deletes chunks and then individual operations while preserving the panic location or exit signature. An edit whose prerequisite was deleted becomes a no-op. The printed replay arguments include the retained operation indices. With reproducible failures the result is minimal under single-operation deletion. There is no guarantee of a global minimum, parameter minimization or reliable reproduction of intermittent failures. A timeout on a heavily loaded host needs investigation.
* `BufferPool::assert_empty(&self)` is now available in release builds too. It checks the existing issued and returned slot counts. Debug builds additionally track individual IDs. The simulation test helper checks the pool before clearing it in both profiles.

## Run log

**46,946 seeds passed in 60.06 minutes.** The 1,091,695 scene steps correspond to 4,366,780 simulation timesteps across the four worker counts. No seed produced a panic, timeout, invalid state, pool imbalance or bit difference. There are no failing random seeds or associated fixes to report. The tree race was found separately under Miri before the random runs.

| Profile | Inclusive seeds | Scenes | Scene steps | Seconds |
| --- | --- | ---: | ---: | ---: |
| Test | 1–48 | 48 | 1,133 | 30.48 |
| Test | 49–2146 | 2,098 | 49,013 | 570.28 |
| Release | 100000–100009 | 10 | 255 | 1.53 |
| Release | 200000–201217 | 1,218 | 28,062 | 601.18 |
| Release | 300000–303862 | 3,863 | 90,119 | 600.03 |
| Release | 400000–404138 | 4,139 | 95,961 | 600.16 |
| Release | 500000–515090 | 15,091 | 351,531 | 600.07 |
| Release | 600000–620478 | 20,479 | 475,621 | 600.00 |

## Work in simulation loops

The tree writeback loops now access individual leaf and parent-link slots via raw pointers instead of borrowing the full tree exclusively. They perform the same remapping and stores. The duplicate-target check runs at cursor wrap, and the size cap and empty-task guard run during refinement setup. The callback bounds are compile-time checks. No new per-body, per-pair or per-constraint work, copies, locks or atomics were added. The pool check runs only when explicitly requested. No speed conclusion was drawn.

## Checks and limits

* `cargo test --offline` in `checks` passed all 81 tests including the two doctests. The release `step_time` hash was `570e9195920d6d76` at 1, 4 and 7 threads before and after adding the scene runner.
* Ran each of the 74 tests in `checks/tests` by exact name under Miri with `glam/core-simd`, `-Zmiri-disable-isolation -Zmiri-tree-borrows`, at most three concurrently. All 71 enabled tests passed. That includes 7 borrow tests, 13 contact tests, 3 island tests, 30 joint tests, 2 paths tests, 7 single-body tests, 3 tree tests and 6 open tree tests, including the separately requested `refine` invocation.
* Three tests retain their existing Miri-only ignores and passed natively. They are `paths::threads_do_not_change_the_result`, `paths::many_pairs_separate_at_once` and `threads::islands_sleep_wake_and_shrink_on_many_threads`. Large piles, mass separation, large repeated sleep/wake/removal stress and the random runner therefore remain native coverage. The focused tree tests dispatch directly. They do not exercise the whole large-scene simulation pipeline under Miri.
* None of the new island or composite contact tests required a simulation fix. Passing Miri covers the schedules it ran. These checks cannot establish memory safety of the entire library, all possible schedules or bitwise equivalence for arbitrary inputs.
