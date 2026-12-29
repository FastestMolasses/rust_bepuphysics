# Physics aliasing report

## Results

The original failure in `paths::fallback_batch` passes with Tree Borrows. The release `step_time` position hash is `570e9195920d6d76` with 1, 4 and 7 threads. The hash covers that deterministic pile simulation. It does not establish bitwise equivalence for every scene. I made no timing assessment.

## What changed and why

### Active constraint removal · a2d16e0

`Bodies::remove_at` owned the bodies through a protected mutable reference. Removing a constraint followed `Solver::bodies` back to the same object through an independent pointer. The intervening read invalidated the access used later to return the body ID. Tree Borrows reported the conflict at the ID pool write. The caller now lends its own bodies reference to `Solver::remove_active`. Ordinary and sequential fallback removal use that same borrow for body lists and index-to-handle lookups. Public removal entry points still work independently.

### Shared worker paths · 79c40c1

An exclusive reference to an entire object can conflict with another job's access even if the jobs update different elements. Raw buffer descriptors also require independent guarantees about ownership of the backing allocations. These changes rely on the existing job partitioning and joins.

- **Overlap and pair cache.** Jobs share the phase and fixed lookup data. Each worker accesses its own collision batcher, pending lists, removal cache and memory pool. Pair ownership determines which cache and freshness entries it may write. A manifold callback no longer borrows the phase mutably while the batcher is live.
- **Contact update.** Two pairs can occupy different lanes of one SIMD bundle. The old type-erased path manufactured a mutable phase reference and borrowed an entire batch or vector to update a lane. Built-in accessors now use shared constraint lookup and direct scalar writes for the assigned lane of convex and nonconvex contact data and impulses.
- **Preflush, freshness and removal.** Sort jobs own one type, speculative searches own ranges and use only the batch handle sets, and the add job owns insertion. Flush jobs separately access body lists, kinematic handles, ordinary and fallback handle sets, the handle pool, and individual type batches. Each type-batch job uses a local handle-map descriptor for its own indices. The existing lock still protects the empty-batch list.
- **Solver and batch compression.** Solve workers share solver and type-batch metadata. One- through four-body processors write only scheduled bundles and writable body state. Compression uses a shared lookup before moving constraints. The sort slice starts from the allocation pointer, avoiding a slice spanning multiple elements derived from one element's reference.
- **Sleeping and waking.** Workers share phase contexts. Body copies, handle maps and constraint transfers use reserved output regions or individual lanes. A gather job has a local descriptor where a mutable descriptor is required. Fallback and constrained kinematic updates access their assigned fields under the existing scheduling and locking rules.
- **Pose prediction, broad phase and statics.** Prediction already shared its worker context. Its bounding-box batcher now accesses the assigned collidable and leaf without borrowing the entire active set and broad phase exclusively. Sleeping separates active-tree removal from static-tree insertion, uses preallocated tree capacity to avoid borrowing the pool during concurrent cache work, and updates only the moved static's entry. Body compaction accesses the affected active solver data. Legacy parallel refinement shares job data and uses a local tree header for each refinement job.

### Failures exposed by the new simulations · 77382ca

- Removing a sleeping body or joint woke its island through a stored pointer to an already borrowed owner. Body and solver edits now pass the caller's pointers in a temporary synchronous wake context. This avoids storing short-lived reborrows in the simulation graph.
- Speculative setup could invalidate saved pointers to pending constraints by reborrowing a complete worker. Setup derives field pointers from the worker array, keeping unrelated field borrows separate.
- Mesh collision published a triangle pointer before another mutable borrow initialized the triangle. The convex-mesh, compound-mesh and mesh-pair paths now finish initialization before publishing the pointer. The sphere-mesh test exercised the first path.
- Convex hull creation failed to return the temporary `edge_face_counts` buffer. The pool check exposed this ownership leak. The buffer is now returned after use.
- `Triangle` now implements `Default` for shape registration. On AArch64 under Miri, the existing portable reciprocal and reciprocal-square-root implementations replace unsupported NEON estimate intrinsics. Miri may produce different rounding on those operations. Native builds keep the NEON instructions. No interpreter checks were disabled.

### Tree builder and worker pools · ef60e74

- An odd bin count could leave the next worker's vector bounds misaligned after the integer count array. The two-worker test failed with a misaligned dereference before the fix. The persistent stride, temporary header and temporary stride now round up to the alignment of `BoundingBox4`. Logical bin counts are unchanged.
- Single-thread storage uses `align_offset` and in-allocation pointer arithmetic. The scheduler retains `*mut Job` through reset and disposal. Both changes remove integer round trips that concealed provenance from Miri.
- The new tree test then exposed a dangling pointer in the queued child job. Its stack context formerly died at the end of the enqueue branch. It now lives through the continuation wait. Centroid and binning jobs share task metadata and write their own result slots. Child jobs share the leaf descriptor and write distinct leaves. Worker pool borrows now end before nested task scheduling can allocate from the same pool.
- A shared reference to a worker pool cannot coexist with mutation of that pool. The accessor now requires an unsafe call. Debug tests check for outstanding allocations in both worker pools after each simulation step and after the parallel build. The pool's debug tracker counts outstanding loans, so retained capacity is allowed.

## Public API

| Item | Change and caller obligation |
| --- | --- |
| `ITypeProcessor::warm_start` | Now `unsafe fn`, with `&TypeBatch` in place of `&mut TypeBatch`. The solver reserves writable bundles and body state for the job and keeps storage fixed until join. |
| `ITypeProcessor::solve` | Same signature change and ownership requirements. |
| `ITypeProcessor::incrementally_update_for_substep` | Same signature change and ownership requirements. |
| `IThreadDispatcher::worker_pool` | Now `unsafe fn worker_pool(&self, worker_index: i32) -> &BufferPool`. Prevent mutable access to that pool for the borrow's full lifetime. |

All four processor arities implement the revised trait methods. The shared batch parameter allows disjoint jobs to use one descriptor without making a separate copy per solver call. Implementors of these traits must update their signatures. The `Default` implementation for `Triangle` is additive. The public `NarrowPhaseGeneric::handle_overlap` and `update_constraints_for_pair` retain their original mutable receivers.

## Measurement notes

- **Per body** — pose prediction and bounding-box writes use shared descriptors and element pointers. Compaction and sleep/wake transfers narrow accesses to the affected body, index or leaf.
- **Per pair** — worker cache lookup, batcher access, contact lane and impulse stores, pair-cache updates, freshness checks and speculative batch lookup changed. Explicit worker index checks replace indexing checks. Mesh triangle setup changed the order of initialization and pointer publication.
- **Per constraint or bundle** — removal passes the original bodies borrow. Warm start, iterations, substep updates, compression lookups and sleep/wake transfers use shared metadata and narrower writes. Solver edits obtain the sleeping set before waking, using the same lookup formerly done by the awakener.
- **Other costs** — one local handle-map descriptor per removal job, a type-batch descriptor for island gathering, a tree header per legacy refinement job, and a temporary awakener for an actual sleeping-set edit. These are shallow descriptors. Bin padding is per worker and the hull buffer return is at construction. No additional per-body, per-pair or per-constraint copies, locks or atomics were introduced.

## Verification and coverage

I ran the checks offline from `checks` with at most four build jobs and at most three interpreted tests at a time. `cargo test` passed, including the native stacking and larger path tests. `cargo run --release --bin step_time` produced the hashes above.

Miri used `MIRIFLAGS="-Zmiri-disable-isolation -Zmiri-tree-borrows"` with `cargo miri test --features glam/core-simd --target-dir target/miri --test <target> [test_name] -- --test-threads=1`. The table summarizes passing runs during the changes, including individual named runs. I repeated the original suites after the tree changes, then repeated `fallback_batch`, `two_workers` and both native commands after the public overlap receiver was restored in 90d15d7.

| Target | Tree Borrows coverage |
| --- | --- |
| `single_body` | 7 passed. Falling box, box on static box, sphere and capsule on a floor, stacked boxes, sleep/wake, removal and replacement. |
| `paths` | 2 passed. Scalar and wide box expansion plus a seven-sphere chain with ordinary and fallback batches, compaction and removal. The two pre-existing Miri ignores are listed below. |
| `contacts` | 10 passed. A dynamic sphere contacts each of a cylinder, triangle, octahedral convex hull, compound, big compound and one-triangle mesh for two steps. Each test checks separation, removes the supporting static, then checks gravity and stale-contact removal. Three island tests check distance, wake propagation, removing an awake or sleeping body with a joint and contact, and removing a sleeping joint. A deterministic two-worker test checks five spheres on a box for two steps and finished within three minutes. |
| `joints` | 30 passed. One to four separated spheres, zero gravity, initial linear and angular velocity, a finite response and a change in velocity, typed description read and reapplication, then removal. |
| `tree` | 2 passed. Nine leaves with inline and spilled single-thread storage, then 1,025 leaves and five bins on two workers to cross the parallel binning threshold. Checks structure, every leaf's bounds and pool returns. |

### Constraint descriptions exercised by the joint tests

- Angular axis gear motor, angular axis motor, angular hinge, angular motor, angular servo, angular swivel hinge.
- Ball socket, ball socket motor, ball socket servo, hinge, swivel hinge, weld, point on line servo.
- Center distance constraint, center distance limit, distance limit, distance servo, linear axis limit, linear axis motor, linear axis servo.
- One body angular motor, one body angular servo, one body linear motor, one body linear servo.
- Swing limit, twist limit, twist motor, twist servo, area constraint, volume constraint.

### Limits and remaining concerns

- `paths::many_pairs_separate_at_once` and `paths::threads_do_not_change_the_result` retain their existing Miri ignores and passed natively. I ran the separate stacking suite and the 3,000-box pile natively only.
- The shape tests cover selected discrete pairs. They do not cover the full pair matrix, compound-mesh or mesh-mesh contact, every manifold size, continuous sweeps, ray queries, or all shape mutations. The joint tests use generic addition and typed description access. They do not exercise every convenience overload, parameter combination, fallback layout or incremental substep kernel.
- Two workers exercise a limited set of schedules. Large parallel preflush and removal jobs, solver stage boundaries, concurrent island transfers, compression and legacy refinement need more schedule coverage. In particular, disjointness depends on the scheduler preserving the assigned bundle, lane, treelet and handle ranges. I did not run a thread sanitizer.
- Further audit candidates include overlapping mutable accesses through body and static reference wrappers or copied buffer descriptors, kinematic transitions, and callback reentry into simulation or pool operations. Callback thread safety also depends on the implementation. The small tests do not demonstrate that arbitrary safe clients or custom callbacks preserve these invariants. I have no additional failing reproducer for these concerns.
- Passing Tree Borrows covers the executed paths and schedules. Native AArch64 estimates, other architectures and release-only behavior remain outside those runs.
