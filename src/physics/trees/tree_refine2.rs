// Translated from BepuPhysics/Trees/Tree_Refine2.cs

use super::leaf::Leaf;
use super::node::{Node, NodeChild};
use super::tree::Tree;
use crate::utilities::bundle_indexing::BundleIndexing;
use crate::utilities::collections::quicklist::QuickList;
use crate::utilities::memory::buffer::Buffer;
use crate::utilities::memory::buffer_pool::BufferPool;
use crate::utilities::task_scheduling::{Task, TaskStack};
use crate::utilities::thread_dispatcher::IThreadDispatcher;
use crate::utilities::vector::Vector;
use std::ffi::c_void;
use std::mem::MaybeUninit;
use std::simd::cmp::SimdPartialEq;

/// Context passed to reify tasks for both root and subtree MT reification.
#[repr(C)]
struct ReifyRefinementContext {
    refinement_node_indices: *mut QuickList<i32>,
    refinement_nodes: *mut Buffer<Node>,
    start_index: i32,
    end_index: i32,
    tree: *const Tree,
}

/// Context for the top-level MT refinement dispatch.
#[repr(C)]
struct RefinementContext {
    root_refinement_size: i32,
    subtree_refinement_size: i32,
    total_leaf_count_in_subtrees: i32,
    target_task_budget: i32,
    worker_count: i32,
    subtree_refinement_targets: QuickList<i32>,
    task_stack: *mut TaskStack,
    deterministic: bool,
    use_priority_queue: bool,
    /// A *copy* of the original tree. Refinements modify memory *pointed to* by the tree,
    /// not the Tree struct itself.
    tree: Tree,
}

const FLAG_FOR_ROOT_REFINEMENT_SUBTREE: i32 = 1 << 30;

/// Upper bound on target_task_count for the reify MT dispatch (C# asserts targetTaskCount < 1024).
const MAX_REIFY_TASKS: usize = 1024;

/// Reify tasks and contexts kept inline before spilling to the worker's pool; C# stackallocs both.
const INLINE_REIFY_TASKS: usize = 64;

const _: () = assert!(
    INLINE_REIFY_TASKS * (size_of::<Task>() + size_of::<ReifyRefinementContext>()) <= 4096
);

/// Stand-in for C#'s `stackalloc T[count]`: inline storage with a `BufferPool` spill for
/// counts beyond `N`. `dispose` must be called on every path that constructed one.
struct StackScratch<T, const N: usize> {
    inline: MaybeUninit<[T; N]>,
    spill: Buffer<T>,
}

impl<T, const N: usize> StackScratch<T, N> {
    #[inline(always)]
    fn take(count: i32, pool: &mut BufferPool) -> Self {
        Self {
            inline: MaybeUninit::uninit(),
            spill: if count > N as i32 {
                pool.take(count)
            } else {
                Buffer::default()
            },
        }
    }

    #[inline(always)]
    fn as_mut_ptr(&mut self) -> *mut T {
        if self.spill.allocated() {
            self.spill.as_mut_ptr()
        } else {
            self.inline.as_mut_ptr() as *mut T
        }
    }

    #[inline(always)]
    fn dispose(&mut self, pool: &mut BufferPool) {
        if self.spill.allocated() {
            pool.return_buffer(&mut self.spill);
        }
    }
}

/// A max-heap entry for the priority-queue based root refinement collection.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub(crate) struct HeapEntry {
    pub index: i32,
    pub cost: f32,
}

/// A buffer-backed binary max-heap used for priority-queue driven root refinement.
pub(crate) struct BinaryHeap {
    pub entries: Buffer<HeapEntry>,
    pub count: i32,
}

impl BinaryHeap {
    pub fn new(entries: Buffer<HeapEntry>) -> Self {
        Self { entries, count: 0 }
    }

    pub fn with_capacity(capacity: i32, pool: &mut BufferPool) -> Self {
        Self::new(pool.take(capacity))
    }

    // Mirrors C# BinaryHeap.Dispose; not reached by the Rust port's current callers.
    #[allow(dead_code)]
    pub fn dispose(&mut self, pool: &mut BufferPool) {
        pool.return_buffer(&mut self.entries);
    }

    pub fn insert(&mut self, index_to_insert: i32, cost: f32) {
        let mut index = self.count;
        self.count += 1;
        // Sift up.
        while index > 0 {
            let parent_index = (index - 1) >> 1;
            let parent = *self.entries.get(parent_index);
            if parent.cost < cost {
                *self.entries.get_mut(index) = parent;
                index = parent_index;
            } else {
                break;
            }
        }
        let entry = self.entries.get_mut(index);
        entry.index = index_to_insert;
        entry.cost = cost;
    }

    pub fn pop(&mut self) -> HeapEntry {
        let entry = *self.entries.get(0);
        self.count -= 1;
        let cost = self.entries.get(self.count).cost;

        let mut index = 0i32;
        loop {
            let child_index_a = (index << 1) + 1;
            let child_index_b = (index << 1) + 2;
            if child_index_b < self.count {
                let child_a = *self.entries.get(child_index_a);
                let child_b = *self.entries.get(child_index_b);
                if child_a.cost > child_b.cost {
                    if cost > child_a.cost {
                        break;
                    }
                    *self.entries.get_mut(index) = *self.entries.get(child_index_a);
                    index = child_index_a;
                } else {
                    if cost > child_b.cost {
                        break;
                    }
                    *self.entries.get_mut(index) = *self.entries.get(child_index_b);
                    index = child_index_b;
                }
            } else if child_index_a < self.count {
                let child_a = *self.entries.get(child_index_a);
                if cost > child_a.cost {
                    break;
                }
                *self.entries.get_mut(index) = *self.entries.get(child_index_a);
                index = child_index_a;
            } else {
                break;
            }
        }
        *self.entries.get_mut(index) = *self.entries.get(self.count);
        entry
    }
}

impl Tree {
    fn reify_root_refinement_node_child(
        &self,
        index: &mut i32,
        refinement_node_indices: &QuickList<i32>,
        real_node_index: i32,
        child_index_in_parent: i32,
    ) {
        if *index < 0 {
            // Leaf child.
            // SAFETY: Only the task reifying this leaf's unique parent writes its slot.
            unsafe {
                *self.leaves.get_ptr(Self::encode(*index)).cast_mut() =
                    Leaf::new(real_node_index, child_index_in_parent);
            }
        } else {
            if (*index as u32) < FLAG_FOR_ROOT_REFINEMENT_SUBTREE as u32 {
                // Internal node part of the refinement; remap.
                *index = refinement_node_indices[*index];
            } else {
                // Internal node NOT part of refinement; strip the flag.
                *index &= !FLAG_FOR_ROOT_REFINEMENT_SUBTREE;
            }
            // SAFETY: Only the parent writes this link, including at a subtree
            // boundary where the subtree task never writes its own root link.
            unsafe {
                let metanode = &mut *self.metanodes.get_ptr(*index).cast_mut();
                metanode.parent = real_node_index;
                metanode.index_in_parent = child_index_in_parent;
            }
        }
    }

    fn reify_root_refinement_range(
        start_index: i32,
        end_index: i32,
        node_indices: &QuickList<i32>,
        refinement_nodes: &Buffer<Node>,
        tree: &Tree,
    ) {
        for i in start_index..end_index {
            let real_node_index = node_indices[i];
            // SAFETY: The caller partitions the staging nodes into disjoint ranges.
            let refined_node =
                unsafe { &mut *(refinement_nodes.as_ptr() as *mut Node).add(i as usize) };
            tree.reify_root_refinement_node_child(
                &mut refined_node.a.index,
                node_indices,
                real_node_index,
                0,
            );
            tree.reify_root_refinement_node_child(
                &mut refined_node.b.index,
                node_indices,
                real_node_index,
                1,
            );
            // SAFETY: Each internal index occurs once in the disjoint target sets.
            unsafe {
                *(tree.nodes.as_ptr() as *mut Node).add(real_node_index as usize) = *refined_node;
            }
        }
    }

    fn reify_root_refinement_st(
        &self,
        refinement_node_indices: &QuickList<i32>,
        refinement_nodes: &Buffer<Node>,
    ) {
        Self::reify_root_refinement_range(
            0,
            refinement_node_indices.count,
            refinement_node_indices,
            refinement_nodes,
            self,
        );
    }

    fn reify_subtree_refinement_node_child(
        &self,
        index: &mut i32,
        refinement_node_indices: &QuickList<i32>,
        real_node_index: i32,
        child_index_in_parent: i32,
    ) {
        if *index < 0 {
            // Leaf child.
            // SAFETY: Only the task reifying this leaf's unique parent writes its slot.
            unsafe {
                *self.leaves.get_ptr(Self::encode(*index)).cast_mut() =
                    Leaf::new(real_node_index, child_index_in_parent);
            }
        } else {
            // Internal node part of the refinement; remap.
            *index = refinement_node_indices[*index];
            // SAFETY: Only the parent writes this link, including at a subtree
            // boundary where the subtree task never writes its own root link.
            unsafe {
                let metanode = &mut *self.metanodes.get_ptr(*index).cast_mut();
                metanode.parent = real_node_index;
                metanode.index_in_parent = child_index_in_parent;
            }
        }
    }

    fn reify_subtree_refinement_range(
        start_index: i32,
        end_index: i32,
        node_indices: &QuickList<i32>,
        refinement_nodes: &Buffer<Node>,
        tree: &Tree,
    ) {
        for i in start_index..end_index {
            let real_node_index = node_indices[i];
            // SAFETY: The caller partitions the staging nodes into disjoint ranges.
            let refined_node =
                unsafe { &mut *(refinement_nodes.as_ptr() as *mut Node).add(i as usize) };
            tree.reify_subtree_refinement_node_child(
                &mut refined_node.a.index,
                node_indices,
                real_node_index,
                0,
            );
            tree.reify_subtree_refinement_node_child(
                &mut refined_node.b.index,
                node_indices,
                real_node_index,
                1,
            );
            // SAFETY: Each internal index occurs once in the disjoint target sets.
            unsafe {
                *(tree.nodes.as_ptr() as *mut Node).add(real_node_index as usize) = *refined_node;
            }
        }
    }

    fn reify_subtree_refinement_st(
        &self,
        refinement_node_indices: &QuickList<i32>,
        refinement_nodes: &Buffer<Node>,
    ) {
        Self::reify_subtree_refinement_range(
            0,
            refinement_node_indices.count,
            refinement_node_indices,
            refinement_nodes,
            self,
        );
    }

    // ── MT reification via TaskStack ──

    unsafe fn reify_root_refinement_task(
        _id: i64,
        untyped_context: *mut c_void,
        _worker_index: i32,
        _dispatcher: &dyn IThreadDispatcher,
    ) {
        // SAFETY: The spawning worker keeps these descriptors fixed until join.
        let ctx = &*(untyped_context as *const ReifyRefinementContext);
        Self::reify_root_refinement_range(
            ctx.start_index,
            ctx.end_index,
            &*ctx.refinement_node_indices,
            &*ctx.refinement_nodes,
            &*ctx.tree,
        );
    }

    unsafe fn reify_root_refinement_mt(
        &self,
        refinement_node_indices: *mut QuickList<i32>,
        refinement_nodes: *mut Buffer<Node>,
        target_task_count: i32,
        worker_index: i32,
        task_stack: *mut TaskStack,
        dispatcher: &dyn IThreadDispatcher,
    ) {
        let count = (*refinement_node_indices).count;
        let nodes_per_task = count / target_task_count;
        let remainder = count - target_task_count * nodes_per_task;
        debug_assert!(
            (target_task_count as usize) < MAX_REIFY_TASKS,
            "Excessive task count for reify"
        );
        let pool = dispatcher.worker_pool_ptr(worker_index);
        let mut task_scratch =
            StackScratch::<Task, INLINE_REIFY_TASKS>::take(target_task_count, &mut *pool);
        let mut context_scratch = StackScratch::<ReifyRefinementContext, INLINE_REIFY_TASKS>::take(
            target_task_count,
            &mut *pool,
        );
        let tasks = task_scratch.as_mut_ptr();
        let contexts = context_scratch.as_mut_ptr();
        let tree_ptr = self as *const Tree;

        let mut previous_end = 0i32;
        for i in 0..target_task_count as usize {
            let c = if (i as i32) < remainder {
                nodes_per_task + 1
            } else {
                nodes_per_task
            };
            let context = contexts.add(i);
            context.write(ReifyRefinementContext {
                refinement_node_indices,
                refinement_nodes,
                tree: tree_ptr,
                start_index: previous_end,
                end_index: previous_end + c,
            });
            previous_end += c;
            tasks.add(i).write(Task::with_context(
                Self::reify_root_refinement_task,
                context as *mut c_void,
                i as i64,
            ));
        }
        let tasks_slice = std::slice::from_raw_parts_mut(tasks, target_task_count as usize);
        (*task_stack).run_tasks_unfiltered(tasks_slice, worker_index, dispatcher, 0);
        context_scratch.dispose(&mut *pool);
        task_scratch.dispose(&mut *pool);
    }

    unsafe fn reify_subtree_refinement_task(
        _id: i64,
        untyped_context: *mut c_void,
        _worker_index: i32,
        _dispatcher: &dyn IThreadDispatcher,
    ) {
        // SAFETY: The spawning worker keeps these descriptors fixed until join.
        let ctx = &*(untyped_context as *const ReifyRefinementContext);
        Self::reify_subtree_refinement_range(
            ctx.start_index,
            ctx.end_index,
            &*ctx.refinement_node_indices,
            &*ctx.refinement_nodes,
            &*ctx.tree,
        );
    }

    unsafe fn reify_subtree_refinement_mt(
        &self,
        refinement_node_indices: *mut QuickList<i32>,
        refinement_nodes: *mut Buffer<Node>,
        target_task_count: i32,
        worker_index: i32,
        task_stack: *mut TaskStack,
        dispatcher: &dyn IThreadDispatcher,
    ) {
        let count = (*refinement_node_indices).count;
        let nodes_per_task = count / target_task_count;
        let remainder = count - target_task_count * nodes_per_task;
        debug_assert!(
            (target_task_count as usize) < MAX_REIFY_TASKS,
            "Excessive task count for reify"
        );
        let pool = dispatcher.worker_pool_ptr(worker_index);
        let mut task_scratch =
            StackScratch::<Task, INLINE_REIFY_TASKS>::take(target_task_count, &mut *pool);
        let mut context_scratch = StackScratch::<ReifyRefinementContext, INLINE_REIFY_TASKS>::take(
            target_task_count,
            &mut *pool,
        );
        let tasks = task_scratch.as_mut_ptr();
        let contexts = context_scratch.as_mut_ptr();
        let tree_ptr = self as *const Tree;

        let mut previous_end = 0i32;
        for i in 0..target_task_count as usize {
            let c = if (i as i32) < remainder {
                nodes_per_task + 1
            } else {
                nodes_per_task
            };
            let context = contexts.add(i);
            context.write(ReifyRefinementContext {
                refinement_node_indices,
                refinement_nodes,
                tree: tree_ptr,
                start_index: previous_end,
                end_index: previous_end + c,
            });
            previous_end += c;
            tasks.add(i).write(Task::with_context(
                Self::reify_subtree_refinement_task,
                context as *mut c_void,
                i as i64,
            ));
        }
        let tasks_slice = std::slice::from_raw_parts_mut(tasks, target_task_count as usize);
        (*task_stack).run_tasks_unfiltered(tasks_slice, worker_index, dispatcher, 0);
        context_scratch.dispose(&mut *pool);
        task_scratch.dispose(&mut *pool);
    }

    // ── MT Refine2 infrastructure ──

    unsafe fn execute_root_refinement_task(
        _id: i64,
        untyped_context: *mut c_void,
        worker_index: i32,
        dispatcher: &dyn IThreadDispatcher,
    ) {
        // SAFETY: refine2_internal keeps the context frozen until join. Only
        // this worker uses its pool, but it can run nested tasks while waiting,
        // so no pool borrow may span a build, dispatch or reification.
        let context = &*(untyped_context as *const RefinementContext);
        let pool = dispatcher.worker_pool_ptr(worker_index);

        let task_count = ((context.target_task_budget as f32 * context.root_refinement_size as f32
            / (context.root_refinement_size + context.total_leaf_count_in_subtrees) as f32)
            .ceil() as i32)
            .max(1);

        let mut root_refinement_subtrees =
            QuickList::<NodeChild>::with_capacity(context.root_refinement_size, &mut *pool);
        let mut root_refinement_node_indices =
            QuickList::<i32>::with_capacity(context.root_refinement_size, &mut *pool);

        if context.use_priority_queue {
            context
                .tree
                .collect_subtrees_for_root_refinement_with_priority_queue(
                    context.root_refinement_size,
                    context.subtree_refinement_size,
                    &mut *pool,
                    &context.subtree_refinement_targets,
                    &mut root_refinement_node_indices,
                    &mut root_refinement_subtrees,
                );
        } else {
            context.tree.collect_subtrees_for_root_refinement(
                context.root_refinement_size,
                context.subtree_refinement_size,
                &mut *pool,
                &context.subtree_refinement_targets,
                &mut root_refinement_node_indices,
                &mut root_refinement_subtrees,
            );
        }

        debug_assert_eq!(
            root_refinement_node_indices.count,
            root_refinement_subtrees.count - 1
        );
        let mut root_refinement_nodes: Buffer<Node> =
            (*pool).take(root_refinement_node_indices.count);
        if task_count > 1 {
            Tree::binned_build_static(
                root_refinement_subtrees
                    .span
                    .slice_count(root_refinement_subtrees.count),
                root_refinement_nodes,
                Buffer::default(),
                Buffer::default(),
                Some(pool),
                Some(dispatcher),
                Some(context.task_stack),
                worker_index,
                context.worker_count,
                task_count,
                16,
                64,
                1.0 / 16.0,
                64,
                context.deterministic,
            );
            context.tree.reify_root_refinement_mt(
                &mut root_refinement_node_indices,
                &mut root_refinement_nodes,
                task_count,
                worker_index,
                context.task_stack,
                dispatcher,
            );
        } else {
            Tree::binned_build_static(
                root_refinement_subtrees
                    .span
                    .slice_count(root_refinement_subtrees.count),
                root_refinement_nodes,
                Buffer::default(),
                Buffer::default(),
                Some(pool),
                None,
                None,
                worker_index,
                -1,
                -1,
                16,
                64,
                1.0 / 16.0,
                64,
                false,
            );
            context
                .tree
                .reify_root_refinement_st(&root_refinement_node_indices, &root_refinement_nodes);
        }

        root_refinement_subtrees.dispose(&mut *pool);
        root_refinement_node_indices.dispose(&mut *pool);
        (*pool).return_buffer(&mut root_refinement_nodes);
    }

    unsafe fn execute_subtree_refinement_task(
        subtree_refinement_target: i64,
        untyped_context: *mut c_void,
        worker_index: i32,
        dispatcher: &dyn IThreadDispatcher,
    ) {
        // SAFETY: refine2_internal keeps the context frozen until join. Only
        // this worker uses its pool, but it can run nested tasks while waiting,
        // so no pool borrow may span a build, dispatch or reification.
        let context = &*(untyped_context as *const RefinementContext);
        let pool = dispatcher.worker_pool_ptr(worker_index);

        let refinement_root_node = &*context
            .tree
            .nodes
            .as_ptr()
            .add(subtree_refinement_target as usize);
        let refinement_leaf_count =
            refinement_root_node.a.leaf_count + refinement_root_node.b.leaf_count;
        let task_count = ((context.target_task_budget as f32 * refinement_leaf_count as f32
            / (context.root_refinement_size + context.total_leaf_count_in_subtrees) as f32)
            .ceil() as i32)
            .max(1);

        let mut subtree_refinement_node_indices =
            QuickList::<i32>::with_capacity(context.subtree_refinement_size, &mut *pool);
        let mut subtree_refinement_leaves =
            QuickList::<NodeChild>::with_capacity(context.subtree_refinement_size, &mut *pool);
        let subtree_stack_buffer: Buffer<i32> = (*pool).take(context.subtree_refinement_size);

        context.tree.collect_subtrees_for_subtree_refinement(
            subtree_refinement_target as i32,
            &subtree_stack_buffer,
            &mut subtree_refinement_node_indices,
            &mut subtree_refinement_leaves,
        );

        let mut refinement_nodes: Buffer<Node> = (*pool).take(subtree_refinement_node_indices.count);

        if task_count > 1 {
            Tree::binned_build_static(
                subtree_refinement_leaves
                    .span
                    .slice_count(subtree_refinement_leaves.count),
                refinement_nodes,
                Buffer::default(),
                Buffer::default(),
                Some(pool),
                Some(dispatcher),
                Some(context.task_stack),
                worker_index,
                context.worker_count,
                task_count,
                16,
                64,
                1.0 / 16.0,
                64,
                context.deterministic,
            );
            context.tree.reify_subtree_refinement_mt(
                &mut subtree_refinement_node_indices,
                &mut refinement_nodes,
                task_count,
                worker_index,
                context.task_stack,
                dispatcher,
            );
        } else {
            Tree::binned_build_static(
                subtree_refinement_leaves
                    .span
                    .slice_count(subtree_refinement_leaves.count),
                refinement_nodes,
                Buffer::default(),
                Buffer::default(),
                Some(pool),
                None,
                None,
                worker_index,
                -1,
                -1,
                16,
                64,
                1.0 / 16.0,
                64,
                false,
            );
            context
                .tree
                .reify_subtree_refinement_st(&subtree_refinement_node_indices, &refinement_nodes);
        }

        // Rebinding kept on purpose: without it the compiler emits two extra dead stores for the
        // returned buffer in this function (verified against the emitted assembly).
        #[allow(clippy::redundant_locals)]
        let mut refinement_nodes = refinement_nodes;
        (*pool).return_buffer(&mut refinement_nodes);
        subtree_refinement_node_indices.dispose(&mut *pool);
        subtree_refinement_leaves.dispose(&mut *pool);
        let mut subtree_stack_buffer = subtree_stack_buffer;
        (*pool).return_buffer(&mut subtree_stack_buffer);
    }

    /// Internal MT Refine2 dispatch.
    pub(crate) unsafe fn refine2_internal(
        &mut self,
        root_refinement_size: i32,
        subtree_refinement_start_index: &mut i32,
        subtree_refinement_count: i32,
        subtree_refinement_size: i32,
        pool: *mut BufferPool,
        worker_index: i32,
        task_stack: *mut TaskStack,
        thread_dispatcher: &dyn IThreadDispatcher,
        internally_dispatch: bool,
        worker_count: i32,
        target_task_budget: i32,
        deterministic: bool,
        use_priority_queue: bool,
    ) {
        if self.leaf_count <= 2 {
            return;
        }
        if root_refinement_size <= 0
            && (subtree_refinement_count <= 0 || subtree_refinement_size <= 0)
        {
            return;
        }
        let mut subtree_refinement_count = subtree_refinement_count;
        // Root collection checks for targets only when crossing the size
        // threshold. Even if both root children are targets, it must stop there.
        let subtree_refinement_size = subtree_refinement_size.min(self.leaf_count - 1);
        if subtree_refinement_size <= 0 {
            subtree_refinement_count = 0;
        }
        let target_task_budget = if target_task_budget < 0 {
            thread_dispatcher.thread_count()
        } else {
            target_task_budget
        };
        let root_refinement_size = root_refinement_size.min(self.leaf_count);

        let subtree_refinement_capacity = BundleIndexing::get_bundle_count(
            subtree_refinement_count as usize,
        ) as i32
            * Vector::<i32>::LEN as i32;
        let mut subtree_refinement_targets =
            QuickList::<i32>::with_capacity(subtree_refinement_capacity, &mut *pool);
        self.find_subtree_refinement_targets(
            subtree_refinement_size,
            subtree_refinement_count,
            subtree_refinement_start_index,
            &mut subtree_refinement_targets,
        );
        // Fill trailing slots with -1 to avoid false matches.
        for i in subtree_refinement_targets.count..subtree_refinement_capacity {
            if i < subtree_refinement_targets.span.len() {
                *subtree_refinement_targets.span.get_mut(i) = -1;
            }
        }

        let root_refinement_count = if root_refinement_size > 0 { 1 } else { 0 };
        let task_count = root_refinement_count + subtree_refinement_targets.count;
        // No subtree is refinable if every candidate has at most two leaves.
        // With no task to finish, a stop continuation would never run.
        if task_count == 0 {
            subtree_refinement_targets.dispose(&mut *pool);
            return;
        }
        let mut tasks: Buffer<Task> = (*pool).take(task_count);

        let mut total_leaf_count_in_subtrees = 0i32;
        for i in 0..subtree_refinement_targets.count {
            let node = &*self
                .nodes
                .as_ptr()
                .add(subtree_refinement_targets[i] as usize);
            total_leaf_count_in_subtrees += node.a.leaf_count + node.b.leaf_count;
        }

        let mut context = RefinementContext {
            root_refinement_size,
            subtree_refinement_size,
            total_leaf_count_in_subtrees,
            target_task_budget,
            subtree_refinement_targets,
            task_stack,
            worker_count,
            deterministic,
            use_priority_queue,
            tree: *self, // copy
        };

        // SAFETY: Target collection stops at each selected subtree and root
        // collection treats those roots as opaque children. Each task owns
        // distinct nodes. Only their immutable descriptors are shared.
        for i in 0..context.subtree_refinement_targets.count {
            *tasks.get_mut(i) = Task::with_context(
                Self::execute_subtree_refinement_task,
                (&raw const context).cast_mut().cast(),
                context.subtree_refinement_targets[i] as i64,
            );
        }
        if root_refinement_size > 0 {
            *tasks.get_mut(task_count - 1) = Task::with_context(
                Self::execute_root_refinement_task,
                (&raw const context).cast_mut().cast(),
                0,
            );
        }

        let tasks_slice =
            std::slice::from_raw_parts_mut(tasks.as_ptr() as *mut Task, task_count as usize);
        if internally_dispatch {
            (*task_stack).allocate_continuation_and_push(
                tasks_slice,
                worker_index,
                thread_dispatcher,
                0,
                TaskStack::get_request_stop_task(task_stack),
            );
            TaskStack::dispatch_workers(thread_dispatcher, task_stack, worker_count);
        } else {
            (*task_stack).run_tasks_unfiltered(tasks_slice, worker_index, thread_dispatcher, 0);
        }

        (*pool).return_buffer(&mut tasks);
        context.subtree_refinement_targets.dispose(&mut *pool);
    }

    /// MT Refine2 with internally managed dispatch. Creates its own TaskStack.
    pub unsafe fn refine2_mt(
        &mut self,
        root_refinement_size: i32,
        subtree_refinement_start_index: &mut i32,
        subtree_refinement_count: i32,
        subtree_refinement_size: i32,
        pool: &mut BufferPool,
        thread_dispatcher: &dyn IThreadDispatcher,
        deterministic: bool,
        use_priority_queue: bool,
    ) {
        let thread_count = thread_dispatcher.thread_count();
        let mut task_stack = TaskStack::new(pool, thread_dispatcher, thread_count, 128, 128);
        self.refine2_internal(
            root_refinement_size,
            subtree_refinement_start_index,
            subtree_refinement_count,
            subtree_refinement_size,
            pool,
            0,
            &mut task_stack,
            thread_dispatcher,
            true,
            thread_count,
            thread_count,
            deterministic,
            use_priority_queue,
        );
        task_stack.dispose(pool, thread_dispatcher);
    }

    /// MT Refine2 using a caller-managed TaskStack. Does not dispatch workers internally.
    pub unsafe fn refine2_mt_with_task_stack(
        &mut self,
        root_refinement_size: i32,
        subtree_refinement_start_index: &mut i32,
        subtree_refinement_count: i32,
        subtree_refinement_size: i32,
        pool: &mut BufferPool,
        thread_dispatcher: &dyn IThreadDispatcher,
        task_stack: *mut TaskStack,
        worker_index: i32,
        target_task_count: i32,
        deterministic: bool,
        use_priority_queue: bool,
    ) {
        self.refine2_internal(
            root_refinement_size,
            subtree_refinement_start_index,
            subtree_refinement_count,
            subtree_refinement_size,
            pool,
            worker_index,
            task_stack,
            thread_dispatcher,
            false,
            thread_dispatcher.thread_count(),
            target_task_count,
            deterministic,
            use_priority_queue,
        );
    }

    fn find_subtree_refinement_targets_recursive(
        &self,
        node_index: i32,
        left_leaf_count: i32,
        subtree_refinement_size: i32,
        target_subtree_refinement_count: i32,
        start_index: &mut i32,
        end_index: i32,
        refinement_targets: &mut QuickList<i32>,
    ) {
        if *start_index >= end_index || refinement_targets.count == target_subtree_refinement_count
        {
            return;
        }

        let node = unsafe { self.nodes.get(node_index) };
        let midpoint = left_leaf_count + node.a.leaf_count;
        if *start_index < midpoint {
            // Go left!
            if node.a.leaf_count <= subtree_refinement_size {
                if node.a.leaf_count > 2 {
                    *refinement_targets.allocate_unsafely() = node.a.index;
                }
                *start_index += node.a.leaf_count;
            } else {
                self.find_subtree_refinement_targets_recursive(
                    node.a.index,
                    left_leaf_count,
                    subtree_refinement_size,
                    target_subtree_refinement_count,
                    start_index,
                    end_index,
                    refinement_targets,
                );
            }
        }

        if *start_index >= end_index || refinement_targets.count == target_subtree_refinement_count
        {
            return;
        }

        if *start_index >= midpoint {
            // Go right!
            if node.b.leaf_count <= subtree_refinement_size {
                if node.b.leaf_count > 2 {
                    *refinement_targets.allocate_unsafely() = node.b.index;
                }
                *start_index += node.b.leaf_count;
            } else {
                self.find_subtree_refinement_targets_recursive(
                    node.b.index,
                    left_leaf_count + node.a.leaf_count,
                    subtree_refinement_size,
                    target_subtree_refinement_count,
                    start_index,
                    end_index,
                    refinement_targets,
                );
            }
        }
    }

    fn find_subtree_refinement_targets(
        &self,
        subtree_refinement_size: i32,
        target_subtree_refinement_count: i32,
        start_index: &mut i32,
        refinement_targets: &mut QuickList<i32>,
    ) {
        if *start_index >= self.leaf_count || *start_index < 0 {
            *start_index = 0;
        }
        let initial_start = *start_index;
        self.find_subtree_refinement_targets_recursive(
            0,
            0,
            subtree_refinement_size,
            target_subtree_refinement_count,
            start_index,
            self.leaf_count,
            refinement_targets,
        );
        if *start_index >= self.leaf_count
            && refinement_targets.count < target_subtree_refinement_count
        {
            *start_index = 0;
            let remaining_leaves = initial_start;
            let before_wrap = refinement_targets.count;
            self.find_subtree_refinement_targets_recursive(
                0,
                0,
                subtree_refinement_size,
                target_subtree_refinement_count,
                start_index,
                remaining_leaves,
                refinement_targets,
            );
            // A previous frame can leave the cursor inside a subtree. Only
            // that subtree can straddle the cut and be selected on both passes.
            if before_wrap > 0 && refinement_targets.count > before_wrap
                && refinement_targets[0] == refinement_targets[refinement_targets.count - 1]
            {
                refinement_targets.count -= 1;
            }
        }
    }

    fn is_node_child_subtree_refinement_target(
        subtree_refinement_bundles: &Buffer<Vector<i32>>,
        child: &NodeChild,
        parent_total_leaf_count: i32,
        subtree_refinement_size: i32,
    ) -> bool {
        if child.leaf_count <= subtree_refinement_size
            && parent_total_leaf_count > subtree_refinement_size
        {
            let search = Vector::<i32>::splat(child.index);
            for i in 0..subtree_refinement_bundles.len() {
                let bundle = *subtree_refinement_bundles.get(i);
                if search.simd_eq(bundle).any() {
                    return true;
                }
            }
        }
        false
    }

    fn try_push_child_for_root_refinement(
        subtree_refinement_size: i32,
        subtree_refinement_root_bundles: &Buffer<Vector<i32>>,
        node_total_leaf_count: i32,
        subtree_budget: i32,
        child: &NodeChild,
        stack: &mut QuickList<(i32, i32)>,
        root_refinement_subtrees: &mut QuickList<NodeChild>,
    ) {
        debug_assert!(subtree_budget >= 0);
        if subtree_budget == 1 {
            let allocated = root_refinement_subtrees.allocate_unsafely();
            *allocated = *child;
            allocated.index |= FLAG_FOR_ROOT_REFINEMENT_SUBTREE;
        } else {
            if Self::is_node_child_subtree_refinement_target(
                subtree_refinement_root_bundles,
                child,
                node_total_leaf_count,
                subtree_refinement_size,
            ) {
                let allocated = root_refinement_subtrees.allocate_unsafely();
                *allocated = *child;
                debug_assert!(
                    allocated.index < FLAG_FOR_ROOT_REFINEMENT_SUBTREE,
                    "Index flag overflow."
                );
                allocated.index |= FLAG_FOR_ROOT_REFINEMENT_SUBTREE;
            } else {
                *stack.allocate_unsafely() = (child.index, subtree_budget);
            }
        }
    }

    fn collect_subtrees_for_root_refinement(
        &self,
        root_refinement_size: i32,
        subtree_refinement_size: i32,
        pool: &mut BufferPool,
        subtree_refinement_targets: &QuickList<i32>,
        root_refinement_node_indices: &mut QuickList<i32>,
        root_refinement_subtrees: &mut QuickList<NodeChild>,
    ) {
        let mut root_stack = QuickList::<(i32, i32)>::with_capacity(root_refinement_size, pool);
        *root_stack.allocate_unsafely() = (0, root_refinement_size);

        let bundle_count =
            BundleIndexing::get_bundle_count(subtree_refinement_targets.count as usize);
        let subtree_refinement_target_bundles = Buffer::<Vector<i32>>::new(
            subtree_refinement_targets.span.as_ptr() as *mut Vector<i32>,
            bundle_count as i32,
            -1,
        );

        while let Some(node_to_visit) = root_stack.try_pop() {
            *root_refinement_node_indices.allocate_unsafely() = node_to_visit.0;
            let node = unsafe { self.nodes.get(node_to_visit.0) };
            let node_total_leaf_count = node.a.leaf_count + node.b.leaf_count;
            debug_assert!(node_to_visit.1 <= node_total_leaf_count);
            let lower_subtree_budget =
                ((node_to_visit.1 + 1) / 2).min(node.a.leaf_count.min(node.b.leaf_count));
            let higher_subtree_budget = node_to_visit.1 - lower_subtree_budget;
            let use_smaller_for_a = lower_subtree_budget == node.a.leaf_count;
            let a_subtree_budget = if use_smaller_for_a {
                lower_subtree_budget
            } else {
                higher_subtree_budget
            };
            let b_subtree_budget = if use_smaller_for_a {
                higher_subtree_budget
            } else {
                lower_subtree_budget
            };

            Self::try_push_child_for_root_refinement(
                subtree_refinement_size,
                &subtree_refinement_target_bundles,
                node_total_leaf_count,
                b_subtree_budget,
                &node.b,
                &mut root_stack,
                root_refinement_subtrees,
            );
            Self::try_push_child_for_root_refinement(
                subtree_refinement_size,
                &subtree_refinement_target_bundles,
                node_total_leaf_count,
                a_subtree_budget,
                &node.a,
                &mut root_stack,
                root_refinement_subtrees,
            );
        }
        root_stack.dispose(pool);
    }

    fn try_push_child_for_root_refinement2(
        &self,
        subtree_refinement_size: i32,
        node_total_leaf_count: i32,
        subtree_refinement_root_bundles: &Buffer<Vector<i32>>,
        child: &NodeChild,
        heap: &mut BinaryHeap,
        root_refinement_subtrees: &mut QuickList<NodeChild>,
    ) {
        if child.index < 0 {
            // Leaf node.
            *root_refinement_subtrees.allocate_unsafely() = *child;
        } else {
            if Self::is_node_child_subtree_refinement_target(
                subtree_refinement_root_bundles,
                child,
                node_total_leaf_count,
                subtree_refinement_size,
            ) {
                let allocated = root_refinement_subtrees.allocate_unsafely();
                *allocated = *child;
                debug_assert!(allocated.index < FLAG_FOR_ROOT_REFINEMENT_SUBTREE);
                allocated.index |= FLAG_FOR_ROOT_REFINEMENT_SUBTREE;
            } else {
                let metric = Self::compute_bounds_metric(child);
                heap.insert(child.index, metric * child.leaf_count as f32);
            }
        }
    }

    fn collect_subtrees_for_root_refinement_with_priority_queue(
        &self,
        root_refinement_size: i32,
        subtree_refinement_size: i32,
        pool: &mut BufferPool,
        subtree_refinement_targets: &QuickList<i32>,
        root_refinement_node_indices: &mut QuickList<i32>,
        root_refinement_subtrees: &mut QuickList<NodeChild>,
    ) {
        let mut heap = BinaryHeap::with_capacity(root_refinement_size, pool);
        heap.insert(0, 0.0);

        let bundle_count =
            BundleIndexing::get_bundle_count(subtree_refinement_targets.count as usize);
        let subtree_refinement_target_bundles = Buffer::<Vector<i32>>::new(
            subtree_refinement_targets.span.as_ptr() as *mut Vector<i32>,
            bundle_count as i32,
            -1,
        );

        while heap.count > 0 && heap.count + root_refinement_subtrees.count < root_refinement_size {
            let entry = heap.pop();
            *root_refinement_node_indices.allocate_unsafely() = entry.index;
            let node = unsafe { self.nodes.get(entry.index) };
            let node_total_leaf_count = node.a.leaf_count + node.b.leaf_count;

            self.try_push_child_for_root_refinement2(
                subtree_refinement_size,
                node_total_leaf_count,
                &subtree_refinement_target_bundles,
                &node.b,
                &mut heap,
                root_refinement_subtrees,
            );
            self.try_push_child_for_root_refinement2(
                subtree_refinement_size,
                node_total_leaf_count,
                &subtree_refinement_target_bundles,
                &node.a,
                &mut heap,
                root_refinement_subtrees,
            );
        }

        // Add remaining heap entries as subtrees.
        for i in 0..heap.count {
            let entry = *heap.entries.get(i);
            unsafe {
                let metanode = self.metanodes.get(entry.index);
                debug_assert!(metanode.parent >= 0);
                let parent = self.nodes.get(metanode.parent);
                let child_in_parent = Self::node_child(parent, metanode.index_in_parent);
                let allocated = root_refinement_subtrees.allocate_unsafely();
                debug_assert!(child_in_parent.index >= 0);
                *allocated = *child_in_parent;
                allocated.index |= FLAG_FOR_ROOT_REFINEMENT_SUBTREE;
            }
        }
        pool.return_buffer(&mut heap.entries);
    }

    fn collect_subtrees_for_subtree_refinement(
        &self,
        refinement_target_root_node_index: i32,
        subtree_stack_buffer: &Buffer<i32>,
        subtree_refinement_node_indices: &mut QuickList<i32>,
        subtree_refinement_leaves: &mut QuickList<NodeChild>,
    ) {
        debug_assert!(
            subtree_refinement_leaves.count == 0 && subtree_refinement_node_indices.count == 0
        );
        let mut subtree_stack = QuickList::<i32>::new(*subtree_stack_buffer);
        *subtree_stack.allocate_unsafely() = refinement_target_root_node_index;
        while let Some(node_to_visit) = subtree_stack.try_pop() {
            let node = unsafe { self.nodes.get(node_to_visit) };
            *subtree_refinement_node_indices.allocate_unsafely() = node_to_visit;
            if node.b.index >= 0 {
                *subtree_stack.allocate_unsafely() = node.b.index;
            } else {
                *subtree_refinement_leaves.allocate_unsafely() = node.b;
            }
            if node.a.index >= 0 {
                *subtree_stack.allocate_unsafely() = node.a.index;
            } else {
                *subtree_refinement_leaves.allocate_unsafely() = node.a;
            }
        }
    }

    /// Incrementally refines a subset of the tree by running a binned builder over subtrees.
    /// Single-threaded version.
    ///
    /// * `root_refinement_size` - Size of the refinement near the root. Non-positive skips root refinement.
    /// * `subtree_refinement_start_index` - Index for distributing subtree refinements across frames.
    /// * `subtree_refinement_count` - Number of subtree refinements to execute.
    /// * `subtree_refinement_size` - Target size of subtree refinements.
    /// * `pool` - Pool used for ephemeral allocations.
    /// * `use_priority_queue` - Whether to use priority queue for root refinement collection.
    pub fn refine2(
        &mut self,
        root_refinement_size: i32,
        subtree_refinement_start_index: &mut i32,
        subtree_refinement_count: i32,
        subtree_refinement_size: i32,
        pool: &mut BufferPool,
        use_priority_queue: bool,
    ) {
        if self.leaf_count <= 2 {
            return;
        }
        let root_refinement_size = root_refinement_size.min(self.leaf_count);
        let subtree_refinement_size = subtree_refinement_size.min(self.leaf_count);

        // Pad out for vectorized containment test.
        let subtree_refinement_capacity = BundleIndexing::get_bundle_count(
            subtree_refinement_count as usize,
        ) as i32
            * Vector::<i32>::LEN as i32; // Vector<int>.Count

        let mut subtree_refinement_targets =
            QuickList::<i32>::with_capacity(subtree_refinement_capacity, pool);
        self.find_subtree_refinement_targets(
            subtree_refinement_size,
            subtree_refinement_count,
            subtree_refinement_start_index,
            &mut subtree_refinement_targets,
        );
        // Fill trailing slots with -1 to avoid false matches.
        for i in subtree_refinement_targets.count..subtree_refinement_capacity {
            if i < subtree_refinement_targets.span.len() {
                *subtree_refinement_targets.span.get_mut(i) = -1;
            }
        }

        let refinement_nodes_allocation: Buffer<Node> =
            pool.take(root_refinement_size.max(subtree_refinement_size));

        if root_refinement_size > 0 {
            let mut root_refinement_subtrees =
                QuickList::<NodeChild>::with_capacity(root_refinement_size, pool);
            let mut root_refinement_node_indices =
                QuickList::<i32>::with_capacity(root_refinement_size, pool);

            if use_priority_queue {
                self.collect_subtrees_for_root_refinement_with_priority_queue(
                    root_refinement_size,
                    subtree_refinement_size,
                    pool,
                    &subtree_refinement_targets,
                    &mut root_refinement_node_indices,
                    &mut root_refinement_subtrees,
                );
            } else {
                self.collect_subtrees_for_root_refinement(
                    root_refinement_size,
                    subtree_refinement_size,
                    pool,
                    &subtree_refinement_targets,
                    &mut root_refinement_node_indices,
                    &mut root_refinement_subtrees,
                );
            }

            debug_assert_eq!(
                root_refinement_node_indices.count,
                root_refinement_subtrees.count - 1
            );

            let root_refinement_nodes = Buffer::<Node>::new(
                refinement_nodes_allocation.as_ptr() as *mut Node,
                root_refinement_node_indices.count,
                -1,
            );
            // Run the binned builder over the collected subtrees.
            unsafe {
                Self::binned_build_static(
                    root_refinement_subtrees
                        .span
                        .slice_count(root_refinement_subtrees.count),
                    root_refinement_nodes,
                    Buffer::default(),
                    Buffer::default(),
                    Some(pool as *mut BufferPool),
                    None,
                    None,
                    0,
                    -1,
                    -1,
                    16,
                    64,
                    1.0 / 16.0,
                    64,
                    false,
                );
            }
            self.reify_root_refinement_st(&root_refinement_node_indices, &root_refinement_nodes);
            root_refinement_subtrees.dispose(pool);
            root_refinement_node_indices.dispose(pool);
        }

        let mut subtree_refinement_node_indices =
            QuickList::<i32>::with_capacity(subtree_refinement_size, pool);
        let mut subtree_refinement_leaves =
            QuickList::<NodeChild>::with_capacity(subtree_refinement_size, pool);
        let subtree_stack_buffer: Buffer<i32> = pool.take(subtree_refinement_size);

        for i in 0..subtree_refinement_targets.count {
            self.collect_subtrees_for_subtree_refinement(
                subtree_refinement_targets[i],
                &subtree_stack_buffer,
                &mut subtree_refinement_node_indices,
                &mut subtree_refinement_leaves,
            );

            let refinement_nodes = Buffer::<Node>::new(
                refinement_nodes_allocation.as_ptr() as *mut Node,
                subtree_refinement_node_indices.count,
                -1,
            );
            unsafe {
                Self::binned_build_static(
                    subtree_refinement_leaves
                        .span
                        .slice_count(subtree_refinement_leaves.count),
                    refinement_nodes,
                    Buffer::default(),
                    Buffer::default(),
                    Some(pool as *mut BufferPool),
                    None,
                    None,
                    0,
                    -1,
                    -1,
                    16,
                    64,
                    1.0 / 16.0,
                    64,
                    false,
                );
            }
            self.reify_subtree_refinement_st(&subtree_refinement_node_indices, &refinement_nodes);

            subtree_refinement_node_indices.count = 0;
            subtree_refinement_leaves.count = 0;
        }

        subtree_refinement_node_indices.dispose(pool);
        subtree_refinement_leaves.dispose(pool);
        subtree_refinement_targets.dispose(pool);
        let mut subtree_stack_buffer = subtree_stack_buffer;
        pool.return_buffer(&mut subtree_stack_buffer);
        let mut refinement_nodes_allocation = refinement_nodes_allocation;
        pool.return_buffer(&mut refinement_nodes_allocation);
    }
}
