//! Tree updates on several threads.
use glam::Vec3;
use rust_bepuphysics::physics::trees::{node::NodeChild, tree::Tree};
use rust_bepuphysics::utilities::{
    memory::buffer_pool::BufferPool,
    thread_dispatcher::{IThreadDispatcher, ThreadDispatcher},
};

fn build(pool: &mut BufferPool, count: i32) -> Tree {
    let mut tree = Tree::new(pool, count);
    tree.leaf_count = count;
    tree.node_count = count - 1;
    let mut subtrees = pool.take::<NodeChild>(count);
    for i in 0..count {
        let min = Vec3::X * i as f32;
        *subtrees.get_mut(i) = NodeChild {
            min,
            max: min + Vec3::ONE,
            index: Tree::encode(i),
            leaf_count: 1,
        };
    }
    unsafe {
        tree.binned_build(
            subtrees,
            Some(&mut *pool),
            None,
            None,
            0,
            1,
            1,
            5,
            5,
            1.,
            5,
            true,
        );
    }
    tree.validate();
    pool.return_buffer(&mut subtrees);
    tree
}

fn run(f: impl Fn(&mut Tree, &mut BufferPool, &dyn IThreadDispatcher)) {
    let dispatcher = ThreadDispatcher::new(3, 16384);
    let mut pool = BufferPool::new_default();
    let mut tree = build(&mut pool, 128);
    for _ in 0..4 {
        f(&mut tree, &mut pool, &dispatcher);
        tree.validate();
    }
    tree.dispose(&mut pool);
    pool.clear();
}

#[test]
fn refit_with_cache_optimization() {
    run(|t, p, d| unsafe { t.refit2_with_cache_optimization_mt(p, d, true) });
}

#[test]
fn refit() {
    run(|t, p, d| unsafe { t.refit2_mt(p, d) });
}

#[test]
fn refine() {
    let start = std::cell::Cell::new(0);
    run(|t, p, d| unsafe {
        let mut s = start.get();
        t.refine2_mt(32, &mut s, 3, 32, p, d, false, false);
        start.set(s);
    });
}

#[test]
fn concurrent_refinements() {
    let dispatcher = ThreadDispatcher::new(7, 16384);
    let mut pool = BufferPool::new_default();
    let mut tree = build(&mut pool, 256);
    let mut start = 0;
    // Many small subtrees compete with the root. A second pass splits
    // reification of both the root and the larger subtrees across workers.
    for (count, size, priority) in [(16, 8, false), (3, 32, true)] {
        // SAFETY: This test owns the tree, pool and idle dispatcher until join.
        unsafe { tree.refine2_mt(48, &mut start, count, size, &mut pool, &dispatcher, true, priority) };
        tree.validate();
    }
    tree.dispose(&mut pool);
    pool.clear();
}

#[test]
fn overlapping_refinement_targets() {
    let dispatcher = ThreadDispatcher::new(4, 16384);
    let mut pool = BufferPool::new_default();
    // Start inside a target and request enough tasks to wrap. Also try
    // a size covering the entire tree, with the root task enabled.
    for size in [4, 16] {
        let mut tree = build(&mut pool, 16);
        let mut start = 1;
        // SAFETY: The tree and both scratch resources are exclusive until join.
        unsafe { tree.refine2_mt(8, &mut start, 8, size, &mut pool, &dispatcher, true, false) };
        tree.validate();
        tree.dispose(&mut pool);
    }
    pool.clear();
}

#[test]
fn empty_refinement_dispatch() {
    let dispatcher = ThreadDispatcher::new(2, 16384);
    let mut pool = BufferPool::new_default();
    let mut tree = build(&mut pool, 4);
    // SAFETY: The test owns the tree and dispatcher. Neither child needs refinement.
    unsafe { tree.refine2_mt(0, &mut 0, 1, 2, &mut pool, &dispatcher, true, false) };
    tree.validate();
    tree.dispose(&mut pool);
    pool.clear();
}
