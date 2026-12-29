//! Tree updates on several threads. Miri rejects `old_refit_and_refine`, which races. The others pass.
use glam::Vec3;
use rust_bepuphysics::physics::trees::{
    node::NodeChild, tree::Tree,
    tree_multithreaded_refit_refine::RefitAndRefineMultithreadedContext,
};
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
fn old_refit_and_refine() {
    let mut context = RefitAndRefineMultithreadedContext::new();
    let context = std::cell::RefCell::new(&mut context);
    run(|t, p, d| unsafe {
        context.borrow_mut().refit_and_refine(t, p, d, 0, 1.);
    });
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
