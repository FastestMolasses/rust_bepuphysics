use glam::Vec3;
use rust_bepuphysics::physics::trees::{node::NodeChild, tree::Tree};
use rust_bepuphysics::utilities::{
    memory::buffer_pool::BufferPool,
    thread_dispatcher::{IThreadDispatcher, ThreadDispatcher},
};

#[test]
fn odd_bins_return_worker_memory() {
    // One more than the threshold for parallel binning. Both the persistent
    // and the temporary worker arrays must start each set of bins aligned.
    let dispatcher = ThreadDispatcher::new(2, 16384);
    check_build(1025, 5, Some(&dispatcher));
    #[cfg(debug_assertions)]
    for i in 0..dispatcher.thread_count() {
        // SAFETY: The synchronous build has joined all workers.
        unsafe { dispatcher.worker_pool(i) }.assert_empty();
    }
}

#[test]
fn odd_bins_inline_and_spilled() {
    for bins in [5, 127] {
        check_build(9, bins, None);
    }
}

fn check_build(count: i32, bins: i32, dispatcher: Option<&dyn IThreadDispatcher>) {
    let workers = dispatcher.map_or(1, |d| d.thread_count());
    let mut pool = BufferPool::new_default();
    let mut tree = Tree::new(&mut pool, count);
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
    // SAFETY: The tree has room for every leaf and internal node. Subtrees
    // contain distinct leaf indices, and the dispatcher joins before return.
    unsafe {
        tree.binned_build(
            subtrees, Some(&mut pool), dispatcher, None, 0, workers, workers,
            5, bins, 1., 5, true,
        );
    }
    tree.validate();
    for i in 0..count {
        // SAFETY: Validation checked every leaf, and the tree stays fixed.
        unsafe {
            let (min, max) = tree.get_bounds_pointers(i);
            assert_eq!(*min, Vec3::X * i as f32);
            assert_eq!(*max, *min + Vec3::ONE);
        }
    }
    pool.return_buffer(&mut subtrees);
    tree.dispose(&mut pool);
    #[cfg(debug_assertions)]
    pool.assert_empty();
    pool.clear();
}
