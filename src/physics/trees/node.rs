use glam::Vec3;

/// A child node in a tree structure, containing bounding box and metadata.
// The binned builder reads children as `BoundingBox4`, which needs 16 bytes. The size stays 32.
#[repr(C, align(16))]
#[derive(Clone, Copy, Debug, Default)]
pub struct NodeChild {
    /// Minimum bounds of the bounding box
    pub min: Vec3,
    /// Index for internal tracking
    pub index: i32,
    /// Maximum bounds of the bounding box
    pub max: Vec3,
    /// Number of leaves under this node
    pub leaf_count: i32,
}

/// 2-wide tree node.
///
/// Note that the format of this node implies that we don't explicitly test against the root bounding box during normal execution.
/// For almost all broad phase use cases, queries will be inside the root bounding box anyway. For non-broad phase uses, the outer bounding box will likely be stored
/// elsewhere- for example, in the broad phase.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub a: NodeChild,
    pub b: NodeChild,
}

/// Metadata associated with a 2-child tree node.
///
/// Node metadata isn't required or used during collision testing, so it is stored separately.
/// This helps avoid splitting Nodes across cache lines and decreases memory bandwidth requirements during testing.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Metanode {
    pub parent: i32,
    pub index_in_parent: i32,
    /// Either refine_flag or local_cost_change depending on context
    pub cost_or_flag: CostOrFlag,
}

/// Union of refine flag and local cost change.
/// The local cost change is unioned with the refine flags. They're never used simultaneously.
/// This will be overwritten right after use, so don't expect anything meaningful here outside of refinement scheduling's scope.
#[repr(C)]
#[derive(Copy, Clone)]
pub union CostOrFlag {
    pub refine_flag: i32,
    pub local_cost_change: f32,
}

impl std::fmt::Debug for CostOrFlag {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "CostOrFlag {{ ... }}")
    }
}

// NodeChild's exact field offsets are load-bearing: it is punned as a BoundingBox4 by the
// binned builder, the SAH metric, and the bounds intersection tests.
const _: () = {
    assert!(std::mem::size_of::<NodeChild>() == 32);
    assert!(std::mem::offset_of!(NodeChild, min) == 0);
    assert!(std::mem::offset_of!(NodeChild, index) == 12);
    assert!(std::mem::offset_of!(NodeChild, max) == 16);
    assert!(std::mem::offset_of!(NodeChild, leaf_count) == 28);
    assert!(std::mem::size_of::<Node>() == 64);
    assert!(std::mem::size_of::<Metanode>() == 12);
};
