// Translated from BepuPhysics/CollisionDetection/FreshnessChecker.cs

use crate::physics::collision_detection::pair_cache::PairCache;

/// Checks for stale collision pairs by reading freshness bytes in bulk (8 at a time)
/// and enqueuing removals for any pair that was not refreshed during the current frame.
pub(crate) struct FreshnessChecker;

/// Placeholder for ConstraintRemover — defined in constraint_remover.rs
pub(crate) use super::constraint_remover::ConstraintRemover;

impl FreshnessChecker {
    /// Checks freshness in a specific region, enqueuing removals for stale pairs.
    /// Uses 8-byte-wide reads for bulk checking.
    pub unsafe fn check_freshness_in_region(
        &self,
        pair_cache: *mut PairCache,
        constraint_remover: *mut ConstraintRemover,
        worker_index: i32,
        start_index: i32,
        end_index: i32,
    ) {
        let freshness = (*pair_cache).pair_freshness;
        let count = end_index - start_index;
        let wide_count = count >> 3;
        let remainder = count - (wide_count << 3);
        debug_assert!(
            (start_index & 7) == 0 || start_index == end_index,
            "Either this job is empty or the start should be 8 byte aligned for quick reading."
        );

        // We check 8 pairs simultaneously by reading a u64.
        let freshness_ptr = freshness.as_ptr();
        let start = freshness_ptr.add(start_index as usize) as *const u64;

        for i in 0..wide_count {
            let freshness_batch = *start.add(i as usize);
            // Perform a binary search for all stale bytes.
            if freshness_batch < 0xFFFF_FFFF_FFFF_FFFF {
                let start_of_wide = start_index + (i << 3);
                if (freshness_batch & 0x0000_0000_FFFF_FFFF) < 0x0000_0000_FFFF_FFFF {
                    if (freshness_batch & 0x0000_0000_0000_FFFF) < 0x0000_0000_0000_FFFF {
                        if (freshness_batch & 0x0000_0000_0000_00FF) == 0 {
                            self.enqueue_stale_removal(
                                pair_cache,
                                constraint_remover,
                                worker_index,
                                start_of_wide,
                            );
                        }
                        if (freshness_batch & 0x0000_0000_0000_FF00) == 0 {
                            self.enqueue_stale_removal(
                                pair_cache,
                                constraint_remover,
                                worker_index,
                                start_of_wide + 1,
                            );
                        }
                    }
                    if (freshness_batch & 0x0000_0000_FFFF_0000) < 0x0000_0000_FFFF_0000 {
                        if (freshness_batch & 0x0000_0000_00FF_0000) == 0 {
                            self.enqueue_stale_removal(
                                pair_cache,
                                constraint_remover,
                                worker_index,
                                start_of_wide + 2,
                            );
                        }
                        if (freshness_batch & 0x0000_0000_FF00_0000) == 0 {
                            self.enqueue_stale_removal(
                                pair_cache,
                                constraint_remover,
                                worker_index,
                                start_of_wide + 3,
                            );
                        }
                    }
                }
                if (freshness_batch & 0xFFFF_FFFF_0000_0000) < 0xFFFF_FFFF_0000_0000 {
                    if (freshness_batch & 0x0000_FFFF_0000_0000) < 0x0000_FFFF_0000_0000 {
                        if (freshness_batch & 0x0000_00FF_0000_0000) == 0 {
                            self.enqueue_stale_removal(
                                pair_cache,
                                constraint_remover,
                                worker_index,
                                start_of_wide + 4,
                            );
                        }
                        if (freshness_batch & 0x0000_FF00_0000_0000) == 0 {
                            self.enqueue_stale_removal(
                                pair_cache,
                                constraint_remover,
                                worker_index,
                                start_of_wide + 5,
                            );
                        }
                    }
                    if (freshness_batch & 0xFFFF_0000_0000_0000) < 0xFFFF_0000_0000_0000 {
                        if (freshness_batch & 0x00FF_0000_0000_0000) == 0 {
                            self.enqueue_stale_removal(
                                pair_cache,
                                constraint_remover,
                                worker_index,
                                start_of_wide + 6,
                            );
                        }
                        if (freshness_batch & 0xFF00_0000_0000_0000) == 0 {
                            self.enqueue_stale_removal(
                                pair_cache,
                                constraint_remover,
                                worker_index,
                                start_of_wide + 7,
                            );
                        }
                    }
                }
            }
        }
        // Check the remainder of the bytes one by one.
        for i in (end_index - remainder)..end_index {
            if *freshness.get(i) == 0 {
                self.enqueue_stale_removal(pair_cache, constraint_remover, worker_index, i);
            }
        }
    }

    #[inline(always)]
    unsafe fn enqueue_stale_removal(
        &self,
        pair_cache: *mut PairCache,
        constraint_remover: *mut ConstraintRemover,
        worker_index: i32,
        pair_index: i32,
    ) {
        let pair_cache = &*pair_cache;

        // Note: we grab the *old* handle, because the current frame's constraint caches do not contain this pair.
        let constraint_handle = pair_cache.get_old_constraint_handle(pair_index);
        ConstraintRemover::enqueue_removal_job(constraint_remover, worker_index, constraint_handle);

        // The pool that the list came from. With one thread that is the main pool, even if there is a
        // dispatcher.
        let pool = if let Some(dispatcher) = pair_cache.cached_dispatcher {
            let dispatcher = &*dispatcher;
            dispatcher.worker_pool_ptr(worker_index)
        } else {
            pair_cache.pool
        };

        // This worker alone appends to its list. The buffer stays fixed throughout preflush.
        let pending_changes = &mut *pair_cache.worker_pending_changes.get_ptr(worker_index).cast_mut();
        let key = unsafe { *pair_cache.mapping.keys.get(pair_index) };
        let pool_ref = unsafe { &mut *pool };
        pending_changes.pending_removes.add(key, pool_ref);
    }
}
