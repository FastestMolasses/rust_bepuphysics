//! Waiting inside a dispatch for something that another worker is about to do.

use std::hint;
use std::thread;
use std::time::{Duration, Instant};

/// Spins for a short time, then sleeps in short naps between looks.
///
/// It never yields. On macOS a thread that yields while any other thread waits for a core drops to the lowest
/// priority for up to 10 ms, whatever its own priority was. The dispatch cannot end without it, so on a busy
/// machine a single yield made a whole step that much longer. A nap gives up the core as well, but the thread
/// comes back with its own priority.
///
/// Nobody has to wake it: every nap ends by itself.
pub(crate) struct SpinWait {
    turns: u32,
    /// When the spinning began, once it has lasted for a few turns.
    start: Option<Instant>,
}

impl SpinWait {
    /// Longer than most waits inside a dispatch while all workers have a core. Lengths from 20 to 200 were
    /// equally fast; on a busy machine the shortest had the fewest slow steps.
    const SPIN: Duration = Duration::from_micros(20);
    const NAP: Duration = Duration::from_micros(20);
    /// Longest pause between two looks, as a power of two of the processor's own pause.
    const LONGEST_PAUSE: u32 = 3;
    /// The clock is slower than a pause, so it is read only now and then.
    const TURNS_PER_LOOK: u32 = 32;

    #[inline(always)]
    pub fn new() -> Self {
        Self {
            turns: 0,
            start: None,
        }
    }

    /// Starts again after the wait was worth it.
    #[inline(always)]
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Call this between two looks at what this worker waits for.
    #[inline(always)]
    pub fn spin_once(&mut self) {
        for _ in 0..1u32 << self.turns.min(Self::LONGEST_PAUSE) {
            hint::spin_loop();
        }
        self.turns = self.turns.wrapping_add(1);
        if self.turns % Self::TURNS_PER_LOOK == 0 {
            self.nap_if_late();
        }
    }

    #[cold]
    fn nap_if_late(&mut self) {
        let start = *self.start.get_or_insert_with(Instant::now);
        if start.elapsed() >= Self::SPIN {
            thread::sleep(Self::NAP);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Without the naps, or with ones that end at once, there are several times as many looks.
    #[test]
    fn a_long_wait_gives_up_the_core() {
        let time = Duration::from_millis(50);
        let naps = (time.as_micros() / SpinWait::NAP.as_micros()) as u32;
        let mut wait = SpinWait::new();
        let start = Instant::now();
        let mut looks = 0;
        while start.elapsed() < time {
            wait.spin_once();
            looks += 1;
        }
        // The spinning before the first nap takes a few hundred looks at most.
        assert!(
            looks < (naps + 2) * SpinWait::TURNS_PER_LOOK + 1000,
            "{looks}"
        );
        wait.reset();
        assert_eq!(wait.turns, 0);
        assert!(wait.start.is_none());
    }
}
