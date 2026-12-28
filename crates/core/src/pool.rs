//! Loops that are executed by several threads.
//!
//! The simulation consists of many short loops, tens of microseconds each, so the threads do not go to sleep right after
//! finishing one of them. There is a single pool because there is nothing to gain from several ones. The threads
//! have to be provided by the environment: natively, by `spawn`; in a browser, by web workers that call `help`.

use std::cell::UnsafeCell;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering::SeqCst};
use std::sync::{Condvar, Mutex};

/// How many times a thread checks for a new loop before it goes to sleep. It is a fraction of a millisecond.
const PATIENCE: u32 = 20_000;

type Loop = *const (dyn Fn(usize) + Sync);

struct Pool {
    /// The body of the current loop, and the number of its iterations.
    work: UnsafeCell<Option<(Loop, usize)>>,
    /// Incremented when a loop begins and when it ends, so it is odd in between.
    phase: AtomicU32,
    /// The next iteration.
    next: AtomicUsize,
    /// Number of the threads that may be executing the current loop, besides the one that has started it.
    active: AtomicUsize,
    /// Number of the threads in the pool, and of those that are asleep.
    helpers: AtomicUsize,
    asleep: AtomicUsize,
    lock: Mutex<()>,
    bell: Condvar,
}

// The loop is only changed while nobody is looking at it, see `for_each` and `help`.
unsafe impl Sync for Pool {}

static POOL: Pool = Pool {
    work: UnsafeCell::new(None),
    phase: AtomicU32::new(0),
    next: AtomicUsize::new(0),
    active: AtomicUsize::new(0),
    helpers: AtomicUsize::new(0),
    asleep: AtomicUsize::new(0),
    lock: Mutex::new(()),
    bell: Condvar::new(),
};

impl Pool {
    fn work(&self, body: &(dyn Fn(usize) + Sync), count: usize) {
        loop {
            let i = self.next.fetch_add(1, SeqCst);
            if i >= count {
                break;
            }
            body(i);
        }
    }
}

/// Executes the loop; the order of the iterations is arbitrary. Nested loops and loops that are started while another
/// thread is executing one are executed by the thread that has started them.
pub fn for_each(count: usize, body: impl Fn(usize) + Sync) {
    static BUSY: Mutex<()> = Mutex::new(());
    let guard = BUSY.try_lock();
    if count < 2 || guard.is_err() || POOL.helpers.load(SeqCst) == 0 {
        (0..count).for_each(body);
        return;
    }
    let body: &(dyn Fn(usize) + Sync) = &body;
    // Safety: the phase is even, so nobody is going to access it until it is odd. The reference remains valid while
    // the others may be using it, because this function waits for them.
    unsafe { *POOL.work.get() = Some((std::mem::transmute::<&(dyn Fn(usize) + Sync), Loop>(body), count)) };
    POOL.next.store(0, SeqCst);
    POOL.phase.fetch_add(1, SeqCst);
    if POOL.asleep.load(SeqCst) > 0 {
        drop(POOL.lock.lock());
        POOL.bell.notify_all();
    }
    POOL.work(body, count);
    POOL.phase.fetch_add(1, SeqCst);
    while POOL.active.load(SeqCst) > 0 {
        std::hint::spin_loop();
    }
}

/// Same for the items of a list, each of which may be modified. The items are supposed to be sorted such that the ones
/// that take a lot of time come first; the rest are processed in groups of the given size.
pub fn for_each_mut<T: Send>(items: &mut [T], large: usize, group: usize, body: impl Fn(&mut T) + Sync) {
    struct Items<T>(*mut T);
    unsafe impl<T: Send> Sync for Items<T> {}
    let (count, large) = (items.len(), large.min(items.len()));
    let items = Items(items.as_mut_ptr());
    let items = &items;
    for_each(large + (count - large).div_ceil(group), |i| {
        let range = if i < large { i..i + 1 } else { large + (i - large) * group..count };
        for k in range.take(if i < large { 1 } else { group }) {
            // Safety: every item belongs to a single iteration.
            body(unsafe { &mut *items.0.add(k) });
        }
    });
}

/// Makes the calling thread a part of the pool. This never returns.
pub fn help() -> ! {
    POOL.helpers.fetch_add(1, SeqCst);
    let mut last = POOL.phase.load(SeqCst);
    loop {
        let mut phase = POOL.phase.load(SeqCst);
        let mut attempts = 0;
        while phase == last || phase.is_multiple_of(2) {
            attempts += 1;
            if attempts > PATIENCE {
                POOL.asleep.fetch_add(1, SeqCst);
                let guard = POOL.lock.lock().unwrap();
                let waiting = |_: &mut ()| {
                    phase = POOL.phase.load(SeqCst);
                    phase == last || phase.is_multiple_of(2)
                };
                drop(POOL.bell.wait_while(guard, waiting).unwrap());
                POOL.asleep.fetch_sub(1, SeqCst);
                break;
            }
            std::hint::spin_loop();
            phase = POOL.phase.load(SeqCst);
        }
        POOL.active.fetch_add(1, SeqCst);
        // The loop cannot end before this thread leaves it, unless it has ended already.
        if POOL.phase.load(SeqCst) == phase {
            // Safety: the phase is odd, so this has been set and is not going to change, see `for_each`.
            if let Some((body, count)) = unsafe { *POOL.work.get() } {
                POOL.work(unsafe { &*body }, count);
            }
        }
        POOL.active.fetch_sub(1, SeqCst);
        last = phase;
    }
}

/// Adds the given number of threads to the pool.
#[cfg(not(target_arch = "wasm32"))]
pub fn spawn(count: usize) {
    for _ in 0..count {
        std::thread::spawn(|| help());
    }
    while POOL.helpers.load(SeqCst) < count {
        std::thread::yield_now();
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;

    #[test]
    fn every_item_is_processed_once() {
        spawn(3);
        for round in 0..20_000_usize {
            let count = round % 50;
            let mut items = vec![0_u32; count];
            for_each_mut(&mut items, 3, 4, |x| *x += 1);
            assert!(items.iter().all(|x| *x == 1), "{round}");
            // Let them fall asleep from time to time.
            if round % 5000 == 0 {
                std::thread::sleep(std::time::Duration::from_millis(20));
            }
        }
    }
}
