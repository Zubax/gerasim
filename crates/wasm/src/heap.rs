//! The standard allocator has a single lock, so threads that allocate a lot would be waiting for each other. Here every
//! thread keeps the blocks that it has released for itself.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

/// The sizes of the blocks are the powers of two up to this one; larger blocks are not kept.
const MAX_SIZE_LOG2: usize = 20;
/// How much memory a thread may keep for the blocks of each size.
const MAX_KEPT: usize = 1 << 21;
const ALIGNMENT: usize = 16;

/// The first word of a released block is the address of the next one. This is followed by the number of the blocks.
type List = Cell<(*mut u8, usize)>;

// The memory of a new thread is allocated before its own variables are available. It gets a block from the standard
// allocator then, because what is read instead of the lists is zero.
thread_local! {
    static RELEASED: [List; MAX_SIZE_LOG2 + 1] =
        const { [const { Cell::new((std::ptr::null_mut(), 0)) }; MAX_SIZE_LOG2 + 1] };
}

pub struct Heap;

/// The binary logarithm of the size of the block, unless it has to be left to the standard allocator.
fn class(size: usize, layout: &Layout) -> Option<usize> {
    let class = size.max(ALIGNMENT).next_power_of_two().trailing_zeros() as usize;
    (class <= MAX_SIZE_LOG2 && layout.align() <= ALIGNMENT).then_some(class)
}

fn block(class: usize) -> Layout {
    // Safety: the alignment is a power of two, and the size is small.
    unsafe { Layout::from_size_align_unchecked(1 << class, ALIGNMENT) }
}

// Safety: a block belongs to one list at most, and only its own thread has access to it.
unsafe impl GlobalAlloc for Heap {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let Some(class) = class(layout.size(), &layout) else { return unsafe { System.alloc(layout) } };
        RELEASED.with(|lists| {
            let (first, count) = lists[class].get();
            if first.is_null() {
                return unsafe { System.alloc(block(class)) };
            }
            lists[class].set((unsafe { first.cast::<*mut u8>().read() }, count - 1));
            first
        })
    }

    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        let Some(class) = class(layout.size(), &layout) else { return unsafe { System.dealloc(p, layout) } };
        RELEASED.with(|lists| {
            let (first, count) = lists[class].get();
            if (count + 1) << class > MAX_KEPT {
                return unsafe { System.dealloc(p, block(class)) };
            }
            unsafe { p.cast::<*mut u8>().write(first) };
            lists[class].set((p, count + 1));
        })
    }

    unsafe fn realloc(&self, p: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        let classes = (class(layout.size(), &layout), class(size, &layout));
        if classes.0.is_some() && classes.0 == classes.1 {
            return p;
        }
        if classes == (None, None) {
            return unsafe { System.realloc(p, layout, size) };
        }
        unsafe {
            let new = self.alloc(Layout::from_size_align_unchecked(size, layout.align()));
            if !new.is_null() {
                std::ptr::copy_nonoverlapping(p, new, layout.size().min(size));
                self.dealloc(p, layout);
            }
            new
        }
    }
}
