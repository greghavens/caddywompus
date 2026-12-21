//! Evaluation and numeric recompute do not allocate.

mod common;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use common::{compile_any, mm};
use cw_expr::{NoVariables, ParameterTable};

struct Counting;

thread_local! {
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

// SAFETY: forwards to the system allocator; only counts calls on the current thread.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let _ = ALLOCATIONS.try_with(|c| c.set(c.get() + 1));
        // SAFETY: same contract as the caller's.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        // SAFETY: same contract as the caller's.
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let _ = ALLOCATIONS.try_with(|c| c.set(c.get() + 1));
        // SAFETY: same contract as the caller's.
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

/// Allocations made by `f` on this thread.
fn allocations(f: impl FnOnce()) -> usize {
    let before = ALLOCATIONS.with(Cell::get);
    f();
    ALLOCATIONS.with(Cell::get) - before
}

#[test]
fn deep_expressions_evaluate_without_allocation() {
    // 200 nested right operands need about 200 stack slots.
    let s = "1+(".repeat(200) + "1" + &")".repeat(200);
    let e = compile_any(&s);
    assert!(e.is_bytecode());
    let n = allocations(|| {
        for _ in 0..10 {
            assert_eq!(e.evaluate(&NoVariables).unwrap(), 201.0);
        }
    });
    assert_eq!(n, 0);
}

#[test]
fn numeric_recompute_does_not_allocate() {
    let mut t = ParameterTable::new(mm());
    t.add("label", "'a'", "Text", "").unwrap();
    t.add("w", "10", "mm", "").unwrap();
    t.add("h", "w * 2 + max(w; 3 mm)", "mm", "").unwrap();
    // A number computed from text compares texts without copying them.
    let k = t.add("k", "if(label == 'a'; 1; 2)", "", "").unwrap();
    t.add("d", "h * k", "mm", "").unwrap();
    assert_eq!(t.value(k).unwrap(), 1.0);
    // Warm up: the text parameter is stored once.
    t.recompute_all();
    let numeric_only = {
        let mut t = ParameterTable::new(mm());
        t.add("w", "10", "mm", "").unwrap();
        t.add("h", "w * 2 + max(w; 3 mm)", "mm", "").unwrap();
        t.add("k", "if(w > 1 mm; 1; 2)", "", "").unwrap();
        t
    };
    let mut numeric_only = numeric_only;
    let n = allocations(|| {
        for _ in 0..10 {
            assert_eq!(numeric_only.recompute_all(), 0);
        }
    });
    assert_eq!(n, 0);
    // With a text parameter only the text value itself is rebuilt.
    let n = allocations(|| {
        assert_eq!(t.recompute_all(), 0);
    });
    assert!(n <= 1, "{n} allocations");
}
