//! Copy on write of shared nodes, the core of path copying, shared by the arena and the persistent map.

use std::sync::Arc;

use pm_trace::{Counter, Trace};

/// Writable access to a node: the node itself if this version owns it alone, otherwise a copy, with the pointer in the
/// parent redirected to it.
///
/// # Cost
/// One check of the reference count; a copy of the node if it is shared.
#[inline]
pub(crate) fn write_node<X: Clone>(node: &mut Arc<X>) -> &mut X {
    Arc::make_mut(node)
}

/// As [`write_node`] for a leaf, counting a copy as [`Counter::LeafCopies`]: copied leaves are the memory a version
/// newly occupies.
#[inline]
pub(crate) fn write_leaf<X: Clone>(leaf: &mut Arc<X>) -> &mut X {
    if Arc::get_mut(leaf).is_none() {
        Trace::count(Counter::LeafCopies, 1);
    }
    Arc::make_mut(leaf)
}

#[cfg(test)]
mod tests {
    use pm_trace::{TraceLevel, monotonic_clock};

    use super::*;

    #[test]
    fn a_shared_leaf_is_copied_and_counted() {
        let (_, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            let mut a = Arc::new(vec![1]);
            let b = Arc::clone(&a);
            write_leaf(&mut a).push(2);
            write_leaf(&mut a).push(3);
            assert_eq!(*b, vec![1]);
            assert_eq!(*a, vec![1, 2, 3]);
        });
        assert_eq!(record.expect("recorded").counters.get(Counter::LeafCopies), 1);
    }

    #[test]
    fn an_owned_node_is_written_in_place() {
        let mut a = Arc::new(5);
        let before = Arc::as_ptr(&a);
        *write_node(&mut a) += 1;
        assert_eq!(Arc::as_ptr(&a), before);
        assert_eq!(*a, 6);
    }
}
