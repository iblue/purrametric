//! IDs: typed indices into an arena.

/// The type of an ID, e.g. a face ID. Every ID type implements it; the arena is generic over the ID type, so an
/// `Arena<FaceId, Face>` hands out and accepts only face IDs, and passing an edge ID is a compile error.
///
/// Implementations store `index + 1` in a `NonZeroU32`, so that `Option<Id>` is 4 bytes and objects that carry an ID
/// need no tag in `Option<T>`. [`crate::define_id`] writes such a type.
pub trait Id: Copy {
    /// The ID with this index.
    ///
    /// # Preconditions
    /// `index` < `u32::MAX`.
    fn from_index(index: u32) -> Self;

    /// The index of the ID, from 0.
    fn index(self) -> u32;
}

/// Defines an ID type: a `NonZeroU32` holding `index + 1`, implementing [`Id`], with `Debug` as `Name(index)`.
///
/// ```
/// pm_arena::define_id! {
///     /// A face of the world.
///     pub struct FaceId;
/// }
/// use pm_arena::Id;
/// assert_eq!(FaceId::from_index(7).index(), 7);
/// assert_eq!(std::mem::size_of::<Option<FaceId>>(), 4);
/// ```
#[macro_export]
macro_rules! define_id {
    ($(#[$meta:meta])* $vis:vis struct $name:ident;) => {
        $(#[$meta])*
        #[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        $vis struct $name(::std::num::NonZeroU32);

        impl $crate::Id for $name {
            fn from_index(index: u32) -> $name {
                match index.checked_add(1).and_then(::std::num::NonZeroU32::new) {
                    Some(value) => $name(value),
                    None => panic!("an ID index is below u32::MAX, got {index}"),
                }
            }

            fn index(self) -> u32 {
                self.0.get() - 1
            }
        }

        impl ::std::fmt::Debug for $name {
            fn fmt(&self, f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
                write!(f, "{}({})", stringify!($name), $crate::Id::index(*self))
            }
        }
    };
}

#[cfg(test)]
mod tests {
    use super::Id;

    crate::define_id! {
        /// An ID for tests.
        struct TestId;
    }

    #[test]
    fn index_round_trips_and_option_is_small() {
        assert_eq!(TestId::from_index(0).index(), 0);
        assert_eq!(TestId::from_index(u32::MAX - 1).index(), u32::MAX - 1);
        assert_eq!(std::mem::size_of::<Option<TestId>>(), std::mem::size_of::<u32>());
        assert_eq!(format!("{:?}", TestId::from_index(5)), "TestId(5)");
    }

    #[test]
    #[should_panic(expected = "below u32::MAX")]
    fn the_largest_index_is_a_bug() {
        TestId::from_index(u32::MAX);
    }
}
