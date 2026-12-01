//! The levels of geometric continuity where two curves or two surfaces meet: of position, tangent, curvature and the
//! change of curvature. The analysis judges them along edges, a fill asks them of its boundary, and a sketch holds them
//! between curves.

/// A level of geometric continuity; each holds the ones below it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum Continuity {
    /// Position: they meet, without a gap.
    #[default]
    G0,
    /// Tangent: no kink.
    G1,
    /// Curvature: the curvatures agree.
    G2,
    /// The change of curvature: the rates of the curvatures agree.
    G3,
}

impl Continuity {
    /// The levels from G0 to G3.
    pub const ALL: [Continuity; 4] = [Continuity::G0, Continuity::G1, Continuity::G2, Continuity::G3];

    /// The order of the derivatives the level holds, 0 to 3, its place among the levels.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Continuity;
    ///
    /// assert_eq!(Continuity::G2.order(), 2);
    /// assert!(Continuity::ALL.iter().enumerate().all(|(k, level)| level.order() == k));
    /// ```
    pub const fn order(self) -> usize {
        match self {
            Continuity::G0 => 0,
            Continuity::G1 => 1,
            Continuity::G2 => 2,
            Continuity::G3 => 3,
        }
    }
}
