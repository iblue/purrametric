//! The errors of the conversion of a cage into a surface.

use crate::ids::{CageFaceId, CageVertexId};

/// Why a cage cannot be converted into a surface. Every variant names the cage elements it concerns and carries no text:
/// the user interface makes the text from the variant.
///
/// The cage stays editable for every one of these: positions that fold or collapse the surface are no invariant of the
/// cage, and a vertex the surface cannot cover is reported, not refused when it is made.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum SubdError {
    /// A surface of a face is not regular: its normal vanishes or turns over within a cell. The faces of the cage whose
    /// cells the surface covers, ascending.
    Fold {
        /// The faces of the cage the surface lies over.
        faces: Vec<CageFaceId>,
    },
    /// A cell has no extent: the vertices of a face of the cage coincide within the linear resolution.
    Degenerate {
        /// The faces of the cage with coinciding vertices, ascending.
        faces: Vec<CageFaceId>,
    },
    /// A closed component has a volume within the tolerance of zero for its size, so it has no inside.
    ZeroVolume {
        /// The face of the component with the smallest handle.
        face: CageFaceId,
    },
    /// The cage has no face, and an operation needs a surface.
    Empty,
    /// The fan of a vertex has a number of cells that no cap covers: a smooth vertex or a dart with fewer than three
    /// faces around it, or a corner of the largest valence whose faces run around it from one sharp edge to the same
    /// edge.
    FanUnsupported {
        /// The vertex.
        vertex: CageVertexId,
    },
    /// A group of cells closes on itself with a shift (a torus whose rows continue in other rows after a turn), so
    /// that it is no tensor-product surface of periodic directions. The faces of the cage the group lies over.
    TwistedBand {
        /// The faces of the cage the group lies over, ascending.
        faces: Vec<CageFaceId>,
    },
}
