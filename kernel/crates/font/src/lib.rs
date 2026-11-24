//! TrueType fonts: the tables of a font file read after the OpenType specification, the outlines of its glyphs, and
//! the outline of a text set in it, for the text of a sketch.
//!
//! # Model
//!
//! A [`Font`] holds the bytes of a font file and where its tables lie; it reads a glyph when it is asked for. Its
//! outlines are closed contours of pieces, each a straight line or a quadratic Bézier piece ([`OutlinePiece`]), in
//! units of the em: the font's units divided by its units per em. [`Font::outline`] sets a text: its characters in
//! their order, left to right, each advanced by the width of its glyph, lines one line height apart
//! ([`Font::line_height`]); the result is a [`TextOutline`], an immutable value whoever places the text carries.
//!
//! Where fonts come from is not the font's concern: the layers above take them from a [`FontSource`], e.g. a
//! [`FontDirectory`] of font files or a [`FontSet`] of fonts given one by one, which the application or the test run
//! provides. A font is data from outside: every read is checked, and its size, its glyphs and the texts set in it are
//! bounded ([`MAX_FONT_BYTES`], [`MAX_GLYPH_PARTS`], [`MAX_TEXT_PIECES`]).
//!
//! # Scope
//!
//! Only outlines in the table `glyf` (TrueType) are read; fonts with CFF outlines are
//! [`FontError::Unsupported`]. Kerning, ligatures and the reordering of right-to-left scripts are not applied: a text
//! with a right-to-left character is refused ([`FontError::RightToLeft`]) instead of set in the wrong order.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod error;
mod font;
mod outline;
mod reader;
mod source;

#[cfg(any(test, feature = "test-support"))]
#[cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "code of the tests, compiled outside cfg(test) as well with the feature for the tests of other crates"
    )
)]
#[allow(missing_docs, reason = "helpers of the tests")]
pub mod test_support;

pub use error::FontError;
pub use font::{Font, GlyphId, MAX_COMPONENT_DEPTH, MAX_FONT_BYTES, MAX_GLYPH_PARTS};
pub use outline::{LINE_HEIGHT_STEPS, MAX_TEXT_PIECES, OutlinePiece, RIGHT_TO_LEFT, TextOutline, is_right_to_left};
pub use source::{FontDirectory, FontSet, FontSource, NoFonts};
