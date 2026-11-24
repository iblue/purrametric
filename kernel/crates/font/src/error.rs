//! How reading a font or setting a text fails.

/// Why a font could not be read or a text not be set. A failure, not a bug: the caller refuses the text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FontError {
    /// The source has no font of this name (also a name that is no plain file name).
    Missing(String),
    /// The font uses something this reader does not read, e.g. CFF outlines or a character map of another format.
    /// What it is, in words for a log.
    Unsupported(&'static str),
    /// The file breaks the specification: a table is missing or too short, an offset points outside its table, a
    /// composite glyph refers to itself. Which table, in words for a log.
    Malformed(&'static str),
    /// The file is larger than [`MAX_FONT_BYTES`](crate::MAX_FONT_BYTES).
    TooLarge,
    /// A glyph takes more than [`MAX_GLYPH_PARTS`](crate::MAX_GLYPH_PARTS) components and points, or a text more than
    /// [`MAX_TEXT_PIECES`](crate::MAX_TEXT_PIECES) pieces.
    TooComplex,
    /// Another font of this name was given already (see [`FontSet::add`](crate::FontSet::add)).
    Taken(String),
    /// The text has a character of a right-to-left script, which would be set in the wrong order without the rules of
    /// bidirectional text.
    RightToLeft(char),
}
