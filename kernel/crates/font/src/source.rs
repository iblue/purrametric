//! Where fonts come from: the interface the layers above take fonts through, and its implementations, a directory of
//! font files and a source without fonts.

use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::error::FontError;
use crate::font::Font;

/// A source of fonts by name, e.g. `OpenSans-Regular.ttf`. Whoever sets the text of a sketch takes its font from here;
/// the application and the test run decide which source that is.
///
/// Every call with the same name returns the same font for the life of the source, so that a text set twice has the
/// same outline.
pub trait FontSource: Send + Sync + fmt::Debug {
    /// The font of this name.
    ///
    /// # Errors
    /// [`FontError::Missing`] if the source has no font of this name; the errors of reading it ([`Font::parse`]).
    fn font(&self, name: &str) -> Result<Arc<Font>, FontError>;
}

/// The source without fonts: every name is missing. For a session that was given no fonts.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoFonts;

impl FontSource for NoFonts {
    fn font(&self, name: &str) -> Result<Arc<Font>, FontError> {
        Err(FontError::Missing(name.to_string()))
    }
}

/// The font files in a directory, by their file names: the font `OpenSans-Bold.ttf` is the file of that name in the
/// directory.
///
/// Invariant: none; the directory is read at every call, so the source sees the files as they are then.
#[derive(Clone, Debug)]
pub struct FontDirectory {
    root: PathBuf,
}

impl FontDirectory {
    /// The fonts in the directory `root`.
    pub fn new(root: impl Into<PathBuf>) -> FontDirectory {
        FontDirectory { root: root.into() }
    }

    /// The directory.
    pub fn root(&self) -> &Path {
        &self.root
    }
}

impl FontSource for FontDirectory {
    /// The font in the file `name` of the directory. A name that is no plain file name (empty, with a separator of
    /// paths, `.` or `..`) is missing: a font never comes from outside the directory.
    ///
    /// # Cost
    /// Reading the file and [`Font::parse`].
    fn font(&self, name: &str) -> Result<Arc<Font>, FontError> {
        let plain = !name.is_empty() && name != "." && name != ".." && !name.contains(['/', '\\']);
        if !plain {
            return Err(FontError::Missing(name.to_string()));
        }
        let data = std::fs::read(self.root.join(name)).map_err(|_| FontError::Missing(name.to_string()))?;
        Font::parse(data).map(Arc::new)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::FontBuilder;

    #[test]
    fn a_directory_reads_its_files_by_name_and_nothing_outside() {
        let root = std::env::temp_dir().join(format!("pm-font-test-{}", std::process::id()));
        std::fs::create_dir_all(&root).expect("a temporary directory");
        std::fs::write(root.join("Sample.ttf"), FontBuilder::sample().build()).expect("written");
        let fonts = FontDirectory::new(&root);
        assert_eq!(fonts.font("Sample.ttf").expect("read").units_per_em(), 1000);
        assert_eq!(
            fonts.font("Other.ttf").err(),
            Some(FontError::Missing("Other.ttf".to_string()))
        );
        for bad in ["", ".", "..", "../Sample.ttf", "a/b.ttf"] {
            assert_eq!(fonts.font(bad).err(), Some(FontError::Missing(bad.to_string())));
        }
        std::fs::remove_dir_all(&root).expect("removed");
    }

    #[test]
    fn no_fonts_has_no_font() {
        assert_eq!(
            NoFonts.font("A.ttf").err(),
            Some(FontError::Missing("A.ttf".to_string()))
        );
    }
}
