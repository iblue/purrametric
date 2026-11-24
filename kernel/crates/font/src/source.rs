//! Where fonts come from: the interface the layers above take fonts through, and its implementations, fonts given one
//! by one, a directory of font files and a source without fonts.

use std::collections::BTreeMap;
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

/// Fonts given one by one as the bytes of their files, by name: those of a session, which its client gives it.
///
/// Invariant: a font once added stays the font of its name. Established by [`FontSet::add`].
///
/// # Cost
/// The fonts, shared by an `Arc` each; a clone copies the names.
#[derive(Clone, Debug, Default)]
pub struct FontSet {
    fonts: BTreeMap<String, Arc<Font>>,
}

impl FontSet {
    /// Adds the font of a file under a name. Adding the same file under its name again changes nothing.
    ///
    /// # Parameters
    /// - `name`: the name texts refer to the font by, e.g. `OpenSans-Regular.ttf`.
    /// - `data`: the bytes of the file, which may come from anywhere (see [`Font::parse`]).
    ///
    /// # Errors
    /// [`FontError::Taken`] if another font has the name; those of [`Font::parse`].
    ///
    /// # Cost
    /// [`Font::parse`]; comparing the bytes if the name is taken.
    ///
    /// # Examples
    /// ```
    /// use pm_font::{FontError, FontSet};
    ///
    /// let mut fonts = FontSet::default();
    /// assert!(fonts.add("Broken.ttf", b"no font".to_vec()).is_err());
    /// assert!(fonts.is_empty());
    /// ```
    pub fn add(&mut self, name: &str, data: Vec<u8>) -> Result<(), FontError> {
        if let Some(font) = self.fonts.get(name) {
            return if font.data() == data {
                Ok(())
            } else {
                Err(FontError::Taken(name.to_string()))
            };
        }
        let font = Font::parse(data)?;
        self.fonts.insert(name.to_string(), Arc::new(font));
        Ok(())
    }

    /// Whether no font was added.
    pub fn is_empty(&self) -> bool {
        self.fonts.is_empty()
    }
}

impl FontSource for FontSet {
    fn font(&self, name: &str) -> Result<Arc<Font>, FontError> {
        self.fonts
            .get(name)
            .cloned()
            .ok_or_else(|| FontError::Missing(name.to_string()))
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
    fn a_set_keeps_the_font_first_given_under_a_name() {
        let sample = FontBuilder::sample();
        let other = FontBuilder {
            ascender: sample.ascender + 1,
            ..sample.clone()
        };
        let mut fonts = FontSet::default();
        assert_eq!(fonts.font("A.ttf").err(), Some(FontError::Missing("A.ttf".to_string())));
        fonts.add("A.ttf", sample.build()).expect("added");
        fonts.add("A.ttf", sample.build()).expect("the same font again");
        assert_eq!(
            fonts.add("A.ttf", other.build()),
            Err(FontError::Taken("A.ttf".to_string()))
        );
        fonts.add("B.ttf", other.build()).expect("added");
        assert_eq!(fonts.font("A.ttf").expect("there").line_units(), 1090);
        assert_eq!(fonts.font("B.ttf").expect("there").line_units(), 1091);
        assert!(!fonts.is_empty());
    }

    #[test]
    fn no_fonts_has_no_font() {
        assert_eq!(
            NoFonts.font("A.ttf").err(),
            Some(FontError::Missing("A.ttf".to_string()))
        );
    }
}
