//! Texts of a sketch: what a text shows, and its strokes, the curves of its outline placed by its two points.
//!
//! | Quantity | Rule |
//! |---|---|
//! | up | the unit vector from `origin` to `top` |
//! | baseline | `up` turned by −90°: the text reads from left to right when `up` points up |
//! | em | \|top − origin\| / [`TEXT_HEIGHT_EM`] |
//! | a point (u, v) of the outline (in em) | `origin` + em · (u · baseline + v · up) |
//! | a stroke | a piece of the outline: a `Line` over its length, or a quadratic piece as a Bézier `Nurbs` over [0, 1] |
//! | the name of stroke k | `Text / Stroke k`, numbered through the pieces of the outline from [`FIRST_NUMBER`] |
//!
//! A text adds no equation to the solver: its strokes follow its two points, as a spline follows its fit points.

use std::sync::Arc;

use pm_font::{FontError, FontSource, OutlinePiece, TextOutline};
use pm_geometry::{Curve, Line, NurbsCurve};
use pm_naming::{FIRST_NUMBER, Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};

use crate::curve::{Degenerate, PlacedCurve, beyond_resolution};

/// The height of a text in units of its em: the distance from `origin` to `top` is 0.72 em. About the height of the
/// capitals of common Latin fonts (0.714 em in Open Sans, 0.688 em in Arimo), the convention by which the text
/// systems the kernel's texts match measure the height of a text, for every font alike.
pub const TEXT_HEIGHT_EM: f64 = 0.72;

/// What a text shows: the string, the name of the font it is set in, and the outline the font sets for it.
///
/// Invariant: `outline` is the outline of `text` in the font named `font` ([`pm_font::Font::outline`]). Established
/// by [`TextContent::set`].
///
/// # Cost
/// The string, the name and the outline (56 bytes per piece); shared between the sketches of a history by an `Arc`.
#[derive(Clone, Debug, PartialEq)]
pub struct TextContent {
    text: String,
    font: String,
    outline: TextOutline,
}

impl TextContent {
    /// The content of `text` in the font named `font`, taken from `fonts`, with its outline.
    ///
    /// # Errors
    /// The error of the source ([`FontError::Missing`] for a font it lacks, those of reading it) or of setting the
    /// text ([`FontError::RightToLeft`], a broken glyph).
    ///
    /// # Cost
    /// Taking the font from the source and [`pm_font::Font::outline`].
    pub fn set(text: &str, font: &str, fonts: &dyn FontSource) -> Result<TextContent, FontError> {
        let outline = fonts.font(font)?.outline(text)?;
        Ok(TextContent {
            text: text.to_string(),
            font: font.to_string(),
            outline,
        })
    }

    /// The string, with `\n` between its lines.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// The name of the font, e.g. `OpenSans-Regular.ttf`.
    pub fn font(&self) -> &str {
        &self.font
    }

    /// The outline of the string in the font, in units of the em.
    pub fn outline(&self) -> &TextOutline {
        &self.outline
    }
}

/// A text from `origin` on the baseline of its first line at the start of its first character, `top` above it by the
/// height of the text, perpendicular to the baseline (see the table of the module).
///
/// Its points are points of the sketch like any other, which constraints hold: a distance from `origin` to `top` is
/// the height, its direction the slant of the text. The text adds no equation of its own.
#[derive(Clone, Debug, PartialEq)]
pub struct TextEntity<P> {
    /// The start of the baseline of the first line.
    pub origin: P,
    /// The point above `origin` by the height.
    pub top: P,
    /// What the text shows.
    pub content: Arc<TextContent>,
}

/// The name of stroke `index` (counted from 0 through the pieces of the outline) of the text `text`.
///
/// # Examples
/// ```
/// use pm_naming::{Name, Token};
///
/// let sketch = Name::numbered(None, Token::Sketch, 1);
/// let text = Name::numbered(Some(sketch), Token::Text, 1);
/// assert_eq!(pm_sketch::stroke_name(&text, 0).to_text(), "Sketch 1 / Text 1 / Stroke 1");
/// ```
pub fn stroke_name(text: &Name, index: usize) -> Name {
    let number = u32::try_from(index).expect("a text has fewer strokes than a u32 counts") + FIRST_NUMBER;
    Name::numbered(Some(text.clone()), Token::Stroke, number)
}

/// The index (from 0) of the stroke `name` of the text `text`, if `name` names one of its strokes; it may lie beyond
/// the strokes the text has.
pub fn stroke_index(name: &Name, text: &Name) -> Option<usize> {
    match name.body() {
        pm_naming::NameBody::Numbered {
            owner: Some(owner),
            kind: Token::Stroke,
            number,
        } if owner == text && *number >= FIRST_NUMBER => usize::try_from(number - FIRST_NUMBER).ok(),
        _ => None,
    }
}

/// The strokes of a text whose points lie at `origin` and `top` (z = 0), in the order of the pieces of its outline, by
/// the table of the module.
///
/// # Errors
/// [`Degenerate`] if |top − origin| does not lie beyond the linear resolution, or a stroke is a line not longer than
/// the linear resolution or a quadratic piece that is not regular.
///
/// # Cost
/// O(pieces); a curve per stroke is allocated (a shared NURBS for a quadratic piece).
pub(crate) fn placed_strokes(origin: Vec3, top: Vec3, outline: &TextOutline) -> Result<Vec<PlacedCurve>, Degenerate> {
    placed_strokes_of(origin, top, outline.pieces())
}

/// The strokes of the pieces `pieces` of the outline of a text placed by `origin` and `top`, as [`placed_strokes`]
/// places them.
///
/// # Errors
/// As [`placed_strokes`].
pub(crate) fn placed_strokes_of<'a>(
    origin: Vec3,
    top: Vec3,
    pieces: impl IntoIterator<Item = &'a OutlinePiece>,
) -> Result<Vec<PlacedCurve>, Degenerate> {
    let rise = (top - origin).xy();
    let height = rise.length();
    if !beyond_resolution(height) {
        return Err(Degenerate);
    }
    let up = rise * (1.0 / height);
    let baseline = Vec2::new(up.y, -up.x);
    let em = height / TEXT_HEIGHT_EM;
    let at = |q: Vec2| origin + (baseline * (em * q.x) + up * (em * q.y)).with_z(0.0);
    pieces
        .into_iter()
        .map(|piece| match *piece {
            OutlinePiece::Line([a, b]) => {
                let (a, b) = (at(a), at(b));
                if a.coincides(b, LINEAR_RESOLUTION) {
                    return Err(Degenerate);
                }
                let length = a.dist(b);
                Ok(PlacedCurve {
                    curve: Curve::Line(Line::new(a, (b - a) * (1.0 / length))),
                    t0: 0.0,
                    t1: length,
                    closed: false,
                })
            }
            OutlinePiece::Quadratic(points) => {
                let curve = NurbsCurve::bezier(points.iter().map(|&q| at(q)).collect()).map_err(|_| Degenerate)?;
                Ok(PlacedCurve {
                    curve: Curve::Nurbs(Arc::new(curve)),
                    t0: 0.0,
                    t1: 1.0,
                    closed: false,
                })
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use pm_font::FontDirectory;
    use pm_geometry::CurveEval;

    use super::*;
    use pm_font::test_support::SampleFonts;

    #[test]
    fn a_content_is_set_in_its_font() {
        let content = TextContent::set("AO", "Sample.ttf", &SampleFonts).expect("set");
        assert_eq!((content.text(), content.font()), ("AO", "Sample.ttf"));
        assert_eq!(content.outline().contours().len(), 2);
        let missing = TextContent::set("A", "None.ttf", &FontDirectory::new("/nonexistent"));
        assert_eq!(missing, Err(FontError::Missing("None.ttf".to_string())));
    }

    #[test]
    fn strokes_are_named_after_their_text_from_the_first_number() {
        let sketch = Name::numbered(None, Token::Sketch, 2);
        let text = Name::numbered(Some(sketch.clone()), Token::Text, 1);
        let other = Name::numbered(Some(sketch), Token::Text, 2);
        let name = stroke_name(&text, 4);
        assert_eq!(stroke_index(&name, &text), Some(4));
        assert_eq!(stroke_index(&name, &other), None);
        assert_eq!(stroke_index(&text, &text), None);
    }

    #[test]
    fn the_strokes_follow_the_two_points() {
        let content = TextContent::set("A", "Sample.ttf", &SampleFonts).expect("set");
        // Upright: the square of 500 × 700 units of 1000 per em, with a height of 7.2 mm an em of 10 mm.
        let origin = Vec3::new(1.0, 2.0, 0.0);
        let strokes = placed_strokes(origin, Vec3::new(1.0, 9.2, 0.0), content.outline()).expect("valid");
        assert_eq!(strokes.len(), 4);
        let corner = strokes[1].curve.eval(strokes[1].t1);
        assert!(corner.dist(Vec3::new(6.0, 9.0, 0.0)) < 1e-12, "{corner:?}");
        // Turned by a quarter: up along −x, the baseline along +y.
        let turned = placed_strokes(origin, Vec3::new(-6.2, 2.0, 0.0), content.outline()).expect("valid");
        let corner = turned[1].curve.eval(turned[1].t1);
        assert!(corner.dist(Vec3::new(-6.0, 7.0, 0.0)) < 1e-12, "{corner:?}");
        assert_eq!(placed_strokes(origin, origin, content.outline()), Err(Degenerate));
    }

    #[test]
    fn a_quadratic_piece_is_a_bezier_curve_through_its_ends() {
        let content = TextContent::set("O", "Sample.ttf", &SampleFonts).expect("set");
        let strokes = placed_strokes(Vec3::ZERO, Vec3::new(0.0, 0.72, 0.0), content.outline()).expect("valid");
        assert!(strokes.iter().all(|s| matches!(s.curve, Curve::Nurbs(_))));
        // The first piece from (250, 0) pulled to (500, 0) ends at (500, 350): an em of 1 mm.
        assert!(strokes[0].curve.eval(0.0).dist(Vec3::new(0.25, 0.0, 0.0)) < 1e-12);
        assert!(strokes[0].curve.eval(1.0).dist(Vec3::new(0.5, 0.35, 0.0)) < 1e-12);
        assert!(strokes[0].curve.eval(0.5).dist(Vec3::new(0.4375, 0.0875, 0.0)) < 1e-12);
    }
}
