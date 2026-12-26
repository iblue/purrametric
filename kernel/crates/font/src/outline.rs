//! The outline of a text: the contours of its glyphs as pieces, set in lines, in units of the em.
//!
//! | Step | Rule |
//! |---|---|
//! | characters | in the order of the string, each by the character map to a glyph, `.notdef` for one the font lacks; `\n` begins a new line |
//! | advance | the pen moves by the advance width of the glyph, without kerning |
//! | lines | every line begins at the left margin (x = 0); its baseline lies one line height ([`Font::line_height`]) below the one before |
//! | contours | in the order of the glyph, of a composite glyph in the order of its components |
//! | pieces | from the start of the contour (its first point if on the curve, otherwise the point on the curve before it: the last point, or the middle between the last and the first); a point on the curve ends a piece, a control point after a control point has the middle between them on the curve; the last piece closes the contour |
//! | degenerate pieces | a piece whose ends are the same point of the font is left out |
//!
//! The pieces are numbered through all contours of all glyphs in this order; that number names a stroke of a text in
//! a sketch.

use pm_numerics::{Vec2, equal_exact};

use crate::error::FontError;
use crate::font::{Font, GlyphContour, GlyphPoint, NOTDEF};

/// The steps per em of the line height: it is a whole number of hundredths of the em, the ascender, descender and
/// line gap of the font rounded to the nearest, as the text systems the kernel's texts match measure it.
pub const LINE_HEIGHT_STEPS: i64 = 100;

/// The most pieces a text is set with: 100000, some 5000 characters of a Latin font at about 20 pieces each. Every piece
/// becomes a curve of a sketch, so a text beyond it is no outline a part is made of.
pub const MAX_TEXT_PIECES: usize = 100_000;

/// The ranges of code points of right-to-left scripts: Hebrew, Arabic, Syriac, Thaana, N'Ko, Samaritan, Mandaic and
/// the Arabic extensions (U+0590 to U+08FF), the Hebrew and Arabic presentation forms (U+FB1D to U+FDFF, U+FE70 to
/// U+FEFF), and the right-to-left blocks of the supplementary planes (U+10800 to U+10FFF, U+1E800 to U+1EFFF).
pub const RIGHT_TO_LEFT: [(u32, u32); 5] = [
    (0x0590, 0x08FF),
    (0xFB1D, 0xFDFF),
    (0xFE70, 0xFEFF),
    (0x10800, 0x10FFF),
    (0x1E800, 0x1EFFF),
];

/// True for a character of a right-to-left script ([`RIGHT_TO_LEFT`]).
///
/// # Examples
/// ```
/// assert!(pm_font::is_right_to_left('א'));
/// assert!(!pm_font::is_right_to_left('A'));
/// ```
pub fn is_right_to_left(c: char) -> bool {
    let code = u32::from(c);
    RIGHT_TO_LEFT
        .iter()
        .any(|&(first, last)| (first..=last).contains(&code))
}

/// A piece of a contour, in units of the em: a straight line, or a quadratic Bézier piece with its control point.
///
/// Invariant: the start and the end differ. Established by [`Font::outline`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OutlinePiece {
    /// From the first point to the second.
    Line([Vec2; 2]),
    /// From the first point to the third, pulled towards the second.
    Quadratic([Vec2; 3]),
}

impl OutlinePiece {
    /// Where the piece begins.
    pub fn start(&self) -> Vec2 {
        match self {
            OutlinePiece::Line(p) => p[0],
            OutlinePiece::Quadratic(p) => p[0],
        }
    }

    /// Where the piece ends.
    pub fn end(&self) -> Vec2 {
        match self {
            OutlinePiece::Line(p) => p[1],
            OutlinePiece::Quadratic(p) => p[2],
        }
    }

    /// The same piece with every point mapped by `f`.
    pub fn map(&self, mut f: impl FnMut(Vec2) -> Vec2) -> OutlinePiece {
        match self {
            OutlinePiece::Line(p) => OutlinePiece::Line(p.map(&mut f)),
            OutlinePiece::Quadratic(p) => OutlinePiece::Quadratic(p.map(&mut f)),
        }
    }
}

/// The outline of a text set in a font, in units of the em: the pen starts at (0, 0) on the baseline of the first
/// line, x runs along the baseline, y up.
///
/// Invariant: every contour is closed (each piece begins where the one before ends, the first where the last ends) and
/// has at least one piece; `missing` holds no character twice. Established by [`Font::outline`].
///
/// # Cost
/// 56 bytes per piece and a vector per contour; 4 bytes per missing character.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TextOutline {
    contours: Vec<Vec<OutlinePiece>>,
    missing: Vec<char>,
}

impl TextOutline {
    /// The contours in their order.
    pub fn contours(&self) -> &[Vec<OutlinePiece>] {
        &self.contours
    }

    /// Every piece in the order of the contours, numbered from 0 in this order.
    pub fn pieces(&self) -> impl Iterator<Item = &OutlinePiece> + '_ {
        self.contours.iter().flatten()
    }

    /// The number of pieces.
    pub fn piece_count(&self) -> usize {
        self.contours.iter().map(Vec::len).sum()
    }

    /// The characters of the text the font has no glyph for, each once, in the order in which they first appear: the
    /// outline shows `.notdef`, usually a box, in the place of each.
    pub fn missing(&self) -> &[char] {
        &self.missing
    }
}

impl Font {
    /// The height of a line in units of the em: ascender − descender + line gap of the font, rounded to whole steps
    /// of [`LINE_HEIGHT_STEPS`] per em (half a step up). So a font of 2048 units per em with ascender 2189, descender
    /// −600 and no gap has lines 2789 / 2048 = 1.3618 em apart, rounded to 1.36.
    pub fn line_height(&self) -> f64 {
        let units = i64::from(self.line_units());
        let per_em = i64::from(self.units_per_em());
        // The nearest whole step, half up: ⌊(2 · steps · units + per_em) / (2 · per_em)⌋.
        let steps = (2 * LINE_HEIGHT_STEPS * units + per_em).div_euclid(2 * per_em);
        steps as f64 / LINE_HEIGHT_STEPS as f64
    }

    /// The outline of `text` set in this font, by the table of the module.
    ///
    /// # Errors
    /// [`FontError::RightToLeft`] for the first character of a right-to-left script; the errors of reading a glyph
    /// ([`FontError::Malformed`], [`FontError::Unsupported`], [`FontError::TooComplex`]); [`FontError::TooComplex`] for
    /// more than [`MAX_TEXT_PIECES`].
    ///
    /// # Cost
    /// O(points of the glyphs of the text), and O(m) per character the font lacks, m of them different; the contours
    /// are allocated.
    pub fn outline(&self, text: &str) -> Result<TextOutline, FontError> {
        if let Some(c) = text.chars().find(|&c| is_right_to_left(c)) {
            return Err(FontError::RightToLeft(c));
        }
        let per_em = f64::from(self.units_per_em());
        let line_height = self.line_height();
        let mut contours = Vec::new();
        let mut missing = Vec::new();
        let mut left = MAX_TEXT_PIECES;
        for (line, characters) in text.split('\n').enumerate() {
            let baseline = -(line as f64) * line_height;
            let mut pen: u64 = 0;
            for c in characters.chars() {
                let glyph = self.glyph_of(c)?;
                if glyph == NOTDEF && !missing.contains(&c) {
                    missing.push(c);
                }
                for contour in self.contours(glyph)? {
                    let x = pen as f64;
                    let pieces: Vec<OutlinePiece> = pieces(&contour)
                        .into_iter()
                        .map(|p| p.map(|q| Vec2::new((q.x + x) / per_em, q.y / per_em + baseline)))
                        .collect();
                    left = left.checked_sub(pieces.len()).ok_or(FontError::TooComplex)?;
                    if !pieces.is_empty() {
                        contours.push(pieces);
                    }
                }
                pen += u64::from(self.advance(glyph)?);
            }
        }
        Ok(TextOutline { contours, missing })
    }
}

/// The pieces of a closed contour of a glyph, in units of the font, by the table of the module.
fn pieces(contour: &GlyphContour) -> Vec<OutlinePiece> {
    let (Some(&first), Some(&last)) = (contour.first(), contour.last()) else {
        return Vec::new();
    };
    let mid = |a: GlyphPoint, b: GlyphPoint| Vec2::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0);
    let at = |p: GlyphPoint| Vec2::new(p.x, p.y);
    // The start and the points after it in their order, ending with the start again.
    let (start, rest): (Vec2, &[GlyphPoint]) = if first.on {
        (at(first), &contour[1..])
    } else if last.on {
        (at(last), &contour[..contour.len() - 1])
    } else {
        (mid(last, first), &contour[..])
    };
    let mut out = Vec::with_capacity(rest.len() + 1);
    let mut current = start;
    let mut control: Option<GlyphPoint> = None;
    let push = |piece: OutlinePiece, out: &mut Vec<OutlinePiece>| {
        if !equal_exact(
            &piece.start(),
            &piece.end(),
            "two points of a font in its units: integers, their halves or their images under the same matrix",
        ) {
            out.push(piece);
        }
    };
    for &p in rest {
        match (p.on, control) {
            (true, None) => {
                push(OutlinePiece::Line([current, at(p)]), &mut out);
                current = at(p);
            }
            (true, Some(c)) => {
                push(OutlinePiece::Quadratic([current, at(c), at(p)]), &mut out);
                current = at(p);
                control = None;
            }
            (false, None) => control = Some(p),
            (false, Some(c)) => {
                let between = mid(c, p);
                push(OutlinePiece::Quadratic([current, at(c), between]), &mut out);
                current = between;
                control = Some(p);
            }
        }
    }
    match control {
        Some(c) => push(OutlinePiece::Quadratic([current, at(c), start]), &mut out),
        None => push(OutlinePiece::Line([current, start]), &mut out),
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{FontBuilder, Glyph};

    fn font() -> Font {
        Font::parse(FontBuilder::sample().build()).expect("a valid font")
    }

    fn point(x: i16, y: i16, on: bool) -> GlyphPoint {
        GlyphPoint {
            x: f64::from(x),
            y: f64::from(y),
            on,
        }
    }

    #[test]
    fn a_text_of_too_many_pieces_is_refused() {
        // Four pieces per square.
        let most = "A".repeat(MAX_TEXT_PIECES / 4);
        assert_eq!(font().outline(&most).expect("set").piece_count(), MAX_TEXT_PIECES);
        assert_eq!(font().outline(&(most + "A")).err(), Some(FontError::TooComplex));
    }

    fn closed(pieces: &[OutlinePiece]) -> bool {
        (0..pieces.len()).all(|i| pieces[i].end() == pieces[(i + 1) % pieces.len()].start())
    }

    #[test]
    fn a_contour_of_points_on_the_curve_is_lines_closing_back() {
        let p = pieces(&vec![point(0, 0, true), point(0, 7, true), point(5, 7, true)]);
        assert_eq!(p.len(), 3);
        assert!(p.iter().all(|q| matches!(q, OutlinePiece::Line(_))));
        assert_eq!(p[2], OutlinePiece::Line([Vec2::new(5.0, 7.0), Vec2::new(0.0, 0.0)]));
        assert!(closed(&p));
    }

    #[test]
    fn two_control_points_have_the_middle_between_them_on_the_curve() {
        let p = pieces(&vec![
            point(0, 0, true),
            point(4, 0, false),
            point(4, 4, false),
            point(0, 4, true),
        ]);
        assert_eq!(
            p,
            vec![
                OutlinePiece::Quadratic([Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0), Vec2::new(4.0, 2.0)]),
                OutlinePiece::Quadratic([Vec2::new(4.0, 2.0), Vec2::new(4.0, 4.0), Vec2::new(0.0, 4.0)]),
                OutlinePiece::Line([Vec2::new(0.0, 4.0), Vec2::new(0.0, 0.0)]),
            ]
        );
    }

    #[test]
    fn a_contour_starting_off_the_curve_starts_at_the_point_before() {
        // The last point is on the curve: the contour starts there.
        let p = pieces(&vec![point(4, 0, false), point(4, 4, true), point(0, 0, true)]);
        assert_eq!(p[0].start(), Vec2::new(0.0, 0.0));
        assert!(closed(&p));
        // No point on the curve: the start is the middle between the last and the first.
        let p = pieces(&vec![
            point(2, 0, false),
            point(2, 2, false),
            point(0, 2, false),
            point(0, 0, false),
        ]);
        assert_eq!(p.len(), 4);
        assert_eq!(p[0].start(), Vec2::new(1.0, 0.0));
        assert!(p.iter().all(|q| matches!(q, OutlinePiece::Quadratic(_))));
        assert!(closed(&p));
    }

    #[test]
    fn a_piece_whose_ends_coincide_is_left_out() {
        let p = pieces(&vec![
            point(0, 0, true),
            point(0, 0, true),
            point(5, 0, true),
            point(5, 5, true),
        ]);
        assert_eq!(p.len(), 3);
        assert!(closed(&p));
        assert!(pieces(&vec![point(1, 1, true)]).is_empty());
        assert!(pieces(&Vec::new()).is_empty());
    }

    #[test]
    fn the_line_height_is_rounded_to_hundredths_of_the_em() {
        // 800 + 200 + 90 = 1090 units of 1000 per em.
        assert_eq!(font().line_height(), 1.09);
        let mut b = FontBuilder::sample();
        (b.units_per_em, b.ascender, b.descender, b.line_gap) = (2048, 2189, -600, 0);
        assert_eq!(Font::parse(b.build()).expect("valid").line_height(), 1.36);
        (b.units_per_em, b.ascender, b.descender) = (1024, 1057, -252);
        assert_eq!(Font::parse(b.build()).expect("valid").line_height(), 1.28);
    }

    #[test]
    fn a_text_advances_by_the_widths_and_breaks_lines() {
        let f = font();
        let outline = f.outline("AA\nA").expect("set");
        assert_eq!(outline.contours().len(), 3);
        let starts: Vec<Vec2> = outline.contours().iter().map(|c| c[0].start()).collect();
        assert_eq!(starts[0], Vec2::new(0.0, 0.0));
        assert_eq!(
            starts[1],
            Vec2::new(0.6, 0.0),
            "the second A after the advance of the first"
        );
        assert_eq!(
            starts[2],
            Vec2::new(0.0, -1.09),
            "the next line at the left margin, a line height below"
        );
        assert_eq!(outline.piece_count(), 12);
        assert!(outline.contours().iter().all(|c| closed(c)));
    }

    #[test]
    fn a_space_advances_without_an_outline_and_a_missing_character_draws_notdef() {
        let f = font();
        let outline = f.outline(" A").expect("set");
        assert_eq!(outline.contours().len(), 1);
        assert_eq!(outline.contours()[0][0].start(), Vec2::new(0.65, 0.0));
        let missing = f.outline("z").expect("set");
        assert_eq!(missing.contours()[0][0].start(), Vec2::new(0.05, 0.0));
        assert!(f.outline("").expect("set").contours().is_empty());
        assert!(f.outline("\n\n").expect("set").contours().is_empty());
    }

    #[test]
    fn an_outline_tells_the_characters_the_font_lacks_each_once_in_their_order() {
        let f = font();
        assert_eq!(f.outline("zA 本z\n日本").expect("set").missing(), ['z', '本', '日']);
        assert!(f.outline("A A\n").expect("set").missing().is_empty());
    }

    #[test]
    fn a_composite_glyph_is_outlined_by_its_components() {
        let f = font();
        let outline = f.outline("Ä").expect("set");
        assert_eq!(outline.contours().len(), 2);
        assert_eq!(outline.contours()[1][0].start(), Vec2::new(0.0, 0.8));
    }

    #[test]
    fn right_to_left_text_is_refused() {
        let f = font();
        assert_eq!(f.outline("Aשלום"), Err(FontError::RightToLeft('ש')));
        assert!(is_right_to_left('ب'));
        assert!(!is_right_to_left('Ä'));
    }

    #[test]
    fn a_broken_glyph_fails_the_text() {
        let mut b = FontBuilder::sample();
        b.glyphs[1] = Glyph::Composite(vec![(9, [1.0, 0.0, 0.0, 1.0], (0, 0))]);
        let f = Font::parse(b.build()).expect("the directory is valid");
        assert_eq!(f.outline("A"), Err(FontError::Malformed("glyf: components")));
    }
}
