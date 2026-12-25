//! A TrueType font: the directory of its tables, the metrics, the character map and the glyphs, read after the
//! OpenType specification.
//!
//! | Table | What is read |
//! |---|---|
//! | `head` | units per em, the format of `loca` |
//! | `maxp` | the number of glyphs |
//! | `hhea` | ascender, descender, line gap, the number of horizontal metrics |
//! | `hmtx` | the advance width of every glyph |
//! | `cmap` | the character map: format 12 (Unicode, the full range) before format 4 (the basic plane) |
//! | `loca`, `glyf` | the outline of a glyph: simple glyphs (contours of points on and off the curve) and composite glyphs (components with a matrix and an offset) |
//!
//! The file is checked when it is read as far as the directory and the metrics; a glyph is read when it is asked for,
//! and a glyph that breaks the specification is an error of that glyph.

use crate::error::FontError;
use crate::reader::{Cursor, Table, U16_SIZE, U32_SIZE, index};

/// The index of a glyph in a font, as `cmap`, `loca` and `hmtx` count them; glyph 0 is `.notdef`, which a font draws
/// for a character it has no glyph for.
pub type GlyphId = u16;

/// The glyph `.notdef`, which every font has: it stands in the place of a character the font has no glyph for.
pub(crate) const NOTDEF: GlyphId = 0;

/// The deepest nesting of composite glyphs that is read: a composite whose components are composites, and so on.
/// The specification bounds it by `maxComponentDepth` of `maxp`, which real fonts keep at 1 to 3; 16 reads every font
/// and stops a glyph that refers to itself.
pub const MAX_COMPONENT_DEPTH: usize = 16;

/// The largest font file that is read, in bytes: 32 MiB, about twice the files of the largest common fonts with
/// TrueType outlines, those of the East Asian scripts. A font comes from outside, so its size is bounded before it is
/// kept.
pub const MAX_FONT_BYTES: usize = 32 << 20;

/// The most components and points a glyph is read with, all its components resolved: 65535, what the specification can
/// count in the 16 bits of `maxCompositePoints` of `maxp`. The depth alone bounds no glyph: composites that name a
/// composite several times over grow with the power of the depth, from a file of a few hundred bytes.
pub const MAX_GLYPH_PARTS: usize = u16::MAX as usize;

/// The version of a font file with TrueType outlines, 1.0 in 16.16 fixed point.
const TRUETYPE_VERSION: u32 = 0x0001_0000;

/// The version tag `true` some older TrueType files carry instead of 1.0.
const TRUE_TAG: u32 = u32::from_be_bytes(*b"true");

/// The version tag of a font file with CFF outlines.
const CFF_TAG: u32 = u32::from_be_bytes(*b"OTTO");

/// Bytes of the offset table before the table records: version, number of tables, and three fields for a binary
/// search.
const OFFSET_TABLE_SIZE: usize = 12;

/// Offset of the number of tables in the offset table, after the version.
const OFFSET_TABLE_TABLES: usize = 4;

/// Bytes of a table record: tag, checksum, offset, length.
const TABLE_RECORD_SIZE: usize = 16;

/// Bytes of the tag of a table.
const TAG_SIZE: usize = 4;

/// Offsets of the offset and the length of a table in its record, after the tag and the checksum.
const RECORD_OFFSET: usize = 8;
const RECORD_LENGTH: usize = 12;

/// The values of `indexToLocFormat`: offsets of 16 bits (halved), of 32 bits.
const LOCA_SHORT_FORMAT: i16 = 0;
const LOCA_LONG_FORMAT: i16 = 1;

/// The factor a short offset of `loca` is stored divided by.
const LOCA_SHORT_SCALE: usize = 2;

/// Offset of `unitsPerEm` in `head`.
const HEAD_UNITS_PER_EM: usize = 18;

/// Offset of `indexToLocFormat` in `head`: 0 for offsets of 16 bits (halved), 1 for offsets of 32 bits.
const HEAD_LOCA_FORMAT: usize = 50;

/// Offset of `numGlyphs` in `maxp`.
const MAXP_GLYPHS: usize = 4;

/// Offsets of `ascender`, `descender`, `lineGap` and `numberOfHMetrics` in `hhea`.
const HHEA_ASCENDER: usize = 4;
const HHEA_DESCENDER: usize = 6;
const HHEA_LINE_GAP: usize = 8;
const HHEA_METRICS: usize = 34;

/// Bytes of a long horizontal metric in `hmtx`: advance width and left side bearing.
const LONG_METRIC_SIZE: usize = 4;

/// Offset of the number of encoding records of `cmap`, after its version.
const CMAP_TABLES: usize = 2;

/// Offset of the first encoding record of `cmap`, after its version and number of tables.
const CMAP_RECORDS: usize = 4;

/// Bytes of an encoding record of `cmap`: platform, encoding, offset.
const CMAP_RECORD_SIZE: usize = 8;

/// The platform Unicode of `cmap`, any encoding.
const PLATFORM_UNICODE: u16 = 0;

/// The platform Windows of `cmap`.
const PLATFORM_WINDOWS: u16 = 3;

/// The Windows encodings of Unicode in `cmap`: the basic plane, and the full repertoire.
const WINDOWS_UNICODE_BMP: u16 = 1;
const WINDOWS_UNICODE_FULL: u16 = 10;

/// The formats of character maps that are read: segments of the basic plane, and groups over the full range.
const CMAP_SEGMENTS: u16 = 4;
const CMAP_GROUPS: u16 = 12;

/// Offsets in a subtable of format 4: `segCountX2`, then the arrays from `endCode` on.
const SEGMENTS_COUNT_X2: usize = 6;
const SEGMENTS_END_CODES: usize = 14;

/// Bytes of the reserved pad between `endCode` and `startCode` in a subtable of format 4.
const SEGMENTS_PAD: usize = 2;

/// The arrays of 16-bit numbers per segment in a subtable of format 4: `endCode`, `startCode`, `idDelta`,
/// `idRangeOffset`.
const SEGMENTS_ARRAYS: usize = 4;

/// Offsets in a subtable of format 12: the number of groups, then the groups of three 32-bit numbers each.
const GROUPS_COUNT: usize = 12;
const GROUPS_FIRST: usize = 16;
const GROUP_SIZE: usize = 12;

/// Bytes of the header of a glyph in `glyf`: number of contours and the box.
const GLYPH_HEADER_SIZE: usize = 10;

/// The flags of a point of a simple glyph.
const ON_CURVE: u8 = 0x01;
const X_SHORT: u8 = 0x02;
const Y_SHORT: u8 = 0x04;
const REPEAT: u8 = 0x08;
const X_SAME_OR_POSITIVE: u8 = 0x10;
const Y_SAME_OR_POSITIVE: u8 = 0x20;

/// The flags of a component of a composite glyph.
const ARGS_ARE_WORDS: u16 = 0x0001;
const ARGS_ARE_XY: u16 = 0x0002;
const HAS_SCALE: u16 = 0x0008;
const MORE_COMPONENTS: u16 = 0x0020;
const HAS_XY_SCALE: u16 = 0x0040;
const HAS_TWO_BY_TWO: u16 = 0x0080;
const SCALED_OFFSET: u16 = 0x0800;

/// A point of the outline of a glyph, in units of the font: on the curve, or a control point of a quadratic piece.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct GlyphPoint {
    /// The coordinates, x to the right, y up from the baseline.
    pub(crate) x: f64,
    /// See `x`.
    pub(crate) y: f64,
    /// True on the curve, false for a control point.
    pub(crate) on: bool,
}

/// A contour of a glyph: its points in their order, closed from the last back to the first.
pub(crate) type GlyphContour = Vec<GlyphPoint>;

/// The character map a font is read with.
#[derive(Clone, Copy, Debug)]
enum CharMap {
    /// Format 4 at this offset of the file, with this number of segments.
    Segments { offset: usize, count: usize },
    /// Format 12 at this offset of the file, with this number of groups.
    Groups { offset: usize, count: usize },
}

/// A TrueType font read from its file.
///
/// Invariant: the tables `head`, `maxp`, `hhea`, `hmtx`, `cmap`, `loca` and `glyf` exist within the file; units per
/// em lie in 16..=16384 as the specification requires; there is a glyph 0; `hmtx` holds `metrics` long metrics with
/// `metrics` ≥ 1; `loca` holds an offset per glyph and one more; the file has at most [`MAX_FONT_BYTES`]. Established by
/// [`Font::parse`]; the glyphs themselves are checked when they are read.
///
/// # Cost
/// The bytes of the file (a few hundred kB for a Latin font) plus a few words.
#[derive(Debug)]
pub struct Font {
    data: Vec<u8>,
    units_per_em: u16,
    glyph_count: u16,
    ascender: i16,
    descender: i16,
    line_gap: i16,
    metrics: u16,
    long_loca: bool,
    hmtx: (usize, usize),
    loca: (usize, usize),
    glyf: (usize, usize),
    char_map: CharMap,
}

/// The smallest and largest units per em the specification allows.
const UNITS_PER_EM_RANGE: std::ops::RangeInclusive<u16> = 16..=16384;

impl Font {
    /// Reads a font from the bytes of its file. The bytes may come from anywhere: whatever they hold, the font is read or
    /// refused, with memory and time bounded by [`MAX_FONT_BYTES`] and [`MAX_GLYPH_PARTS`].
    ///
    /// # Errors
    /// [`FontError::TooLarge`] for more than [`MAX_FONT_BYTES`];
    /// [`FontError::Unsupported`] for a file with CFF outlines or another version, or without a Unicode character map
    /// of format 4 or 12; [`FontError::Malformed`] for a missing or truncated table, units per em outside the range of
    /// the specification, or no glyph or horizontal metric.
    ///
    /// # Cost
    /// O(tables + encoding records); the bytes are moved, not copied.
    pub fn parse(data: Vec<u8>) -> Result<Font, FontError> {
        if data.len() > MAX_FONT_BYTES {
            return Err(FontError::TooLarge);
        }
        let file = Table::new(&data, "offset table");
        let version = file.u32(0)?;
        if version == CFF_TAG {
            return Err(FontError::Unsupported("CFF outlines"));
        }
        if version != TRUETYPE_VERSION && version != TRUE_TAG {
            return Err(FontError::Unsupported("a font file of another version"));
        }
        let tables = usize::from(file.u16(OFFSET_TABLE_TABLES)?);
        let find = |tag: &[u8; TAG_SIZE], what: &'static str| -> Result<(usize, usize), FontError> {
            for i in 0..tables {
                let record = OFFSET_TABLE_SIZE + i * TABLE_RECORD_SIZE;
                if file.slice(record, TAG_SIZE)? == tag {
                    let offset = index(file.u32(record + RECORD_OFFSET)?);
                    let length = index(file.u32(record + RECORD_LENGTH)?);
                    file.slice(offset, length).map_err(|_| FontError::Malformed(what))?;
                    return Ok((offset, length));
                }
            }
            Err(FontError::Malformed(what))
        };
        let head = find(b"head", "head")?;
        let maxp = find(b"maxp", "maxp")?;
        let hhea = find(b"hhea", "hhea")?;
        let hmtx = find(b"hmtx", "hmtx")?;
        let cmap = find(b"cmap", "cmap")?;
        let loca = find(b"loca", "loca")?;
        let glyf = find(b"glyf", "glyf")?;
        let table = |(offset, length): (usize, usize), what| Table::new(&data[offset..offset + length], what);
        let head_table = table(head, "head");
        let units_per_em = head_table.u16(HEAD_UNITS_PER_EM)?;
        if !UNITS_PER_EM_RANGE.contains(&units_per_em) {
            return Err(FontError::Malformed("head: units per em"));
        }
        let long_loca = match head_table.i16(HEAD_LOCA_FORMAT)? {
            LOCA_SHORT_FORMAT => false,
            LOCA_LONG_FORMAT => true,
            _ => return Err(FontError::Malformed("head: format of loca")),
        };
        let glyph_count = table(maxp, "maxp").u16(MAXP_GLYPHS)?;
        if glyph_count == 0 {
            return Err(FontError::Malformed("maxp: no glyph"));
        }
        let hhea_table = table(hhea, "hhea");
        let metrics = hhea_table.u16(HHEA_METRICS)?;
        if metrics == 0 || usize::from(metrics) * LONG_METRIC_SIZE > hmtx.1 {
            return Err(FontError::Malformed("hmtx"));
        }
        let loca_size = (usize::from(glyph_count) + 1) * if long_loca { U32_SIZE } else { U16_SIZE };
        if loca_size > loca.1 {
            return Err(FontError::Malformed("loca"));
        }
        let char_map = char_map(&data, cmap)?;
        Ok(Font {
            units_per_em,
            glyph_count,
            ascender: hhea_table.i16(HHEA_ASCENDER)?,
            descender: hhea_table.i16(HHEA_DESCENDER)?,
            line_gap: hhea_table.i16(HHEA_LINE_GAP)?,
            metrics,
            long_loca,
            hmtx,
            loca,
            glyf,
            char_map,
            data,
        })
    }

    /// The bytes of the file.
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// The units of the font per em, in which its coordinates are given.
    pub fn units_per_em(&self) -> u16 {
        self.units_per_em
    }

    /// The number of glyphs.
    pub fn glyph_count(&self) -> u16 {
        self.glyph_count
    }

    /// The height of a line in units of the font: ascender − descender + line gap of `hhea`.
    pub fn line_units(&self) -> i32 {
        i32::from(self.ascender) - i32::from(self.descender) + i32::from(self.line_gap)
    }

    /// The glyph of a character by the character map; glyph 0 (`.notdef`) for a character the font has none for.
    ///
    /// # Errors
    /// [`FontError::Malformed`] if the character map is truncated.
    ///
    /// # Cost
    /// O(segments) for format 4, O(log groups) for format 12.
    pub fn glyph_of(&self, c: char) -> Result<GlyphId, FontError> {
        let code = u32::from(c);
        let file = Table::new(&self.data, "cmap");
        let glyph = match self.char_map {
            CharMap::Segments { offset, count } => {
                let Ok(code) = u16::try_from(code) else {
                    return Ok(0);
                };
                let ends = offset + SEGMENTS_END_CODES;
                let starts = ends + U16_SIZE * count + SEGMENTS_PAD;
                let deltas = starts + U16_SIZE * count;
                let ranges = deltas + U16_SIZE * count;
                // The segments ascend by their end; the last one ends at 0xFFFF.
                let mut segment = None;
                for i in 0..count {
                    if file.u16(ends + U16_SIZE * i)? >= code {
                        segment = Some(i);
                        break;
                    }
                }
                let Some(i) = segment else {
                    return Ok(0);
                };
                let start = file.u16(starts + U16_SIZE * i)?;
                if start > code {
                    return Ok(0);
                }
                let delta = file.u16(deltas + U16_SIZE * i)?;
                let range = file.u16(ranges + U16_SIZE * i)?;
                if range == 0 {
                    code.wrapping_add(delta)
                } else {
                    // The offset counts in bytes from the entry of the segment in idRangeOffset.
                    let at = ranges + U16_SIZE * i + usize::from(range) + U16_SIZE * usize::from(code - start);
                    match file.u16(at)? {
                        0 => 0,
                        g => g.wrapping_add(delta),
                    }
                }
            }
            CharMap::Groups { offset, count } => {
                let (mut lo, mut hi) = (0, count);
                let mut found = 0;
                while lo < hi {
                    let mid = (lo + hi) / 2;
                    let group = offset + GROUPS_FIRST + mid * GROUP_SIZE;
                    let (first, last) = (file.u32(group)?, file.u32(group + U32_SIZE)?);
                    if code < first {
                        hi = mid;
                    } else if code > last {
                        lo = mid + 1;
                    } else {
                        let glyph = file.u32(group + 2 * U32_SIZE)?.checked_add(code - first);
                        found = glyph.and_then(|g| u16::try_from(g).ok()).unwrap_or(0);
                        break;
                    }
                }
                found
            }
        };
        Ok(if glyph < self.glyph_count { glyph } else { 0 })
    }

    /// The advance width of a glyph in units of the font: how far the pen moves after it.
    ///
    /// # Preconditions
    /// `glyph` is below [`Font::glyph_count`].
    ///
    /// # Errors
    /// None in practice: `hmtx` was checked when the font was read; a truncated table is `Malformed`.
    pub fn advance(&self, glyph: GlyphId) -> Result<u16, FontError> {
        assert!(glyph < self.glyph_count, "the glyph {glyph} is a glyph of the font");
        let metric = glyph.min(self.metrics - 1);
        let hmtx = Table::new(&self.data[self.hmtx.0..self.hmtx.0 + self.hmtx.1], "hmtx");
        hmtx.u16(usize::from(metric) * LONG_METRIC_SIZE)
    }

    /// The contours of a glyph in units of the font, composite glyphs resolved into the contours of their components.
    ///
    /// # Preconditions
    /// `glyph` is below [`Font::glyph_count`].
    ///
    /// # Errors
    /// [`FontError::Malformed`] for a glyph that breaks the specification or nests deeper than
    /// [`MAX_COMPONENT_DEPTH`]; [`FontError::TooComplex`] for one of more than [`MAX_GLYPH_PARTS`];
    /// [`FontError::Unsupported`] for a component placed by matching points instead of an offset.
    ///
    /// # Cost
    /// O(components and points of the glyph), at most [`MAX_GLYPH_PARTS`]; one allocation per contour.
    pub(crate) fn contours(&self, glyph: GlyphId) -> Result<Vec<GlyphContour>, FontError> {
        assert!(glyph < self.glyph_count, "the glyph {glyph} is a glyph of the font");
        let mut contours = Vec::new();
        let mut parts = MAX_GLYPH_PARTS;
        self.add_contours(glyph, &[1.0, 0.0, 0.0, 1.0], (0.0, 0.0), 0, &mut parts, &mut contours)?;
        Ok(contours)
    }

    /// Adds the contours of `glyph`, mapped by the matrix `m` (x' = m₀x + m₂y, y' = m₁x + m₃y) and moved by `offset`,
    /// to `out`; `parts` is what is left of the components and points the whole glyph may take.
    fn add_contours(
        &self,
        glyph: GlyphId,
        m: &[f64; 4],
        offset: (f64, f64),
        depth: usize,
        parts: &mut usize,
        out: &mut Vec<GlyphContour>,
    ) -> Result<(), FontError> {
        take_parts(parts, 1)?;
        if depth > MAX_COMPONENT_DEPTH || glyph >= self.glyph_count {
            return Err(FontError::Malformed("glyf: components"));
        }
        let loca = Table::new(&self.data[self.loca.0..self.loca.0 + self.loca.1], "loca");
        let g = usize::from(glyph);
        let (start, end) = if self.long_loca {
            (index(loca.u32(U32_SIZE * g)?), index(loca.u32(U32_SIZE * (g + 1))?))
        } else {
            let at = |g: usize| loca.u16(U16_SIZE * g).map(|o| LOCA_SHORT_SCALE * usize::from(o));
            (at(g)?, at(g + 1)?)
        };
        if start == end {
            return Ok(());
        }
        if start > end || end > self.glyf.1 {
            return Err(FontError::Malformed("loca"));
        }
        let data = Table::new(&self.data[self.glyf.0 + start..self.glyf.0 + end], "glyf");
        let count = data.i16(0)?;
        let map = |x: f64, y: f64| (m[0] * x + m[2] * y + offset.0, m[1] * x + m[3] * y + offset.1);
        if count >= 0 {
            for contour in simple_glyph(data, usize::from(count.unsigned_abs()))? {
                take_parts(parts, contour.len())?;
                out.push(
                    contour
                        .into_iter()
                        .map(|p| {
                            let (x, y) = map(p.x, p.y);
                            GlyphPoint { x, y, on: p.on }
                        })
                        .collect(),
                );
            }
            return Ok(());
        }
        let mut at = Cursor::new(data, GLYPH_HEADER_SIZE);
        loop {
            let flags = at.u16()?;
            let component = at.u16()?;
            if flags & ARGS_ARE_XY == 0 {
                return Err(FontError::Unsupported("a component placed by matching points"));
            }
            let (dx, dy) = if flags & ARGS_ARE_WORDS != 0 {
                (f64::from(at.i16()?), f64::from(at.i16()?))
            } else {
                (f64::from(at.i8()?), f64::from(at.i8()?))
            };
            let own = if flags & HAS_SCALE != 0 {
                let s = at.f2dot14()?;
                [s, 0.0, 0.0, s]
            } else if flags & HAS_XY_SCALE != 0 {
                let (sx, sy) = (at.f2dot14()?, at.f2dot14()?);
                [sx, 0.0, 0.0, sy]
            } else if flags & HAS_TWO_BY_TWO != 0 {
                [at.f2dot14()?, at.f2dot14()?, at.f2dot14()?, at.f2dot14()?]
            } else {
                [1.0, 0.0, 0.0, 1.0]
            };
            // The offset of the component: as given, or mapped by its own matrix if the font says so.
            let (dx, dy) = if flags & SCALED_OFFSET != 0 {
                (own[0] * dx + own[2] * dy, own[1] * dx + own[3] * dy)
            } else {
                (dx, dy)
            };
            // The component in the coordinates of this glyph: its matrix, then its offset, then the outer map.
            let composed = [
                m[0] * own[0] + m[2] * own[1],
                m[1] * own[0] + m[3] * own[1],
                m[0] * own[2] + m[2] * own[3],
                m[1] * own[2] + m[3] * own[3],
            ];
            self.add_contours(component, &composed, map(dx, dy), depth + 1, parts, out)?;
            if flags & MORE_COMPONENTS == 0 {
                return Ok(());
            }
        }
    }
}

/// Takes `n` from what is left of the parts of a glyph.
///
/// # Errors
/// [`FontError::TooComplex`] if fewer are left.
fn take_parts(parts: &mut usize, n: usize) -> Result<(), FontError> {
    *parts = parts.checked_sub(n).ok_or(FontError::TooComplex)?;
    Ok(())
}

/// The contours of a simple glyph with `count` contours, from its data in `glyf`.
///
/// # Errors
/// `Malformed` if the data is truncated or the ends of the contours do not ascend.
fn simple_glyph(data: Table<'_>, count: usize) -> Result<Vec<GlyphContour>, FontError> {
    let mut ends = Vec::with_capacity(count);
    for i in 0..count {
        let end = usize::from(data.u16(GLYPH_HEADER_SIZE + U16_SIZE * i)?);
        if ends.last().is_some_and(|&last| end <= last) {
            return Err(FontError::Malformed("glyf: ends of contours"));
        }
        ends.push(end);
    }
    let Some(&last) = ends.last() else {
        return Ok(Vec::new());
    };
    let points = last + 1;
    let mut at = Cursor::new(data, GLYPH_HEADER_SIZE + U16_SIZE * count);
    let instructions = usize::from(at.u16()?);
    at.at += instructions;
    let mut flags = Vec::with_capacity(points);
    while flags.len() < points {
        let flag = at.u8()?;
        flags.push(flag);
        if flag & REPEAT != 0 {
            let repeats = at.u8()?;
            for _ in 0..repeats {
                flags.push(flag);
            }
        }
    }
    flags.truncate(points);
    let coordinate = |short: u8, same_or_positive: u8, at: &mut Cursor<'_>| -> Result<Vec<i32>, FontError> {
        let mut value = 0i32;
        let mut values = Vec::with_capacity(points);
        for &flag in &flags {
            if flag & short != 0 {
                let d = i32::from(at.u8()?);
                value += if flag & same_or_positive != 0 { d } else { -d };
            } else if flag & same_or_positive == 0 {
                value += i32::from(at.i16()?);
            }
            values.push(value);
        }
        Ok(values)
    };
    let xs = coordinate(X_SHORT, X_SAME_OR_POSITIVE, &mut at)?;
    let ys = coordinate(Y_SHORT, Y_SAME_OR_POSITIVE, &mut at)?;
    let mut contours = Vec::with_capacity(count);
    let mut first = 0;
    for end in ends {
        contours.push(
            (first..=end)
                .map(|i| GlyphPoint {
                    x: f64::from(xs[i]),
                    y: f64::from(ys[i]),
                    on: flags[i] & ON_CURVE != 0,
                })
                .collect(),
        );
        first = end + 1;
    }
    Ok(contours)
}

/// The character map of the font: the first Unicode subtable of format 12, else the first of format 4.
///
/// # Errors
/// `Unsupported` if there is neither; `Malformed` if `cmap` is truncated.
fn char_map(data: &[u8], (offset, length): (usize, usize)) -> Result<CharMap, FontError> {
    let cmap = Table::new(&data[offset..offset + length], "cmap");
    let records = usize::from(cmap.u16(CMAP_TABLES)?);
    let mut segments = None;
    for i in 0..records {
        let record = CMAP_RECORDS + i * CMAP_RECORD_SIZE;
        let (platform, encoding) = (cmap.u16(record)?, cmap.u16(record + U16_SIZE)?);
        let unicode = platform == PLATFORM_UNICODE
            || (platform == PLATFORM_WINDOWS && (encoding == WINDOWS_UNICODE_BMP || encoding == WINDOWS_UNICODE_FULL));
        if !unicode {
            continue;
        }
        let sub = index(cmap.u32(record + 2 * U16_SIZE)?);
        let subtable = cmap.from(sub)?;
        match subtable.u16(0)? {
            CMAP_GROUPS => {
                let count = index(subtable.u32(GROUPS_COUNT)?);
                subtable.slice(
                    GROUPS_FIRST,
                    count.checked_mul(GROUP_SIZE).ok_or(FontError::Malformed("cmap"))?,
                )?;
                return Ok(CharMap::Groups {
                    offset: offset + sub,
                    count,
                });
            }
            CMAP_SEGMENTS if segments.is_none() => {
                let count = usize::from(subtable.u16(SEGMENTS_COUNT_X2)?) / 2;
                // endCode, pad, startCode, idDelta and idRangeOffset; glyphIdArray follows and is checked per read.
                subtable.slice(SEGMENTS_END_CODES, SEGMENTS_ARRAYS * U16_SIZE * count + SEGMENTS_PAD)?;
                segments = Some(CharMap::Segments {
                    offset: offset + sub,
                    count,
                });
            }
            _ => {}
        }
    }
    segments.ok_or(FontError::Unsupported(
        "a character map without Unicode of format 4 or 12",
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{FontBuilder, Glyph};

    fn font() -> Font {
        Font::parse(FontBuilder::sample().build()).expect("a valid font")
    }

    #[test]
    fn the_metrics_are_read_from_their_tables() {
        let f = font();
        assert_eq!(f.units_per_em(), 1000);
        assert_eq!(f.line_units(), 800 + 200 + 90);
        assert_eq!(f.glyph_count(), 5);
        assert_eq!(f.advance(1), Ok(600));
        // Glyphs beyond the long metrics take the advance of the last one.
        assert_eq!(f.advance(4), Ok(f.advance(3).expect("read")));
    }

    #[test]
    fn characters_map_to_their_glyphs_and_others_to_notdef() {
        let f = font();
        assert_eq!(f.glyph_of('A'), Ok(1));
        assert_eq!(f.glyph_of('O'), Ok(2));
        assert_eq!(f.glyph_of('Ä'), Ok(3));
        assert_eq!(f.glyph_of(' '), Ok(4));
        assert_eq!(f.glyph_of('z'), Ok(0));
        assert_eq!(f.glyph_of('😀'), Ok(0));
    }

    #[test]
    fn a_character_map_of_groups_reaches_beyond_the_basic_plane() {
        let mut b = FontBuilder::sample();
        b.groups = true;
        let f = Font::parse(b.build()).expect("a valid font");
        assert_eq!(f.glyph_of('A'), Ok(1));
        assert_eq!(f.glyph_of('😀'), Ok(2));
        assert_eq!(f.glyph_of('B'), Ok(0));
    }

    #[test]
    fn a_simple_glyph_has_its_points_on_and_off_the_curve() {
        let f = font();
        let square = f.contours(1).expect("read");
        assert_eq!(square.len(), 1);
        let points: Vec<(f64, f64, bool)> = square[0].iter().map(|p| (p.x, p.y, p.on)).collect();
        assert_eq!(
            points,
            vec![
                (0.0, 0.0, true),
                (0.0, 700.0, true),
                (500.0, 700.0, true),
                (500.0, 0.0, true)
            ]
        );
        let round = f.contours(2).expect("read");
        assert_eq!(round[0].iter().filter(|p| !p.on).count(), 4);
        assert!(f.contours(4).expect("read").is_empty(), "a space has no outline");
    }

    #[test]
    fn a_composite_glyph_places_its_components_by_matrix_and_offset() {
        let f = font();
        let composite = f.contours(3).expect("read");
        // The square moved by (100, 0) and the square scaled by a half, moved by (0, 800).
        assert_eq!(composite.len(), 2);
        assert_eq!((composite[0][2].x, composite[0][2].y), (600.0, 700.0));
        assert_eq!((composite[1][2].x, composite[1][2].y), (250.0, 1150.0));
    }

    /// The sample font with glyph 1 as the first of `levels` composites, each of them `width` times the next one, the
    /// last one of them `width` times the glyph `leaf`.
    fn nested(levels: u16, width: usize, leaf: Glyph) -> Font {
        let composite = |of: u16| Glyph::Composite(vec![(of, [1.0, 0.0, 0.0, 1.0], (0, 0)); width]);
        let mut glyphs = vec![Glyph::Empty];
        glyphs.extend((1..=levels).map(|level| composite(level + 1)));
        glyphs.push(leaf);
        let sample = FontBuilder::sample();
        let advances = vec![500; glyphs.len()];
        let characters = vec![('A', 1)];
        let builder = FontBuilder {
            glyphs,
            advances,
            characters,
            ..sample
        };
        Font::parse(builder.build()).expect("a valid font")
    }

    #[test]
    fn a_composite_that_grows_with_the_power_of_its_depth_is_refused() {
        // Ten to the fifteenth components from a file of a few hundred bytes, with points and without.
        for leaf in [
            Glyph::Simple(vec![vec![(0, 0, true), (0, 9, true), (9, 9, true)]]),
            Glyph::Empty,
        ] {
            let bomb = nested(15, 10, leaf);
            assert!(bomb.data().len() < 4096);
            assert_eq!(bomb.contours(1).err(), Some(FontError::TooComplex));
            assert_eq!(bomb.outline("A").err(), Some(FontError::TooComplex));
        }
        assert_eq!(nested(3, 10, Glyph::Empty).contours(1), Ok(Vec::new()));
    }

    #[test]
    fn a_file_that_is_too_large_is_refused() {
        let mut data = FontBuilder::sample().build();
        data.resize(MAX_FONT_BYTES, 0);
        assert!(Font::parse(data.clone()).is_ok());
        data.push(0);
        assert_eq!(Font::parse(data).err(), Some(FontError::TooLarge));
    }

    #[test]
    fn a_damaged_file_is_read_or_refused_and_never_a_bug() {
        for groups in [false, true] {
            let sample = FontBuilder {
                groups,
                ..FontBuilder::sample()
            };
            let data = sample.build();
            let read = |data: Vec<u8>| {
                if let Ok(font) = Font::parse(data) {
                    // Whatever a damaged font gives is fine, as long as it gives something.
                    let _ = font.outline(" AOÄ😀\nA");
                }
            };
            for length in 0..data.len() {
                read(data[..length].to_vec());
            }
            for at in 0..data.len() {
                for value in [0x00, 0x01, 0x7F, 0x80, 0xFF] {
                    let mut damaged = data.clone();
                    damaged[at] = value;
                    read(damaged.clone());
                    // Two bytes together reach every field of 16 bits.
                    if let Some(next) = damaged.get_mut(at + 1) {
                        *next = value;
                        read(damaged);
                    }
                }
            }
        }
    }

    #[test]
    fn a_composite_that_contains_itself_is_malformed() {
        let mut b = FontBuilder::sample();
        b.glyphs[3] = Glyph::Composite(vec![(3, [1.0, 0.0, 0.0, 1.0], (0, 0))]);
        let f = Font::parse(b.build()).expect("the directory is valid");
        assert_eq!(f.contours(3), Err(FontError::Malformed("glyf: components")));
    }

    #[test]
    fn cff_and_truncated_files_are_refused() {
        let mut cff = FontBuilder::sample().build();
        cff[..4].copy_from_slice(b"OTTO");
        assert_eq!(Font::parse(cff).err(), Some(FontError::Unsupported("CFF outlines")));
        let whole = FontBuilder::sample().build();
        assert!(matches!(
            Font::parse(whole[..40].to_vec()),
            Err(FontError::Malformed(_))
        ));
        assert!(matches!(Font::parse(Vec::new()), Err(FontError::Malformed(_))));
    }
}
