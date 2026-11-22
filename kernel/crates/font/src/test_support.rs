//! A writer of small TrueType files for the tests: the tables the reader needs, with glyphs given as points; and a
//! source with the sample font under every name.

use std::sync::Arc;

use crate::error::FontError;
use crate::font::Font;
use crate::source::FontSource;

/// A source with the sample font ([`FontBuilder::sample`]) under every name.
#[derive(Clone, Copy, Debug, Default)]
pub struct SampleFonts;

impl FontSource for SampleFonts {
    fn font(&self, _name: &str) -> Result<Arc<Font>, FontError> {
        Font::parse(FontBuilder::sample().build()).map(Arc::new)
    }
}

/// A glyph of a test font.
#[derive(Clone, Debug)]
pub enum Glyph {
    /// No outline, e.g. a space.
    Empty,
    /// Contours of points (x, y, on the curve).
    Simple(Vec<Vec<(i16, i16, bool)>>),
    /// Components: glyph, matrix (x' = m₀x + m₂y, y' = m₁x + m₃y), offset.
    Composite(Vec<(u16, [f64; 4], (i16, i16))>),
}

/// A test font: its glyphs, advances, characters and metrics.
#[derive(Clone, Debug)]
pub struct FontBuilder {
    pub units_per_em: u16,
    pub ascender: i16,
    pub descender: i16,
    pub line_gap: i16,
    pub glyphs: Vec<Glyph>,
    /// The advances of the long metrics; the glyphs beyond take the last one.
    pub advances: Vec<u16>,
    /// Characters and their glyphs.
    pub characters: Vec<(char, u16)>,
    /// A character map of format 12 instead of format 4.
    pub groups: bool,
}

impl FontBuilder {
    /// The sample font: `.notdef` a box, `A` a square of 500 × 700, `O` a round outline with control points (two of
    /// them in a row), `Ä` the square moved by (100, 0) and the square at half size moved by (0, 800), and a space.
    /// 1000 units per em, ascender 800, descender −200, line gap 90.
    pub fn sample() -> FontBuilder {
        let square = vec![vec![(0, 0, true), (0, 700, true), (500, 700, true), (500, 0, true)]];
        let notdef = vec![vec![(50, 0, true), (50, 600, true), (450, 600, true), (450, 0, true)]];
        let round = vec![vec![
            (250, 0, true),
            (500, 0, false),
            (500, 350, true),
            (500, 700, false),
            (0, 700, false),
            (0, 0, false),
        ]];
        FontBuilder {
            units_per_em: 1000,
            ascender: 800,
            descender: -200,
            line_gap: 90,
            glyphs: vec![
                Glyph::Simple(notdef),
                Glyph::Simple(square),
                Glyph::Simple(round),
                Glyph::Composite(vec![
                    (1, [1.0, 0.0, 0.0, 1.0], (100, 0)),
                    (1, [0.5, 0.0, 0.0, 0.5], (0, 800)),
                ]),
                Glyph::Empty,
            ],
            advances: vec![500, 600, 700, 650],
            characters: vec![(' ', 4), ('A', 1), ('O', 2), ('Ä', 3), ('😀', 2)],
            groups: false,
        }
    }

    /// The bytes of the font file.
    pub fn build(&self) -> Vec<u8> {
        let mut glyf = Vec::new();
        let mut loca = Vec::new();
        for glyph in &self.glyphs {
            loca.extend_from_slice(&u32::try_from(glyf.len()).expect("small").to_be_bytes());
            glyf.extend(glyph_bytes(glyph));
            while glyf.len() % 4 != 0 {
                glyf.push(0);
            }
        }
        loca.extend_from_slice(&u32::try_from(glyf.len()).expect("small").to_be_bytes());
        let mut head = vec![0u8; 54];
        head[18..20].copy_from_slice(&self.units_per_em.to_be_bytes());
        head[50..52].copy_from_slice(&1i16.to_be_bytes());
        let mut maxp = vec![0u8; 6];
        maxp[0..4].copy_from_slice(&0x0000_5000u32.to_be_bytes());
        maxp[4..6].copy_from_slice(&u16::try_from(self.glyphs.len()).expect("small").to_be_bytes());
        let mut hhea = vec![0u8; 36];
        hhea[4..6].copy_from_slice(&self.ascender.to_be_bytes());
        hhea[6..8].copy_from_slice(&self.descender.to_be_bytes());
        hhea[8..10].copy_from_slice(&self.line_gap.to_be_bytes());
        hhea[34..36].copy_from_slice(&u16::try_from(self.advances.len()).expect("small").to_be_bytes());
        let mut hmtx = Vec::new();
        for a in &self.advances {
            hmtx.extend_from_slice(&a.to_be_bytes());
            hmtx.extend_from_slice(&0i16.to_be_bytes());
        }
        for _ in self.advances.len()..self.glyphs.len() {
            hmtx.extend_from_slice(&0i16.to_be_bytes());
        }
        let cmap = if self.groups {
            self.groups_cmap()
        } else {
            self.segments_cmap()
        };
        let tables: Vec<(&[u8; 4], Vec<u8>)> = vec![
            (b"cmap", cmap),
            (b"glyf", glyf),
            (b"head", head),
            (b"hhea", hhea),
            (b"hmtx", hmtx),
            (b"loca", loca),
            (b"maxp", maxp),
        ];
        let mut out = Vec::new();
        out.extend_from_slice(&0x0001_0000u32.to_be_bytes());
        out.extend_from_slice(&u16::try_from(tables.len()).expect("small").to_be_bytes());
        out.extend_from_slice(&[0; 6]);
        let mut offset = 12 + 16 * tables.len();
        let mut body = Vec::new();
        for (tag, bytes) in &tables {
            out.extend_from_slice(*tag);
            out.extend_from_slice(&0u32.to_be_bytes());
            out.extend_from_slice(&u32::try_from(offset).expect("small").to_be_bytes());
            out.extend_from_slice(&u32::try_from(bytes.len()).expect("small").to_be_bytes());
            body.extend_from_slice(bytes);
            offset += bytes.len();
        }
        out.extend(body);
        out
    }

    /// A character map of format 4 with a segment per character in the basic plane and the final one.
    fn segments_cmap(&self) -> Vec<u8> {
        let mut chars: Vec<(u16, u16)> = self
            .characters
            .iter()
            .filter_map(|&(c, g)| u16::try_from(u32::from(c)).ok().map(|c| (c, g)))
            .collect();
        chars.sort();
        chars.push((0xFFFF, 0));
        let n = chars.len();
        let mut sub = Vec::new();
        sub.extend_from_slice(&4u16.to_be_bytes());
        sub.extend_from_slice(&u16::try_from(16 + 8 * n).expect("small").to_be_bytes());
        sub.extend_from_slice(&0u16.to_be_bytes());
        sub.extend_from_slice(&u16::try_from(2 * n).expect("small").to_be_bytes());
        sub.extend_from_slice(&[0; 6]);
        for &(c, _) in &chars {
            sub.extend_from_slice(&c.to_be_bytes());
        }
        sub.extend_from_slice(&0u16.to_be_bytes());
        for &(c, _) in &chars {
            sub.extend_from_slice(&c.to_be_bytes());
        }
        for &(c, g) in &chars {
            let delta = if c == 0xFFFF { 1 } else { g.wrapping_sub(c) };
            sub.extend_from_slice(&delta.to_be_bytes());
        }
        for _ in &chars {
            sub.extend_from_slice(&0u16.to_be_bytes());
        }
        cmap_with(3, 1, sub)
    }

    /// A character map of format 12 with a group per character.
    fn groups_cmap(&self) -> Vec<u8> {
        let mut chars: Vec<(u32, u16)> = self.characters.iter().map(|&(c, g)| (u32::from(c), g)).collect();
        chars.retain(|&(c, _)| c != u32::from('Ä') && c != u32::from('O') && c != u32::from(' '));
        chars.sort();
        let mut sub = Vec::new();
        sub.extend_from_slice(&12u16.to_be_bytes());
        sub.extend_from_slice(&0u16.to_be_bytes());
        sub.extend_from_slice(&u32::try_from(16 + 12 * chars.len()).expect("small").to_be_bytes());
        sub.extend_from_slice(&0u32.to_be_bytes());
        sub.extend_from_slice(&u32::try_from(chars.len()).expect("small").to_be_bytes());
        for &(c, g) in &chars {
            sub.extend_from_slice(&c.to_be_bytes());
            sub.extend_from_slice(&c.to_be_bytes());
            sub.extend_from_slice(&u32::from(g).to_be_bytes());
        }
        cmap_with(3, 10, sub)
    }
}

/// A `cmap` with one encoding record of `platform` and `encoding` for the subtable `sub`.
fn cmap_with(platform: u16, encoding: u16, sub: Vec<u8>) -> Vec<u8> {
    let mut cmap = Vec::new();
    cmap.extend_from_slice(&0u16.to_be_bytes());
    cmap.extend_from_slice(&1u16.to_be_bytes());
    cmap.extend_from_slice(&platform.to_be_bytes());
    cmap.extend_from_slice(&encoding.to_be_bytes());
    cmap.extend_from_slice(&12u32.to_be_bytes());
    cmap.extend(sub);
    cmap
}

/// The bytes of a glyph in `glyf`; simple glyphs with short and repeated flags where they apply.
fn glyph_bytes(glyph: &Glyph) -> Vec<u8> {
    let mut out = Vec::new();
    match glyph {
        Glyph::Empty => {}
        Glyph::Simple(contours) => {
            out.extend_from_slice(&i16::try_from(contours.len()).expect("small").to_be_bytes());
            out.extend_from_slice(&[0; 8]);
            let mut end = 0usize;
            for c in contours {
                end += c.len();
                out.extend_from_slice(&u16::try_from(end - 1).expect("small").to_be_bytes());
            }
            out.extend_from_slice(&0u16.to_be_bytes());
            let points: Vec<(i16, i16, bool)> = contours.iter().flatten().copied().collect();
            let (mut px, mut py) = (0i32, 0i32);
            let mut flags = Vec::new();
            let (mut xs, mut ys) = (Vec::new(), Vec::new());
            for &(x, y, on) in &points {
                let (dx, dy) = (i32::from(x) - px, i32::from(y) - py);
                (px, py) = (i32::from(x), i32::from(y));
                let mut flag = u8::from(on);
                for (d, short, same, bytes) in [(dx, 0x02, 0x10, &mut xs), (dy, 0x04, 0x20, &mut ys)] {
                    if d == 0 {
                        flag |= same;
                    } else if d.abs() < 256 {
                        flag |= short;
                        if d > 0 {
                            flag |= same;
                        }
                        bytes.push(u8::try_from(d.abs()).expect("short"));
                    } else {
                        bytes.extend_from_slice(&i16::try_from(d).expect("small").to_be_bytes());
                    }
                }
                flags.push(flag);
            }
            // Repeated flags with the repeat flag and their count.
            let mut i = 0;
            while i < flags.len() {
                let mut run = 1;
                while i + run < flags.len() && flags[i + run] == flags[i] && run < 256 {
                    run += 1;
                }
                if run > 1 {
                    out.push(flags[i] | 0x08);
                    out.push(u8::try_from(run - 1).expect("short"));
                } else {
                    out.push(flags[i]);
                }
                i += run;
            }
            out.extend(xs);
            out.extend(ys);
        }
        Glyph::Composite(components) => {
            out.extend_from_slice(&(-1i16).to_be_bytes());
            out.extend_from_slice(&[0; 8]);
            for (k, (g, m, (dx, dy))) in components.iter().enumerate() {
                let more = if k + 1 < components.len() { 0x0020 } else { 0 };
                let uniform = m[1] == 0.0 && m[2] == 0.0 && m[0] == m[3];
                let scale = if uniform && m[0] == 1.0 {
                    0
                } else if uniform {
                    0x0008
                } else {
                    0x0080
                };
                let flags: u16 = 0x0001 | 0x0002 | more | scale;
                out.extend_from_slice(&flags.to_be_bytes());
                out.extend_from_slice(&g.to_be_bytes());
                out.extend_from_slice(&dx.to_be_bytes());
                out.extend_from_slice(&dy.to_be_bytes());
                let f2 = |v: f64| ((v * 16384.0) as i16).to_be_bytes();
                if scale == 0x0008 {
                    out.extend_from_slice(&f2(m[0]));
                } else if scale == 0x0080 {
                    for v in m {
                        out.extend_from_slice(&f2(*v));
                    }
                }
            }
        }
    }
    out
}
