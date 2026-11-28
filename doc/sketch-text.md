# Text in the sketch

## Goal

The sketch has text as an entity like any other: in the solver via its points, in regions and profiles, in every feature that takes regions (Extrude, Revolve, Planar Surface …), in the protocol, in the file, in the UI and in the translator of the library (`skText`, 363 parts of the library fail on it first, see [library-goal.md](library-goal.md)). The curves are the same ones CADFS builds: the outlines of the glyphs of the TrueType font, set by the same rule, so that volume, area and position of a part agree within the tolerances of the library.

## Principle

**A text is a family of curves of two points.** The entity `Text` has two points of the sketch, `origin` and `top`, and its content: the string, the name of the font and the outline the font sets for the string (in units of the em). `origin` lies on the baseline of the first line at the left end of the advance box of the first character (the pen at the start), `top` above it perpendicular to the baseline at the distance of the height h of the text. The direction from `origin` to `top` is "up", the baseline runs to the right at a right angle to it (up rotated by −90°). The text brings no equation into the solver; its curves follow from the position of its points like those of a spline from its fit points. Constraints hold the points like all others; a dimension from `origin` to `top` is the height.

**The curves are the strokes.** Each piece of an outline (a segment between two points on the contour or a quadratic piece with its control point) is a stroke, a curve of the text of its own with a name of its own: `Sketch 1 / Text 1 / Stroke n`. A segment is a `Line`, a quadratic piece a NURBS of degree 2 without inner knots (a Bézier curve, which is C2 for the kernel without further ado); a contour as one curve would not work, its joints are only C0 or C1. The strokes are not entities and have no points of the sketch: they are curves of an entity, just as the arcs of a polyline would be curves of a tool. The regions take every stroke as a curve (step 1 of the regions: the curves of every entity), its ends as nodes of their arrangement, and name boundaries and side faces after the strokes. What an entity treats specially (split, trim, extend, offset, constraints on the curve, dimension of a curve, path of a sweep, axis, intersection of two entities), the text does not take.

**The outline belongs to the content, the font comes from outside.** The sketch knows no font files. Whoever sets the content of a text (the session on a request of the user and when reading a file, the translator of the library) gets the font via the interface `FontSource` from `pm-font` and lets it set the outline (`Font::outline`); the sketch only computes the position. A regeneration therefore needs no font: the sketch carries the outline as an immutable value (`Arc`). The file stores string and font name, not the outline; when reading, the session sets it anew, and a missing font is an error of the file. The library reads them with `FontDirectory` from a directory (`<directory>/<name>`, `--fonts`, default: `fonts` next to the directory of the data); these are input data like the data set, they lie outside the repository.

**The session gets its fonts from the UI, the same on every transport.** It starts without fonts; the request `AddFont { name, data }` gives it one (`FontSet`), as bytes of the file, never as a path. A name stays with the first font that got it (`Font.Taken`), so that a text set twice has the same outline twice; the same file once more changes nothing. The kernel client gives every session, including the one after a crash, all fonts before it opens the part. The app reads its fonts before it connects: so between the connection and the opening of the kept part there is no waiting time in which the user could open a part that the kept one would then replace. The app has two kinds of fonts: the bundled ones (`app/apps/web/public/fonts`, with their licenses) and those the user loads; the browser keeps these in its IndexedDB. A part contains no font, only its name: whoever opens a part with a font they do not have loads it first.

**A font is foreign input.** Whatever is in the file: it is read or rejected, it is never a bug. The parser is Rust without `unsafe`, every access checks its bound, and the kernel executes nothing from the file (no hinting, no layout tables). What costs memory and time is bounded: the file (`MAX_FONT_BYTES`), the components and points of a glyph (`MAX_GLYPH_PARTS`; depth alone bounds nothing, composite glyphs grow with the power of the depth) and the pieces of a text (`MAX_TEXT_PIECES`). A test damages the test font at every place and truncates it to every length.

**The kernel reads TrueType itself**, following the public specification of OpenType, without foreign code: the tables `head`, `maxp`, `hhea`, `hmtx`, `cmap` (formats 4 and 12), `loca` and `glyf` with composite glyphs. Fonts with CFF outlines (`.otf`, e.g. Noto Sans CJK) are `FontError::Unsupported`.

## Typesetting

| Quantity | Rule |
|---|---|
| em | h / 0.72: the height of a text is 0.72 em, about the height of the capital letters of common fonts (Open Sans 0.714, Arimo 0.688). Measured: the scale fits for all fonts (units per em 1024 and 2048) to 10⁻⁴, the rounding of h in the program. |
| characters | in the order of the string (code points), each via `cmap` to a glyph; a character without a glyph takes glyph 0 (`.notdef`), as the font draws it. |
| advance | the width of the glyph from `hmtx`, without kerning (`kern`, `GPOS`): measured, the setting without kerning fits (e.g. "Flex" 100% of the points, with `kern` 68%). |
| lines | `\n` starts a new line at the left margin; its baseline lies one line height below the previous one. The line height is ascender − descender + line gap from `hhea`, rounded to whole hundredths of the em (Open Sans and Noto Sans 1.36, Roboto Slab 1.32, Allerta Stencil 1.28 measured; unrounded they would be 1.3618, 1.3188, 1.2783). |
| contours | in the order of the glyph; a composite glyph in the order of its components, each with its matrix (F2Dot14) and its offset (unscaled without `SCALED_COMPONENT_OFFSET`). |
| pieces of a contour | from the start of the contour as TrueType defines it: its first point if it lies on the contour, otherwise the point on the contour before it (the last point, or the middle between last and first); every point on the contour ends a piece, two control points in a row have the point in their middle on the contour, the last piece closes the contour. A piece whose ends are the same point in units of the font is none. |
| strokes | counted through over all pieces of all contours of all characters in this order, from `FIRST_NUMBER`; CADFS counts the same pieces from 0 (`E0.sketch_text.stroke-k` is stroke k + 1). Measured on "SWE" (Open Sans: S the strokes 0–24, W 25–44, E 45–56), "N", "1" and "L" (stroke 1 the top edge, stroke 5 the bottom one). |

## Cases

| Case | Result |
|---|---|
| text with characters that have outlines | one stroke per piece; the regions as for any other curve |
| text without outline (empty, only spaces) | no curve, like a point entity |
| \|top − origin\| not above the linear resolution | `Degenerate` |
| `origin` and `top` the same point | `Degenerate` on insertion |
| glyphs that overlap (italics, tight pairs) | the regions intersect the strokes like any other curve; the faces arise from the arrangement |
| font missing in the directory | `FontError::Missing` (session: rejection of the request or the file; translator: `Unsupported`) |
| font with CFF outlines, broken tables | `FontError::Unsupported`, `FontError::Malformed` |
| file, glyph or text beyond the limits | `FontError::TooLarge`, `FontError::TooComplex` |
| a different content under a name already given | `FontError::Taken` |
| characters from right to left (Hebrew, Arabic) | `FontError::RightToLeft`: the setting would be wrong without the rules of bidirectionality, it is not half built |
| split, trim, extend, offset, constraint on the text, path, axis | `WrongEntityKind` or `NotOffsettable` |

## Translator

`skText(sketch, "E0", {"text": …, "fontName": …})` with `skSetInitialGuess(sketch, {"E0": [x, y, dx, dy, h]})`: the five numbers are the solved position of the text in CADFS, `origin` = (x, y), direction of the baseline (dx, dy), height h, in meters. The translator reads the position from the initial guess (without it the text is `Unsupported`), sets `origin` and `top` = `origin` + h · (−dy, dx) and rotates both like any point into the frame of the kernel. `sQuery(…, EDGE, "E0.sketch_text.stroke-k")` names stroke k + 1 of the text.

## In the kernel and in the UI

| Place | What |
|---|---|
| `pm-font` (new crate below `sketch`) | `Font` (tables, glyphs, `outline`, `line_height`), `TextOutline` of `OutlinePiece` (segment or quadratic piece in em), `FontSource` with `FontDirectory` and `NoFonts`, `FontError` |
| `pm-sketch` | `EntityGeometry::Text(TextEntity { origin, top, content })`, `TextContent::set`, `Sketch::entity_curves` (all curves of an entity with names), `Sketch::named_curve` (curve of an entity or a stroke by name), `Sketch::curve_intersections` (by names instead of by IDs), `SketchEdit::SetText`; the regions take the curves of all entities, the ends without a point of the sketch as nodes of their arrangement |
| `pm-geometry` | `Nurbs::bezier` |
| protocol 29 | `EntitySpec::Text { origin, top, text, font }`, `SketchOp::SetText`, `polylines` instead of `polyline` on `SketchEntityView` and `SketchCurveView` (one polyline per connected piece, for a text per contour) |
| file | `GeometryFile::Text { origin, top, text, font }` without a new version (an older kernel rejects the variant as unknown); when reading, the session sets the outline from its fonts |
| protocol 34 | `RequestBody::AddFont`, `ReplyBody::FontAdded`, `Bytes` (Base64), `ShapeSpec::Text { origin, height, text, font }` |
| session | `FontSet` in the state of the session, filled by `AddFont`; `Shape::Text` sets `top` by the height above `origin`, without a constraint, so that the text can be rotated and scaled by it |
| `kernel-client`, `store` | the client gives every session the fonts before the part; `FontLibrary` (bundled and loaded), `AppActions::addFont` |
| errors | `Font.Missing`, `Font.Unsupported`, `Font.Malformed`, `Font.TooLarge`, `Font.TooComplex`, `Font.Taken`, `Font.RightToLeft` (codes with texts from the i18n) |
| UI | tool `text`: a click places the text (the kernel shows it at the pointer beforehand), after that the field of the string has the focus and the sketch shows what is typed. Leaving the field takes it over as one step, Escape discards it, an empty string deletes the text. Font and height of a new text are on the page of the tool, string and font of the selected text on the page of the sketch; a click with the tool or a double click with the selection on a text starts typing |

## Fonts

The library needs the fonts CADFS uses: the static versions from the history of github.com/google/fonts, revision `4e24bf1805f1526cd1ce3e39447d5f8e6f1f6b67` (Open Sans 1.10 before the variable version of 2021, Roboto Slab, Allerta Stencil, Tinos, Arimo, Droid Sans Mono, Noto Sans, Noto Serif; Apache 2.0 or OFL). They are in `/home/user/data/fonts/` (the library finds them as `fonts` next to the directory of the data), e.g. `https://raw.githubusercontent.com/google/fonts/<revision>/apache/opensans/OpenSans-Bold.ttf`. The Noto Sans CJK fonts (`.otf`, CFF) are missing there; their 16 texts are `Unsupported` with the missing font as the reason, and they would stay so even with the file (CFF).

## Measurement of the rules

On the references of the 363 parts (STEP in meters, points of the outlines against the points of the STEP file, origin and scale fitted freely per text, scripts in the course of this work):

| Question | Result |
|---|---|
| scale | em = h / 0.72 for all fonts (1024 and 2048 units per em) to 10⁻⁴, the rounding of h in the program |
| kerning | without: "Flex" 100% of the points without, 68% with `kern`; "Andrew Lee" 91% against 45% |
| direction | rotation: "BUZZUP" with (−1, 0) 100% as rotation by 180°; mirrored, no text fits more than 31% |
| lines | Open Sans, Noto Sans 1.36 em, Roboto Slab 1.32, Allerta Stencil 1.28, constant over up to six lines (0.0002 em) |
| strokes | one stroke per piece, counted through over characters and contours (SWE, N, 1, L) |

## Measurement in the library

The 363 parts whose first reason was `skText` (results of main), built with `library run --ids` outside `kernel/library`:

| Result | before | with text |
|---|---|---|
| Correct | 0 | 282 |
| Unsupported | 363 | 34 |
| FeatureFailed | 0 | 17 |
| Built | 0 | 12 |
| Invalid | 0 | 8 |
| ReferenceFailed | 0 | 5 |
| TranslationFailed | 0 | 3 |
| Bug | 0 | 2 |

The new first reasons of the parts that are not correct: Unsupported mostly the missing CJK fonts (9 parts), imprint queries by the order of intersections (3) and with geometry of the model (3), `skEllipticalArc` (3), transform with scaling (3); FeatureFailed mostly fillets (`Blend.IntersectionFailed` 2, `Blend.Unsupported.RunOut` 2) and Booleans of the extrusion; Invalid 8 parts whose area sensitivity does not converge (the open point from [sketch-spline.md](sketch-spline.md), here on extrusions of the quadratic pieces); Built 12 parts with a different volume or a different number of bodies, whose texts lie correctly according to the measurement of the rules. 300 randomly chosen parts correct on main: 300 correct, 0 regressions.

## Open points

- The kernel does not apply kerning, bidirectionality and ligatures (`GSUB`); according to the measurement CADFS does not apply kerning either.
- CFF outlines (cubic pieces) for `.otf` fonts.
- If a font is missing when a part is opened, the message does not name it: the errors of the protocol carry objects and numbers, no strings.
- A loaded font cannot be removed again.
- Look at the 12 parts `Built` and the 8 `Invalid` individually.
