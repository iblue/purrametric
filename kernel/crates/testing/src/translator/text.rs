//! The translation of CADFS's `skText` into the kernel's text ([`Builder::text`]), placed where the
//! initial guess of its sketch puts it ([`Builder::initial_guess`]).
//!
//! A program writes a text as its string and font, `skText(sketch, "E0", {"text": …, "fontName": …})`, and its place
//! only in the initial guess of the sketch that follows, `skSetInitialGuess(sketch, {"E0": [x, y, dx, dy, h]})`: the
//! solved state of the text in CADFS, the start of its baseline (x, y), the direction of the baseline
//! (dx, dy) and its height h, in metres. The text is therefore placed when the guess arrives; a text without one is
//! unsupported, as its program does not say where it lies.

use std::sync::Arc;

use pm_font::FontError;
use pm_sketch::{EntityGeometry, SketchEdit, TextContent, TextEntity};

use super::{Builder, Step, syntax, unsupported};
use crate::featurescript::Expr;

/// Millimetres per metre: the initial guess gives lengths in metres, the sketch takes millimetres. A unit conversion.
const MM_PER_METRE: f64 = 1000.0;

/// The values of the initial guess of a text: x and y of the start of its baseline, x and y of the direction of the
/// baseline, its height.
const TEXT_GUESS_VALUES: usize = 5;

/// The id CADFS gives stroke `k` (from 0) of the text `text`: `E0.sketch_text.stroke-3`.
pub(super) fn stroke_id(text: &str, k: usize) -> String {
    format!("{text}.sketch_text.stroke-{k}")
}

/// A text of the open sketch whose place the initial guess has not given yet.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct PendingText {
    /// Its id in the program.
    pub(super) id: String,
    /// The string.
    pub(super) text: String,
    /// The name of the font.
    pub(super) font: String,
}

impl Builder<'_> {
    /// `skText`: a text of the open sketch, placed when the initial guess gives its place.
    ///
    /// # Errors
    /// [`super::TranslationError::Syntax`] outside a sketch or without the id, the string or the font;
    /// [`super::TranslationError::Unsupported`] for a parameter the translation does not know.
    pub(super) fn text(&mut self, args: &[Expr]) -> Step {
        let sketch = self.open.as_mut().ok_or_else(|| syntax("a text outside a sketch"))?;
        let (Some(Expr::String(id)), Some(Expr::Map(entries))) = (args.get(1), args.get(2)) else {
            return Err(syntax("the id and the parameters of a text"));
        };
        if let Some((key, _)) = entries
            .iter()
            .find(|(key, _)| !matches!(key.as_str(), "text" | "fontName"))
        {
            return Err(unsupported(&format!("skText {key}")));
        }
        let string = |key: &str| match entries.iter().find(|(k, _)| k == key) {
            Some((_, Expr::String(s))) => Ok(s.clone()),
            _ => Err(syntax("the string and the font of a text")),
        };
        sketch.texts.push(PendingText {
            id: id.clone(),
            text: string("text")?,
            font: string("fontName")?,
        });
        Ok(Ok(()))
    }

    /// `skSetInitialGuess`: places every text of the open sketch the guess names, by the rule of the module: `origin`
    /// at (x, y), `top` at (x, y) + h · (−dy, dx) / |(dx, dy)|, both in millimetres and turned into the kernel's frame
    /// as every point; the content is the string set in its font. Then every arc of an ellipse the guess names
    /// ([`super::elliptical_arc::place_elliptical_arcs`]). The guesses of other entities are start values the kernel's
    /// solver does not need.
    ///
    /// # Errors
    /// [`super::TranslationError::Syntax`] outside a sketch, for a guess that is no map, or for the guess of a text
    /// that is not five numbers, and as [`super::elliptical_arc::place_elliptical_arcs`];
    /// [`super::TranslationError::Unsupported`] for a font the fonts lack or cannot read, a text they cannot set, or a
    /// direction of length zero.
    pub(super) fn initial_guess(&mut self, args: &[Expr]) -> Step {
        let fonts = self.fonts;
        let sketch = self
            .open
            .as_mut()
            .ok_or_else(|| syntax("an initial guess outside a sketch"))?;
        let Some(guess @ Expr::Map(_)) = args.get(1) else {
            return Err(syntax("the initial guess of a sketch"));
        };
        let pending = std::mem::take(&mut sketch.texts);
        for text in pending {
            let Some(values) = guess.get(&text.id) else {
                sketch.texts.push(text);
                continue;
            };
            let Expr::List(values) = values else {
                return Err(syntax("the initial guess of a text"));
            };
            let values: Vec<f64> = values
                .iter()
                .map(|v| {
                    v.number()
                        .ok_or_else(|| syntax("a number of the initial guess of a text"))
                })
                .collect::<Result<_, _>>()?;
            let [x, y, dx, dy, h]: [f64; TEXT_GUESS_VALUES] = values
                .try_into()
                .map_err(|_| syntax("the five numbers of the initial guess of a text"))?;
            let Some(direction) = pm_numerics::Vec2::new(dx, dy).normalized() else {
                return Err(unsupported("skText without a direction"));
            };
            let (x, y, h) = (x * MM_PER_METRE, y * MM_PER_METRE, h * MM_PER_METRE);
            let up = (-direction.y * h, direction.x * h);
            let content = TextContent::set(&text.text, &text.font, fonts).map_err(|error| match error {
                FontError::Missing(font) => unsupported(&format!("skText with the missing font {font}")),
                FontError::Unsupported(what) => unsupported(&format!("skText with a font of {what}")),
                FontError::Malformed(table) => unsupported(&format!("skText with a malformed font ({table})")),
                FontError::RightToLeft(_) => unsupported("skText right to left"),
                FontError::TooLarge => unsupported("skText with a font file beyond the limit"),
                FontError::TooComplex => unsupported("skText of too many pieces"),
                FontError::Taken(_) => unreachable!("only adding a font finds its name taken"),
            })?;
            let origin = sketch.point((x, y));
            let top = sketch.point((x + up.0, y + up.1));
            sketch.entities.push((text.id.clone(), sketch.edits.len()));
            sketch.placed_texts.push(text.id);
            sketch.edits.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Text(TextEntity {
                    origin,
                    top,
                    content: Arc::new(content),
                }),
                construction: false,
            });
        }
        super::elliptical_arc::place_elliptical_arcs(sketch, guess)?;
        Ok(Ok(()))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::Vec3;
    use pm_sketch::{EntityGeometry, Sketch, stroke_name};

    use super::super::tests::{ALL_REGIONS, NoBugs, extrude, program, translate, volumes};
    use super::super::{FeatureScriptTranslator, Translation, TranslationError};
    use super::stroke_id;

    /// A sketch `F0` on Top with a text `E0` of `text` in the sample font and the statements `guess`.
    fn text_sketch(text: &str, guess: &str) -> String {
        format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skText(sketch, \"E0\", {{ \"text\": \"{text}\", \"fontName\": \"Sample.ttf\"}});\n\
             {guess}\nskSolve(sketch);"
        )
    }

    /// The sketch of the last sketch feature of a translation.
    fn last_sketch(translation: &Translation) -> Sketch {
        translation
            .part
            .current()
            .sketches()
            .last()
            .expect("a sketch")
            .sketch
            .clone()
    }

    /// The origin and the top of the one text of a sketch.
    fn placement(sketch: &Sketch) -> (Vec3, Vec3) {
        let (_, text) = sketch.entities().next().expect("the text");
        let EntityGeometry::Text(t) = &text.geometry else {
            panic!("a text");
        };
        (sketch.point(t.origin).position, sketch.point(t.top).position)
    }

    #[test]
    fn a_text_lies_where_the_initial_guess_puts_it() {
        // The start of the baseline at (1, 2) mm, the baseline along x, a height of 7.2 mm: an em of 10 mm.
        let statements = text_sketch(
            "A",
            "const initialGuessF0 = {\"E0\": [0.001, 0.002, 1, 0, 0.0072]};\nskSetInitialGuess(sketch, initialGuessF0);",
        );
        let translation = translate(&format!("{statements}\n{}", extrude("F1", ALL_REGIONS, 2.0))).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let (origin, top) = placement(&last_sketch(&translation));
        assert!(origin.dist(Vec3::new(1.0, 2.0, 0.0)) < 1e-12 && top.dist(Vec3::new(1.0, 9.2, 0.0)) < 1e-12);
        // The square of 500 × 700 units at an em of 10 mm, 2 mm deep.
        let got = volumes(&translation);
        assert_eq!(got.len(), 1);
        assert!((got[0] - 5.0 * 7.0 * 2.0).abs() < 1e-9, "{got:?}");
    }

    #[test]
    fn a_turned_text_stands_on_its_baseline_and_its_strokes_have_the_ids_of_cadfs() {
        let statements = text_sketch("A\\nA", "skSetInitialGuess(sketch, {\"E0\": [0, 0, 0, 1, 0.0072]});");
        let translation = translate(&statements).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let sketch = last_sketch(&translation);
        // The baseline along +y: up along −x.
        let (origin, top) = placement(&sketch);
        assert!(origin.dist(Vec3::ZERO) < 1e-12 && top.dist(Vec3::new(-7.2, 0.0, 0.0)) < 1e-12);
        let (id, text) = sketch.entities().next().expect("the text");
        let EntityGeometry::Text(t) = &text.geometry else {
            panic!("a text");
        };
        assert_eq!(t.content.text(), "A\nA", "the escaped line feed of the program");
        assert_eq!(sketch.entity_curves(id).expect("valid").len(), 8);
        assert_eq!(stroke_id("E0", 7), "E0.sketch_text.stroke-7");
        assert!(
            sketch
                .named_curve(&stroke_name(&text.name, 7))
                .expect("valid")
                .is_some()
        );
    }

    #[test]
    fn a_text_without_an_initial_guess_or_its_font_is_unsupported() {
        let without = translate(&text_sketch("A", ""));
        assert!(matches!(without, Err(TranslationError::Unsupported(r)) if r == "skText without an initial guess"));
        let guessed = text_sketch("A", "skSetInitialGuess(sketch, {\"E0\": [0, 0, 1, 0, 0.0072]});");
        let translator = FeatureScriptTranslator {
            fonts: &pm_font::NoFonts,
        };
        let missing = translator.translate(&program(&guessed), Arc::new(NoBugs), &mut |_| {});
        assert!(
            matches!(missing, Err(TranslationError::Unsupported(r)) if r == "skText with the missing font Sample.ttf")
        );
        let unknown = translate(&text_sketch("A\", \"bold\": \"yes", ""));
        assert!(matches!(unknown, Err(TranslationError::Unsupported(r)) if r == "skText bold"));
    }
}
