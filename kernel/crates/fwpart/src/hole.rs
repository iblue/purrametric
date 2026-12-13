//! The translation of the old hole (`hole`) into a Hole of the kernel: the holes at the points of a sketch, with the
//! measures the old regeneration drilled, a standard size given by the diameters of the old table of that size.
//!
//! | Old field | The Hole |
//! |---|---|
//! | `sketch` | the locations: the points of the points of the sketch that are no construction geometry |
//! | `kind` `simple`, `cbore`, `csk` | the head: none, a counterbore, a countersink |
//! | `standard` `iso` with `size` and `fit` | the diameters of the old table of that size ([`ISO_SIZES`]): the bore by the fit, the head of the kind; without `standard`, the fields below |
//! | `diameter` | the diameter of the bore |
//! | `cboreDiameter`, `cboreDepth` | the counterbore |
//! | `cskDiameter`, `cskAngle` | the countersink, its angle in degrees, 90 where it is missing |
//! | `end` `blind` (or missing) with `depth`, `through` | blind to the depth, through all |
//! | `tip` | the drill point of a blind hole, the standard one of 118°; `false` a flat bottom, a point of a half turn |
//! | `flip` | the side the holes run to: against the old normal of the sketch, along it with `flip` |
//!
//! The holes start at the sketch ([`HoleStart::Sketch`]), as the old ones were measured from the plane of the sketch,
//! and cut every solid. A field the kind or the end does not take (a counterbore of a simple hole, the depth of a hole
//! through all, the size and the fit without a standard) is judged and does nothing, as in the old regeneration; a fit the kind does not take is the normal one.
//! The old tool began one millimetre behind the plane of the sketch, so that its cut opened cleanly on a face the
//! sketch lay on; where material lies within that millimetre behind the plane, the old hole cut it and this one does
//! not. A number given by an expression follows it where the kernel has the number (the diameter, the depth and the
//! measures of the head of a hole without a standard, the depth of every blind hole).

use pm_expression::NumberKind;
use pm_features::{
    Feature, FeatureParameter, HoleEnd, HoleFeature, HoleHead, HoleShape, HoleStart, STANDARD_DRILL_POINT_ANGLE,
};
use pm_naming::{Reference, Token};
use pm_sketch::{EntityGeometry, SketchObject, SketchSpace};
use std::f64::consts::PI;

use super::document::{OldFeature, OldNumber};
use super::solids::against;
use super::{Builder, Step, reference, unsupported};
use crate::TranslationError;

/// The full angle of an old countersink that gives none, in degrees: the old default, that of the heads of the
/// countersunk screws.
const DEFAULT_COUNTERSINK_DEGREES: f64 = 90.0;

/// The diameters of an old standard size, in mm, as the old table gives them.
struct IsoSize {
    /// The designation, e.g. `M5`.
    size: &'static str,
    /// The bore of the fit `tap`: the tap drill.
    tap: f64,
    /// The bore of the fit `close`.
    close: f64,
    /// The bore of the fit `normal`.
    normal: f64,
    /// The bore of the fit `loose`.
    loose: f64,
    /// The diameter of the counterbore.
    counterbore: f64,
    /// The depth of the counterbore.
    counterbore_depth: f64,
    /// The diameter of the countersink, whose angle is 90°.
    countersink: f64,
}

/// The old size `size` of the diameters `d`: tap, close, normal, loose, counterbore, its depth, countersink.
const fn iso(size: &'static str, d: [f64; 7]) -> IsoSize {
    IsoSize {
        size,
        tap: d[0],
        close: d[1],
        normal: d[2],
        loose: d[3],
        counterbore: d[4],
        counterbore_depth: d[5],
        countersink: d[6],
    }
}

/// The old table of the ISO metric sizes, as the earlier application drilled them: the tap drills of the coarse
/// threads, the clearance holes after ISO 273 (fine, medium and coarse series as `close`, `normal` and `loose`), the
/// counterbores of socket head cap screws (ISO 4762) and countersinks of its own rule (twice the size and 0.4 mm, 4.4
/// and 5.5 for M2 and M2.5), which are narrower than those of DIN 74 form F.
const ISO_SIZES: [IsoSize; 12] = [
    iso("M2", [1.6, 2.2, 2.4, 2.6, 4.3, 2.3, 4.4]),
    iso("M2.5", [2.05, 2.7, 2.9, 3.1, 5.0, 2.8, 5.5]),
    iso("M3", [2.5, 3.2, 3.4, 3.6, 6.5, 3.4, 6.5]),
    iso("M4", [3.3, 4.3, 4.5, 4.8, 8.0, 4.4, 8.6]),
    iso("M5", [4.2, 5.3, 5.5, 5.8, 10.0, 5.4, 10.4]),
    iso("M6", [5.0, 6.4, 6.6, 7.0, 11.0, 6.4, 12.4]),
    iso("M8", [6.8, 8.4, 9.0, 10.0, 15.0, 8.6, 16.4]),
    iso("M10", [8.5, 10.5, 11.0, 12.0, 18.0, 10.6, 20.4]),
    iso("M12", [10.2, 13.0, 13.5, 14.5, 20.0, 12.6, 24.4]),
    iso("M16", [14.0, 17.0, 17.5, 18.5, 26.0, 16.6, 32.4]),
    iso("M20", [17.5, 21.0, 22.0, 24.0, 33.0, 20.6, 40.4]),
    iso("M24", [21.0, 25.0, 26.0, 28.0, 40.0, 24.8, 48.4]),
];

/// The head of an old hole by its `kind`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum OldKind {
    /// `simple`: no head.
    Simple,
    /// `cbore`: a counterbore.
    Counterbore,
    /// `csk`: a countersink.
    Countersink,
}

/// The shape of an old hole and the drivers of its numbers: the measures the old regeneration drilled.
struct OldShape {
    /// The shape of the Hole.
    shape: HoleShape,
    /// The numbers that follow expressions.
    drivers: Vec<Option<(FeatureParameter, pm_expression::Expression)>>,
}

impl Builder {
    /// An old `hole` as a Hole of the kernel, by the table of the module.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a kind, a standard, a size or an end the old format does not have; those
    /// of reading a number; [`TranslationError::Unresolved`] for a sketch the old part does not have, a 3D sketch and a sketch
    /// without points, which the old regeneration failed.
    pub(super) fn hole(&mut self, f: &OldFeature<'_>) -> Step {
        let kind = match f.text("kind").unwrap_or("simple") {
            "simple" => OldKind::Simple,
            "cbore" => OldKind::Counterbore,
            "csk" => OldKind::Countersink,
            other => return Err(unsupported(format!("a hole of the kind {other}"))),
        };
        let values = self.part.variable_values();
        let blind = match f.text("end").unwrap_or("blind") {
            "blind" => true,
            "through" => false,
            other => return Err(unsupported(format!("a hole that ends {other}"))),
        };
        let mut old = match f.text("standard") {
            None => custom_shape(f, kind, values)?,
            Some("iso") => iso_shape(f, kind)?,
            Some(other) => return Err(unsupported(format!("the hole standard {other}"))),
        };
        // `tip` is read for every hole; a hole through all has no bottom it acts on.
        let tip = f.get("tip").and_then(serde_json::Value::as_bool) != Some(false);
        let end = if blind {
            let depth = f.driven_number("depth", 0.0, NumberKind::Length, values)?;
            old.drivers.push(depth.driver(FeatureParameter::HoleDepth));
            if !tip {
                old.shape.tip_angle = PI;
            }
            HoleEnd::Blind(depth.real())
        } else {
            // The old regeneration read the depth of a hole through all and did nothing with it.
            f.unused(&["depth"]);
            HoleEnd::ThroughAll
        };
        let sketch = self.old_sketch(f.text("sketch"))?.clone();
        if sketch.space == SketchSpace::Spatial {
            return Err(TranslationError::Unresolved(
                "a hole at the points of a 3D sketch".into(),
            ));
        }
        let locations = self.hole_points(&sketch)?;
        // The old holes ran against the old normal of the sketch, along it with `flip`; the kernel's against its own
        // normal, along it with its flip.
        let old_axis = sketch.old.z() * if f.flag("flip") { 1.0 } else { -1.0 };
        let flip = !against(sketch.kernel.z(), old_axis);
        let scope = self.solids()?;
        let name = self.part.new_feature_name(Token::Hole);
        let mut feature = Feature::Hole(HoleFeature::new(
            name,
            locations,
            old.shape,
            HoleStart::Sketch,
            end,
            flip,
            scope,
            None,
        ));
        feature.set_drivers(old.drivers.into_iter().flatten().collect());
        Ok(self.add(feature))
    }

    /// The references to the points of the old sketch `sketch` that the old holes stood at: the points of its point
    /// entities that are no construction geometry.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] for a sketch that did not regenerate and one without such points.
    fn hole_points(&self, sketch: &super::sketch::OldSketch) -> Result<Vec<Reference>, TranslationError> {
        let entry = self
            .state()
            .sketch(&sketch.feature)
            .ok_or_else(|| TranslationError::Unresolved("a sketch that did not regenerate".into()))?;
        let mut points = Vec::new();
        for name in sketch.entities.values() {
            let Ok(SketchObject::Entity(e)) = entry.sketch.object(name) else {
                continue;
            };
            let entity = entry.sketch.entity(e);
            if let (false, EntityGeometry::Point(point)) = (entity.construction, &entity.geometry) {
                points.push(reference(self.state(), entry.sketch.point(point.point).name.clone())?);
            }
        }
        if points.is_empty() {
            return Err(TranslationError::Unresolved("a hole at a sketch without points".into()));
        }
        Ok(points)
    }
}

/// The shape of an old hole without a standard: its own measures, each following its expression.
///
/// # Errors
/// Those of reading a number.
fn custom_shape(
    f: &OldFeature<'_>,
    kind: OldKind,
    values: &pm_expression::VariableValues,
) -> Result<OldShape, TranslationError> {
    // The old regeneration read the size and the fit for a standard only.
    f.unused(&["size", "fit"]);
    let number = |key: &str, default: f64, kind: NumberKind| f.driven_number(key, default, kind, values);
    let diameter = number("diameter", 0.0, NumberKind::Length)?;
    let mut drivers = vec![diameter.driver(FeatureParameter::HoleDiameter)];
    let mut measure = |n: OldNumber, parameter: FeatureParameter| {
        drivers.push(n.driver(parameter));
        n.real()
    };
    let counterbore = (
        number("cboreDiameter", 0.0, NumberKind::Length)?,
        number("cboreDepth", 0.0, NumberKind::Length)?,
    );
    let countersink = (
        number("cskDiameter", 0.0, NumberKind::Length)?,
        number("cskAngle", DEFAULT_COUNTERSINK_DEGREES, NumberKind::Angle)?,
    );
    // The fields of the other heads are read above and do nothing, as in the old regeneration.
    let head = match kind {
        OldKind::Simple => HoleHead::Plain,
        OldKind::Counterbore => HoleHead::Counterbore {
            diameter: measure(counterbore.0, FeatureParameter::HeadDiameter),
            depth: measure(counterbore.1, FeatureParameter::HeadDepth),
        },
        OldKind::Countersink => HoleHead::Countersink {
            diameter: measure(countersink.0, FeatureParameter::HeadDiameter),
            angle: measure(countersink.1, FeatureParameter::HeadAngle),
        },
    };
    Ok(OldShape {
        shape: HoleShape {
            diameter: diameter.real(),
            head,
            tip_angle: STANDARD_DRILL_POINT_ANGLE,
        },
        drivers,
    })
}

/// The shape of an old hole of the standard `iso`: the diameters of the old table for its `size` and `fit`; a fit the
/// kind does not take (`tap` for a hole with a head, a missing or unknown one) is `normal`. The fields of the measures
/// of a hole without a standard are judged and do nothing, as in the old regeneration, which replaced them by the
/// table.
///
/// # Errors
/// [`TranslationError::Unsupported`] for a size the old table does not have (the old regeneration failed the hole).
fn iso_shape(f: &OldFeature<'_>, kind: OldKind) -> Result<OldShape, TranslationError> {
    let size = f.text("size").unwrap_or_default();
    let row = ISO_SIZES
        .iter()
        .find(|row| row.size == size)
        .ok_or_else(|| unsupported(format!("the ISO hole size {size:?}")))?;
    // The old regeneration replaced the measures of a hole without a standard by those of the table.
    f.unused(&["diameter", "cboreDiameter", "cboreDepth", "cskDiameter", "cskAngle"]);
    let diameter = match (f.text("fit"), kind) {
        (Some("tap"), OldKind::Simple) => row.tap,
        (Some("close"), _) => row.close,
        (Some("loose"), _) => row.loose,
        _ => row.normal,
    };
    let head = match kind {
        OldKind::Simple => HoleHead::Plain,
        OldKind::Counterbore => HoleHead::Counterbore {
            diameter: row.counterbore,
            depth: row.counterbore_depth,
        },
        OldKind::Countersink => HoleHead::Countersink {
            diameter: row.countersink,
            angle: DEFAULT_COUNTERSINK_DEGREES.to_radians(),
        },
    };
    Ok(OldShape {
        shape: HoleShape {
            diameter,
            head,
            tip_angle: STANDARD_DRILL_POINT_ANGLE,
        },
        drivers: Vec::new(),
    })
}

#[cfg(test)]
mod tests;
