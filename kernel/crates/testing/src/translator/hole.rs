//! The translation of Onshape's `hole` into the kernel's hole feature: the shape, the start and the end of the holes,
//! their points and scope, and the thread of a tapped hole from the table the program names.
//!
//! Onshape's hole dialog writes many parameters into the program whatever the hole is: the measures of a thread and
//! of the last body of a blind hole, the depth of a blind hole through all, the measures of the other styles. They act
//! only where the style, the end or the table makes them act, and are read only there. Every key and every value that
//! acts is known; any other key or value is unsupported, with its own reason.

use pm_features::{
    Feature, FeatureError, FeatureFailure, HoleEnd, HoleFeature, HoleHead, HoleMeasure, HoleShape, HoleStart,
    ParameterError, STANDARD_DRILL_POINT_ANGLE, Thread, ThreadDesignation, ThreadExtent, ThreadStandard,
};
use pm_naming::{Reference, Token};

use super::{
    Builder, FaceCriterion, FaceRule, Step, TranslationError, describe, kind_of, query_error, reference, syntax,
    unsupported,
};
use crate::featurescript::Expr;

/// Millimetres per inch, the unit of the pitch of an inch thread given in threads per inch (`20 tpi`): a unit
/// conversion, exact by the definition of the inch.
const MILLIMETRES_PER_INCH: f64 = 25.4;

/// One percent, the unit of the engagement of a thread (`75%`): a unit conversion.
const PERCENT: f64 = 0.01;

impl Builder<'_> {
    /// The holes `hole` of the program as one hole feature, as Onshape's `hole` defines its parameters:
    ///
    /// - `locations`: points of sketches (`sQuery(…, VERTEX, …)`, [`Builder::sketch_point_name`]); `scope`: the bodies
    ///   the holes are cut into ([`Builder::queried_bodies`]).
    /// - `style`: `SIMPLE` a plain bore, `C_BORE` a counterbore of `cBoreDiameter` and `cBoreDepth`, `C_SINK` a
    ///   countersink of `cSinkDiameter` and the full angle `cSinkAngle`; `holeDiameter` the bore.
    /// - `endStyle`: `BLIND` to `holeDepth` at the shoulder of the drill point, `THROUGH` through all; the drill point
    ///   has the full angle `tipAngle` or else [`STANDARD_DRILL_POINT_ANGLE`], Onshape's default, which the library's
    ///   references show as cones of a half angle of 59°.
    /// - The start: `startStyle` `PART` or `SKETCH`, or in the older programs `startFromSketch`; at the part where
    ///   neither is given.
    /// - `oppositeDirection` turns the holes to run along the normal of their sketches, the kernel's `flip`.
    /// - The thread of a tapped hole ([`hole_thread`]).
    ///
    /// The defaults of the dialog that do not act are read nowhere: `tapClearance`, `showTappedDepth` and
    /// `standardBlindInLast` (a table for `BLIND_IN_LAST`, which the translation does not support), and the thread's
    /// `majorDiameter`, `tappedDepth` and `isTappedThrough` of a hole that is not tapped. Measured on the library: of
    /// the 1073 holes of 616 parts, 825 write `tappedDepth` and `tapClearance`, 545 `majorDiameter`, but 90 are tapped.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a parameter or a value the kernel does not have, each with its own
    /// reason, and for a tapped hole whose table lacks what the thread needs; [`TranslationError::Syntax`] for a
    /// missing measure; those of the queries of its points and its scope.
    pub(super) fn hole(&mut self, args: &[Expr]) -> Step {
        (self.started)(self.part.features().len());
        let (id, _) = args
            .get(1)
            .and_then(Expr::feature_id)
            .ok_or_else(|| syntax("the id of a hole"))?;
        let map = args.get(2).ok_or_else(|| syntax("the parameters of a hole"))?;
        let Expr::Map(entries) = map else {
            return Err(syntax("the parameters of a hole"));
        };
        for (key, value) in entries {
            let supported = match key.as_str() {
                "locations"
                | "scope"
                | "holeDiameter"
                | "holeDepth"
                | "cBoreDiameter"
                | "cBoreDepth"
                | "cSinkDiameter"
                | "cSinkAngle"
                | "tipAngle"
                | "standardTappedOrClearance"
                | "majorDiameter"
                | "tappedDepth"
                | "tapClearance"
                | "showTappedDepth"
                | "standardBlindInLast" => true,
                "style" => matches!(
                    value,
                    Expr::Name(n) if n.ends_with(".SIMPLE") || n.ends_with(".C_BORE") || n.ends_with(".C_SINK")
                ),
                "endStyle" => matches!(value, Expr::Name(n) if n.ends_with(".BLIND") || n.ends_with(".THROUGH")),
                "startStyle" => matches!(value, Expr::Name(n) if n.ends_with(".PART") || n.ends_with(".SKETCH")),
                "oppositeDirection" | "startFromSketch" | "isTappedThrough" => matches!(value, Expr::Bool(_)),
                _ => false,
            };
            if !supported {
                return Err(unsupported(&format!("hole {key} {}", describe(value))));
            }
        }
        let ends = |key: &str, suffix: &str| matches!(map.get(key), Some(Expr::Name(n)) if n.ends_with(suffix));
        let flag = |key: &str| map.get(key) == Some(&Expr::Bool(true));
        let length = |key: &str| {
            map.get(key)
                .and_then(Expr::number)
                .ok_or_else(|| syntax(&format!("the {key} of a hole")))
        };
        let angle = |key: &str| {
            map.get(key)
                .and_then(Expr::angle)
                .ok_or_else(|| syntax(&format!("the {key} of a hole")))
        };
        let head = if ends("style", ".C_BORE") {
            HoleHead::Counterbore {
                diameter: length("cBoreDiameter")?,
                depth: length("cBoreDepth")?,
            }
        } else if ends("style", ".C_SINK") {
            HoleHead::Countersink {
                diameter: length("cSinkDiameter")?,
                angle: angle("cSinkAngle")?,
            }
        } else if ends("style", ".SIMPLE") {
            HoleHead::Plain
        } else {
            return Err(syntax("the style of a hole"));
        };
        let shape = HoleShape {
            diameter: length("holeDiameter")?,
            head,
            tip_angle: match map.get("tipAngle") {
                Some(_) => angle("tipAngle")?,
                None => STANDARD_DRILL_POINT_ANGLE,
            },
        };
        let end = if ends("endStyle", ".BLIND") {
            HoleEnd::Blind(length("holeDepth")?)
        } else if ends("endStyle", ".THROUGH") {
            HoleEnd::ThroughAll
        } else {
            return Err(syntax("the end of a hole"));
        };
        // The older programs write `startFromSketch`, the later `startStyle`; no program of the library writes both.
        let start = match (map.get("startStyle"), flag("startFromSketch")) {
            (Some(_), true) if ends("startStyle", ".PART") => {
                return Err(unsupported("hole startFromSketch with startStyle PART"));
            }
            (Some(_), _) if ends("startStyle", ".SKETCH") => HoleStart::Sketch,
            (None, true) => HoleStart::Sketch,
            (Some(_), _) | (None, false) => HoleStart::Part,
        };
        let thread = hole_thread(map)?;
        let locations = self.hole_locations(map.get("locations").ok_or_else(|| syntax("the locations of a hole"))?)?;
        let scope = self.hole_scope(map.get("scope").ok_or_else(|| syntax("the scope of a hole"))?)?;
        let name = self.part.new_feature_name(Token::Hole);
        self.features.insert(id.to_string(), name.clone());
        let points = locations.iter().map(|r| r.name().clone()).collect();
        self.hole_points.insert(id.to_string(), points);
        let feature = HoleFeature::new(
            name,
            locations,
            shape,
            start,
            end,
            flag("oppositeDirection"),
            scope,
            thread,
        );
        let at = self.part.insert(Feature::Hole(feature));
        match self.part.regenerate(at) {
            Err(FeatureFailure {
                error: FeatureError::Parameter(error),
                ..
            }) if degenerate_head(&error) => Err(unsupported(
                "hole head not wider than the bore or not shallower than the hole",
            )),
            other => Ok(other),
        }
    }

    /// The references to the points of sketches `qUnion([sQuery(…, VERTEX, …), …])` names, double points once. A point
    /// the program does not have names nothing ([`Builder::names_what_is_absent`]), as Onshape evaluates it.
    ///
    /// Measured on the library: 00906063 names two points its sketch no longer has besides the two it has, and its
    /// reference has two holes; 00361061 names 19 points of a pattern of which the program has 12, and its reference
    /// has the holes of those.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for anything but a union; [`TranslationError::Unsupported`] for a query of
    /// another kind than a point of a sketch; [`TranslationError::Query`] for a point no sketch has, or a union of
    /// none.
    fn hole_locations(&self, locations: &Expr) -> Result<Vec<Reference>, TranslationError> {
        let queries = union_items(locations).ok_or_else(|| syntax("a union of the locations of a hole"))?;
        let mut names = Vec::with_capacity(queries.len());
        for query in queries {
            let vertex = |args: &[Expr]| matches!(args.get(1), Some(Expr::Name(k)) if k == "VERTEX");
            if !matches!(query, Expr::Call(f, args) if f == "sQuery" && vertex(args)) {
                return Err(unsupported(&format!("hole location {}", describe(query))));
            }
            if self.names_what_is_absent(query) {
                continue;
            }
            let name = self.sketch_point_name(query)?;
            if !names.contains(&name) {
                names.push(name);
            }
        }
        if names.is_empty() {
            return Err(query_error("a point of a hole", locations));
        }
        names.into_iter().map(|n| reference(self.state(), n)).collect()
    }

    /// The references to the bodies `qUnion([…])` of body queries names ([`Builder::queried_bodies`]), double bodies
    /// once. A query of a feature or of entities the program does not have names nothing
    /// ([`Builder::names_what_is_absent`]).
    ///
    /// Measured on the library: 00024259 names the body of a feature no statement creates beside the one it has, and
    /// 00812179 the body of an entity its sketch does not have beside the body of the entities it has.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] for anything but a union; those of [`Builder::queried_bodies`];
    /// [`TranslationError::Query`] for a union of none.
    fn hole_scope(&self, scope: &Expr) -> Result<Vec<Reference>, TranslationError> {
        let queries = union_items(scope).ok_or_else(|| syntax("a union of the scope of a hole"))?;
        let mut names = Vec::new();
        for query in queries {
            let bodies = match self.queried_bodies(query) {
                Err(TranslationError::Query(_)) if self.names_what_is_absent(query) => Vec::new(),
                other => other?,
            };
            for name in bodies {
                if !names.contains(&name) {
                    names.push(name);
                }
            }
        }
        if names.is_empty() {
            return Err(query_error("a body of the scope of a hole", scope));
        }
        names.into_iter().map(|n| reference(self.state(), n)).collect()
    }
}

impl Builder<'_> {
    /// The criterion of the faces a face query into the hole `id` of the program names: the `SWEPT_FACE` of the line
    /// `core_line_2` of the profile of its instance `instance` (`F3.hole-0.opRevolve`), the bore, is the face `Bore`
    /// from the point of that instance.
    ///
    /// Onshape builds a hole as a revolve per instance of a profile sketch of its own, `F3.hole-0.sketch`, and names
    /// the faces by the lines of that profile. Measured on the library: the swept edge of `core_line_2` and
    /// `core_line_3` is the rim of the bore at the start of the hole (00404709: a chamfer of 0.5 mm at the start of a
    /// blind bore of 10.3 mm; 00272469: a round of 1.27 mm at the start of a bore of 2.54 mm), so `core_line_2` sweeps
    /// the bore and `core_line_3` the cap at its start. 00477336 tells the pieces of a split cap by the bores of the
    /// two instances of a hole and builds right so.
    ///
    /// Decision: the instance `hole-N` is the point number N in the order of the locations, as Onshape makes one
    /// instance per location, and as the kernel names an instance by its points. No part of the library the
    /// translation reaches tells the order: each of its queries names an instance of a hole of one point, or every
    /// instance of its hole in one union (00395263, 00477336). The other lines of the profile (`core_line_1`,
    /// `cbore_start_line_N`, `csink_start_line_N`) are unsupported: no part of the library tells their faces.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for another query or line; [`TranslationError::Query`] for a hole or an
    /// instance the program does not have.
    pub(super) fn hole_face(&self, id: &str, instance: usize, query: &Expr) -> Result<FaceCriterion, TranslationError> {
        let Expr::Call(_, args) = query else {
            return Err(query_error("a face query", query));
        };
        let refused = || unsupported(&format!("face query of a hole {}", describe(query)));
        if kind_of(args) != Some("SWEPT_FACE") {
            return Err(refused());
        }
        let lines = hole_profile_lines(args.get(3)).ok_or_else(|| query_error("the lines of a hole", query))?;
        let [(line_instance, line)] = lines[..] else {
            return Err(refused());
        };
        if line_instance != instance || line != BORE_LINE {
            return Err(refused());
        }
        let point = self
            .hole_points
            .get(id)
            .and_then(|points| points.get(instance))
            .ok_or_else(|| query_error("an instance of a hole", query))?;
        Ok(FaceCriterion {
            creators: self.creators(id)?,
            roles: &[Token::Bore],
            entities: vec![point.clone()],
            rule: FaceRule::Each,
            scope: Vec::new(),
        })
    }
}

/// The line of the profile of a plain hole that Onshape sweeps into the bore (see [`Builder::hole_face`]).
const BORE_LINE: &str = "core_line_2";

/// The number of the instance of a hole an operation of it names, `hole-N.opRevolve` or `hole-N.boolean.opBoolean`;
/// none for an operation of another feature.
pub(super) fn hole_instance(op: &str) -> Option<usize> {
    let rest = op.strip_prefix("hole-")?;
    let (number, _) = rest.split_once('.')?;
    number.parse().ok()
}

/// The lines of the profiles of holes the disambiguation `data` names (`OSD([sQuery(id + "F3.hole-0.sketch.wireOp",
/// EDGE, "core_line_2")])`), each with its instance; none if it names anything else.
fn hole_profile_lines(data: Option<&Expr>) -> Option<Vec<(usize, &str)>> {
    let Some(Expr::List(sets)) = data?.get("disambiguationData") else {
        return None;
    };
    let mut lines = Vec::new();
    for set in sets {
        let Expr::Call(osd, args) = set else {
            return None;
        };
        let [Expr::List(queries)] = args.as_slice() else {
            return None;
        };
        if osd != "OSD" {
            return None;
        }
        for q in queries {
            let Expr::Call(f, a) = q else {
                return None;
            };
            let (Some((_, op)), Some(Expr::String(line))) = (a.first().and_then(Expr::feature_id), a.get(2)) else {
                return None;
            };
            if f != "sQuery" || !op.ends_with(".sketch.wireOp") {
                return None;
            }
            lines.push((hole_instance(op)?, line.as_str()));
        }
    }
    Some(lines)
}

/// The items of `qUnion([…])`; none for any other expression.
fn union_items(union: &Expr) -> Option<&[Expr]> {
    match union {
        Expr::Call(f, args) if f == "qUnion" => match args.as_slice() {
            [Expr::List(items)] => Some(items),
            _ => None,
        },
        _ => None,
    }
}

/// True if `error` refuses the head of a hole for being as wide as the bore, without depth, or as deep as the hole or
/// deeper: a head without a shoulder or without a bore below it.
///
/// Decision: such a hole is unsupported, not failed. The kernel refuses these heads on purpose
/// ([`HoleFeature::check`]), so that every face of the tool has its role; Onshape builds them, as a bore of the head's
/// width or a cone through the part. Measured on the library: 00687354 (a counterbore of the bore's diameter, 0 deep),
/// 00764218 (a counterbore of the bore's diameter and the hole's depth) and 00184824 (a countersink 2.5 deep through a
/// wall of 2 mm); their references have the holes. Rejected: translating them as a plain bore, which builds the shape
/// of the first two but not the third, and gives the faces of the head other roles than Onshape's.
fn degenerate_head(error: &ParameterError) -> bool {
    matches!(
        error,
        ParameterError::HeadNotWiderThanBore { .. }
            | ParameterError::HeadTooDeep { .. }
            | ParameterError::HoleMeasureNotPositive {
                measure: HoleMeasure::HeadDepth,
                ..
            }
    )
}

/// The thread of the hole of the parameters `map`: none unless `standardTappedOrClearance` is a table
/// (`lookupTablePath`) of the type `Tapped`; a hole from a table of the type `Clearance` or `Drilled` has none. A
/// tapped hole has the thread of `majorDiameter` and the pitch of the table (`0.7 mm`, or `20 tpi` threads per inch),
/// over the whole bore with `isTappedThrough` and else to `tappedDepth`, designated by the `standard` (`ISO` or
/// `ANSI`), the `size` and the `engagement` (`75%`) of the table.
///
/// The thread is no geometry: the references have only the bore of the tap drill (e.g. library part 00749228, M4 with
/// a bore of 3.3 mm).
///
/// Decision: a tapped hole whose program lacks `majorDiameter`, or `tappedDepth` where the thread does not run through,
/// is unsupported, not translated without its thread: the value is the default of a version of the dialog that the
/// program does not tell. Measured on the library: 9 of the 90 tapped holes, 2 without the major diameter (parts
/// 00077564, 00282746) and 8 blind ones without the depth (00168169 five times, 00077564, 00096979, 00170898).
///
/// # Errors
/// [`TranslationError::Unsupported`] for another table, type, standard or pitch, and for a tapped hole without the
/// values above; [`TranslationError::Syntax`] for a value that is not what its key holds.
fn hole_thread(map: &Expr) -> Result<Option<Thread>, TranslationError> {
    let Some(table) = map.get("standardTappedOrClearance") else {
        return Ok(None);
    };
    let entries = match table {
        Expr::Call(f, args) if f == "lookupTablePath" => match args.as_slice() {
            [entries @ Expr::Map(_)] => entries,
            _ => return Err(syntax("the entries of a table of a hole")),
        },
        other => {
            return Err(unsupported(&format!(
                "hole standardTappedOrClearance {}",
                describe(other)
            )));
        }
    };
    let text = |key: &str| match entries.get(key) {
        Some(Expr::String(s)) => Ok(Some(s.as_str())),
        None => Ok(None),
        Some(_) => Err(syntax(&format!("the {key} of a table of a hole"))),
    };
    match text("type")? {
        Some("Tapped") => {}
        Some("Clearance" | "Drilled") => return Ok(None),
        Some(other) => return Err(unsupported(&format!("hole table type {other}"))),
        None => return Err(syntax("the type of a table of a hole")),
    }
    let standard = match text("standard")? {
        Some("ISO") => ThreadStandard::Iso,
        Some("ANSI") => ThreadStandard::Ansi,
        Some(other) => return Err(unsupported(&format!("hole thread standard {other}"))),
        None => return Err(syntax("the standard of a table of a hole")),
    };
    let size = text("size")?.ok_or_else(|| syntax("the size of a table of a hole"))?;
    let pitch = thread_pitch(text("pitch")?.ok_or_else(|| syntax("the pitch of a table of a hole"))?)?;
    let engagement = text("engagement")?.map(thread_engagement).transpose()?;
    let length = |key: &str| match map.get(key) {
        None => Err(unsupported(&format!("hole thread without {key}"))),
        Some(value) => value.number().ok_or_else(|| syntax(&format!("the {key} of a hole"))),
    };
    let extent = if map.get("isTappedThrough") == Some(&Expr::Bool(true)) {
        ThreadExtent::Full
    } else {
        ThreadExtent::Depth(length("tappedDepth")?)
    };
    Ok(Some(Thread {
        major_diameter: length("majorDiameter")?,
        pitch,
        extent,
        designation: Some(ThreadDesignation {
            standard,
            size: size.to_string(),
            engagement,
        }),
    }))
}

/// The pitch in mm of the `pitch` of a thread table: `0.7 mm`, or `20 tpi` (threads per inch, 25.4 mm / 20).
///
/// # Errors
/// [`TranslationError::Unsupported`] for another unit; [`TranslationError::Syntax`] for a number that does not read.
fn thread_pitch(pitch: &str) -> Result<f64, TranslationError> {
    let (number, unit) = pitch
        .split_once(' ')
        .ok_or_else(|| syntax("a number and a unit in the pitch of a thread"))?;
    let value: f64 = number
        .parse()
        .map_err(|_| syntax("a number in the pitch of a thread"))?;
    match unit {
        "mm" => Ok(value),
        "tpi" => Ok(MILLIMETRES_PER_INCH / value),
        _ => Err(unsupported(&format!("hole thread pitch in {unit}"))),
    }
}

/// The share of the `engagement` of a thread table: `75%` is 0.75.
///
/// # Errors
/// [`TranslationError::Syntax`] for anything but a number with `%`.
fn thread_engagement(engagement: &str) -> Result<f64, TranslationError> {
    engagement
        .strip_suffix('%')
        .and_then(|n| n.trim().parse::<f64>().ok())
        .map(|n| n * PERCENT)
        .ok_or_else(|| syntax("a percentage in the engagement of a thread"))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_numerics::tan;

    use super::super::tests::{ALL_REGIONS, assert_volumes, extrude, extrude_query, on_cap, rectangle, translate};
    use super::*;

    /// The box 20 × 10 × 5 of the rectangle of the sketch `F0` on Top, extruded by `F1` up from Top.
    fn block() -> String {
        format!("{}\n{}", rectangle(""), extrude("F1", ALL_REGIONS, 5.0))
    }

    /// The volume of the box of [`block`].
    const BLOCK: f64 = 1000.0;

    /// The statements of a sketch `F2` on Top with the points `points`, each an id and its coordinates.
    fn points_on_top(points: &[(&str, &str)]) -> String {
        let entities: Vec<String> = points
            .iter()
            .map(|(e, at)| format!("skPoint(sketch, \"{e}\", {{\"position\": v({at}) * mm}});"))
            .collect();
        format!(
            "var sketch = newSketch(context, id + \"F2\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n{}\nskSolve(sketch);",
            entities.join("\n")
        )
    }

    /// The point `entity` of the sketch `F2`.
    fn point(entity: &str) -> String {
        format!("sQuery(id + \"F2.wireOp\", VERTEX, \"{entity}\")")
    }

    /// The body of the extrude `F1` from the rectangle of [`rectangle`].
    fn block_body() -> String {
        extrude_query("SWEPT_BODY", "BODY", &["E0", "E1", "E2", "E3"], "")
    }

    /// The hole `F9` at the points `locations` into the bodies `scope`, with the parameters `more`.
    fn hole(locations: &[String], scope: &[String], more: &str) -> String {
        format!(
            "hole(context, id + \"F9\", {{\"locations\" : qUnion([{}]), \"scope\" : qUnion([{}]){more}}});",
            locations.join(", "),
            scope.join(", ")
        )
    }

    /// A hole at the point `E5` at (5, 5) of a sketch on Top into the box, with the parameters `more`.
    fn hole_in_block(more: &str) -> String {
        format!(
            "{}\n{}\n{}",
            block(),
            points_on_top(&[("E5", "5, 5")]),
            hole(&[point("E5")], &[block_body()], more)
        )
    }

    /// The parameters of a hole of diameter 2 through all, plain, and `more`.
    const THROUGH: &str =
        ", \"style\" : HoleStyle.SIMPLE, \"endStyle\" : HoleEndStyle.THROUGH, \"holeDiameter\" : 2 * mm";

    /// The hole feature the translation of `statements` ends with, which must build.
    fn translated_hole(statements: &str) -> HoleFeature {
        let translation = translate(statements).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.err().map(|f| f.error)
        );
        match translation.part.features().last() {
            Some(Feature::Hole(hole)) => hole.clone(),
            other => panic!("the last feature is no hole: {other:?}"),
        }
    }

    #[test]
    fn a_hole_from_the_part_starts_where_its_axis_enters_the_body_whatever_plane_its_point_lies_on() {
        // The point lies on Top, the bottom of the box; the hole runs down against the normal of Top and starts at the
        // top of the box, where its axis coming from behind enters it.
        let translation = translate(&hole_in_block(THROUGH)).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        assert_volumes(&translation, &[BLOCK - PI * 5.0]);
        let feature = translated_hole(&hole_in_block(THROUGH));
        assert_eq!(feature.start(), HoleStart::Part);
        assert_eq!(feature.end(), HoleEnd::ThroughAll);
        assert!(!feature.flip());
        assert_eq!(feature.thread(), None);
        assert_eq!(
            *feature.shape(),
            HoleShape {
                diameter: 2.0,
                head: HoleHead::Plain,
                tip_angle: STANDARD_DRILL_POINT_ANGLE,
            }
        );
        // `startStyle` PART is the same start.
        let part = translated_hole(&hole_in_block(&format!(
            "{THROUGH}, \"startStyle\" : HoleStartStyle.PART"
        )));
        assert_eq!(part.start(), HoleStart::Part);
    }

    #[test]
    fn a_hole_from_the_sketch_starts_at_its_plane_and_turns_with_the_opposite_direction() {
        // From Top, against its normal, the box lies behind the sketch; along it, the hole goes through.
        for start in ["\"startFromSketch\" : true", "\"startStyle\" : HoleStartStyle.SKETCH"] {
            let behind = translate(&hole_in_block(&format!("{THROUGH}, {start}"))).expect("translated");
            let failure = behind.result.expect_err("the box lies behind the sketch");
            assert!(
                matches!(failure.error, FeatureError::Parameter(ParameterError::NothingRemoved)),
                "{start}: {:?}",
                failure.error
            );
            let along = format!("{THROUGH}, {start}, \"oppositeDirection\" : true");
            let translation = translate(&hole_in_block(&along)).expect("translated");
            assert!(translation.result.is_ok(), "{start}: {:?}", translation.result.err());
            assert_volumes(&translation, &[BLOCK - PI * 5.0]);
            let feature = translated_hole(&hole_in_block(&along));
            assert_eq!(feature.start(), HoleStart::Sketch);
            assert!(feature.flip());
        }
    }

    /// The volume of the drill point of a bore of radius `r`: a cone of the standard angle.
    fn drill_point(r: f64) -> f64 {
        PI * r * r * (r / tan(STANDARD_DRILL_POINT_ANGLE / 2.0)) / 3.0
    }

    #[test]
    fn the_style_and_the_end_give_the_head_and_the_depth_of_the_hole() {
        // From the top of the box down, each removed volume as cylinders and cones of the measures.
        let on_top = |more: &str| {
            format!(
                "{}\n{}",
                on_cap(
                    &block(),
                    false,
                    "skPoint(sketch, \"E5\", {\"position\": v(5, 5) * mm});"
                ),
                hole(
                    &[point("E5")],
                    &[block_body()],
                    &format!(", \"startFromSketch\" : true{more}")
                )
            )
        };
        let blind = ", \"endStyle\" : HoleEndStyle.BLIND, \"holeDepth\" : 3 * mm, \"holeDiameter\" : 2 * mm";
        let through = ", \"endStyle\" : HoleEndStyle.THROUGH, \"holeDepth\" : 3 * mm, \"holeDiameter\" : 2 * mm";
        let counterbore = ", \"style\" : HoleStyle.C_BORE, \"cBoreDiameter\" : 4 * mm, \"cBoreDepth\" : 1 * mm";
        let countersink = ", \"style\" : HoleStyle.C_SINK, \"cSinkDiameter\" : 4 * mm, \"cSinkAngle\" : 90 * degree";
        // The cone of the countersink from radius 2 down to 1 is 1 deep at 90°: a frustum.
        let frustum = PI / 3.0 * (4.0 + 2.0 + 1.0);
        for (more, removed, head, end) in [
            (
                format!(", \"style\" : HoleStyle.SIMPLE{blind}"),
                PI * 3.0 + drill_point(1.0),
                HoleHead::Plain,
                HoleEnd::Blind(3.0),
            ),
            (
                format!("{counterbore}{through}"),
                PI * 4.0 + PI * 4.0,
                HoleHead::Counterbore {
                    diameter: 4.0,
                    depth: 1.0,
                },
                HoleEnd::ThroughAll,
            ),
            (
                format!("{countersink}{blind}"),
                frustum + PI * 2.0 + drill_point(1.0),
                HoleHead::Countersink {
                    diameter: 4.0,
                    angle: PI / 2.0,
                },
                HoleEnd::Blind(3.0),
            ),
            // The measures of the other styles are the hidden defaults of the dialog.
            (
                format!(", \"style\" : HoleStyle.SIMPLE, \"cSinkDiameter\" : 4 * mm, \"cBoreDepth\" : 9 * mm{blind}"),
                PI * 3.0 + drill_point(1.0),
                HoleHead::Plain,
                HoleEnd::Blind(3.0),
            ),
        ] {
            let translation = translate(&on_top(&more)).expect("translated");
            assert!(translation.result.is_ok(), "{more}: {:?}", translation.result.err());
            assert_volumes(&translation, &[BLOCK - removed]);
            let feature = translated_hole(&on_top(&more));
            assert_eq!(feature.shape().head, head, "{more}");
            assert_eq!(feature.end(), end, "{more}");
        }
        let pointed = translated_hole(&on_top(&format!(
            ", \"style\" : HoleStyle.SIMPLE{blind}, \"tipAngle\" : 90 * degree"
        )));
        assert!((pointed.shape().tip_angle - PI / 2.0).abs() < 1e-15);
    }

    /// A tapped hole through the box from the table `table`, with the parameters `more`.
    fn tapped(table: &str, more: &str) -> String {
        hole_in_block(&format!(
            "{THROUGH}, \"standardTappedOrClearance\" : lookupTablePath({{ {table} }}), \"tapClearance\" : 3, \
             \"showTappedDepth\" : true, \"standardBlindInLast\" : lookupTablePath({{ \"type\" : \"Clearance\" }})\
             {more}"
        ))
    }

    #[test]
    fn only_a_hole_from_a_tapped_table_has_a_thread_of_its_pitch_and_extent() {
        let iso = "\"standard\" : \"ISO\", \"engagement\" : \"75%\", \"pitch\" : \"0.7 mm\", \"size\" : \"M4\", \
                   \"type\" : \"Tapped\"";
        let full = translated_hole(&tapped(
            iso,
            ", \"majorDiameter\" : 4 * mm, \"isTappedThrough\" : true, \"tappedDepth\" : 6 * mm",
        ));
        assert_eq!(
            full.thread(),
            Some(&Thread {
                major_diameter: 4.0,
                pitch: 0.7,
                extent: ThreadExtent::Full,
                designation: Some(ThreadDesignation {
                    standard: ThreadStandard::Iso,
                    size: "M4".to_string(),
                    engagement: Some(0.75),
                }),
            })
        );
        let ansi = "\"standard\" : \"ANSI\", \"engagement\" : \"75%\", \"pitch\" : \"20 tpi\", \"size\" : \"1/4\", \
                    \"type\" : \"Tapped\"";
        let deep = translated_hole(&tapped(
            ansi,
            ", \"majorDiameter\" : 6.35 * mm, \"tappedDepth\" : 3 * mm",
        ));
        let thread = deep.thread().expect("a thread");
        assert!((thread.pitch - 1.27).abs() < 1e-12);
        assert_eq!(thread.extent, ThreadExtent::Depth(3.0));
        assert_eq!(
            thread.designation.as_ref().map(|d| d.standard),
            Some(ThreadStandard::Ansi)
        );
        // Clearance and drilled holes have none, whatever measures of a thread the program carries.
        for table in [
            "\"standard\" : \"ISO\", \"fit\" : \"Normal\", \"size\" : \"M4\", \"type\" : \"Clearance\"",
            "\"standard\" : \"ISO\", \"size\" : \"3.3\", \"type\" : \"Drilled\"",
        ] {
            let plain = translated_hole(&tapped(
                table,
                ", \"majorDiameter\" : 1 * mm, \"isTappedThrough\" : true",
            ));
            assert_eq!(plain.thread(), None, "{table}");
        }
        // Without the table, the measures of a thread are the defaults of the dialog.
        let defaults = translated_hole(&hole_in_block(&format!(
            "{THROUGH}, \"majorDiameter\" : 1 * mm, \"tappedDepth\" : 12 * mm, \"isTappedThrough\" : true"
        )));
        assert_eq!(defaults.thread(), None);
    }

    #[test]
    fn a_tapped_hole_without_the_values_of_its_thread_is_unsupported() {
        let iso = "\"standard\" : \"ISO\", \"engagement\" : \"75%\", \"pitch\" : \"0.7 mm\", \"size\" : \"M4\", \
                   \"type\" : \"Tapped\"";
        for (table, more, reason) in [
            (iso, ", \"isTappedThrough\" : true", "hole thread without majorDiameter"),
            (iso, ", \"majorDiameter\" : 4 * mm", "hole thread without tappedDepth"),
            (
                "\"standard\" : \"DIN\", \"pitch\" : \"0.7 mm\", \"size\" : \"M4\", \"type\" : \"Tapped\"",
                ", \"majorDiameter\" : 4 * mm, \"isTappedThrough\" : true",
                "hole thread standard DIN",
            ),
            (
                "\"standard\" : \"ISO\", \"pitch\" : \"0.7 in\", \"size\" : \"M4\", \"type\" : \"Tapped\"",
                ", \"majorDiameter\" : 4 * mm, \"isTappedThrough\" : true",
                "hole thread pitch in in",
            ),
            (
                "\"standard\" : \"ISO\", \"size\" : \"M4\", \"type\" : \"Clearance & tapped\"",
                "",
                "hole table type Clearance & tapped",
            ),
        ] {
            assert_eq!(
                translate(&tapped(table, more)).err(),
                Some(TranslationError::Unsupported(reason.to_string()))
            );
        }
    }

    #[test]
    fn a_hole_refuses_what_the_kernel_lacks() {
        let block_hole = |more: &str| hole_in_block(more);
        for (more, reason) in [
            (
                format!("{THROUGH}, \"counterDrill\" : true"),
                "hole counterDrill true".to_string(),
            ),
            (
                ", \"style\" : HoleStyle.C_DRILL, \"endStyle\" : HoleEndStyle.THROUGH, \"holeDiameter\" : 2 * mm"
                    .to_string(),
                "hole style HoleStyle.C_DRILL".to_string(),
            ),
            (
                ", \"style\" : HoleStyle.SIMPLE, \"endStyle\" : HoleEndStyle.BLIND_IN_LAST, \"holeDiameter\" : 2 * mm"
                    .to_string(),
                "hole endStyle HoleEndStyle.BLIND_IN_LAST".to_string(),
            ),
            (
                format!("{THROUGH}, \"startStyle\" : HoleStartStyle.OFFSET"),
                "hole startStyle HoleStartStyle.OFFSET".to_string(),
            ),
            (
                format!("{THROUGH}, \"startStyle\" : HoleStartStyle.PART, \"startFromSketch\" : true"),
                "hole startFromSketch with startStyle PART".to_string(),
            ),
        ] {
            assert_eq!(
                translate(&block_hole(&more)).err(),
                Some(TranslationError::Unsupported(reason))
            );
        }
        let split = format!(
            "makeQuery(id + \"F3.opBoolean\", \"SPLIT\", BODY, {{\"disambiguationData\" : [OD(1)], \"derivedFrom\" : \
             {}}})",
            block_body()
        );
        let program = format!(
            "{}\n{}\n{}",
            block(),
            points_on_top(&[("E5", "5, 5")]),
            hole(&[point("E5")], &[split], THROUGH)
        );
        assert_eq!(
            translate(&program).err(),
            Some(TranslationError::Unsupported("body query makeQuery SPLIT".to_string()))
        );
        // A point the sketch does not have fails the translation, and so does a hole without a diameter.
        let missing = format!(
            "{}\n{}\n{}",
            block(),
            points_on_top(&[("E5", "5, 5")]),
            hole(&[point("E9")], &[block_body()], THROUGH)
        );
        assert!(matches!(translate(&missing).err(), Some(TranslationError::Query(_))));
        let no_diameter = hole_in_block(", \"style\" : HoleStyle.SIMPLE, \"endStyle\" : HoleEndStyle.THROUGH");
        assert!(matches!(
            translate(&no_diameter).err(),
            Some(TranslationError::Syntax(_))
        ));
    }

    #[test]
    fn a_hole_cuts_only_the_bodies_of_its_scope() {
        // A second box 10 × 10 × 5 beside the first, from x = 30, and points over both.
        let second = "var sketch = newSketch(context, id + \"F3\", \
                      {\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])});\n\
                      skLineSegment(sketch, \"E10\", {\"start\": v(30, 0) * mm, \"end\": v(40, 0) * mm});\n\
                      skLineSegment(sketch, \"E11\", {\"start\": v(40, 0) * mm, \"end\": v(40, 10) * mm});\n\
                      skLineSegment(sketch, \"E12\", {\"start\": v(40, 10) * mm, \"end\": v(30, 10) * mm});\n\
                      skLineSegment(sketch, \"E13\", {\"start\": v(30, 10) * mm, \"end\": v(30, 0) * mm});\n\
                      skSolve(sketch);\n\
                      extrude(context, id + \"F4\", {\"entities\" : qUnion([qSketchRegion(id + \"F3\", false)]), \
                      \"depth\" : 5 * mm});";
        let second_body = extrude_query("SWEPT_BODY", "BODY", &["E10", "E11"], "")
            .replace("F1.opExtrude", "F4.opExtrude")
            .replace("F0.wireOp", "F3.wireOp");
        let program = |locations: &[String], scope: &[String]| {
            format!(
                "{}\n{second}\n{}\n{}",
                block(),
                points_on_top(&[("E5", "5, 5"), ("E6", "35, 5")]),
                hole(locations, scope, THROUGH)
            )
        };
        let both = translate(&program(
            &[point("E5"), point("E6")],
            &[block_body(), second_body.clone()],
        ))
        .expect("translated");
        assert!(both.result.is_ok(), "{:?}", both.result.err());
        assert_volumes(&both, &[500.0 - PI * 5.0, BLOCK - PI * 5.0]);
        let one = translate(&program(&[point("E6")], &[second_body])).expect("translated");
        assert!(one.result.is_ok(), "{:?}", one.result.err());
        assert_volumes(&one, &[500.0 - PI * 5.0, BLOCK]);
    }

    #[test]
    fn a_head_the_kernel_refuses_on_purpose_is_unsupported() {
        let on_top = |more: &str| {
            format!(
                "{}\n{}",
                on_cap(
                    &block(),
                    false,
                    "skPoint(sketch, \"E5\", {\"position\": v(5, 5) * mm});"
                ),
                hole(
                    &[point("E5")],
                    &[block_body()],
                    &format!(", \"startFromSketch\" : true{more}")
                )
            )
        };
        let refused = Some(TranslationError::Unsupported(
            "hole head not wider than the bore or not shallower than the hole".to_string(),
        ));
        for more in [
            // As wide as the bore, without depth.
            ", \"style\" : HoleStyle.C_BORE, \"cBoreDiameter\" : 2 * mm, \"cBoreDepth\" : 0 * mm, \"endStyle\" : \
             HoleEndStyle.BLIND, \"holeDepth\" : 3 * mm, \"holeDiameter\" : 2 * mm",
            // As deep as the hole.
            ", \"style\" : HoleStyle.C_BORE, \"cBoreDiameter\" : 4 * mm, \"cBoreDepth\" : 3 * mm, \"endStyle\" : \
             HoleEndStyle.BLIND, \"holeDepth\" : 3 * mm, \"holeDiameter\" : 2 * mm",
            // A countersink deeper than the box is thick: 5.5 mm at 90° from 12 down to 1, through 5.
            ", \"style\" : HoleStyle.C_SINK, \"cSinkDiameter\" : 12 * mm, \"cSinkAngle\" : 90 * degree, \
             \"endStyle\" : HoleEndStyle.THROUGH, \"holeDiameter\" : 1 * mm",
        ] {
            assert_eq!(translate(&on_top(more)).err(), refused, "{more}");
        }
    }

    #[test]
    fn a_point_or_a_body_the_program_does_not_have_names_nothing() {
        // The sketch has the point E5 and the point entity `E6.center`, which is no centre of an entity E6; the
        // program also names a point E9 the sketch does not have, and the body of a feature it does not have.
        let sketch = points_on_top(&[("E5", "5, 5"), ("E6.center", "15, 5")]);
        let absent_body = block_body().replace("F1.opExtrude", "F7Xq.opExtrude");
        let absent_entity = extrude_query("SWEPT_BODY", "BODY", &["yO3e"], "");
        let program = format!(
            "{}\n{sketch}\n{}",
            block(),
            hole(
                &[point("E5"), point("E6.center"), point("E9")],
                &[absent_body.clone(), absent_entity, block_body()],
                THROUGH
            )
        );
        let translation = translate(&program).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        assert_volumes(&translation, &[BLOCK - 2.0 * PI * 5.0]);
        // A hole that names nothing at all fails.
        let nothing = format!(
            "{}\n{sketch}\n{}",
            block(),
            hole(&[point("E9")], &[block_body()], THROUGH)
        );
        assert!(matches!(translate(&nothing).err(), Some(TranslationError::Query(_))));
        let nowhere = format!(
            "{}\n{sketch}\n{}",
            block(),
            hole(&[point("E5")], &[absent_body], THROUGH)
        );
        assert!(matches!(translate(&nowhere).err(), Some(TranslationError::Query(_))));
    }

    /// The face query of the line `line` of the profile of instance `instance` of the hole `F9`.
    fn hole_face_query(instance: usize, line: &str) -> String {
        format!(
            "makeQuery(id + \"F9.hole-{instance}.opRevolve\", \"SWEPT_FACE\", FACE, {{\"disambiguationData\" : \
             [OSD([sQuery(id + \"F9.hole-{instance}.sketch.wireOp\", EDGE, \"{line}\")])]}})"
        )
    }

    #[test]
    fn a_query_of_the_bore_of_an_instance_names_the_face_bore_from_its_point() {
        // The rim where the bore meets the top of the box, chamfered by 0.5: by Pappus a ring of the triangle of the
        // chamfer (area 0.125) about the axis at the radius of its centroid, 1 + 0.5 / 3.
        let top = extrude_query("CAP_FACE", "FACE", &["E0", "E1", "E2", "E3"], ", \"isStart\" : false");
        let rim = |instance: usize, line: &str| {
            format!(
                "makeQuery(id + \"F9.hole-{instance}.boolean.opBoolean\", \"INTERSECT\", EDGE, {{\"derivedFrom\" : \
                 [{top}, {}]}})",
                hole_face_query(instance, line)
            )
        };
        let chamfered = |instance: usize, line: &str| {
            format!(
                "{}\nchamfer(context, id + \"F10\", {{\"entities\" : qUnion([{}]), \"width\" : 0.5 * mm}});",
                hole_in_block(THROUGH),
                rim(instance, line)
            )
        };
        let translation = translate(&chamfered(0, "core_line_2")).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result.err());
        let ring = 2.0 * PI * (1.0 + 0.5 / 3.0) * 0.125;
        assert_volumes(&translation, &[BLOCK - PI * 5.0 - ring]);
        // Another line of the profile, and an instance the hole does not have.
        assert_eq!(
            translate(&chamfered(0, "core_line_1")).err(),
            Some(TranslationError::Unsupported(
                "face query of a hole makeQuery SWEPT_FACE".to_string()
            ))
        );
        assert!(matches!(
            translate(&chamfered(1, "core_line_2")).err(),
            Some(TranslationError::Query(_))
        ));
        // The swept edge of the bore and the cap at its start.
        let swept_edge = "makeQuery(id + \"F9.hole-0.boolean.opBoolean\", \"COPY\", EDGE, {\"derivedFrom\" : \
                          makeQuery(id + \"F9.hole-0.opRevolve\", \"SWEPT_EDGE\", EDGE, {\"disambiguationData\" : \
                          [OSD([sQuery(id + \"F9.hole-0.sketch.wireOp\", EDGE, \"core_line_2\"), sQuery(id + \
                          \"F9.hole-0.sketch.wireOp\", EDGE, \"core_line_3\")])]})})";
        let program = format!(
            "{}\nchamfer(context, id + \"F10\", {{\"entities\" : qUnion([{swept_edge}]), \"width\" : 0.5 * mm}});",
            hole_in_block(THROUGH)
        );
        assert_eq!(
            translate(&program).err(),
            Some(TranslationError::Unsupported(
                "edge query of a hole makeQuery SWEPT_EDGE".to_string()
            ))
        );
    }
}
