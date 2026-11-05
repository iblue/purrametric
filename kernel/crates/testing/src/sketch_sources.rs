//! The directions omitted from flattened sketch programs, recovered from the original sketch metadata. Matching
//! uses all supplied primitives of a sketch; every possible source must agree on a circle's direction. Ambiguous
//! or missing directions remain unknown instead of choosing a region by its size or by the intended operation.

use std::collections::BTreeMap;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec2, compare_with_tolerance};
use serde::Deserialize;

use crate::featurescript::{Call, Expr};
use crate::translator::JOIN_DISTANCE;

/// Millimetres in one metre: source sketch metadata uses metres, the translated programs millimetres.
const MILLIMETRES_PER_METRE: f64 = 1000.0;

/// The original sketches of a model, before flattening discarded circle directions.
///
/// Invariant: all coordinates use millimetres and the source's local sketch frame. Established by [`Self::read`],
/// or trivially by the empty default source.
/// The source names are deliberately not inferred from generated entity names or suffixes.
#[derive(Clone, Debug, Default)]
pub struct SketchSources {
    sketches: Vec<Vec<SourceEntity>>,
}

/// Per sketch and circle or arc of the program: its source direction against the canonical counterclockwise one,
/// which a mirrored entity of the original runs against (library part 00465718);
/// `None` where the source is missing or its possible matches disagree.
pub(crate) type CircleDirections = BTreeMap<String, BTreeMap<String, Option<bool>>>;

#[derive(Clone, Debug)]
struct SourceEntity {
    primitive: Primitive,
    clockwise: Option<bool>,
}

/// A primitive's construction state and geometry as stored in the source coordinates, before a placement rotates
/// those coordinates. These values identify source candidates; they do not decide a model's geometric topology.
#[derive(Clone, Debug)]
struct Primitive {
    construction: bool,
    geometry: Geometry,
}

#[derive(Clone, Debug)]
enum Geometry {
    Circle(Vec2, f64),
    Line(Vec2, Vec2),
    Arc(Vec2, Vec2, Vec2),
}

impl Primitive {
    fn of(call: &Call) -> Option<(String, Primitive)> {
        let Expr::String(name) = call.args.get(1)? else {
            return None;
        };
        let map = call.args.get(2)?;
        let point = |key| map.get(key)?.point().map(|(x, y)| Vec2::new(x, y));
        let geometry = match call.function.as_str() {
            "skCircle" => Geometry::Circle(point("center")?, map.get("radius")?.number()?),
            "skLineSegment" => Geometry::Line(point("start")?, point("end")?),
            "skArc" => Geometry::Arc(point("start")?, point("mid")?, point("end")?),
            _ => return None,
        };
        let primitive = Primitive {
            construction: map.get("construction") == Some(&Expr::Bool(true)),
            geometry,
        };
        (!primitive.is_pointlike()).then(|| (name.clone(), primitive))
    }

    /// A line discarded by the translator's shared short-edge policy contributes no source-identifying geometry.
    /// The same rule is applied to source and program so that a collapsed, omitted entity cannot hide directions.
    fn is_pointlike(&self) -> bool {
        match self.geometry {
            Geometry::Line(a, b) => a.coincides(b, JOIN_DISTANCE),
            Geometry::Circle(..) | Geometry::Arc(..) => false,
        }
    }

    /// Whether both descriptions can denote the same supplied primitive at the spatial resolution. Flattening
    /// rounds source coordinates, so bit equality would reject values of the same source. A tolerance never chooses
    /// among directions: all matching candidates must agree.
    fn matches(&self, other: &Primitive) -> bool {
        if self.construction != other.construction {
            return false;
        }
        let near = |a: Vec2, b: Vec2| a.coincides(b, LINEAR_RESOLUTION);
        match (&self.geometry, &other.geometry) {
            (Geometry::Circle(a, r), Geometry::Circle(b, s)) => {
                near(*a, *b)
                    && match compare_with_tolerance(*r, *s, LINEAR_RESOLUTION) {
                        Comparison::Within => true,
                        Comparison::Less | Comparison::Greater => false,
                    }
            }
            (Geometry::Line(a, b), Geometry::Line(c, d)) => near(*a, *c) && near(*b, *d),
            (Geometry::Arc(a, b, c), Geometry::Arc(d, e, f)) => near(*a, *d) && near(*b, *e) && near(*c, *f),
            _ => false,
        }
    }
}

impl SketchSources {
    /// Reads the original sketch-info JSON, retaining circle directions and the primitives that identify sketches.
    /// Unrelated source fields and unsupported entity kinds are ignored.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// A text for the developer if the JSON or a required primitive field cannot be read.
    ///
    /// # Cost
    /// O(source size), allocating the sketches and their primitive descriptions once.
    pub fn read(json: &str) -> Result<Self, String> {
        let source: SourceFile = serde_json::from_str(json).map_err(|e| format!("invalid sketch metadata: {e}"))?;
        let sketches = source
            .sketches
            .into_iter()
            .map(|s| s.entities.into_iter().filter_map(SourceEntity::from_raw).collect())
            .collect();
        Ok(Self { sketches })
    }

    /// Maps a program's circles to their direction in every possible source sketch. A sketch candidate must contain
    /// the same set of supported primitives, allowing duplicate descriptions of the same geometry. Repeated identical
    /// sources are harmless when their directions agree. No match or disagreement is preserved as unknown for the
    /// query resolver to refuse if it needs that circle.
    ///
    /// # Cost
    /// Per program sketch O(program primitives × source primitives) comparisons over all source sketches; one
    /// allocated map entry per circle. No geometry is built or projected.
    pub(crate) fn directions(&self, calls: &[Call]) -> CircleDirections {
        let mut output = BTreeMap::new();
        let mut sketch = None;
        let mut primitives = Vec::new();
        for call in calls {
            if call.function == "newSketch" {
                sketch = call
                    .args
                    .get(1)
                    .and_then(Expr::feature_id)
                    .map(|(id, _)| id.to_string());
                primitives.clear();
            } else if call.function == "skSolve" {
                if let Some(id) = sketch.take() {
                    output.insert(id, self.circle_directions(&primitives));
                }
            } else if let Some(primitive) = Primitive::of(call) {
                primitives.push(primitive);
            }
        }
        output
    }

    fn circle_directions(&self, primitives: &[(String, Primitive)]) -> BTreeMap<String, Option<bool>> {
        let candidates: Vec<_> = self
            .sketches
            .iter()
            .filter(|s| {
                primitives.iter().all(|(_, p)| s.iter().any(|e| e.primitive.matches(p)))
                    && s.iter().all(|e| primitives.iter().any(|(_, p)| e.primitive.matches(p)))
            })
            .collect();
        // Not found in any source a circle stays unknown; an arc keeps the direction it is given. Found there without one,
        // both stay unknown.
        let none = |id: &String, p: &Primitive| match p.geometry {
            Geometry::Arc(..) => None,
            _ => Some((id.clone(), None)),
        };
        primitives
            .iter()
            .filter(|(_, p)| matches!(p.geometry, Geometry::Circle(..) | Geometry::Arc(..)))
            .filter_map(|(id, p)| {
                let mut found = None;
                for source in &candidates {
                    for entity in source.iter().filter(|e| e.primitive.matches(p)) {
                        match (found, entity.clockwise) {
                            (_, None) => return Some((id.clone(), None)),
                            (Some(previous), Some(direction)) if previous != direction => {
                                return Some((id.clone(), None));
                            }
                            (_, Some(direction)) => found = Some(direction),
                        }
                    }
                }
                match found {
                    Some(_) => Some((id.clone(), found)),
                    None => none(id, p),
                }
            })
            .collect()
    }
}

/// Only the source fields that carry primitive identity or direction are deserialized. Their names are those of
/// the external sketch-info schema; lengths there are metres.
#[derive(Deserialize)]
struct SourceFile {
    sketches: Vec<SourceSketch>,
}
#[derive(Deserialize)]
struct SourceSketch {
    entities: Vec<RawEntity>,
}
#[derive(Deserialize)]
#[serde(tag = "sketchEntityType")]
enum RawEntity {
    #[serde(rename = "skCircle")]
    Circle {
        #[serde(rename = "isConstruction")]
        construction: bool,
        geometry: RawCircle,
    },
    #[serde(rename = "skLineSegment")]
    Line {
        #[serde(rename = "isConstruction")]
        construction: bool,
        #[serde(rename = "startPosition2d")]
        start: RawPoint,
        #[serde(rename = "endPosition2d")]
        end: RawPoint,
    },
    #[serde(rename = "skArc")]
    Arc {
        #[serde(rename = "isConstruction")]
        construction: bool,
        #[serde(rename = "startPosition2d")]
        start: RawPoint,
        #[serde(rename = "midPosition2d")]
        mid: RawPoint,
        #[serde(rename = "endPosition2d")]
        end: RawPoint,
        geometry: Option<RawArc>,
    },
    #[serde(other)]
    Other,
}
#[derive(Deserialize)]
struct RawCircle {
    #[serde(rename = "center2d")]
    center: RawPoint,
    radius: f64,
    #[serde(rename = "clockWise")]
    clockwise: Option<bool>,
}
#[derive(Deserialize)]
struct RawArc {
    #[serde(rename = "clockWise")]
    clockwise: Option<bool>,
}
#[derive(Deserialize)]
struct RawPoint {
    x: f64,
    y: f64,
}
impl RawPoint {
    fn millimetres(self) -> Vec2 {
        Vec2::new(self.x * MILLIMETRES_PER_METRE, self.y * MILLIMETRES_PER_METRE)
    }
}
impl SourceEntity {
    fn from_raw(raw: RawEntity) -> Option<Self> {
        let (construction, geometry, clockwise) = match raw {
            RawEntity::Circle { construction, geometry } => (
                construction,
                Geometry::Circle(geometry.center.millimetres(), geometry.radius * MILLIMETRES_PER_METRE),
                geometry.clockwise,
            ),
            RawEntity::Line {
                construction,
                start,
                end,
            } => (
                construction,
                Geometry::Line(start.millimetres(), end.millimetres()),
                None,
            ),
            RawEntity::Arc {
                construction,
                start,
                mid,
                end,
                geometry,
            } => (
                construction,
                Geometry::Arc(start.millimetres(), mid.millimetres(), end.millimetres()),
                geometry.and_then(|g| g.clockwise),
            ),
            RawEntity::Other => return None,
        };
        let primitive = Primitive { construction, geometry };
        (!primitive.is_pointlike()).then_some(Self { primitive, clockwise })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::read_program;
    use serde_json::{Value, json};

    fn circle(x: f64, clockwise: Option<bool>) -> Value {
        json!({"sketchEntityType":"skCircle","isConstruction":false,
            "geometry":{"center2d":{"x":x,"y":0.0},"radius":0.001,"clockWise":clockwise}})
    }

    fn line(x: f64) -> Value {
        json!({"sketchEntityType":"skLineSegment","isConstruction":false,
            "startPosition2d":{"x":x,"y":0.0},"endPosition2d":{"x":x,"y":0.002}})
    }

    fn source(sketches: Vec<Vec<Value>>) -> SketchSources {
        let data =
            json!({"sketches":sketches.into_iter().map(|entities| json!({"entities":entities})).collect::<Vec<_>>()});
        SketchSources::read(&data.to_string()).expect("source sketches")
    }

    fn calls(extra: &str) -> Vec<Call> {
        read_program(&format!(
            r#"precondition{{}}{{
            var sketch = newSketch(context, id + "F7", {{"sketchPlane":qUnion([])}});
            skCircle(sketch, "arbitrary", {{"center":v(0,0)*mm,"radius":1*mm}});
            {extra}
            skSolve(sketch);
        }}"#
        ))
        .expect("program")
    }

    #[test]
    fn circle_directions_use_all_primitives_and_do_not_depend_on_source_order_or_entity_names() {
        // Both sketches contain the same circle. Their different line positions tell which source the program uses.
        let program = calls(r#"skLineSegment(sketch, "another", {"start":v(3,0)*mm,"end":v(3,2)*mm});"#);
        let a = vec![circle(0.0, Some(false)), line(0.002)];
        let b = vec![line(0.003), circle(0.0, Some(true))];
        for sketches in [vec![a.clone(), b.clone()], vec![b, a]] {
            let sources = source(sketches);
            assert_eq!(sources.directions(&program)["F7"]["arbitrary"], Some(true));
        }
    }

    #[test]
    fn an_arc_without_a_direction_in_its_source_keeps_the_one_it_is_given() {
        let program = calls(r#"skArc(sketch, "arc", {"start":v(1,0)*mm,"mid":v(0,1)*mm,"end":v(-1,0)*mm});"#);
        assert!(!source(vec![]).directions(&program)["F7"].contains_key("arc"));
    }

    #[test]
    fn an_arc_takes_its_direction_from_its_source_as_a_circle_does() {
        let raw = |clockwise: Option<bool>| {
            json!({"sketchEntityType":"skArc","isConstruction":false,
                "startPosition2d":{"x":0.002,"y":0.0},"midPosition2d":{"x":0.001,"y":0.001},
                "endPosition2d":{"x":0.0,"y":0.0},"geometry":{"clockWise":clockwise}})
        };
        let program = calls(r#"skArc(sketch, "bow", {"start":v(2,0)*mm,"mid":v(1,1)*mm,"end":v(0,0)*mm});"#);
        for (direction, expected) in [(Some(true), Some(true)), (Some(false), Some(false)), (None, None)] {
            let sources = source(vec![vec![circle(0.0, Some(false)), raw(direction)]]);
            assert_eq!(sources.directions(&program)["F7"]["bow"], expected);
        }
    }

    #[test]
    fn missing_or_conflicting_directions_stay_unknown_while_identical_sources_agree() {
        let program = calls("");
        for sketches in [
            vec![],
            vec![vec![circle(0.01, Some(true))]],
            vec![vec![circle(0.0, Some(true))], vec![circle(0.0, Some(false))]],
            vec![vec![circle(0.0, None)]],
        ] {
            assert_eq!(source(sketches).directions(&program)["F7"]["arbitrary"], None);
        }
        let identical = source(vec![vec![circle(0.0, Some(false))], vec![circle(0.0, Some(false))]]);
        assert_eq!(identical.directions(&program)["F7"]["arbitrary"], Some(false));
    }

    #[test]
    fn source_units_and_flattening_roundoff_are_handled_at_the_spatial_resolution() {
        let program = calls("");
        let inside = LINEAR_RESOLUTION / MILLIMETRES_PER_METRE / 2.0;
        let outside = 2.0 * LINEAR_RESOLUTION / MILLIMETRES_PER_METRE;
        assert_eq!(
            source(vec![vec![circle(inside, Some(true))]]).directions(&program)["F7"]["arbitrary"],
            Some(true)
        );
        assert_eq!(
            source(vec![vec![circle(outside, Some(true))]]).directions(&program)["F7"]["arbitrary"],
            None
        );
    }

    #[test]
    fn a_larger_sketch_cannot_supply_the_direction_of_its_subset() {
        let sources = source(vec![
            vec![circle(0.0, Some(true))],
            vec![circle(0.0, Some(false)), line(0.003)],
        ]);
        assert_eq!(sources.directions(&calls(""))["F7"]["arbitrary"], Some(true));
        let larger = calls(r#"skLineSegment(sketch, "other", {"start":v(3,0)*mm,"end":v(3,2)*mm});"#);
        assert_eq!(sources.directions(&larger)["F7"]["arbitrary"], Some(false));
        let repeated = source(vec![vec![circle(0.0, Some(true)), circle(0.0, Some(true))]]);
        assert_eq!(repeated.directions(&calls(""))["F7"]["arbitrary"], Some(true));
    }

    #[test]
    fn a_discarded_short_line_is_no_evidence_against_a_matching_source() {
        let collapsed = calls(r#"skLineSegment(sketch, "collapsed", {"start":v(3,0)*mm,"end":v(3,0)*mm});"#);
        let sources = source(vec![vec![circle(0.0, Some(true))]]);
        assert_eq!(sources.directions(&collapsed)["F7"]["arbitrary"], Some(true));
        let mut tiny = line(0.003);
        tiny["endPosition2d"]["y"] = json!(JOIN_DISTANCE / 1000.0 / 2.0);
        let sources = source(vec![vec![circle(0.0, Some(true)), tiny]]);
        assert_eq!(sources.directions(&calls(""))["F7"]["arbitrary"], Some(true));
    }

    #[test]
    fn malformed_source_is_refused_and_unknown_entity_kinds_are_not_modeling_features() {
        assert!(SketchSources::read("not JSON").is_err());
        assert!(SketchSources::read(r#"{"sketches":[{"entities":[{"sketchEntityType":"skCircle"}]}]}"#).is_err());
        let data =
            json!({"sketches":[{"entities":[{"sketchEntityType":"skUnsupportedEntity"},circle(0.0,Some(true))]}]});
        let sources = SketchSources::read(&data.to_string()).expect("unrelated fields and entity kinds are ignored");
        assert_eq!(sources.directions(&calls(""))["F7"]["arbitrary"], Some(true));
    }
}
