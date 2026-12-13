//! Reading the features of a part file of the earlier code base: the values of a feature, its numbers with the
//! expressions of variables they follow, its references and the block `located` that the earlier code base adds to it
//! (see the parent module).

use pm_expression::{Expression, ExpressionError, Number, NumberKind, Value as ExpressionValue, VariableValues};
use pm_features::FeatureParameter;
use pm_geometry::Continuity;
use pm_numerics::Vec3;
use serde_json::Value;

use crate::TranslationError;

/// The value of `format` of a part or assembly file of the earlier application.
pub const FORMAT: &str = "formwerk-part";

/// The version of what the earlier code base adds to a file it locates, as this translation reads it: the marker
/// `located` of the file with this `version`, the `kind` of the file, the block `located` of every feature and the
/// `edge` of every edge reference. Counted up by the earlier code base with every change a reader of an older version
/// could misread.
pub const LOCATED_VERSION: u64 = 1;

/// What a file of the earlier application holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DocumentKind {
    /// A part: a list of features that build bodies.
    Part,
    /// An assembly: inserted parts, their mates and their patterns.
    Assembly,
}

/// The kind of the located file `document` of the earlier application: its `kind`, which the earlier code base
/// writes when it locates the file (a file as the earlier application saved it may lack it, an assembly being told
/// by its features there).
///
/// # Preconditions
/// None.
///
/// # Errors
/// [`TranslationError::Malformed`] for a document that is no file of the earlier application (its `format` is
/// another) and for a located one without a `kind` of `part` or `assembly`; [`TranslationError::NotLocated`] for a
/// file without the marker `located`; [`TranslationError::Unsupported`] for a marker of another version than
/// [`LOCATED_VERSION`].
pub fn document_kind(document: &Value) -> Result<DocumentKind, TranslationError> {
    if document.get("format").and_then(Value::as_str) != Some(FORMAT) {
        return Err(TranslationError::Malformed(format!("no {FORMAT} file")));
    }
    // The marker of the file is an object; a feature's block of the same key lies inside the feature.
    let marker = document
        .get("located")
        .filter(|marker| marker.is_object())
        .ok_or(TranslationError::NotLocated)?;
    match marker.get("version").and_then(Value::as_u64) {
        Some(LOCATED_VERSION) => {}
        version => {
            return Err(TranslationError::Unsupported(format!(
                "a file located as version {version:?}, not {LOCATED_VERSION}"
            )));
        }
    }
    match document.get("kind").and_then(Value::as_str) {
        Some("part") => Ok(DocumentKind::Part),
        Some("assembly") => Ok(DocumentKind::Assembly),
        kind => Err(TranslationError::Malformed(format!(
            "a located file of the kind {kind:?}"
        ))),
    }
}

/// One feature of the old file.
///
/// Invariant: `json` is an object with a string `id` and a string `type`. Established by [`OldFeature::new`].
#[derive(Clone, Copy, Debug)]
pub(super) struct OldFeature<'a> {
    json: &'a Value,
}

/// A number of an old feature as the kernel stores it, with the expression of variables it follows.
///
/// Invariant: where there is an expression, `number` is its value with the values it was read with, as `kind` takes
/// it, identical to the last bit; `number` is a count exactly if `kind` is. Established by [`old_number`] and
/// [`OldNumber::negated`].
#[derive(Clone, Debug)]
pub(super) struct OldNumber {
    /// The stored number.
    pub number: Number,
    /// The kind of the number, which took the value of the field.
    pub kind: NumberKind,
    /// The expression of the field where it names a variable; a constant expression leaves its value only.
    pub expression: Option<Expression>,
}

/// An old reference to an edge: the names of its faces, a point on it and the continuity a fill asks for along it.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct OldEdge {
    /// The old names of the faces of the edge, without repeats: one for the rim of a sheet.
    pub faces: Vec<String>,
    /// A point on the edge: the middle of the edge the old regeneration resolved the reference to (`edge`, which the
    /// earlier code base adds when it locates the part), else the point of the reference (`at`), which the old
    /// regeneration only takes to choose among the edges of its faces and which may lie off the edge.
    pub at: Vec3,
    /// The point of the reference (`at`) itself, if it has one: where the user picked the edge.
    pub pick: Option<Vec3>,
    /// The continuity a fill asks for along the edge, if the reference gives one.
    pub continuity: Option<Continuity>,
}

impl<'a> OldFeature<'a> {
    /// The feature `json`.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for a feature without a string `id` or `type`.
    pub fn new(json: &'a Value) -> Result<OldFeature<'a>, TranslationError> {
        let has = |key: &str| json.get(key).and_then(Value::as_str).is_some();
        if !has("id") || !has("type") {
            return Err(TranslationError::Malformed("a feature without id or type".to_string()));
        }
        Ok(OldFeature { json })
    }

    /// The JSON of the feature.
    pub fn json(&self) -> &'a Value {
        self.json
    }

    /// The id of the feature, e.g. `F2`.
    pub fn id(&self) -> &'a str {
        self.json["id"].as_str().expect("a feature has a string id")
    }

    /// The type of the feature, e.g. `extrude`.
    pub fn kind(&self) -> &'a str {
        self.json["type"].as_str().expect("a feature has a string type")
    }

    /// The value at `key`, none where it is missing or null.
    pub fn get(&self, key: &str) -> Option<&'a Value> {
        self.json.get(key).filter(|v| !v.is_null())
    }

    /// Whether the flag at `key` is set; a missing flag is not.
    pub fn flag(&self, key: &str) -> bool {
        self.json.get(key).and_then(Value::as_bool) == Some(true)
    }

    /// The text at `key`.
    pub fn text(&self, key: &str) -> Option<&'a str> {
        self.json.get(key).and_then(Value::as_str)
    }

    /// The number at `key`, `default` where it is missing.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for an expression instead of a number (a variable of the part).
    pub fn number(&self, key: &str, default: f64) -> Result<f64, TranslationError> {
        number(self.get(key), default).map_err(|()| TranslationError::Unsupported(format!("an expression at {key}")))
    }

    /// The number at `key` as a number of `kind` takes it: a JSON number as a plain value, a text `=…` as an
    /// expression of the variables of `values`; `default` (a plain value) where it is missing.
    ///
    /// # Errors
    /// Those of [`old_number`].
    pub fn driven_number(
        &self,
        key: &str,
        default: f64,
        kind: NumberKind,
        values: &VariableValues,
    ) -> Result<OldNumber, TranslationError> {
        old_number(self.get(key), default, kind, values)
    }

    /// The texts of the expressions the old regeneration evaluated before it built the feature: of a sketch the
    /// `expr` of its constraints, of every other feature every text that begins with `=`, the block `located` left
    /// aside. One without a value failed the feature in the old part.
    pub fn expressions(&self) -> Vec<&'a str> {
        let mut texts = Vec::new();
        match self.kind() {
            "sketch" | "sketch3d" => {
                for constraint in self.get("constraints").and_then(Value::as_array).into_iter().flatten() {
                    texts.extend(constraint.get("expr").and_then(Value::as_str));
                }
            }
            _ => {
                if let Some(fields) = self.json.as_object() {
                    for (key, value) in fields {
                        if key != "located" {
                            expression_texts(value, &mut texts);
                        }
                    }
                }
            }
        }
        texts
    }

    /// The strings of the list at `key`.
    pub fn strings(&self, key: &str) -> Vec<&'a str> {
        self.get(key)
            .and_then(Value::as_array)
            .map(|l| l.iter().filter_map(Value::as_str).collect())
            .unwrap_or_default()
    }

    /// The edge references of the list at `key`.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for an entry that is no edge reference; [`TranslationError::Unsupported`] for a
    /// continuity this kernel does not know.
    pub fn edges(&self, key: &str) -> Result<Vec<OldEdge>, TranslationError> {
        self.get(key)
            .and_then(Value::as_array)
            .map(|l| l.iter().map(old_edge).collect())
            .unwrap_or(Ok(Vec::new()))
    }

    /// The points of the faces named `name` in the state before the feature, from its block `located`: one per face
    /// of that name, none where the old part has no face of that name, which the reference then does not name (as the
    /// old regeneration takes it).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if the block does not locate the name.
    pub fn face_points(&self, name: &str) -> Result<Vec<Vec3>, TranslationError> {
        let entries = self
            .json
            .get("located")
            .and_then(|l| l.get("faces"))
            .and_then(|f| f.get(name))
            .and_then(Value::as_array)
            .ok_or_else(|| TranslationError::Unresolved(format!("the face {name} of {} is not located", self.id())))?;
        Ok(entries.iter().filter_map(|e| e.get("at").and_then(vec3)).collect())
    }

    /// The points of the faces named `name` with their old normals (out of the material, to the front of a sheet), as
    /// [`OldFeature::face_points`]; a point without a normal is left out.
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if the block names no such face.
    pub fn face_normals(&self, name: &str) -> Result<Vec<(Vec3, Vec3)>, TranslationError> {
        self.located_normals("faces", name)
    }

    /// The points of the faces of the old sheet `key` in the state before the feature with their old normals, from
    /// the block `located` (`sheets`).
    ///
    /// # Errors
    /// [`TranslationError::Unresolved`] if the block names no such sheet.
    pub fn sheet_normals(&self, key: &str) -> Result<Vec<(Vec3, Vec3)>, TranslationError> {
        self.located_normals("sheets", key)
    }

    /// The points with normals of the entry `name` of the list `block` of the block `located`.
    fn located_normals(&self, block: &str, name: &str) -> Result<Vec<(Vec3, Vec3)>, TranslationError> {
        let missing = || TranslationError::Unresolved(format!("no normal of {name} in {}", self.id()));
        let entries = self
            .json
            .get("located")
            .and_then(|l| l.get(block))
            .and_then(|f| f.get(name))
            .and_then(Value::as_array)
            .ok_or_else(missing)?;
        let points: Vec<(Vec3, Vec3)> = entries
            .iter()
            .filter_map(|e| Some((e.get("at").and_then(vec3)?, e.get("normal").and_then(vec3)?)))
            .collect();
        if points.is_empty() {
            return Err(missing());
        }
        Ok(points)
    }

    /// The error the old regeneration ended the feature with (its code), from the block `located`; none where it
    /// succeeded or the file does not say.
    pub fn old_error(&self) -> Option<&'a str> {
        self.located()?.get("after")?.get("error")?.as_str()
    }

    /// The block `located` of the feature, if the file has one.
    pub fn located(&self) -> Option<&'a Value> {
        self.json.get("located").filter(|v| !v.is_null())
    }
}

/// The number `value`, `default` where it is missing.
///
/// # Errors
/// `()` for a value that is no number.
pub(super) fn number(value: Option<&Value>, default: f64) -> Result<f64, ()> {
    match value {
        None | Some(Value::Null) => Ok(default),
        Some(v) => v.as_f64().ok_or(()),
    }
}

/// The texts that begin with `=` in `value` and in everything it holds, in the order of the file.
fn expression_texts<'a>(value: &'a Value, texts: &mut Vec<&'a str>) {
    match value {
        Value::String(text) if text.starts_with('=') => texts.push(text),
        Value::Array(list) => list.iter().for_each(|v| expression_texts(v, texts)),
        Value::Object(fields) => fields.values().for_each(|v| expression_texts(v, texts)),
        Value::Null | Value::Bool(_) | Value::Number(_) | Value::String(_) => {}
    }
}

/// The number `value` as a number of `kind` takes it ([`NumberKind::accept`]): a JSON number as a plain value, a text
/// as an expression of the variables of `values` (the grammar of the earlier code base is the language of the kernel);
/// `default`, a plain value, where it is missing. An expression that names no variable leaves its value only.
///
/// # Errors
/// [`TranslationError::Malformed`] for a value that is neither a number nor a text; [`TranslationError::Unsupported`]
/// for an expression without a value (which failed the old feature), one that mixes quantities, and a value the kind
/// does not take: a count that is not whole or lies outside 0 to 2³² − 1 (the old code base rounded it and raised it to
/// 1).
pub(super) fn old_number(
    value: Option<&Value>,
    default: f64,
    kind: NumberKind,
    values: &VariableValues,
) -> Result<OldNumber, TranslationError> {
    let plain = |v: f64| -> Result<OldNumber, TranslationError> {
        Ok(OldNumber {
            number: kind
                .accept(ExpressionValue::plain(v))
                .map_err(|e| refused(&v.to_string(), e))?,
            kind,
            expression: None,
        })
    };
    match value {
        None | Some(Value::Null) => plain(default),
        Some(Value::String(text)) => {
            let expression = Expression::parse(text).map_err(|e| refused(text, e))?;
            evaluated(expression, kind, values)
        }
        Some(v) => plain(
            v.as_f64()
                .ok_or_else(|| TranslationError::Malformed(format!("a number, not {v}")))?,
        ),
    }
}

/// The error of a number `what` whose value is `error`: the kernel has no number for it.
fn refused(what: &str, error: ExpressionError) -> TranslationError {
    TranslationError::Unsupported(format!("the number {what}: {error:?}"))
}

/// The number `expression` gives with `values` as a number of `kind` takes it, the expression kept where it names a
/// variable.
///
/// # Errors
/// [`TranslationError::Unsupported`] as [`old_number`].
fn evaluated(expression: Expression, kind: NumberKind, values: &VariableValues) -> Result<OldNumber, TranslationError> {
    let number = expression
        .evaluate(values)
        .and_then(|value| kind.accept(value))
        .map_err(|e| refused(expression.text(), e))?;
    Ok(OldNumber {
        number,
        kind,
        expression: (!expression.is_constant()).then_some(expression),
    })
}

impl OldNumber {
    /// The real value.
    ///
    /// # Preconditions
    /// The number is no count.
    pub fn real(&self) -> f64 {
        match self.number {
            Number::Real(value) => value,
            Number::Count(_) => panic!("a count read as a real number"),
        }
    }

    /// The count.
    ///
    /// # Preconditions
    /// The number is a count.
    pub fn count(&self) -> u32 {
        match self.number {
            Number::Count(count) => count,
            Number::Real(_) => panic!("a real number read as a count"),
        }
    }

    /// The number with its sign turned, for a number of the kernel that measures the other way than the old one: the
    /// value negated, the expression composed as `-(…)` and evaluated again with `values`.
    ///
    /// # Preconditions
    /// The number is no count; `values` are those the number was read with.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] as [`old_number`].
    pub fn negated(&self, values: &VariableValues) -> Result<OldNumber, TranslationError> {
        let value = self.real();
        match &self.expression {
            None => Ok(OldNumber {
                number: Number::Real(-value),
                kind: self.kind,
                expression: None,
            }),
            Some(expression) => {
                let text = format!("-({})", expression.text());
                let composed = Expression::parse(&text).map_err(|e| refused(&text, e))?;
                evaluated(composed, self.kind, values)
            }
        }
    }

    /// The driver of `parameter` the number gives: none for a number without an expression.
    pub fn driver(&self, parameter: FeatureParameter) -> Option<(FeatureParameter, Expression)> {
        self.expression.clone().map(|expression| (parameter, expression))
    }
}

/// The point `[x, y, z]`.
pub(super) fn vec3(value: &Value) -> Option<Vec3> {
    let list = value.as_array()?;
    match list.as_slice() {
        [x, y, z] => Some(Vec3::new(x.as_f64()?, y.as_f64()?, z.as_f64()?)),
        _ => None,
    }
}

/// The continuity named `name` (`G0` to `G3`).
///
/// # Errors
/// [`TranslationError::Unsupported`] for another name.
pub(super) fn continuity(name: &str) -> Result<Continuity, TranslationError> {
    match name {
        "G0" => Ok(Continuity::G0),
        "G1" => Ok(Continuity::G1),
        "G2" => Ok(Continuity::G2),
        "G3" => Ok(Continuity::G3),
        other => Err(TranslationError::Unsupported(format!("the continuity {other}"))),
    }
}

/// The old edge reference `value`.
///
/// # Errors
/// [`TranslationError::Malformed`] for a value without faces or a point; those of [`continuity`].
pub(super) fn old_edge(value: &Value) -> Result<OldEdge, TranslationError> {
    let syntax = || TranslationError::Malformed("an edge reference".to_string());
    let mut faces: Vec<String> = value
        .get("faces")
        .and_then(Value::as_array)
        .ok_or_else(syntax)?
        .iter()
        .filter_map(|f| f.as_str().map(str::to_string))
        .collect();
    faces.sort();
    faces.dedup();
    let at = value
        .get("edge")
        .and_then(vec3)
        .or_else(|| value.get("at").and_then(vec3))
        .ok_or_else(syntax)?;
    let continuity = value
        .get("continuity")
        .and_then(Value::as_str)
        .map(continuity)
        .transpose()?;
    let pick = value.get("at").and_then(vec3);
    Ok(OldEdge {
        faces,
        at,
        pick,
        continuity,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_edge_reference_names_its_faces_once_with_its_point_and_continuity() {
        let value = serde_json::json!({"faces": ["F2.C1", "F2.S.e1", "F2.C1"], "at": [1, 2, 3], "continuity": "G2"});
        let edge = old_edge(&value).expect("an edge reference");
        assert_eq!(edge.faces, ["F2.C1", "F2.S.e1"]);
        assert_eq!(edge.at, Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(edge.continuity, Some(Continuity::G2));
        let plain = old_edge(&serde_json::json!({"faces": ["F2.C1"], "at": [0, 0, 0]})).expect("an edge reference");
        assert_eq!(plain.continuity, None);
        // The middle of the edge the old regeneration resolved goes before the point of the reference.
        let resolved = serde_json::json!({"faces": ["F2.C1"], "at": [0, 0, 0], "edge": [1, 0, 0]});
        assert_eq!(
            old_edge(&resolved).expect("an edge reference").at,
            Vec3::new(1.0, 0.0, 0.0)
        );
    }

    #[test]
    fn an_edge_reference_without_a_point_or_with_an_unknown_continuity_is_refused() {
        assert!(matches!(
            old_edge(&serde_json::json!({"faces": ["F2.C1"]})),
            Err(TranslationError::Malformed(_))
        ));
        let g4 = serde_json::json!({"faces": ["F2.C1"], "at": [0, 0, 0], "continuity": "G4"});
        assert!(matches!(old_edge(&g4), Err(TranslationError::Unsupported(_))));
    }

    #[test]
    fn a_number_is_its_default_where_missing_and_an_expression_is_no_number() {
        let feature = serde_json::json!({"id": "F1", "type": "extrude", "depth": 10, "angle": "=a"});
        let f = OldFeature::new(&feature).expect("a feature");
        assert_eq!(f.number("depth", 0.0), Ok(10.0));
        assert_eq!(f.number("offset", 2.5), Ok(2.5));
        assert!(matches!(f.number("angle", 0.0), Err(TranslationError::Unsupported(_))));
    }

    #[test]
    fn the_points_of_a_face_come_from_the_located_block() {
        let feature = serde_json::json!({
            "id": "F5", "type": "deleteFace", "faces": ["F2.C1"],
            "located": {"faces": {"F2.C1": [{"name": "F2.C1~1", "at": [0, 10, 3]}, {"name": "F2.C1~2", "at": [0, 10, -3]}]}}
        });
        let f = OldFeature::new(&feature).expect("a feature");
        assert_eq!(
            f.face_points("F2.C1"),
            Ok(vec![Vec3::new(0.0, 10.0, 3.0), Vec3::new(0.0, 10.0, -3.0)])
        );
        assert!(matches!(f.face_points("F2.C0"), Err(TranslationError::Unresolved(_))));
        // A name the old part has no face of is located with no point: it names nothing.
        let feature = serde_json::json!({"id": "F5", "type": "deleteFace", "located": {"faces": {"F5.B1": []}}});
        assert_eq!(
            OldFeature::new(&feature).expect("a feature").face_points("F5.B1"),
            Ok(Vec::new())
        );
    }
}
