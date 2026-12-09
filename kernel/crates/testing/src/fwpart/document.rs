//! Reading the features of a part file of the earlier code base: the values of a feature, its references and the
//! block `located` that the earlier code base adds to it (see the parent module).

use pm_geometry::Continuity;
use pm_numerics::Vec3;
use serde_json::Value;

use crate::translator::TranslationError;

/// The value of `format` of a part file of the earlier code base.
pub(super) const FORMAT: &str = "formwerk-part";

/// One feature of the old file.
///
/// Invariant: `json` is an object with a string `id` and a string `type`. Established by [`OldFeature::new`].
#[derive(Clone, Copy, Debug)]
pub(super) struct OldFeature<'a> {
    json: &'a Value,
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
    /// [`TranslationError::Syntax`] for a feature without a string `id` or `type`.
    pub fn new(json: &'a Value) -> Result<OldFeature<'a>, TranslationError> {
        let has = |key: &str| json.get(key).and_then(Value::as_str).is_some();
        if !has("id") || !has("type") {
            return Err(TranslationError::Syntax("a feature without id or type".to_string()));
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
    /// [`TranslationError::Syntax`] for an entry that is no edge reference; [`TranslationError::Unsupported`] for a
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
    /// [`TranslationError::Query`] if the block does not locate the name.
    pub fn face_points(&self, name: &str) -> Result<Vec<Vec3>, TranslationError> {
        let entries = self
            .json
            .get("located")
            .and_then(|l| l.get("faces"))
            .and_then(|f| f.get(name))
            .and_then(Value::as_array)
            .ok_or_else(|| TranslationError::Query(format!("the face {name} of {} is not located", self.id())))?;
        Ok(entries.iter().filter_map(|e| e.get("at").and_then(vec3)).collect())
    }

    /// The points of the faces named `name` with their old normals (out of the material, to the front of a sheet), as
    /// [`OldFeature::face_points`]; a point without a normal is left out.
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the block names no such face.
    pub fn face_normals(&self, name: &str) -> Result<Vec<(Vec3, Vec3)>, TranslationError> {
        self.located_normals("faces", name)
    }

    /// The points of the faces of the old sheet `key` in the state before the feature with their old normals, from
    /// the block `located` (`sheets`).
    ///
    /// # Errors
    /// [`TranslationError::Query`] if the block names no such sheet.
    pub fn sheet_normals(&self, key: &str) -> Result<Vec<(Vec3, Vec3)>, TranslationError> {
        self.located_normals("sheets", key)
    }

    /// The points with normals of the entry `name` of the list `block` of the block `located`.
    fn located_normals(&self, block: &str, name: &str) -> Result<Vec<(Vec3, Vec3)>, TranslationError> {
        let missing = || TranslationError::Query(format!("no normal of {name} in {}", self.id()));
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
/// [`TranslationError::Syntax`] for a value without faces or a point; those of [`continuity`].
pub(super) fn old_edge(value: &Value) -> Result<OldEdge, TranslationError> {
    let syntax = || TranslationError::Syntax("an edge reference".to_string());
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
            Err(TranslationError::Syntax(_))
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
        assert!(matches!(f.face_points("F2.C0"), Err(TranslationError::Query(_))));
        // A name the old part has no face of is located with no point: it names nothing.
        let feature = serde_json::json!({"id": "F5", "type": "deleteFace", "located": {"faces": {"F5.B1": []}}});
        assert_eq!(
            OldFeature::new(&feature).expect("a feature").face_points("F5.B1"),
            Ok(Vec::new())
        );
    }
}
