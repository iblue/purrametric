//! Files of version 1, brought to the current version before they are read.
//!
//! In version 1 a feature had a form of its own beside that of the wire: other names for some fields, defaults left
//! out, and the header, the parameters and the content of a feature in one object. This module knows that form and
//! nothing else does. It rewrites the JSON of the features and of the component patterns of an assembly and leaves
//! everything else as it is, the names, the sketches and the cages among it; what it does not know it leaves in place,
//! so that the reader of the current version refuses it.
//!
//! What version 1 left out is what the feature did before the choice existed, which is also the default of each choice.

use serde_json::{Map, Value, json};

use super::{FILE_VERSION, VERSION_1};

/// Brings the part file `file` to the current version; a file of another version stays as it is.
///
/// # Cost
/// O(size of its features).
pub(super) fn upgrade_part(file: &mut Value) {
    if file.get("version") != Some(&json!(VERSION_1)) {
        return;
    }
    file["version"] = json!(FILE_VERSION);
    for feature in list(file.get_mut("features")) {
        if let Value::Object(fields) = feature {
            *feature = upgraded_feature(std::mem::take(fields));
        }
    }
}

/// Brings the assembly file `file` with the part files in it to the current version; a file of another version stays as
/// it is.
///
/// # Cost
/// O(size of the features of its parts and of its component patterns).
pub(super) fn upgrade_assembly(file: &mut Value) {
    if file.get("version") != Some(&json!(VERSION_1)) {
        return;
    }
    file["version"] = json!(FILE_VERSION);
    for definition in list(file.get_mut("definitions")) {
        if let Some(part) = definition.get_mut("part") {
            upgrade_part(part);
        }
        let patterns = definition.get_mut("assembly").and_then(|a| a.get_mut("patterns"));
        for pattern in list(patterns) {
            if let Some(layout) = pattern.get_mut("layout") {
                upgrade_layout(layout);
            }
        }
    }
}

/// The entries of a list; none where there is no list.
fn list(value: Option<&mut Value>) -> impl Iterator<Item = &mut Value> {
    value.and_then(Value::as_array_mut).into_iter().flatten()
}

/// Sets `field` to `default` where version 1 left it out.
fn default(fields: &mut Map<String, Value>, field: &str, default: Value) {
    fields.entry(field).or_insert(default);
}

/// Gives the field `from` the name `to`, where there is one.
fn rename(fields: &mut Map<String, Value>, from: &str, to: &str) {
    if let Some(value) = fields.remove(from) {
        fields.insert(to.to_string(), value);
    }
}

/// Applies `change` to the text of `field`, where it is a text.
fn respell(fields: &mut Map<String, Value>, field: &str, change: impl Fn(char) -> char) {
    if let Some(Value::String(text)) = fields.get_mut(field) {
        let mut letters = text.chars();
        if let Some(first) = letters.next() {
            *text = change(first).to_string() + letters.as_str();
        }
    }
}

/// A feature of version 1 in the current form: its header, its parameters and what lies beside them.
fn upgraded_feature(mut fields: Map<String, Value>) -> Value {
    let mut feature = Map::new();
    for (field, left_out) in [
        ("name", Value::Null),
        ("suppressed", json!(false)),
        ("hidden", json!(false)),
        ("drivers", json!([])),
    ] {
        feature.insert(field.to_string(), fields.remove(field).unwrap_or(left_out));
    }
    for driver in list(feature.get_mut("drivers")) {
        if let Some(number) = driver.get_mut("number") {
            upgrade_parameter(number);
        }
    }
    let content = upgrade_parameters(&mut fields);
    let mut spec = Value::Object(fields);
    upgrade_choices(&mut spec);
    feature.insert("spec".to_string(), spec);
    feature.insert("content".to_string(), content);
    Value::Object(feature)
}

/// Brings the parameters `fields` of a feature to the current form.
///
/// # Returns
/// The content that lies beside the parameters now: the sketch, or the cage with its matches; null for none.
fn upgrade_parameters(fields: &mut Map<String, Value>) -> Value {
    let kind = fields
        .get("type")
        .and_then(Value::as_str)
        .unwrap_or_default()
        .to_string();
    match kind.as_str() {
        "sketch" | "spatialSketch" => return sketch_content(fields.remove("sketch")),
        "surfaceSketch" => {
            if let Some(origin) = fields.get_mut("origin") {
                upgrade_origin(origin);
            }
            return sketch_content(fields.remove("sketch"));
        }
        "transformSketch" => {
            if let Some(origin) = fields.get_mut("placement").and_then(|p| p.get_mut("origin")) {
                upgrade_origin(origin);
            }
            let sketch = fields.get_mut("result").and_then(|result| {
                let sketch = result.as_object_mut()?.remove("sketch");
                *result = result.get("type")?.clone();
                sketch
            });
            return sketch_content(sketch);
        }
        "subd" => {
            default(fields, "faces", json!("merged"));
            let cage = fields.remove("cage").unwrap_or_default();
            let matches = fields.remove("matches").unwrap_or_else(|| json!([]));
            return json!({"type": "cage", "cage": cage, "matches": matches});
        }
        "extrude" => {
            upgrade_profile(fields);
            default(fields, "start", json!({"type": "sketch"}));
            for end in ["end", "first", "second"] {
                if let Some(Value::Object(end)) = fields.get_mut("extent").and_then(|e| e.get_mut(end)) {
                    rename(end, "plane", "face");
                    if end
                        .get("type")
                        .and_then(Value::as_str)
                        .is_some_and(|t| t.starts_with("upTo"))
                    {
                        default(end, "offset", json!(0.0));
                    }
                }
            }
        }
        "revolve" => upgrade_profile(fields),
        "sweep" => {
            upgrade_profile(fields);
            default(fields, "twist", json!(0.0));
        }
        "loft" => {
            upgrade_profile(fields);
            default(fields, "connections", json!([]));
            default(fields, "guides", json!([]));
            default(fields, "influence", json!("toNextSharp"));
            default(fields, "radial", json!(false));
        }
        "boolean" => rename(fields, "spec", "operation"),
        "fillet" => {
            upgrade_propagation(fields);
            default(fields, "overflow", json!("ByConvexity"));
            // Keeping every overflowed edge was a flag beside the overflow once, without effect beside another choice.
            if fields.remove("keepsEdges") == Some(json!(true)) && fields["overflow"] == json!("ByConvexity") {
                fields.insert("overflow".to_string(), json!("KeepEdge"));
            }
            respell(fields, "overflow", |c| c.to_ascii_lowercase());
            default(fields, "sizeKind", json!("radius"));
            default(fields, "crossSection", json!({"type": "circular"}));
            default(fields, "transition", json!("straight"));
            for set in list(fields.get_mut("sets")) {
                if let Value::Object(set) = set {
                    rename(set, "radius", "size");
                    default(set, "controls", json!([]));
                }
            }
        }
        "chamfer" => {
            upgrade_propagation(fields);
            default(fields, "corner", json!("face"));
        }
        "plane" => {
            // The line of a plane at an angle was a reference before it could be a base axis.
            if let Some(line) = fields.get_mut("definition").and_then(|d| d.get_mut("line"))
                && is_reference(line)
                && fields["definition"]["type"] == json!("atAngle")
            {
                let line = &mut fields["definition"]["line"];
                *line = json!({"type": "on", "reference": line.take()});
            }
        }
        "editCurve" => {
            for entry in list(fields.get_mut("moves")) {
                if let Value::Object(entry) = entry {
                    respell(entry, "frame", |c| c.to_ascii_uppercase());
                }
            }
        }
        "mirror" => {
            upgrade_seed(fields);
            default(fields, "propagate", json!(false));
        }
        "pattern" => upgrade_pattern(fields),
        "deleteFace" => default(fields, "option", json!("delete")),
        "extendSurface" => {
            default(fields, "shape", json!("sameSurface"));
            let (distance, plane) = (fields.remove("distance"), fields.remove("upTo"));
            let end = match (distance, plane) {
                (Some(distance), None) => json!({"type": "distance", "distance": distance}),
                (None, Some(plane)) => json!({"type": "upToSurface", "plane": plane}),
                // Neither or both: no end, which the reader refuses.
                _ => Value::Null,
            };
            fields.insert("end".to_string(), end);
        }
        "meowNurbs" => {
            default(fields, "guides", json!([]));
            default(fields, "fairing", json!("meowNurbs"));
        }
        "freeform" => {
            default(fields, "edges", json!([]));
            default(fields, "edits", json!([]));
            for entry in list(fields.get_mut("edits")) {
                if let Some(frame) = entry.get_mut("frame") {
                    *frame = match frame.get_mut("plane") {
                        Some(plane) => json!({"type": "plane", "plane": plane.take()}),
                        None => json!({"type": frame.take()}),
                    };
                }
            }
        }
        "moveFace" => {
            default(fields, "flip", json!(false));
            default(
                fields,
                "motion",
                json!({"space": "face", "shift": [0.0, 0.0, 0.0], "axis": "z", "angle": 0.0, "factor": 1.0}),
            );
        }
        "draft" => {
            default(fields, "flip", json!(false));
            default(fields, "propagate", json!(false));
        }
        "hole" => {
            let mut shape = Map::new();
            for field in ["diameter", "head", "tipAngle"] {
                shape.insert(field.to_string(), fields.remove(field).unwrap_or_default());
            }
            fields.insert("shape".to_string(), Value::Object(shape));
            if let Some(Value::Object(thread)) = fields.get_mut("thread") {
                let extent = match thread.remove("depth") {
                    None | Some(Value::Null) => json!({"type": "full"}),
                    Some(depth) => json!({"type": "depth", "depth": depth}),
                };
                thread.insert("extent".to_string(), extent);
            }
        }
        "rib" => {
            default(fields, "flip", json!(false));
            if let Some(wall) = fields.get_mut("wall") {
                upgrade_wall(wall);
            }
        }
        _ => {}
    }
    Value::Null
}

/// A sketch as the content of its feature; null for none.
fn sketch_content(sketch: Option<Value>) -> Value {
    match sketch {
        Some(sketch) => json!({"type": "sketch", "sketch": sketch}),
        None => Value::Null,
    }
}

/// The place of the origin of a sketch on Faces, which was no choice.
fn upgrade_origin(origin: &mut Value) {
    if let Value::Object(place) = origin {
        default(place, "ranges", json!([null, null]));
        place.insert("type".to_string(), json!("place"));
    }
}

/// Whether `value` is a reference: an object with a kind and a name.
fn is_reference(value: &Value) -> bool {
    value.get("kind").is_some() && value.get("name").is_some()
}

/// The choice which body the tangential edges of a fillet or a chamfer are read from.
fn upgrade_propagation(fields: &mut Map<String, Value>) {
    default(fields, "propagatesOver", json!("BodyAsRounded"));
    respell(fields, "propagatesOver", |c| c.to_ascii_lowercase());
}

/// The profile and what the feature builds from it: version 1 had the surface among the operations and the wall beside
/// them.
fn upgrade_profile(fields: &mut Map<String, Value>) {
    rename(fields, "regions", "profile");
    let operation = fields.remove("operation").unwrap_or_default();
    let result = match fields.remove("thin") {
        None | Some(Value::Null) if operation == json!("surface") => json!({"type": "surface"}),
        None | Some(Value::Null) => json!({"type": "solid", "operation": upgraded_operation(operation)}),
        Some(mut wall) => {
            upgrade_wall(&mut wall);
            json!({"type": "thin", "operation": upgraded_operation(operation), "wall": wall})
        }
    };
    fields.insert("result".to_string(), result);
}

/// What happens to the bodies a feature makes: `"newBody"`, or the name of the operation with its scope.
fn upgraded_operation(operation: Value) -> Value {
    match operation {
        Value::Object(named) if named.len() == 1 => {
            let (name, scope) = named.into_iter().next().expect("an object of one field has a field");
            json!({"type": name, "scope": scope})
        }
        name => json!({"type": name}),
    }
}

/// The thickness of a wall: the name of its side with the thickness, or with both.
fn upgrade_wall(wall: &mut Value) {
    let Value::Object(named) = wall.take() else {
        return;
    };
    for (name, thickness) in named {
        *wall = match thickness {
            Value::Object(mut both) => {
                both.insert("type".to_string(), json!(name));
                Value::Object(both)
            }
            thickness => json!({"type": name, "thickness": thickness}),
        };
    }
}

/// The seed of a mirror or a pattern: the features if there are any, else the planes if there are any, else the bodies
/// with the operation of their copies. A mirror that merged its bodies added the copies to them.
fn upgrade_seed(fields: &mut Map<String, Value>) {
    let mut take = |field: &str| fields.remove(field).unwrap_or_default();
    let (bodies, features, planes) = (take("bodies"), take("features"), take("planes"));
    let (geometry, merge, operation) = (take("geometry"), take("merge"), take("operation"));
    let holds = |list: &Value| list.as_array().is_some_and(|l| !l.is_empty());
    let geometry = geometry == json!(true);
    let seed = if holds(&features) || geometry {
        json!({"type": "features", "features": features, "geometry": geometry})
    } else if holds(&planes) {
        json!({"type": "planes", "planes": planes})
    } else {
        let operation = match (merge == json!(true), operation) {
            (true, _) => json!({"type": "add", "scope": bodies.clone()}),
            (false, Value::Null) => json!({"type": "newBody"}),
            (false, operation) => upgraded_operation(operation),
        };
        json!({"type": "bodies", "bodies": bodies, "operation": operation})
    };
    fields.insert("seed".to_string(), seed);
}

/// A pattern: linear and circular were two layouts of one feature.
fn upgrade_pattern(fields: &mut Map<String, Value>) {
    upgrade_seed(fields);
    default(fields, "propagate", json!(false));
    let mut layout = fields.remove("layout").unwrap_or_default();
    upgrade_layout(&mut layout);
    if let Value::Object(layout) = layout {
        fields.extend(layout);
    }
    let kind = match fields.get("type").and_then(Value::as_str) {
        Some("linear") => "linearPattern",
        _ => "circularPattern",
    };
    fields.insert("type".to_string(), json!(kind));
    for index in list(fields.get_mut("skip")) {
        upgrade_index(index);
    }
    default(fields, "vary", json!({}));
    let vary = &mut fields["vary"];
    for variation in list(vary.get_mut("variations")) {
        upgrade_number(&mut variation["number"]);
        if let Value::Object(variation) = variation {
            split_pair(variation, "increments");
        }
    }
    for instance in list(vary.get_mut("modified")) {
        upgrade_index(&mut instance["index"]);
        for value in list(instance.get_mut("values")) {
            upgrade_number(&mut value[1]);
            *value = json!({"feature": value[0], "number": value[1], "value": value[2]});
        }
        if let Value::Object(instance) = instance {
            split_pair(instance, "place");
        }
    }
    if let Value::Object(vary) = vary {
        default(vary, "variations", json!([]));
        default(vary, "modified", json!([]));
    }
}

/// The layout of a pattern of a part or of an assembly.
fn upgrade_layout(layout: &mut Value) {
    for direction in ["first", "second"] {
        let Some(Value::Object(direction)) = layout.get_mut(direction) else {
            continue;
        };
        if let Some(Value::Object(own)) = direction.get_mut("direction")
            && own.contains_key("spacing")
        {
            // The second arm of a circular pattern with a spacing of its own.
            default(own, "increment", json!(0.0));
            continue;
        }
        if direction.contains_key("spacing") {
            default(direction, "increment", json!(0.0));
        }
        if direction.contains_key("direction") {
            default(direction, "varySketch", json!(false));
        }
        if let Some(Value::Object(up_to)) = direction.get_mut("upTo") {
            let given = match up_to.remove("countGiven") {
                Some(Value::Bool(true)) => "count",
                _ => "spacing",
            };
            up_to.insert("given".to_string(), json!(given));
        }
    }
}

/// The index of an instance: a pair.
fn upgrade_index(index: &mut Value) {
    *index = json!({"first": index[0], "second": index[1]});
}

/// The pair `field` as the fields `first` and `second`; both null where there is no pair.
fn split_pair(fields: &mut Map<String, Value>, field: &str) {
    let pair = fields.remove(field).unwrap_or_default();
    fields.insert("first".to_string(), pair[0].clone());
    fields.insert("second".to_string(), pair[1].clone());
}

/// A number of a seed that can vary: a parameter of the feature or a dimension.
fn upgrade_number(number: &mut Value) {
    if let Some(parameter) = number.get_mut("parameter") {
        upgrade_parameter(parameter);
        *number = json!({"type": "parameter", "parameter": number["parameter"]});
    } else if let Some(dimension) = number.get("dimension") {
        *number = json!({"type": "dimension", "dimension": dimension});
    }
}

/// Per parameter with indices the names of its indices, in the order version 1 listed them. `radius` was the name of
/// `size` while a fillet had no other.
const PARAMETER_INDICES: [(&str, &[&str]); 18] = [
    ("size", &["set"]),
    ("radius", &["set"]),
    ("chamferFirst", &["set"]),
    ("chamferSecond", &["set"]),
    ("chamferAngle", &["set"]),
    ("controlSize", &["set", "control"]),
    ("controlRho", &["set", "control"]),
    ("controlFraction", &["set", "control"]),
    ("endOffset", &["side"]),
    ("spacing", &["direction"]),
    ("count", &["direction"]),
    ("increment", &["direction"]),
    ("upToOffset", &["direction"]),
    ("modifiedPlace", &["entry", "direction"]),
    ("vector", &["axis"]),
    ("moveOffset", &["entry", "axis"]),
    ("moveWeight", &["entry"]),
    ("moveRadius", &["entry"]),
];

/// Which number of a feature: its name, with its index or the list of its indices where it has some.
fn upgrade_parameter(parameter: &mut Value) {
    let Value::Object(named) = &*parameter else {
        *parameter = json!({"type": parameter.take()});
        return;
    };
    let Some((name, indices)) = named.iter().next() else {
        return;
    };
    let Some((_, names)) = PARAMETER_INDICES.iter().find(|(n, _)| n == name) else {
        return;
    };
    let mut fields = Map::new();
    let name = if name == "radius" { "size" } else { name };
    fields.insert("type".to_string(), json!(name));
    match (names, indices) {
        ([one], index) => {
            fields.insert((*one).to_string(), index.clone());
        }
        (several, indices) => {
            for (k, field) in several.iter().enumerate() {
                fields.insert((*field).to_string(), indices[k].clone());
            }
        }
    }
    *parameter = Value::Object(fields);
}

/// Everywhere in the parameters of a feature: a planar face chosen as a plane, which had a form of its own before a
/// construction plane could be chosen as well.
fn upgrade_choices(value: &mut Value) {
    match value {
        Value::Object(fields) => {
            if fields.get("type") == Some(&json!("onFace")) {
                fields.insert("type".to_string(), json!("on"));
                rename(fields, "face", "reference");
            }
            fields.values_mut().for_each(upgrade_choices);
        }
        Value::Array(entries) => entries.iter_mut().for_each(upgrade_choices),
        Value::Null | Value::Bool(_) | Value::Number(_) | Value::String(_) => {}
    }
}

#[cfg(test)]
mod tests {
    use super::super::{FeatureFile, PART_FORMAT};
    use super::*;

    /// A reference of the file to the name `n`.
    fn on(n: u32) -> Value {
        json!({"kind": "Face", "name": n})
    }

    /// The feature with the parameters and the content `fields` as version 1 wrote it, upgraded.
    fn upgraded(mut fields: Value) -> Value {
        fields["name"] = json!(0);
        fields["suppressed"] = json!(false);
        let mut file = json!({"format": PART_FORMAT, "version": VERSION_1, "features": [fields]});
        upgrade_part(&mut file);
        assert_eq!(file["version"], json!(FILE_VERSION));
        file["features"][0].take()
    }

    /// Asserts that the parameters `old` of version 1 become `new`, and that the current reader takes them.
    fn assert_becomes(old: Value, new: Value) {
        let feature = upgraded(old);
        assert_eq!(feature["spec"], new);
        assert_eq!(feature["content"], Value::Null);
        assert_eq!(
            feature["drivers"],
            json!([]),
            "a feature written before drivers has none"
        );
        serde_json::from_value::<FeatureFile>(feature).expect("a feature of the current version");
    }

    #[test]
    fn a_profile_and_its_operation_become_a_result() {
        let extent = json!({"type": "oneSide", "end": {"type": "blind", "length": 5.0}});
        let extrude = |operation: Value, thin: Value| json!({"type": "extrude", "regions": [on(1)], "extent": extent, "flip": false, "operation": operation, "thin": thin});
        let current = |result: Value| {
            json!({"type": "extrude", "profile": [on(1)], "extent": extent, "flip": false, "result": result,
                "start": {"type": "sketch"}})
        };
        for (operation, thin, result) in [
            (
                json!("newBody"),
                Value::Null,
                json!({"type": "solid", "operation": {"type": "newBody"}}),
            ),
            (json!("surface"), Value::Null, json!({"type": "surface"})),
            (
                json!({"add": [on(2)]}),
                Value::Null,
                json!({"type": "solid", "operation": {"type": "add", "scope": [on(2)]}}),
            ),
            (
                json!("newBody"),
                json!({"front": 2.0}),
                json!({"type": "thin", "operation": {"type": "newBody"}, "wall": {"type": "front", "thickness": 2.0}}),
            ),
            (
                json!({"remove": [on(2)]}),
                json!({"twoSides": {"front": 1.0, "back": 2.0}}),
                json!({"type": "thin", "operation": {"type": "remove", "scope": [on(2)]},
                    "wall": {"type": "twoSides", "front": 1.0, "back": 2.0}}),
            ),
        ] {
            assert_becomes(extrude(operation, thin), current(result));
        }
        // A wall with a surface as the operation was refused and still is.
        let malformed = upgraded(extrude(json!("surface"), json!({"front": 2.0})));
        assert!(serde_json::from_value::<FeatureFile>(malformed).is_err());
    }

    #[test]
    fn an_end_up_to_a_plane_is_one_up_to_a_face_and_without_an_offset_it_has_none() {
        let plane = json!({"type": "base", "plane": "Top"});
        let extrude = |extent: Value| json!({"type": "extrude", "regions": [on(1)], "extent": extent, "flip": false, "operation": "newBody"});
        let extent =
            json!({"type": "twoSides", "first": {"type": "upToFace", "plane": plane}, "second": {"type": "upToNext"}});
        let current = json!({"type": "twoSides", "first": {"type": "upToFace", "face": plane, "offset": 0.0},
            "second": {"type": "upToNext", "offset": 0.0}});
        assert_eq!(upgraded(extrude(extent))["spec"]["extent"], current);
        let given = json!({"type": "oneSide", "end": {"type": "upToVertex", "vertex": on(2), "offset": 3.0}});
        assert_eq!(upgraded(extrude(given.clone()))["spec"]["extent"], given);
        let through = json!({"type": "oneSide", "end": {"type": "throughAll"}});
        assert_eq!(upgraded(extrude(through.clone()))["spec"]["extent"], through);
    }

    #[test]
    fn what_was_left_out_is_the_default_of_its_time() {
        let solid = json!({"type": "solid", "operation": {"type": "newBody"}});
        assert_becomes(
            json!({"type": "sweep", "regions": [on(1)], "path": [on(2)], "operation": "newBody"}),
            json!({"type": "sweep", "profile": [on(1)], "path": [on(2)], "twist": 0.0, "result": solid}),
        );
        assert_becomes(
            json!({"type": "loft", "regions": [on(1)], "operation": "newBody"}),
            json!({"type": "loft", "profile": [on(1)], "connections": [], "guides": [], "influence": "toNextSharp",
                "radial": false, "result": solid}),
        );
        assert_becomes(
            json!({"type": "chamfer", "sets": [], "propagate": true}),
            json!({"type": "chamfer", "sets": [], "propagate": true, "propagatesOver": "bodyAsRounded", "corner": "face"}),
        );
        assert_becomes(
            json!({"type": "deleteFace", "faces": [on(1)]}),
            json!({"type": "deleteFace", "faces": [on(1)], "option": "delete"}),
        );
        assert_becomes(
            json!({"type": "meowNurbs", "boundary": [], "strength": 0.5}),
            json!({"type": "meowNurbs", "boundary": [], "strength": 0.5, "guides": [], "fairing": "meowNurbs"}),
        );
        let plane = json!({"type": "base", "plane": "Top"});
        assert_becomes(
            json!({"type": "draft", "neutral": plane, "faces": [on(1)], "angle": 0.1}),
            json!({"type": "draft", "neutral": plane, "faces": [on(1)], "angle": 0.1, "flip": false, "propagate": false}),
        );
    }

    #[test]
    fn a_move_of_faces_without_a_motion_has_the_neutral_one() {
        let feature = upgraded(json!({"type": "moveFace", "faces": [on(1)], "distance": 2.0}));
        let file: FeatureFile = serde_json::from_value(feature).expect("a feature of the current version");
        let pm_protocol::feature::FeatureSpec::MoveFace { flip, motion, .. } = file.spec else {
            panic!("a move of faces");
        };
        let neutral = pm_features::FaceMotion::NEUTRAL;
        assert!(!flip);
        assert_eq!(motion.space, pm_protocol::feature::MotionSpace::Face);
        assert_eq!(motion.axis, crate::form::wire_coordinate(neutral.axis));
        assert_eq!(
            (motion.shift, motion.angle, motion.factor),
            (neutral.shift.into(), neutral.angle, neutral.factor)
        );
    }

    #[test]
    fn a_fillet_keeps_its_choices_under_their_present_names() {
        let current = |overflow: &str| {
            json!({"type": "fillet", "sets": [{"targets": [on(1)], "size": 3.0, "controls": []}], "propagate": true,
                "propagatesOver": "bodyAsGiven", "overflow": overflow, "sizeKind": "radius",
                "crossSection": {"type": "circular"}, "transition": "straight"})
        };
        let old = |more: Value| {
            let mut old = json!({"type": "fillet", "sets": [{"targets": [on(1)], "radius": 3.0}], "propagate": true,
                "propagatesOver": "BodyAsGiven"});
            old.as_object_mut()
                .expect("an object")
                .extend(more.as_object().expect("an object").clone());
            old
        };
        assert_becomes(old(json!({})), current("byConvexity"));
        assert_becomes(old(json!({"overflow": "KeepSurface"})), current("keepSurface"));
        assert_becomes(old(json!({"keepsEdges": true})), current("keepEdge"));
        assert_becomes(
            old(json!({"keepsEdges": true, "overflow": "KeepSurface"})),
            current("keepSurface"),
        );
    }

    #[test]
    fn a_face_chosen_as_a_plane_is_an_object_chosen_as_one() {
        assert_becomes(
            json!({"type": "plane", "hidden": true, "flip": false,
                "definition": {"type": "offset", "base": {"type": "onFace", "face": on(1)}, "distance": 1.0, "reverse": false}}),
            json!({"type": "plane", "flip": false,
                "definition": {"type": "offset", "base": {"type": "on", "reference": on(1)}, "distance": 1.0, "reverse": false}}),
        );
        for (line, current) in [
            (on(1), json!({"type": "on", "reference": on(1)})),
            (
                json!({"type": "base", "axis": "X"}),
                json!({"type": "base", "axis": "X"}),
            ),
        ] {
            let definition =
                |line: Value| json!({"type": "atAngle", "line": line, "from": null, "angle": 0.5, "reverse": false});
            assert_becomes(
                json!({"type": "plane", "hidden": false, "flip": false, "definition": definition(line)}),
                json!({"type": "plane", "flip": false, "definition": definition(current)}),
            );
        }
        // The line of a plane across it stays the reference it is.
        let across = json!({"type": "normalToLine", "line": on(1), "point": {"type": "origin"}});
        assert_becomes(
            json!({"type": "plane", "hidden": false, "flip": false, "definition": across}),
            json!({"type": "plane", "flip": false, "definition": across}),
        );
    }

    #[test]
    fn the_seed_of_a_mirror_is_one_of_its_kinds() {
        let plane = json!({"type": "base", "plane": "Front"});
        let new_body = json!({"type": "newBody"});
        for (old, seed) in [
            (
                json!({}),
                json!({"type": "bodies", "bodies": [on(1)], "operation": new_body}),
            ),
            (
                json!({"merge": true}),
                json!({"type": "bodies", "bodies": [on(1)], "operation": {"type": "add", "scope": [on(1)]}}),
            ),
            (
                json!({"features": [4], "geometry": true}),
                json!({"type": "features", "features": [4], "geometry": true}),
            ),
            (json!({"planes": [on(3)]}), json!({"type": "planes", "planes": [on(3)]})),
        ] {
            let mut mirror = json!({"type": "mirror", "plane": plane, "bodies": [on(1)]});
            mirror
                .as_object_mut()
                .expect("an object")
                .extend(old.as_object().expect("an object").clone());
            assert_becomes(
                mirror,
                json!({"type": "mirror", "plane": plane, "seed": seed, "propagate": false}),
            );
        }
    }

    #[test]
    fn a_pattern_is_a_feature_of_its_layout() {
        let axis = json!({"type": "base", "axis": "X"});
        let seed = json!({"type": "bodies", "bodies": [on(1)], "operation": {"type": "newBody"}});
        let direction = json!({"direction": axis, "flip": false, "spacing": 2.0, "count": 3,
            "upTo": {"reference": on(2), "offset": 0.5, "reverseOffset": false, "countGiven": true}});
        assert_becomes(
            json!({"type": "pattern", "bodies": [on(1)], "skip": [[2, 1]],
                "layout": {"type": "linear", "first": direction, "second": null, "seedOnly": false},
                "vary": {"variations": [{"feature": 4, "number": {"parameter": "distance"}, "increments": [1.0, 2.0]}],
                    "modified": [{"index": [2, 1], "values": [[4, {"dimension": 5}, 7.0]]}]}}),
            json!({"type": "linearPattern", "seed": seed, "skip": [{"first": 2, "second": 1}], "propagate": false,
                "first": {"direction": axis, "flip": false, "spacing": 2.0, "count": 3, "increment": 0.0, "varySketch": false,
                    "upTo": {"reference": on(2), "offset": 0.5, "reverseOffset": false, "given": "count"}},
                "second": null, "seedOnly": false,
                "vary": {"variations": [{"feature": 4, "number": {"type": "parameter", "parameter": {"type": "distance"}},
                        "first": 1.0, "second": 2.0}],
                    "modified": [{"index": {"first": 2, "second": 1}, "first": null, "second": null,
                        "values": [{"feature": 4, "number": {"type": "dimension", "dimension": 5}, "value": 7.0}]}]}}),
        );
        let arm = json!({"spacing": {"type": "instance", "angle": 0.5}, "count": 2});
        let current_arm = json!({"spacing": {"type": "instance", "angle": 0.5}, "count": 2, "increment": 0.0});
        assert_becomes(
            json!({"type": "pattern", "bodies": [on(1)], "skip": [],
                "layout": {"type": "circular", "axis": axis, "flip": true, "first": arm,
                    "second": {"type": "own", "direction": arm}}}),
            json!({"type": "circularPattern", "seed": seed, "skip": [], "propagate": false, "axis": axis, "flip": true,
                "first": current_arm, "second": {"type": "own", "direction": current_arm},
                "vary": {"variations": [], "modified": []}}),
        );
    }

    #[test]
    fn the_end_of_an_extension_the_shape_of_a_hole_and_the_frame_of_an_entry_are_choices() {
        let plane = json!({"type": "base", "plane": "Top"});
        assert_becomes(
            json!({"type": "extendSurface", "edges": [on(1)], "distance": 3.0}),
            json!({"type": "extendSurface", "edges": [on(1)], "shape": "sameSurface",
                "end": {"type": "distance", "distance": 3.0}}),
        );
        assert_becomes(
            json!({"type": "extendSurface", "edges": [on(1)], "shape": "soft", "upTo": plane}),
            json!({"type": "extendSurface", "edges": [on(1)], "shape": "soft",
                "end": {"type": "upToSurface", "plane": plane}}),
        );
        let neither = upgraded(json!({"type": "extendSurface", "edges": [on(1)]}));
        assert!(serde_json::from_value::<FeatureFile>(neither).is_err());
        let hole = |thread: Value| {
            json!({"type": "hole", "locations": [on(1)], "diameter": 5.0, "head": {"type": "plain"}, "tipAngle": 2.0,
                "start": "part", "end": {"type": "throughAll"}, "flip": false, "scope": [], "thread": thread})
        };
        let current = |thread: Value| {
            json!({"type": "hole", "locations": [on(1)],
                "shape": {"diameter": 5.0, "head": {"type": "plain"}, "tipAngle": 2.0},
                "start": "part", "end": {"type": "throughAll"}, "flip": false, "scope": [], "thread": thread})
        };
        assert_becomes(hole(Value::Null), current(Value::Null));
        for (depth, extent) in [
            (json!({}), json!({"type": "full"})),
            (json!({"depth": 4.0}), json!({"type": "depth", "depth": 4.0})),
        ] {
            let mut thread = json!({"majorDiameter": 6.0, "pitch": 1.0});
            thread
                .as_object_mut()
                .expect("an object")
                .extend(depth.as_object().expect("an object").clone());
            assert_becomes(
                hole(thread),
                current(json!({"majorDiameter": 6.0, "pitch": 1.0, "extent": extent})),
            );
        }
        let entry = |frame: Value| {
            json!({"degree": [3, 3], "spans": [1, 1], "points": [[0, 0]], "frame": frame, "offset": [0.0, 0.0, 1.0],
                "radius": 0.0, "enabled": true})
        };
        for (frame, current) in [
            (json!("world"), json!({"type": "world"})),
            (json!({"plane": plane}), json!({"type": "plane", "plane": plane})),
        ] {
            assert_becomes(
                json!({"type": "freeform", "faces": [on(1)], "degree": [3, 3], "spans": [1, 1], "edits": [entry(frame)]}),
                json!({"type": "freeform", "faces": [on(1)], "degree": [3, 3], "spans": [1, 1], "edges": [],
                    "edits": [entry(current)]}),
            );
        }
    }

    #[test]
    fn the_header_stands_apart_and_a_driver_names_its_number_by_fields() {
        for (old, new) in [
            (json!("extent"), json!({"type": "extent"})),
            (json!({"radius": 1}), json!({"type": "size", "set": 1})),
            (
                json!({"controlRho": [1, 2]}),
                json!({"type": "controlRho", "set": 1, "control": 2}),
            ),
            (
                json!({"endOffset": "second"}),
                json!({"type": "endOffset", "side": "second"}),
            ),
            (
                json!({"modifiedPlace": [0, "first"]}),
                json!({"type": "modifiedPlace", "entry": 0, "direction": "first"}),
            ),
            (
                json!({"moveOffset": [3, "z"]}),
                json!({"type": "moveOffset", "entry": 3, "axis": "z"}),
            ),
        ] {
            let feature = upgraded(
                json!({"type": "pipeCut", "edges": [], "faces": [], "radius": 1.0, "hidden": false,
                "drivers": [{"number": old, "expression": "h"}]}),
            );
            assert_eq!(feature["drivers"], json!([{"number": new, "expression": "h"}]));
            assert_eq!(
                feature["spec"],
                json!({"type": "pipeCut", "edges": [], "faces": [], "radius": 1.0})
            );
            serde_json::from_value::<FeatureFile>(feature).expect("a feature of the current version");
        }
    }

    #[test]
    fn a_feature_written_before_hiding_is_shown_and_its_sketch_lies_beside_its_parameters() {
        let placement = json!({"type": "base", "plane": "Top"});
        let sketch = json!({"points": [1, 2]});
        let feature = upgraded(json!({"type": "sketch", "placement": placement, "flip": false, "sketch": sketch}));
        assert_eq!(feature["hidden"], json!(false));
        assert_eq!(
            feature["spec"],
            json!({"type": "sketch", "placement": placement, "flip": false})
        );
        assert_eq!(feature["content"], json!({"type": "sketch", "sketch": sketch}));
        // A copy holds its sketch, a move none.
        let origin = json!({"face": 0, "uv": [1.0, 2.0]});
        for (result, content) in [
            (
                json!({"type": "copy", "sketch": sketch}),
                json!({"type": "sketch", "sketch": sketch}),
            ),
            (json!({"type": "link"}), Value::Null),
        ] {
            let feature = upgraded(json!({"type": "transformSketch", "result": result,
                "placement": {"type": "faces", "faces": [on(1)], "origin": origin}}));
            assert_eq!(feature["spec"]["result"], result["type"]);
            assert_eq!(feature["content"], content);
            assert_eq!(
                feature["spec"]["placement"]["origin"],
                json!({"type": "place", "face": 0, "uv": [1.0, 2.0], "ranges": [null, null]})
            );
        }
    }

    #[test]
    fn a_cage_and_its_matches_lie_beside_the_parameters_of_their_feature() {
        let cage = json!({"vertices": [1]});
        let matches = json!([{"chain": [1, 2], "target": [on(1)], "continuity": "g1"}]);
        let content = |matches: Value| json!({"type": "cage", "cage": cage, "matches": matches});
        let feature = upgraded(json!({"type": "subd", "cage": cage}));
        assert_eq!(feature["spec"], json!({"type": "subd", "faces": "merged"}));
        assert_eq!(feature["content"], content(json!([])));
        let feature = upgraded(json!({"type": "subd", "faces": "perCageFace", "cage": cage, "matches": matches}));
        assert_eq!(feature["spec"], json!({"type": "subd", "faces": "perCageFace"}));
        assert_eq!(feature["content"], content(matches));
    }

    #[test]
    fn what_no_version_had_is_refused_after_the_upgrade_too() {
        let unknown = upgraded(json!({"type": "deleteBody", "bodies": [on(1)], "colour": "red"}));
        assert!(serde_json::from_value::<FeatureFile>(unknown).is_err());
    }

    #[test]
    fn a_file_of_another_version_stays_as_it_is() {
        let mut later = json!({"format": PART_FORMAT, "version": FILE_VERSION + 1, "features": [{"regions": []}]});
        let before = later.clone();
        upgrade_part(&mut later);
        assert_eq!(later, before);
    }
}
