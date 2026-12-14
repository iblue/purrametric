//! The mates of an old assembly as mates of this kernel. An old mate becomes the mate of this kernel whose equations on
//! the elements of this kernel are the old equations, and it is translated only where it holds at the translated
//! poses, the placements of the components after the whole old regeneration.
//!
//! | Old kind | Mate of the kernel | Fields the old kind reads |
//! |---|---|---|
//! | `coincident` | concentric where the old pairing gives two axes, or a point and an axis; distance 0 where it gives the axis of a round face and a plane; coincident otherwise | `a`, `b`, `flip` |
//! | `concentric`, `parallel`, `perpendicular`, `tangent` | the same kind | `a`, `b`, `flip` |
//! | `distance` | distance \|`distance`\|; with both `min` and `max`, not translated yet | `a`, `b`, `flip`, `distance`, `min`, `max` |
//! | `angle` | angle, `angle` in radians; with both `min` and `max`, their range in radians as limits, between two planes only | `a`, `b`, `flip`, `angle`, `min`, `max` |
//! | `lock` | lock of the two occurrences as a whole, its relative pose taken from the translated poses | `a`, `b` |
//! | `width` | width: the tab `a` and, with `a2`, its second face; the groove `b`, `b2` | `a`, `a2`, `b`, `b2`, `flip` |
//! | `gear` | gear: ratio \|q\|, reverse where q < 0, of the signed ratio the old mate held (`applied.held.q`: `ratio`, or the ratio of the radii without one, negated by `flip`) | `a`, `b`, `ratio`, `flip` |
//! | `screw` | concentric and screw: the old screw also held the axes in line; pitch \|`pitch`\|, reverse for a left-hand thread, where `flip` and the sign of `pitch` disagree | `a`, `b`, `pitch`, `flip` |
//! | `symmetric` | not translated yet: symmetric about `plane` | `a`, `b`, `plane`, `flip` |
//! | `slot` | not translated yet: slot of the ends `b`, `b2`, along by `at`: free, `center` the share ½, `distance`, `percent` a share | `a`, `b`, `b2`, `flip`, `at`, `distance`, `percent` |
//! | `path` | not translated yet: path, free | `a`, `b` |
//! | `cam` | not translated yet: cam of the one face `b` | `a`, `b`, `flip` |
//! | `profileCenter` | not translated yet: profile centre at `offset`; the old centre of a face's profile is the middle of its corners, this kernel's the centroid of its region | `a`, `b`, `offset`, `flip` |
//! | `hinge` | not translated yet: hinge of the axes and the planes `a2`, `b2`; its limits are a signed turn from where the hinge put it, this kernel's an angle between stops | `a`, `b`, `a2`, `b2`, `angleA`, `angleB`, `flip`, `min`, `max` |
//! | `rackPinion` | not translated yet: its sign and the direction `dir` of a planar rack are told in the old directions of its elements, which the file does not give | `a`, `b`, `dir`, `distance`, `flip` |
//! | `linearCoupler` | not translated yet: its ratio's sign is told in the old directions of its elements | `a`, `b`, `ratio`, `flip` |
//! | `universalJoint` | not translated yet: its pins are held in frames of the old faces, which the file does not give | `a`, `b` |
//!
//! A field of a mate that its old kind does not read (one of a kind the mate was switched from) is judged without
//! being taken. No file of the corpus or of the download folder has a kind that is not translated yet.
//!
//! A reference is a face of a component by its old name (`F2.S.e12@F2.1`, the face `F2.S.e12` of the part of the
//! insert F2; one mark per level of nesting), or a standard plane (`{"kind": "std", "id"}`), the base plane of the
//! assembly in its plane. The marks decode to the occurrence path; the face of this kernel is the one at the located
//! point of the old face (of a name with several pieces the first, which the old mate took), carried into the
//! coordinates of the definition at the end of the path by the placement the component had before the mate (the
//! block `located` of the mate gives it, `placed`, per component by the outermost mark of its faces' names). A lock
//! takes the occurrence of each face as a whole, which needs no located point. An edge,
//! a vertex, a world axis, a plane feature and an object of a sketch are not translated yet as references of a mate.
//!
//! The alignment is the old `sign` (`applied.sign`) where both elements are planes (planar faces, whose outward
//! normals both kernels share, or base planes, whose normal this kernel may give the other way than the old standard
//! plane), and otherwise, like the side, the one under which the mate is nearer to holding at the stored poses, as for
//! a mate the user adds: a line and the axis of a round face may run the other way here than in the earlier kernel.
//! `flip` chose what the sign and the poses show; `applied.swapped` only says that the old mate solved its sides the
//! other way round, which the kinds it applies to do not tell apart.
//!
//! Each translated mate is added and the assembly solved: where the solve moves a component beyond the constraint
//! resolution or does not find the new mates holding (or redundant), they are taken out again and the mate is not
//! translated.

use std::cmp::Ordering;

use pm_assembly::{
    Alignment, AssemblyDocument, BaseGeometry, DefinitionId, ElementKind, MateElement, MateKind, MateReference,
    MateSettings, MateStatus, OccurrencePath, OccurrenceReference, Pose,
};
use pm_features::{Located, Need, State};
use pm_naming::Name;
use pm_numerics::{
    CONSTRAINT_RESOLUTION, Comparison, Transform, Vec3, classify, compare_exact, larger_exact, largest_exact,
    smaller_exact,
};
use serde_json::Value;

use super::{Inserts, placement};
use crate::document::{Fields, OldFeature, vec3};
use crate::sketch::{standard_frame, standard_plane};
use crate::{TranslationError, locate, reference};

/// The kind of an old mate that gives none: the old mate's default.
const DEFAULT_KIND: &str = "coincident";

/// Every field an old mate reads, of whatever kind, besides `kind`.
const MATE_FIELDS: [&str; 18] = [
    "a", "b", "a2", "b2", "plane", "angleA", "angleB", "flip", "distance", "angle", "min", "max", "ratio", "pitch",
    "dir", "at", "percent", "offset",
];

/// Per old kind of mate the fields of [`MATE_FIELDS`] its equations read.
const READS: [(&str, &[&str]); 20] = [
    ("coincident", &["a", "b", "flip"]),
    ("concentric", &["a", "b", "flip"]),
    ("parallel", &["a", "b", "flip"]),
    ("perpendicular", &["a", "b", "flip"]),
    ("tangent", &["a", "b", "flip"]),
    ("distance", &["a", "b", "flip", "distance", "min", "max"]),
    ("angle", &["a", "b", "flip", "angle", "min", "max"]),
    ("lock", &["a", "b"]),
    ("width", &["a", "a2", "b", "b2", "flip"]),
    ("gear", &["a", "b", "ratio", "flip"]),
    ("screw", &["a", "b", "pitch", "flip"]),
    ("symmetric", &["a", "b", "plane", "flip"]),
    ("slot", &["a", "b", "b2", "flip", "at", "distance", "percent"]),
    ("path", &["a", "b"]),
    ("cam", &["a", "b", "flip"]),
    ("profileCenter", &["a", "b", "offset", "flip"]),
    (
        "hinge",
        &["a", "b", "a2", "b2", "angleA", "angleB", "flip", "min", "max"],
    ),
    ("rackPinion", &["a", "b", "dir", "distance", "flip"]),
    ("linearCoupler", &["a", "b", "ratio", "flip"]),
    ("universalJoint", &["a", "b"]),
];

/// A reference of an old mate as this kernel refers to it.
#[derive(Clone, Debug)]
struct Side {
    /// The reference.
    reference: MateReference,
    /// The kind of its element.
    kind: ElementKind,
    /// Where the element's direction is the old one: +1 the same, −1 the other way (the base plane Front for the old
    /// top plane); none where this kernel may give it either way (a line, the axis of a round face, a circle).
    direction: Option<f64>,
}

/// The form an old mate took an element in: a plane, an axis (of a line, a circle or a round face) or a point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Form {
    /// A plane: a planar face, a base plane, a circle with a plane.
    Plane,
    /// An axis; `round` for that of a cylinder, a cone or a torus.
    Axis {
        /// The axis of a round face.
        round: bool,
    },
    /// A point: a vertex, the centre of a circle with a point.
    Point,
}

/// The forms the old mates took the elements of the kinds `a` and `b` in: a planar element as a plane, a line and
/// a round face as an axis, a point as a point, and a circle in the form of the other side (its plane with a plane,
/// its centre with a point, its axis otherwise).
///
/// # Errors
/// [`TranslationError::Unsupported`] for an element the old mates took in no form: a sphere, a free surface or
/// curve.
fn paired(a: ElementKind, b: ElementKind) -> Result<(Form, Form), TranslationError> {
    // The form of an element by itself; none for a circle, which takes the other side's.
    let own = |kind: ElementKind| match kind {
        ElementKind::Plane => Ok(Some(Form::Plane)),
        ElementKind::Line => Ok(Some(Form::Axis { round: false })),
        ElementKind::Cylinder | ElementKind::Cone | ElementKind::Torus => Ok(Some(Form::Axis { round: true })),
        ElementKind::Point => Ok(Some(Form::Point)),
        ElementKind::Circle => Ok(None),
        other => Err(TranslationError::Unsupported(format!(
            "a {other:?} in a mate, which the earlier kernel took in no form"
        ))),
    };
    let circle = |other: Option<Form>| match other {
        Some(Form::Plane) => Form::Plane,
        Some(Form::Point) => Form::Point,
        Some(Form::Axis { .. }) | None => Form::Axis { round: false },
    };
    let (fa, fb) = (own(a)?, own(b)?);
    Ok((fa.unwrap_or_else(|| circle(fb)), fb.unwrap_or_else(|| circle(fa))))
}

/// The kind of this kernel an old coincident mate of the elements `a` and `b` becomes ([`paired`]): a concentric
/// where the old mate made two axes coincide or put a point on an axis, a distance 0 where it put the axis of a round
/// face into a plane, a coincident otherwise (two planes, a point in a plane, two points, a line in a plane).
///
/// # Errors
/// Those of [`paired`].
fn coincident(
    a: MateReference,
    b: MateReference,
    ka: ElementKind,
    kb: ElementKind,
) -> Result<MateKind, TranslationError> {
    Ok(match paired(ka, kb)? {
        (Form::Axis { .. } | Form::Point, Form::Axis { .. }) | (Form::Axis { .. }, Form::Point) => {
            MateKind::Concentric { a, b }
        }
        (Form::Axis { round: true }, Form::Plane) | (Form::Plane, Form::Axis { round: true }) => {
            MateKind::Distance { a, b, distance: 0.0 }
        }
        _ => MateKind::Coincident { a, b },
    })
}

/// Translates the old mate `f` into mates of the root of `document`, whose components of the old inserts are
/// `inserts`, and adds them: suppressed where the old mate did nothing (`suppressed`), else checked to hold at the
/// stored poses.
///
/// # Preconditions
/// The components of `document` lie at the old placements after the whole regeneration.
///
/// # Errors
/// [`TranslationError::Unsupported`] for a kind, a reference or an option not translated yet, and for mates that do
/// not hold at the stored poses; [`TranslationError::Unresolved`] for a reference whose component, located point,
/// placement before the mate or face of this kernel is missing; [`TranslationError::Malformed`] for a mate that does
/// not have the form of the format; that of [`OldFeature::unread`]. The document is unchanged then.
///
/// # Cost
/// A regeneration of the document, per reference of a face a search of the faces of its definition, and per mate
/// added a solve of the assembly.
pub(super) fn translate(
    document: &mut AssemblyDocument,
    inserts: &Inserts,
    f: &OldFeature<'_>,
    suppressed: bool,
) -> Result<(), TranslationError> {
    let kind = f.text("kind").unwrap_or(DEFAULT_KIND);
    let reads = READS
        .iter()
        .find(|(k, _)| *k == kind)
        .map(|(_, reads)| *reads)
        .ok_or_else(|| TranslationError::Malformed(format!("a mate of the kind {kind}")))?;
    // The fields of the other kinds, which the old kind did not read.
    let others: Vec<&str> = MATE_FIELDS
        .iter()
        .copied()
        .filter(|field| !reads.contains(field))
        .collect();
    f.unused(&others);
    document.regenerate();
    let settings = settings(document, inserts, f, kind)?;
    f.unread()?;
    added(document, settings, suppressed, f.id())
}

/// The mates of this kernel the old mate `f` of kind `kind` becomes (see the module), with their references
/// resolved in `document`.
///
/// # Errors
/// As [`translate`].
fn settings(
    document: &AssemblyDocument,
    inserts: &Inserts,
    f: &OldFeature<'_>,
    kind: &str,
) -> Result<Vec<MateSettings>, TranslationError> {
    let reached = |key: &str, reach: Reach| {
        side(document, inserts, f, key, reach)?
            .ok_or_else(|| TranslationError::Malformed(format!("a mate without {key}")))
    };
    let required = |key: &str| reached(key, Reach::Object);
    let plain = |kind: MateKind| MateSettings {
        kind,
        alignment: None,
        side: None,
        limits: None,
    };
    match kind {
        "coincident" | "concentric" | "parallel" | "perpendicular" | "tangent" | "distance" | "angle" => {
            // `flip` chose the alignment or the side, which the old sign or the poses give.
            f.unused(&["flip"]);
            let (a, b) = (required("a")?, required("b")?);
            let alignment = alignment(f, &a, &b)?;
            let (ka, kb) = (a.kind, b.kind);
            let (ra, rb) = (a.reference, b.reference);
            let (kind, limits) = match kind {
                "coincident" => (coincident(ra, rb, ka, kb)?, None),
                "concentric" => (MateKind::Concentric { a: ra, b: rb }, None),
                "parallel" => (MateKind::Parallel { a: ra, b: rb }, None),
                "perpendicular" => (MateKind::Perpendicular { a: ra, b: rb }, None),
                "tangent" => (MateKind::Tangent { a: ra, b: rb }, None),
                "distance" => {
                    if limits(f)?.is_some() {
                        return Err(TranslationError::Unsupported(
                            "the limits of an old distance, whose side needs the old directions".to_string(),
                        ));
                    }
                    let distance = f.number("distance", 0.0)?.abs();
                    (MateKind::Distance { a: ra, b: rb, distance }, None)
                }
                _ => {
                    let degrees = f.number("angle", 0.0)?;
                    let limits = limits(f)?;
                    if limits.is_some() && alignment.is_none() {
                        return Err(TranslationError::Unsupported(
                            "the limits of an old angle between elements whose directions this kernel may give the \
                             other way"
                                .to_string(),
                        ));
                    }
                    let angle = MateKind::Angle {
                        a: ra,
                        b: rb,
                        angle: degrees.to_radians(),
                    };
                    (angle, limits.map(|(lo, hi)| (lo.to_radians(), hi.to_radians())))
                }
            };
            Ok(vec![MateSettings {
                kind,
                alignment,
                side: None,
                limits,
            }])
        }
        "lock" => {
            // A lock relates the occurrences as a whole: the objects its references name only tell which.
            Ok(vec![plain(MateKind::Lock {
                a: reached("a", Reach::Occurrence)?.reference,
                b: reached("b", Reach::Occurrence)?.reference,
                relative: Pose::IDENTITY,
            })])
        }
        "width" => {
            // `flip` chose the alignment of the tab, which the poses give.
            f.unused(&["flip"]);
            let a2 = side(document, inserts, f, "a2", Reach::Object)?.map(|s| s.reference);
            Ok(vec![plain(MateKind::Width {
                a: required("a")?.reference,
                a2,
                b: required("b")?.reference,
                b2: required("b2")?.reference,
            })])
        }
        "gear" => {
            let q = held(f, "gear", "q")?;
            // The flip is in the sign of the ratio the old mate held, and the ratio of the file, where it has one, in
            // its size.
            f.unused(&["flip"]);
            if let Some(ratio) = f.get("ratio") {
                let ratio = ratio
                    .as_f64()
                    .ok_or_else(|| TranslationError::Unsupported(format!("the gear ratio {ratio}")))?;
                if compare_exact(
                    ratio,
                    q.abs(),
                    "the old gear held the ratio of its field, signed by its flip",
                ) != Ordering::Equal
                {
                    return Err(TranslationError::Malformed(format!(
                        "a gear of the ratio {ratio} that held {q}"
                    )));
                }
            }
            let reverse = match compare_exact(q, 0.0, "the sign of the ratio the old gear held") {
                Ordering::Less => true,
                Ordering::Greater => false,
                Ordering::Equal => {
                    return Err(TranslationError::Malformed("a gear that held the ratio 0".to_string()));
                }
            };
            Ok(vec![plain(MateKind::Gear {
                a: required("a")?.reference,
                b: required("b")?.reference,
                ratio: q.abs(),
                reverse,
            })])
        }
        "screw" => {
            let pitch = f.number("pitch", 0.0)?;
            let right = match compare_exact(pitch, 0.0, "the sign of a pitch given in the file") {
                Ordering::Greater => true,
                Ordering::Less => false,
                Ordering::Equal => {
                    return Err(TranslationError::Malformed("a screw of the pitch 0".to_string()));
                }
            };
            let reverse = right == f.flag("flip");
            let (a, b) = (required("a")?.reference, required("b")?.reference);
            Ok(vec![
                plain(MateKind::Concentric {
                    a: a.clone(),
                    b: b.clone(),
                }),
                plain(MateKind::Screw {
                    a,
                    b,
                    pitch: pitch.abs(),
                    reverse,
                }),
            ])
        }
        other => Err(TranslationError::Unsupported(format!(
            "an old mate of the kind {other}, not translated yet"
        ))),
    }
}

/// The range of the old mate `f` where it has both `min` and `max` (in the unit of its measure), sorted; none
/// where it lacks one, which the old mate then did not take.
///
/// # Errors
/// [`TranslationError::Unsupported`] for an expression instead of a number.
fn limits(f: &OldFeature<'_>) -> Result<Option<(f64, f64)>, TranslationError> {
    if f.get("min").is_none() || f.get("max").is_none() {
        f.unused(&["min", "max"]);
        return Ok(None);
    }
    let (min, max) = (f.number("min", 0.0)?, f.number("max", 0.0)?);
    Ok(Some((
        smaller_exact(
            min,
            max,
            "the bounds of a range given in the file, sorted as the old mate sorted them",
        ),
        larger_exact(
            min,
            max,
            "the bounds of a range given in the file, sorted as the old mate sorted them",
        ),
    )))
}

/// The alignment of the old mate `f` between the sides `a` and `b`: its old sign, turned per side whose direction runs
/// against the old one, where both sides are planes whose directions this kernel knows; none otherwise, to be chosen
/// at the stored poses.
///
/// # Errors
/// [`TranslationError::Malformed`] for a sign that is not ±1.
fn alignment(f: &OldFeature<'_>, a: &Side, b: &Side) -> Result<Option<Alignment>, TranslationError> {
    let planes = matches!((a.kind, b.kind), (ElementKind::Plane, ElementKind::Plane));
    let (Some(da), Some(db), true) = (a.direction, b.direction, planes) else {
        return Ok(None);
    };
    let Some(sign) = f.located().and_then(|l| l.get("applied")).and_then(|a| a.get("sign")) else {
        return Ok(None);
    };
    let sign = sign
        .as_f64()
        .ok_or_else(|| TranslationError::Malformed(format!("the sign {sign}")))?;
    match compare_exact(
        sign * da * db,
        0.0,
        "the old sign and the turns of the directions are ±1",
    ) {
        Ordering::Greater => Ok(Some(Alignment::Aligned)),
        Ordering::Less => Ok(Some(Alignment::AntiAligned)),
        Ordering::Equal => Err(TranslationError::Malformed("a mate of the sign 0".to_string())),
    }
}

/// The value `key` of what the old mate `f` of the kind `kind` held (`applied.held`).
///
/// # Errors
/// [`TranslationError::Unresolved`] where the block `located` does not give it.
fn held(f: &OldFeature<'_>, kind: &str, key: &str) -> Result<f64, TranslationError> {
    f.located()
        .and_then(|l| l.get("applied"))
        .and_then(|a| a.get("held"))
        .filter(|h| h.get("kind").and_then(Value::as_str) == Some(kind))
        .and_then(|h| h.get(key))
        .and_then(Value::as_f64)
        .ok_or_else(|| TranslationError::Unresolved(format!("the {key} the old {kind} of {} held", f.id())))
}

/// What a reference of an old mate names in this kernel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reach {
    /// The object: the face at the located point of the old face.
    Object,
    /// The occurrence of the component the old face lies in, as a whole.
    Occurrence,
}

/// The reference `key` of the old mate `f` resolved in `document` as far as `reach` (see the module); none where the
/// mate has none.
///
/// # Errors
/// As [`translate`].
fn side(
    document: &AssemblyDocument,
    inserts: &Inserts,
    f: &OldFeature<'_>,
    key: &str,
    reach: Reach,
) -> Result<Option<Side>, TranslationError> {
    if let Some(name) = f.text(key) {
        return face(document, inserts, f, name, reach).map(Some);
    }
    let Some(object) = f.object(key) else {
        return match f.get(key) {
            None => Ok(None),
            Some(value) => Err(TranslationError::Malformed(format!("the reference {key} = {value}"))),
        };
    };
    match object.text("kind") {
        Some("std") => base_plane(&object).map(Some),
        Some("face") => {
            let name = object
                .text("id")
                .ok_or_else(|| TranslationError::Malformed(format!("the face {key} without an id")))?;
            face(document, inserts, f, name, reach).map(Some)
        }
        other => Err(TranslationError::Unsupported(format!(
            "a reference of the kind {other:?} in a mate, not translated yet"
        ))),
    }
}

/// The base plane of the assembly in the plane of the old standard plane `object` (`{"kind": "std", "id"}`), with
/// the way its normal runs against the old one.
///
/// # Errors
/// [`TranslationError::Malformed`] for another id.
fn base_plane(object: &Fields<'_>) -> Result<Side, TranslationError> {
    let id = object.text("id").unwrap_or_default();
    let (Some(plane), Some(old)) = (standard_plane(id), standard_frame(id)) else {
        return Err(TranslationError::Malformed(format!("the standard plane {id}")));
    };
    let direction = match compare_exact(
        old.z().dot(plane.normal()),
        0.0,
        "the normals of the standard and the base planes are unit axes, parallel to each other",
    ) {
        Ordering::Greater => 1.0,
        Ordering::Less => -1.0,
        Ordering::Equal => unreachable!("a standard plane lies in the base plane of its id"),
    };
    Ok(Side {
        reference: MateReference::Assembly(BaseGeometry::Plane(plane)),
        kind: ElementKind::Plane,
        direction: Some(direction),
    })
}

/// The face of this kernel the old face `name` of a component that the mate `f` names (see the module), or with
/// [`Reach::Occurrence`] the occurrence of its component as a whole.
///
/// # Errors
/// [`TranslationError::Unresolved`] where its component is not translated and, for the face, where the block
/// `located` of the mate does not give its point or its component's placement, or no face of this kernel lies at the
/// point; [`TranslationError::Unsupported`] for a face of a copy of a component.
fn face(
    document: &AssemblyDocument,
    inserts: &Inserts,
    f: &OldFeature<'_>,
    name: &str,
    reach: Reach,
) -> Result<Side, TranslationError> {
    let (path, unit) = occurrence(inserts, name)?;
    if reach == Reach::Occurrence {
        return Ok(Side {
            reference: MateReference::On(OccurrenceReference { path, reference: None }),
            kind: ElementKind::Occurrence,
            direction: None,
        });
    }
    let located = f.located();
    let at = located
        .and_then(|l| l.get("faces"))
        .and_then(|faces| faces.get(name))
        .and_then(Value::as_array)
        .ok_or_else(|| TranslationError::Unresolved(format!("the face {name} of {} is not located", f.id())))?
        .first()
        .ok_or_else(|| TranslationError::Unresolved(format!("the old assembly has no face {name}")))?
        .get("at")
        .and_then(vec3)
        .ok_or_else(|| TranslationError::Unresolved(format!("the face {name} has no located point")))?;
    let placed = located
        .and_then(|l| l.get("placed"))
        .and_then(|p| p.get(unit))
        .ok_or_else(|| {
            TranslationError::Unresolved(format!(
                "the placement of {unit} before the mate {} is not located",
                f.id()
            ))
        })?;
    let placed = placement(placed, unit)?;
    let unresolved = |what: String| TranslationError::Unresolved(format!("{name}: {what}"));
    let whole = OccurrenceReference {
        path: path.clone(),
        reference: None,
    };
    let resolved = document
        .resolve(&whole, Need::One)
        .map_err(|e| unresolved(format!("{e:?}")))?;
    let state: &State = resolved.state.ok_or_else(|| unresolved("no part".to_string()))?;
    let top = document
        .component(path.first())
        .map_err(|e| unresolved(format!("{e:?}")))?
        .pose;
    // The occurrence in the component's own coordinates, then placed as the component lay before the mate.
    let before = resolved.pose.then(&top.inverse()).then(&placed);
    // The part of the component was translated apart: which of its features made the old face is not known here, so
    // faces equally near stay apart (none of them is told by its maker).
    let found = locate::face_at(state, before.inverse().apply_point(at), &[])?;
    let element = MateElement::of_located(state, Located::Face(found))
        .map_err(|e| unresolved(format!("{e:?}")))?
        .ok_or_else(|| unresolved("a face without an element".to_string()))?;
    let kind = element.kind();
    Ok(Side {
        reference: MateReference::On(OccurrenceReference {
            path,
            reference: Some(reference(state, state.world().face(found).name().clone())?),
        }),
        kind,
        // The outward normal of a planar face is the old one; this kernel may give a line or an axis the other way.
        direction: matches!(kind, ElementKind::Plane).then_some(1.0),
    })
}

/// The occurrence path of the old face `name` of a component (`<face>@<insert>.1`, a mark per level of nesting,
/// the outermost last) among `inserts`, and the outermost mark, by which the block `located` of a mate keys the
/// placement of the component.
///
/// # Errors
/// [`TranslationError::Unresolved`] for a mark that names no translated insert; [`TranslationError::Unsupported`]
/// for a copy of an insert; [`TranslationError::Malformed`] for a name without marks or one that ends in an
/// assembly.
fn occurrence<'n>(inserts: &Inserts, name: &'n str) -> Result<(OccurrencePath, &'n str), TranslationError> {
    let marks: Vec<&str> = name.split('@').skip(1).collect();
    let unit = *marks
        .last()
        .ok_or_else(|| TranslationError::Malformed(format!("the face {name} of no component")))?;
    let mut level = inserts;
    let mut path: Vec<Name> = Vec::new();
    for mark in marks.iter().rev() {
        let (id, copy) = mark
            .rsplit_once('.')
            .ok_or_else(|| TranslationError::Malformed(format!("the mark {mark} of {name}")))?;
        let inserted = level
            .get(id)
            .ok_or_else(|| TranslationError::Unresolved(format!("{name}: {id} is no insert translated")))?;
        if copy != "1" {
            return Err(TranslationError::Unsupported(format!(
                "{name}: the copy {copy} of {id}"
            )));
        }
        path.push(inserted.component.clone());
        match &inserted.inner {
            Some(inner) => level = inner,
            None => return Ok((OccurrencePath::new(path), unit)),
        }
    }
    Err(TranslationError::Malformed(format!(
        "{name} names an assembly, no face of a part"
    )))
}

/// Adds the mates `settings` of the old mate `id` to the root of `document`, suppressed with `suppressed`; a mate
/// that is not suppressed must hold where the components lie (see the module).
///
/// # Errors
/// [`TranslationError::Unsupported`] for a mate the kernel does not take or that does not hold. The document is
/// unchanged then.
fn added(
    document: &mut AssemblyDocument,
    settings: Vec<MateSettings>,
    suppressed: bool,
    id: &str,
) -> Result<(), TranslationError> {
    let mut trial = document.clone();
    let unsupported = |what: String| TranslationError::Unsupported(format!("the mate {id}: {what}"));
    let stored: Vec<(Name, Pose, DefinitionId)> = trial
        .root_assembly()
        .components()
        .iter()
        .map(|c| (c.name.clone(), c.pose, c.definition))
        .collect();
    let mut names = Vec::new();
    for s in settings {
        names.push(trial.add_mate(s).map_err(|e| unsupported(format!("{e:?}")))?);
    }
    if suppressed {
        for name in &names {
            trial
                .suppress_mate(name, true)
                .expect("the mate was just added to the root");
        }
    }
    trial.regenerate();
    let solution = trial
        .mate_solution(trial.root())
        .expect("a regenerated assembly holds its solution");
    let failed: Vec<String> = solution
        .mates
        .iter()
        .filter(|(_, status)| {
            !matches!(
                status,
                MateStatus::Holds | MateStatus::Redundant | MateStatus::Suppressed
            )
        })
        .map(|(name, status)| format!("{} {status:?}", name.to_text()))
        .collect();
    if !failed.is_empty() {
        return Err(unsupported(format!(
            "does not hold at the old placements: {}",
            failed.join(", ")
        )));
    }
    for (name, was, definition) in &stored {
        let now = trial.component(name).expect("adding a mate removes no component").pose;
        let moved = displacement(&trial, *definition, was, &now);
        match classify(moved, CONSTRAINT_RESOLUTION) {
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => {
                return Err(unsupported(format!(
                    "the solve moves {} by {moved} from its old placement",
                    name.to_text()
                )));
            }
        }
    }
    *document = trial;
    Ok(())
}

/// How far a component of the definition `id` moves from the pose `from` to the pose `to`: the longest path of a
/// corner of the box of the definition, which bounds that of every point of it; of the origin of the definition for
/// a definition without bodies.
fn displacement(document: &AssemblyDocument, id: DefinitionId, from: &Pose, to: &Pose) -> f64 {
    let bounds = document.occurrence_box(id, &Transform::IDENTITY);
    let corners: Vec<Vec3> = if bounds.is_empty() {
        vec![Vec3::ZERO]
    } else {
        bounds.corners().to_vec()
    };
    let paths = corners
        .iter()
        .map(|&c| (to.apply_point(c) - from.apply_point(c)).length());
    largest_exact(
        paths,
        0.0,
        "the paths of the corners, of which the longest bounds the motion",
    )
}

#[cfg(test)]
mod tests;
