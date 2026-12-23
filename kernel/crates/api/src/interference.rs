//! Interference detection on the wire: the solids of a part handed to the check of the operations
//! ([`pm_operations::interference`]), or the occurrences of an assembly to the check of the assembly
//! ([`AssemblyDocument::interference`]), their pairs turned into their views, and the region of a pair into meshes and
//! polylines for its view. The kernel decides and measures; the UI only lists and draws what comes here.

use pm_analysis::MeshQuality;
use pm_analysis::prelude::*;
use pm_assembly::{AssemblyDocument, InterferenceOptions, OccurrencePath, OccurrenceSolid};
use pm_features::State;
use pm_geometric_algorithms::prelude::*;
use pm_naming::Name;
use pm_numerics::{Transform, Vec3};
use pm_operations::{
    Contact, InterferenceCache, InterferenceItem, InterferenceSolid, Meeting, PairRegion, Undecided, interference,
    pair_region,
};
use pm_protocol::interference::{
    AssemblyInterferenceView, BodyInterferenceView, BodyPairView, ContactView, InterferenceOptionsView,
    InterferenceRegionView, MeetingView, OccurrencePairView, OccurrenceSolidView, RegionMeshView,
};
use pm_protocol::{EnvelopeWriter, NameId};
use pm_topology::{BodyId, BodyKind, FaceId, World};

use crate::errors::{Refusal, error_view};
use crate::measure::bodies_asked;
use crate::names::NameTable;
use crate::sketch::flat;

/// Why a request of interference detection is refused.
#[derive(Clone, Debug, PartialEq)]
pub enum InterferenceRefusal {
    /// A body asked for is a sheet: only solids share volume. Its code is `Interference.NotSolid`, with the body.
    NotSolid(Name),
    /// The pair whose region was asked for could not be classified. Its code is that of the undecided pair in the
    /// list of pairs (`Interference.Undecided.…`).
    Undecided(Undecided),
}

/// Which solids among the bodies `bodies` of `state` share volume and, with `contacts`, which touch: every pair of
/// them by [`interference`], each at the identity in the one world of the part.
///
/// # Parameters
/// - `state`: the state whose bodies are checked.
/// - `bodies`: the names of the bodies, as the session numbered them; empty for every solid of `state`, whose sheets
///   are then passed over.
/// - `contacts`: whether pairs that only touch are listed too.
/// - `cache`: the results of the last check, reused for the pairs of the same versions of the world and replaced.
/// - `names`: the names of the session.
///
/// # Returns
/// The solids checked in the order of the state, and the pairs, sorted by the first body, then the second.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name that is no body of `state`;
/// [`InterferenceRefusal::NotSolid`] for a sheet among `bodies`.
///
/// # Cost
/// That of [`interference`] over the solids.
pub fn body_interference_view(
    state: &State,
    bodies: &[NameId],
    contacts: bool,
    cache: &mut InterferenceCache,
    names: &mut NameTable,
) -> Result<BodyInterferenceView, Refusal> {
    let solids = solids_asked(state, bodies, names)?;
    let world = state.world();
    let checked: Vec<InterferenceSolid<'_>> = solids.iter().map(|&body| InterferenceSolid { world, body }).collect();
    let items: Vec<InterferenceItem> = (0..solids.len()).map(at_rest).collect();
    let name = |body: BodyId| world.body(body).name().clone();
    let mut pairs = Vec::new();
    for pair in interference(&checked, &[], &items, contacts, cache) {
        let (a, b) = (names.id(&name(solids[pair.a])), names.id(&name(solids[pair.b])));
        for meeting in meeting_views(&pair.meeting, names) {
            pairs.push(BodyPairView { a, b, meeting });
        }
    }
    Ok(BodyInterferenceView {
        solids: solids.iter().map(|&body| names.id(&name(body))).collect(),
        pairs,
    })
}

/// The solid `solid` of a check of a part: in the world of the part as it lies, checked against every other.
fn at_rest(solid: usize) -> InterferenceItem {
    InterferenceItem {
        solid,
        frame: None,
        motion: Transform::IDENTITY,
        group: None,
    }
}

/// The region the bodies `a` and `b` of `state` share and where they touch, as meshes and polylines in world
/// coordinates ([`region_view`]).
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave, a name that is no body of `state`, or one body
/// asked twice; [`InterferenceRefusal::NotSolid`] for a sheet; [`InterferenceRefusal::Undecided`] where the
/// classification of the pair fails.
///
/// # Cost
/// The classification of the pair ([`pair_region`]) and the meshes of its faces.
pub fn body_region_view(
    state: &State,
    (a, b): (NameId, NameId),
    quality: MeshQuality,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> Result<InterferenceRegionView, Refusal> {
    let [a, b] = [a, b].map(|body| solids_asked(state, &[body], names));
    let (a, b) = (a?[0], b?[0]);
    if a == b {
        return Err(Refusal::BadRequest(
            "the region of a pair is that of two different bodies".into(),
        ));
    }
    let world = state.world();
    let solids = [a, b].map(|body| InterferenceSolid { world, body });
    let region = pair_region(&solids, &[], &[at_rest(0), at_rest(1)])
        .map_err(|undecided| Refusal::Interference(InterferenceRefusal::Undecided(undecided)))?;
    Ok(region_view(&region, quality, writer))
}

/// Which solids of the occurrences of `scope` of `document` share volume and, with the option, which touch: the check
/// of [`AssemblyDocument::interference`] on the wire.
///
/// # Parameters
/// - `document`: the assembly, regenerated.
/// - `scope`: the occurrences checked, each with those under it; empty for every occurrence.
/// - `options`: what is listed and which solids are taken.
/// - `cache`: the results of the last check, reused for the pairs of the same versions of the worlds and replaced.
/// - `names`: the names of the session.
///
/// # Returns
/// The solids checked in the order of the tree, and the pairs, sorted by the first solid, then the second.
///
/// # Errors
/// [`Refusal::Assembly`] with [`pm_assembly::AssemblyError::ComponentLost`] for a path of `scope` that names no
/// occurrence.
///
/// # Cost
/// That of [`AssemblyDocument::interference`], and a lookup of a name per name of the paths of the solids.
pub fn assembly_interference_view(
    document: &AssemblyDocument,
    scope: &[OccurrencePath],
    options: InterferenceOptionsView,
    cache: &mut InterferenceCache,
    names: &mut NameTable,
) -> Result<AssemblyInterferenceView, Refusal> {
    let options = InterferenceOptions {
        contacts: options.contacts,
        sub_assemblies_as_components: options.sub_assemblies,
        multi_body: options.multi_body,
        hidden: options.hidden,
    };
    let check = document
        .interference(scope, options, cache)
        .map_err(Refusal::Assembly)?;
    let mut pairs = Vec::new();
    for pair in &check.pairs {
        let (a, b) = (
            occurrence_solid_view(&pair.a, names),
            occurrence_solid_view(&pair.b, names),
        );
        for meeting in meeting_views(&pair.meeting, names) {
            pairs.push(OccurrencePairView {
                a: a.clone(),
                b: b.clone(),
                meeting,
            });
        }
    }
    Ok(AssemblyInterferenceView {
        solids: check
            .solids
            .iter()
            .map(|solid| occurrence_solid_view(solid, names))
            .collect(),
        pairs,
    })
}

/// The region the solids `a` and `b` of occurrences of `document` share and where they touch, as meshes and
/// polylines in the root's coordinates ([`region_view`]).
///
/// # Errors
/// [`Refusal::BadRequest`] for one solid asked twice; [`Refusal::Assembly`] with the errors of
/// [`AssemblyDocument::interference_region`].
///
/// # Cost
/// The classification of the pair ([`AssemblyDocument::interference_region`]) and the meshes of its faces.
pub fn assembly_region_view(
    document: &AssemblyDocument,
    (a, b): (&OccurrenceSolid, &OccurrenceSolid),
    quality: MeshQuality,
    writer: &mut EnvelopeWriter,
) -> Result<InterferenceRegionView, Refusal> {
    if a == b {
        return Err(Refusal::BadRequest(
            "the region of a pair is that of two different solids".into(),
        ));
    }
    let region = document.interference_region(a, b).map_err(Refusal::Assembly)?;
    Ok(region_view(&region, quality, writer))
}

/// The wire form of a solid of an occurrence.
fn occurrence_solid_view(solid: &OccurrenceSolid, names: &mut NameTable) -> OccurrenceSolidView {
    OccurrenceSolidView {
        path: solid.path.names().iter().map(|name| names.id(name)).collect(),
        body: names.id(&solid.body),
    }
}

/// The bodies of `state` asked for in `bodies`, in the order of the state, all solids where `bodies` is empty.
///
/// # Errors
/// As [`bodies_asked`]; [`InterferenceRefusal::NotSolid`] for a sheet named in `bodies`.
fn solids_asked(state: &State, bodies: &[NameId], names: &NameTable) -> Result<Vec<BodyId>, Refusal> {
    let world = state.world();
    let asked = bodies_asked(state, bodies, names)?;
    let solid = |body: BodyId| world.body(body).kind() == BodyKind::Solid;
    if bodies.is_empty() {
        return Ok(asked.into_iter().filter(|&body| solid(body)).collect());
    }
    match asked.iter().find(|&&body| !solid(body)) {
        Some(&sheet) => Err(Refusal::Interference(InterferenceRefusal::NotSolid(
            world.body(sheet).name().clone(),
        ))),
        None => Ok(asked),
    }
}

/// The views of how two solids meet: one for what they share and one for where they touch beside it, or one for
/// why that is undecided.
///
/// # Cost
/// O(objects of an undecided pair).
fn meeting_views(meeting: &Meeting, names: &mut NameTable) -> Vec<MeetingView> {
    match meeting {
        Meeting::Decided { shared, contact } => shared
            .iter()
            .map(|shared| MeetingView::Interference {
                volume: shared.volume,
                centroid: shared.centroid.into(),
                min: shared.bounds.min.into(),
                max: shared.bounds.max.into(),
            })
            .chain(contact.iter().map(|contact| MeetingView::Contact {
                contact: match *contact {
                    Contact::Point => ContactView::Point,
                    Contact::Curve { length } => ContactView::Curve { length },
                    Contact::Area { area } => ContactView::Area { area },
                },
            }))
            .collect(),
        Meeting::Undecided(undecided) => vec![MeetingView::Undecided {
            error: error_view(undecided, names),
        }],
    }
}

/// The region of a pair as the view of the pair draws it, in the common frame: a mesh per face of the region and per
/// face of contact, a polyline per curve of contact, and the points of contact.
///
/// # Cost
/// The meshes of the faces at `quality`, the polylines of the curves at its chord and angle, and one transformed
/// point per point of them.
fn region_view(pair: &PairRegion, quality: MeshQuality, writer: &mut EnvelopeWriter) -> InterferenceRegionView {
    let motion = &pair.motion;
    let carried = |points: &[Vec3]| points.iter().map(|&p| motion.apply_point(p)).collect::<Vec<Vec3>>();
    let contacts = &pair.region.contacts;
    let curves = contacts
        .curves
        .iter()
        .map(|c| {
            let line = c.curve.polyline(c.t0, c.t1, quality.chord(), Some(quality.angle()));
            writer.push_f32(&flat(&carried(&line), None))
        })
        .collect();
    InterferenceRegionView {
        shared: meshes(&pair.world, &pair.region.faces, motion, quality, writer),
        areas: meshes(&pair.world, &contacts.faces, motion, quality, writer),
        curves,
        points: writer.push_f32(&flat(&carried(&contacts.points), None)),
    }
}

/// The meshes of `faces` of `world` carried by the rigid `motion`: points and normals moved, and the triangles turned
/// where the motion is a mirror, so that they stay counterclockwise seen from outside.
///
/// # Cost
/// The meshes of the faces, in parallel ([`AnalysisWorld::meshes`]), one transformed point and normal per point.
fn meshes(
    world: &World,
    faces: &[FaceId],
    motion: &Transform,
    quality: MeshQuality,
    writer: &mut EnvelopeWriter,
) -> Vec<RegionMeshView> {
    world
        .meshes(faces, quality)
        .into_iter()
        .map(|mesh| {
            let points: Vec<Vec3> = mesh.points.iter().map(|&p| motion.apply_point(p)).collect();
            let normals: Vec<Vec3> = mesh.normals.iter().map(|&n| motion.apply_direction(n)).collect();
            let mut triangles = mesh.triangles.clone();
            if motion.is_mirror() {
                for corners in triangles.as_chunks_mut::<3>().0 {
                    corners.swap(1, 2);
                }
            }
            RegionMeshView {
                positions: writer.push_f32(&flat(&points, None)),
                normals: writer.push_f32(&flat(&normals, None)),
                triangles: writer.push_u32(&triangles),
            }
        })
        .collect()
}

#[cfg(test)]
#[path = "interference_tests.rs"]
mod tests;
