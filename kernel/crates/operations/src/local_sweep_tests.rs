//! Sweeps of the local operation ([`crate::OperationsWorld::local_operation`]) over a ball united with a column: each
//! of their faces moved along its normal over a range of distances, with and without rounds on the edges between
//! them, each against the general case. The general case is the solid built with the face already moved: the ball and
//! the column apart, the face moved on its own primitive (the radius of the ball, the radius of the column, its start
//! or its end), the two united, and every edge between the same two faces rounded with the same radius where such an
//! edge exists. A case passes where the operation gives the solids of the general case (their number and, solid by
//! solid, volume and area, each passing the full check), or fails where the general case cannot be built. Volume,
//! area and counts do not depend on how the solid lies: where the general case does not build as the case lies and
//! the operation gives solids, they are compared with the general case built in another orientation. Where the
//! general case shows a face that the solid before the move does not have (the start of a column that lies inside
//! the ball), the solid does not determine the result: the operation cannot know that face, and a failure or any
//! solid that passes the full check is right.
//!
//! [`explore`] runs the whole sweep, chosen by the environment, and prints it; [`fuzz`] draws layouts from a seed (any
//! ball, any column, any direction) and runs every face of each over random distances. The tests of this module run a
//! bounded part of it with every build: the layouts whose cases all pass, over [`GATE_DISTANCES`].

use std::collections::VecDeque;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use pm_analysis::prelude::*;
use pm_errors::BugPayload;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, Frame, Law, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Transform, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BlendSide, BodyId, BodyRef, EdgeId, FaceId, World};

use crate::boolean_tests::{ball_in, column_on, name_all};
use crate::prelude::*;
use crate::{BlendCell, BlendChainSpec, BlendOptions, BoolOp, FaceImage, Propagation, SectionCourses, SkinCell};

/// A ball and a column, as they are united.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Layout {
    /// The centre of the ball.
    pub centre: Vec3,
    /// The radius of the ball.
    pub radius: f64,
    /// The centre of the start of the column.
    pub start: Vec3,
    /// The direction from the start of the column to its end, a unit vector.
    pub along: Vec3,
    /// A direction perpendicular to `along`: where the seam of the side of the column lies.
    pub seam: Vec3,
    /// The radius of the column.
    pub width: f64,
    /// The length of the column.
    pub length: f64,
}

/// A face of the ball or of the column, by what it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Part {
    /// The sphere of the ball.
    Sphere,
    /// The side of the column.
    Side,
    /// The start of the column.
    Start,
    /// The end of the column.
    End,
}

impl Layout {
    /// The layout with the face `part` moved by `distance` along its normal out of the material. A primitive whose
    /// face has moved through it is gone: its radius or its length is not positive then
    /// ([`Layout::has_ball`], [`Layout::has_column`]).
    pub(crate) fn moved(self, part: Part, distance: f64) -> Layout {
        let mut moved = self;
        match part {
            Part::Sphere => moved.radius += distance,
            Part::Side => moved.width += distance,
            Part::Start => {
                moved.start = self.start - self.along * distance;
                moved.length += distance;
            }
            Part::End => moved.length += distance,
        }
        moved
    }

    /// Whether the ball is there: its radius is positive.
    fn has_ball(self) -> bool {
        self.radius > 0.0
    }

    /// Whether the column is there: its radius and its length are positive.
    fn has_column(self) -> bool {
        self.width > 0.0 && self.length > 0.0
    }

    /// The layout turned by the rotation that takes the axes x, y, z to `axes`.
    pub(crate) fn turned(self, axes: [Vec3; 3]) -> Layout {
        let turn = |v: Vec3| axes[0] * v.x + axes[1] * v.y + axes[2] * v.z;
        Layout {
            centre: turn(self.centre),
            start: turn(self.start),
            along: turn(self.along),
            seam: turn(self.seam),
            ..self
        }
    }

    /// The ball and the column united, each where it is there ([`Layout::has_ball`], [`Layout::has_column`]): one
    /// solid, two where they lie apart, none where neither is there. The ball is named after 1, the column after 2.
    pub(crate) fn united(self, world: &mut World) -> Result<Vec<BodyId>, String> {
        self.united_about(world, Vec3::Z, Vec3::X)
    }

    /// [`Layout::united`] with the sphere of the ball in the frame about `axis` from `x`: its poles on that axis
    /// through the centre.
    pub(crate) fn united_about(self, world: &mut World, axis: Vec3, x: Vec3) -> Result<Vec<BodyId>, String> {
        let ball = self.has_ball().then(|| {
            let frame = Frame::new(self.centre, axis, x).expect("the axis of the ball is not parallel to its x");
            ball_in(world, 1, frame, self.radius)
        });
        let column = self.has_column().then(|| {
            let frame = Frame::new(self.start, self.along, self.seam).expect("the seam is not parallel to the axis");
            column_on(world, 2, frame, self.width, self.length)
        });
        let bodies = match (ball, column) {
            (Some(ball), Some(column)) => {
                world
                    .boolean(ball, &[column], BoolOp::Unite)
                    .map_err(|error| format!("unite: {error:?}"))?
                    .bodies
            }
            (one, other) => one.into_iter().chain(other).collect(),
        };
        name_all(world);
        Ok(bodies)
    }

    /// The faces of `body` that are `part` and no blend.
    pub(crate) fn faces(self, world: &World, body: BodyId, part: Part) -> Vec<FaceId> {
        world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_none())
            .filter(|f| match (part, f.surface()) {
                (Part::Sphere, Surface::Sphere(_)) | (Part::Side, Surface::Cylinder(_)) => true,
                (Part::Start, Surface::Plane(_)) => f.normal(f.inner_point()).dot(self.along) < 0.0,
                (Part::End, Surface::Plane(_)) => f.normal(f.inner_point()).dot(self.along) > 0.0,
                _ => false,
            })
            .map(|f| f.id())
            .collect()
    }
}

/// A solid as a sweep builds it: its parts united, and its faces told apart by what they are ([`Assembled::Face`]).
/// A layout of this sweep ([`Layout`]) is one, a ball and a column whose faces are told by [`Part`]; the sweep of Edit
/// Face has a column cut by planes at any angle, and its fuzz solids of any number of pieces.
/// Two solids are equal exactly where their parts are, number by number: equal solids are built alike.
pub(crate) trait Assembled: Clone + PartialEq {
    /// What tells a face of the solid apart from its other faces.
    type Face: Copy + PartialEq + std::fmt::Debug;

    /// Every face the parts of the solid have, whether the solid shows it or hides it.
    fn parts(&self) -> Vec<Self::Face>;

    /// The parts united: one solid, several where they lie apart, none where no part is there.
    ///
    /// # Errors
    /// The failure of the Boolean, as text.
    fn united(&self, world: &mut World) -> Result<Vec<BodyId>, String>;

    /// The faces of `body` that are `part` and no blend.
    fn faces(&self, world: &World, body: BodyId, part: Self::Face) -> Vec<FaceId>;

    /// The edges of `body` between a face that is `a` and one that is `b`.
    fn edges_between(&self, world: &World, body: BodyId, [a, b]: [Self::Face; 2]) -> Vec<EdgeId> {
        let (a, b) = (self.faces(world, body, a), self.faces(world, body, b));
        world
            .body(body)
            .edges()
            .filter(|e| e.faces().any(|f| a.contains(&f.id())) && e.faces().any(|f| b.contains(&f.id())))
            .map(|e| e.id())
            .collect()
    }
}

/// A solid given by reference is that solid: one that is no copy type is handed to the sweep so.
impl<A: Assembled> Assembled for &A {
    type Face = A::Face;

    fn parts(&self) -> Vec<Self::Face> {
        (**self).parts()
    }

    fn united(&self, world: &mut World) -> Result<Vec<BodyId>, String> {
        (**self).united(world)
    }

    fn faces(&self, world: &World, body: BodyId, part: Self::Face) -> Vec<FaceId> {
        (**self).faces(world, body, part)
    }
}

/// A solid of a sweep, built: its parts, the world they were united in and the bodies the union gave there.
#[derive(Clone)]
pub(crate) struct Built<A> {
    pub parts: A,
    pub world: World,
    pub bodies: Vec<BodyId>,
}

impl<A: Assembled> Built<A> {
    /// The solid of `parts`, built in a world of its own ([`Assembled::united`]).
    ///
    /// # Errors
    /// The failure of the Boolean, as text.
    fn of(parts: &A) -> Result<Built<A>, String> {
        let mut world = World::new();
        let bodies = parts.united(&mut world)?;
        Ok(Built {
            parts: parts.clone(),
            world,
            bodies,
        })
    }

    /// Whether any of the bodies has a face that is `part` and no blend.
    fn has(&self, part: A::Face) -> bool {
        self.bodies
            .iter()
            .any(|&body| !self.parts.faces(&self.world, body, part).is_empty())
    }

    /// Whether any of the bodies has an edge between the faces of `pair`.
    fn has_edge_between(&self, pair: [A::Face; 2]) -> bool {
        self.bodies
            .iter()
            .any(|&body| !self.parts.edges_between(&self.world, body, pair).is_empty())
    }
}

/// How many solids [`Solids`] keeps of a kind: more than the faces times the distances of a layout of the sweeps, after
/// which the solid of a case comes again with other rounds.
const KEPT: usize = 64;

/// A solid with rounds by what it is built from: its parts, the pairs of faces whose edges are rounded, the radius.
type Rounds<A> = (A, Vec<[<A as Assembled>::Face; 2]>, f64);

/// Values with the keys they were made for, the last ones made, a failure to make one kept like the value.
type Kept<K, V> = Mutex<VecDeque<(K, Result<V, String>)>>;

/// The solids that the cases of a sweep have in common, each built when a case first asks for it and kept for the cases
/// after it: the union of the parts of a solid ([`Solids::united`]), and that union with its rounds
/// ([`Solids::rounded`]). Building a solid is deterministic, so the solid kept is the one that building it again gives; a
/// case that changes it works on a clone of its world. The failure to build a solid is kept like the solid. An abort is
/// not kept: it leaves through the case that asked, and the next case that asks builds the solid again and aborts too.
///
/// Invariant: each list holds at most [`KEPT`] entries, the last ones built, no two of the same solid unless two threads
/// built it at the same time.
///
/// # Cost
/// A clone of a kept solid is O(1) for its world ([`World`]) and O(bodies).
pub(crate) struct Solids<A: Assembled> {
    united: Kept<A, Built<A>>,
    rounded: Kept<Rounds<A>, Option<Built<A>>>,
}

impl<A: Assembled> Default for Solids<A> {
    fn default() -> Solids<A> {
        Solids {
            united: Mutex::default(),
            rounded: Mutex::default(),
        }
    }
}

/// The value kept under `key` in `kept`, made by `make` and kept where there is none, the oldest dropped beyond
/// [`KEPT`]. `make` runs without the lock: an abort of it leaves the list as it was, and other threads go on.
fn kept_or_made<K: PartialEq, V: Clone>(kept: &Mutex<VecDeque<(K, V)>>, key: K, make: impl FnOnce(&K) -> V) -> V {
    let list = || kept.lock().expect("no thread aborts with the lock");
    if let Some((_, value)) = list().iter().find(|(of, _)| *of == key) {
        return value.clone();
    }
    let value = make(&key);
    let mut list = list();
    if list.len() == KEPT {
        list.pop_front();
    }
    list.push_back((key, value.clone()));
    value
}

impl<A: Assembled> Solids<A> {
    /// The solid of `parts` ([`Assembled::united`]).
    ///
    /// # Errors
    /// The failure of the Boolean, as text.
    pub(crate) fn united(&self, parts: &A) -> Result<Built<A>, String> {
        kept_or_made(&self.united, parts.clone(), Built::of)
    }

    /// The solid of `parts` with every edge between the faces of each pair of `pairs` rounded with `radius`
    /// ([`rounded`]); none where it has no such edge.
    ///
    /// # Errors
    /// The failure of the Boolean or of the blend, as text.
    pub(crate) fn rounded(&self, parts: &A, pairs: &[[A::Face; 2]], radius: f64) -> Result<Option<Built<A>>, String> {
        kept_or_made(
            &self.rounded,
            (parts.clone(), pairs.to_vec(), radius),
            |(parts, pairs, radius)| {
                let mut solid = self.united(parts)?;
                let any = rounded(&mut solid.world, parts, &solid.bodies, pairs, *radius)?;
                Ok(any.then_some(solid))
            },
        )
    }

    /// The solid of `parts` as a case has it before its operation: rounded with `pairs` and `radius` where there are
    /// pairs ([`Solids::rounded`]), sharp where there are none.
    ///
    /// # Errors
    /// The failure of the Boolean or of the blend, as text; that there is no edge to round.
    pub(crate) fn before(&self, parts: &A, pairs: &[[A::Face; 2]], radius: f64) -> Result<Built<A>, String> {
        if pairs.is_empty() {
            return self.united(parts);
        }
        self.rounded(parts, pairs, radius)?
            .ok_or_else(|| "no edge to round".into())
    }
}

impl Assembled for Layout {
    type Face = Part;

    fn parts(&self) -> Vec<Part> {
        vec![Part::Sphere, Part::Side, Part::Start, Part::End]
    }

    fn united(&self, world: &mut World) -> Result<Vec<BodyId>, String> {
        Layout::united(*self, world)
    }

    fn faces(&self, world: &World, body: BodyId, part: Part) -> Vec<FaceId> {
        Layout::faces(*self, world, body, part)
    }
}

fn named(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// The name of every new solid and face of a local operation, as Move Face names them.
pub(crate) fn keep(cell: SkinCell<'_>) -> Name {
    match cell {
        SkinCell::Body => named(Token::Body, 1),
        SkinCell::Face(_, source) => source.clone(),
        SkinCell::Step(_, source) => Name::created(
            named(Token::MoveFace, 1),
            Token::Side,
            source.into_iter().cloned().collect(),
        ),
    }
}

/// Rounds every edge of `bodies` between the faces of each pair of `pairs` with the radius `radius`, in one blend per
/// solid, as a fillet feature names its faces, and along those edges only: a round is the round of the edges between
/// its supports, and does not go on along an edge that continues them tangentially. Whether any edge was rounded.
pub(crate) fn rounded<A: Assembled>(
    world: &mut World,
    layout: A,
    bodies: &[BodyId],
    pairs: &[[A::Face; 2]],
    radius: f64,
) -> Result<bool, String> {
    let section = Arc::new(BlendSection::circular(Law::Constant(radius)));
    let mut any = false;
    for &body in bodies {
        let specs: Vec<BlendChainSpec> = pairs
            .iter()
            .flat_map(|&pair| layout.edges_between(world, body, pair))
            .map(|edge| BlendChainSpec {
                edges: vec![edge],
                section: section.clone(),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            })
            .collect();
        if specs.is_empty() {
            continue;
        }
        any = true;
        let feature = named(Token::Fillet, 1);
        let name = |w: &World, cell: BlendCell| match cell {
            BlendCell::Blend(e) => Some(Name::created(feature.clone(), Token::Blend, vec![w.edge_name(e)?])),
            BlendCell::Corner(v) | BlendCell::End(_, v) => {
                Some(Name::created(feature.clone(), Token::Corner, vec![w.vertex_name(v)?]))
            }
        };
        let built = world
            .blend(
                body,
                &specs,
                BlendOptions {
                    propagation: Propagation::None,
                    ..BlendOptions::default()
                },
                name,
            )
            .map_err(|error| format!("blend: {error:?}"))?;
        world.merge_blended(&built.faces);
        name_all(world);
    }
    Ok(any)
}

/// What is compared of a solid: its volume, its area, and its faces, edges and vertices.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Measure {
    pub volume: f64,
    pub area: f64,
    pub counts: (usize, usize, usize),
}

/// The relative error to which the volume and the area of a solid are measured, a thousandth of what tells two solids
/// apart ([`SAME`]).
const MEASURE_TARGET: f64 = 1e-9;

/// The relative error to which [`judged`] measures at first: a tenth of [`SAME`], fine enough to tell the same solids
/// from others unless they differ by nearly [`SAME`], and a few times cheaper than [`MEASURE_TARGET`].
const ROUGH_TARGET: f64 = SAME / 10.0;

/// The share of L³ and of L², L the diagonal of the box of a solid, that the volume and the area of a solid of the
/// sweeps exceed: a cube fills 0.19 of L³ and has 2 of L², a column ten times as long as wide 0.008 and 0.3. The first
/// quadrature of [`measured`] takes its targets from them; a solid below them is measured again.
const LEAST_VOLUME: f64 = 0.01;

/// See [`LEAST_VOLUME`].
const LEAST_AREA: f64 = 0.1;

/// The relative difference up to which two volumes or areas are the same.
const SAME: f64 = 1e-6;

/// The volume and the area of `body`, each to `target` of itself, from one quadrature for both
/// ([`AnalysisBodyRef::area_and_mass_properties`]) with the targets of a solid of its box that has [`LEAST_VOLUME`] and
/// [`LEAST_AREA`]. Where those are not fine enough for what it measures, or it does not converge, each of the two alone,
/// with the target of its rough value.
///
/// # Errors
/// As text, beginning with the measure that does not converge.
fn measured(body: BodyRef<'_>, target: f64) -> Result<(f64, f64), String> {
    let size = body.bounding_box(&Transform::IDENTITY).diagonal();
    let targets = (
        target * LEAST_AREA * size * size,
        target * LEAST_VOLUME * size * size * size,
    );
    let both = |(area, volume): (f64, f64)| {
        let (area, mass) = body.area_and_mass_properties(area, volume).ok()?;
        Some((mass.volume, area))
    };
    let fine_enough = |&(volume, area): &(f64, f64)| targets.0 <= target * area && targets.1 <= target * volume;
    if let Some(found) = both(targets).filter(fine_enough) {
        return Ok(found);
    }
    // Each alone, from a rough value: which of the two does not converge.
    let rough = body.mass_properties(1.0).map_err(|e| format!("volume: {e:?}"))?.volume;
    let volume = body
        .mass_properties(target * rough.abs())
        .map_err(|e| format!("volume: {e:?}"))?
        .volume;
    let rough = body.area(1.0).map_err(|e| format!("area: {e:?}"))?;
    let area = body.area(target * rough.abs()).map_err(|e| format!("area: {e:?}"))?;
    Ok((volume, area))
}

/// The measures of `bodies` to [`MEASURE_TARGET`], each passing the full check, ordered by the volume.
pub(crate) fn measures(world: &mut World, bodies: &[BodyId]) -> Result<Vec<Measure>, String> {
    measures_to(world, bodies, MEASURE_TARGET)
}

/// [`measures`] to the relative error `target`.
pub(crate) fn measures_to(world: &mut World, bodies: &[BodyId], target: f64) -> Result<Vec<Measure>, String> {
    name_all(world);
    let mut all = Vec::new();
    for &b in bodies {
        let found = world.deep_check(Some(b));
        if !found.is_empty() {
            return Err(format!("the full check: {found:?}"));
        }
        let body = world.body(b);
        let (volume, area) = measured(body, target)?;
        all.push(Measure {
            volume,
            area,
            counts: (body.faces().count(), body.edges().count(), body.vertices().count()),
        });
    }
    all.sort_by(|a, b| a.volume.total_cmp(&b.volume));
    Ok(all)
}

/// A case of the sweep.
#[derive(Clone, Debug)]
pub(crate) struct Case {
    pub layout: Layout,
    /// The pairs of faces whose edges are rounded.
    pub rounds: Vec<[Part; 2]>,
    /// The radius of the rounds.
    pub radius: f64,
    /// The face moved.
    pub part: Part,
    /// By how far, out of the material.
    pub distance: f64,
}

impl Case {
    /// The layout with the face of the case where the case moves it.
    fn moved(&self) -> Layout {
        self.layout.moved(self.part, self.distance)
    }
}

/// How a case of the sweep ends.
#[derive(Clone, Debug)]
pub(crate) enum Outcome {
    /// The solid has no such face, or cannot be built before the move: no case.
    NoCase(String),
    /// The operation gives the solids of the general case: of the solid built with the face moved as the case lies
    /// or, where that does not build, as it lies turned.
    Same,
    /// The operation gives the solids of the general case in volume and area, with other faces, edges or vertices.
    OtherCounts(Vec<Measure>, Vec<Measure>),
    /// Neither the operation nor the general case builds: the error of the operation, that of the general case.
    BothFail(String, String),
    /// The operation fails where the general case builds.
    Fails(String, Vec<Measure>),
    /// The operation builds where the general case does not, in no orientation of the sweep: what it gives, the
    /// failure of the general case.
    OnlyMoved(Result<Vec<Measure>, String>, String),
    /// The operation gives other solids than the general case, or solids that fail the full check.
    Differs(Result<Vec<Measure>, String>, Vec<Measure>),
    /// The operation or the general case aborts.
    Aborts(String),
    /// The general case shows the face `.0` (as its kind of solid writes it), which the solid before the move does
    /// not have: the solid does not determine the result. What the operation gives, a failure or solids that pass the
    /// full check.
    Undetermined(String, Result<Vec<Measure>, String>),
}

impl Outcome {
    /// What the outcome holds, in one line: empty where the operation gives the solids of the general case.
    pub(crate) fn detail(&self) -> String {
        let solids = |measures: &[Measure]| {
            let each: Vec<String> = measures
                .iter()
                .map(|m| format!("{:.3}/{:.3}{:?}", m.volume, m.area, m.counts))
                .collect();
            format!("[{}]", each.join(" + "))
        };
        let given = |moved: &Result<Vec<Measure>, String>| match moved {
            Ok(measures) => solids(measures),
            Err(error) => error.clone(),
        };
        match self {
            Outcome::Same => String::new(),
            Outcome::NoCase(why) => why.clone(),
            Outcome::OtherCounts(moved, general) => format!("{} against {}", solids(moved), solids(general)),
            Outcome::BothFail(error, general) => format!("{error} | the general case: {general}"),
            Outcome::Fails(error, general) => format!("{error} | the general case: {}", solids(general)),
            Outcome::OnlyMoved(moved, general) => format!("{} | the general case: {general}", given(moved)),
            Outcome::Differs(moved, general) => format!("{} against {}", given(moved), solids(general)),
            Outcome::Aborts(text) => text.clone(),
            Outcome::Undetermined(part, moved) => format!("{} | the general case shows {part}", given(moved)),
        }
    }

    /// Whether the operation did what the general case does: the same solids, or a failure where it fails; or
    /// whatever it did where the solid does not determine the result.
    pub(crate) fn passes(&self) -> bool {
        matches!(
            self,
            Outcome::Same | Outcome::OtherCounts(..) | Outcome::BothFail(..) | Outcome::Undetermined(..)
        )
    }

    /// A short word for the kind of the outcome.
    pub(crate) fn kind(&self) -> &'static str {
        match self {
            Outcome::NoCase(_) => "no-case",
            Outcome::Same => "same",
            Outcome::OtherCounts(..) => "other-counts",
            Outcome::BothFail(..) => "both-fail",
            Outcome::Fails(..) => "FAILS",
            Outcome::OnlyMoved(..) => "ONLY-MOVED",
            Outcome::Differs(..) => "DIFFERS",
            Outcome::Aborts(_) => "ABORTS",
            Outcome::Undetermined(..) => "undetermined",
        }
    }
}

/// The pairs of `pairs` that `before`, the solid before an operation, has an edge between: a round is the round of an
/// edge that was there, and an edge the operation brings about has none.
fn rounded_pairs<B: Assembled>(before: &Built<B>, pairs: &[[B::Face; 2]]) -> Vec<[B::Face; 2]> {
    pairs
        .iter()
        .copied()
        .filter(|&pair| before.has_edge_between(pair))
        .collect()
}

/// The general case of an operation on the sharp solid `before`: the solid `after`, built with the face already where
/// the operation takes it, rounded as `before` is with `pairs` of the radius `radius` ([`rounded_pairs`]); the measures
/// of its solids to `target`.
///
/// # Errors
/// The failure to build the rounds, or of the full check.
pub(crate) fn general_of<B: Assembled, A: Assembled<Face = B::Face>>(
    before: &Built<B>,
    after: Built<A>,
    pairs: &[[B::Face; 2]],
    radius: f64,
    target: f64,
) -> Result<Vec<Measure>, String> {
    let rounds = rounded_pairs(before, pairs);
    let Built {
        parts,
        mut world,
        bodies,
    } = after;
    rounded(&mut world, &parts, &bodies, &rounds, radius)?;
    measures_to(&mut world, &bodies, target)
}

/// The general case of `case`, measured to `target`: the solid built with the face moved, rounded alike.
fn general(case: &Case, solids: &Solids<Layout>, target: f64) -> Result<Vec<Measure>, String> {
    general_of(
        &solids.united(&case.layout)?,
        solids.united(&case.moved())?,
        &case.rounds,
        case.radius,
        target,
    )
}

/// The face of the sharp solid `after` that the sharp solid `before` does not have, if there is one: a face of a part
/// that is hidden before the operation and shows in the solid built with the face where the operation takes it. The
/// operation cannot know such a face, and the solid does not determine its result.
pub(crate) fn shown_anew<B: Assembled, A: Assembled<Face = B::Face>>(
    before: &Built<B>,
    after: &Built<A>,
) -> Option<B::Face> {
    after
        .parts
        .parts()
        .into_iter()
        .find(|&part| !before.has(part) && after.has(part))
}

/// The face of the general case of `case` that the solid before the move does not have, if there is one
/// ([`shown_anew`]).
///
/// # Errors
/// The failure to build either solid.
fn brought_to_light(case: &Case, solids: &Solids<Layout>) -> Result<Option<Part>, String> {
    Ok(shown_anew(
        &solids.united(&case.layout)?,
        &solids.united(&case.moved())?,
    ))
}

/// The operation of `case`, measured to `target`: the solid built, rounded, and the face moved. The outer error is that
/// of building the solid before the move.
fn operated(case: &Case, solids: &Solids<Layout>, target: f64) -> Result<Result<Vec<Measure>, String>, String> {
    if solids.united(&case.layout)?.bodies.len() != 1 {
        return Err("the ball and the column lie apart".into());
    }
    let mut before = solids.before(&case.layout, &case.rounds, case.radius)?;
    let body = before.bodies[0];
    let chosen = case.layout.faces(&before.world, body, case.part);
    if chosen.is_empty() {
        return Err("no such face".into());
    }
    let distance = case.distance;
    Ok(
        match before
            .world
            .local_operation(body, &chosen, |_| FaceImage::offset(distance), keep)
        {
            Ok(result) => measures_to(&mut before.world, &result, target),
            Err(error) => Err(format!("{error:?}")),
        },
    )
}

/// What an abort carried.
pub(crate) fn abort_text(payload: Box<dyn std::any::Any + Send>) -> String {
    if let Some(bug) = payload.downcast_ref::<BugPayload>() {
        let first: String = bug.detail.lines().take(2).collect::<Vec<_>>().join(" ");
        format!("bug {:?} {:?}: {first}", bug.kind, bug.module)
    } else if let Some(text) = payload.downcast_ref::<String>() {
        text.clone()
    } else if let Some(text) = payload.downcast_ref::<&str>() {
        (*text).to_string()
    } else {
        "an abort without a text".into()
    }
}

/// Whether two lists of measures are the same solids in volume and area.
pub(crate) fn same_solids(a: &[Measure], b: &[Measure]) -> bool {
    let near = |x: f64, y: f64| (x - y).abs() <= SAME * y.abs();
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(a, b)| near(a.volume, b.volume) && near(a.area, b.area))
}

/// Whether two lists of measures, each to the relative error `target`, are the same solids whatever their errors are;
/// none where that depends on them: a volume or an area differs by [`SAME`] within the errors of the two.
fn surely_same_solids(a: &[Measure], b: &[Measure], target: f64) -> Option<bool> {
    // The difference is known to the errors of both numbers, the share of it that is the same to that of one of them.
    let near = |x: f64, y: f64| {
        let (apart, same, error) = ((x - y).abs(), SAME * y.abs(), target * (x.abs() + 2.0 * y.abs()));
        if apart + error <= same {
            Some(true)
        } else if apart - error > same {
            Some(false)
        } else {
            None
        }
    };
    if a.len() != b.len() {
        return Some(false);
    }
    let all: Vec<Option<bool>> = a
        .iter()
        .zip(b)
        .flat_map(|(a, b)| [near(a.volume, b.volume), near(a.area, b.area)])
        .collect();
    if all.contains(&Some(false)) {
        Some(false)
    } else if all.contains(&None) {
        None
    } else {
        Some(true)
    }
}

/// Runs `case` against its general case.
pub(crate) fn run(case: &Case) -> Outcome {
    run_among(case, &Solids::default())
}

/// [`run`] for one of several cases, which have the solids of `solids` in common.
pub(crate) fn run_among(case: &Case, solids: &Solids<Layout>) -> Outcome {
    judged(
        |target| operated(case, solids, target),
        || brought_to_light(case, solids),
        |target| general(case, solids, target),
        |target| general_turned(case, solids, target),
    )
}

/// Judges an operation against its general case: `operated` gives what the operation gave (the outer error where the
/// solid before it cannot be built: no case), `shown` the face the general case shows that the solid before does not
/// have ([`shown_anew`]), `general` the general case, `turned` the general case built in another orientation, where it
/// builds there. The operation and the general case are each run so that an abort is an outcome
/// ([`Outcome::Aborts`]).
///
/// The solids are measured to the relative error given to each: at first to [`ROUGH_TARGET`], and again to
/// [`MEASURE_TARGET`] where the outcome depends on the errors of the rough measures ([`surely_same_solids`]), so that the
/// outcome is that of the fine ones.
pub(crate) fn judged<F: std::fmt::Debug>(
    operated: impl Fn(f64) -> Result<Result<Vec<Measure>, String>, String>,
    shown: impl Fn() -> Result<Option<F>, String>,
    general: impl Fn(f64) -> Result<Vec<Measure>, String>,
    turned: impl Fn(f64) -> Option<Vec<Measure>>,
) -> Outcome {
    let rough = |a: &[Measure], b: &[Measure]| surely_same_solids(a, b, ROUGH_TARGET);
    judged_to(ROUGH_TARGET, rough, &operated, &shown, &general, &turned).unwrap_or_else(|| {
        let fine = |a: &[Measure], b: &[Measure]| Some(same_solids(a, b));
        judged_to(MEASURE_TARGET, fine, &operated, &shown, &general, &turned).expect("the fine measures decide")
    })
}

/// [`judged`] with the solids measured to `target` and compared by `same`; none where `same` does not decide.
fn judged_to<F: std::fmt::Debug>(
    target: f64,
    same: impl Fn(&[Measure], &[Measure]) -> Option<bool>,
    operated: &impl Fn(f64) -> Result<Result<Vec<Measure>, String>, String>,
    shown: &impl Fn() -> Result<Option<F>, String>,
    general: &impl Fn(f64) -> Result<Vec<Measure>, String>,
    turned: &impl Fn(f64) -> Option<Vec<Measure>>,
) -> Option<Outcome> {
    let moved = match catch_unwind(AssertUnwindSafe(|| operated(target))) {
        Ok(Ok(moved)) => moved,
        Ok(Err(none)) => return Some(Outcome::NoCase(none)),
        Err(payload) => return Some(Outcome::Aborts(format!("the operation: {}", abort_text(payload)))),
    };
    let checked = |moved: &Result<Vec<Measure>, String>| match moved {
        Ok(_) => true,
        Err(error) => !error.starts_with("the full check") && !error.starts_with("volume"),
    };
    if checked(&moved) {
        let shown = match catch_unwind(AssertUnwindSafe(shown)) {
            Ok(shown) => shown,
            Err(payload) => {
                return Some(Outcome::Aborts(format!("the general case: {}", abort_text(payload))));
            }
        };
        if let Ok(Some(part)) = shown {
            return Some(Outcome::Undetermined(format!("{part:?}"), moved));
        }
    }
    let general = match catch_unwind(AssertUnwindSafe(|| general(target))) {
        Ok(general) => general,
        Err(payload) => return Some(Outcome::Aborts(format!("the general case: {}", abort_text(payload)))),
    };
    // The solids the operation gave against those of the general case.
    let compared = |moved: Vec<Measure>, general: Vec<Measure>| {
        Some(if !same(&moved, &general)? {
            Outcome::Differs(Ok(moved), general)
        } else if moved.iter().zip(&general).all(|(a, b)| a.counts == b.counts) {
            Outcome::Same
        } else {
            Outcome::OtherCounts(moved, general)
        })
    };
    Some(match (moved, general) {
        (Ok(moved), Ok(general)) => return compared(moved, general),
        (Err(error), Ok(general)) if checked(&Err(error.clone())) => Outcome::Fails(error, general),
        (moved, Ok(general)) => Outcome::Differs(moved, general),
        (Err(error), Err(general)) if !error.starts_with("the full check") => Outcome::BothFail(error, general),
        // The operation gave solids the general case does not build here: against the general case built in another
        // orientation, where there is one.
        (Ok(moved), Err(general)) => match turned(target) {
            Some(turned) => return compared(moved, turned),
            None => Outcome::OnlyMoved(Ok(moved), general),
        },
        (moved, Err(general)) => Outcome::OnlyMoved(moved, general),
    })
}

/// The general case of `case` in the first other orientation of the sweep in which it builds: the same solids, turned,
/// whose volume, area and counts are those of the general case of `case`. None where it builds in none.
fn general_turned(case: &Case, solids: &Solids<Layout>, target: f64) -> Option<Vec<Measure>> {
    orientations().into_iter().find_map(|(_, axes)| {
        let turned = Case {
            layout: case.layout.turned(axes),
            ..case.clone()
        };
        catch_unwind(AssertUnwindSafe(|| general(&turned, solids, target)))
            .ok()?
            .ok()
    })
}

/// The layouts of the sweep, by name.
pub(crate) fn layouts() -> Vec<(&'static str, Layout)> {
    let y = Vec3::Y;
    let base = Layout {
        centre: Vec3::new(-30.0, 0.0, 0.0),
        radius: 30.0,
        start: Vec3::new(3.0, 0.0, 0.0),
        along: -y,
        seam: Vec3::X,
        width: 18.0,
        length: 60.0,
    };
    vec![
        // The layout of the reports: the start of the column in the plane through the centre of the ball, the side
        // partly in the ball.
        ("report", base),
        // The same with the start off the plane of symmetry.
        (
            "off-centre",
            Layout {
                start: Vec3::new(3.0, 7.0, 2.0),
                ..base
            },
        ),
        // The column wider than the ball, which pokes out of its side.
        ("wide", Layout { width: 56.0, ..base }),
        // The column through the ball beside its centre, both ends outside.
        (
            "through",
            Layout {
                start: Vec3::new(-25.0, 45.0, 4.0),
                width: 10.0,
                length: 90.0,
                ..base
            },
        ),
        // The start of the column inside the ball, its end outside.
        (
            "start-inside",
            Layout {
                start: Vec3::new(-24.0, 8.0, 3.0),
                width: 12.0,
                ..base
            },
        ),
        // The ball smaller than the column, on its side.
        (
            "ball-on-side",
            Layout {
                centre: Vec3::new(-20.0, -25.0, 2.0),
                radius: 12.0,
                start: Vec3::new(0.0, 0.0, 0.0),
                width: 18.0,
                ..base
            },
        ),
        // The ball on the rim of the end of the column.
        (
            "ball-on-rim",
            Layout {
                centre: Vec3::new(14.0, -58.0, 5.0),
                radius: 14.0,
                start: Vec3::new(0.0, 0.0, 0.0),
                ..base
            },
        ),
    ]
}

/// The orientations of the sweep, by name: where the axes x, y, z of a layout go. The sphere of a ball keeps its
/// poles on z and its seam towards x, so that each orientation puts the column elsewhere against them.
pub(crate) fn orientations() -> Vec<(&'static str, [Vec3; 3])> {
    let unit = |v: Vec3| v.normalized().expect("not zero");
    let a = unit(Vec3::new(2.0, 1.0, 2.0));
    let b = unit(Vec3::new(1.0, 2.0, -2.0));
    let c = a.cross(b);
    vec![
        ("y", [Vec3::X, Vec3::Y, Vec3::Z]),
        ("x", [Vec3::Y, Vec3::X, -Vec3::Z]),
        ("z", [Vec3::X, Vec3::Z, -Vec3::Y]),
        ("oblique", [a, b, c]),
    ]
}

/// The sets of rounded edges of the sweep, by name.
pub(crate) fn round_sets() -> Vec<(&'static str, Vec<[Part; 2]>)> {
    use Part::{End, Side, Sphere, Start};
    vec![
        ("sharp", vec![]),
        ("sphere-side", vec![[Sphere, Side]]),
        ("sphere-start", vec![[Sphere, Start]]),
        ("sphere-end", vec![[Sphere, End]]),
        ("side-start", vec![[Side, Start]]),
        ("side-end", vec![[Side, End]]),
        ("sphere-column", vec![[Sphere, Side], [Sphere, Start], [Sphere, End]]),
        (
            "all",
            vec![
                [Sphere, Side],
                [Sphere, Start],
                [Sphere, End],
                [Side, Start],
                [Side, End],
            ],
        ),
    ]
}

/// The distances of the sweep.
pub(crate) const DISTANCES: [f64; 24] = [
    -64.0, -50.0, -42.0, -31.0, -23.0, -19.0, -17.0, -12.0, -8.0, -4.0, -1.0, -0.1, 0.1, 1.0, 4.0, 8.0, 12.0, 17.0,
    19.0, 23.0, 31.0, 42.0, 50.0, 64.0,
];

/// The distances of the part of the sweep that runs with every build: to either side one within the radius of the
/// rounds, one between that and the radius of the column, and one beyond the radius of the ball, of [`DISTANCES`].
pub(crate) const GATE_DISTANCES: [f64; 6] = [-31.0, -12.0, -1.0, 1.0, 12.0, 31.0];

/// Runs every case of `cases` by `run` on `threads` threads; the outcome and the seconds of each, in their order.
pub(crate) fn run_all<T: Sync>(cases: &[T], threads: usize, run: impl Fn(&T) -> Outcome + Sync) -> Vec<(Outcome, f64)> {
    let next = AtomicUsize::new(0);
    let mut results: Vec<Option<(Outcome, f64)>> = vec![None; cases.len()];
    let slots = Mutex::new(&mut results);
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| {
                loop {
                    let k = next.fetch_add(1, Ordering::Relaxed);
                    if k >= cases.len() {
                        break;
                    }
                    let started = Instant::now();
                    let outcome = run(&cases[k]);
                    let seconds = started.elapsed().as_secs_f64();
                    slots.lock().expect("no thread aborts with the lock")[k] = Some((outcome, seconds));
                }
            });
        }
    });
    results.into_iter().map(|r| r.expect("every case ran")).collect()
}

/// The most characters of the detail of an outcome that [`explore`] prints.
const DETAIL_SHOWN: usize = 600;

/// The threads [`explore`] runs on where the environment names none.
const THREADS: usize = 6;

/// The radius of the rounds of [`explore`] where the environment names none.
pub(crate) const ROUND_RADIUS: f64 = 3.0;

/// Explores the sweep and prints one line per case: not a test of its own. The environment chooses the cases:
/// `SWEEP_LAYOUT`, `SWEEP_TURN`, `SWEEP_ROUNDS` and `SWEEP_PART` a name each (all where unset), `SWEEP_RADIUS` the
/// radius of the rounds, `SWEEP_DISTANCES` a list of distances separated by commas, `SWEEP_THREADS` the threads.
#[test]
#[ignore = "an exploration that prints, chosen by the environment"]
fn explore() {
    let chosen = |key: &str, name: &str| std::env::var(key).map_or(true, |v| v.split(',').any(|w| w == name));
    let radius: f64 = std::env::var("SWEEP_RADIUS").map_or(ROUND_RADIUS, |v| v.parse().expect("a radius"));
    let threads: usize = std::env::var("SWEEP_THREADS").map_or(THREADS, |v| v.parse().expect("a number of threads"));
    let distances: Vec<f64> = match std::env::var("SWEEP_DISTANCES") {
        Ok(list) => list.split(',').map(|d| d.parse().expect("a distance")).collect(),
        Err(_) => DISTANCES.to_vec(),
    };
    let mut cases = Vec::new();
    let mut labels = Vec::new();
    for (layout_name, layout) in layouts() {
        for (turn_name, axes) in orientations() {
            for (rounds_name, rounds) in round_sets() {
                for part in [Part::Sphere, Part::Side, Part::Start, Part::End] {
                    if !(chosen("SWEEP_LAYOUT", layout_name)
                        && chosen("SWEEP_TURN", turn_name)
                        && chosen("SWEEP_ROUNDS", rounds_name)
                        && chosen("SWEEP_PART", &format!("{part:?}")))
                    {
                        continue;
                    }
                    for &distance in &distances {
                        cases.push(Case {
                            layout: layout.turned(axes),
                            rounds: rounds.clone(),
                            radius,
                            part,
                            distance,
                        });
                        labels.push(format!("{layout_name} {turn_name} {rounds_name} {part:?} {distance}"));
                    }
                }
            }
        }
    }
    std::panic::set_hook(Box::new(|_| {}));
    let solids = Solids::default();
    let results = run_all(&cases, threads, |case| run_among(case, &solids));
    for (label, (outcome, seconds)) in labels.iter().zip(&results) {
        let detail: String = outcome.detail().chars().take(DETAIL_SHOWN).collect();
        println!("SWEEP {:12} {seconds:7.2}s {label} | {detail}", outcome.kind());
    }
    let passed = results.iter().filter(|(outcome, _)| outcome.passes()).count();
    println!("SWEEP passed {passed} of {}", results.len());
}

/// Runs the cases of the layout `layout_name` in the orientations `turns` with the sets of rounds `rounds`, every
/// face over [`GATE_DISTANCES`], and asserts that each that is a case passes ([`Outcome::passes`]).
fn assert_sweep_passes(layout_name: &str, turns: &[&str], rounds: &[&str]) {
    let layout = layouts()
        .into_iter()
        .find(|(name, _)| *name == layout_name)
        .expect("a layout of the sweep")
        .1;
    let solids = Solids::default();
    let mut failed = Vec::new();
    for (turn_name, axes) in orientations().into_iter().filter(|(name, _)| turns.contains(name)) {
        for (rounds_name, pairs) in round_sets().into_iter().filter(|(name, _)| rounds.contains(name)) {
            for part in [Part::Sphere, Part::Side, Part::Start, Part::End] {
                for distance in GATE_DISTANCES {
                    let case = Case {
                        layout: layout.turned(axes),
                        rounds: pairs.clone(),
                        radius: ROUND_RADIUS,
                        part,
                        distance,
                    };
                    let outcome = run_among(&case, &solids);
                    if !outcome.passes() && !matches!(outcome, Outcome::NoCase(_)) {
                        let detail: String = outcome.detail().chars().take(DETAIL_SHOWN).collect();
                        failed.push(format!(
                            "{layout_name} {turn_name} {rounds_name} {part:?} {distance}: {} {detail}",
                            outcome.kind()
                        ));
                    }
                }
            }
        }
    }
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

/// Every orientation of the sweep.
const ALL_TURNS: [&str; 4] = ["y", "x", "z", "oblique"];

/// Every set of rounds of the sweep that rounds an edge.
const ALL_ROUNDS: [&str; 7] = [
    "sphere-side",
    "sphere-start",
    "sphere-end",
    "side-start",
    "side-end",
    "sphere-column",
    "all",
];

#[test]
fn the_sharp_ball_and_column_of_the_reports_pass_in_every_orientation() {
    assert_sweep_passes("report", &ALL_TURNS, &["sharp"]);
}

#[test]
fn the_sharp_ball_and_column_off_centre_pass_in_every_orientation() {
    assert_sweep_passes("off-centre", &ALL_TURNS, &["sharp"]);
}

#[test]
fn the_sharp_ball_and_wide_column_pass_in_every_orientation() {
    assert_sweep_passes("wide", &ALL_TURNS, &["sharp"]);
}

#[test]
fn the_sharp_column_through_the_ball_passes_in_every_orientation() {
    assert_sweep_passes("through", &ALL_TURNS, &["sharp"]);
}

#[test]
fn the_sharp_ball_on_the_side_of_the_column_passes_in_every_orientation() {
    assert_sweep_passes("ball-on-side", &ALL_TURNS, &["sharp"]);
}

#[test]
fn the_sharp_ball_on_the_rim_of_the_column_passes_in_every_orientation() {
    assert_sweep_passes("ball-on-rim", &ALL_TURNS, &["sharp"]);
}

#[test]
fn the_sharp_column_that_starts_inside_the_ball_passes_in_every_orientation() {
    assert_sweep_passes("start-inside", &ALL_TURNS, &["sharp"]);
}

#[test]
fn the_rounded_column_through_the_ball_passes() {
    assert_sweep_passes("through", &["y"], &ALL_ROUNDS);
}

#[test]
fn the_rounded_ball_and_wide_column_pass() {
    assert_sweep_passes("wide", &["y"], &ALL_ROUNDS);
}

#[test]
fn enlarging_a_ball_can_reverse_the_order_of_the_rounds_on_a_wide_column() {
    use pm_face_algorithms::FaceAlgorithmsBodyRef;
    let layout = layouts().into_iter().find(|(name, _)| *name == "wide").unwrap().1;
    let rounds = round_sets().into_iter().find(|(name, _)| *name == "all").unwrap().1;
    let distance = 12.0;
    let build = |edit: bool| {
        let mut world = World::new();
        let start = if edit {
            layout
        } else {
            layout.moved(Part::Sphere, distance)
        };
        let mut bodies = start.united(&mut world).unwrap();
        assert!(rounded(&mut world, start, &bodies, &rounds, ROUND_RADIUS).unwrap());
        if edit {
            let chosen = start.faces(&world, bodies[0], Part::Sphere);
            bodies = world
                .local_operation(bodies[0], &chosen, |_| FaceImage::offset(distance), keep)
                .unwrap();
        }
        let measured = measures(&mut world, &bodies).unwrap();
        assert_eq!(bodies.len(), 1);
        let body = world.body(bodies[0]);
        assert!(body.crossing_faces().is_none());
        let mut junctions: Vec<_> = body
            .vertices()
            .map(|v| v.edges().count())
            .filter(|&degree| degree != 2)
            .collect();
        junctions.sort_unstable();
        (measured, junctions)
    };
    let (edited, after) = build(true);
    let (direct, before) = build(false);
    assert!(same_solids(&edited, &direct));
    assert_eq!(edited[0].counts.0, direct[0].counts.0);
    assert_eq!(after, before);
}

#[test]
fn the_rounded_ball_and_wide_column_lying_obliquely_pass() {
    assert_sweep_passes("wide", &["oblique"], &ALL_ROUNDS);
}

#[test]
fn the_rounded_column_that_starts_inside_the_ball_passes() {
    assert_sweep_passes("start-inside", &["y"], &ALL_ROUNDS);
}

#[test]
fn the_rounded_ball_on_the_rim_of_the_column_passes() {
    assert_sweep_passes("ball-on-rim", &["y"], &ALL_ROUNDS);
}

#[test]
fn the_rounded_ball_on_the_side_of_the_column_passes() {
    assert_sweep_passes("ball-on-side", &["y"], &ALL_ROUNDS);
}

/// Layout 105 of the fuzz with seed 1: a ball of radius 29.8 and a column of radius 21.5 whose end lies partly inside
/// the ball and whose start lies outside it.
fn fuzz_layout_1_105() -> Layout {
    Layout {
        centre: Vec3::new(-12.018965635317974, -28.966182585402994, 3.1337439832947434),
        radius: 29.80710036406608,
        start: Vec3::new(14.54239962217541, -11.443088471382534, 8.141724856370725),
        along: Vec3::new(-0.906717867643151, -0.1999573703676574, -0.3713216375762514),
        seam: Vec3::new(-0.4003900714559871, 0.6847120977797209, 0.6089804051310386),
        width: 21.54825918933025,
        length: 46.22391771274063,
    }
}

#[test]
fn a_ball_and_a_column_whose_features_give_no_image_are_the_union_of_the_sides_of_their_faces() {
    // The reading by features finds the column standing on the ball, but the image of a piece fails with the failure
    // of its skin. The ball and the column are each the intersection of the sides of their faces, and the solid is
    // their union: its image is the union of the images of the two. Against the general case, the ball and the
    // column apart, the face moved on its primitive, united; sharp and with the rim of the end rounded.
    let layout = fuzz_layout_1_105();
    let sharp = [
        (Part::Sphere, 2.758),
        (Part::Side, -16.457),
        (Part::Side, 43.359),
        (Part::End, 28.936),
    ];
    let rounded = [(Part::Sphere, 2.758), (Part::Start, -31.695)];
    let cases = sharp.iter().map(|&(part, distance)| (part, distance, vec![])).chain(
        rounded
            .iter()
            .map(|&(part, distance)| (part, distance, vec![[Part::Side, Part::End]])),
    );
    for (part, distance, rounds) in cases {
        let case = Case {
            layout,
            rounds: rounds.clone(),
            radius: ROUND_RADIUS,
            part,
            distance,
        };
        let outcome = run(&case);
        assert!(
            matches!(outcome, Outcome::Same),
            "{part:?} by {distance}, rounds {rounds:?}: {outcome:?}"
        );
    }
}

/// Layout 115 of the fuzz with seed 1: a ball of radius 29.3 and a column of radius 9.5 that starts outside it and
/// runs through it.
fn fuzz_layout_1_115() -> Layout {
    Layout {
        centre: Vec3::new(-16.472613630519078, -11.072207140639028, -26.40641826284771),
        radius: 29.280390893007624,
        start: Vec3::new(1.0829792319830176, -14.133328579808184, 3.360765729618194),
        along: Vec3::new(-0.6047240492817364, 0.11353205605826854, -0.7883015263637909),
        seam: Vec3::new(0.6992340701003826, -0.39817135333723774, -0.5937434535154437),
        width: 9.518739348035204,
        length: 62.271318777389,
    }
}

#[test]
fn a_round_left_in_a_solid_is_no_side_of_a_piece_and_is_built_again_on_what_its_edge_becomes() {
    // The round between the sphere and the end is a torus, a surface that has a side. With the side of the column
    // moved out, the solid with that round left in it has no skin; read as a union of the sides of its faces, the
    // round among them, its torus would stay where it is, and the part of the round along the longer edge between the
    // sphere and the wider end would be missing without a failure. A blend has no side: the round is taken out, the
    // sharp solid is read by its sides, and the round is built again on the whole of its edge. Against the general
    // case, the ball and the wider column united and rounded.
    let layout = fuzz_layout_1_115();
    for distance in [9.252, 25.492] {
        let case = Case {
            layout,
            rounds: vec![[Part::Sphere, Part::End]],
            radius: ROUND_RADIUS,
            part: Part::Side,
            distance,
        };
        let outcome = run(&case);
        assert!(matches!(outcome, Outcome::Same), "the side by {distance}: {outcome:?}");
    }
}

/// The solids of the ball on the side of the column, the ball in the frame about `axis` from `x`, with the round
/// between the sphere and the side.
fn ball_on_side_rounded(layout: Layout, axis: Vec3, x: Vec3) -> Vec<Measure> {
    let mut world = World::new();
    let bodies = layout.united_about(&mut world, axis, x).expect("united");
    let pairs = [[Part::Sphere, Part::Side]];
    assert_eq!(rounded(&mut world, layout, &bodies, &pairs, ROUND_RADIUS), Ok(true));
    measures(&mut world, &bodies).expect("solids that pass the full check")
}

#[test]
fn rough_measures_decide_as_the_fine_ones_or_not_at_all() {
    let solid = |volume: f64, area: f64| {
        [Measure {
            volume,
            area,
            counts: (6, 12, 8),
        }]
    };
    let one = solid(1000.0, 600.0);
    // Differences in units of what is the same, of the volume or of the area: far below it and far above it the rough
    // measures decide, near it, where their errors of a tenth of it each could turn the answer, they do not.
    let mut decided = [0, 0, 0];
    for step in 0..=40 {
        let share = f64::from(step) * 0.05;
        for other in [
            solid(1000.0 * (1.0 + SAME * share), 600.0),
            solid(1000.0, 600.0 * (1.0 - SAME * share)),
        ] {
            let rough = surely_same_solids(&other, &one, ROUGH_TARGET);
            match rough {
                Some(true) => assert!(share < 0.75, "{share}"),
                Some(false) => assert!(share > 1.25, "{share}"),
                None => assert!((0.65..1.35).contains(&share), "{share}"),
            }
            if let Some(same) = rough {
                assert_eq!(same, same_solids(&other, &one), "{share}");
            }
            decided[rough.map_or(0, |same| 1 + usize::from(same))] += 1;
        }
    }
    assert!(decided.iter().all(|&n| n > 0), "every answer is given, {decided:?}");
    // Another number of solids is another result whatever the measures are; a difference that is sure decides beside one
    // that is not.
    assert_eq!(surely_same_solids(&[], &one, ROUGH_TARGET), Some(false));
    let both = solid(1000.0 * (1.0 + SAME), 700.0);
    assert_eq!(surely_same_solids(&both, &one, ROUGH_TARGET), Some(false));
}

#[test]
fn the_round_between_the_ball_and_the_side_of_the_column_is_the_same_in_every_orientation() {
    // In the orientation z the axis of the sphere is parallel to that of the column, and both of its poles lie 2.1 from
    // the edge, in the band between the edge and the contact curve on the sphere.
    let layout = layouts()
        .into_iter()
        .find(|(name, _)| *name == "ball-on-side")
        .expect("a layout of the sweep")
        .1;
    let all: Vec<Vec<Measure>> = orientations()
        .into_iter()
        .map(|(_, axes)| ball_on_side_rounded(layout.turned(axes), Vec3::Z, Vec3::X))
        .collect();
    for (k, other) in all.iter().enumerate().skip(1) {
        assert!(
            same_solids(&all[0], other),
            "orientation {k}: {other:?} against {:?}",
            all[0]
        );
    }
}

#[test]
fn the_round_by_the_poles_of_the_ball_is_the_round_of_the_ball_in_another_frame() {
    let (_, axes) = orientations()
        .into_iter()
        .find(|(name, _)| *name == "z")
        .expect("an orientation of the sweep");
    let layout = layouts()
        .into_iter()
        .find(|(name, _)| *name == "ball-on-side")
        .expect("a layout of the sweep")
        .1
        .turned(axes);
    // About z both poles lie in the band of the round; about x, across the axis of the column, both lie far from it.
    let by_the_poles = ball_on_side_rounded(layout, Vec3::Z, Vec3::X);
    let elsewhere = ball_on_side_rounded(layout, Vec3::X, Vec3::Y);
    assert!(
        same_solids(&by_the_poles, &elsewhere),
        "{by_the_poles:?} against {elsewhere:?}"
    );
    assert_eq!(by_the_poles[0].counts, elsewhere[0].counts);
}

#[test]
fn a_cap_whose_margin_reaches_past_the_end_of_its_blend_ends_the_band_where_the_blend_ends() {
    // The ball of radius 29.2 with the column of radius 18.5 standing on its side, the round of 12 between them, the
    // sphere moved out by 34 (report 2026-12-11-123900). The round on the grown ball closes on itself around the
    // column, and its band spans the whole of its blend; the caps of its two ends lie within it, but their reach, the
    // farthest sample with one step of margin, lies past the end of the blend, where the band has no contact curve. The
    // band ends where the blend ends, and the Move Face gives the solid of the moved sharp solid rounded, at 34 and on
    // either side of it.
    let layout = Layout {
        centre: Vec3::new(-29.194826693148226, 0.0, 0.0),
        radius: 29.194826693148226,
        start: Vec3::new(3.1049072330941883, 0.0, 0.0),
        along: -Vec3::Y,
        seam: Vec3::X,
        width: 18.530048178745506,
        length: 60.0,
    };
    for distance in [33.0, 34.0, 35.0] {
        let case = Case {
            layout,
            rounds: vec![[Part::Sphere, Part::Side]],
            radius: 12.0,
            part: Part::Sphere,
            distance,
        };
        let outcome = run(&case);
        assert!(matches!(outcome, Outcome::Same), "{distance}: {}", outcome.detail());
    }
}

/// The ball and the column of `layout` united and rounded in two blends one after the other, as two fillet features:
/// the edge between the sphere and the side with 12, then the edge between the sphere and the start with 6.
fn rounded_in_turn(world: &mut World, layout: Layout) -> Vec<BodyId> {
    let bodies = layout.united(world).expect("the union");
    for (pair, radius) in [([Part::Sphere, Part::Side], 12.0), ([Part::Sphere, Part::Start], 6.0)] {
        assert!(rounded(world, layout, &bodies, &[pair], radius).expect("the round"));
    }
    bodies
}

#[test]
fn a_round_cut_by_a_later_round_keeps_its_side_where_its_support_grows_along_it() {
    // The ball with the column on its side of report 2026-12-11-123937, the round of 12 between the sphere and the
    // side, then the round of 6 between the sphere and the start, which takes away the piece of the start beside the
    // first round: the sphere grows along the continuation of the contact curve of the first round, and its lanes there
    // record the sphere on their side, as the lane of the edge they continue does. Every band records both its sides,
    // and the sphere moved out gives the moved sharp solid rounded in the same order, at every distance tried.
    let layout = Layout {
        centre: Vec3::new(-29.194826693148226, 0.0, 0.0),
        radius: 29.194826693148226,
        start: Vec3::new(3.1049072330941883, 0.0, 0.0),
        along: -Vec3::Y,
        seam: Vec3::X,
        width: 18.530048178745506,
        length: 60.0,
    };
    let mut world = World::new();
    let bodies = rounded_in_turn(&mut world, layout);
    let [body] = bodies[..] else {
        panic!("one solid");
    };
    for face in world.body(body).faces() {
        if let Some(BlendKind::Section(..)) = face.blend() {
            let recorded = |side| face.lanes().any(|l| l.blend_side() == Some(side));
            assert!(
                recorded(BlendSide::Left) && recorded(BlendSide::Right),
                "{:?} records both its sides",
                face.name()
            );
        }
    }
    for distance in [0.5, 4.0, 8.0] {
        let mut moved = world.clone();
        let chosen = layout.faces(&moved, body, Part::Sphere);
        let result = moved
            .local_operation(body, &chosen, |_| FaceImage::offset(distance), keep)
            .expect("the rounds are taken out and built again");
        let got = measures(&mut moved, &result).expect("the full check");
        let mut general = World::new();
        let sharp_moved = layout.moved(Part::Sphere, distance);
        let built = rounded_in_turn(&mut general, sharp_moved);
        let expected = measures(&mut general, &built).expect("the full check");
        assert!(same_solids(&got, &expected), "{distance}: {got:?} against {expected:?}");
        assert_eq!(got[0].counts, expected[0].counts, "{distance}");
    }
}

/// A stream of numbers in [0, 1) that a seed determines: a linear congruential generator over 2⁶⁴, of which the
/// upper bits are taken. The same seed gives the same layouts on every machine.
pub(crate) struct Stream(pub(crate) u64);

impl Stream {
    /// The multiplier and the increment of the generator: those of Knuth's MMIX, which give the full period of 2⁶⁴.
    const MULTIPLIER: u64 = 6_364_136_223_846_793_005;
    const INCREMENT: u64 = 1_442_695_040_888_963_407;
    /// The bits of a number of the stream: those of the mantissa of an `f64`.
    const BITS: u32 = 53;

    /// The next number, in [0, 1).
    pub(crate) fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(Self::MULTIPLIER).wrapping_add(Self::INCREMENT);
        (self.0 >> (u64::BITS - Self::BITS)) as f64 / (1u64 << Self::BITS) as f64
    }

    /// The next number, in [`lo`, `hi`).
    pub(crate) fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next()
    }

    /// The next direction: a unit vector, uniform over the sphere (a point of the cube within the ball, scaled).
    pub(crate) fn direction(&mut self) -> Vec3 {
        loop {
            let v = Vec3::new(
                self.between(-1.0, 1.0),
                self.between(-1.0, 1.0),
                self.between(-1.0, 1.0),
            );
            let length = v.length();
            if length > 0.1 && length <= 1.0 {
                return v * (1.0 / length);
            }
        }
    }

    /// The next direction perpendicular to `along`, a unit vector.
    pub(crate) fn across(&mut self, along: Vec3) -> Vec3 {
        loop {
            let across = along.cross(self.direction());
            if across.length() > 0.1 {
                return across * (1.0 / across.length());
            }
        }
    }

    /// The next layout: a ball of a radius between 8 and 30 and a column of a radius between 4 and 25 and a length
    /// between 30 and 90, in any direction, the centre of the ball anywhere from before the start of the column to
    /// beyond its end and from its axis to where the two only just meet or lie apart.
    fn layout(&mut self) -> Layout {
        let along = self.direction();
        let seam = self.across(along);
        let (radius, width, length) = (
            self.between(8.0, 30.0),
            self.between(4.0, 25.0),
            self.between(30.0, 90.0),
        );
        let start = Vec3::new(
            self.between(-20.0, 20.0),
            self.between(-20.0, 20.0),
            self.between(-20.0, 20.0),
        );
        let aside = self.across(along);
        let centre =
            start + along * (length * self.between(-0.3, 1.3)) + aside * self.between(0.0, 1.1 * (radius + width));
        Layout {
            centre,
            radius,
            start,
            along,
            seam,
            width,
            length,
        }
    }
}

/// The layouts [`fuzz`] draws where the environment names no number.
const FUZZ_LAYOUTS: usize = 200;

/// The distances [`fuzz`] draws per face of a layout.
const FUZZ_DISTANCES: usize = 3;

/// The largest distance [`fuzz`] moves a face by, to either side: beyond the largest radius of a ball, so that a
/// primitive can vanish and a face can pass the other primitive.
const FUZZ_REACH: f64 = 45.0;

/// The cases drawn from `seed` for `layouts` layouts, each with the number of its layout and the name of its set of
/// rounds: per layout every face over [`FUZZ_DISTANCES`] distances up to [`FUZZ_REACH`], sharp and with one set of
/// rounds drawn for the layout. The same seed draws the same cases.
fn drawn(seed: u64, layouts: usize) -> Vec<(usize, &'static str, Case)> {
    let sets = round_sets();
    let mut stream = Stream(seed);
    let mut cases = Vec::new();
    for index in 0..layouts {
        let layout = stream.layout();
        let rounded = 1 + (stream.next() * (sets.len() - 1) as f64) as usize;
        for part in [Part::Sphere, Part::Side, Part::Start, Part::End] {
            for _ in 0..FUZZ_DISTANCES {
                let distance = stream.between(-FUZZ_REACH, FUZZ_REACH);
                for set in [0, rounded] {
                    let case = Case {
                        layout,
                        rounds: sets[set].1.clone(),
                        radius: ROUND_RADIUS,
                        part,
                        distance,
                    };
                    cases.push((index, sets[set].0, case));
                }
            }
        }
    }
    cases
}

/// Draws layouts from a seed and runs every face of each over random distances, sharp and with one random set of
/// rounds ([`drawn`]), each against its general case, and prints one line per case: not a test of its own. The
/// environment chooses: `FUZZ_SEED` the seed (1 where unset), `FUZZ_LAYOUTS` the number of layouts, `FUZZ_ONLY` the
/// number of the one layout to run, `SWEEP_THREADS` the threads. A line names the layout by its number; the layouts of
/// the cases that do not pass are printed at the end.
#[test]
#[ignore = "an exploration that prints, chosen by the environment"]
fn fuzz() {
    let number = |key: &str, default: usize| std::env::var(key).map_or(default, |v| v.parse().expect("a number"));
    let seed = number("FUZZ_SEED", 1) as u64;
    let only: Option<usize> = std::env::var("FUZZ_ONLY").ok().map(|v| v.parse().expect("a number"));
    let threads = number("SWEEP_THREADS", THREADS);
    let (told, cases): (Vec<(usize, &str)>, Vec<Case>) = drawn(seed, number("FUZZ_LAYOUTS", FUZZ_LAYOUTS))
        .into_iter()
        .filter(|(index, _, _)| only.is_none_or(|only| only == *index))
        .map(|(index, rounds, case)| ((index, rounds), case))
        .unzip();
    let solids = Solids::default();
    let results = run_all(&cases, threads, |case| run_among(case, &solids));
    let mut failing: Vec<usize> = Vec::new();
    for ((case, (index, rounds)), (outcome, seconds)) in cases.iter().zip(&told).zip(&results) {
        let detail: String = outcome.detail().chars().take(DETAIL_SHOWN).collect();
        println!(
            "FUZZ {:<14} {seconds:>6.2}s {seed}/{index} {rounds} {:?} {:.3} | {detail}",
            outcome.kind(),
            case.part,
            case.distance,
        );
        if !outcome.passes() && !matches!(outcome, Outcome::NoCase(_)) && !failing.contains(index) {
            failing.push(*index);
        }
    }
    for index in failing {
        let case = cases
            .iter()
            .zip(&told)
            .find(|(_, (of, _))| *of == index)
            .expect("a case of the layout")
            .0;
        println!("FUZZ layout {seed}/{index}: {:?}", case.layout);
    }
    let passed = results.iter().filter(|(outcome, _)| outcome.passes()).count();
    println!("FUZZ passed {passed} of {}", results.len());
}

/// The seed of the random layouts that run with every build ([`DRAWN_PASSING`]).
const DRAWN_SEED: u64 = 1;

/// The numbers of the layouts drawn from [`DRAWN_SEED`], among the first [`FUZZ_LAYOUTS`], whose every case passes
/// or is no case, and of which one at least is a case. A layout is added once all its cases pass.
const DRAWN_PASSING: [usize; 169] = [
    0, 1, 2, 4, 5, 6, 7, 8, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32,
    34, 35, 36, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 60, 61, 62, 63, 64, 65,
    66, 67, 68, 69, 70, 71, 73, 74, 76, 77, 78, 79, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 93, 94, 95, 96, 99,
    100, 101, 102, 104, 106, 107, 108, 109, 110, 111, 112, 113, 116, 117, 118, 119, 120, 121, 122, 123, 124, 125, 126,
    127, 129, 130, 131, 132, 133, 136, 137, 138, 139, 140, 141, 142, 143, 144, 146, 147, 148, 149, 150, 151, 152, 154,
    155, 156, 157, 158, 159, 160, 162, 163, 164, 165, 167, 168, 169, 170, 171, 173, 174, 175, 177, 178, 179, 180, 181,
    185, 187, 188, 189, 190, 192, 193, 194, 196, 197, 198, 199,
];

/// Asserts that every case drawn from [`DRAWN_SEED`] ([`drawn`]) for the layouts of [`DRAWN_PASSING`] with a number in
/// `numbers` passes or is no case.
fn assert_drawn_pass(numbers: std::ops::Range<usize>) {
    let solids = Solids::default();
    let mut failed = Vec::new();
    let cases = drawn(DRAWN_SEED, FUZZ_LAYOUTS)
        .into_iter()
        .filter(|(index, _, _)| numbers.contains(index) && DRAWN_PASSING.contains(index));
    for (index, rounds, case) in cases {
        let outcome = run_among(&case, &solids);
        if !outcome.passes() && !matches!(outcome, Outcome::NoCase(_)) {
            let detail: String = outcome.detail().chars().take(DETAIL_SHOWN).collect();
            failed.push(format!(
                "{DRAWN_SEED}/{index} {rounds} {:?} {:.3}: {} {detail}",
                case.part,
                case.distance,
                outcome.kind()
            ));
        }
    }
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

#[test]
fn the_random_layouts_0_to_24_that_pass_stay_passing() {
    assert_drawn_pass(0..25);
}

#[test]
fn the_random_layouts_25_to_49_that_pass_stay_passing() {
    assert_drawn_pass(25..50);
}

#[test]
fn the_random_layouts_50_to_74_that_pass_stay_passing() {
    assert_drawn_pass(50..75);
}

#[test]
fn the_random_layouts_75_to_99_that_pass_stay_passing() {
    assert_drawn_pass(75..100);
}

#[test]
fn the_random_layouts_100_to_124_that_pass_stay_passing() {
    assert_drawn_pass(100..125);
}

#[test]
fn the_random_layouts_125_to_149_that_pass_stay_passing() {
    assert_drawn_pass(125..150);
}

#[test]
fn the_random_layouts_150_to_174_that_pass_stay_passing() {
    assert_drawn_pass(150..175);
}

#[test]
fn the_random_layouts_175_to_199_that_pass_stay_passing() {
    assert_drawn_pass(175..200);
}
