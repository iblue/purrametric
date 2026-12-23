//! Interference detection: which pairs of solids, each in its world with a rigid motion into a common frame, share
//! volume, by how much and where, and which only touch.
//!
//! **Principle.** Two solids interfere if and only if they share volume as the boolean decides it: the region inside
//! both, read from the boolean's classification of the pair ([`crate::OperationsWorld::shared_region`]), has faces.
//! Where the boundaries meet outside that region, they touch. There is no threshold of volume: a thin overlap thicker
//! than the tolerances is interference, a large face contact is contact. The volume, the centroid and the box of the
//! region are measurements of the region, not part of the decision. A pair whose classification fails is undecided,
//! never dropped and never counted as either.
//!
//! Steps:
//! 1. **Boxes.** Per solid the box of its faces, grown by its largest tolerance, as an oriented box in its own
//!    coordinates; per item that box under the item's motion into the common frame.
//! 2. **Broad phase.** A box tree of the boxes around the moved oriented boxes; the pairs it finds are tested by the
//!    separating test of the oriented boxes. Each box is grown by the tolerance of its own solid, so two boxes parted
//!    by more than nothing hold no points within the sum of the two tolerances of each other. Pairs of items of one
//!    group are dropped.
//! 3. **Different pairs.** Two items meet by their relative motion, taken in the innermost frame that holds both
//!    ([`InterferenceFrame`]); pairs of the same two solids at the same relative motion, bit for bit, are one question,
//!    asked once.
//! 4. **Proof of being apart.** The boundaries of the two solids in pieces with oriented boxes, each solid in its own
//!    coordinates and laid out once for all its pairs ([`EnclosedBody`]). A pair proven apart is decided: the
//!    classification would find no place where the boundaries meet and no part of one solid in the other. Of any other
//!    pair the proof tells which faces of the two may meet ([`EnclosedBody::near_faces`]).
//! 5. **The pair in one world.** The clone of one item's world (O(1)): that with the larger bound of the local
//!    tolerances, so that the other body keeps its tolerances, the first item's on a tie. Two bodies of one world at
//!    the same motion are used as they are; otherwise the other body is copied in and carried by the relative motion
//!    of the two items, so that the body of the world stays exact in its own coordinates and only the other is moved,
//!    once.
//! 6. **Classification** of the pair ([`crate::OperationsWorld::shared_region`]), the boolean's questions asked only of
//!    the faces that may meet, with their edges and vertices.
//! 7. **Measurement.** The volume and the centroid of the region by the divergence theorem over its faces
//!    ([`AnalysisWorld::enclosed_mass_properties`]), its box from the boxes of its faces; the contact by the largest
//!    dimension among its places: the areas of its faces, else the lengths of its curves, else its points. Moved into
//!    the common frame by the motion of the item whose world the pair is in.
//!
//! The different pairs are independent: they run in parallel on the pool, and the pairs come in the order of the items
//! (a before b, sorted by a, then b), so the result does not depend on the threads. A cache returns the result of a
//! pair whose two worlds are the same versions, whose bodies are the same and whose relative motion is the same bit for
//! bit, which is exactly the result a recomputation gives.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use pm_analysis::prelude::*;
use pm_face_algorithms::EnclosedBody;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Box3, BoxTree, MEASURE_ACCURACY, OrientedBox, SolveError, Transform, Vec3, compare_exact};
use pm_oriented_geometry::faces_space_box;
use pm_topology::{BodyId, BodyKind, Closedness, FaceId, World};
use pm_trace::{Module, Span, Trace, map_slots};

use crate::arrangement::NearFaces;
use crate::boolean::BooleanError;
use crate::boolean::shared::{SharedRegion, shared_region};

/// A solid that takes part in a check of interference: a body of a world, in the coordinates of that world.
///
/// Invariant: `body` is a solid of `world`. Established by the caller ([`interference`] asserts it).
#[derive(Clone, Copy, Debug)]
pub struct InterferenceSolid<'w> {
    /// The world of the solid, e.g. that of a part or of the definition of a component.
    pub world: &'w World,
    /// The solid.
    pub body: BodyId,
}

/// A frame items of a check are placed in together, e.g. an occurrence of a sub-assembly: what lies in it moves as one.
///
/// Two items meet by their motion relative to each other, which is taken in the innermost frame that holds both. So the
/// items of a sub-assembly placed several times have, pair by pair, the same relative motion bit for bit at every
/// occurrence, whatever the poses of the occurrences round to, and are decided once.
///
/// Invariant: `motion` is rigid; `within` names a frame before this one, so that the frames form trees. Established by
/// the caller ([`interference`] asserts it).
#[derive(Clone, Copy, Debug)]
pub struct InterferenceFrame {
    /// The index of the frame it is placed in; none for the common frame of the check.
    pub within: Option<usize>,
    /// The rigid motion from its coordinates into those of the frame it is placed in.
    pub motion: Transform,
}

/// A solid placed in a check: a body of a part, or a body of the definition of an occurrence of an assembly at the
/// pose of the occurrence in its assembly.
///
/// Invariant: `motion` is rigid; `solid` is an index of the solids of the check, `frame` one of its frames.
/// Established by the caller ([`interference`] asserts it).
#[derive(Clone, Copy, Debug)]
pub struct InterferenceItem {
    /// The index of the solid among the solids of the check.
    pub solid: usize,
    /// The index of the frame it is placed in; none for the common frame of the check.
    pub frame: Option<usize>,
    /// The rigid motion from the coordinates of the solid's world into the frame it is placed in.
    pub motion: Transform,
    /// The group of the item: two items of one group are not checked against each other, e.g. the bodies of one
    /// multi-body part in an assembly, or the components of a sub-assembly taken as one component. None for an item
    /// checked against every other.
    pub group: Option<usize>,
}

/// How two items of a check meet ([`interference`]), in the common frame.
#[derive(Clone, Debug, PartialEq)]
pub struct InterferencePair {
    /// The index of the first item.
    pub a: usize,
    /// The index of the second item, after `a`.
    pub b: usize,
    /// How they meet.
    pub meeting: Meeting,
}

/// How two solids meet: what they share and where they touch, or why that is undecided.
///
/// Invariant: a decided meeting [`interference`] returns has a shared volume or a contact or both; one with neither
/// (a pair that is apart) only stands in its cache.
#[derive(Clone, Debug, PartialEq)]
pub enum Meeting {
    /// The classification of the pair decided it.
    Decided {
        /// The volume both share; none where they only touch.
        shared: Option<SharedVolume>,
        /// Where they touch outside the region they share; none where they do not, or where contacts were not asked
        /// for.
        contact: Option<Contact>,
    },
    /// The classification or a measurement of the pair failed.
    Undecided(Undecided),
}

/// The region two solids share, measured.
#[derive(Clone, Debug, PartialEq)]
pub struct SharedVolume {
    /// Its volume, in mm³, to the accuracy of a measurement relative to its box ([`MEASURE_ACCURACY`] times L³, L the
    /// diagonal of the box of its faces).
    pub volume: f64,
    /// Its centroid, in the common frame.
    pub centroid: Vec3,
    /// A box around it in the common frame: around the boxes of its faces.
    pub bounds: Box3,
}

/// Where two solids touch outside the region they share: the largest dimension among the places where they touch, and
/// its measure summed over the places of that dimension.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Contact {
    /// In points only.
    Point,
    /// Along curves, of this length in mm altogether.
    Curve {
        /// The sum of the lengths of the curves.
        length: f64,
    },
    /// In areas, of this area in mm² altogether.
    Area {
        /// The sum of the areas of the faces of the first solid lying on the second.
        area: f64,
    },
}

/// Why a pair is undecided.
#[derive(Clone, Debug, PartialEq)]
pub enum Undecided {
    /// The boolean's classification of the pair failed.
    Classification {
        /// The failure, its objects those of the world of the pair.
        error: BooleanError,
        /// The names of the objects of the failure ([`BooleanError::objects`]).
        objects: Vec<Name>,
        /// The place of the failure, in the common frame.
        position: Option<Vec3>,
    },
    /// The volume of the region, the area of a face of contact or the length of a curve of contact did not converge.
    Measure(SolveError),
}

/// The results of the last check of interference, by pair: what a check reuses for a pair whose two worlds are the
/// same versions ([`World::same_version`]), whose two bodies are the same and whose relative motion is the same bit
/// for bit, in the frame of the world of the pair.
///
/// Invariant: every entry was computed from the worlds it holds. Established by [`interference`], which keeps only
/// the pairs of its call, so the cache holds at most one version of each world beside the current.
///
/// # Cost
/// Per pair of the last check its key (14 words), two clones of worlds (sharing their arenas with the worlds of the
/// caller) and its result.
#[derive(Clone, Debug, Default)]
pub struct InterferenceCache {
    entries: BTreeMap<PairKey, Vec<CacheEntry>>,
}

/// What the result of a pair depends on besides the versions of its worlds.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct PairKey {
    bodies: [BodyId; 2],
    relative: [i64; 12],
    contacts: bool,
}

/// The result of a pair for the versions of its worlds, in the frame of the world of the pair.
#[derive(Clone, Debug)]
struct CacheEntry {
    worlds: [World; 2],
    meeting: Meeting,
}

/// The region two placed solids share and where they touch, in the world of the pair, with the motion of that world
/// into the common frame ([`pair_region`]): what a view shows of a pair.
#[derive(Clone, Debug)]
pub struct PairRegion {
    /// The world of the pair, both solids imprinted along their cut edges.
    pub world: World,
    /// The region and the contacts, faces of `world`.
    pub region: SharedRegion,
    /// The rigid motion from the coordinates of `world` into the common frame.
    pub motion: Transform,
}

/// Which solids of `items` share volume and, with `contacts`, which touch: per pair of items that is not apart, how
/// they meet, by the boolean's classification of the pair (see the module).
///
/// # Parameters
/// - `solids`: the solids, each a body of its world; an item names one by its index, several items may name one
///   (the occurrences of one part).
/// - `frames`: the frames the items are placed in, each after the one it is placed in, e.g. the occurrences of
///   sub-assemblies; empty where every item is placed in the common frame.
/// - `items`: the solids placed in their frames. Their order is the order of the result.
/// - `contacts`: whether pairs that only touch are listed and the contacts of interfering pairs measured.
/// - `cache`: the results of the last check, which this one reuses and then replaces with its own.
///
/// # Returns
/// The pairs that share volume, touch (with `contacts`) or are undecided, sorted by a, then b; a pair that is apart,
/// or only touches without `contacts`, is not listed.
///
/// # Preconditions
/// Every solid is a solid of its world; every item names a solid of `solids` and a frame of `frames` or none; a frame
/// is placed in one before it; every motion is rigid.
///
/// # Cost
/// O(n log n) for the broad phase of n items, a box of the faces of each solid; per pair it leaves the motions up to
/// the innermost common frame, O(depth of the frames), and a lookup of its key. Then per different pair of solids and
/// relative motion among them that is not in the cache the proof that the two lie apart
/// ([`EnclosedBody::near_faces`]), and only where it fails a clone of a world (O(1)), a copy of the other body where the
/// bodies are not of one world at one motion, the phases 1 to 6 of a boolean of the two
/// ([`crate::OperationsWorld::shared_region`]) on the faces that may meet and the quadrature of the region, the pairs in
/// parallel on the pool.
///
/// # Examples
/// ```
/// use pm_numerics::{Transform, Vec3};
/// use pm_operations::{InterferenceCache, InterferenceItem, InterferenceSolid, Meeting, interference};
/// # use pm_geometry::{Curve, Frame, Line, Plane};
/// # use pm_naming::{Name, Token};
/// # use pm_operations::prelude::*;
/// # use pm_operations::{ProfileLoop, ProfileSegment, SweepCell};
/// # use pm_topology::{BodyId, Direction, World};
/// # fn block(world: &mut World, n: u32, min: Vec3, max: Vec3) -> BodyId {
/// #     let c = [min, Vec3::new(max.x, min.y, min.z), Vec3::new(max.x, max.y, min.z), Vec3::new(min.x, max.y, min.z)];
/// #     let name = |token, k: u32| Name::numbered(None, token, n * 100 + k);
/// #     let segments = (0..4).map(|i| {
/// #         let (p, q) = (c[i], c[(i + 1) % 4]);
/// #         let curve = Curve::Line(Line::new(p, (q - p).normalized().expect("not zero")));
/// #         let (direction, name) = (Direction::Along, name(Token::Line, i as u32));
/// #         ProfileSegment { curve, t0: 0.0, t1: p.dist(q), direction, name }
/// #     }).collect();
/// #     let loops = [ProfileLoop { segments, corners: c.to_vec() }];
/// #     let plane = Plane::new(Frame::new(min, Vec3::Z, Vec3::X).expect("not parallel"));
/// #     let (region, body) = (name(Token::Region, 10), name(Token::Body, 11));
/// #     let sheet = world.planar_sheet(plane, &loops, region, body).expect("a profile");
/// #     let mut k = 20;
/// #     let made = |_: &World, _: SweepCell| { k += 1; Some(name(Token::Side, k)) };
/// #     let solid = world.extrude(sheet, Vec3::Z * (max.z - min.z), name(Token::Body, 12), made).expect("a solid");
/// #     world.remove_body(sheet);
/// #     solid
/// # }
/// // One cube of 10 mm, placed twice: the second shifted by 8 mm along x, so that both share 2 × 10 × 10 mm³.
/// let mut world = World::new();
/// let cube = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
/// let solids = [InterferenceSolid { world: &world, body: cube }];
/// let at = |x: f64| InterferenceItem {
///     solid: 0,
///     frame: None,
///     motion: Transform::from_translation(Vec3::X * x),
///     group: None,
/// };
/// let pairs = interference(&solids, &[], &[at(0.0), at(8.0)], false, &mut InterferenceCache::default());
/// let Meeting::Decided { shared: Some(shared), contact: None } = &pairs[0].meeting else { panic!("they overlap") };
/// assert!((shared.volume - 200.0).abs() < 1e-6);
/// assert!(shared.centroid.dist(Vec3::new(9.0, 5.0, 5.0)) < 1e-9);
/// ```
pub fn interference(
    solids: &[InterferenceSolid<'_>],
    frames: &[InterferenceFrame],
    items: &[InterferenceItem],
    contacts: bool,
    cache: &mut InterferenceCache,
) -> Vec<InterferencePair> {
    Trace::span(Span::Interference, Module::Operations, || {
        check_placement(solids, frames, items);
        let placed = Placed::new(frames, items);
        let candidates = candidates(solids, items, &placed.motions);
        let places: Vec<PairPlace> = candidates
            .iter()
            .map(|&(a, b)| {
                PairPlace::of(
                    solids,
                    [items[a].solid, items[b].solid],
                    placed.relative(a, b),
                    contacts,
                )
            })
            .collect();
        // The pairs of the same two solids at the same relative motion are decided once: per pair the index of the
        // first of them among the different ones.
        let mut different: Vec<&PairPlace> = Vec::new();
        let mut index: BTreeMap<([usize; 2], &PairKey), usize> = BTreeMap::new();
        let decided_as: Vec<usize> = places
            .iter()
            .map(|place| {
                *index.entry((place.solids, &place.key)).or_insert_with(|| {
                    different.push(place);
                    different.len() - 1
                })
            })
            .collect();
        let cached: Vec<Option<Meeting>> = different.iter().map(|place| cache.get(solids, place)).collect();
        let missing: Vec<&PairPlace> = different
            .iter()
            .zip(&cached)
            .filter(|(_, hit)| hit.is_none())
            .map(|(&place, _)| place)
            .collect();
        let enclosed = Enclosed::new(solids);
        let mut computed = map_slots(Module::Operations, &missing, |place| meet(&enclosed, place)).into_iter();
        let meetings: Vec<Meeting> = cached
            .into_iter()
            .map(|hit| {
                hit.unwrap_or_else(|| {
                    computed
                        .next()
                        .expect("a meeting is computed for every pair the cache does not hold")
                })
            })
            .collect();
        let mut entries: BTreeMap<PairKey, Vec<CacheEntry>> = BTreeMap::new();
        for (place, meeting) in different.iter().zip(&meetings) {
            entries.entry(place.key.clone()).or_default().push(CacheEntry {
                worlds: place.solids.map(|solid| solids[solid].world.clone()),
                meeting: meeting.clone(),
            });
        }
        cache.entries = entries;
        let mut pairs = Vec::new();
        for ((&(a, b), place), &decided) in candidates.iter().zip(&places).zip(&decided_as) {
            let meeting = &meetings[decided];
            let listed = match meeting {
                Meeting::Decided { shared, contact } => shared.is_some() || contact.is_some(),
                Meeting::Undecided(_) => true,
            };
            if listed {
                let base = [a, b][place.base];
                pairs.push(InterferencePair {
                    a,
                    b,
                    meeting: meeting.moved(&placed.motions[base]),
                });
            }
        }
        pairs
    })
}

/// The region two solids share and where they touch, in the world of the pair with its motion into the common frame:
/// what [`interference`] decides the pair by, for a view of the pair.
///
/// # Parameters
/// - `solids`, `frames`: as for [`interference`].
/// - `items`: the two solids placed in their frames.
///
/// # Returns
/// The world of the pair, the region and the contacts in it, and the motion of the world into the common frame.
///
/// # Preconditions
/// Those of [`interference`], and the two items are not one body at one motion.
///
/// # Errors
/// [`Undecided::Classification`] where the classification of the pair fails, as the pair is listed by
/// [`interference`]: the failure of [`crate::OperationsWorld::shared_region`] with its objects named in the world of
/// the pair.
///
/// # Cost
/// One pair of [`interference`] without its measurement, classified also where the two are apart, and a composition of
/// motions per frame.
pub fn pair_region(
    solids: &[InterferenceSolid<'_>],
    frames: &[InterferenceFrame],
    items: &[InterferenceItem; 2],
) -> Result<PairRegion, Undecided> {
    check_placement(solids, frames, items);
    let placed = Placed::new(frames, items);
    let place = PairPlace::of(solids, items.map(|item| item.solid), placed.relative(0, 1), true);
    let near = match Enclosed::new(solids).compare(&place) {
        Proof::Apart => Some(Vec::new()),
        Proof::MeetingOnlyIn(near) => Some(near),
        Proof::Nothing => None,
    };
    let (mut world, bodies, near) = place.world(solids, near.as_deref());
    let region = classified(&mut world, bodies, near)?;
    Ok(PairRegion {
        world,
        region,
        motion: placed.motions[place.base],
    })
}

/// Checks the preconditions of a check of `items` ([`interference`]).
///
/// # Cost
/// O(solids + frames + items).
fn check_placement(solids: &[InterferenceSolid<'_>], frames: &[InterferenceFrame], items: &[InterferenceItem]) {
    for solid in solids {
        assert!(
            solid.world.body(solid.body).kind() == BodyKind::Solid,
            "only solids are checked for interference, {:?} is a sheet",
            solid.body
        );
    }
    for (k, frame) in frames.iter().enumerate() {
        assert!(
            frame.within.is_none_or(|within| within < k) && frame.motion.is_rigid(),
            "a frame is placed in one before it by a rigid motion, got {frame:?} at {k}"
        );
    }
    for item in items {
        assert!(
            item.solid < solids.len() && item.frame.is_none_or(|frame| frame < frames.len()) && item.motion.is_rigid(),
            "an item names one of {} solids and of {} frames with a rigid motion, got {item:?}",
            solids.len(),
            frames.len()
        );
    }
}

/// The items of a check in the common frame, and the motions of two of them in the innermost frame that holds both.
struct Placed<'a> {
    frames: &'a [InterferenceFrame],
    items: &'a [InterferenceItem],
    /// Per item its motion into the common frame.
    motions: Vec<Transform>,
}

impl<'a> Placed<'a> {
    /// The motion of every item into the common frame: its own, then those of the frames it is placed in, innermost
    /// first.
    ///
    /// # Preconditions
    /// As for [`interference`].
    ///
    /// # Cost
    /// One composition per frame and per item.
    fn new(frames: &'a [InterferenceFrame], items: &'a [InterferenceItem]) -> Placed<'a> {
        let mut whole: Vec<Transform> = Vec::with_capacity(frames.len());
        let into = |motion: Transform, within: Option<usize>, whole: &[Transform]| match within {
            Some(frame) => motion.then(&whole[frame]),
            None => motion,
        };
        for frame in frames {
            whole.push(into(frame.motion, frame.within, &whole));
        }
        Placed {
            frames,
            items,
            motions: items.iter().map(|item| into(item.motion, item.frame, &whole)).collect(),
        }
    }

    /// The motions of the items `a` and `b` into the innermost frame that holds both: every frame is placed in one
    /// before it, so of two different frames the later one does not hold the other and is left first.
    ///
    /// # Cost
    /// O(depth of the frames).
    fn relative(&self, a: usize, b: usize) -> [Transform; 2] {
        let mut motions = [a, b].map(|k| self.items[k].motion);
        let mut at = [a, b].map(|k| self.items[k].frame);
        while at[0] != at[1] {
            let later = usize::from(at[1] > at[0]);
            let frame = &self.frames[at[later].expect("of two different places the later one is a frame")];
            motions[later] = motions[later].then(&frame.motion);
            at[later] = frame.within;
        }
        motions
    }
}

/// How one pair is put into one world (step 5 of the module).
#[derive(Clone, Debug)]
struct PairPlace {
    /// The solids of the two items, in their order.
    solids: [usize; 2],
    /// Which of the two the world of the pair is the clone of.
    base: usize,
    /// None where both are bodies of one world at the same motion; otherwise the motion of the other body in the
    /// coordinates of the base.
    relative: Option<Transform>,
    /// The key of the pair in the cache.
    key: PairKey,
}

impl PairPlace {
    /// The place of the pair of the solids `pair` at `motions` in one frame: the base is the one whose world has the
    /// larger bound of the local tolerances, the first on a tie.
    fn of(solids: &[InterferenceSolid<'_>], pair: [usize; 2], motions: [Transform; 2], contacts: bool) -> PairPlace {
        let worlds = pair.map(|solid| solids[solid].world);
        let bodies = pair.map(|solid| solids[solid].body);
        let larger = compare_exact(
            worlds[1].tolerance_bound(),
            worlds[0].tolerance_bound(),
            "the bounds of two worlds as stored, of which the larger holds the tolerances of both",
        );
        let base = usize::from(larger == std::cmp::Ordering::Greater);
        let one_place = worlds[0].same_version(worlds[1])
            && bodies[0] != bodies[1]
            && motions[0].total_order_key() == motions[1].total_order_key();
        let relative = (!one_place).then(|| motions[1 - base].then(&motions[base].inverse()));
        PairPlace {
            solids: pair,
            base,
            relative,
            key: PairKey {
                bodies,
                relative: relative.unwrap_or(Transform::IDENTITY).total_order_key(),
                contacts,
            },
        }
    }

    /// The world of the pair and the two bodies in it, in the order of the items, and the pairs `near` of a face of the
    /// base and a face of the other solid that may meet, where they are known, as the faces of that world.
    ///
    /// # Cost
    /// A clone of a world (O(1)) and, where the bodies are not of one world at one motion, the copy of the other body
    /// and its image under the relative motion; a binary search per pair of `near`.
    fn world(
        &self,
        solids: &[InterferenceSolid<'_>],
        near: Option<&[(FaceId, FaceId)]>,
    ) -> (World, [BodyId; 2], Option<NearFaces>) {
        let [on, other] = [self.base, 1 - self.base].map(|k| solids[self.solids[k]]);
        let mut world = on.world.clone();
        let (moved, near) = match &self.relative {
            None => (other.body, near.map(|near| NearFaces::new(near.iter().copied()))),
            Some(relative) => {
                let copy = world.copy_body_from(other.world, other.body);
                world
                    .transform_body(copy.body, relative)
                    .expect("a rigid motion has an image of every body, and the world holds the larger bound");
                let copied = |face: FaceId| {
                    let at = copy
                        .faces
                        .binary_search_by_key(&face, |&(original, _)| original)
                        .expect("the copy has a face for every face of the body");
                    copy.faces[at].1
                };
                let near = near.map(|near| NearFaces::new(near.iter().map(|&(on, other)| (on, copied(other)))));
                (copy.body, near)
            }
        };
        let mut bodies = [on.body, moved];
        if self.base == 1 {
            bodies.swap(0, 1);
        }
        (world, bodies, near)
    }
}

impl InterferenceCache {
    /// The meeting of the pair at `place` in the frame of its world, if the cache holds it for the worlds of its
    /// solids.
    fn get(&self, solids: &[InterferenceSolid<'_>], place: &PairPlace) -> Option<Meeting> {
        let worlds = place.solids.map(|s| solids[s].world);
        self.entries.get(&place.key).and_then(|entries| {
            entries
                .iter()
                .find(|entry| entry.worlds[0].same_version(worlds[0]) && entry.worlds[1].same_version(worlds[1]))
                .map(|entry| entry.meeting.clone())
        })
    }
}

/// The pairs of items the broad phase leaves (steps 1 and 2 of the module), the items at `motions` in the common
/// frame, sorted, a before b.
///
/// # Cost
/// A box of the faces of each solid, O(n log n) for the tree of the n items and a query per item.
fn candidates(
    solids: &[InterferenceSolid<'_>],
    items: &[InterferenceItem],
    motions: &[Transform],
) -> Vec<(usize, usize)> {
    let own: Vec<OrientedBox> = solids
        .iter()
        .map(|solid| {
            let body = solid.world.body(solid.body);
            OrientedBox::from_box(&faces_space_box(body.faces()).expanded(body.largest_tolerance()))
        })
        .collect();
    let moved: Vec<OrientedBox> = items
        .iter()
        .zip(motions)
        .map(|(item, motion)| own[item.solid].moved(motion))
        .collect();
    let tree = BoxTree::new(moved.iter().map(OrientedBox::bounding_box).collect());
    let mut pairs = Vec::new();
    for (a, item) in items.iter().enumerate() {
        for b in tree.query(&moved[a].bounding_box()) {
            let one_group = item.group.is_some() && item.group == items[b].group;
            if b > a && !one_group && !moved[a].parts_from(&moved[b], 0.0) {
                pairs.push((a, b));
            }
        }
    }
    pairs.sort_unstable();
    pairs
}

/// The solids of a check, each enclosed for the proof that it lies apart from others ([`EnclosedBody`]) when the first
/// pair asks for it.
struct Enclosed<'a, 'w> {
    solids: &'a [InterferenceSolid<'w>],
    /// Per solid its enclosure; none for a solid with an open shell, which has no inside to prove anything about.
    bodies: Vec<OnceLock<Option<EnclosedBody<'w>>>>,
}

impl<'a, 'w> Enclosed<'a, 'w> {
    /// `solids`, none of them enclosed yet.
    fn new(solids: &'a [InterferenceSolid<'w>]) -> Enclosed<'a, 'w> {
        Enclosed {
            solids,
            bodies: solids.iter().map(|_| OnceLock::new()).collect(),
        }
    }

    /// The solid `solid` enclosed; none where a shell of it is open.
    fn body(&self, solid: usize) -> Option<&EnclosedBody<'w>> {
        self.bodies[solid]
            .get_or_init(|| {
                let InterferenceSolid { world, body } = self.solids[solid];
                let body = world.body(body);
                (Closedness::of_faces(body.faces()) == Closedness::Closed).then(|| EnclosedBody::new(body))
            })
            .as_ref()
    }

    /// What the enclosures of the two solids of the pair at `place` prove about it.
    fn compare(&self, place: &PairPlace) -> Proof {
        let [on, other] = [place.base, 1 - place.base].map(|k| self.body(place.solids[k]));
        let (Some(on), Some(other)) = (on, other) else {
            return Proof::Nothing;
        };
        let motion = place.relative.unwrap_or(Transform::IDENTITY);
        let near = on.near_faces(other, &motion);
        if near.is_empty() && on.shares_no_material_with(other, &motion) {
            return Proof::Apart;
        }
        Proof::MeetingOnlyIn(near)
    }
}

/// What the enclosures of two solids prove about how they meet ([`Enclosed::compare`]).
#[derive(Clone, Debug, PartialEq, Eq)]
enum Proof {
    /// They lie apart.
    Apart,
    /// Only these pairs of a face of the base and a face of the other solid may meet, by their IDs in the worlds of the
    /// solids; none where one solid lies in the other.
    MeetingOnlyIn(Vec<(FaceId, FaceId)>),
    /// Nothing: a solid with an open shell.
    Nothing,
}

/// How the pair at `place` meets, in the frame of the world of the pair: apart where the enclosures of the two solids
/// prove it (step 4 of the module), otherwise as its classification decides, which is asked only about the faces that
/// may meet ([`classify_and_measure`]).
fn meet(enclosed: &Enclosed<'_, '_>, place: &PairPlace) -> Meeting {
    match enclosed.compare(place) {
        Proof::Apart => Meeting::Decided {
            shared: None,
            contact: None,
        },
        Proof::MeetingOnlyIn(near) => classify_and_measure(enclosed.solids, place, Some(&near)),
        Proof::Nothing => classify_and_measure(enclosed.solids, place, None),
    }
}

/// How the pair at `place` meets by the boolean's classification, in the frame of the world of the pair (steps 5 to 7
/// of the module). Where `near` names the pairs of faces that may meet, as [`Proof::MeetingOnlyIn`], the boolean asks
/// no other; without it every pair is asked, the general way.
fn classify_and_measure(
    solids: &[InterferenceSolid<'_>],
    place: &PairPlace,
    near: Option<&[(FaceId, FaceId)]>,
) -> Meeting {
    let (mut world, bodies, near) = place.world(solids, near);
    match classified(&mut world, bodies, near) {
        Ok(region) => measured(&world, &region, place.key.contacts)
            .unwrap_or_else(|error| Meeting::Undecided(Undecided::Measure(error))),
        Err(undecided) => Meeting::Undecided(undecided),
    }
}

/// The region the two `bodies` of the world of a pair share and where they touch (step 6 of the module), with the pairs
/// of their faces that may meet where they are known.
///
/// # Errors
/// [`Undecided::Classification`] with the failure of the classification, its objects named in `world`, where the
/// pieces it names live.
fn classified(world: &mut World, bodies: [BodyId; 2], near: Option<NearFaces>) -> Result<SharedRegion, Undecided> {
    shared_region(world, bodies[0], bodies[1], near).map_err(|error| {
        let (objects, position) = error.objects(world);
        Undecided::Classification {
            error,
            objects,
            position,
        }
    })
}

/// The measures of `region` in `world` (step 7 of the module): the volume, the centroid and the box of the region
/// where it has faces, and with `contacts` the contact by its largest dimension.
///
/// # Errors
/// The failure of the first quadrature that does not converge.
fn measured(world: &World, region: &SharedRegion, contacts: bool) -> Result<Meeting, SolveError> {
    let shared = if region.faces.is_empty() {
        None
    } else {
        let bounds = faces_space_box(region.faces.iter().map(|&f| world.face(f)));
        let size = bounds.diagonal();
        let mass = world.enclosed_mass_properties(&region.faces, MEASURE_ACCURACY * size * size * size)?;
        Some(SharedVolume {
            volume: mass.volume,
            centroid: mass.centroid,
            bounds,
        })
    };
    let places = &region.contacts;
    let contact = if !contacts {
        None
    } else if !places.faces.is_empty() {
        let areas: Vec<f64> = places
            .faces
            .iter()
            .map(|&f| world.face(f).area())
            .collect::<Result<_, _>>()?;
        Some(Contact::Area {
            area: areas.iter().sum(),
        })
    } else if !places.curves.is_empty() {
        let lengths: Vec<f64> = places
            .curves
            .iter()
            .map(|c| c.curve.length(c.t0, c.t1))
            .collect::<Result<_, _>>()?;
        Some(Contact::Curve {
            length: lengths.iter().sum(),
        })
    } else if !places.points.is_empty() {
        Some(Contact::Point)
    } else {
        None
    };
    Ok(Meeting::Decided { shared, contact })
}

impl Meeting {
    /// The meeting carried by the rigid `motion` from the frame of the world of its pair into the common frame: its
    /// centroid, its box and the place of its failure. Volumes, areas and lengths stay.
    ///
    /// # Cost
    /// O(1).
    fn moved(&self, motion: &Transform) -> Meeting {
        match self {
            Meeting::Decided { shared, contact } => Meeting::Decided {
                shared: shared.as_ref().map(|s| SharedVolume {
                    volume: s.volume,
                    centroid: motion.apply_point(s.centroid),
                    bounds: s.bounds.transformed(motion),
                }),
                contact: *contact,
            },
            Meeting::Undecided(Undecided::Classification {
                error,
                objects,
                position,
            }) => Meeting::Undecided(Undecided::Classification {
                error: error.clone(),
                objects: objects.clone(),
                position: position.map(|p| motion.apply_point(p)),
            }),
            Meeting::Undecided(Undecided::Measure(error)) => Meeting::Undecided(Undecided::Measure(*error)),
        }
    }
}

#[cfg(test)]
#[path = "interference_tests.rs"]
mod tests;
