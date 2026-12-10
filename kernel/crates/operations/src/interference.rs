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
//!    coordinates; per item that box under the item's motion.
//! 2. **Broad phase.** A box tree of the boxes around the moved oriented boxes; the pairs it finds are tested by the
//!    separating test of the oriented boxes. Each box is grown by the tolerance of its own solid, so two boxes parted
//!    by more than nothing hold no points within the sum of the two tolerances of each other. Pairs of items of one
//!    group are dropped.
//! 3. **The pair in one world.** The clone of one item's world (O(1)): that with the larger bound of the local
//!    tolerances, so that the other body keeps its tolerances, the first item's on a tie. Two bodies of one world at
//!    the same motion are used as they are; otherwise the other body is copied in and carried by the relative motion
//!    of the two items, so that the body of the world stays exact in its own coordinates and only the other is moved,
//!    once.
//! 4. **Classification** of the pair ([`crate::OperationsWorld::shared_region`]).
//! 5. **Measurement.** The volume and the centroid of the region by the divergence theorem over its faces
//!    ([`AnalysisWorld::enclosed_mass_properties`]), its box from the boxes of its faces; the contact by the largest
//!    dimension among its places: the areas of its faces, else the lengths of its curves, else its points. Moved into
//!    the common frame by the motion of the world of the pair.
//!
//! The pairs are independent: they run in parallel on the pool and come in the order of the items (a before b, the
//! pairs sorted by a, then b), so the result does not depend on the threads. A cache returns the result of a pair
//! whose two worlds are the same versions, whose bodies are the same and whose relative motion is the same bit for
//! bit, which is exactly the result a recomputation gives.

use std::collections::BTreeMap;

use pm_analysis::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Box3, BoxTree, MEASURE_ACCURACY, OrientedBox, SolveError, Transform, Vec3, compare_exact};
use pm_oriented_geometry::faces_space_box;
use pm_topology::{BodyId, BodyKind, World};
use pm_trace::{Module, Span, Trace, map_slots};

use crate::OperationsWorld;
use crate::boolean::BooleanError;
use crate::boolean::shared::SharedRegion;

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

/// A solid placed in the common frame of a check: a body of a part, or a body of the definition of an occurrence of
/// an assembly at the pose of the occurrence.
///
/// Invariant: `motion` is rigid; `solid` is an index of the solids of the check. Established by the caller
/// ([`interference`] asserts it).
#[derive(Clone, Copy, Debug)]
pub struct InterferenceItem {
    /// The index of the solid among the solids of the check.
    pub solid: usize,
    /// The rigid motion from the coordinates of the solid's world into the common frame.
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
/// - `items`: the solids placed in the common frame. Their order is the order of the result.
/// - `contacts`: whether pairs that only touch are listed and the contacts of interfering pairs measured.
/// - `cache`: the results of the last check, which this one reuses and then replaces with its own.
///
/// # Returns
/// The pairs that share volume, touch (with `contacts`) or are undecided, sorted by a, then b; a pair that is apart,
/// or only touches without `contacts`, is not listed.
///
/// # Preconditions
/// Every solid is a solid of its world; every item names a solid of `solids` and has a rigid motion.
///
/// # Cost
/// O(n log n) for the broad phase of n items, a box of the faces of each solid; then per pair it leaves that is not in
/// the cache a clone of a world (O(1)), a copy of the other body where the bodies are not of one world at one motion,
/// the phases 1 to 6 of a boolean of the two ([`crate::OperationsWorld::shared_region`]) and the quadrature of the
/// region, the pairs in parallel on the pool.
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
/// let at = |x: f64| InterferenceItem { solid: 0, motion: Transform::from_translation(Vec3::X * x), group: None };
/// let pairs = interference(&solids, &[at(0.0), at(8.0)], false, &mut InterferenceCache::default());
/// let Meeting::Decided { shared: Some(shared), contact: None } = &pairs[0].meeting else { panic!("they overlap") };
/// assert!((shared.volume - 200.0).abs() < 1e-6);
/// assert!(shared.centroid.dist(Vec3::new(9.0, 5.0, 5.0)) < 1e-9);
/// ```
pub fn interference(
    solids: &[InterferenceSolid<'_>],
    items: &[InterferenceItem],
    contacts: bool,
    cache: &mut InterferenceCache,
) -> Vec<InterferencePair> {
    Trace::span(Span::Interference, Module::Operations, || {
        for solid in solids {
            assert!(
                solid.world.body(solid.body).kind() == BodyKind::Solid,
                "only solids are checked for interference, {:?} is a sheet",
                solid.body
            );
        }
        for item in items {
            assert!(
                item.solid < solids.len() && item.motion.is_rigid(),
                "an item names one of {} solids with a rigid motion, got {item:?}",
                solids.len()
            );
        }
        let candidates = candidates(solids, items);
        let places: Vec<PairPlace> = candidates
            .iter()
            .map(|&(a, b)| PairPlace::of(solids, &items[a], &items[b], contacts))
            .collect();
        let cached: Vec<Option<Meeting>> = places.iter().map(|place| cache.get(solids, place)).collect();
        let missing: Vec<&PairPlace> = places
            .iter()
            .zip(&cached)
            .filter(|(_, hit)| hit.is_none())
            .map(|(place, _)| place)
            .collect();
        let mut computed = map_slots(Module::Operations, &missing, |place| meet(solids, place)).into_iter();
        let mut entries: BTreeMap<PairKey, Vec<CacheEntry>> = BTreeMap::new();
        let mut pairs = Vec::new();
        for ((&(a, b), place), hit) in candidates.iter().zip(&places).zip(cached) {
            let meeting = hit.unwrap_or_else(|| {
                computed
                    .next()
                    .expect("a meeting is computed for every pair the cache does not hold")
            });
            entries.entry(place.key.clone()).or_default().push(CacheEntry {
                worlds: [
                    solids[place.solids[0]].world.clone(),
                    solids[place.solids[1]].world.clone(),
                ],
                meeting: meeting.clone(),
            });
            let listed = match &meeting {
                Meeting::Decided { shared, contact } => shared.is_some() || contact.is_some(),
                Meeting::Undecided(_) => true,
            };
            if listed {
                pairs.push(InterferencePair {
                    a,
                    b,
                    meeting: meeting.moved(&place.motion),
                });
            }
        }
        cache.entries = entries;
        pairs
    })
}

/// The region the items `a` and `b` share and where they touch, in the world of the pair with its motion into the
/// common frame: what [`interference`] decides the pair by, for a view of the pair.
///
/// # Parameters
/// - `a`, `b`: the two solids, each with its rigid motion into the common frame.
///
/// # Returns
/// The world of the pair, the region and the contacts in it, and the motion of the world into the common frame.
///
/// # Preconditions
/// Both are solids of their worlds, both motions are rigid, and they are not one body at one motion.
///
/// # Errors
/// [`Undecided::Classification`] where the classification of the pair fails, as the pair is listed by
/// [`interference`]: the failure of [`crate::OperationsWorld::shared_region`] with its objects named in the world of
/// the pair.
///
/// # Cost
/// One pair of [`interference`] without its measurement.
pub fn pair_region(
    a: (InterferenceSolid<'_>, &Transform),
    b: (InterferenceSolid<'_>, &Transform),
) -> Result<PairRegion, Undecided> {
    let solids = [a.0, b.0];
    let place = PairPlace::of(
        &solids,
        &InterferenceItem {
            solid: 0,
            motion: *a.1,
            group: None,
        },
        &InterferenceItem {
            solid: 1,
            motion: *b.1,
            group: None,
        },
        true,
    );
    let (mut world, bodies) = place.world(&solids);
    let region = classified(&mut world, bodies)?;
    Ok(PairRegion {
        world,
        region,
        motion: place.motion,
    })
}

/// How one pair is put into one world (step 3 of the module).
#[derive(Clone, Debug)]
struct PairPlace {
    /// The solids of the two items, in their order.
    solids: [usize; 2],
    /// Which of the two the world of the pair is the clone of.
    base: usize,
    /// None where both are bodies of one world at the same motion; otherwise the motion of the other body in the
    /// coordinates of the base.
    relative: Option<Transform>,
    /// The motion of the world of the pair into the common frame: that of the base.
    motion: Transform,
    /// The key of the pair in the cache.
    key: PairKey,
}

impl PairPlace {
    /// The place of the pair of `a` and `b`: the base is the item whose world has the larger bound of the local
    /// tolerances, `a` on a tie.
    fn of(solids: &[InterferenceSolid<'_>], a: &InterferenceItem, b: &InterferenceItem, contacts: bool) -> PairPlace {
        let worlds = [solids[a.solid].world, solids[b.solid].world];
        let larger = compare_exact(
            worlds[1].tolerance_bound(),
            worlds[0].tolerance_bound(),
            "the bounds of two worlds as stored, of which the larger holds the tolerances of both",
        );
        let base = usize::from(larger == std::cmp::Ordering::Greater);
        let items = [a, b];
        let (on, other) = (items[base], items[1 - base]);
        let one_place = worlds[0].same_version(worlds[1])
            && solids[a.solid].body != solids[b.solid].body
            && a.motion.total_order_key() == b.motion.total_order_key();
        let relative = (!one_place).then(|| other.motion.then(&on.motion.inverse()));
        PairPlace {
            solids: [a.solid, b.solid],
            base,
            relative,
            motion: on.motion,
            key: PairKey {
                bodies: [solids[a.solid].body, solids[b.solid].body],
                relative: relative.unwrap_or(Transform::IDENTITY).total_order_key(),
                contacts,
            },
        }
    }

    /// The world of the pair and the two bodies in it, in the order of the items.
    ///
    /// # Cost
    /// A clone of a world (O(1)) and, where the bodies are not of one world at one motion, the copy of the other body
    /// and its image under the relative motion.
    fn world(&self, solids: &[InterferenceSolid<'_>]) -> (World, [BodyId; 2]) {
        let [on, other] = [self.base, 1 - self.base].map(|k| solids[self.solids[k]]);
        let mut world = on.world.clone();
        let moved = match &self.relative {
            None => other.body,
            Some(relative) => {
                let copy = world.copy_body_from(other.world, other.body).body;
                world
                    .transform_body(copy, relative)
                    .expect("a rigid motion has an image of every body, and the world holds the larger bound");
                copy
            }
        };
        let mut bodies = [on.body, moved];
        if self.base == 1 {
            bodies.swap(0, 1);
        }
        (world, bodies)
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

/// The pairs of items the broad phase leaves (steps 1 and 2 of the module), sorted, a before b.
///
/// # Cost
/// A box of the faces of each solid, O(n log n) for the tree of the n items and a query per item.
fn candidates(solids: &[InterferenceSolid<'_>], items: &[InterferenceItem]) -> Vec<(usize, usize)> {
    let own: Vec<OrientedBox> = solids
        .iter()
        .map(|solid| {
            let body = solid.world.body(solid.body);
            OrientedBox::from_box(&faces_space_box(body.faces()).expanded(body.largest_tolerance()))
        })
        .collect();
    let moved: Vec<OrientedBox> = items.iter().map(|item| own[item.solid].moved(&item.motion)).collect();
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

/// How the pair at `place` meets, in the frame of the world of the pair (steps 3 to 5 of the module).
fn meet(solids: &[InterferenceSolid<'_>], place: &PairPlace) -> Meeting {
    let (mut world, bodies) = place.world(solids);
    match classified(&mut world, bodies) {
        Ok(region) => measured(&world, &region, place.key.contacts)
            .unwrap_or_else(|error| Meeting::Undecided(Undecided::Measure(error))),
        Err(undecided) => Meeting::Undecided(undecided),
    }
}

/// The region the two `bodies` of the world of a pair share and where they touch (step 4 of the module).
///
/// # Errors
/// [`Undecided::Classification`] with the failure of the classification, its objects named in `world`, where the
/// pieces it names live.
fn classified(world: &mut World, bodies: [BodyId; 2]) -> Result<SharedRegion, Undecided> {
    world.shared_region(bodies[0], bodies[1]).map_err(|error| {
        let (objects, position) = error.objects(world);
        Undecided::Classification {
            error,
            objects,
            position,
        }
    })
}

/// The measures of `region` in `world` (step 5 of the module): the volume, the centroid and the box of the region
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
