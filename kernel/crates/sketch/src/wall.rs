//! The walls of thin features: the contours of chosen regions and entities ([`Sketch::contours`]) thickened in the
//! plane of the sketch, as profiles of the same kind as those of regions ([`Sketch::profiles`]).
//!
//! 1. **Sides.** The front of a contour lies right of it seen from +z, its back left ([`ContourSide`]). A wall lies
//!    between the offset of the contour by f to its front and by b to its back, f ≥ 0, b ≥ 0, f + b > 0; a side with
//!    the distance exactly 0 is the contour itself.
//! 2. **Offsets.** Every contour is offset as a chain of curves with mitres at its corners
//!    ([`GeometricAlgorithmsChain::offset_in`] with [`Join::Mitre`]): every piece moved, every corner joined at the
//!    crossing of the moved neighbours nearest to it, the moved ends of an open contour on its normals there.
//! 3. **Loops** ([`SketchContour::wall_loops`]). An open contour gives one loop: along the front offset in the
//!    direction of the contour, along the cap at its end (the straight segment from the front offset to the back
//!    offset), back along the back offset and along the cap at its start. A closed contour gives two: the front
//!    offset in its direction and the back offset against it. Every loop runs with the wall on its left; it may cross
//!    itself where far parts of its contour come closer than the wall is thick.
//! 4. **Union.** The walls of all contours are one area: the points all loops together wind around at least once.
//!    The curves of all loops are arranged as the entities are for the regions ([`Sketch::arranged`]), their areas
//!    traced ([`areas`]), and every area whose interior point the loops wind around at least once is kept.
//! 5. **Profiles.** The kept areas joined where they share an edge ([`joined_areas`]), as neighbouring regions are.
//!    The sources of a profile are those of the contours whose curves bound its areas, sorted.
//! 6. **Minimum size.** A piece of the outline of a wall shorter than the minimum size fails as for a profile, named
//!    after its entity or point.
//!
//! **Names.** The moved piece of the entity E is `Front(E)` or `Back(E)`, created by the sketch, also on a side at the
//! distance 0, so that no name depends on the thickness; the cap at an end of an open contour carries the name of the
//! point of the sketch there.
//!
//! **Cost:** per piece and side an offset (closed forms for lines and arcs, a fit otherwise), per corner the crossings
//! of the moved neighbours; the arrangement of about twice as many curves as the contours have, per area a ray
//! against every loop; the joining as for regions.

use std::cmp::Ordering;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CONTAINMENT_PROBE_DEPTH, ChainOffsetError, Join, MovedFrom};
use pm_geometry::{ChainPiece, Curve, CurveChain, CurveEval, Frame, Line, Plane};
use pm_naming::{Name, Token};
use pm_numerics::{Box3, LINEAR_RESOLUTION, Vec3, compare_exact};

use crate::contours::SketchContour;
use crate::curve::{EntityCurve, NamedCurve};
use crate::error::SketchError;
use crate::id::EntityId;
use crate::loops::{SketchLoop, SketchSegment};
use crate::profiles::{JoinedAreas, SketchProfile, below_minimum_size, joined_areas};
use crate::regions::{areas, winding};
use crate::sketch::{Sketch, SketchSpace};

/// A side of a contour: the front lies right of it seen from +z, the back left, as the front of what a contour sweeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContourSide {
    /// Right of the contour seen from +z: outside the outline of a region.
    Front,
    /// Left of the contour seen from +z.
    Back,
}

impl ContourSide {
    /// The role of the names of the moved pieces on this side: `Front` or `Back`.
    ///
    /// # Cost
    /// O(1).
    pub fn role(self) -> Token {
        match self {
            ContourSide::Front => Token::Front,
            ContourSide::Back => Token::Back,
        }
    }

    /// The distance `distance` to this side as the signed distance of an offset, positive to the left of the
    /// direction of travel ([`GeometricAlgorithmsChain::offset_in`]): negated for the front.
    ///
    /// # Cost
    /// O(1).
    pub fn signed(self, distance: f64) -> f64 {
        match self {
            ContourSide::Front => -distance,
            ContourSide::Back => distance,
        }
    }

    /// The unit normal towards this side of a contour that runs along `travel` in the plane of the sketch: right of it
    /// seen from +z for the front, left for the back.
    ///
    /// # Preconditions
    /// `travel` lies in the plane z = 0 and is not of length 0.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::ContourSide;
    ///
    /// // Along +x the front lies at −y, the back at +y.
    /// assert_eq!(ContourSide::Front.normal(Vec3::new(2.0, 0.0, 0.0)), Vec3::new(0.0, -1.0, 0.0));
    /// assert_eq!(ContourSide::Back.normal(Vec3::new(2.0, 0.0, 0.0)), Vec3::new(0.0, 1.0, 0.0));
    /// ```
    ///
    /// # Cost
    /// O(1).
    pub fn normal(self, travel: Vec3) -> Vec3 {
        let right = travel
            .cross(Vec3::Z)
            .normalized()
            .expect("a direction of travel in the plane of the sketch is not of length 0");
        match self {
            ContourSide::Front => right,
            ContourSide::Back => -right,
        }
    }
}

/// A loop of the wall of a contour: its moved pieces on both sides and its caps, named.
///
/// Invariant: the segments join end to end within the linear resolution and the last returns to the first; the wall
/// lies on the left of every segment; `corners` holds the start of every segment, empty for a loop of one segment on
/// a closed curve; `from` has one name per segment. The loop may cross itself, winding around a part of the wall
/// twice. Established by [`SketchContour::wall_loops`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct WallLoop {
    /// The segments, named `Front(E)`, `Back(E)` or after the point at a cap.
    pub(crate) lane: SketchLoop,
    /// Per segment the entity E or the point of the cap it comes from.
    pub(crate) from: Vec<Name>,
}

impl SketchContour {
    /// Per segment, in their order, the foot of `point` on it: the distance of `point` from the segment and the unit
    /// normal towards `side` of the contour at the foot ([`ContourSide::normal`] of the direction of travel there), in
    /// the coordinates of the sketch. Whoever asks which side of a contour a point or a direction lies on picks the
    /// segment.
    ///
    /// # Preconditions
    /// `point` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{ContourSide, EntityGeometry, LineEntity, Sketch, SketchEdit, SketchRef};
    /// # use pm_naming::{Name, Token};
    /// # use pm_geometry::Frame;
    ///
    /// // A line from (0, 0) to (10, 0): the point (4, 3) lies 3 away, the front of the line at −y.
    /// # let name = Name::numbered(None, Token::Sketch, 1);
    /// let edits = [
    ///     SketchEdit::AddPoint { position: Vec3::ZERO },
    ///     SketchEdit::AddPoint { position: Vec3::new(10.0, 0.0, 0.0) },
    ///     SketchEdit::AddEntity {
    ///         geometry: EntityGeometry::Line(LineEntity {
    ///             start: SketchRef::Created { edit: 0, index: 0 },
    ///             end: SketchRef::Created { edit: 1, index: 0 },
    ///         }),
    ///         construction: false,
    ///     },
    /// ];
    /// # let (sketch, _) = Sketch::new(name, Frame::WORLD).edit(&edits).expect("solves");
    /// let (line, _) = sketch.entities().next().expect("the line");
    /// let contour = &sketch.contours(&[], &[line]).expect("a chain")[0];
    /// let [(distance, front)] = contour.normals_towards(ContourSide::Front, Vec3::new(4.0, 3.0, 0.0))[..] else {
    ///     panic!("one segment");
    /// };
    /// assert!((distance - 3.0).abs() < 1e-12);
    /// assert_eq!(front, Vec3::new(0.0, -1.0, 0.0));
    /// ```
    ///
    /// # Cost
    /// A projection onto every segment.
    pub fn normals_towards(&self, side: ContourSide, point: Vec3) -> Vec<(f64, Vec3)> {
        self.segments
            .iter()
            .map(|s| {
                let (t, distance) = s.curve.project(point, s.t0, s.t1);
                let along = s.curve.derivative(t);
                let travel = if s.reversed { -along } else { along };
                (distance, side.normal(travel))
            })
            .collect()
    }

    /// The loops of the wall of this contour (steps 2 and 3 of the module): offset by `front` to its front and by
    /// `back` to its back with mitres, the moved pieces of the entity E named `Front(E)` and `Back(E)` as created by
    /// the sketch named `sketch`, the caps of an open contour after its end points.
    ///
    /// # Returns
    /// One loop for an open contour, two for a closed one (the front offset first).
    ///
    /// # Preconditions
    /// `front` and `back` are finite and not negative, not both 0; the contour lies in the plane z = 0.
    ///
    /// # Errors
    /// [`SketchError::WallTooThick`] with the entity of a moved piece that is not regular or vanishes between its
    /// joints; [`SketchError::WallCornerOpen`] with the two entities of a corner whose moved neighbours do not cross;
    /// [`SketchError::WallReverses`] with the two entities of a corner where the contour runs back;
    /// [`SketchError::BelowMinimumSize`] with the point of a cap no longer than the linear resolution.
    ///
    /// # Cost
    /// Per side with a distance one offset of the contour ([`GeometricAlgorithmsChain::offset_in`]); O(segments).
    pub(crate) fn wall_loops(&self, sketch: &Name, front: f64, back: f64) -> Result<Vec<WallLoop>, SketchError> {
        let distances_valid = [front, back].iter().all(|&d| {
            d.is_finite()
                && compare_exact(d, 0.0, "a distance as given, checked against its precondition") != Ordering::Less
        });
        assert!(
            distances_valid
                && compare_exact(
                    front + back,
                    0.0,
                    "the thickness as given, checked against its precondition"
                ) == Ordering::Greater,
            "a wall has distances not negative and not both 0, got {front} and {back}"
        );
        let front_side = self.moved(sketch, ContourSide::Front, front)?;
        let back_side = self.moved(sketch, ContourSide::Back, back)?;
        let backwards = |segments: Vec<SketchSegment>| -> Vec<SketchSegment> {
            segments
                .into_iter()
                .rev()
                .map(|s| SketchSegment {
                    reversed: !s.reversed,
                    ..s
                })
                .collect()
        };
        let entities: Vec<Name> = self.segments.iter().map(|s| s.entity.clone()).collect();
        let reversed: Vec<Name> = entities.iter().rev().cloned().collect();
        let Some([first, last]) = &self.ends else {
            return Ok(vec![
                closed_loop(front_side, entities),
                closed_loop(backwards(back_side), reversed),
            ]);
        };
        let start = |s: &[SketchSegment]| at(&s[0], true);
        let end = |s: &[SketchSegment]| at(&s[s.len() - 1], false);
        let cap_end = cap(last, end(&front_side), end(&back_side))?;
        let cap_start = cap(first, start(&back_side), start(&front_side))?;
        let mut segments = front_side;
        segments.push(cap_end);
        segments.extend(backwards(back_side));
        segments.push(cap_start);
        let mut from = entities;
        from.push(last.clone());
        from.extend(reversed);
        from.push(first.clone());
        Ok(vec![closed_loop(segments, from)])
    }

    /// The side `side` of the wall at the distance `distance`: the contour moved by it with mitres, or the contour
    /// itself at the distance 0, each piece named after its entity in the role of the side, created by `sketch`.
    ///
    /// # Errors
    /// As [`SketchContour::wall_loops`], for the offset.
    fn moved(&self, sketch: &Name, side: ContourSide, distance: f64) -> Result<Vec<SketchSegment>, SketchError> {
        let name = |i: usize| Name::created(sketch.clone(), side.role(), vec![self.segments[i].entity.clone()]);
        match compare_exact(
            distance,
            0.0,
            "a distance of a wall as its feature gives it: exactly 0 on a side without thickness",
        ) {
            Ordering::Equal => {
                return Ok(self
                    .segments
                    .iter()
                    .enumerate()
                    .map(|(i, s)| SketchSegment {
                        entity: name(i),
                        ..s.clone()
                    })
                    .collect());
            }
            Ordering::Greater => {}
            Ordering::Less => panic!("a distance of a wall is not negative, got {distance}"),
        }
        let pieces = self
            .segments
            .iter()
            .map(|s| ChainPiece::new(s.curve.clone(), s.t0, s.t1, s.reversed))
            .collect();
        // The plane of the sketch, in whose coordinates the contour lies.
        let plane = Plane::new(Frame::WORLD);
        let moved = CurveChain::new(pieces, self.ends.is_none())
            .offset_in(&plane, side.signed(distance), Join::Mitre)
            .map_err(|e| self.wall_error(e))?;
        Ok(moved
            .into_iter()
            .map(|m| {
                let MovedFrom::Piece(i) = m.from else {
                    panic!("an offset with mitres has no arcs at its corners")
                };
                SketchSegment {
                    curve: m.piece.curve,
                    t0: m.piece.t0,
                    t1: m.piece.t1,
                    reversed: m.piece.reversed,
                    entity: name(i),
                }
            })
            .collect())
    }

    /// The error of the sketch for the failure `error` of the offset of this contour, with the entities of its pieces.
    fn wall_error(&self, error: ChainOffsetError) -> SketchError {
        let entity = |i: usize| self.segments[i].entity.clone();
        let corner = |k: usize| {
            let mut pair = vec![entity(k), entity((k + 1) % self.segments.len())];
            pair.sort();
            pair.dedup();
            pair
        };
        match error {
            ChainOffsetError::NotRegular { piece } | ChainOffsetError::Vanishes { piece } => {
                SketchError::WallTooThick(entity(piece))
            }
            ChainOffsetError::NoCrossing { corner: k } => SketchError::WallCornerOpen(corner(k)),
            ChainOffsetError::Reverses { corner: k } => SketchError::WallReverses(corner(k)),
        }
    }
}

/// The point of `segment` at its start in the direction of travel, or at its end.
fn at(segment: &SketchSegment, start: bool) -> Vec3 {
    let t = if start {
        segment.start_parameter()
    } else {
        segment.end_parameter()
    };
    segment.curve.eval(t)
}

/// The cap named `point` from `from` to `to`: the straight segment between the two offsets at an end of an open
/// contour.
///
/// # Errors
/// [`SketchError::BelowMinimumSize`] with `point` where the cap is no longer than the linear resolution.
fn cap(point: &Name, from: Vec3, to: Vec3) -> Result<SketchSegment, SketchError> {
    let length = from.dist(to);
    let direction = (to - from)
        .normalized()
        .filter(|_| !from.coincides(to, LINEAR_RESOLUTION))
        .ok_or_else(|| SketchError::BelowMinimumSize(vec![point.clone()]))?;
    Ok(SketchSegment {
        curve: Curve::Line(Line::new(from, direction)),
        t0: 0.0,
        t1: length,
        reversed: false,
        entity: point.clone(),
    })
}

/// The wall loop of `segments`, joined end to end, which come from the entities and points `from`: the start of every
/// segment as its corner, none for one segment on a closed curve.
fn closed_loop(segments: Vec<SketchSegment>, from: Vec<Name>) -> WallLoop {
    let lone = segments.len() == 1 && segments[0].curve.period().is_some();
    let corners = if lone {
        Vec::new()
    } else {
        segments.iter().map(|s| at(s, true)).collect()
    };
    WallLoop {
        lane: SketchLoop { segments, corners },
        from,
    }
}

impl Sketch {
    /// The walls of the contours of the chosen regions and entities (see the module): profiles of the area between the
    /// offset of every contour by `front` to its front and by `back` to its back, united, the outer contour of each
    /// counterclockwise first and its holes after it.
    ///
    /// # Parameters
    /// - `regions`: the regions whose outlines are contours ([`Sketch::contours`]); may be empty.
    /// - `entities`: the entities whose chains are contours; may be empty.
    /// - `front`, `back`: the distances of the wall to the front and to the back of its contours, in mm.
    ///
    /// # Returns
    /// The profiles, their segments named `Front(E)`, `Back(E)` or after the point at a cap, their sources the chosen
    /// regions and entities whose contours they thicken; sorted by their smallest source.
    ///
    /// # Preconditions
    /// At least one region or entity; every entity exists in this sketch; `front` and `back` are finite and not
    /// negative, not both 0.
    ///
    /// # Errors
    /// [`SketchError::PlanarOnly`] with the name of the sketch where it is no planar sketch of its own (a 3D Sketch, a
    /// Surface Sketch); those of [`Sketch::contours`]; those of [`SketchContour::wall_loops`]; those of the arrangement
    /// ([`Sketch::arrangement`]); [`SketchError::BelowMinimumSize`] with the entities and points of the pieces of the
    /// outline of a wall shorter than the minimum size.
    ///
    /// # Cost
    /// See the module.
    pub fn walls(
        &self,
        regions: &[Name],
        entities: &[EntityId],
        front: f64,
        back: f64,
    ) -> Result<Vec<SketchProfile>, SketchError> {
        if self.space() == SketchSpace::Spatial || self.faces_laid_flat().is_some() {
            return Err(SketchError::PlanarOnly(Some(self.name().clone())));
        }
        let contours = self.contours(regions, entities)?;
        let mut loops: Vec<SketchLoop> = Vec::new();
        // Per curve of the loops and contour that has it: the name of the curve, the entity or point it comes from,
        // the contour. Sorted by the name, then the contour, each pair once.
        let mut origin: Vec<(Name, Name, usize)> = Vec::new();
        for (c, contour) in contours.iter().enumerate() {
            for wall in contour.wall_loops(self.name(), front, back)? {
                for (s, from) in wall.lane.segments.iter().zip(&wall.from) {
                    origin.push((s.entity.clone(), from.clone(), c));
                }
                loops.push(wall.lane);
            }
        }
        origin.sort_by(|a, b| a.0.cmp(&b.0).then(a.2.cmp(&b.2)));
        origin.dedup_by(|a, b| a.0 == b.0 && a.2 == b.2);
        let origin_of = |name: &Name| -> &[(Name, Name, usize)] {
            let start = origin.partition_point(|entry| entry.0 < *name);
            let end = origin.partition_point(|entry| entry.0 <= *name);
            assert!(
                start < end,
                "every curve of the arrangement of walls is a curve of their loops"
            );
            &origin[start..end]
        };
        let curves: Vec<NamedCurve> = loops
            .iter()
            .flat_map(|lane| {
                let closed = lane.corners.is_empty();
                lane.segments.iter().map(move |s| NamedCurve {
                    name: s.entity.clone(),
                    curve: EntityCurve {
                        curve: s.curve.clone(),
                        t0: s.t0,
                        t1: s.t1,
                        closed,
                        start: None,
                        end: None,
                    },
                })
            })
            .collect();
        let arrangement = self.arranged(curves)?.without_bridges();
        let boxes: Vec<Box3> = loops
            .iter()
            .map(|lane| {
                lane.segments
                    .iter()
                    .fold(Box3::empty(), |b, s| b.union(&s.bounding_box()))
            })
            .collect();
        let kept: Vec<_> = areas(&arrangement)?
            .into_iter()
            .filter(|area| {
                let around = area
                    .interior_points()
                    .find_map(|p| {
                        loops
                            .iter()
                            .zip(&boxes)
                            .map(|(lane, b)| winding(p, lane, b))
                            .sum::<Option<i32>>()
                    })
                    .unwrap_or_else(|| {
                        panic!(
                            "every interior point of an area of walls up to depth {CONTAINMENT_PROBE_DEPTH} gives a \
                             degenerate ray towards a loop"
                        )
                    });
                around >= 1
            })
            .collect();
        let loops_of: Vec<&[SketchLoop]> = kept.iter().map(|a| a.loops.as_slice()).collect();
        let mut profiles = Vec::new();
        for JoinedAreas { loops, members } in joined_areas(&loops_of)? {
            below_minimum_size(loops.iter().flat_map(|l| &l.segments)).map_err(|e| match e {
                SketchError::BelowMinimumSize(names) => {
                    let mut sources: Vec<Name> =
                        names.iter().flat_map(origin_of).map(|entry| entry.1.clone()).collect();
                    sources.sort();
                    sources.dedup();
                    SketchError::BelowMinimumSize(sources)
                }
                other => other,
            })?;
            let mut sources: Vec<Name> = members
                .iter()
                .flat_map(|&m| &kept[m].bounds)
                .flat_map(|bound| origin_of(&bound.entity))
                .flat_map(|entry| contours[entry.2].sources.iter().cloned())
                .collect();
            sources.sort();
            sources.dedup();
            profiles.push(SketchProfile { loops, sources });
        }
        profiles.sort_by(|a, b| a.sources[0].cmp(&b.sources[0]));
        Ok(profiles)
    }
}
