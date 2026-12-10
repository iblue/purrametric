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
//! distance 0, so that no name depends on the thickness; a piece of a contour that lies on several entities moves to
//! a piece of each of their moved curves, named after each (one curve, `Front(E)` for every entity E). The cap at an
//! end of an open contour carries the name of the point of the sketch there.
//!
//! **Cost:** per piece and side an offset (closed forms for lines and arcs, a fit otherwise), per corner the crossings
//! of the moved neighbours; the arrangement of about twice as many curves as the contours have, per area a ray
//! against every loop; the joining as for regions.
//!
//! The same module holds the areas beside a contour in which a rib grows ([`SketchContour::beside`]), within a disc
//! that contains the contour and the bodies, the reach:
//!
//! 7. **Extension.** An open contour is continued straight at both ends, against its tangent at the start and along
//!    it at the end, each up to the circle of the reach, where a ray from inside crosses it once ([`Vec2::line_meets_circle`]).
//!    A closed contour is its own extension.
//! 8. **Arrangement.** The segments, the extensions and the circle are arranged as the entities are for the regions
//!    ([`Sketch::arranged`]), and the areas traced ([`areas`]), each with the curves on its boundary and the side it
//!    lies on.
//! 9. **Areas.** Every area that lies on the side asked for of a segment of the contour on its boundary, seen in the
//!    direction of travel, is one profile. Areas beside each other are not joined: the curve between them is the
//!    extended contour. An extended contour that does not meet itself divides the reach into two areas, one on each
//!    side; a hook whose extension runs through it, or an arc of more than half a turn whose extensions cross, into more.
//!
//! **Names.** A segment of the boundary of an area is named after the entity of the contour it lies on, the point at
//! the end of the extension it lies on, or `Boundary(sources)` created by the sketch on the circle.
//!
//! **Cost:** the arrangement of the segments, at most two extensions and the circle, and its areas.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{CONTAINMENT_PROBE_DEPTH, ChainOffsetError, Join, MovedFrom};
use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, CurveEval, Frame, Line, Plane};
use pm_naming::{Bound, Name, RegionSide, Token};
use pm_numerics::{Box3, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact};

use crate::contours::SketchContour;
use crate::curve::{EntityCurve, NamedCurve};
use crate::error::SketchError;
use crate::id::EntityId;
use crate::loops::{EntityPiece, SketchLoop, SketchSegment};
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
/// a closed curve; `from` has per segment one name per name of the segment ([`SketchSegment::entities`]), in their
/// order. The loop may cross itself, winding around a part of the wall twice. Established by
/// [`SketchContour::wall_loops`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct WallLoop {
    /// The segments, named `Front(E)`, `Back(E)` or after the point at a cap.
    pub(crate) lane: SketchLoop,
    /// Per segment and name of it the entity E of `Front(E)` or `Back(E)`, or the point of the cap it comes from.
    pub(crate) from: Vec<Vec<Name>>,
}

/// The foot of a point on a segment of a contour ([`SketchContour::normals_towards`]), in the coordinates of the
/// sketch.
///
/// Invariant: `foot` lies on the segment, `distance` = |point − `foot`| for the point it was found for, `normal` has
/// length 1. Established by [`SketchContour::normals_towards`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContourFoot {
    /// The distance of the point from the segment.
    pub distance: f64,
    /// The point of the segment nearest to the point.
    pub foot: Vec3,
    /// The unit normal towards the side asked for of the contour at the foot.
    pub normal: Vec3,
}

impl SketchContour {
    /// Per segment, in their order, the foot of `point` on it: the distance of `point` from the segment, the nearest
    /// point of the segment and the unit normal towards `side` of the contour there ([`ContourSide::normal`] of the
    /// direction of travel there), in the coordinates of the sketch. Whoever asks which side of a contour a point or a
    /// direction lies on picks the segment.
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
    /// let [foot] = contour.normals_towards(ContourSide::Front, Vec3::new(4.0, 3.0, 0.0))[..] else {
    ///     panic!("one segment");
    /// };
    /// assert!((foot.distance - 3.0).abs() < 1e-12);
    /// assert!(foot.foot.dist(Vec3::new(4.0, 0.0, 0.0)) < 1e-12);
    /// assert_eq!(foot.normal, Vec3::new(0.0, -1.0, 0.0));
    /// ```
    ///
    /// # Cost
    /// A projection onto every segment.
    pub fn normals_towards(&self, side: ContourSide, point: Vec3) -> Vec<ContourFoot> {
        self.segments
            .iter()
            .map(|s| {
                let (t, distance) = s.curve.project(point, s.t0, s.t1);
                ContourFoot {
                    distance,
                    foot: s.curve.eval(t),
                    normal: side.normal(s.travel_at(t)),
                }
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
            segments.into_iter().rev().map(SketchSegment::backwards).collect()
        };
        let entities: Vec<Vec<Name>> = self.segments.iter().map(|s| s.entities().cloned().collect()).collect();
        let reversed: Vec<Vec<Name>> = entities.iter().rev().cloned().collect();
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
        from.push(vec![last.clone()]);
        from.extend(reversed);
        from.push(vec![first.clone()]);
        Ok(vec![closed_loop(segments, from)])
    }

    /// The side `side` of the wall at the distance `distance`: the contour moved by it with mitres, or the contour
    /// itself at the distance 0, each piece named after its entity in the role of the side, created by `sketch`. A
    /// segment of the contour that lies on several entities is moved as a whole, so its moved curve is made of each of
    /// them and named after each: after its first entity, with a piece of every other over the same range of the same
    /// curve and in the same direction ([`SketchSegment::others`]), the moved curve being the curve of every name of
    /// it.
    ///
    /// # Errors
    /// As [`SketchContour::wall_loops`], for the offset.
    fn moved(&self, sketch: &Name, side: ContourSide, distance: f64) -> Result<Vec<SketchSegment>, SketchError> {
        let moved_name = |entity: &Name| Name::created(sketch.clone(), side.role(), vec![entity.clone()]);
        let name = |i: usize, curve: Curve, t0: f64, t1: f64, reversed: bool| {
            let of = &self.segments[i];
            let mut segment = SketchSegment::of(moved_name(&of.entity), curve, t0, t1, reversed);
            segment.others = of
                .others
                .iter()
                .map(|other| EntityPiece {
                    entity: moved_name(&other.entity),
                    t0,
                    t1,
                    reversed,
                })
                .collect();
            segment
        };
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
                    .map(|(i, s)| name(i, s.curve.clone(), s.t0, s.t1, s.reversed))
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
                name(i, m.piece.curve, m.piece.t0, m.piece.t1, m.piece.reversed)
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
    Ok(SketchSegment::of(
        point.clone(),
        Curve::Line(Line::new(from, direction)),
        0.0,
        length,
        false,
    ))
}

/// The wall loop of `segments`, joined end to end, which come per segment and name of it from the entities and points
/// `from`: the start of every segment as its corner, none for one segment on a closed curve.
fn closed_loop(segments: Vec<SketchSegment>, from: Vec<Vec<Name>>) -> WallLoop {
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

impl SketchContour {
    /// The areas of the disc `reach` on the side `side` of this contour, in which a rib grows from it (steps 7 to 9 of
    /// the module), each one profile.
    ///
    /// # Parameters
    /// - `sketch`: the planar sketch the contour lies in, whose arrangement divides the reach and which creates the name
    ///   of its boundary.
    /// - `side`: the side of the contour the areas lie on.
    /// - `reach`: the disc, as the circle that bounds it.
    ///
    /// # Returns
    /// The areas, in the order of the cycles of the arrangement: their loops, the outer one counterclockwise first, the
    /// segments named after the entities of the contour, after the end points of their extensions and
    /// `Boundary(sources)` created by the sketch on the circle; their sources those of the contour. One area for a
    /// contour whose extended chain does not meet itself: the part of the reach on `side` of it.
    ///
    /// # Preconditions
    /// The contour is one of `sketch` ([`Sketch::contours`]); `reach` lies in the plane z = 0 and contains the contour,
    /// apart from its boundary by more than the linear resolution (the caller grows it by a margin).
    ///
    /// # Errors
    /// [`SketchError::PlanarOnly`] with the name of the sketch where it is no planar sketch of its own (a 3D Sketch, a
    /// Surface Sketch); [`SketchError::Degenerate`] with the entity at an end of an open contour whose curve has no
    /// tangent there; those of the arrangement ([`Sketch::arrangement`]); [`SketchError::BelowMinimumSize`] with the
    /// entities and points of the pieces of the boundary of an area shorter than the minimum size, the sources of the
    /// contour for a piece of the circle (two extensions that end within the minimum size of each other on it).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Frame};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{ContourSide, EntityGeometry, LineEntity, Sketch, SketchEdit, SketchRef};
    /// # use pm_naming::{Name, Token};
    ///
    /// // A line from (−1, 0) to (1, 0) in a disc of radius 5 about the origin: its front is the half of the disc
    /// // below the line, extended to the circle, as one profile.
    /// # let name = Name::numbered(None, Token::Sketch, 1);
    /// let edits = [
    ///     SketchEdit::AddPoint { position: Vec3::new(-1.0, 0.0, 0.0) },
    ///     SketchEdit::AddPoint { position: Vec3::new(1.0, 0.0, 0.0) },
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
    /// let reach = Circle::new(Frame::WORLD, 5.0);
    /// let front = contour.beside(&sketch, ContourSide::Front, &reach).expect("divides the disc");
    /// assert_eq!(front.len(), 1);
    /// assert!(front[0].loops[0].corners.iter().all(|c| c.y < 1e-9));
    /// ```
    ///
    /// # Cost
    /// The arrangement of the segments, at most two extensions and the circle; its areas; a length per segment of the
    /// boundaries of the areas kept.
    pub fn beside(
        &self,
        sketch: &Sketch,
        side: ContourSide,
        reach: &Circle,
    ) -> Result<Vec<SketchProfile>, SketchError> {
        if sketch.space() == SketchSpace::Spatial || sketch.faces_laid_flat().is_some() {
            return Err(SketchError::PlanarOnly(Some(sketch.name().clone())));
        }
        let lone = self.corners.is_empty();
        let mut curves: Vec<NamedCurve> = self
            .segments
            .iter()
            .map(|s| NamedCurve {
                name: s.entity.clone(),
                curve: EntityCurve {
                    curve: s.curve.clone(),
                    t0: s.t0,
                    t1: s.t1,
                    closed: lone,
                    start: None,
                    end: None,
                },
            })
            .collect();
        if let Some([first, last]) = &self.ends {
            let (head, tail) = (&self.segments[0], &self.segments[self.segments.len() - 1]);
            let back = -head.travel_at(head.start_parameter());
            let on = tail.travel_at(tail.end_parameter());
            let corner = |i: usize| self.corners[i];
            curves.push(extension(first, corner(0), back, reach).ok_or_else(|| degenerate(head))?);
            curves.push(extension(last, corner(self.corners.len() - 1), on, reach).ok_or_else(|| degenerate(tail))?);
        }
        let boundary = self.reach_boundary(sketch);
        curves.push(NamedCurve {
            name: boundary.clone(),
            curve: EntityCurve {
                curve: Curve::Circle(*reach),
                t0: 0.0,
                t1: TAU,
                closed: true,
                start: None,
                end: None,
            },
        });
        let arrangement = sketch.arranged(curves)?.without_bridges();
        // The side of every entity of the contour, seen in the direction of its curve, on which `side` lies: the
        // front lies right of the direction of travel.
        let wanted: Vec<Bound> = self
            .segments
            .iter()
            .map(|s| Bound {
                entity: s.entity.clone(),
                side: match (side, s.reversed) {
                    (ContourSide::Front, false) | (ContourSide::Back, true) => RegionSide::Right,
                    (ContourSide::Front, true) | (ContourSide::Back, false) => RegionSide::Left,
                },
            })
            .collect();
        let mut profiles = Vec::new();
        for area in areas(&arrangement)? {
            if !area.bounds.iter().any(|bound| wanted.contains(bound)) {
                continue;
            }
            below_minimum_size(area.loops.iter().flat_map(|l| &l.segments)).map_err(|e| match e {
                SketchError::BelowMinimumSize(names) => {
                    let mut named: Vec<Name> = names
                        .into_iter()
                        .flat_map(|n| if n == boundary { self.sources.clone() } else { vec![n] })
                        .collect();
                    named.sort();
                    named.dedup();
                    SketchError::BelowMinimumSize(named)
                }
                other => other,
            })?;
            profiles.push(SketchProfile {
                loops: area.loops,
                sources: self.sources.clone(),
            });
        }
        Ok(profiles)
    }

    /// The name of the segments on the circle of the reach in the areas beside this contour
    /// ([`SketchContour::beside`]): `Boundary(sources)` created by the sketch `sketch`, whatever the reach.
    ///
    /// # Cost
    /// One name.
    pub fn reach_boundary(&self, sketch: &Sketch) -> Name {
        Name::created(sketch.name().clone(), Token::Boundary, self.sources.clone())
    }
}

/// The extension named `point` of an open contour from its end `from` along `direction` (the direction of travel at
/// the end, or against it at the start) to the boundary of `reach`: the line from `from` to where the ray crosses the
/// circle, in closed form ([`Vec2::line_meets_circle`]). Empty where `direction` has no length, at an end where the
/// curve has no tangent.
///
/// # Preconditions
/// `from` lies inside `reach`, which lies in the plane z = 0, as `direction` does.
fn extension(point: &Name, from: Vec3, direction: Vec3, reach: &Circle) -> Option<NamedCurve> {
    let along = direction.normalized()?;
    // The normal of the line, the direction turned by +90°: the first of the two crossings lies along the direction
    // from the foot of the centre, ahead of every point of the line inside the circle.
    let normal = along.xy().perpendicular();
    let [ahead, _] = Vec2::line_meets_circle(
        normal,
        normal.dot(from.xy()),
        reach.frame().origin().xy(),
        reach.radius(),
    )
    .expect("a ray from inside a circle meets it");
    let to = ahead.with_z(0.0);
    Some(NamedCurve {
        name: point.clone(),
        curve: EntityCurve {
            curve: Curve::Line(Line::new(from, along)),
            t0: 0.0,
            t1: from.dist(to),
            closed: false,
            start: None,
            end: None,
        },
    })
}

/// The error of a segment at an end of an open contour whose curve has no tangent there: the entity is degenerate.
fn degenerate(segment: &SketchSegment) -> SketchError {
    SketchError::Degenerate(segment.entity.clone())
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
                    origin.extend(
                        s.entities()
                            .zip(from)
                            .map(|(name, from)| (name.clone(), from.clone(), c)),
                    );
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
        // A moved piece of several entities is one curve under each of their moved names: the arrangement makes it one
        // edge that is a piece of each.
        let curves: Vec<NamedCurve> = loops
            .iter()
            .flat_map(|lane| {
                let closed = lane.corners.is_empty();
                lane.segments.iter().flat_map(move |s| {
                    s.entities().map(move |name| NamedCurve {
                        name: name.clone(),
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
