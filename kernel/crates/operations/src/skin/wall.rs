//! The wall between the faces of a solid and their images as a set of points ([`Wall`]): what tells whether a piece of
//! the raw offset bounds the result, however the piece was cut out.
//!
//! All images start on their faces at once and arrive at once, each at its own thickness: at the share s of its way the
//! image of a face of thickness t lies at the height s · t over the face. The wall is what they sweep. Over its face an
//! image passes over every point no higher than its thickness; beyond an edge of the face it goes on as far as the
//! image of the face across lets it:
//!
//! | The edge, seen from the side of the wall | Where the image goes on beyond it |
//! |---|---|
//! | smooth or closing, the image of the face across is turned inside out beside it or has shrunk to a line there (a round of a radius no larger than its thickness) | as far as the image of the face behind that one lets it, as if the two met in a closing edge; nowhere where the image is turned inside out itself |
//! | smooth, both faces of one thickness | nowhere: there the image of the other face goes on |
//! | smooth, of two thicknesses | nowhere: a side stands over the edge |
//! | closing (concave), the face across moves | up to the image of that face where that has stayed behind so far that the two meet beyond the edge; else nowhere: there the image of the other face passes as well |
//! | closing, the face across rests | up to the surface of that face |
//! | opening (convex), the face across rests | up to the surface of that face, run on beyond the edge |
//! | opening, the face across moves | up to where both images pass at the same share of their ways; not told from the share on at which the two meet beside the edge no more |
//!
//! At a vertex the edges of the corner of the face decide together: at a corner that looks outwards the image ends
//! where either edge ends it, at one that looks into the face where both do. Two edges that run on along each other
//! from their vertex meet about a cusp of the face, which looks outwards, or about a slit, which looks into it
//! ([`Turn`]); past the tip of a cusp a point lies beyond both. Past an end of an opening edge the face counts onto
//! which the one across goes on there over a smooth edge. Where several edges in a row lie near, the image covers what
//! they bound once each has gone as far out as the image goes on beyond it ([`Sides`]); a loop all of whose edges do is
//! opened at its corner farthest from the place of the face nearest to the point, so that nothing is left of a hole
//! past which the images across all its edges have come. Past the end of the side over a smooth edge, beside an edge at
//! which the images part, the plane of the normals there, across that edge, ends the image. Where an edge bends around
//! so far that the image goes on into the gap between its two ends from both of them, as beyond a cylinder cut open
//! along two lines, the image ends there where both the edges at these ends end it.
//!
//! Beyond an opening edge an image ends besides at that of a face across a closing one at the end of that edge: there
//! the edge ends in which the two images beyond the opening edge meet, and below that image the wall reaches only as
//! far as that image passes over by itself, whatever its own edges to the two faces tell. An image that leans over the
//! face from an opening edge ends there the image of a faster face, too, as far along the edge as it goes: up to the
//! side that stands over a smooth edge at the end of the opening one, and past a corner that looks into the face only
//! where the image across the edge beside it ends that of the face as well.

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment3, FaceIndex, FacePlace, NearestFaces, NearestPlace};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, MeetingPoint};
use pm_geometry::{Curve, CurveEval, Line, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Box3, Comparison, Range, Vec2, Vec3, compare_exact, compare_with_tolerance, larger_exact, part_bounds,
    part_middles, sin, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, FaceId, FaceRef, LaneId, LaneRef, VertexId, VertexRef, World};
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use super::moved::Moved;
use super::moving::largest_distance;
use super::outline::{Joint, Sides};
use super::rim::{NEAR, Rim, Turn, is_less};

/// How far before and behind a face that may bound the result it is asked what the result holds, in mm: five times as
/// far as a bound of the wall has to lie for a point to be told ([`NEAR`]), so that the face itself leaves both told.
pub(super) const CLEAR: f64 = 5.0 * NEAR;

/// Within how many thicknesses of a place of a face an edge or a vertex of the face has a say over what its image
/// passes over there: an image that opens at a right angle reaches 1.42 thicknesses beyond an edge and 1.74 beyond a
/// corner, and a neighbour that ends it over the face leans over no wider a strip than the same.
const BESIDE: f64 = 3.0;

/// From how many thicknesses beyond an edge on the image of a face is followed on its way there: over one and a half,
/// more than the diagonal of the thickness, the image of a bent face can have left that of the face across again.
const FOLLOWED_FROM: f64 = 1.5;

/// Number of parts of the way from an edge to a point far beyond it at whose bounds it is asked whether the image of
/// the face across has ended the one that goes on.
const WAY_PARTS: usize = 16;

/// By how much farther a face is asked than the points lie in which its image meets others over the places of its edges
/// and vertices: the images of bent faces go on beyond these.
const REACH_MARGIN: f64 = 1.5;

/// The number of sharp edges at a vertex up to which every two faces there lie side by side, so that the edges of a
/// face tell all that ends its image.
const SIDE_BY_SIDE: usize = 3;

/// Whether two statements hold together; none where that is not told.
fn both(a: Option<bool>, b: Option<bool>) -> Option<bool> {
    match (a, b) {
        (Some(false), _) | (_, Some(false)) => Some(false),
        (Some(true), Some(true)) => Some(true),
        (None, _) | (_, None) => None,
    }
}

/// Whether one of two statements holds; none where that is not told.
fn either(a: Option<bool>, b: Option<bool>) -> Option<bool> {
    both(a.map(|a| !a), b.map(|b| !b)).map(|neither| !neither)
}

/// A face of the solid with its image.
struct Source {
    face: FaceId,
    /// The base surface of the image, the surface of the face run on beyond it.
    surface: Surface,
    /// 1 where the normal of the surface points to the side of the wall, −1 where away from it.
    sign: f64,
    /// How far its image lies from it, not negative: 0 for a face at rest.
    thickness: f64,
    /// The box of the face.
    space_box: Box3,
    /// How far from the face its image passes over points at most; infinite where it goes on with no end near.
    reach: f64,
}

impl Source {
    /// Whether the face stays where it is.
    fn rests(&self) -> bool {
        compare_exact(self.thickness, 0.0, "a thickness as given: exactly 0 moves nothing") == Ordering::Equal
    }

    /// The height of `p` over the surface, positive on the side of the wall, by its foot beside the place `near`; none
    /// where it has no foot there. Of a cone as by [`Source::height_from`].
    ///
    /// # Cost
    /// A projection onto the part of the surface that holds the foot.
    fn height(&self, near: Vec2, p: Vec3) -> Option<f64> {
        if matches!(self.surface, Surface::Cone(_)) {
            return self.height_from(near, p);
        }
        self.height_from(self.foot(near, p), p)
    }

    /// The foot of `p` on the surface beside the place `near`, in the copy of the parameter plane nearest to that.
    ///
    /// # Cost
    /// A projection onto the part of the surface that holds the foot.
    fn foot(&self, near: Vec2, p: Vec3) -> Vec2 {
        // The foot lies no farther from `p` than the place, so no farther from the place than twice that.
        let margin = self
            .surface
            .parameter_reach([near], 2.0 * p.dist(self.surface.eval(near.x, near.y)));
        let region = self.surface.domain(Box2::new(near - margin, near + margin)).range;
        self.surface.unrolled(self.surface.project(p, region).0, near)
    }

    /// The height of `p` over the surface, positive on the side of the wall, whose place nearest to it is `foot`; none
    /// where `p` does not lie on the normal there. Beyond the apex of a cone the height over its generator, run on:
    /// what the image of the cone goes by up to its own apex.
    fn height_from(&self, foot: Vec2, p: Vec3) -> Option<f64> {
        if let Surface::Cone(cone) = &self.surface {
            return Some(cone.height_over_generator(p) * self.sign);
        }
        let off = p - self.surface.eval(foot.x, foot.y);
        let height = off.dot(self.surface.normal(foot.x, foot.y)) * self.sign;
        (compare_with_tolerance(height.abs(), off.length(), NEAR) == Comparison::Within).then_some(height)
    }
}

/// An image that passes over a point, as the edges of its face are asked how far it goes on.
#[derive(Clone, Copy)]
struct Passing<'a> {
    source: &'a Source,
    p: Vec3,
    /// How high the point lies over the face.
    height: f64,
    apart: Apart,
}

impl Passing<'_> {
    /// Within how far of a place of the face an edge or a vertex of it has a say over what the image passes over there.
    fn beside(&self) -> f64 {
        BESIDE * self.source.thickness
    }

    /// Whether the image comes as high as the point, which lies over the face and not below.
    fn is_over(&self) -> Option<bool> {
        both(is_less(0.0, self.height), is_less(self.height, self.source.thickness))
    }
}

/// The lanes of a face that are not asked where it has to be told what its image passes over by itself: none, or those
/// to the face across an edge, or to the two faces of an edge that ends at the face.
#[derive(Clone, Copy, Default)]
struct Apart([Option<LaneId>; 2]);

impl Apart {
    /// Whether `lane` is one of them.
    fn holds(&self, lane: LaneRef<'_>) -> bool {
        self.0.contains(&Some(lane.id()))
    }

    /// Whether there is none.
    fn is_empty(&self) -> bool {
        self.0 == [None; 2]
    }
}

/// A normal over an edge of a face on which what the image of the face sweeps ends, since it goes on nowhere beyond the
/// edge ([`Wall::ends`]).
pub(super) struct End {
    pub(super) edge: EdgeId,
    /// The place on the edge.
    pub(super) foot: Vec3,
    /// The way of the image from there, along the normal and as long as the thickness.
    pub(super) way: Vec3,
    /// The share of that way from which on it ends there: below, that of the face across goes on.
    pub(super) from: f64,
    /// The unit direction out of the face, across the edge.
    pub(super) out: Vec3,
}

/// A place of the image of a face, moved or at rest ([`Wall::images`]).
pub(super) struct ImagePlace {
    pub(super) face: FaceId,
    pub(super) at: Vec3,
    /// The unit direction the image goes to there, away from the face; of a face at rest to the side of the wall.
    pub(super) forth: Vec3,
}

/// The wall between the faces of a solid and their images, on one side of them.
///
/// Invariant: `sources` holds every face of the solid. Established by [`Wall::of`].
pub(super) struct Wall<'w> {
    world: &'w World,
    body: BodyId,
    faces: NearestFaces<'w>,
    /// Whether the wall lies outside the solid, and is added to it; else inside, and is taken away.
    outward: bool,
    sources: BTreeMap<FaceId, Source>,
    /// The largest of the thicknesses: over it the edges of the solid have a side or none ([`Rim`]).
    size: f64,
}

impl<'w> Wall<'w> {
    /// The wall between the faces `moved` of the solid `body` and their images.
    ///
    /// # Cost
    /// The tree over the faces.
    pub(super) fn of(world: &'w World, body: BodyId, moved: &Moved) -> Wall<'w> {
        let side = if moved.outward { 1.0 } else { -1.0 };
        let sources = moved
            .faces
            .iter()
            .zip(moved.moving.iter().zip(&moved.reaches))
            .map(|(&face, (moving, reach))| {
                let thickness = moving.distance.abs();
                // The image of a cone goes on beyond its apex up to its own.
                let tip = match &moving.surface {
                    Surface::Cone(cone) => thickness / sin(cone.half_angle()),
                    _ => thickness,
                };
                let source = Source {
                    face,
                    surface: moving.surface.clone(),
                    sign: moving.facing.normal_sign() * side,
                    thickness,
                    space_box: world.face(face).space_box(),
                    // Clear of what is told on neither side of the image.
                    reach: larger_exact(
                        tip + 2.0 * NEAR,
                        REACH_MARGIN * reach.far,
                        "lengths of which the larger bounds the reach; a tie changes nothing",
                    ),
                };
                (face, source)
            })
            .collect();
        Wall {
            world,
            body,
            faces: NearestFaces::new(world, FaceIndex::new(world.body(body))),
            outward: moved.outward,
            sources,
            size: largest_distance(&moved.moving),
        }
    }

    /// Whether the result holds `p`: the solid without the wall inside it, or with the wall beside it. None where that
    /// is not told.
    ///
    /// # Cost
    /// The nearest place of the solid ([`NearestFaces::nearest`]), and where that is a vertex the classification of `p`
    /// ([`FaceAlgorithmsBodyRef::classify`]). A few heights over the surfaces of the neighbours of the nearest face,
    /// and where the image of that does not pass over `p` as much for every face whose box lies within its reach of
    /// `p`, with the nearest place of it, and once more for each across an opening edge beyond which `p` lies; for one
    /// of these whose image passes over `p` the crossings of a line with the solid.
    pub(super) fn holds(&self, p: Vec3) -> Option<bool> {
        let (nearest, of) = self.faces.nearest(p, 0.0);
        let is_in_solid = self.is_in_solid(p, &nearest, of)?;
        if is_in_solid == self.outward {
            // Beside the side of the solid on which the wall lies the solid stays as it is.
            return Some(is_in_solid);
        }
        self.is_swept(p, &nearest, of).map(|swept| swept == self.outward)
    }

    /// Whether `p` lies in the solid, whose place nearest to it is `nearest`, on the face `of`; none at its boundary.
    /// Nothing of the boundary lies between the two, so that a normal tells it along which `p` lies over that place,
    /// and beside the normals of both faces of an edge how the solid goes around it ([`Rim::holds_beside`]).
    fn is_in_solid(&self, p: Vec3, nearest: &NearestPlace, of: FaceId) -> Option<bool> {
        if is_less(0.0, nearest.distance) != Some(true) {
            return None;
        }
        let along_normal = |face: FaceRef<'_>, uv: Vec2| {
            let height = (p - face.point(uv)).dot(face.normal(uv));
            match compare_with_tolerance(height.abs(), nearest.distance, NEAR) {
                Comparison::Within => is_less(height, 0.0),
                Comparison::Less | Comparison::Greater => None,
            }
        };
        let face = self.world.face(of);
        let by_place = match nearest.at {
            FacePlace::Inside(uv) => along_normal(face, uv),
            FacePlace::Boundary(lane, t) => {
                let lane = face.lane_at(lane);
                [Some(lane), lane.partner()]
                    .into_iter()
                    .flatten()
                    .find_map(|lane| along_normal(lane.face(), lane.pcurve().eval(t)))
                    .or_else(|| Rim::at(lane, t, self.size)?.holds_beside())
            }
        };
        by_place.or_else(|| {
            let body = self.world.body(self.body);
            match body.classify(p, Some(self.faces.index())) {
                Containment3::OnFace(..) => None,
                Containment3::Inside => Some(true),
                Containment3::Outside => Some(false),
            }
        })
    }

    /// The normals over the edges on which what the image of a face sweeps ends: over every smooth and every closing
    /// edge of a face that moves, at the middles of `along` equal parts of it, but for those on which that of the face
    /// across goes on as far ([`Wall::goes_on_up_to`]). The wall itself ends there only where no other image sweeps
    /// what lies beyond ([`Wall::ends_at`]).
    ///
    /// # Cost
    /// Per normal the convexity of the edge, over a smooth one the curvature of the face across.
    pub(super) fn ends(&self, along: usize) -> impl Iterator<Item = End> {
        self.sources
            .values()
            .filter(|source| !source.rests())
            .flat_map(|source| self.world.face(source.face).lanes().map(move |lane| (source, lane)))
            .flat_map(move |(source, lane)| {
                let (start, end) = lane.range();
                part_middles(start, end, along).filter_map(move |t| {
                    let rim = Rim::at(lane, t, self.size).filter(|rim| !rim.opens(self.outward))?;
                    let from = self.goes_on_up_to(&rim);
                    if is_less(from, source.thickness) != Some(true) {
                        return None;
                    }
                    let uv = rim.uv();
                    Some(End {
                        edge: lane.edge().id(),
                        foot: rim.at,
                        way: source.surface.normal(uv.x, uv.y) * (source.sign * source.thickness),
                        from: from / source.thickness,
                        out: rim.out,
                    })
                })
            })
    }

    /// Up to which height over the edge at `rim` the image of the face across it goes on where what that of its own
    /// face sweeps ends. At a smooth edge that is as far as it goes, but no farther than the centre of curvature of
    /// that face across the edge, past which its image is turned over; nowhere at a sharp edge, where the images leave
    /// each other, and beside a face that goes less far, which may have ended the one and not the other.
    fn goes_on_up_to(&self, rim: &Rim<'_>) -> f64 {
        let other = self.across(rim.lane);
        if !rim.is_smooth() || self.is_beside_slower(other, rim.at) {
            return 0.0;
        }
        rim.centre_across(self.outward).map_or(0.0, |centre| {
            smaller_exact(
                other.thickness,
                centre,
                "two heights of which the lower ends the image; a tie changes nothing",
            )
        })
    }

    /// Whether a face that goes less far than `source` lies across an edge near the place `at` of its face at which the
    /// images part: its image may lean over that face and end the image of it.
    fn is_beside_slower(&self, source: &Source, at: Vec3) -> bool {
        self.world.face(source.face).lanes().any(|lane| {
            is_less(self.across(lane).thickness, source.thickness) == Some(true)
                && Rim::nearest(lane, at, self.size)
                    .is_none_or(|rim| rim.at.coincides(at, BESIDE * source.thickness) && rim.opens(self.outward))
        })
    }

    /// The images of places all over every face ([`FaceAlgorithmsFaceRef::spread_points`] on `lines` lines), also of
    /// those at rest, which are their own images. The wall itself ends there only where no other image sweeps what lies
    /// beyond ([`Wall::ends_at`]).
    ///
    /// # Cost
    /// That of the points of each face.
    pub(super) fn images(&self, lines: usize) -> impl Iterator<Item = ImagePlace> {
        self.sources.values().flat_map(move |source| {
            let face = self.world.face(source.face);
            face.spread_points(lines).map(move |uv| {
                let forth = source.surface.normal(uv.x, uv.y) * source.sign;
                ImagePlace {
                    face: source.face,
                    at: face.point(uv) + forth * source.thickness,
                    forth,
                }
            })
        })
    }

    /// The face of the solid nearest to `p`.
    ///
    /// # Cost
    /// That of [`NearestFaces::nearest`].
    pub(super) fn nearest_face(&self, p: Vec3) -> FaceId {
        self.faces.nearest(p, 0.0).1
    }

    /// Whether the wall ends between `p - off` and `p + off` as it does at an image that has come along `off` as far as
    /// `p`: beside the solid the result holds the first of them and not the second, inside it the second and not the
    /// first. None where that is not told.
    ///
    /// # Cost
    /// That of [`Wall::holds`], twice where `p + off` lies in no wall.
    pub(super) fn ends_at(&self, p: Vec3, off: Vec3) -> Option<bool> {
        // In a wall beside the solid the result holds a point as it does in the solid, in one inside as it does out of
        // it.
        if self.holds(p + off)? == self.outward {
            return Some(false);
        }
        self.holds(p - off).map(|holds| holds == self.outward)
    }

    /// Whether `face`, a face of any body, bounds the result at its place `uv`: the result lies behind it and nothing
    /// of it before, each asked [`CLEAR`] off the face. None where that is not told.
    ///
    /// # Cost
    /// That of [`Wall::holds`], twice where the result lies behind the face.
    pub(super) fn bounds_at(&self, face: FaceRef<'_>, uv: Vec2) -> Option<bool> {
        let (at, out) = (face.point(uv), face.normal(uv) * CLEAR);
        let behind = self.holds(at - out);
        if behind == Some(false) {
            return behind;
        }
        both(behind, self.holds(at + out).map(|holds| !holds))
    }

    /// Whether the image of a face passes over `p`, a point of the side the images go to whose nearest place of the
    /// solid is `nearest`, on the face `of`; none where that is not told. That face is asked first: over most points of
    /// the wall its image passes.
    ///
    /// A face is asked at the place of it nearest to the point. Where that lies on an opening edge, at a corner on
    /// either of the two, and the point beyond it, the face across is asked at that edge as well
    /// ([`Wall::sweeps_across`]): of the two images that go on there up to where they meet the one that comes last
    /// passes over the point, and another edge of its face may lie nearer to the point.
    fn is_swept(&self, p: Vec3, nearest: &NearestPlace, of: FaceId) -> Option<bool> {
        let is_reached = |source: &Source, bound: f64| {
            compare_exact(
                bound,
                source.reach,
                "a lower bound of a distance against a reach with room: at it nothing is lost",
            ) != Ordering::Greater
        };
        let first = &self.sources[&of];
        let mut told = Some(false);
        // The places asked that lie on an opening edge beyond which the point lies.
        let mut beyond: Vec<Rim<'w>> = Vec::new();
        let goes_beyond = |rim: &Rim<'_>| rim.is_inside(p) == Some(false) && rim.opens(self.outward);
        if !first.rests() && is_reached(first, nearest.distance) {
            told = self.sweeps(first, nearest.at, p, Apart::default());
            beyond.extend(self.places_of(first, nearest.at).filter(goes_beyond));
        }
        for source in self.sources.values() {
            if told == Some(true) {
                break;
            }
            if source.face == of || source.rests() || !is_reached(source, source.space_box.distance_to(p)) {
                continue;
            }
            let Some(place) = self.faces.nearest_on(source.face, p, source.reach) else {
                continue;
            };
            let swept = self.sweeps(source, place.at, p, Apart::default());
            told = either(
                told,
                self.unless_hidden(swept, self.point_of(source, place.at), p, nearest),
            );
            beyond.extend(self.places_of(source, place.at).filter(goes_beyond));
        }
        for rim in &beyond {
            let is_there = |at: &Rim<'_>| at.lane.partner().is_some_and(|across| across.id() == rim.lane.id());
            if told != Some(true) && !beyond.iter().any(is_there) {
                told = either(told, self.unless_hidden(self.sweeps_across(rim, p), rim.at, p, nearest));
            }
        }
        told
    }

    /// Whether the image of the face across the opening edge at `rim` passes over `p`, which lies beyond that edge for
    /// the face of `rim`: beyond it for that face as well. False where the point lies over that face, which its own
    /// place nearest to the point tells, and past an end of the edge where that is too far away to have a say
    /// ([`BESIDE`]): there the point lies beyond other edges. Past an end not as far away the loop of that face can
    /// come nearer to the point, and the place there decides ([`Rim::settled`]).
    fn sweeps_across(&self, rim: &Rim<'w>, p: Vec3) -> Option<bool> {
        let other = self.across(rim.lane);
        if other.rests() || rim.is_end() && !p.coincides(rim.at, BESIDE * other.thickness) {
            return Some(false);
        }
        let there = rim.across()?.settled(p);
        let swept = || self.sweeps_from(other, &there, p, Apart::default());
        match there.is_inside(p) {
            Some(true) => Some(false),
            Some(false) => swept(),
            // At the border of what lies over the face it is not told that the image passes beyond the edge.
            None => swept().filter(|&swept| !swept),
        }
    }

    /// What `swept` tells of the image of a face over `p`, asked from the place `at` of it: not told where it passes
    /// over the point and something of the solid lies between the two, which may have ended the image. Nothing lies
    /// before the place `nearest` to the point.
    fn unless_hidden(&self, swept: Option<bool>, at: Vec3, p: Vec3, nearest: &NearestPlace) -> Option<bool> {
        if swept == Some(true) && is_less(nearest.distance, p.dist(at)) == Some(true) {
            self.is_free(at, p).then_some(true)
        } else {
            swept
        }
    }

    /// The place `at` of the face of `source` in space.
    fn point_of(&self, source: &Source, at: FacePlace) -> Vec3 {
        let face = self.world.face(source.face);
        match at {
            FacePlace::Inside(uv) => face.point(uv),
            FacePlace::Boundary(lane, t) => face.lane_at(lane).edge().curve().eval(t),
        }
    }

    /// Whether nothing of the solid lies between `from`, a place of its boundary, and `p`, a point of the side the
    /// images go to; false also where a line grazes it.
    fn is_free(&self, from: Vec3, p: Vec3) -> bool {
        let Some(direction) = (p - from).normalized() else {
            return false;
        };
        let way = Range::new(
            NEAR,
            larger_exact(NEAR, p.dist(from), "a way as long as it is measured, not empty"),
        );
        self.world
            .body(self.body)
            .line_crossings(&Line::new(from, direction), way, Some(self.faces.index()))
            .is_ok_and(|crossings| crossings.is_empty())
    }

    /// The face across `lane`, an edge of the solid.
    fn across(&self, lane: LaneRef<'_>) -> &Source {
        let across = lane.partner().expect("every edge of a solid has two lanes");
        &self.sources[&across.face().id()]
    }

    /// Whether the image of `source` passes over `p`, whose nearest place on the face is `at`, as far as the edges of
    /// the face tell but those of its lanes `apart`.
    fn sweeps(&self, source: &Source, at: FacePlace, p: Vec3, apart: Apart) -> Option<bool> {
        let FacePlace::Inside(foot) = at else {
            return self.sweeps_from(source, &self.place_of(source, at)?, p, apart);
        };
        let passing = Passing {
            source,
            p,
            height: source.height_from(foot, p)?,
            apart,
        };
        match passing.is_over() {
            Some(false) => Some(false),
            over => both(over, self.is_let_by(&passing, self.point_of(source, at))),
        }
    }

    /// The same from the place `rim` of the boundary of the face on, on an edge beyond which the point may lie.
    fn sweeps_from(&self, source: &Source, rim: &Rim<'w>, p: Vec3, apart: Apart) -> Option<bool> {
        let passing = Passing {
            source,
            p,
            height: source.height(rim.uv(), p)?,
            apart,
        };
        let mut told = passing.is_over();
        let asked = if apart.holds(rim.lane) {
            rim.beside_end(p).filter(|beside| !apart.holds(beside.lane))
        } else {
            Some(*rim)
        };
        if let Some(rim) = asked
            && told != Some(false)
        {
            told = both(told, self.passes_rim(&passing, &rim));
        }
        if told == Some(false) {
            return told;
        }
        both(told, self.is_let_by(&passing, rim.at))
    }

    /// Whether an image still goes on where it passes over the point, as far as the edges of its face from that at
    /// `rim` on tell, the place of the face nearest to the point, and the corners between them: whether what they bound
    /// holds the point once each has gone as far out as the image goes on beyond it ([`Sides`]). Each of the two ways
    /// along the loop from there ends with the first edge that bends, both with the same one where no other does. Where
    /// none but that at `rim` bends, the loop is opened at its corner farthest from the place, so that no edge counts
    /// on both ways.
    ///
    /// The edge at a corner up to which the one at `rim` bends around ([`Turn::bends_around`]) ends nothing on the way
    /// from there to the point; over it the image may go on to the point as well ([`Wall::passes_gap`]).
    fn passes_rim(&self, passing: &Passing<'_>, rim: &Rim<'w>) -> Option<bool> {
        let own = self.goes_on(passing, rim);
        let lanes = || rim.lane.r#loop().lanes();
        let bends_elsewhere = lanes().any(|lane| lane.id() != rim.lane.id() && bends(lane));
        let farthest = lanes().filter_map(LaneRef::end_vertex).max_by(|a, b| {
            let [a_off, b_off] = [a, b].map(|vertex| vertex.point().dist(rim.at));
            compare_exact(
                a_off,
                b_off,
                "distances of which the largest is sought; of two alike the vertex of the lower ID counts",
            )
            .then(b.id().cmp(&a.id()))
        });
        let opened_at = farthest.filter(|_| !bends_elsewhere).map(VertexRef::id);
        let (on, past_end) = self.sides(passing, rim, own, true, opened_at)?;
        let (back, past_start) = self.sides(passing, rim, own, false, opened_at)?;
        let mut told = on.told_with(back);
        for vertex in [past_start, past_end].into_iter().flatten() {
            if told == Some(true) {
                told = self.is_let_by_corner(passing, vertex);
            }
        }
        // The edges with an end at the place, each with that end: which of them is given as `rim` hangs on their order.
        let ends_here = Turn::at_ends(rim)
            .filter(|turn| turn.is_at(rim.at) && !passing.apart.holds(turn.other))
            .filter_map(|turn| turn.beside());
        for rim in std::iter::once(*rim).chain(ends_here) {
            if told == Some(true) {
                break;
            }
            told = either(told, self.passes_gap(passing, &rim));
        }
        told
    }

    /// What the edges of the face tell of the point one after the other, from that at `rim` on, the place of the face
    /// nearest to the point, which tells `own`: along the loop (`leaves`) or against it. With the vertex at the end of
    /// that edge where the point lies beyond the next one as well.
    ///
    /// They end at the corner `opened_at` and at one too far from the place to have a say; before an edge that is not
    /// asked and before one from which the edge at `rim` has bent away; after one that the point does not lie beyond,
    /// past which no other counts, and after one that bends, of which the place nearest to the point does not tell how
    /// it comes to its other end.
    fn sides(
        &self,
        passing: &Passing<'_>,
        rim: &Rim<'w>,
        own: Option<bool>,
        leaves: bool,
        opened_at: Option<VertexId>,
    ) -> Option<(Sides, Option<VertexRef<'w>>)> {
        let (p, size) = (passing.p, passing.beside());
        let (mut sides, mut past) = (Sides::of(own), None);
        let mut from = *rim;
        while let Some(turn) = Turn::of(&from, leaves) {
            let is_last = opened_at == Some(turn.vertex.id()) || passing.apart.holds(turn.other);
            if is_last || !turn.vertex.point().coincides(rim.at, size) {
                break;
            }
            let is_beyond = self.is_inside(&from, p) == Some(false);
            // Past half a round hole a point lies beyond the line of the edge at its end.
            let has_bent_away = is_beyond && !from.is_end() && turn.own()?.is_inside(p) == Some(true);
            if has_bent_away || turn.bends_around(&from, size)? {
                break;
            }
            let beside = turn.nearest_beside(p)?;
            let joint = turn.joint(&from, &beside, size)?;
            let is_past_tip = joint == Joint::LooksOut && turn.is_past_tip(&from, &beside, size);
            let is_inside = if is_past_tip {
                Some(false)
            } else {
                self.is_inside(&beside, p)
            };
            if is_inside == Some(true) {
                // It ends the image only past the end of an edge at which the images part.
                if is_beyond && joint == Joint::LooksOut && from.opens(self.outward) {
                    sides = sides.with(joint, self.is_held_beside(passing, &turn, &beside));
                }
                break;
            }
            let mut tells = self.goes_on(passing, &beside);
            if is_inside.is_none() {
                tells = tells.filter(|&goes_on| goes_on && joint != Joint::LooksIn);
            } else if from.lane.id() == rim.lane.id() {
                past = Some(turn.vertex);
            }
            sides = sides.with(joint, tells);
            if bends(turn.other) {
                break;
            }
            from = beside;
        }
        Some((sides, past))
    }

    /// Whether an image goes on over the point from the far side of the gap between the two ends of the edge at `rim`,
    /// a place of its face near the point: where that edge bends around up to a corner ([`Turn::bends_around`]), over
    /// the edge that it meets there, as far as the two tell. False where it bends around to no corner near, and where
    /// the point does not lie beyond that other edge.
    fn passes_gap(&self, passing: &Passing<'_>, rim: &Rim<'w>) -> Option<bool> {
        let (p, size) = (passing.p, passing.beside());
        let mut told = Some(false);
        for turn in Turn::at_ends(rim) {
            if !turn.vertex.point().coincides(rim.at, size) || !turn.bends_around(rim, size)? {
                continue;
            }
            let beside = turn.nearest_beside(p)?;
            if beside.is_inside(p) == Some(true) {
                continue;
            }
            let over = (!passing.apart.holds(turn.other)).then(|| self.goes_on(passing, &beside));
            told = either(told, both(self.goes_on(passing, rim), over.flatten()));
        }
        told
    }

    /// Whether `p` lies on the inner side of the edge at `rim`, or of the side that stands over a smooth one whose two
    /// images both last and do not go equally far ([`Rim::is_inside_side`]).
    fn is_inside(&self, rim: &Rim<'_>, p: Vec3) -> Option<bool> {
        let [own, across] = [&self.sources[&rim.lane.face().id()], self.across(rim.lane)];
        let is_even = compare_with_tolerance(own.thickness, across.thickness, NEAR) == Comparison::Within;
        if is_even || !rim.is_smooth() || rim.is_turned_across(self.distance_of(across.face)) {
            rim.is_inside(p)
        } else {
            rim.is_inside_side(p, self.outward)
        }
    }

    /// Whether an image goes on beyond the edge at `rim`, or does not end before it, where it passes over the point:
    /// the table of the module. Past an end of an opening edge the face counts onto which the one across goes on over a
    /// smooth edge there: the side beside a round for the top of a ledge below that round.
    fn goes_on(&self, passing: &Passing<'_>, rim: &Rim<'w>) -> Option<bool> {
        let &Passing { source, p, height, .. } = passing;
        let is_inside = self.is_inside(rim, p);
        let other = self.across(rim.lane);
        if is_inside == Some(false) {
            let behind = rim.behind_turned(p, &|face| self.distance_of(face));
            if !behind.is_empty() {
                let is_past = |rim: &Rim<'_>| self.is_past_image_across(rim, p);
                return behind.iter().map(is_past).fold(Some(true), both);
            }
        }
        if other.face == source.face || rim.is_smooth() {
            return match compare_with_tolerance(source.thickness, other.thickness, NEAR) {
                // Straight over the edge both images pass over the point.
                Comparison::Within => Some(is_inside != Some(false)),
                Comparison::Less | Comparison::Greater => is_inside,
            };
        }
        if !rim.opens(self.outward) {
            // Before a face that rests, or past the image of one that moves, which has stayed behind.
            return if other.rests() || is_inside == Some(false) {
                self.is_past_image_across(rim, p)
            } else {
                is_inside
            };
        }
        let (mut other, mut there) = (other, rim.across()?);
        let mut seen = BTreeSet::from([other.face]);
        while let Some((next, beyond)) = there.beside_end(p).and_then(|end| self.beyond_smooth(&end, p))
            && seen.insert(next.face)
        {
            (other, there) = (next, beyond);
        }
        let over = other.height(there.uv(), p)?;
        let is_beyond = is_inside == Some(false);
        // What lies over the face across, which moves as far, is swept by the image of that face or by none.
        let is_even = compare_with_tolerance(other.thickness, source.thickness, NEAR) == Comparison::Within;
        if is_beyond && is_even && !rim.is_end() && there.is_inside(p) == Some(true) {
            return Some(false);
        }
        let mut told = passes_with(source, height, other, over);
        if !is_beyond || other.rests() {
            return told;
        }
        if told != Some(false) && !p.coincides(rim.at, FOLLOWED_FROM * source.thickness) {
            told = both(told, self.is_followed(passing, rim, other, &there));
            let share = larger_exact(
                height / source.thickness,
                over / other.thickness,
                "shares of two ways of which the later one counts; a tie changes nothing",
            );
            if told == Some(true) && !meet_beside(rim, source, &there, other, share) {
                return None;
            }
        }
        if told == Some(false) {
            return told;
        }
        // It goes on as far as the image of the face across lasts, which a third face may end.
        let across = Passing {
            source: other,
            p,
            height: over,
            apart: Apart([Some(there.lane.id()), None]),
        };
        both(told, self.is_let_by(&across, there.at))
    }

    /// Whether `p` lies past the image of the face across the edge at `rim`, over which that image does not pass, or
    /// over that face where it rests; none at an edge at which the images part, where that does not tell what ends
    /// another.
    fn is_past_image_across(&self, rim: &Rim<'_>, p: Vec3) -> Option<bool> {
        if rim.opens(self.outward) {
            return None;
        }
        let other = self.across(rim.lane);
        is_less(other.thickness, other.height(rim.across()?.uv(), p)?)
    }

    /// How far the image of `face` lies along its normal.
    fn distance_of(&self, face: FaceId) -> f64 {
        let thickness = self.sources[&face].thickness;
        if self.outward { thickness } else { -thickness }
    }

    /// Whether the wall holds the point, over which two images pass beyond an opening edge, as far as the edge at `rim`
    /// tells, the next one of the face of one of them at the end `turn` of the opening one. Where the image of the face
    /// across it crosses the one of the face, the edge in which the two images meet ends at it: past it nothing ends
    /// them, and before it the wall reaches as far as it passes over by itself, whatever its edges to the two faces
    /// tell. Beyond a smooth edge of the face across the image of the next face goes on in its place, and is asked
    /// instead. None where that hangs on another such edge, at an opening edge of that face.
    fn is_held_beside(&self, passing: &Passing<'_>, turn: &Turn<'w>, rim: &Rim<'w>) -> Option<bool> {
        if rim.opens(self.outward) || rim.is_smooth() {
            return Some(true);
        }
        let (p, across) = (passing.p, rim.across()?);
        let (mut other, mut there) = (self.across(rim.lane), across);
        let mut seen = BTreeSet::from([other.face]);
        let place = loop {
            let place = self.faces.nearest_on(other.face, p, f64::INFINITY)?;
            match self
                .place_of(other, place.at)
                .and_then(|rim| self.beyond_smooth(&rim, p))
            {
                Some((next, beyond)) if seen.insert(next.face) => (other, there) = (next, beyond),
                Some(_) | None => break place,
            }
        };
        let is_past = is_less(other.thickness, other.height(there.uv(), p)?);
        if is_past != Some(false) || other.rests() {
            return is_past;
        }
        if !passing.apart.is_empty() {
            return None;
        }
        let to_the_other = Turn::of(&across, turn.leaves)
            .map(|turn| turn.other)
            .filter(|&lane| self.across(lane).face == self.across(turn.lane).face);
        let apart = Apart([Some(across.lane.id()), to_the_other.map(LaneRef::id)]);
        self.sweeps(other, place.at, p, apart)
    }

    /// The place `at` of the face of `source` on the edge it lies on; none inside the face.
    fn place_of(&self, source: &Source, at: FacePlace) -> Option<Rim<'w>> {
        match at {
            FacePlace::Inside(_) => None,
            FacePlace::Boundary(lane, t) => Rim::at(self.world.face(source.face).lane_at(lane), t, self.size),
        }
    }

    /// The place `at` of the face of `source` on every edge it lies on: none inside the face, two at a corner of it,
    /// whichever of the two edges the place names.
    fn places_of(&self, source: &Source, at: FacePlace) -> impl Iterator<Item = Rim<'w>> + use<'w> {
        let named = self.place_of(source, at);
        named.into_iter().chain(named.and_then(|rim| rim.beside_end(rim.at)))
    }

    /// The face whose image goes on in the place of that of the face of `rim` where `p` lies beyond that place, one of
    /// a smooth edge to a face of the same thickness, with the place on it. None where `p` lies beyond no such edge.
    fn beyond_smooth(&self, rim: &Rim<'w>, p: Vec3) -> Option<(&Source, Rim<'w>)> {
        let [own, other] = [&self.sources[&rim.lane.face().id()], self.across(rim.lane)];
        let goes_on = rim.is_smooth()
            && compare_with_tolerance(own.thickness, other.thickness, NEAR) == Comparison::Within
            && rim.is_inside(p) == Some(false);
        rim.across().filter(|_| goes_on).map(|there| (other, there))
    }

    /// Whether an image goes on beyond the edge at `rim` (`there`: the same place on the face of `other` across) all
    /// the way from over the edge to the point, the short way on the image itself, as it lies when it passes over the
    /// point: the image of the face across can have ended it there, and one of the two, a bent one, have turned away
    /// from the other again.
    fn is_followed(&self, passing: &Passing<'_>, rim: &Rim<'_>, other: &Source, there: &Rim<'_>) -> Option<bool> {
        let &Passing { source, p, height, .. } = passing;
        let (uv, across) = (rim.uv(), there.uv());
        let way = source.foot(uv, p) - uv;
        let mut told = Some(true);
        for share in part_bounds(0.0, 1.0, WAY_PARTS).skip(1).take(WAY_PARTS - 1) {
            let at = uv + way * share;
            let on = source.surface.eval(at.x, at.y) + source.surface.normal(at.x, at.y) * (source.sign * height);
            let passes = other
                .height(across, on)
                .map(|over| has_come_by(source, height, other, over));
            told = both(told, passes);
        }
        told
    }

    /// Whether no image that leans over the face from an opening edge near the place `at` of it has ended the image
    /// that passes over the point before it came there: only that of a slower face does. Near a corner of that edge
    /// that looks into the face it does so only where the edge beside it ends the image too: as far as the image across
    /// that one has come by then, the image goes on past the end of the slower one.
    fn is_let_by(&self, passing: &Passing<'_>, at: Vec3) -> Option<bool> {
        let (p, size) = (passing.p, passing.beside());
        let mut told = Some(true);
        for lane in self.world.face(passing.source.face).lanes() {
            let is_slower = is_less(self.across(lane).thickness, passing.source.thickness) == Some(true);
            if !is_slower || passing.apart.holds(lane) {
                continue;
            }
            let rim = Rim::nearest(lane, p, self.size)?;
            if !rim.at.coincides(at, size) || rim.is_inside(p) == Some(false) || !rim.opens(self.outward) {
                continue;
            }
            let is_past = self.leans_beside(&rim, p).map(|leans| !leans);
            let mut goes_on = either(is_past, self.goes_on(passing, &rim));
            // At a corner that looks into the face the image ends only where both its edges end it.
            for turn in Turn::at_ends(&rim) {
                let looks_in = turn.vertex.point().coincides(at, size) && turn.side(size) == Some(Comparison::Greater);
                if looks_in && goes_on != Some(true) {
                    goes_on = either(goes_on, self.goes_on(passing, &turn.nearest_beside(p)?));
                }
            }
            told = both(told, goes_on);
        }
        told
    }

    /// Whether the image of the face across the opening edge at `rim`, the place of it nearest to `p`, goes along that
    /// edge as far as `p`: past an end of the edge at which that face goes on smoothly into one of another thickness it
    /// does not, beyond the side over that smooth edge ([`Wall::is_inside`]).
    fn leans_beside(&self, rim: &Rim<'_>, p: Vec3) -> Option<bool> {
        let Some(end) = rim.across()?.beside_end(p) else {
            return Some(true);
        };
        let is_step = end.is_smooth()
            && compare_with_tolerance(self.across(rim.lane).thickness, self.across(end.lane).thickness, NEAR)
                != Comparison::Within;
        if is_step { self.is_inside(&end, p) } else { Some(true) }
    }

    /// Whether the images of the faces at `vertex` that lie across none of the edges of the face let an image pass over
    /// the point, which lies beyond the vertex: where more than [`SIDE_BY_SIDE`] sharp edges meet there, faces that do
    /// not lie side by side end each other. None where the wall does not open at all of them.
    fn is_let_by_corner(&self, passing: &Passing<'_>, vertex: VertexRef<'_>) -> Option<bool> {
        let &Passing { source, p, height, .. } = passing;
        let mut opens = Vec::new();
        for edge in vertex.edges() {
            let lane = edge.lanes().next().expect("every edge of a solid has two lanes");
            let rim = Rim::at(lane, edge.project(vertex.point()).0, self.size)?;
            if !rim.is_smooth() {
                opens.push(rim.opens(self.outward));
            }
        }
        if opens.len() <= SIDE_BY_SIDE {
            return Some(true);
        }
        if opens.contains(&false) {
            return None;
        }
        let mut told = Some(true);
        let mut seen = BTreeSet::from([source.face]);
        for lane in vertex.edges().flat_map(|edge| edge.lanes()) {
            if seen.insert(lane.face().id()) {
                let other = &self.sources[&lane.face().id()];
                let uv = lane.pcurve().eval(lane.edge().project(vertex.point()).0);
                told = both(told, passes_with(source, height, other, other.height(uv, p)?));
            }
        }
        told
    }
}

/// Whether the edge of `lane` bends: it is no line.
fn bends(lane: LaneRef<'_>) -> bool {
    !matches!(lane.edge().curve(), Curve::Line(_))
}

/// Whether the image of `other` has come over a point, which lies `over` high over the face of `other`, by the time
/// that of `source` passes over it at the height `height`: across an edge or a vertex at which the wall opens the two
/// cross in a line that moves away from it, and the image of `source` ends there. Both at once, within [`NEAR`], is by
/// then.
fn has_come_by(source: &Source, height: f64, other: &Source, over: f64) -> bool {
    let (own, across) = (source.thickness, other.thickness);
    let size = smaller_exact(
        own,
        across,
        "the smaller of two thicknesses as given, the scale of the comparison",
    );
    is_less(height / own * size, over / across * size) != Some(true)
}

/// Whether the images of `source` and `other`, the faces on the two sides of an opening edge (`rim` and `there`: a
/// place of the edge on either), meet beside that place when they have come the share `share` of their ways. At an
/// acute corner between a plane and a bent face the image of the bent one can have turned away before that of the plane
/// comes: from there on neither ends the other, and what does is not told by the two.
///
/// # Cost
/// That of [`MeetingPoint::followed`].
fn meet_beside(rim: &Rim<'_>, source: &Source, there: &Rim<'_>, other: &Source, share: f64) -> bool {
    let sides = [(source, rim), (other, there)].map(|(of, place)| AtDistance {
        surface: &of.surface,
        distance: of.sign * of.thickness * share,
        near: place.uv(),
    });
    MeetingPoint::followed(sides, rim.at).is_ok()
}

/// Whether the image of `source`, at `height` over its face, goes on over a point that lies `over` high over the face
/// of `other` across an opening edge or vertex: before that face where it rests, and else where the image of that face,
/// which has to come as far, has come over the point by then.
fn passes_with(source: &Source, height: f64, other: &Source, over: f64) -> Option<bool> {
    if other.rests() {
        return is_less(over, 0.0);
    }
    if !has_come_by(source, height, other, over) {
        return Some(false);
    }
    is_less(over, other.thickness)
}

#[cfg(test)]
pub(super) mod tests {
    use pm_geometry::{BlendSection, Frame, Law};
    use pm_naming::Token;
    use pm_numerics::{SplitMix64, Transform, sqrt};
    use pm_oriented_geometry::faces_space_box;
    use pm_topology::LanePos;
    use std::f64::consts::{PI, TAU};

    use super::*;
    use crate::ProfileLoop;
    use crate::boolean::BoolOp;
    use crate::boolean_tests::{block, column, column_on, extruded_along, prism_at};
    use crate::local::tests::{blended, edge};
    use crate::prelude::*;
    use crate::skin::FaceImage;
    use crate::skin_tests::flat_faces;
    use crate::sweep_tests::{by_cell, polygon, y_axis};
    use crate::tests::{name, segment, sheet};

    /// The images of the faces of `body` at the thicknesses `thickness` beside them, outside it or inside.
    pub(in super::super) fn images_at(
        world: &World,
        body: BodyId,
        outward: bool,
        thickness: &dyn Fn(FaceRef<'_>) -> f64,
    ) -> BTreeMap<FaceId, FaceImage> {
        let sign = if outward { 1.0 } else { -1.0 };
        let faces = world.body(body).faces();
        faces
            .map(|face| (face.id(), FaceImage::offset(thickness(face) * sign)))
            .collect()
    }

    /// The wall of the thicknesses `thickness` beside the faces of `body`, outside it or inside.
    fn wall_of<'w>(world: &'w World, body: BodyId, outward: bool, thickness: &dyn Fn(FaceRef<'_>) -> f64) -> Wall<'w> {
        let moved = Moved::of(world, body, &images_at(world, body, outward, thickness));
        Wall::of(world, body, &moved.expect("images to one side sweep a wall"))
    }

    /// Asserts of points whether what the wall of the thicknesses `thickness` beside the faces of `body`, outside it or
    /// inside, makes of it holds them, and that the mirror image of the wall is the wall of the mirror image
    /// ([`assert_mirrored`]).
    fn assert_holds(
        world: &World,
        body: BodyId,
        outward: bool,
        thickness: &dyn Fn(FaceRef<'_>) -> f64,
        points: &[([f64; 3], Option<bool>)],
    ) {
        let wall = wall_of(world, body, outward, thickness);
        for &([x, y, z], told) in points {
            assert_eq!(wall.holds(Vec3::new(x, y, z)), told, "at ({x}, {y}, {z})");
        }
        assert_mirrored(world, body, outward, thickness, &wall);
    }

    /// Asserts that the wall of the mirror image of `body` tells of the mirror images of points what `wall`, the one of
    /// the body, tells of the points, at random over the body and as far beside it as a wall outside it goes.
    ///
    /// In the mirror image the edges around a face follow each other the other way round, so that a place at a corner
    /// names the other one of the two edges there: what the wall tells does not hang on which one that is.
    fn assert_mirrored(
        world: &World,
        body: BodyId,
        outward: bool,
        thickness: &dyn Fn(FaceRef<'_>) -> f64,
        wall: &Wall<'_>,
    ) {
        /// Number of points asked. Where one of the two edges at a corner tells otherwise than the other, a few of a
        /// thousand points show it.
        const POINTS: usize = 5000;
        let mirror = Transform::from_reflection(Vec3::ZERO, Vec3::X);
        let mut mirrored = world.clone();
        mirrored
            .transform_body(body, &mirror)
            .expect("every surface has a mirror image");
        let image = wall_of(&mirrored, body, outward, &|face| thickness(world.face(face.id())));
        let faces = || world.body(body).faces();
        let space = faces_space_box(faces());
        let room = if outward {
            faces().map(thickness).fold(0.0, f64::max)
        } else {
            0.0
        };
        let mut random = SplitMix64::new(1);
        let mut within = |low: f64, high: f64| random.between(low - room, high + room);
        for _ in 0..POINTS {
            let p = Vec3::new(
                within(space.min.x, space.max.x),
                within(space.min.y, space.max.y),
                within(space.min.z, space.max.z),
            );
            assert_eq!(
                wall.holds(p),
                image.holds(mirror.apply_point(p)),
                "at {p:?}, and mirrored"
            );
        }
    }

    /// The normal of a planar face.
    fn normal(face: FaceRef<'_>) -> Vec3 {
        face.normal(face.uv_box().min)
    }

    /// The thickness `t` of every face but the horizontal ones, which rest.
    fn upright(t: f64) -> impl Fn(FaceRef<'_>) -> f64 {
        move |face| match face.surface() {
            Surface::Plane(_) if normal(face).z.abs() > 0.5 => 0.0,
            _ => t,
        }
    }

    #[test]
    fn a_wall_inside_a_box_leaves_its_core_up_to_the_face_that_rests() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let open_top = |face: FaceRef<'_>| if normal(face).z > 0.5 { 0.0 } else { 2.0 };
        assert_holds(
            &world,
            body,
            false,
            &open_top,
            &[
                ([10.0, 10.0, 5.0], Some(true)),
                ([10.0, 10.0, 9.9], Some(true)),
                ([1.0, 10.0, 5.0], Some(false)),
                ([1.0, 1.0, 1.0], Some(false)),
                ([1.0, 10.0, 9.9], Some(false)),
                ([10.0, 10.0, 1.9], Some(false)),
                ([10.0, 10.0, 11.0], Some(false)),
                // On the image of a face it is not told.
                ([2.0, 10.0, 5.0], None),
                ([10.0, 10.0, 10.0], None),
            ],
        );
    }

    #[test]
    fn a_wall_around_a_box_meets_in_its_edges_and_corners_and_ends_at_the_plane_of_the_face_that_rests() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let open_top = |face: FaceRef<'_>| if normal(face).z > 0.5 { 0.0 } else { 2.0 };
        assert_holds(
            &world,
            body,
            true,
            &open_top,
            &[
                ([10.0, 10.0, 5.0], Some(true)),
                ([-1.0, 10.0, 5.0], Some(true)),
                ([-1.9, -1.9, 5.0], Some(true)),
                ([-1.9, -1.9, -1.9], Some(true)),
                ([-1.9, -1.9, -2.1], Some(false)),
                ([-2.1, -1.0, 5.0], Some(false)),
                ([-1.0, 10.0, 9.9], Some(true)),
                ([-1.0, 10.0, 10.1], Some(false)),
                ([-1.9, -1.9, 10.1], Some(false)),
                ([10.0, 10.0, 10.1], Some(false)),
            ],
        );
    }

    #[test]
    fn a_wall_inside_a_concave_edge_is_mitred() {
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, 10.0),
            (10.0, 10.0),
            (10.0, 20.0),
            (0.0, 20.0),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        assert_holds(
            &world,
            body,
            false,
            &upright(2.0),
            &[
                ([8.1, 8.1, 5.0], Some(false)),
                ([8.1, 7.9, 5.0], Some(true)),
                ([7.9, 7.9, 5.0], Some(true)),
                ([8.1, 15.0, 5.0], Some(false)),
                ([7.9, 15.0, 5.0], Some(true)),
                // The ends of the mitre lie on the faces that rest, up to which it goes.
                ([8.1, 8.1, 0.1], Some(false)),
                ([8.1, 8.1, 9.9], Some(false)),
            ],
        );
    }

    #[test]
    fn the_images_beside_a_slit_go_on_beyond_its_end_as_far_as_the_solid_reaches() {
        // A plate 100 long with a slit 30 long in its side, a hundredth wide at its mouth and closed at its end: the
        // images of its two sides meet some twenty meters beyond that.
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (100.0, 0.0),
            (100.0, 20.0),
            (0.0, 20.0),
            (0.0, 10.005),
            (30.0, 10.0),
            (0.0, 9.995),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        assert_holds(
            &world,
            body,
            false,
            &upright(3.0),
            &[
                ([15.0, 12.9, 5.0], Some(false)),
                ([15.0, 13.1, 5.0], Some(true)),
                ([32.0, 12.9, 5.0], Some(false)),
                ([80.0, 12.9, 5.0], Some(false)),
                ([80.0, 13.1, 5.0], Some(true)),
                ([80.0, 7.1, 5.0], Some(false)),
                ([80.0, 6.9, 5.0], Some(true)),
                ([96.0, 10.0, 5.0], Some(false)),
            ],
        );
    }

    #[test]
    fn images_of_two_thicknesses_meet_beyond_an_edge_where_both_are_the_same_part_of_their_way() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let uneven = |face: FaceRef<'_>| {
            let n = normal(face);
            if n.x < -0.5 {
                1.0
            } else if n.y < -0.5 {
                3.0
            } else {
                0.0
            }
        };
        assert_holds(
            &world,
            body,
            true,
            &uneven,
            &[
                ([-0.5, -2.0, 5.0], Some(true)),
                ([-0.9, -1.0, 5.0], Some(true)),
                ([-0.9, -2.9, 5.0], Some(true)),
                ([-1.1, -2.0, 5.0], Some(false)),
                ([-0.5, -3.1, 5.0], Some(false)),
                ([5.0, -2.9, 5.0], Some(true)),
                ([-0.9, 10.0, 5.0], Some(true)),
            ],
        );
    }

    #[test]
    fn an_image_that_leans_over_a_faster_face_passes_over_what_the_image_of_that_has_passed_and_ends_it() {
        // A prism whose top y = 0 and slope meet at 120°: the top grows by 0.5, the slope by 2. Along the slope a point
        // lies at a, over it at h, so over the plane of the top at h / 2 − a · sin 60°.
        let mut world = World::new();
        let (right, down) = (10.0, -20.0 * sin(PI / 3.0));
        let corners = [(0.0, 0.0), (-20.0, 0.0), (-20.0, down), (right, down)];
        let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        let grows = |face: FaceRef<'_>| match normal(face) {
            n if n.y > 0.9 => 0.5,
            n if n.x > 0.5 => 2.0,
            _ => 0.0,
        };
        let over_slope = |a: f64, h: f64| {
            let (along, out) = (Vec3::new(0.5, -sin(PI / 3.0), 0.0), Vec3::new(sin(PI / 3.0), 0.5, 0.0));
            let p = along * a + out * h + Vec3::Z * 5.0;
            [p.x, p.y, p.z]
        };
        assert_holds(
            &world,
            body,
            true,
            &grows,
            &[
                // 0.427 over the plane of the top, whose image comes there last, at 0.85 of its way: that of the slope
                // at 0.6.
                (over_slope(0.2, 1.2), Some(true)),
                // 0.627 over it: there the image of the top has ended that of the slope before.
                (over_slope(0.2, 1.6), Some(false)),
                // 0.171 over it: that of the slope comes last.
                (over_slope(0.9, 1.9), Some(true)),
                (over_slope(1.5, 1.9), Some(true)),
                (over_slope(1.5, 2.1), Some(false)),
                ([-1.0, 0.4, 5.0], Some(true)),
                ([-1.0, 0.6, 5.0], Some(false)),
                // Beside the edge in which the two images meet at the end of their ways, at (2.02, 0.5).
                ([1.95, 0.45, 5.0], Some(true)),
                ([2.15, 0.45, 5.0], Some(false)),
                ([1.95, 0.55, 5.0], Some(false)),
            ],
        );
    }

    #[test]
    fn a_face_that_rests_and_leans_over_a_face_ends_its_image() {
        // The normals of the side below and of the one beside it on the left lie 30° apart: the plane of the other
        // runs on through the wall below the first, √3 along it per unit down.
        let mut world = World::new();
        let (s, c) = (0.5, sqrt(0.75));
        let corners = [
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, 20.0),
            (-10.0 * c, 20.0),
            (-10.0 * c, 10.0 * s),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        let below = |face: FaceRef<'_>| if normal(face).y < -0.99 { 3.0 } else { 0.0 };
        assert_holds(
            &world,
            body,
            true,
            &below,
            &[
                ([0.2, -1.0, 5.0], Some(false)),
                ([1.7, -1.0, 5.0], Some(false)),
                ([1.76, -1.0, 5.0], Some(true)),
                ([10.0, -2.9, 5.0], Some(true)),
                ([10.0, -3.1, 5.0], Some(false)),
            ],
        );
    }

    #[test]
    fn what_images_pass_over_beyond_an_opening_edge_ends_at_the_image_they_cross_at_its_end() {
        // A bar with a square cross section stands on a plate, one of its uprights half a millimeter before the side of
        // the plate: the images of its sides meet beyond the image of the plate, and nothing holds them below its top.
        let mut world = World::new();
        let plate = [(0.0, 0.0), (40.0, 0.0), (40.0, 40.0), (0.0, 40.0)];
        let plate = prism_at(&mut world, 1, &plate, 0.0, 10.0);
        let bar = [(20.0, 0.5), (25.0, 5.5), (20.0, 10.5), (15.0, 5.5)];
        let bar = prism_at(&mut world, 2, &bar, 5.0, 25.0);
        let body = world.boolean(plate, &[bar], BoolOp::Unite).expect("one solid").bodies[0];
        assert_holds(
            &world,
            body,
            true,
            &|_| 4.0,
            &[
                ([20.0, -4.5, 20.0], Some(true)),
                ([20.0, -5.2, 20.0], Some(false)),
                ([20.0, -4.5, 14.1], Some(true)),
                ([20.0, -4.5, 13.9], Some(false)),
                ([20.0, -4.5, 9.0], Some(false)),
                ([20.0, -3.9, 13.9], Some(true)),
                ([20.0, -3.9, 9.0], Some(true)),
                ([20.0, -4.5, 33.9], Some(true)),
                ([20.0, -4.5, 34.1], Some(false)),
            ],
        );
    }

    #[test]
    fn beyond_an_opening_edge_the_image_of_the_face_at_its_end_holds_what_lies_over_the_mouth_between_its_edges() {
        // A block whose front leans back by 0.7 over its height of 20, with a notch in it from z = 10 up, of a column
        // of radius 5 and 1.5 deep: behind its round wall and below its floor the foot on the front lies in its mouth.
        let mut world = World::new();
        let ring = |front: f64, z: f64| {
            [(0.0, front), (40.0, front), (40.0, 30.0), (0.0, 30.0)].map(|(x, y)| Vec3::new(x, y, z))
        };
        let (below, above) = (ring(0.0, 0.0), ring(0.7, 20.0));
        let mut faces = vec![below.iter().rev().copied().collect(), above.to_vec()];
        faces.extend((0..4).map(|k| vec![below[k], below[(k + 1) % 4], above[(k + 1) % 4], above[k]]));
        let body = flat_faces(&mut world, &faces, true);
        let notch = column(&mut world, 2, 20.0, -3.5, 5.0, 10.0, 30.0);
        let body = world.boolean(body, &[notch], BoolOp::Subtract).expect("a notch").bodies[0];
        assert_holds(
            &world,
            body,
            false,
            &|_| 2.0,
            &[
                // 0.25 behind the wall of the notch, 0.04 below its floor and 1.4 behind the front.
                ([20.0, 1.75, 9.96], Some(false)),
                // 2.05 behind the front, and 2.12 of it: there the images of the notch alone tell.
                ([20.0, 2.4, 9.96], Some(false)),
                ([20.0, 2.4, 8.1], Some(false)),
                ([20.0, 2.4, 7.9], Some(true)),
                // Below the mouth the image of the front.
                ([20.0, 1.9, 7.9], Some(false)),
                ([20.0, 3.4, 12.0], Some(false)),
                ([20.0, 3.6, 12.0], Some(true)),
            ],
        );
    }

    #[test]
    fn an_image_goes_on_over_a_gap_in_its_face_that_the_image_of_its_far_side_has_passed() {
        // A block of 40 by 40 and 10 high with a notch 1.5 wide and 3 deep in its side y = 0 and a hole of 5 by 1.5:
        // one of the two long walls of each stays, the other goes 2 as all other faces do. A millimeter over the top
        // the image of that wall has come by one, that of the top itself by one as well.
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 3.0),
            (11.5, 3.0),
            (11.5, 0.0),
            (40.0, 0.0),
            (40.0, 40.0),
            (0.0, 40.0),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        let hole = block(&mut world, 2, Vec3::new(20.0, 20.0, -5.0), Vec3::new(25.0, 21.5, 15.0));
        let body = world.boolean(body, &[hole], BoolOp::Subtract).expect("a hole").bodies[0];
        // Which of the walls stays, that at the smaller coordinate or that at the larger one, and the two points beside
        // it.
        for (stays, notch, hole) in [
            ([10.0, 20.0], [10.7, 10.3], [20.7, 20.3]),
            ([11.5, 21.5], [10.8, 11.2], [20.8, 21.2]),
        ] {
            let rests = |face: FaceRef<'_>| {
                let (n, space_box) = (normal(face), face.space_box());
                let lies_at = |at: f64, stays: f64| (at - stays).abs() < 1e-9;
                n.x.abs() > 0.5 && lies_at(space_box.max.x, stays[0])
                    || n.y.abs() > 0.5 && lies_at(space_box.max.y, stays[1])
            };
            assert_eq!(world.body(body).faces().filter(|&face| rests(face)).count(), 2);
            let thickness = |face: FaceRef<'_>| if rests(face) { 0.0 } else { 2.0 };
            let points = [
                // Over it the image of the top comes last, near the wall that stays that of the other wall.
                ([notch[0], 0.2, 11.0], Some(true)),
                ([notch[1], 0.2, 11.0], Some(true)),
                ([notch[0], 0.2, 11.9], Some(true)),
                ([notch[0], 0.2, 12.1], Some(false)),
                ([notch[0], -1.9, 11.0], Some(true)),
                ([notch[0], -2.1, 11.0], Some(false)),
                ([22.5, hole[0], 11.0], Some(true)),
                ([22.5, hole[1], 11.0], Some(true)),
                ([22.5, hole[0], 12.1], Some(false)),
                ([22.5, hole[0], 5.0], Some(true)),
            ];
            assert_holds(&world, body, true, &thickness, &points);
        }
    }

    #[test]
    fn a_notch_in_the_outline_of_a_face_is_closed_over_by_the_image_of_a_bent_face_that_has_passed_it() {
        // A round pocket of radius 5 and 4 deep, a quarter of it left standing: from x = 0 on, up to a cylinder of
        // radius 7 about the line y = 6.5, z = 4 along x, which cuts the floor in y = 0.755. Of a wall of 2 inside,
        // that cylinder comes to y = 5.56 at the floor when the floor is at the depth 1.46, past the points of the
        // quarter at which the image of its flat side, there 1.46 from x = 0, has not come by. From the depth 1.5 on
        // the two images do not meet.
        let mut world = World::new();
        let plate = block(
            &mut world,
            1,
            Vec3::new(-20.0, -20.0, -10.0),
            Vec3::new(20.0, 20.0, 4.0),
        );
        let tool = column(&mut world, 2, 0.0, 0.0, 5.0, 0.0, 10.0);
        let along = Frame::new(Vec3::new(0.0, 6.5, 4.0), Vec3::X, Vec3::Y).expect("not parallel");
        let quarter = column_on(&mut world, 3, along, 7.0, 10.0);
        let tool = world
            .boolean(tool, &[quarter], BoolOp::Subtract)
            .expect("three quarters")
            .bodies[0];
        let body = world
            .boolean(plate, &[tool], BoolOp::Subtract)
            .expect("a pocket")
            .bodies[0];
        let points = [
            ([2.6, 5.3, -1.46], Some(false)),
            ([2.6, 5.8, -1.9], None),
            ([2.6, 5.3, -2.1], Some(true)),
        ];
        assert_holds(&world, body, false, &|_| 2.0, &points);
    }

    #[test]
    fn the_image_of_a_face_ends_at_its_round_side_whichever_corner_of_it_is_the_farthest() {
        // A round pocket of radius 2, what lies past x = 0 and y = 1 of it left standing. Of a wall of 1.5 inside the
        // image of the floor goes on under both flat sides as far as it meets their images, and ends all around at
        // that of the round side, 3.5 from the axis: also where the flat side at x = 0 lies nearest, from which the
        // farthest corner of the floor is the one between the other flat side and the round one.
        let mut world = World::new();
        let plate = block(
            &mut world,
            1,
            Vec3::new(-20.0, -20.0, -10.0),
            Vec3::new(20.0, 20.0, 4.0),
        );
        let tool = column(&mut world, 2, 0.0, 0.0, 2.0, 0.0, 10.0);
        let rest = block(&mut world, 3, Vec3::new(0.0, 1.0, -1.0), Vec3::new(10.0, 10.0, 12.0));
        let tool = world.boolean(tool, &[rest], BoolOp::Subtract).expect("a pocket").bodies[0];
        let body = world
            .boolean(plate, &[tool], BoolOp::Subtract)
            .expect("a pocket")
            .bodies[0];
        let points = [
            ([3.2, 1.35, -0.75], Some(false)),
            ([3.48, 1.52, -0.75], Some(true)),
            ([3.48, 1.52, -1.2], Some(true)),
            ([2.0, 2.4, -0.75], Some(false)),
            ([2.0, 2.6, -0.75], Some(true)),
            ([1.4, 3.1, -0.75], Some(false)),
            ([1.4, 3.3, -0.75], Some(true)),
        ];
        assert_holds(&world, body, false, &|_| 1.5, &points);
    }

    #[test]
    fn past_the_end_of_a_side_an_image_goes_on_as_far_as_the_normals_of_the_opening_edge_beside_it() {
        // A prism 20 high whose back rises by a half along x, its edge along y in the bottom rounded by 2. The bottom
        // and the back go 1, the round stays: past its end in (2, 11) the side over it ends in the plane across the
        // edge of the bottom at the back, 0.15 beside x = 2 where that edge has risen by 0.3.
        let mut world = World::new();
        let body = prism_at(
            &mut world,
            1,
            &[(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 10.0)],
            0.0,
            20.0,
        );
        let along = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 10.0, 0.0));
        blended(&mut world, body, &[along], BlendSection::circular(Law::Constant(2.0)));
        let thickness = |face: FaceRef<'_>| match face.surface() {
            Surface::Plane(_) if normal(face).z < -0.5 || normal(face).y > 0.5 => 1.0,
            _ => 0.0,
        };
        let points = [
            ([2.1, 10.0, -0.9], Some(true)),
            ([1.9, 10.0, -0.9], Some(false)),
            ([2.1, 11.3, -0.9], Some(true)),
            ([1.9, 11.3, -0.9], Some(true)),
            ([1.8, 11.3, -0.9], Some(false)),
        ];
        assert_holds(&world, body, true, &thickness, &points);
    }

    /// The prism over an L from z = 0 to 10, 20 wide and 10 at its arms, with a chamfer of 2 around its top.
    fn chamfered_corner(world: &mut World) -> BodyId {
        let corners = [
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, 10.0),
            (10.0, 10.0),
            (10.0, 20.0),
            (0.0, 20.0),
        ];
        let top = [
            (2.0, 2.0),
            (18.0, 2.0),
            (18.0, 8.0),
            (8.0, 8.0),
            (8.0, 18.0),
            (2.0, 18.0),
        ];
        let ring = |corners: &[(f64, f64); 6], z: f64| corners.map(|(x, y)| Vec3::new(x, y, z));
        let rings = [ring(&corners, 0.0), ring(&corners, 8.0), ring(&top, 10.0)];
        let mut faces = vec![rings[0].iter().rev().copied().collect(), rings[2].to_vec()];
        for k in 0..6 {
            let next = (k + 1) % 6;
            for (below, above) in [(0, 1), (1, 2)] {
                faces.push(vec![
                    rings[below][k],
                    rings[below][next],
                    rings[above][next],
                    rings[above][k],
                ]);
            }
        }
        flat_faces(world, &faces, true)
    }

    #[test]
    fn beyond_an_opening_edge_two_images_that_cross_at_its_end_hold_what_both_pass_over() {
        // Under the chamfers beside the edge that looks into the solid, over which the two walls below them open too.
        let mut world = World::new();
        let body = chamfered_corner(&mut world);
        let open_top = |face: FaceRef<'_>| if normal(face).z > 0.99 { 0.0 } else { 3.0 };
        assert_holds(
            &world,
            body,
            false,
            &open_top,
            &[
                // Before the images of the walls and those of the chamfers.
                ([7.2, 7.2, 9.9], Some(false)),
                ([7.2, 7.2, 8.0], Some(false)),
                ([7.2, 7.2, 5.0], Some(false)),
                // Past the images of the walls, before those of the chamfers.
                ([6.5, 6.5, 9.9], Some(false)),
                ([6.9, 6.9, 7.5], Some(false)),
                ([6.9, 6.9, 6.8], Some(true)),
            ],
        );
    }

    #[test]
    fn an_opening_edge_that_ends_at_a_round_holds_what_lies_past_the_image_of_the_face_beside_the_round() {
        // A step in the top of a block, whose edge ends in the round between the top and the front. Below the round the
        // front goes on, past whose image the images of the two sides of the step end nowhere.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let front = edge(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(20.0, 0.0, 10.0));
        blended(&mut world, body, &[front], BlendSection::circular(Law::Constant(2.0)));
        let step = block(&mut world, 2, Vec3::new(10.0, -5.0, 9.0), Vec3::new(30.0, 30.0, 15.0));
        let body = world.boolean(body, &[step], BoolOp::Subtract).expect("a step").bodies[0];
        assert_holds(
            &world,
            body,
            false,
            &|_| 1.5,
            &[
                ([9.9, 1.6, 7.6], Some(false)),
                ([9.9, 1.4, 7.6], Some(false)),
                ([9.9, 1.6, 7.4], Some(true)),
                ([8.4, 1.6, 7.6], Some(true)),
                ([9.9, 5.0, 7.6], Some(false)),
            ],
        );
    }

    #[test]
    fn an_image_goes_on_beyond_a_closing_edge_up_to_one_that_has_stayed_behind() {
        // The images of the wall at x = 0 and of the chamfer over it meet at x = 1, z = 9 − 3·√2.
        let mut world = World::new();
        let body = chamfered_corner(&mut world);
        let uneven = |face: FaceRef<'_>| {
            let n = normal(face);
            if n.x < -0.99 {
                1.0
            } else if n.x < -0.5 {
                3.0
            } else {
                0.0
            }
        };
        assert_holds(
            &world,
            body,
            false,
            &uneven,
            &[
                ([0.9, 10.0, 5.0], Some(false)),
                ([1.1, 10.0, 4.8], Some(true)),
                ([1.1, 10.0, 4.9], Some(false)),
                ([1.5, 10.0, 6.0], Some(false)),
                ([1.5, 10.0, 5.2], Some(true)),
                ([3.0, 10.0, 7.0], Some(false)),
                ([3.0, 10.0, 6.7], Some(true)),
            ],
        );
    }

    #[test]
    fn a_round_as_wide_as_the_wall_drops_out_beside_an_open_face() {
        // A bar 30 high whose side leans out by 0.1 over the open bottom, the edge between the two rounded by 2: the
        // round touches the bottom at x = 38.19. The image of the side by 2 crosses the height 0.1 at x = 38.00.
        let mut world = World::new();
        let corners = [(0.0, 0.0), (40.0, 0.0), (43.0, 30.0), (0.0, 30.0)];
        let body = prism_at(&mut world, 1, &corners, 0.0, 20.0);
        let lower = edge(&world, body, Vec3::new(40.0, 0.0, 0.0), Vec3::new(40.0, 0.0, 20.0));
        blended(&mut world, body, &[lower], BlendSection::circular(Law::Constant(2.0)));
        let walls_of = |t: f64| {
            move |face: FaceRef<'_>| match face.surface() {
                Surface::Plane(_) if normal(face).y < -0.99 => 0.0,
                _ => t,
            }
        };
        let inside = |t: f64, points: &[([f64; 3], Option<bool>)]| {
            assert_holds(&world, body, false, &walls_of(t), points);
        };
        // While something is left of the image of the round, the wall ends beside the round.
        inside(
            1.9,
            &[([38.1, 0.1, 10.0], Some(true)), ([38.3, 0.1, 10.0], Some(false))],
        );
        // From its radius on the image of the side goes on up to the bottom.
        for t in [2.0, 2.05] {
            inside(
                t,
                &[
                    ([37.9, 0.1, 10.0], Some(true)),
                    ([38.1, 0.1, 10.0], Some(false)),
                    ([38.3, 0.1, 10.0], Some(false)),
                ],
            );
        }
    }

    #[test]
    fn the_image_of_a_ledge_below_a_round_ends_past_the_round_at_the_image_of_the_side() {
        // A box of 60 by 40 and 30 high whose upright edge at (60, 40) is rounded by 8 about (52, 32) above the height
        // 15: the top of the ledge below the round comes to a cusp at (52, 40), where the round goes on into the side.
        let mut world = World::new();
        let upper = block(&mut world, 1, Vec3::new(0.0, 0.0, 15.0), Vec3::new(60.0, 40.0, 30.0));
        let upright = edge(&world, upper, Vec3::new(60.0, 40.0, 15.0), Vec3::new(60.0, 40.0, 30.0));
        blended(
            &mut world,
            upper,
            &[upright],
            BlendSection::circular(Law::Constant(8.0)),
        );
        let lower = block(&mut world, 2, Vec3::ZERO, Vec3::new(60.0, 40.0, 15.0));
        let body = world.boolean(lower, &[upper], BoolOp::Unite).expect("one box").bodies[0];
        let edges: Vec<EdgeId> = world.body(body).edges().map(|edge| edge.id()).collect();
        world.merge_faces_along(&edges);

        // Inwards by 3 the ledge goes on below the round up to 5 about its axis, and no farther past the cusp than the
        // side at y = 37.
        let inside = [
            ([54.0, 36.9, 12.5], Some(false)),
            ([54.0, 36.9, 11.9], Some(true)),
            ([54.0, 36.5, 12.5], Some(true)),
            ([47.1, 37.1, 12.5], Some(false)),
            ([47.1, 36.9, 12.5], Some(true)),
            ([47.1, 36.9995, 13.0], Some(true)),
        ];
        assert_holds(&world, body, false, &|_| 3.0, &inside);
        // Outwards the ledge rises to 18 beside the round, now 11 about its axis, and the side goes on over the cusp.
        let outside = [
            ([54.0, 42.9, 17.0], Some(true)),
            ([54.0, 42.9, 18.1], Some(false)),
            ([54.0, 42.7, 18.1], Some(true)),
            ([47.1, 42.9, 18.1], Some(true)),
            ([47.1, 43.1, 17.0], Some(false)),
        ];
        assert_holds(&world, body, true, &|_| 3.0, &outside);
    }

    #[test]
    fn into_the_gap_of_a_mantle_cut_open_its_image_goes_on_from_both_sides() {
        // A column of radius 2 and 6 high without what lies at x > 0 beyond y = 1: its mantle turns by 300°, from the
        // plane x = 0 to y = 1. Outside it is mitred everywhere, up to a radius of 3.5, but for the corner beyond x =
        // 1.5 and y = 2.5 between the images of these two planes.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 2.0, 0.0, 6.0);
        let cut = block(&mut world, 2, Vec3::new(0.0, 1.0, -5.0), Vec3::new(10.0, 10.0, 15.0));
        let body = world.boolean(body, &[cut], BoolOp::Subtract).expect("a cut").bodies[0];
        let at_both_ends = |points: &[([f64; 3], Option<bool>)]| {
            let raised = points.iter().map(|&([x, y, z], told)| ([x, y, 6.0 - z], told));
            points.iter().copied().chain(raised).collect::<Vec<_>>()
        };
        let points = [
            // Beyond the corner of three images at the end of the mantle, and beside the place at which it is cut.
            ([1.3, 3.2, -0.9], Some(true)),
            ([1.3, 3.3, -0.9], Some(false)),
            ([1.3, 3.2, -1.6], Some(false)),
            // Before the end of the mantle, near the cut and across from it.
            ([2.3, 0.0, -0.5], Some(true)),
            ([2.3, 0.0, -1.6], Some(false)),
            ([-2.3, 0.0, -0.5], Some(true)),
            // In the gap: at x = 0 the image of the one plane ends it, at y = 1 that of the other.
            ([1.4, 3.1, -0.5], Some(true)),
            ([1.6, 2.4, -0.5], Some(true)),
            ([1.6, 2.6, -0.5], Some(false)),
            ([1.6, 2.6, 3.0], Some(false)),
            ([1.4, 3.1, 3.0], Some(true)),
            // Beyond the image of the mantle, over its end past the cut.
            ([-3.6, 1.6, -1.2], Some(false)),
            ([-3.3, 1.8, -1.4], Some(false)),
        ];
        assert_holds(&world, body, true, &|_| 1.5, &at_both_ends(&points));

        // Where the plane x = 0 goes a tenth of a millimeter only and the other 2.4, the image of the mantle ends at
        // the one beside its end at x = 0, and goes on into the gap from its other end up to y = 3.4. The point beyond
        // both planes is nearest to the end at x = 0, and of the ways of the three images over it that of the mantle is
        // the longest part: 0.874 of 1.5, against 0.833 of 2.4 and 0.85 of 1.5 beyond the end of the column.
        let slower = |face: FaceRef<'_>| match face.surface() {
            Surface::Plane(_) if normal(face).x > 0.5 => 0.1,
            Surface::Plane(_) if normal(face).y > 0.5 => 2.4,
            _ => 1.5,
        };
        let points = [
            ([0.05, 3.2, -0.9], Some(true)),
            ([1.4, 3.0, -1.275], Some(true)),
            ([1.4, 3.0, -1.6], Some(false)),
            ([0.5, 3.45, -0.9], Some(false)),
            // Beyond the image of the mantle, whether past the end of the faster plane, or across the column just past
            // the line of that plane.
            ([3.3, 2.5, -1.2], Some(false)),
            ([-3.3984, 1.0011, -1.3981], Some(false)),
            ([-3.6239, 1.0218, -1.004], Some(false)),
        ];
        assert_holds(&world, body, true, &slower, &at_both_ends(&points));
    }

    #[test]
    fn beside_an_acute_edge_at_which_the_images_have_parted_nothing_is_told() {
        // A block with a round groove along z, open at its top y = 8 over 12 of its width: beside the opening the block
        // is acute. Outside the images of the top and the groove meet beside its edges until the one lies at 9 and the
        // radius of the other is 9; walls of 2 go on to 10 and to 8.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::new(-20.0, -20.0, 0.0), Vec3::new(20.0, 8.0, 30.0));
        let groove = column(&mut world, 2, 0.0, 0.0, 10.0, -5.0, 40.0);
        let body = world
            .boolean(body, &[groove], BoolOp::Subtract)
            .expect("a groove")
            .bodies[0];
        let points = [
            ([10.0, 9.9, 15.0], Some(true)),
            ([10.0, 10.1, 15.0], Some(false)),
            ([0.0, -8.1, 15.0], Some(true)),
            ([0.0, -7.9, 15.0], Some(false)),
            // Near the edge both have passed before they part, past the middle of the opening the top alone.
            ([5.0, 8.5, 15.0], Some(true)),
            ([0.0, 9.5, 15.0], None),
        ];
        assert_holds(&world, body, true, &upright(2.0), &points);
    }

    #[test]
    fn beyond_an_opening_edge_the_image_that_comes_last_passes_over_a_point_nearer_to_another_edge_of_its_face() {
        // A bar of radius 15 along y below a block from z = 12 on, whose bottom meets it at x = ±9 in acute edges. The
        // sides of the block across y cut the bar as well, and what lies in the middle below the block is nearer to
        // the edges there than to those at x = ±9.
        let on_a_bar = |world: &mut World, half: f64| {
            let bar = Frame::new(Vec3::new(0.0, -40.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
            let bar = column_on(world, 1, bar, 15.0, 80.0);
            let above = block(world, 2, Vec3::new(-25.0, -half, 12.0), Vec3::new(25.0, half, 30.0));
            world.boolean(bar, &[above], BoolOp::Unite).expect("one solid").bodies[0]
        };
        // Walls of 1 inside: the images of the bottom and of the bar still meet, at x = ±5.196 below z = 13. The image
        // of the bar comes last, at 0.954 of its way, where the two meet at x = ±5.43.
        let mut world = World::new();
        let body = on_a_bar(&mut world, 1.5);
        let points = [
            ([-6.0, 0.0, 12.7], Some(false)),
            ([6.0, 0.0, 12.7], Some(false)),
            ([-4.9, 0.0, 12.7], Some(true)),
            ([0.0, 0.0, 12.7], Some(true)),
            ([0.0, 0.0, 14.2], Some(true)),
            // The image of a side of the block.
            ([0.0, 0.6, 14.2], Some(false)),
        ];
        assert_holds(&world, body, false, &|_| 1.0, &points);

        // Walls of 2 inside: the images part below the middle of the block, at z = 13.5, and the wall between the image
        // of the bar and that of the bottom is not told.
        let mut world = World::new();
        let body = on_a_bar(&mut world, 5.0);
        let points = [
            ([0.0, 0.0, 12.8], Some(true)),
            ([0.0, 0.0, 13.2], None),
            ([0.0, 0.0, 13.8], None),
            ([-3.0, 0.0, 13.6], None),
            ([0.0, 0.0, 14.2], Some(true)),
        ];
        assert_holds(&world, body, false, &|_| 2.0, &points);
    }

    #[test]
    fn around_a_bar_its_image_goes_on_no_farther_than_the_image_beyond_its_edge_lets_it() {
        // A bar of radius 15 along y through a block below z = 11.99 and one above z = 12, both wider than the bar: of
        // the bar no more than two strips lie free there, one on each side. What lies beside the one strip, below the
        // top of the lower block, is beyond the edge of the bottom of the upper one at the other strip as well. From
        // there the image of the bar would come to it over the crown of the bar, where that of the bottom ends it.
        let (radius, half, top, bottom) = (15.0, 25.0, 11.99, 12.0);
        let mut world = World::new();
        let bar = Frame::new(Vec3::new(0.0, -40.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
        let bar = column_on(&mut world, 1, bar, radius, 80.0);
        let below = block(
            &mut world,
            2,
            Vec3::new(-half, -20.0, -30.0),
            Vec3::new(half, 20.0, top),
        );
        let above = block(
            &mut world,
            3,
            Vec3::new(-half, -20.0, bottom),
            Vec3::new(half, 20.0, 40.0),
        );
        let body = world
            .boolean(bar, &[below, above], BoolOp::Unite)
            .expect("one solid")
            .bodies[0];
        // Walls of 1 and of 2 inside: each solid is left but for its own wall. The images of the bar and of the bottom
        // of the upper block meet as long as neither has come farther than half the height of the crown over the
        // bottom; what one of them passes over later is not told.
        let parted = (radius - bottom) / 2.0;
        for t in [1.0, 2.0] {
            let wall = wall_of(&world, body, false, &|_| t);
            for (x, z) in part_middles(-20.0, 20.0, 80).flat_map(|x| part_middles(8.0, 15.0, 28).map(move |z| (x, z))) {
                let (in_bar, in_block) = (radius - Vec2::new(x, z).length(), z - bottom);
                let holds = in_bar > t || in_block > t || z < top - t;
                let is_told = in_bar.max(in_block) < parted;
                let told = wall.holds(Vec3::new(x, 0.0, z));
                assert!(
                    told == Some(holds) || told.is_none() && !is_told,
                    "a wall of {t} at ({x}, {z}): {told:?} for {holds}"
                );
            }
        }
    }

    #[test]
    fn past_the_ends_of_an_opening_edge_other_edges_end_the_images_beside_it() {
        // A block with a round of radius 8 along one upright and a hole of radius 3 along y over the edge between the
        // round and the side beside it. A wall of 2.8 around it leaves 0.2 of the hole, whose image comes from as far
        // as the axis: also far beyond the rims of the hole.
        let (wide, deep, high) = (60.0, 20.0, 30.0);
        let (radius, hole, middle, t) = (8.0, 3.0, 15.0, 2.8);
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(wide, deep, high));
        let upright = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, high));
        blended(
            &mut world,
            body,
            &[upright],
            BlendSection::circular(Law::Constant(radius)),
        );
        let along = Frame::new(Vec3::new(radius, -5.0, middle), Vec3::Y, Vec3::X).expect("not parallel");
        let drill = column_on(&mut world, 2, along, hole, deep + 10.0);
        let body = world.boolean(body, &[drill], BoolOp::Subtract).expect("a hole").bodies[0];

        let holds = |[x, y, z]: [f64; 3]| {
            let is_between = |place: f64, end: f64| place > -t && place < end + t;
            let is_round = x < radius && y < radius;
            let is_in_hole = Vec2::new(x - radius, z - middle).length() < hole - t;
            is_between(x, wide)
                && is_between(y, deep)
                && is_between(z, high)
                && !(is_round && Vec2::new(x - radius, y - radius).length() > radius + t)
                && !is_in_hole
        };
        let places = |end: f64| [-3.1, -2.5, end / 2.0, end + 2.5, end + 3.1];
        let mut points = vec![
            [radius, 10.0, middle],
            [radius, 22.5, middle],
            [radius + 0.5, 22.5, middle],
        ];
        for x in places(wide) {
            for y in places(deep) {
                points.extend(places(high).map(|z| [x, y, z]));
            }
        }
        let told: Vec<([f64; 3], Option<bool>)> = points.into_iter().map(|at| (at, Some(holds(at)))).collect();
        assert_holds(&world, body, true, &|_| t, &told);
    }

    #[test]
    fn a_place_at_a_corner_is_told_on_both_edges_whichever_of_them_it_names() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let wall = wall_of(&world, body, true, &|_| 1.0);
        let source = wall.sources.values().next().expect("six faces");
        let face = world.face(source.face);
        let on = |at: FacePlace| {
            let mut edges: Vec<_> = wall.places_of(source, at).map(|rim| rim.lane.edge().id()).collect();
            edges.sort();
            edges
        };
        let place = |index: usize| LanePos { r#loop: 0, index };
        let lanes: Vec<_> = face.lanes().enumerate().map(|(k, lane)| (place(k), lane)).collect();
        for (k, &(position, lane)) in lanes.iter().enumerate() {
            let (start, end) = lane.range();
            let (next, after) = lanes[(k + 1) % lanes.len()];
            let mut both = vec![lane.edge().id(), after.edge().id()];
            both.sort();
            assert_eq!(on(FacePlace::Boundary(position, end)), both);
            assert_eq!(on(FacePlace::Boundary(next, after.range().0)), both);
            // Off the corners the place is on its edge alone, and inside the face on none.
            let middle = FacePlace::Boundary(position, (start + end) / 2.0);
            assert_eq!(on(middle), vec![lane.edge().id()]);
        }
        assert!(on(FacePlace::Inside(face.uv_box().center())).is_empty());
    }

    #[test]
    fn past_an_end_of_an_opening_edge_the_next_edge_of_the_face_across_tells_whether_its_image_goes_on() {
        // A bar of radius 12 along x whose end at x = 0 is open, with a slot from above, |y| < 5, that begins at x = 4,
        // with sharp uprights or with rounds of radius 2 along them. What lies before the open end is past the ends of
        // the edges along the slot, over the mantle there.
        for is_rounded in [false, true] {
            let mut world = World::new();
            let along = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
            let bar = column_on(&mut world, 1, along, 12.0, 40.0);
            let slot = block(&mut world, 2, Vec3::new(4.0, -5.0, 7.5), Vec3::new(30.0, 5.0, 20.0));
            if is_rounded {
                let uprights = [-5.0, 5.0].map(|y| edge(&world, slot, Vec3::new(4.0, y, 7.5), Vec3::new(4.0, y, 20.0)));
                blended(&mut world, slot, &uprights, BlendSection::circular(Law::Constant(2.0)));
            }
            let body = world.boolean(bar, &[slot], BoolOp::Subtract).expect("a slot").bodies[0];
            let open = |face: FaceRef<'_>| {
                let is_open = normal(face).coincides(-Vec3::X, NEAR) && face.edges().count() == 1;
                if is_open { 0.0 } else { 3.0 }
            };
            let points = [
                ([-0.5, 2.5, 12.3], Some(false)),
                ([-1.4, -2.9, 12.0], Some(false)),
                ([-0.9, -0.9, 13.2], Some(false)),
                ([-0.001, 2.5, 12.3], Some(false)),
                ([0.001, 2.5, 12.3], Some(true)),
                // Hardly past the line of the edge along the slot, before the open end.
                ([-3.0421, 5.6681, 12.4044], Some(false)),
                ([0.5, 2.5, 15.2], Some(false)),
                // In the mouth of the slot: over the image of its end, and between those of its sides.
                ([6.0, 0.0, 12.3], Some(true)),
                ([8.0, 1.0, 12.3], Some(false)),
            ];
            assert_holds(&world, body, true, &open, &points);
        }

        // A boss on a plate with a round of radius 3 along an upright; its side at y = -10 beside the round is open.
        // Along that side the image of the top of the plate ends at its foot, below the round it goes on.
        let mut world = World::new();
        let plate = block(&mut world, 1, Vec3::new(-50.0, -35.0, 0.0), Vec3::new(50.0, 35.0, 30.0));
        let boss = block(
            &mut world,
            2,
            Vec3::new(-39.0, -10.0, 30.0),
            Vec3::new(-11.0, 10.0, 40.0),
        );
        let upright = edge(
            &world,
            boss,
            Vec3::new(-39.0, -10.0, 30.0),
            Vec3::new(-39.0, -10.0, 40.0),
        );
        blended(&mut world, boss, &[upright], BlendSection::circular(Law::Constant(3.0)));
        let body = world.boolean(plate, &[boss], BoolOp::Unite).expect("one solid").bodies[0];
        let open = |face: FaceRef<'_>| {
            let is_flat = matches!(face.surface(), Surface::Plane(_));
            let is_open = is_flat && normal(face).coincides(-Vec3::Y, NEAR) && face.space_box().min.y > -11.0;
            if is_open { 0.0 } else { 1.8 }
        };
        let points = [
            ([-36.5, -9.3, 29.2], Some(false)),
            ([-36.001, -9.3, 29.2], Some(false)),
            ([-35.999, -9.3, 29.2], Some(true)),
            ([-35.5, -9.3, 29.2], Some(true)),
        ];
        assert_holds(&world, body, false, &open, &points);
    }

    #[test]
    fn a_wall_as_thick_as_the_radius_leaves_nothing_of_a_bar() {
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 5.0, 0.0, 10.0);
        let inside = |t: f64, points: &[([f64; 3], Option<bool>)]| {
            assert_holds(&world, body, false, &upright(t), points);
        };
        inside(
            2.0,
            &[
                ([0.0, 0.0, 5.0], Some(true)),
                ([2.9, 0.0, 5.0], Some(true)),
                ([3.1, 0.0, 5.0], Some(false)),
            ],
        );
        inside(
            6.0,
            &[
                ([0.1, 0.0, 5.0], Some(false)),
                ([2.9, 0.0, 5.0], Some(false)),
                ([0.0, 4.0, 9.9], Some(false)),
            ],
        );
        assert_holds(
            &world,
            body,
            true,
            &upright(2.0),
            &[
                ([6.9, 0.0, 5.0], Some(true)),
                ([7.1, 0.0, 5.0], Some(false)),
                ([6.0, 0.0, 10.1], Some(false)),
            ],
        );
    }

    #[test]
    fn a_wall_around_a_cone_goes_on_up_to_the_apex_of_its_image() {
        // A cone about y of radius 2 and height 3; the image of its side at 1 has its apex √13 / 2 farther up.
        let mut world = World::new();
        let profile = polygon(&[Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)]);
        let sheet = sheet(&mut world, std::slice::from_ref(&profile));
        let body = world
            .revolve(sheet, &y_axis(), TAU, name(Token::Body, 2), by_cell)
            .expect("a cone");
        let side = |face: FaceRef<'_>| {
            if matches!(face.surface(), Surface::Cone(_)) {
                1.0
            } else {
                0.0
            }
        };
        let apex = 3.0 + sqrt(13.0) / 2.0;
        assert_holds(
            &world,
            body,
            true,
            &side,
            &[
                ([0.0, apex - 0.01, 0.0], Some(true)),
                ([0.0, apex + 0.01, 0.0], Some(false)),
                ([0.3, apex - 0.3, 0.0], Some(false)),
                ([0.0, 2.0, 0.0], Some(true)),
                ([2.5, 0.1, 0.0], Some(true)),
                ([2.5, -0.1, 0.0], Some(false)),
            ],
        );
    }

    #[test]
    fn what_stands_between_a_point_and_a_face_leaves_untold_whether_the_image_passes_over_it() {
        // Two arms on one foot: the image of the outer side of the right arm would pass through its other side and the
        // gap into the left arm.
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (8.0, 0.0),
            (8.0, 20.0),
            (5.0, 20.0),
            (5.0, 5.0),
            (3.0, 5.0),
            (3.0, 20.0),
            (0.0, 20.0),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        let right = |face: FaceRef<'_>| {
            let outer = normal(face).x > 0.5 && face.point(face.uv_box().min).x > 7.0;
            if outer { 7.0 } else { 0.0 }
        };
        assert_holds(
            &world,
            body,
            false,
            &right,
            &[
                ([6.0, 15.0, 5.0], Some(false)),
                ([2.5, 15.0, 5.0], None),
                ([0.5, 15.0, 5.0], Some(true)),
                ([1.5, 2.0, 5.0], Some(false)),
            ],
        );
    }

    #[test]
    fn the_place_nearest_to_a_point_tells_whether_it_lies_in_the_solid_as_its_classification_does() {
        // A prism with an acute, an obtuse and an inward corner, a column on it whose foot is an inward edge, and a
        // round along an edge, which goes on smoothly into its faces.
        let mut world = World::new();
        let corners = [(0.0, 0.0), (40.0, 0.0), (40.0, 12.0), (16.0, 12.0), (6.0, 34.0)];
        let prism = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        let frame = Frame::new(Vec3::new(28.0, 6.5, 5.0), Vec3::Z, Vec3::X).expect("not parallel");
        let foot = column_on(&mut world, 2, frame, 4.0, 12.0);
        let body = world.boolean(prism, &[foot], BoolOp::Unite).expect("one solid").bodies[0];
        let along = edge(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(40.0, 0.0, 10.0));
        blended(&mut world, body, &[along], BlendSection::circular(Law::Constant(2.0)));
        let wall = wall_of(&world, body, false, &|_| 1.0);
        let steps = |from: f64, to: f64| part_middles(from, to, 13);
        let mut at_edges = 0;
        for p in steps(-5.0, 45.0)
            .flat_map(|x| steps(-5.0, 39.0).flat_map(move |y| steps(-5.0, 22.0).map(move |z| (x, y, z))))
        {
            let p = Vec3::new(p.0, p.1, p.2);
            let (nearest, of) = wall.faces.nearest(p, 0.0);
            let is_inside = world.body(body).classify(p, Some(wall.faces.index())) == Containment3::Inside;
            assert_eq!(wall.is_in_solid(p, &nearest, of), Some(is_inside), "at {p:?}");
            at_edges += usize::from(is_inside && matches!(nearest.at, FacePlace::Boundary(..)));
        }
        assert!(at_edges > 0, "points inside have their nearest place on an edge");
    }

    #[test]
    fn a_face_at_rest_that_leans_over_another_ends_its_image_only_as_far_as_its_edge_goes() {
        // A box with rounded uprights of radius 8 and a chamfer of 2 around its top: a plane of it, over x from 8 to
        // 52, stays, and a cone of it goes on from it around the corner.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(60.0, 40.0, 30.0));
        let corners = [(0.0, 0.0), (60.0, 0.0), (60.0, 40.0), (0.0, 40.0)];
        let uprights = corners.map(|(x, y)| edge(&world, body, Vec3::new(x, y, 0.0), Vec3::new(x, y, 30.0)));
        blended(&mut world, body, &uprights, BlendSection::circular(Law::Constant(8.0)));
        let rim: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|edge| (edge.middle().z - 30.0).abs() < 1e-9)
            .map(|edge| edge.id())
            .collect();
        let chamfer = BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0));
        blended(&mut world, body, &rim, chamfer);
        let rests = |face: FaceRef<'_>| {
            let normal = normal(face);
            matches!(face.surface(), Surface::Plane(_)) && normal.y < -0.1 && normal.z > 0.1
        };
        assert_eq!(world.body(body).faces().filter(|&face| rests(face)).count(), 1);
        // Run on, the plane that stays leans over the top: at the height 1.9 as far as y = 3.9.
        assert_holds(
            &world,
            body,
            true,
            &|face| if rests(face) { 0.0 } else { 2.0 },
            &[
                ([8.1, 3.0, 31.9], Some(false)),
                ([8.1, 4.0, 31.9], Some(true)),
                ([51.9, 3.0, 31.9], Some(false)),
                // Past its ends it ends nothing: there the image of the top goes on up to that of the cone.
                ([7.9, 3.0, 31.9], Some(true)),
                ([52.1, 3.0, 31.9], Some(true)),
                ([7.9, 3.0, 32.1], Some(false)),
            ],
        );
    }

    #[test]
    fn the_image_of_a_round_that_is_turned_inside_out_goes_on_over_no_other_one() {
        // A block with a pocket, rounds of radius 2 around its rim that meet in the corners, and a wall of 2.5 inside:
        // beside such a corner the image of the top alone holds the wall, although the two rounds are smooth to each
        // other at their common end on the top.
        let mut world = World::new();
        let block_of = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let pocket = block(&mut world, 2, Vec3::new(15.0, 15.0, 14.0), Vec3::new(25.0, 25.0, 30.0));
        let body = world
            .boolean(block_of, &[pocket], BoolOp::Subtract)
            .expect("a pocket")
            .bodies[0];
        let corners = [(15.0, 15.0), (25.0, 15.0), (25.0, 25.0), (15.0, 25.0)].map(|(x, y)| Vec3::new(x, y, 20.0));
        let rim = [0, 1, 2, 3].map(|i| edge(&world, body, corners[i], corners[(i + 1) % 4]));
        blended(&mut world, body, &rim, BlendSection::circular(Law::Constant(2.0)));
        assert_holds(
            &world,
            body,
            false,
            &|_| 2.5,
            &[
                ([13.6, 9.6, 17.4], Some(true)),
                ([13.6, 9.6, 17.6], Some(false)),
                ([9.6, 13.6, 17.4], Some(true)),
                // The images of the sides of the pocket meet in its corner.
                ([12.6, 12.6, 17.4], Some(false)),
                ([12.4, 12.4, 17.4], Some(true)),
                ([13.6, 20.0, 17.4], Some(false)),
            ],
        );
    }

    #[test]
    fn a_face_at_rest_ends_the_image_of_a_face_that_leans_out_over_it_up_to_the_plane_across_the_end_of_their_edge() {
        // A prism over a trapezoid whose back falls from (0, 20) to (20, 10), slanted towards the back by a half, with
        // a round of radius 2 at the edge along y in its bottom. The bottom stays and ends at the round in x = 2, in
        // (2, 19) at the back, which leans out: 0.8 over a place 0.2 up from their edge its image lies 0.14 below the
        // plane of the bottom.
        let mut world = World::new();
        let corners = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 20.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let sides = (0..4).map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1));
        let trapezoid = ProfileLoop {
            segments: sides.collect(),
            corners: corners.to_vec(),
        };
        let slanted = Vec3::new(0.0, 10.0, 20.0);
        let body = extruded_along(&mut world, 1, Frame::WORLD, &[trapezoid], slanted);
        let along = edge(&world, body, corners[0], corners[3]);
        blended(&mut world, body, &[along], BlendSection::circular(Law::Constant(2.0)));
        let thickness = |face: FaceRef<'_>| match face.surface() {
            Surface::Plane(_) if normal(face).z < -0.9 => 0.0,
            _ => 1.0,
        };
        let wall = wall_of(&world, body, true, &thickness);
        let away = Vec3::new(2.0, -1.0, 0.0).normalized().expect("not zero");
        let out = slanted.cross(away).normalized().expect("not parallel");
        let place = |along: f64| Vec3::new(2.0, 19.0, 0.0) + away * along + away.cross(out) * 0.2 + out * 0.8;
        assert!(out.y > 0.5 && (place(0.0).z + 0.144).abs() < 1e-3);
        assert_eq!(
            [-0.05, 0.05].map(|along| wall.holds(place(along))),
            [Some(true), Some(false)]
        );
    }

    #[test]
    fn a_face_at_rest_on_a_foot_that_stands_on_a_face_ends_its_image_only_beside_the_foot() {
        // A foot with a slanted side stands on a block, 30 long. The plane of that side, which rests, runs on below the
        // face the foot stands on: there the wall ends at it, but not past the ends of the foot.
        let mut world = World::new();
        let on = prism_at(
            &mut world,
            1,
            &[(0.0, 0.0), (80.0, 0.0), (80.0, 40.0), (0.0, 40.0)],
            0.0,
            80.0,
        );
        let foot = prism_at(&mut world, 2, &[(30.0, 40.0), (40.0, 40.0), (30.0, 50.0)], 20.0, 30.0);
        let body = world.boolean(on, &[foot], BoolOp::Unite).expect("one solid").bodies[0];
        let but_slanted = |face: FaceRef<'_>| {
            let normal = normal(face);
            if normal.x.min(normal.y) > 0.5 { 0.0 } else { 4.0 }
        };
        assert_holds(
            &world,
            body,
            false,
            &but_slanted,
            &[
                ([42.0, 36.5, 35.0], Some(true)),
                ([45.0, 36.5, 35.0], Some(false)),
                ([42.0, 35.5, 35.0], Some(true)),
                ([42.0, 36.5, 51.0], Some(false)),
                ([42.0, 36.5, 58.0], Some(false)),
                ([42.0, 36.5, 12.0], Some(false)),
                ([42.0, 35.5, 58.0], Some(true)),
            ],
        );
    }

    #[test]
    fn the_wall_ends_over_an_edge_below_a_face_across_that_goes_less_deep_than_the_image() {
        // A box with a pocket of 10 by 10 and 3 deep in its top, whose floor stays.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(40.0, 40.0, 20.0));
        let pocket = block(&mut world, 2, Vec3::new(15.0, 15.0, 17.0), Vec3::new(25.0, 25.0, 30.0));
        let body = world
            .boolean(body, &[pocket], BoolOp::Subtract)
            .expect("a pocket")
            .bodies[0];
        let is_floor = |face: FaceRef<'_>| normal(face).z > 0.5 && (face.space_box().max.z - 17.0).abs() < 1e-9;
        // At its share of the way of the image: whether the wall ends there over the edges of the top, by those at the
        // pocket and those around the box.
        let over_top = |thickness: f64, share: f64| {
            let wall = wall_of(&world, body, false, &|face| {
                if is_floor(face) { 0.0 } else { thickness }
            });
            let told = |at_pocket: bool| -> Vec<Option<bool>> {
                wall.ends(1)
                    .filter(|end| end.way.z < -0.5 && (end.foot.z - 20.0).abs() < 1e-9)
                    .filter(|end| (end.foot.dist(Vec3::new(20.0, 20.0, 20.0)) < 10.0) == at_pocket)
                    .map(|end| wall.ends_at(end.foot + end.way * share, end.out * 0.01))
                    .collect()
            };
            [told(true), told(false)]
        };
        let ends = vec![Some(true); 4];
        let goes_on = vec![Some(false); 4];
        // Below the floor nothing goes on from the image of the top, which lies deeper than the sides of the pocket go.
        assert_eq!(over_top(4.0, 0.9), [ends, goes_on.clone()]);
        // Beside the pocket itself nothing is held anyway, and an image above the floor ends beside it.
        assert_eq!(over_top(4.0, 0.5), [goes_on.clone(), goes_on.clone()]);
        assert_eq!(over_top(2.5, 0.9), [goes_on.clone(), goes_on]);
    }

    #[test]
    fn what_an_image_sweeps_ends_over_the_edges_at_which_it_does_not_go_on() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let open_top = |face: FaceRef<'_>| if normal(face).z > 0.5 { 0.0 } else { 2.0 };
        // Inside the box every edge is a closing one: four of the bottom and four of each side, at two places each, on
        // normals into the box as long as the wall is thick; the top, which stays, sweeps nothing.
        let wall = wall_of(&world, body, false, &open_top);
        let ends: Vec<End> = wall.ends(2).collect();
        assert_eq!(ends.len(), 5 * 4 * 2);
        for end in &ends {
            let to = end.foot + end.way * 0.999 - end.out * 0.1;
            assert!((end.way.length() - 2.0).abs() < 1e-12, "{:?}", end.way);
            assert!(
                Box3::new(Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0)).contains(to),
                "{to:?}"
            );
            assert_eq!(world.edge(end.edge).project(end.foot).1, 0.0);
        }
        // Outside it every edge opens, and the images go on beyond them.
        assert_eq!(wall_of(&world, body, true, &open_top).ends(2).count(), 0);
    }

    #[test]
    fn past_a_round_turned_inside_out_an_image_goes_on_up_to_the_face_behind_it() {
        // A round of radius 2 between the front and the left side, and walls of 3 inside.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let upright = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0));
        blended(&mut world, body, &[upright], BlendSection::circular(Law::Constant(2.0)));
        let is_front = |face: FaceRef<'_>| face.space_box().max.y < 1e-9;
        let is_left = |face: FaceRef<'_>| face.space_box().max.x < 1e-9;
        // Up to the plane of a front that rests. Over the round, before its axis, the image of the round itself passes.
        assert_holds(
            &world,
            body,
            false,
            &|face| if is_front(face) { 0.0 } else { 3.0 },
            &[
                ([2.5, 1.0, 5.0], Some(false)),
                ([2.5, 0.1, 5.0], Some(false)),
                ([1.0, 1.0, 5.0], Some(false)),
                ([3.5, 1.0, 5.0], Some(true)),
            ],
        );
        // Up to the image of a front that goes 1.
        assert_holds(
            &world,
            body,
            false,
            &|face| if is_front(face) { 1.0 } else { 3.0 },
            &[
                ([2.5, 1.5, 5.0], Some(false)),
                ([3.5, 0.5, 5.0], Some(false)),
                ([3.5, 1.5, 5.0], Some(true)),
            ],
        );
        // Between two faces that rest the round keeps what its image passes over before its axis.
        let rests = |face: FaceRef<'_>| is_front(face) || is_left(face);
        assert_holds(
            &world,
            body,
            false,
            &|face| if rests(face) { 0.0 } else { 3.0 },
            &[
                ([1.0, 1.0, 5.0], Some(false)),
                ([2.5, 1.0, 5.0], Some(true)),
                ([1.0, 2.5, 5.0], Some(true)),
            ],
        );
        // Over a round no smaller than the wall the image of the side ends, and that of the round goes on.
        assert_holds(
            &world,
            body,
            false,
            &|face| if is_front(face) { 0.0 } else { 1.5 },
            &[
                ([1.0, 2.5, 5.0], Some(false)),
                ([1.4, 1.9, 5.0], Some(false)),
                ([1.9, 1.6, 5.0], Some(true)),
            ],
        );
    }

    #[test]
    fn over_an_edge_without_a_side_the_images_go_on_into_each_other() {
        // Two walls that turn inwards by 3e-4 at (10, 10). The normals of the two part over the edge between them by
        // 6e-4 in 2, no more than an edge may be off, and by 1.5e-3 in 5, where the images part and are mitred.
        let turn = 3e-4;
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, 10.0 + 10.0 * turn),
            (10.0, 10.0),
            (0.0, 10.0),
        ];
        let body = prism_at(&mut world, 1, &corners, 0.0, 40.0);
        // `deep` under the edge, by the share `across` of the way from the normals of one wall to those of the other.
        let at = |deep: f64, across: f64| [10.0 + turn * deep * across, 10.0 - deep, 20.0];
        let points = [
            (at(1.5, -2.0), Some(false)),
            (at(1.5, 0.5), Some(false)),
            (at(1.5, 3.0), Some(false)),
            (at(2.5, 0.5), Some(true)),
        ];
        assert_holds(&world, body, false, &|_| 2.0, &points);
        assert_holds(&world, body, false, &|_| 5.0, &[(at(4.0, 0.5), Some(false))]);
    }

    #[test]
    fn over_a_smooth_edge_an_image_ends_from_the_centre_of_the_round_across_on() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 10.0));
        let upright = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0));
        blended(&mut world, body, &[upright], BlendSection::circular(Law::Constant(5.0)));
        // Five edges of the bottom and the top, four of every side, and of the four sides of the two smooth ones none
        // while the walls are thinner than the round is wide.
        let sharp = 2 * 5 + 5 * 4 - 4;
        assert_eq!(wall_of(&world, body, false, &|_| 2.0).ends(3).count(), sharp * 3);
        // Past its centre the image of the round is turned over, and those of the two sides beside it end there. Its
        // own goes on into theirs.
        let wall = wall_of(&world, body, false, &|_| 8.0);
        let ends: Vec<End> = wall.ends(3).collect();
        let over_round = |end: &&End| (end.foot.x - 5.0).abs() < 1e-9 && end.foot.y.abs() < 1e-9;
        assert_eq!(ends.len(), (sharp + 2) * 3);
        let beside: Vec<&End> = ends.iter().filter(over_round).filter(|end| end.from > 0.0).collect();
        assert_eq!(beside.len(), 3);
        assert!(
            beside
                .iter()
                .all(|end| (end.from - 5.0 / 8.0).abs() < 1e-9 && end.out.x < -0.9)
        );
        assert_eq!(ends.iter().filter(|end| end.from > 0.0).count(), 6);
    }
}
