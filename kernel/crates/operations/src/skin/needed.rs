//! The part of the surface of a face that a skin needs its offset over ([`Needed`]), and the offset over it
//! ([`face_plan`]): an offset without a closed form is fitted, and costs what it covers.

use pm_geometric_algorithms::SearchRegion;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{PCurve, PCurveEval, Surface, SurfaceEval, covers_period, periods_from};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, MODEL_EXTENT, Vec2, compare_with_tolerance, larger_exact, part_bound,
};
use pm_topology::FaceId;

use super::kind::open_sine;
use super::moving::Moving;
use super::plan::FacePlan;
use super::{EDGE_PLACES, SkinError};

/// The region of the parameter plane of the base surface of a face that its offset is needed over, as the points of its
/// new edges and vertices are found: the box of the face, and every place and piece of a new edge held beyond it. The
/// box of all of them may hold places beyond the face that none of them reaches, where the surface may have a centre of
/// curvature closer than the distance (the continuation of a fill beyond its rim past a tight round of the rim); the
/// offset is needed over the parts, not over their box.
///
/// Invariant: `parts` is not empty, its first part is the box of the face, and `region` is the box of all parts.
/// Established by [`Needed::of`], kept by [`Needed::hold`] and [`Needed::hold_beside`].
///
/// # Cost
/// 32 bytes per part held beyond the box of the face: one per place of a vertex, up to two per piece of a sharp edge
/// ([`EDGE_PLACES`] pieces).
pub(super) struct Needed {
    /// The box of the face and of everything held.
    pub(super) region: Box2,
    /// The box of the face, then every place and piece held that does not lie in it.
    pub(super) parts: Vec<Box2>,
    /// The room beside that box, as a length on the surface: the longest distance by which the image of the face or
    /// of a face beyond one of its sharp edges moves a place of the edge ([`lever`](super::edge::lever)). A new sharp
    /// edge lies on the border of the box of the new loops, and the intersection that follows it needs both offsets on
    /// either side of it.
    pub(super) room: f64,
}

impl Needed {
    /// The region of a face before any point is found: its box.
    pub(super) fn of(moving: &Moving) -> Needed {
        Needed::over(moving.own)
    }

    /// The region `region` alone, without room.
    pub(super) fn over(region: Box2) -> Needed {
        Needed {
            region,
            parts: vec![region],
            room: 0.0,
        }
    }

    /// Adds the part `part` to what is held, unless it lies in the box of the face.
    fn add(&mut self, part: Box2) {
        self.region = self.region.union(&part);
        let face = self.parts[0];
        if !(face.contains(part.min) && face.contains(part.max)) {
            self.parts.push(part);
        }
    }

    /// Holds the place `uv`.
    pub(super) fn hold(&mut self, uv: Vec2) {
        self.add(Box2::from_point(uv));
    }

    /// Holds the new curve of a sharp edge on the face, as far as its points tell it. The new curve runs beside the
    /// image of the old one and leaves it as its points do: the curve `old` of the edge in the parameter plane of the
    /// base surface (carried by μ) over `range` is taken piece by piece between the places of the edge
    /// ([`EDGE_PLACES`]), each piece moved by how far the point at either of its ends lies from it (`feet`: per place
    /// (u, v) of the foot of its point on the base surface, none for a place without one). A piece without a point at
    /// either end is not held. `lever` is the longest distance by which the images of the two faces of the edge move
    /// a place of it, the room the edge needs beside it.
    ///
    /// # Cost
    /// Per piece the box of a curve in the parameter plane.
    pub(super) fn hold_beside(
        &mut self,
        old: &PCurve,
        range: (f64, f64),
        feet: impl Fn(usize) -> Option<Vec2>,
        lever: f64,
    ) {
        for k in 0..EDGE_PLACES {
            let ends = [k, k + 1].map(|place| (place, part_bound(range.0, range.1, EDGE_PLACES, place)));
            let piece = old.bounding_box(ends[0].1, ends[1].1);
            for (place, t) in ends {
                if let Some(foot) = feet(place) {
                    self.add(piece.translated(foot - old.eval(t)));
                }
            }
        }
        self.room = larger_exact(
            self.room,
            lever,
            "distances as given, the longest of which is the room beside the edges; a tie changes nothing",
        );
    }

    /// Doubles the room, at least to `lever`, as long as that is not beyond `lever` over the smallest sine between
    /// two offsets at which their crossing is determined ([`open_sine`]); false where it is, and the room stays. Below
    /// that sine no curve is followed.
    pub(super) fn widen(&mut self, lever: f64) -> bool {
        let wider = larger_exact(
            2.0 * self.room,
            lever,
            "rooms as given, of which the longer is taken; a tie is either",
        );
        match compare_with_tolerance(wider, lever / open_sine(LINEAR_RESOLUTION), LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => {
                self.room = wider;
                true
            }
            Comparison::Greater => false,
        }
    }

    /// The box of everything held, widened on `surface` by `room` and by the linear resolution, so that a point on
    /// the border of the box lies inside; in a direction in which that covers a period of the surface, one period.
    pub(super) fn widened(&self, surface: &Surface, room: f64) -> Box2 {
        self.widened_parts(surface, room).0
    }

    /// The box of [`Needed::widened`] with `room`, and the parts in it, each widened by the reach of the box without
    /// the room and with it: per part what of the place is needed and the room beside it. In a direction in which the
    /// box is one period of the surface, a part and its room are moved by the same whole periods for the room to begin
    /// in the box, and what of them lies beyond the end of the box by one period back to its start (a room over a
    /// period holds all of that direction); a part in another copy of the parameter plane (a place held beyond the
    /// seam of the face) is the same places of the surface in the box. A piece of room beyond the end that holds
    /// nothing of its part is dropped: nothing there is needed.
    ///
    /// # Cost
    /// The reach of the box twice; up to four pairs of boxes per part, one allocation.
    fn widened_parts(&self, surface: &Surface, room: f64) -> (Box2, Vec<(Box2, Box2)>) {
        let (min, max) = (self.region.min, self.region.max);
        let corners = [min, max, Vec2::new(min.x, max.y), Vec2::new(max.x, min.y)];
        let bare = surface.parameter_reach(corners, LINEAR_RESOLUTION);
        let reach = surface.parameter_reach(corners, room + LINEAR_RESOLUTION);
        let (mut lo, mut hi) = (min - reach, max + reach);
        // A box that covers a period of the surface holds every place of it that way: one period about the middle
        // of what is held. Beside a pole a step along it has no length, and the room there has no bound.
        let (period_u, period_v) = surface.periods();
        let mut wound = [None, None];
        for (axis, period) in [period_u, period_v].into_iter().enumerate() {
            if let Some(period) = period
                && covers_period(lo.component(axis), hi.component(axis), period)
            {
                let middle = (min.component(axis) + max.component(axis)) / 2.0;
                lo = lo.with_component(axis, middle - period / 2.0);
                hi = hi.with_component(axis, middle + period / 2.0);
                wound[axis] = Some(period);
            }
        }
        let window = Box2::new(lo, hi);
        let mut parts = Vec::with_capacity(self.parts.len());
        for part in &self.parts {
            let mut pieces = vec![(
                Box2::new(part.min - bare, part.max + bare),
                Box2::new(part.min - reach, part.max + reach),
            )];
            for (axis, period) in wound.into_iter().enumerate() {
                let Some(period) = period else {
                    continue;
                };
                let (start, end) = (lo.component(axis), hi.component(axis));
                let along = |piece: Box2, from: f64, to: f64| {
                    Box2::new(piece.min.with_component(axis, from), piece.max.with_component(axis, to))
                };
                let range = |piece: Box2| (piece.min.component(axis), piece.max.component(axis));
                let moved = |piece: Box2, by: f64| {
                    let (from, to) = range(piece);
                    along(piece, from + by, to + by)
                };
                pieces = pieces
                    .into_iter()
                    .flat_map(|(held, with_room)| {
                        let (from, to) = range(with_room);
                        if covers_period(from, to, period) {
                            let (held_from, held_to) = range(held);
                            if covers_period(held_from, held_to, period) {
                                return vec![(along(held, start, end), along(with_room, start, end))];
                            }
                            let by = periods_from(held_from, start, period) * period;
                            let all = along(with_room, start, end);
                            return vec![(moved(held, by), all), (moved(held, by - period), all)];
                        }
                        let by = periods_from(from, start, period) * period;
                        vec![
                            (moved(held, by), moved(with_room, by)),
                            (moved(held, by - period), moved(with_room, by - period)),
                        ]
                    })
                    .collect();
            }
            parts.extend(
                pieces
                    .into_iter()
                    .map(|(held, with_room)| (held.intersection(&window), with_room.intersection(&window)))
                    .filter(|(held, _)| !held.is_empty()),
            );
        }
        (window, parts)
    }
}

/// The image of the face `id` ([`FacePlan`]), the face `moving`: the offset of its base surface over what its new
/// edges and vertices need, part by part (`needed`: the box of the face and every place and piece held beyond it, not
/// the box of all of them), with the room beside each as far as the offset has it
/// ([`GeometricAlgorithmsSurface::offset_with_room`]). The region of the plan, in which its new edges are followed, is
/// the box of the parts.
///
/// A base surface the face does not lie on (an image onto another surface,
/// [`FaceImage::onto`](super::image::FaceImage::onto)) is regular only where that is proven
/// ([`Surface::is_proven_regular_over`]): over every part held, else the face fails, and with the room of a part where
/// it is proven over that as well. The surface of the face itself is regular where the face lies, by its creator, and
/// runs on as far as its domain does; so does its image under a similarity
/// ([`FaceImage::moved`](super::image::FaceImage::moved)), which has its shape.
///
/// # Errors
/// [`SkinError::SurfaceEnds`] where its base surface has no offset over a part held, or is not proven regular over
/// it.
pub(super) fn face_plan(id: FaceId, moving: &Moving, needed: &Needed) -> Result<FacePlan, SkinError> {
    let (_, parts) = needed.widened_parts(&moving.surface, needed.room);
    let (held, around): (Vec<Box2>, Vec<Box2>) = if moving.regular_as_own {
        // What of each part the surface has: beyond an end of the surface there is nothing to offset.
        let within = |region: Box2| moving.surface.domain(region).range;
        parts
            .iter()
            .map(|&(part, with_room)| (within(part), within(with_room)))
            .filter(|(part, _)| !part.is_empty())
            .unzip()
    } else {
        if !parts
            .iter()
            .all(|&(part, _)| moving.surface.is_proven_regular_over(part))
        {
            return Err(SkinError::SurfaceEnds(id));
        }
        parts
            .iter()
            .map(|&(part, with_room)| {
                let around = if moving.surface.is_proven_regular_over(with_room) {
                    with_room
                } else {
                    part
                };
                (part, around)
            })
            .unzip()
    };
    if held.is_empty() {
        return Err(SkinError::SurfaceEnds(id));
    }
    let (found, region) = moving
        .surface
        .offset_with_room(moving.signed, &held, &around)
        .map_err(|_| SkinError::SurfaceEnds(id))?;
    let region = region.translated(found.shift);
    Ok(FacePlan::over(moving, found, region))
}

/// The largest magnitude of a parameter without an end of an analytic surface (a length along a plane or an axis,
/// measured from the origin of its frame within the model space) that a search on its whole surface covers: twice the
/// extent of the model space, the distance across it.
const PARAMETER_REACH: f64 = 2.0 * MODEL_EXTENT;

/// The whole domain of the analytic surface `surface` within the model space: its domain, each parameter without an
/// end within ±[`PARAMETER_REACH`].
///
/// # Preconditions
/// `surface` is analytic.
pub(super) fn whole_domain(surface: &Surface) -> Box2 {
    assert!(
        surface.is_analytic(),
        "only an analytic surface is its surface wherever it has points"
    );
    let reach = Vec2::new(PARAMETER_REACH, PARAMETER_REACH);
    surface
        .domain(Box2::unbounded())
        .range
        .intersection(&Box2::new(-reach, reach))
}

/// Where the offsets `a` and `b` can meet: their regions, in the space where both have points; none where that is
/// empty.
pub(super) fn search_region(a: &FacePlan, b: &FacePlan) -> Option<SearchRegion> {
    let space = a
        .surface
        .bounding_box(a.region)
        .intersection(&b.surface.bounding_box(b.region));
    (!space.is_empty()).then(|| SearchRegion {
        uv_a: a.region,
        uv_b: b.region,
        space: space.expanded(LINEAR_RESOLUTION),
    })
}

#[cfg(test)]
mod tests {
    use pm_geometry::Frame;
    use pm_geometry::Plane;
    use pm_numerics::Vec3;
    use std::f64::consts::{PI, TAU};

    use super::*;

    #[test]
    fn the_room_of_a_face_covers_at_most_a_period_of_its_surface() {
        // A band of a sphere of radius 10 about its equator, with a room of 1 beside it: a tenth of a radian either
        // way, a little more along u at its rims, where the circles of latitude are shorter.
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            10.0,
        ));
        let held = |min: Vec2, max: Vec2| Needed::over(Box2::new(min, max));
        let band = held(Vec2::new(0.2, -0.3), Vec2::new(1.0, 0.3)).widened(&sphere, 1.0);
        assert!(
            (band.max.y - 0.4).abs() < 1e-4 && (band.min.y + 0.4).abs() < 1e-4,
            "{band:?}"
        );
        assert!(
            band.min.x < 0.1 && band.min.x > 0.05 && band.max.x > 1.1 && band.max.x < 1.15,
            "{band:?}"
        );
        // The general case told the room; a face up to a pole is the special one: a step along u has no length there,
        // the room along u has no bound, and the box is one turn about the middle of what was held.
        let cap = held(Vec2::new(0.2, 0.5), Vec2::new(1.0, std::f64::consts::FRAC_PI_2)).widened(&sphere, 1.0);
        assert!((cap.max.x - cap.min.x - TAU).abs() < 1e-12, "{cap:?}");
        assert!(((cap.min.x + cap.max.x) / 2.0 - 0.6).abs() < 1e-12, "{cap:?}");
        assert!((cap.min.y - 0.4).abs() < 1e-4, "{cap:?}");
        // A plane has no period: its room is the room.
        let flat = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let wide = held(Vec2::new(0.0, 0.0), Vec2::new(100.0, 1.0)).widened(&flat, 1.0);
        assert!(
            (wide.max.x - 101.0).abs() < 1e-4 && (wide.min.x + 1.0).abs() < 1e-4,
            "{wide:?}"
        );
    }

    #[test]
    fn the_room_of_a_face_doubles_up_to_the_lever_over_the_smallest_sine() {
        let lever = 3.0;
        let mut needed = Needed::over(Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)));
        // Without room the first step takes the lever.
        assert!(needed.widen(lever));
        assert_eq!(needed.room, lever);
        let mut steps = 0;
        while needed.widen(lever) {
            steps += 1;
            assert_eq!(needed.room, lever * f64::from(1 << steps));
        }
        // The next step would go beyond the bound, and the room stays.
        assert!(
            needed.room <= lever / open_sine(LINEAR_RESOLUTION)
                && 2.0 * needed.room > lever / open_sine(LINEAR_RESOLUTION)
        );
        let room = needed.room;
        assert!(!needed.widen(lever));
        assert_eq!(needed.room, room);
        // Nothing moves: no room is gained.
        let mut still = Needed::over(Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)));
        still.widen(0.0);
        assert_eq!(still.room, 0.0);
    }

    #[test]
    fn the_parts_of_a_face_lie_in_its_box_in_one_copy_of_the_parameter_plane() {
        // A band of a sphere of radius 10 about its equator, almost once around: with a room of 1 its box is one turn
        // about the middle of what is held.
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            10.0,
        ));
        let band = || Needed::over(Box2::new(Vec2::new(0.0, -0.3), Vec2::new(6.2, 0.3)));
        // The general case: every part and its room lie in the box, the part in its room, each widened as the box.
        let in_box = |needed: &Needed, part: Box2| {
            let (window, parts) = needed.widened_parts(&sphere, 1.0);
            for (held, with_room) in &parts {
                assert!(
                    window.contains(with_room.min) && window.contains(with_room.max),
                    "{with_room:?}"
                );
                assert!(
                    with_room.contains(held.min) && with_room.contains(held.max),
                    "{held:?} in {with_room:?}"
                );
            }
            let corners = needed.region.corners();
            let (bare, reach) = (
                sphere.parameter_reach(corners, LINEAR_RESOLUTION),
                sphere.parameter_reach(corners, 1.0 + LINEAR_RESOLUTION),
            );
            let widened = |by: Vec2| Box2::new(part.min - by, part.max + by);
            (window, parts, widened(bare), widened(reach))
        };
        let own = Box2::new(Vec2::new(0.0, -0.3), Vec2::new(6.2, 0.3));
        let (window, parts, held, _) = in_box(&band(), own);
        assert!(
            (window.min.x - (3.1 - PI)).abs() < 1e-12 && (window.max.x - (3.1 + PI)).abs() < 1e-12,
            "{window:?}"
        );
        // The room of the band covers the turn; the band itself does not, and stays where it is.
        assert_eq!(parts, vec![(held, window)]);
        // A place inside the band adds no part.
        let mut inside = band();
        inside.hold(Vec2::new(3.0, 0.0));
        assert_eq!(inside.parts.len(), 1);
        // A place in the copy a turn before the band lies a turn on, at 2π − 2, with its room.
        let mut below = band();
        let place = Vec2::new(-2.0, -0.5);
        below.hold(place);
        let (_, parts, held, with_room) = in_box(&below, Box2::from_point(place));
        let on = |b: Box2| b.translated(Vec2::new(TAU, 0.0));
        let near = |a: Box2, b: Box2| (a.min - b.min).length() < 1e-12 && (a.max - b.max).length() < 1e-12;
        assert!(
            parts
                .iter()
                .any(|&(part, room)| near(part, on(held)) && near(room, on(with_room))),
            "{parts:?}"
        );
        // The box moved with what is held, and the band is now split at its end: all of it is still held.
        let band_width: f64 = parts
            .iter()
            .filter(|(part, _)| part.min.y < -0.2)
            .map(|(part, _)| part.max.x - part.min.x)
            .sum();
        assert!((band_width - 6.2).abs() < 1e-5, "{parts:?}");
        // A piece of a new edge across the end of the box is split there, the piece beyond at its start, with the
        // room that goes with each.
        let mut beyond = band();
        let piece = Box2::new(Vec2::new(6.0, 0.4), Vec2::new(6.5, 0.5));
        beyond.add(piece);
        let (window, parts, held, with_room) = in_box(&beyond, piece);
        assert!(
            held.min.x < window.max.x && held.max.x > window.max.x,
            "{held:?} within {window:?}"
        );
        let of_piece: Vec<(Box2, Box2)> = parts.into_iter().filter(|(part, _)| part.min.y > 0.35).collect();
        assert_eq!(of_piece.len(), 2, "{of_piece:?}");
        assert_eq!((of_piece[0].0.min.x, of_piece[0].0.max.x), (held.min.x, window.max.x));
        assert_eq!(
            (of_piece[0].1.min.x, of_piece[0].1.max.x),
            (with_room.min.x, window.max.x)
        );
        assert_eq!((of_piece[1].0.min.x, of_piece[1].1.min.x), (window.min.x, window.min.x));
        assert!((of_piece[1].0.max.x - (held.max.x - TAU)).abs() < 1e-12, "{of_piece:?}");
        assert!(
            (of_piece[1].1.max.x - (with_room.max.x - TAU)).abs() < 1e-12,
            "{of_piece:?}"
        );
    }
}
