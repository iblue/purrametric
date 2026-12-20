//! How a face lies in the plane it is triangulated in: its steps, and its chart in two forms.
//!
//! The step along a direction is the longest side the quality allows there: the chord whose sagitta is the chord of
//! the quality and whose ends' normals differ by its angle, but no shorter than the chord of the quality. A direction
//! along which the face is shorter than its step has none: a side along it may be as long as the face.
//!
//! The chart of true angles is the conformal chart of the surface, in which an angle is the angle on the surface:
//! shapes are judged in it. The chart of the steps is that chart with the direction of the longer step compressed by
//! the ratio of the steps, so that a circle in it is as long on the surface in each direction as the step there: the
//! Delaunay criterion is taken in it, and the triangulation runs in it. A direction without a step is compressed so
//! that the face is one step of the other direction long; where neither direction has a step (a plane), and where the
//! steps are equal (a sphere), the two forms are one.
//!
//! The conformal chart is that of the surface but within the height of a triangle from a pole ([`pole_zones`]) and
//! across a face narrower than the chord ([`least_lengths`]): everywhere else a triangle has in it the angles it has
//! on the surface. In the zone of a pole the shape of a triangle is not judged ([`Lay::is_at_a_pole`]).
//!
//! Along a direction in which the face closes around a period the chart repeats with the period, which is in the
//! plane the one the triangulation takes ([`Triangulation::rounded_period`]).

use std::cmp::Ordering;

use pm_geometric_algorithms::Triangulation;
use pm_geometry::{CHART_PIECES, Chart, ParameterScales, SingularityKind, Surface, SurfaceEval};
use pm_numerics::{
    Box2, Placement, Range, Vec2, asin, compare_exact, larger_exact, parameter_step, smaller_exact, sqrt,
};

use super::PERIOD_PIECES;
use crate::mesh::MeshQuality;

/// How much shorter the sides of a triangle with sides of one length are than a single side may be: such a triangle
/// deviates most at the centre of the circle through its corners, by 4/3 of what its sides do, so that its sides are
/// √(3/4) as long. Follows from the geometry.
const TRIANGLE_SIDE: f64 = 0.866_025_403_784_438_6;

/// The longest side the quality allows along a direction of normal curvature `curvature`, as a length along the
/// surface; none for a curvature of zero. Two bounds, the shorter of which holds:
///
/// - The chord: the arc whose chord lies the chord of the quality from it at its middle, 2·arccos(1 − chord·κ) / κ
///   (√(8·chord / κ) where the chord is small against the radius), times `by_chord` (1 for a side). Computed as
///   4·arcsin(√(chord·κ / 2)) / κ, the same angle, which keeps its digits where the chord is small against the
///   radius. No arc of a circle whose radius is at most the chord lies farther from its chord than that.
/// - The angle: the arc whose ends' normals differ by the angle of the quality, angle / κ, but no shorter than the
///   chord: a side no longer than the chord meets the angle anyway, so that a curvature at one place (a kink of a
///   guide, a radius below the chord) asks for no side shorter than the chord.
///
/// # Preconditions
/// `curvature` is not negative.
fn longest_side(curvature: f64, quality: MeshQuality, by_chord: f64) -> Option<f64> {
    // A curvature of zero has no step of its own; any positive one has.
    let curved = compare_exact(
        curvature,
        0.0,
        "a curvature that is not negative, whose step grows without bound as it goes to zero",
    ) == Ordering::Greater;
    if !curved {
        return None;
    }
    let radius = 1.0 / curvature;
    let (chord, angle) = (quality.chord(), quality.angle());
    let by_angle = larger_exact(
        radius * angle,
        chord,
        "the arc of the angle against the chord, below which no side needs to be; a tie changes nothing",
    );
    let within_radius = compare_exact(
        chord,
        radius,
        "the chord against the radius of curvature, at and beyond which every arc lies within the chord",
    ) == Ordering::Less;
    if !within_radius {
        return Some(by_angle);
    }
    Some(smaller_exact(
        by_chord * 4.0 * radius * asin(sqrt(chord / (2.0 * radius))),
        by_angle,
        "steps the quality allows, the shortest of which holds; a tie changes nothing",
    ))
}

/// The step along a direction of normal curvature `curvature` (see the module): none for a curvature of zero.
///
/// # Preconditions
/// `curvature` is not negative.
pub(crate) fn step_for(curvature: f64, quality: MeshQuality) -> Option<f64> {
    longest_side(curvature, quality, 1.0)
}

/// How much finer than its steps a lattice is laid. A triangle of the largest size the quality allows meets it or
/// misses it by what the steps leave out (terms of the order of the square of the angle a side spans, 4 % at a fifth
/// of a radian) and by rounding, and every triangle that misses is split. At 0.95 of the steps the triangles of a
/// lattice meet the quality with a tenth of the chord to spare. Depends on nothing else.
pub(crate) const LATTICE_MARGIN: f64 = 0.95;

/// The distance of the points of a lattice along a direction of normal curvature `curvature`: the side of the largest
/// triangle with sides of one length that meets the quality ([`TRIANGLE_SIDE`]), less the margin of a lattice
/// ([`LATTICE_MARGIN`]); none for a curvature of zero.
///
/// # Preconditions
/// `curvature` is not negative.
pub(crate) fn lattice_step_for(curvature: f64, quality: MeshQuality) -> Option<f64> {
    longest_side(curvature, quality, TRIANGLE_SIDE).map(|step| step * LATTICE_MARGIN)
}

/// The neighbourhood of a pole of a surface within which the chart of a face takes the lines around the pole longer
/// than they are: the places whose coordinate `across` the pole lies within `reach` of `at`, the value of the pole.
///
/// Invariant: `across` is 0 or 1, `reach` is positive. Established by [`pole_zones`].
#[derive(Clone, Copy, Debug, PartialEq)]
struct PoleZone {
    across: usize,
    at: f64,
    reach: f64,
    /// The least length of a unit step along the pole that the chart takes: that on the rim of the zone.
    least: f64,
}

/// The zones of the poles of `surface` in `region`: about each pole the circle of the radius `radius`, as far across
/// the pole as that length reaches in its parameter. The lines along the pole are as long on its rim as the radius
/// times the rate at which they grow with the distance from the pole, |S_uv| over the length of a unit step across
/// it. A pole across which the surface stands still as well has no zone: no circle about it is known.
///
/// # Preconditions
/// `region` is bounded and lies in the domain; `radius` is positive.
///
/// # Cost
/// One evaluation of the second derivatives per pole of the surface in the region; an allocation only where there is
/// one.
fn pole_zones(surface: &Surface, region: Box2, radius: f64) -> Vec<PoleZone> {
    let middle = (region.min + region.max) * 0.5;
    let mut zones = Vec::new();
    for pole in surface.poles() {
        if pole.kind != SingularityKind::Pole {
            continue;
        }
        // The lines along `along` contract where the other coordinate, `across`, is that of the pole.
        let along = pole.axis.index();
        let across = 1 - along;
        match Range::new(region.min.component(across), region.max.component(across)).holds(pole.at) {
            Placement::Before | Placement::Beyond => continue,
            Placement::Within => {}
        }
        let on_pole = middle.with_component(across, pole.at);
        let at = surface.derivatives(on_pole.x, on_pole.y, 2);
        let away = if across == 0 { at.at(1, 0) } else { at.at(0, 1) }.length();
        let Some(reach) = parameter_step(radius, away) else {
            continue;
        };
        zones.push(PoleZone {
            across,
            at: pole.at,
            reach,
            least: at.at(1, 1).length() * reach,
        });
    }
    zones
}

/// The least lengths of a unit step along u and along v that the chart of a face over `region` takes at `quality`,
/// with the zones `zones` of the poles in it ([`pole_zones`]).
///
/// Along either direction the length at which a parameter line across the region is as long as the chord of the
/// quality: a face narrower than the chord is below what the quality resolves, and a line that is a point keeps a
/// length in the chart. Along a pole, where that is more, the length on the rim of its zone: that circle about the
/// pole is as long in the chart as on the surface, and inside it the chart no longer shrinks, so that the triangles
/// fan into the pole instead of shrinking into it ring by ring. Everywhere else the chart keeps the lengths of the
/// surface.
///
/// # Preconditions
/// `region` is bounded with an extent in both directions.
fn least_lengths(region: Box2, quality: MeshQuality, zones: &[PoleZone]) -> Vec2 {
    let width = region.max - region.min;
    let mut least = Vec2::new(quality.chord() / width.x, quality.chord() / width.y);
    for zone in zones {
        let along = 1 - zone.across;
        least = least.with_component(
            along,
            larger_exact(
                least.component(along),
                zone.least,
                "least lengths of a unit step, the larger of which holds; a tie changes nothing",
            ),
        );
    }
    least
}

/// How a face lies in the plane it is triangulated in (see the module).
///
/// Invariant: `chart` is the chart of the steps over `region`, `factors` what it multiplies the chart of true angles
/// by along x and y; `periods` holds, per direction in which the face closes, the period in (u, v) and in the plane,
/// the latter as the triangulation takes it; `steps` are at most the extents of the face; `zones` are those of the
/// poles of the surface in `region` for which the chart was made. Established by [`Lay::new`].
///
/// # Cost
/// The chart: a few dozen nodes per axis.
#[derive(Clone, Debug)]
pub(crate) struct Lay {
    chart: Chart,
    factors: Vec2,
    region: Box2,
    periods: [Option<(f64, f64)>; 2],
    steps: [Option<f64>; 2],
    scales: ParameterScales,
    zones: Vec<PoleZone>,
}

impl Lay {
    /// The lay of a face on `surface` that covers `region` and closes along the directions `closes`, at `quality`.
    ///
    /// The steps are those of the largest normal curvatures along the parameter lines over the region
    /// ([`SurfaceEval::parameter_scales`]): exact where the parameter lines are lines of curvature (a cylinder, a
    /// cone, a sphere, a torus, an extrusion straight out of its plane), an estimate elsewhere, where the quality
    /// measured on every triangle is the judge. A step along a direction around which the surface closes is at most a
    /// quarter of the period ([`PERIOD_PIECES`]).
    ///
    /// The chart is the conformal one of the surface with the least lengths of [`least_lengths`] and the zones of its
    /// poles ([`pole_zones`]), fitted over the finest grid ([`CHART_PIECES`]): its nodes lie close enough that the
    /// chart bends little at any of them, and a side of the rim that is straight in (u, v) stays nearly straight in
    /// it. The radius of a zone is the height of the largest triangle with equal sides that the
    /// quality allows ([`TRIANGLE_SIDE`] of a step its sides, and as much of a side its height): the first ring of
    /// triangles around the pole lies on its rim, about six of them, and inside it lie only the triangles that meet
    /// at the pole. The step is that of the larger of the two normal curvatures along the parameter lines at the
    /// middle of the region: away from a pole, where the curvature of a cone grows without bound.
    ///
    /// # Preconditions
    /// As for [`SurfaceEval::parameter_scales`]; `region` is bounded with an extent in both directions and spans one
    /// period along a direction of `closes`, which the surface has.
    ///
    /// # Cost
    /// As [`SurfaceEval::parameter_scales`], [`SurfaceEval::conformal_chart`] and [`pole_zones`], and one evaluation
    /// of the second derivatives.
    pub(crate) fn new(surface: &Surface, region: Box2, quality: MeshQuality, closes: [bool; 2]) -> Lay {
        let scales = surface.parameter_scales(region);
        let ParameterScales { lengths, curvatures } = scales;
        let width = region.max - region.min;
        let extent = [width.x * lengths.x, width.y * lengths.y];
        let size = larger_exact(
            extent[0],
            extent[1],
            "lengths of the region along its two directions, the larger of which is its size; a tie changes nothing",
        );
        let (pu, pv) = surface.periods();
        let surface_periods = [pu, pv];
        let scale = [lengths.x, lengths.y];
        // The step of each direction: that of its curvature, around a period at most a quarter of it, and none where
        // the face is no longer than it.
        let curvature_along = [curvatures.x, curvatures.y];
        let step_along = |d: usize| {
            let quarter = surface_periods[d].map(|p| p * scale[d] / PERIOD_PIECES as f64);
            let step = match (step_for(curvature_along[d], quality), quarter) {
                (Some(step), Some(quarter)) => Some(smaller_exact(
                    step,
                    quarter,
                    "the step of the quality and a quarter of the period, the shorter of which holds; a tie changes \
                     nothing",
                )),
                (step, quarter) => step.or(quarter),
            };
            step.filter(|&step| {
                compare_exact(
                    step,
                    extent[d],
                    "a step against the extent of the face, which has none where it is no longer; at the bound either \
                     answer gives the same chart",
                ) == Ordering::Less
            })
        };
        let steps = [step_along(0), step_along(1)];
        let middle = (region.min + region.max) * 0.5;
        let curvature = surface.derivatives(middle.x, middle.y, 2).fundamental_forms().map_or(
            larger_exact(
                curvatures.x,
                curvatures.y,
                "curvatures along the parameter lines, the larger of which bounds the step; a tie changes nothing",
            ),
            |f| {
                larger_exact(
                    f.l.abs() / f.e,
                    f.n.abs() / f.g,
                    "curvatures along the parameter lines, the larger of which bounds the step; a tie changes nothing",
                )
            },
        );
        let at_middle = step_for(curvature, quality).map_or(size, |step| {
            smaller_exact(
                step,
                size,
                "a step and the size of the face, the shorter of which holds; a tie changes nothing",
            )
        });
        assert!(
            at_middle.is_finite()
                && compare_exact(at_middle, 0.0, "a step as computed, checked as the precondition")
                    == Ordering::Greater,
            "a region with an extent has a finite step, got {at_middle} over {region:?}"
        );
        // The direction of the longer step is compressed by the ratio of the steps; one without a step so that the
        // face is one step of the other long.
        let at_most_one = |factor: f64| {
            smaller_exact(
                factor,
                1.0,
                "a factor of compression against none; a tie changes nothing",
            )
        };
        let factors = match (steps[0], steps[1]) {
            (None, None) => Vec2::new(1.0, 1.0),
            // A face shorter along the direction without a step than one step of the other is left as it is.
            (Some(along_u), None) => Vec2::new(1.0, at_most_one(along_u / extent[1])),
            (None, Some(along_v)) => Vec2::new(at_most_one(along_v / extent[0]), 1.0),
            (Some(along_u), Some(along_v)) => {
                let shorter = smaller_exact(
                    along_u,
                    along_v,
                    "steps of the two directions, the shorter of which keeps its length in the chart; a tie changes \
                     nothing",
                );
                Vec2::new(shorter / along_u, shorter / along_v)
            }
        };
        let zones = pole_zones(surface, region, TRIANGLE_SIDE * TRIANGLE_SIDE * at_middle);
        let least = least_lengths(region, quality, &zones);
        let chart = surface
            .conformal_chart(region, least, [CHART_PIECES; 2])
            .stretched(factors);
        let across = chart.to_plane(region.max) - chart.to_plane(region.min);
        let in_uv = [width.x, width.y];
        let in_plane = [across.x, across.y];
        let periods = [0, 1].map(|d| closes[d].then(|| (in_uv[d], Triangulation::rounded_period(in_plane[d]))));
        Lay {
            chart,
            factors,
            region,
            periods,
            steps,
            scales,
            zones,
        }
    }

    /// The range of the face in the parameter plane.
    pub(crate) fn region(&self) -> Box2 {
        self.region
    }

    /// The lengths of a unit step and the curvatures along the parameter lines the lay was made with.
    pub(crate) fn scales(&self) -> ParameterScales {
        self.scales
    }

    /// The step along u and along v, in space; none along a direction in which the face is no longer than its step.
    pub(crate) fn steps(&self) -> [Option<f64>; 2] {
        self.steps
    }

    /// The periods in (u, v) along the directions in which the face closes.
    pub(crate) fn uv_periods(&self) -> [Option<f64>; 2] {
        self.periods.map(|p| p.map(|(in_uv, _)| in_uv))
    }

    /// The periods in the plane along the directions in which the face closes, as the triangulation takes them.
    pub(crate) fn plane_periods(&self) -> [Option<f64>; 2] {
        self.periods.map(|p| p.map(|(_, in_plane)| in_plane))
    }

    /// `uv` moved by the sheets `sheet` along the directions in which the face closes.
    pub(crate) fn on_sheet(&self, uv: Vec2, sheet: [i32; 2]) -> Vec2 {
        let by = |d: usize| self.periods[d].map_or(0.0, |(in_uv, _)| f64::from(sheet[d]) * in_uv);
        Vec2::new(uv.x + by(0), uv.y + by(1))
    }

    /// The point of the plane at `uv`, in the first period of every direction in which the face closes, and the sheet
    /// `uv` lies on: the periods by which it lies beyond that point.
    ///
    /// # Cost
    /// O(log nodes).
    pub(crate) fn place(&self, uv: Vec2) -> (Vec2, [i32; 2]) {
        let mut inner = uv;
        let mut sheet = [0, 0];
        for (d, on) in sheet.iter_mut().enumerate() {
            let Some((period, _)) = self.periods[d] else {
                continue;
            };
            let from = self.region.min.component(d);
            let x = uv.component(d);
            let mut k = ((x - from) / period).floor();
            let mut rest = x - k * period;
            // The quotient is rounded: the rest may miss the period by a rounding, on either side.
            let low = compare_exact(
                rest,
                from,
                "a coordinate against the start of its period, which holds it; at the bound either period serves",
            ) == Ordering::Less;
            let high = compare_exact(
                rest,
                from + period,
                "a coordinate against the end of its period, which the next one holds; at the bound either period \
                 serves",
            ) != Ordering::Less;
            if low {
                rest += period;
                k -= 1.0;
            } else if high {
                rest -= period;
                k += 1.0;
            }
            inner = inner.with_component(d, rest);
            *on = k as i32;
        }
        (self.chart.to_plane(inner), sheet)
    }

    /// The point of the plane at `uv`, on the sheet `uv` lies on.
    ///
    /// # Cost
    /// O(log nodes).
    pub(crate) fn to_plane(&self, uv: Vec2) -> Vec2 {
        let (q, sheet) = self.place(uv);
        let by = |d: usize| self.periods[d].map_or(0.0, |(_, in_plane)| f64::from(sheet[d]) * in_plane);
        Vec2::new(q.x + by(0), q.y + by(1))
    }

    /// The (u, v) of the point `q` of the plane, on the sheet `q` lies on: the inverse of [`Lay::to_plane`].
    ///
    /// # Cost
    /// O(log nodes).
    pub(crate) fn to_uv(&self, q: Vec2) -> Vec2 {
        let mut inner = q;
        let mut by = Vec2::ZERO;
        for d in 0..2 {
            let Some((in_uv, in_plane)) = self.periods[d] else {
                continue;
            };
            let x = q.component(d);
            let k = (x / in_plane).floor();
            inner = inner.with_component(d, x - k * in_plane);
            by = by.with_component(d, k * in_uv);
        }
        self.chart.to_uv(inner) + by
    }

    /// True if `uv`, in the first period of every direction in which the face closes, lies in the zone of a pole of
    /// the surface ([`pole_zones`]), where the chart takes the lines around the pole longer than they are and an angle
    /// in it is no angle on the surface.
    pub(crate) fn is_at_a_pole(&self, uv: Vec2) -> bool {
        self.zones.iter().any(|zone| {
            compare_exact(
                (uv.component(zone.across) - zone.at).abs(),
                zone.reach,
                "the distance of a place from a pole in its parameter against the reach of the zone of the pole, \
                 the bound of the zone as computed",
            ) == Ordering::Less
        })
    }

    /// The point `q` of the plane in the chart of true angles: the chart of the steps without the compression of the
    /// direction of the longer step.
    pub(crate) fn true_angles(&self, q: Vec2) -> Vec2 {
        Vec2::new(q.x / self.factors.x, q.y / self.factors.y)
    }

    /// The axis of the chart of true angles that the chart of the steps compresses (0 for x, 1 for y), and the least
    /// factor by which a triangle may be compressed along it before its shape is judged: the ratio of the shorter
    /// step to the longer, 0 where the direction has no step. None where the two charts are one.
    pub(crate) fn compressed(&self) -> Option<(usize, f64)> {
        let (axis, factor) = match compare_exact(
            self.factors.x,
            self.factors.y,
            "the factors of the two axes of one chart, equal exactly where it compresses neither",
        ) {
            Ordering::Equal => return None,
            Ordering::Less => (0, self.factors.x / self.factors.y),
            Ordering::Greater => (1, self.factors.y / self.factors.x),
        };
        Some((axis, if self.steps[axis].is_some() { factor } else { 0.0 }))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Cone, Cylinder, Frame, Plane, Sphere};
    use pm_numerics::Vec3;

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn the_step_is_the_arc_of_the_chord_or_of_the_angle_and_no_shorter_than_the_chord() {
        // A radius of 10 at a chord of 0.01: the arc whose chord lies 0.01 from it, close to √(8·chord·r) = 0.894,
        // is shorter than the arc of half a radian.
        let by_chord = step_for(0.1, MeshQuality::new(0.01, 0.5)).expect("curved");
        assert!((by_chord - 0.8945).abs() < 1e-3, "{by_chord}");
        let exact = 2.0 * 10.0 * pm_numerics::acos(1.0 - 0.001);
        assert!((by_chord - exact).abs() < 1e-12);
        // At an angle of 0.05 the angle bounds it: 0.05 · 10.
        assert_eq!(step_for(0.1, MeshQuality::new(0.01, 0.05)), Some(0.5));
        // A radius of 0.02, below the chord of 0.1: every arc lies within the chord of its chord, and no side needs to
        // be shorter than the chord, whatever the angle.
        assert_eq!(step_for(50.0, MeshQuality::new(0.1, 0.2)), Some(0.1));
        // A radius just above the chord: the arc of the angle is shorter than the chord and gives way to it.
        let near = step_for(1.0 / 0.15, MeshQuality::new(0.1, 0.2)).expect("curved");
        assert_eq!(near, 0.1);
        // No curvature, no step; and a curvature that is nearly none has a step of nearly the square root of
        // 8 · chord · radius, far longer than any face.
        assert_eq!(step_for(0.0, MeshQuality::new(0.01, 0.2)), None);
        let flat = step_for(1e-18, MeshQuality::new(0.01, 10.0)).expect("curved");
        assert!((flat / sqrt(8.0 * 0.01 * 1e18) - 1.0).abs() < 1e-9, "{flat}");
        // The sides of a lattice are shorter by √(3/4) where the chord bounds them, and by the margin.
        let lattice = lattice_step_for(0.1, MeshQuality::new(0.01, 0.5)).expect("curved");
        assert!((lattice - by_chord * TRIANGLE_SIDE * LATTICE_MARGIN).abs() < 1e-12);
        assert_eq!(
            lattice_step_for(0.1, MeshQuality::new(0.01, 0.05)),
            Some(0.5 * LATTICE_MARGIN)
        );
    }

    #[test]
    fn a_mantle_lies_in_a_plane_that_repeats_with_its_period() {
        // A cylinder of radius 2 from v = 0 to 3, closed around u: one step about the axis, none along it.
        let surface = Surface::Cylinder(Cylinder::new(frame(), 2.0));
        let region = Box2::new(Vec2::new(0.4, 0.0), Vec2::new(0.4 + TAU, 3.0));
        let quality = MeshQuality::new(0.01, 0.2);
        let lay = Lay::new(&surface, region, quality, [true, false]);
        assert_eq!(lay.region(), region);
        assert_eq!(lay.uv_periods(), [Some(TAU), None]);
        let period = lay.plane_periods()[0].expect("closed around u");
        assert_eq!(lay.plane_periods()[1], None);
        let [around, along] = lay.steps();
        assert!((around.expect("a step about the axis") - step_for(0.5, quality).expect("curved")).abs() < 1e-9);
        assert_eq!(along, None, "no step along the axis");
        // A point one period on lies one period on in the plane, on the next sheet, and comes back to its (u, v).
        // (A point exactly where the period begins lies on either of the two sheets that meet there.)
        for uv in [Vec2::new(0.5, 0.0), Vec2::new(1.7, 2.2), Vec2::new(6.0, 3.0)] {
            let (q, sheet) = lay.place(uv);
            assert_eq!(sheet, [0, 0]);
            assert!((lay.to_uv(q) - uv).length() < 1e-9);
            for turns in [-2, 1, 3] {
                let on = lay.on_sheet(uv, [turns, 0]);
                assert!((on.x - uv.x - f64::from(turns) * TAU).abs() < 1e-12 && on.y == uv.y);
                let (again, on_sheet) = lay.place(on);
                assert_eq!(on_sheet, [turns, 0]);
                assert!((again - q).length() < 1e-9);
                let far = lay.to_plane(on);
                assert!((far.x - q.x - f64::from(turns) * period).abs() < 1e-9 && (far.y - q.y).abs() < 1e-12);
                assert!((lay.to_uv(far) - on).length() < 1e-9);
            }
        }
        // The chart of the steps compresses the axis, along which the cylinder is straight, by any factor.
        assert_eq!(lay.compressed(), Some((1, 0.0)));
        // In the chart of true angles a length about the axis is the length along it: 0.5 rad are 1 at the radius 2.
        let t = |uv: Vec2| lay.true_angles(lay.place(uv).0);
        let about = (t(Vec2::new(1.5, 1.0)) - t(Vec2::new(1.0, 1.0))).length();
        let along = (t(Vec2::new(1.0, 2.0)) - t(Vec2::new(1.0, 1.0))).length();
        assert!((about / along - 1.0).abs() < 1e-6, "{about} against {along}");
    }

    #[test]
    fn a_plane_and_a_sphere_lie_in_one_chart_and_a_plane_has_no_steps() {
        let quality = MeshQuality::new(0.01, 0.2);
        let plane = Surface::Plane(Plane::new(frame()));
        let region = Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(4.0, 2.0));
        let flat = Lay::new(&plane, region, quality, [false, false]);
        assert_eq!(flat.steps(), [None, None]);
        assert_eq!(flat.compressed(), None);
        assert_eq!(flat.uv_periods(), [None, None]);
        let uv = Vec2::new(2.5, 0.75);
        assert!((flat.to_uv(flat.to_plane(uv)) - uv).length() < 1e-12);
        // A patch of a sphere of radius 3 has the step of its radius both ways and one chart.
        let sphere = Surface::Sphere(Sphere::new(frame(), 3.0));
        let patch = Box2::new(Vec2::new(0.2, -0.4), Vec2::new(1.6, 0.5));
        let round = Lay::new(&sphere, patch, quality, [false, false]);
        let step = step_for(1.0 / 3.0, quality).expect("curved");
        for d in 0..2 {
            assert!((round.steps()[d].expect("a step") - step).abs() < 1e-6);
        }
        assert_eq!(round.compressed(), None);
    }

    /// The largest and the smallest ratio of a distance in the chart of true angles of `lay` to the distance in space,
    /// over the sides of small triangles at `places` of `surface`.
    fn distortion(surface: &Surface, lay: &Lay, places: &[Vec2]) -> (f64, f64) {
        let small = 1e-4;
        let (mut most, mut fewest) = (0.0_f64, f64::INFINITY);
        for &uv in places {
            for step in [Vec2::new(small, 0.0), Vec2::new(0.0, small), Vec2::new(small, small)] {
                let in_space = surface
                    .eval(uv.x + step.x, uv.y + step.y)
                    .dist(surface.eval(uv.x, uv.y));
                let in_chart = (lay.true_angles(lay.to_plane(uv + step)) - lay.true_angles(lay.to_plane(uv))).length();
                most = most.max(in_chart / in_space);
                fewest = fewest.min(in_chart / in_space);
            }
        }
        (most, fewest)
    }

    #[test]
    fn a_face_away_from_a_pole_keeps_its_angles_in_the_chart_whatever_its_size() {
        let quality = MeshQuality::new(0.0625, 0.2);
        // A plane twice as long as wide, a quarter of a narrow cylinder a tenth of its step high, and a patch of a
        // sphere away from its poles that spans less than a step: each a region far smaller along one direction than
        // 2π steps. A distance in the chart is the distance in space times one factor, in every direction.
        let plane = Surface::Plane(Plane::new(frame()));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 5.0));
        let sphere = Surface::Sphere(Sphere::new(frame(), 12.7));
        let cases = [
            (&plane, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(92.0, 47.0))),
            (&cylinder, Box2::new(Vec2::new(0.3, 0.0), Vec2::new(1.9, 0.1))),
            (&sphere, Box2::new(Vec2::new(0.2, 1.0), Vec2::new(0.25, 1.2))),
        ];
        for (surface, region) in cases {
            let lay = Lay::new(surface, region, quality, [false, false]);
            let w = region.max - region.min;
            let places: Vec<Vec2> = [(0.1, 0.1), (0.5, 0.5), (0.9, 0.2), (0.3, 0.9)]
                .iter()
                .map(|&(a, b)| region.min + Vec2::new(a * w.x, b * w.y))
                .collect();
            for &uv in &places {
                let (most, fewest) = distortion(surface, &lay, &[uv]);
                // The chart is linear between its nodes with the mean of their slopes: an eighth at most.
                assert!(most / fewest < 1.13, "{surface} at {uv:?}: {most} against {fewest}");
            }
        }
    }

    #[test]
    fn near_a_pole_the_chart_takes_the_parallels_as_long_as_the_circle_of_its_zone() {
        let quality = MeshQuality::new(0.01, 0.2);
        let radius = 3.0;
        let sphere = Surface::Sphere(Sphere::new(frame(), radius));
        let pole = std::f64::consts::FRAC_PI_2;
        // A cap around the north pole, with a zone of the radius of one step: the least length along u is that of the
        // circle per radian, the step itself, whatever the width of the cap and however near to the pole it ends.
        let step = step_for(1.0 / radius, quality).expect("curved");
        for (width, from) in [(TAU / 4.0, 0.8), (TAU, 0.8), (1.0, pole - 0.5 * step / radius)] {
            let cap = Box2::new(Vec2::new(0.0, from), Vec2::new(width, pole));
            let zones = pole_zones(&sphere, cap, step);
            assert_eq!(zones.len(), 1);
            assert!((zones[0].reach - step / radius).abs() < 1e-12 && zones[0].across == 1);
            let least = least_lengths(cap, quality, &zones);
            assert!((least.x - step).abs() < 1e-12, "{} against {step}", least.x);
            assert!((least.y - quality.chord() / (pole - from)).abs() < 1e-15);
        }
        // About the apex of a cone the circle of that radius is shorter by the sine of its half angle.
        let half_angle = 0.4_f64;
        let cone = Cone::new(frame(), 1.0, half_angle);
        let apex = cone.poles()[0].at;
        let around = Box2::new(Vec2::new(0.0, apex), Vec2::new(2.0, apex + 1.0));
        let least = least_lengths(around, quality, &pole_zones(&Surface::Cone(cone), around, step));
        assert!(
            (least.x - step * pm_numerics::sin(half_angle)).abs() < 1e-12,
            "{} against {}",
            least.x,
            step * pm_numerics::sin(half_angle)
        );
        // Away from the poles only the chord across the region holds, and so on a surface without a pole.
        let band = Box2::new(Vec2::new(0.0, -0.4), Vec2::new(2.0, 0.6));
        let plane = Surface::Plane(Plane::new(frame()));
        for surface in [&sphere, &plane] {
            let zones = pole_zones(surface, band, step);
            assert!(zones.is_empty());
            let least = least_lengths(band, quality, &zones);
            assert_eq!(least, Vec2::new(quality.chord() / 2.0, quality.chord() / 1.0));
        }
        // In the chart of the cap a triangle two steps from the pole keeps its angles, and the pole lies at a finite
        // place.
        let cap = Box2::new(Vec2::new(0.0, 0.8), Vec2::new(TAU, pole));
        let lay = Lay::new(&sphere, cap, quality, [true, false]);
        let (most, fewest) = distortion(&sphere, &lay, &[Vec2::new(0.7, pole - 2.0 * step / radius)]);
        assert!(most / fewest < 1.13, "{most} against {fewest}");
        assert!(lay.to_plane(Vec2::new(0.7, pole)).y.is_finite());
        // A place is at the pole within three quarters of a step of it, whatever its angle around it.
        assert!(lay.is_at_a_pole(Vec2::new(3.0, pole)) && lay.is_at_a_pole(Vec2::new(0.2, pole - 0.7 * step / radius)));
        assert!(!lay.is_at_a_pole(Vec2::new(0.2, pole - 0.8 * step / radius)));
    }
}
