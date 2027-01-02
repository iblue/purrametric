//! The offset of a surface: the surface of the points S(u, v) + d · n(u, v), a distance d from a surface along its
//! normal, with the parameters of the surface. The surface a face lies on after it moved by a distance, e.g. the other
//! side of a sheet that gets a thickness.
//!
//! | Surface | Offset | A point of the surface at (u, v) lies at |
//! |---|---|---|
//! | any, by the distance 0 | the surface itself | (u, v) |
//! | plane | the plane moved along its normal | (u, v) |
//! | cylinder, sphere | the same about the same axis or centre, of the radius r + σ · d | (u, v) |
//! | torus | the same with the minor radius r + σ · d | (u, v); where the offset meets its axis, by whole turns of v next to 0 |
//! | cone | the cone of the same axis and half angle α, of the radius R + σ · d / cos α at its origin | (u, v − σ · d · tan α) |
//! | tube: the sweep of a circle about its path, in the plane across it | the tube of the radius r ± d about the same path ([`offset_tube`]) | (u, v) |
//! | offset surface on B at the distance e | the offset of B by e + d, by this table | (u, v) |
//! | every other that carries an offset surface ([`Surface::carries_offset`]) | the offset surface on it ([`pm_geometry::OffsetSurface`]) | (u, v) |
//! | every other | a fit of S + d · n over the region ([`pm_geometry::NurbsSurface::fit`]) | (u, v) |
//!
//! σ is the sign of the frame of the surface ([`pm_geometry::Frame::sigma`]): its normal is σ times the direction away
//! from the axis, the centre or the middle circle. The forms above the last are exact and only optimizations of the
//! fit, which every surface has. The fit has the periods of the surface: in a direction in which the region holds a
//! whole period it is closed with that period.
//!
//! A blend surface carries no offset surface. Its offset is the fit, except for a round, a circle of one radius
//! between two surfaces: its offset is the round of the changed radius between the offsets of its supports
//! ([`offset_round`]) when it covers the region and agrees with the displaced points. Where the section solve is
//! inconclusive or the new round departs from these points, the fit uses the radii of the original sections.
//!
//! **Where the offset is no surface.** Along a principal direction the offset is the surface scaled by 1 − d · k, k
//! the principal curvature (positive where the surface bends towards its normal): at d = 1 / k, a centre of curvature,
//! its points run together, and beyond it the offset is turned inside out. An offset is given only where every radius
//! of curvature on the side it moves to leaves, less the distance, a radius that is regular at the linear resolution
//! ([`Principal::radius_clears`]): the radius of a cylinder, a sphere or the tube of a torus offset inwards; an offset
//! surface where that is proven over every part of the region it is needed over
//! ([`pm_geometry::OffsetSurface::is_regular_over`]); and the principal radii of a fitted surface at every place the
//! fit takes a point. A round is asked for the radius of its balls; whether its band folds between its supports, where
//! the path of the centres bends more tightly than the new radius, depends on the part of the region that is used, and
//! asks the caller, as of every surface that can fold ([`pm_geometry::Surface::can_fold`]).
//!
//! **Over parts.** A region the offset is needed over may be given as parts ([`offset_over`]): what a face needs of
//! its offset is its own box and the places of its new edges and vertices, which may lie beyond it in a few places,
//! and the box of all of them can hold places beyond the face that no part reaches, where the surface may have a
//! centre of curvature closer than the distance. An offset surface is proven part by part; a closed form and a fit
//! are a surface over the box of the parts, a fit being one rectangle of the parameter plane.

use std::cell::Cell;
use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, BlendSurfaceError, Circle, Cone, CrossSection, Curve,
    CurveEval, Cylinder, DomainLimit, Law, NormalSide, NurbsSurface, OffsetSurface, Plane, Principal, Sphere, Surface,
    SurfaceEval, SurfaceSide, SweepSurface, Torus, Wave, covers_period, fit_breaks, periods_between,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, SolveError, Transform, Vec2, Vec3, classify, compare_exact,
    compare_parameters, larger_exact, part_bound, sin_cos, smaller_exact,
};

use crate::GeometricAlgorithmsBlendSurface;
use crate::create::{is_normal_ring, signum_of_unit};

/// Why a surface has no offset by a distance over a region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceOffsetError {
    /// The distance reaches a centre of curvature of the surface on the side it is offset to: there the offset is
    /// no surface. Also where an offset surface is not proven to stay short of every centre over the region.
    Focal,
    /// The surface, or its offset, ends within the region, for this reason.
    SurfaceEnds(DomainLimit),
    /// The offset cannot be fitted over the region to the required accuracy.
    NotConverged,
}

/// The offset of a surface by a distance ([`crate::GeometricAlgorithmsSurface::offset`]).
///
/// Invariant: `surface` at (u, v) + `shift` is the point of the base at (u, v) moved by the distance along the normal
/// of the base there, within `deviation`; the normal of `surface` there is that of the base. The normal of a round
/// (a blend surface offset as a round) is that of the envelope its data are the fit of, the radius of its exact cross
/// section. Established by [`crate::GeometricAlgorithmsSurface::offset`].
///
/// # Cost
/// The surface, cheap to clone, and 24 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceOffset {
    /// The offset surface.
    pub surface: Surface,
    /// What a point of the base at (u, v) is moved by in the parameter plane to lie at its place on the offset.
    pub shift: Vec2,
    /// How far the offset may lie from the exact one, in mm: 0 for a closed form, the deviation measured for a fit or
    /// a round.
    pub deviation: f64,
}

/// The radius r + `grow` of a cylinder, a sphere or the tube of a torus offset so that its radius grows by `grow`
/// (negative: towards the axis, the centre or the middle circle); the failure where it would not stay a surface.
fn offset_radius(radius: f64, grow: f64) -> Result<f64, SurfaceOffsetError> {
    let inwards = compare_exact(grow, 0.0, "a signed distance as given: its sign names the side") == Ordering::Less;
    if inwards && !Principal::radius_clears(radius, -grow) {
        return Err(SurfaceOffsetError::Focal);
    }
    Ok(radius + grow)
}

/// The offset of a torus over `region` ([`offset`]): the torus about the same middle circle whose tube has grown. Where
/// that meets its axis it ends at its poles and has no period across its tube any more: `region`, which a ring torus
/// may be given over in any copy of its parameters, moves by whole turns into the one about v = 0, over which the
/// offset lies.
///
/// # Errors
/// [`SurfaceOffsetError::Focal`] where the distance reaches the middle circle, or where a lemon (a middle circle of a
/// negative radius) no longer reaches across the axis.
fn offset_torus(torus: &Torus, distance: f64, region: Box2) -> Result<SurfaceOffset, SurfaceOffsetError> {
    let frame = torus.frame();
    let minor = offset_radius(torus.minor(), frame.sigma() * distance)?;
    if !Principal::radius_clears(minor, -torus.major()) {
        return Err(SurfaceOffsetError::Focal);
    }
    let offset = Torus::new(*frame, torus.major(), minor);
    let turns = if offset.is_spindle() {
        periods_between(region.center().y, 0.0, TAU)
    } else {
        0.0
    };
    Ok(SurfaceOffset {
        surface: Surface::Torus(offset),
        shift: Vec2::new(0.0, turns * TAU),
        deviation: 0.0,
    })
}

/// The offset of a cone ([`offset`]): the cone of the same axis and half angle through the points moved along its
/// normal. Where the radius at the origin of the frame would be negative, the frame is moved along the axis to the
/// apex of the offset, whose radius there is 0.
fn offset_cone(cone: &Cone, distance: f64) -> SurfaceOffset {
    let frame = cone.frame();
    let (s, c) = sin_cos(cone.half_angle());
    let along = frame.sigma() * distance;
    // A point moves by `along` · (cos α away from the axis, −sin α along it): on the cone of the radius R + along / cos α
    // at the origin it lies `along` · tan α lower along its generator.
    let radius = cone.radius() + along / c;
    let lower = -along * s / c;
    let negative = compare_exact(
        radius,
        0.0,
        "a radius as computed: negative where the apex lies above the origin",
    ) == Ordering::Less;
    if !negative {
        return SurfaceOffset {
            surface: Surface::Cone(Cone::new(*frame, radius, cone.half_angle())),
            shift: Vec2::new(0.0, lower),
            deviation: 0.0,
        };
    }
    // The apex of the offset lies at v = −radius / sin α of the cone about the old origin, that far times cos α along
    // the axis.
    let apex_v = -radius / s;
    let moved = frame.transformed(&Transform::from_translation(frame.z() * (apex_v * c)));
    SurfaceOffset {
        surface: Surface::Cone(Cone::new(moved, 0.0, cone.half_angle())),
        shift: Vec2::new(0.0, lower - apex_v),
        deviation: 0.0,
    }
}

/// See [`crate::GeometricAlgorithmsSurface::offset`].
pub(crate) fn offset(surface: &Surface, distance: f64, region: Box2) -> Result<SurfaceOffset, SurfaceOffsetError> {
    offset_over(surface, distance, &[region])
}

/// The box of the parts of a region.
///
/// # Preconditions
/// `parts` is not empty.
fn box_of(parts: &[Box2]) -> Box2 {
    let (first, rest) = parts.split_first().expect("a region has at least one part");
    rest.iter().fold(*first, |all, part| all.union(part))
}

/// The offset of `surface` by `distance` over the region made of `parts` (see the module): an offset surface proven
/// regular over each part, a closed form or a fit over the box of the parts. One part is the offset over that box
/// ([`crate::GeometricAlgorithmsSurface::offset`]).
///
/// # Preconditions
/// `distance` is finite; `parts` is not empty, and each part is bounded and not empty.
///
/// # Errors
/// As [`crate::GeometricAlgorithmsSurface::offset`]: [`SurfaceOffsetError::SurfaceEnds`] where the surface, or its
/// offset, is not defined and regular over a part; [`SurfaceOffsetError::Focal`] where the distance reaches a centre
/// of curvature in a part, or for a fit in the box; [`SurfaceOffsetError::NotConverged`] where a fit or a round does
/// not reach its accuracy.
///
/// # Cost
/// That of the offset over the box, but the proof of an offset surface per part: per span of the base within each.
pub(crate) fn offset_over(
    surface: &Surface,
    distance: f64,
    parts: &[Box2],
) -> Result<SurfaceOffset, SurfaceOffsetError> {
    assert!(
        distance.is_finite(),
        "a surface is offset by a finite distance, got {distance}"
    );
    let region = box_of(parts);
    let unmoved = |surface: Surface| SurfaceOffset {
        surface,
        shift: Vec2::ZERO,
        deviation: 0.0,
    };
    if compare_exact(distance, 0.0, "a distance as given: exactly zero offsets nothing") == Ordering::Equal {
        return Ok(unmoved(surface.clone()));
    }
    let general = || match offset_surface(surface, distance, parts)? {
        Some(exact) => Ok(unmoved(exact)),
        None => fitted_offset(surface, distance, region).map(SurfaceOffset::from_fit),
    };
    let found = match surface {
        Surface::Plane(plane) => {
            let by = Transform::from_translation(plane.normal(0.0, 0.0) * distance);
            unmoved(Surface::Plane(Plane::new(plane.frame().transformed(&by))))
        }
        Surface::Cylinder(cylinder) => {
            let frame = cylinder.frame();
            let radius = offset_radius(cylinder.radius(), frame.sigma() * distance)?;
            unmoved(Surface::Cylinder(Cylinder::new(*frame, radius)))
        }
        Surface::Sphere(sphere) => {
            let frame = sphere.frame();
            let radius = offset_radius(sphere.radius(), frame.sigma() * distance)?;
            unmoved(Surface::Sphere(Sphere::new(*frame, radius)))
        }
        Surface::Torus(torus) => offset_torus(torus, distance, region)?,
        Surface::Cone(cone) => offset_cone(cone, distance),
        // The points of an offset surface lie both distances from its base along the same normal.
        Surface::Offset(inner) => return offset_over(inner.base(), inner.distance() + distance, parts),
        Surface::Blend(blend) => match offset_round(surface, blend, distance, region)? {
            Some(round) => round,
            None => general()?,
        },
        Surface::Sweep(sweep) => match offset_tube(surface, sweep, distance, parts)? {
            Some(tube) => tube,
            None => general()?,
        },
        Surface::Nurbs(_) | Surface::Subd(_) | Surface::Extrusion(_) | Surface::Loft(_) | Surface::GuidedLoft(_) => {
            general()?
        }
    };
    // The offset of a closed form may end where the base does not: the apex of a cone moves along its axis.
    for part in parts {
        whole_over(&found.surface, part.translated(found.shift))?;
    }
    Ok(found)
}

/// The parts across the region, from one of its sides in v to the other, at whose ends the round of the changed radius
/// is measured against the moved points of its base ([`offset_round`]): 4, five places per place along the edge. Across
/// its edge a round is a circle, whose centre and radius three places tell; five also show a cross section turned
/// about the edge. Depends on nothing else.
const ROUND_PLACES: usize = 4;

/// The offset of a round as a round. A blend surface whose cross section is a circle of one radius r between two
/// support surfaces is the envelope of balls of that radius; moved by `distance` along its normal, it is the envelope
/// of the balls of the radius r ± `distance` about the same centres, and those are the balls that roll between the
/// supports moved by as much away from the centres or towards them: the round of that radius between the offsets of
/// its supports along the same edge (continued beyond the data of its curve as the base continues it), with the same
/// parameters, started at the cross section at the start of the edge from the contact points of the base. Such a
/// round touches the offsets of the supports as the base touches the supports.
///
/// **The normal of a round.** The normal of the envelope at a point is the radius of its cross section there, the
/// direction from the centre of its ball. The data of the base are a fit of the envelope within
/// [`pm_numerics::FIT_ACCURACY`], which bounds its points and not its derivatives: the normal of the fit turns from
/// the radius by the slope of the fit error, and over a distance of many radii that moves a point by more than two
/// fits differ. A point of the base is therefore moved along the radius of the exact cross section of the base
/// ([`GeometricAlgorithmsBlendSurface::section_at`]), the normal of the surface the base is the fit of.
///
/// **Measured.** The new round is a fit of its envelope within the same accuracy, so it lies off the moved points of
/// the base by the deviations of both fits. It is measured against them at the middle of every span of both along the
/// edge, at [`ROUND_PLACES`] parts across the region, and is the offset where it lies within the linear resolution of
/// them. If it departs further, its section solve is inconclusive or its extension lacks a section, fit the points
/// displaced on the original radii over the requested region.
///
/// **A scaled round.** The new round is defined in the space of the definition of the base, where its supports and its
/// edge lie, and placed as the base is. The radii and the distance are those of the world, and each goes into that
/// space as long as it is there ([`BlendSurface::length_in_definition`]); the new round is measured in the world.
///
/// # Returns
/// The rebuilt round or a fit along the radii, with the deviation measured. Nothing where the offset is the fit of any
/// surface: a chord, a radius that changes along the edge, a support that is a curve, or a round that runs out at an
/// end of its range ([`BlendStart::RunOuts`]), which has no cross section at an end to start the new round from.
///
/// # Errors
/// [`SurfaceOffsetError::SurfaceEnds`] at a geometric limit or missing section of the base.
/// [`SurfaceOffsetError::Focal`] where the distance reaches the centres of the balls or a centre of curvature
/// sampled during fitting. Propagates errors of either support offset and of [`fit_displaced`].
///
/// # Cost
/// A cross section of the base per knot of its fit over the region, for the contact points that bound the offsets of
/// the supports; the offsets of the two supports; the build of a blend surface over the edge and its extension to the
/// region; per span of either round over the region a cross section of the base and two evaluations per place
/// measured. A radial fit adds one section solve per new row and second derivatives per new sample.
fn offset_round(
    surface: &Surface,
    blend: &BlendSurface,
    distance: f64,
    region: Box2,
) -> Result<Option<SurfaceOffset>, SurfaceOffsetError> {
    let Some(radius) = blend.tube_radius() else {
        return Ok(None);
    };
    // The supports as the solver parametrizes them, the parameters of the contact points of the cross sections.
    let definition = blend.definition();
    let (BlendSupport::Surface(left, left_side), BlendSupport::Surface(right, right_side)) =
        (definition.left(), definition.right())
    else {
        return Ok(None);
    };
    if matches!(definition.start(), BlendStart::RunOuts(_)) {
        return Ok(None);
    }
    whole_over(surface, region)?;
    let no_section = |_| SurfaceOffsetError::SurfaceEnds(DomainLimit::NoSection);
    let (t0, t1) = blend.range();
    let (grow, first) = ball_growth(surface, blend, radius, distance, t0)?;
    let lifted = offset_radius(radius, grow)?;
    // Where the cross sections of the base touch each support, over the edge and the region: what the offset of the
    // support is needed over.
    let (lo, hi) = (
        smaller_exact(
            t0,
            region.min.x,
            "starts of ranges of the parameter of one edge, the outer of which bounds both",
        ),
        larger_exact(
            t1,
            region.max.x,
            "ends of ranges of the parameter of one edge, the outer of which bounds both",
        ),
    );
    let mut touched = [
        Box2::from_point(first.contacts[0].uv),
        Box2::from_point(first.contacts[1].uv),
    ];
    for u in blend.knots(lo, hi) {
        let section = blend.section_at(u).map_err(no_section)?;
        for (held, contact) in touched.iter_mut().zip(&section.contacts) {
            *held = held.union(&Box2::from_point(contact.uv));
        }
    }
    // Each support moved so that the ball of the new radius touches it: by the change of the radius, against the side
    // of its normal the centres lie on.
    let change = blend.length_in_definition(lifted - radius);
    let moved = |support: &Surface, side: NormalSide, touched: Box2| offset(support, -side.sign() * change, touched);
    let new_left = moved(left, *left_side, touched[0])?;
    let new_right = moved(right, *right_side, touched[1])?;
    let seeds = [
        first.contacts[0].uv + new_left.shift,
        first.contacts[1].uv + new_right.shift,
    ];
    let growth = RadialGrowth::new(blend, grow / radius);
    let fit = || growth.fit(surface, distance, region).map(Some);
    let round = match BlendSurface::new_continued(
        BlendSupport::Surface(new_left.surface, *left_side),
        BlendSupport::Surface(new_right.surface, *right_side),
        Arc::new(BlendSection::circular(Law::Constant(
            blend.length_in_definition(lifted),
        ))),
        blend.edge().clone(),
        (t0, t1),
        BlendStart::Section(t0, seeds),
        blend.continuation(),
    ) {
        Ok(round) => round.extended(region.min.x, region.max.x),
        Err(BlendSurfaceError::NoSection(stop)) if stop.rejection.is_some() => return fit(),
        Err(other) => return Err(no_section(other)),
    };
    let round = Surface::Blend(Arc::new(round))
        .similar(blend.placement())
        .expect("every blend surface has an image under every similarity");
    match whole_over(&round, region) {
        Ok(()) => {}
        Err(SurfaceOffsetError::SurfaceEnds(DomainLimit::NoSection)) => return fit(),
        Err(other) => return Err(other),
    }
    // Measured against the points of the base moved along the radius of its exact cross section, at the middle of
    // every span of either along the edge.
    let mut deviation = 0.0;
    for spans in [surface.spans(region).0, round.spans(region).0] {
        for span in spans.windows(2) {
            let u = (span[0] + span[1]) / 2.0;
            for k in 0..=ROUND_PLACES {
                let v = part_bound(region.min.y, region.max.y, ROUND_PLACES, k);
                let moved = surface.eval(u, v) + growth.at(u, v)?;
                deviation = larger_exact(
                    deviation,
                    round.eval(u, v).dist(moved),
                    "distances measured at places, the largest of which is the deviation; a tie changes nothing",
                );
            }
        }
    }
    match classify(deviation, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => Ok(Some(SurfaceOffset {
            surface: round,
            shift: Vec2::ZERO,
            deviation,
        })),
        Comparison::Greater => fit(),
    }
}

/// The offset of a tube as a tube. A circle about the path in the plane across it stays there wherever the motion
/// takes it, and every point of it moves across that plane, or along the circle where the motion turns about the path.
/// The normal of the surface is therefore the radius of the circle, and the offset is the sweep of the circle of the
/// changed radius by the same motion, with the same parameters. It is regular as long as every point of it moves
/// forward ([`SweepSurface::runs_forward_over`]): the radius stays below that of the bends of the path.
///
/// **Measured.** The circle may lie off the path and across it within the linear resolution ([`is_normal_ring`]), which
/// turns the radius from the normal. The tube is measured against the moved points of the base as a round is
/// ([`offset_round`]): at the middle of every span along the path, at [`ROUND_PLACES`] parts across.
///
/// # Returns
/// The tube with the deviation measured. Nothing where `sweep` is no tube, where the new one departs from the moved
/// points by more than the linear resolution, or where it is not proven regular over a part.
///
/// # Errors
/// [`SurfaceOffsetError::Focal`] where the distance reaches the path; [`SurfaceOffsetError::SurfaceEnds`] where the
/// base is not defined and regular over a part.
///
/// # Cost
/// O(1) where `sweep` is no tube; otherwise the proof that the tube runs forward per part, and per span of the base
/// along the path a normal and a point per place measured.
fn offset_tube(
    surface: &Surface,
    sweep: &SweepSurface,
    distance: f64,
    parts: &[Box2],
) -> Result<Option<SurfaceOffset>, SurfaceOffsetError> {
    let Curve::Circle(ring) = sweep.profile() else {
        return Ok(None);
    };
    if !sweep.motion().follows() || !is_normal_ring(ring, sweep.spine(), sweep.at(), LINEAR_RESOLUTION) {
        return Ok(None);
    }
    for &part in parts {
        whole_over(surface, part)?;
    }
    let region = box_of(parts);
    let outward = ring.eval(region.min.x) - ring.frame().origin();
    let along = signum_of_unit(surface.normal(region.min.x, sweep.at()).dot(outward));
    let ring = Circle::new(*ring.frame(), offset_radius(ring.radius(), along * distance)?);
    let tube = SweepSurface::along(Curve::Circle(ring), sweep.motion().clone());
    if !parts.iter().all(|&part| tube.runs_forward_over(part)) {
        return Ok(None);
    }
    let tube = Surface::Sweep(Arc::new(tube));
    let mut deviation = 0.0;
    for span in surface.spans(region).1.windows(2) {
        let v = (span[0] + span[1]) / 2.0;
        for k in 0..=ROUND_PLACES {
            let u = part_bound(region.min.x, region.max.x, ROUND_PLACES, k);
            let moved = surface.eval(u, v) + surface.normal(u, v) * distance;
            deviation = larger_exact(
                deviation,
                tube.eval(u, v).dist(moved),
                "distances measured at places, the largest of which is the deviation; a tie changes nothing",
            );
        }
    }
    Ok(match classify(deviation, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => Some(SurfaceOffset {
            surface: tube,
            shift: Vec2::ZERO,
            deviation,
        }),
        Comparison::Greater => None,
    })
}

/// Displacement of a round along the radii of its sections. The caller supplies the signed change divided
/// by the original radius. All places across one row share the two radius vectors in world coordinates.
struct RadialGrowth<'a> {
    blend: &'a BlendSurface,
    scale: f64,
    row: Cell<Option<(f64, Vec3, Vec3)>>,
}

impl<'a> RadialGrowth<'a> {
    fn new(blend: &'a BlendSurface, scale: f64) -> Self {
        Self {
            blend,
            scale,
            row: Cell::new(None),
        }
    }

    /// The displacement at (u, v). Solve for the section once per row of constant u.
    fn at(&self, u: f64, v: f64) -> Result<Vec3, SurfaceOffsetError> {
        let (x, y) = match self.row.get() {
            Some((last, x, y)) if compare_exact(last, u, "reuse only the identical sample row") == Ordering::Equal => {
                (x, y)
            }
            _ => {
                let section = self
                    .blend
                    .section_at(u)
                    .map_err(|_| SurfaceOffsetError::SurfaceEnds(DomainLimit::NoSection))?;
                let vector = |axis| self.blend.placement().apply_vector(axis);
                let (x, y) = (vector(section.x), vector(section.y));
                self.row.set(Some((u, x, y)));
                (x, y)
            }
        };
        let (sin_v, cos_v) = sin_cos(v);
        Ok((x * cos_v + y * sin_v) * self.scale)
    }

    /// Fit the displaced points of this round. The fit checks the principal curvatures at every sample.
    fn fit(&self, surface: &Surface, distance: f64, region: Box2) -> Result<SurfaceOffset, SurfaceOffsetError> {
        fit_displaced(surface, distance, region, |u, v, _| self.at(u, v)).map(SurfaceOffset::from_fit)
    }
}

/// What the radius `radius` of the balls of the blend surface `blend` (the surface `surface`, with a circle of one
/// radius for its cross section; [`BlendSurface::tube_radius`]) grows by in the world where the surface is offset by
/// `distance`, with the cross section at `u` it is read at, in the space of the definition: `distance` where the normal
/// of the surface points away from the centres of its balls, −`distance` where it points towards them. Read at the
/// shoulder point of that cross section: the radius vector there has the length of the radius, and the normal lies
/// along it.
///
/// # Errors
/// [`SurfaceOffsetError::SurfaceEnds`] where the surface has no cross section at `u`, or is not regular at its
/// shoulder point there.
///
/// # Cost
/// One cross section and one normal.
fn ball_growth(
    surface: &Surface,
    blend: &BlendSurface,
    radius: f64,
    distance: f64,
    u: f64,
) -> Result<(f64, CrossSection), SurfaceOffsetError> {
    let section = blend
        .section_at(u)
        .map_err(|_| SurfaceOffsetError::SurfaceEnds(DomainLimit::NoSection))?;
    let singular = SurfaceOffsetError::SurfaceEnds(DomainLimit::Singular);
    let away = blend.placement().apply_vector(section.x).normalized().ok_or(singular)?;
    match surface.normal(u, 0.0).side_within(away, radius, LINEAR_RESOLUTION) {
        Comparison::Greater => Ok((distance, section)),
        Comparison::Less => Ok((-distance, section)),
        Comparison::Within => Err(singular),
    }
}

/// See [`crate::GeometricAlgorithmsSurface::inverted_over`].
pub(crate) fn inverted_over(surface: &Surface, distance: f64, region: Box2) -> bool {
    let is_none = compare_exact(distance, 0.0, "a distance as given: exactly zero offsets nothing") == Ordering::Equal;
    !is_none
        && offset_reach(surface, NormalSide::of(distance), region)
            .is_some_and(|reach| !Principal::radius_clears(reach, distance.abs()))
}

/// See [`crate::GeometricAlgorithmsSurface::offset_reach`].
///
/// With σ the sign of the frame, the normal points away from the axis, the centre or the middle circle where σ is 1.
/// Towards it and away from it the first centre over the place (u, v) lies at the distance:
///
/// | Surface | Towards | Away |
/// |---|---|---|
/// | cylinder, sphere of the radius r | r | none |
/// | cone of the half angle α, of the radius ρ at v | ρ / cos α, on the axis | none |
/// | torus of the radii R, r | r, on the middle circle; on a lemon (R < 0) r + R / cos v, on the axis | −R / cos v − r, on the axis, where cos v < 0; else none |
/// | round of the radius r | r, the centre of the ball, or nearer | none, or not known |
pub(crate) fn offset_reach(surface: &Surface, side: NormalSide, region: Box2) -> Option<f64> {
    let leads_away = |sigma: f64| {
        compare_exact(
            sigma * side.sign(),
            0.0,
            "a product of two signs, 1 where the side leads away from the axis",
        ) == Ordering::Greater
    };
    match surface {
        Surface::Cylinder(cylinder) => (!leads_away(cylinder.frame().sigma())).then(|| cylinder.radius()),
        Surface::Sphere(sphere) => (!leads_away(sphere.frame().sigma())).then(|| sphere.radius()),
        Surface::Cone(cone) => {
            let (sin, cos) = sin_cos(cone.half_angle());
            (!leads_away(cone.frame().sigma())).then(|| (cone.radius() + region.max.y * sin) / cos)
        }
        Surface::Torus(torus) => {
            let (major, minor) = (torus.major(), torus.minor());
            // The larger the cosine of v, the farther the centre on the axis lies, towards it over a lemon and away
            // from it over the inner half of a ring.
            let cos = Wave::new(0.0, 1.0, 0.0).range(region.min.y, region.max.y).hi();
            let is_below = |a: f64| {
                compare_exact(
                    a,
                    0.0,
                    "a radius as given and a cosine as computed: at 0 the axis lies farther than any distance",
                ) == Ordering::Less
            };
            match leads_away(torus.frame().sigma()) {
                false if is_below(major) => Some(minor + major / cos),
                false => Some(minor),
                true => is_below(cos).then(|| -major / cos - minor),
            }
        }
        Surface::Blend(blend) => {
            let radius = blend.tube_radius()?;
            // A parameter at which the surface has a cross section by its definition.
            let at = match blend.definition().start() {
                BlendStart::Edge(_) => blend.range().0,
                BlendStart::Section(u, _) => *u,
                BlendStart::RunOuts(runs) => runs.start.at(),
            };
            // By how much the radius grows when the surface moves by its radius to the side: towards the centres it
            // shrinks.
            let (grow, _) = ball_growth(surface, blend, radius, side.sign() * radius, at).ok()?;
            (NormalSide::of(grow) == NormalSide::Negative).then_some(radius)
        }
        // A surface with centres that are known has an offset of its own type, and carries no offset surface.
        Surface::Offset(_)
        | Surface::Plane(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_) => None,
    }
}

/// How often the room around a region is halved in the search for the part of it a proven or fitted offset has
/// ([`with_part_of_room`]): three halvings find that part to an eighth of the room, at the cost of three more offsets
/// where the offset over all of the room fails.
const ROOM_HALVINGS: usize = 3;

/// See [`crate::GeometricAlgorithmsSurface::offset_with_room`].
pub(crate) fn offset_with_room(
    surface: &Surface,
    distance: f64,
    held: &[Box2],
    around: &[Box2],
) -> Result<(SurfaceOffset, Box2), SurfaceOffsetError> {
    assert_eq!(
        held.len(),
        around.len(),
        "every part of a region has its room around it"
    );
    for (part, room) in held.iter().zip(around) {
        assert!(
            room.contains(part.min) && room.contains(part.max),
            "the room around a part contains it, got {room:?} around {part:?}"
        );
    }
    if let Ok(found) = offset_over(surface, distance, around) {
        return Ok((found, box_of(around)));
    }
    let found = offset_over(surface, distance, held)?;
    let (held_box, around) = (box_of(held), around);
    // A closed form is a surface over all of its own domain, whatever region it was asked over; a proof or a fit
    // holds over the region it was made for.
    let has = match &found.surface {
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Sphere(_) | Surface::Torus(_) | Surface::Cone(_) => {
            let defined = found.surface.domain(box_of(around).translated(found.shift)).range;
            let part = defined.translated(-found.shift);
            if part.contains(held_box.min) && part.contains(held_box.max) {
                part
            } else {
                held_box
            }
        }
        Surface::Offset(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_) => return Ok(with_part_of_room(surface, distance, found, held, around)),
    };
    Ok((found, has))
}

/// The offset of `surface` by `distance` over the largest part of the room between the parts `held` and their rooms
/// `around` that it is found over: of the regions whose parts hold those of `held` and the same share s of the room
/// of each on every side, the one of the largest s in [0, 1) the halving of the room comes to in [`ROOM_HALVINGS`]
/// steps, between the offset over `held` (`found`) and none over `around`. Returns the offset and the box of the parts
/// of that region.
///
/// # Preconditions
/// `held` and `around` have the same length, each part of `around` contains that of `held`; `surface` has no offset
/// over `around`, and `found` is its offset over `held`.
///
/// # Cost
/// [`ROOM_HALVINGS`] times that of [`offset_over`]; one allocation, the parts.
fn with_part_of_room(
    surface: &Surface,
    distance: f64,
    found: SurfaceOffset,
    held: &[Box2],
    around: &[Box2],
) -> (SurfaceOffset, Box2) {
    let (mut has, mut with, mut without) = ((found, box_of(held)), 0.0, 1.0);
    let mut parts = held.to_vec();
    for _ in 0..ROOM_HALVINGS {
        let share = (with + without) / 2.0;
        for ((part, inner), outer) in parts.iter_mut().zip(held).zip(around) {
            *part = Box2::new(
                inner.min + (outer.min - inner.min) * share,
                inner.max + (outer.max - inner.max) * share,
            );
        }
        match offset_over(surface, distance, &parts) {
            Ok(found) => (has, with) = ((found, box_of(&parts)), share),
            Err(_) => without = share,
        }
    }
    has
}

/// The failure where `surface` is not defined and regular over the whole of `region`, with the reason of a side at
/// which it ends.
fn whole_over(surface: &Surface, region: Box2) -> Result<(), SurfaceOffsetError> {
    let domain = surface.domain(region);
    if domain.is_whole(region) {
        return Ok(());
    }
    let limit = SurfaceSide::ALL.into_iter().find_map(|side| domain.limit(side));
    Err(SurfaceOffsetError::SurfaceEnds(limit.unwrap_or(DomainLimit::Singular)))
}

/// The offset surface on `surface` at `distance` ([`OffsetSurface`]), exact, where the surface carries one
/// ([`Surface::carries_offset`]); nothing where it does not, and its offset is a fit.
///
/// # Preconditions
/// `distance` is finite and not 0; every part is bounded and not empty.
///
/// # Errors
/// [`SurfaceOffsetError::SurfaceEnds`] where the surface is not defined and regular over the whole of a part;
/// [`SurfaceOffsetError::Focal`] where the offset surface is not proven regular over a part
/// ([`OffsetSurface::is_regular_over`]): the distance reaches a centre of curvature, or comes too near to one for
/// the proof.
///
/// # Cost
/// That of the proof: per span of the surface in each part its second derivatives at a point and its enclosures once
/// where the distance is far below the radii of curvature.
fn offset_surface(surface: &Surface, distance: f64, parts: &[Box2]) -> Result<Option<Surface>, SurfaceOffsetError> {
    let Some(exact) = OffsetSurface::on(surface.clone(), distance) else {
        return Ok(None);
    };
    for &part in parts {
        whole_over(surface, part)?;
        if !exact.is_regular_over(part) {
            return Err(SurfaceOffsetError::Focal);
        }
    }
    Ok(Some(Surface::Offset(Arc::new(exact))))
}

/// The fit of the offset of `surface` by `distance` over `region`, with the parameters of the surface, and its
/// largest deviation measured: the general case of [`offset`], which every surface has. In a direction in which the
/// region holds a whole period of the surface the fit is closed with that period, like the surface.
///
/// # Preconditions
/// `region` is bounded and has a width in both directions.
///
/// # Errors
/// [`SurfaceOffsetError::SurfaceEnds`] where the surface is not defined and regular over the whole region;
/// [`SurfaceOffsetError::Focal`] where the distance reaches a centre of curvature at a place the fit takes a point
/// at; [`SurfaceOffsetError::NotConverged`] where the fit does not reach its accuracy.
///
/// # Cost
/// That of [`pm_geometry::NurbsSurface::fit`], with the second derivatives of the surface per place.
pub(crate) fn fitted_offset(
    surface: &Surface,
    distance: f64,
    region: Box2,
) -> Result<(NurbsSurface, f64), SurfaceOffsetError> {
    fit_displaced(surface, distance, region, |_, _, normal| Ok(normal * distance))
}

impl SurfaceOffset {
    /// A fit keeps the parameters of its base and records the deviation measured by the fitter.
    fn from_fit((surface, deviation): (NurbsSurface, f64)) -> Self {
        Self {
            surface: Surface::Nurbs(Arc::new(surface)),
            shift: Vec2::ZERO,
            deviation,
        }
    }
}

/// Fit the displaced points as in [`fitted_offset`]. The displacement of length `distance` at (u, v) can use
/// the exact section normal of the envelope in place of the derivative normal of the stored data.
fn fit_displaced(
    surface: &Surface,
    distance: f64,
    region: Box2,
    displacement: impl Fn(f64, f64, Vec3) -> Result<Vec3, SurfaceOffsetError>,
) -> Result<(NurbsSurface, f64), SurfaceOffsetError> {
    whole_over(surface, region)?;
    let failure = Cell::new(SurfaceOffsetError::NotConverged);
    let rows = match surface {
        Surface::Loft(loft) => Some(loft.second_derivatives_by_row()),
        _ => None,
    };
    let exact = |u: f64, v: f64| {
        let at = match &rows {
            Some(row) => row(u, v),
            None => surface.derivatives(u, v, 2),
        };
        let (Some(normal), Some(forms)) = (at.normal(), at.fundamental_forms()) else {
            return Err(SolveError::Singular);
        };
        if !forms.principal().clears(distance) {
            failure.set(SurfaceOffsetError::Focal);
            return Err(SolveError::Singular);
        }
        let shift = displacement(u, v, normal).map_err(|error| {
            failure.set(error);
            SolveError::Singular
        })?;
        Ok(at.at(0, 0) + shift)
    };
    // The offset has the parameters of the surface and so its periods: in a direction in which the region holds a
    // whole period of the surface, the offset is fitted over one period and closes over it as the surface does. That
    // period begins at 0, so that the period of the fit, the difference of its ends, is exactly that of the surface:
    // a curve that winds by a period of the surface closes on the offset as it does on the surface.
    let (period_u, period_v) = surface.periods();
    let fitted_over = |lo: f64, hi: f64, period: Option<f64>| match period {
        Some(period) if covers_period(lo, hi, period) => (0.0, period, true),
        _ => (lo, hi, false),
    };
    let (u0, u1, closed_u) = fitted_over(region.min.x, region.max.x, period_u);
    let (v0, v1, closed_v) = fitted_over(region.min.y, region.max.y, period_v);
    // A contact trace on a support can have no extent along one parameter.
    for (lo, hi) in [(u0, u1), (v0, v1)] {
        match compare_parameters(lo, hi) {
            Comparison::Less => {}
            Comparison::Within | Comparison::Greater => return Err(SurfaceOffsetError::NotConverged),
        }
    }
    let (us, vs) = surface.spans(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)));
    let along_v = |v, u| exact(u, v);
    let (u_breaks, u_omitted) = displaced_breaks(&us, v0, v1, exact);
    let (v_breaks, v_omitted) = displaced_breaks(&vs, u0, u1, along_v);
    let (fit, mut deviation) =
        NurbsSurface::fit(u_breaks, v_breaks, [closed_u, closed_v], exact).map_err(|_| failure.get())?;
    // Check the omitted rows and columns against the same displacement, including their mutual crossings.
    let mut verify = |u, v| {
        let (a, b) = (fit.eval(u, v), exact(u, v).map_err(|_| failure.get())?);
        if !a.coincides(b, pm_numerics::FIT_ACCURACY) {
            return Err(SurfaceOffsetError::NotConverged);
        }
        deviation = larger_exact(
            deviation,
            a.dist(b),
            "the largest of the sampled deviations, including omitted breaks",
        );
        Ok(())
    };
    for u in u_omitted {
        for &v in &vs {
            verify(u, v)?;
        }
    }
    for v in v_omitted {
        for &u in &us {
            verify(u, v)?;
        }
    }
    Ok((fit, deviation))
}

/// Breaks along one direction of a displaced Surface and the omitted breaks. At the ends of the requested
/// range a span narrower than the linear resolution in space joins its neighbour. An interior join of the
/// original Surface stays a break. A change of slope there can need two nearby knots
/// ([`transition_width`]). A failed sample retains the original break.
///
/// # Cost
/// Linear in the span count. At most three chords per terminal interval and fifteen samples
/// per interior break, two lists of break parameters.
fn displaced_breaks(
    spans: &[f64],
    lo: f64,
    hi: f64,
    exact: impl Fn(f64, f64) -> Result<Vec3, SolveError>,
) -> (Vec<f64>, Vec<f64>) {
    let ids = fit_breaks(spans, |i, j| {
        if i != 0 && j != spans.len() - 1 {
            return true;
        }
        [lo, (lo + hi) / 2.0, hi]
            .into_iter()
            .any(|t| match (exact(spans[i], t), exact(spans[j], t)) {
                (Ok(a), Ok(b)) => !a.coincides(b, LINEAR_RESOLUTION),
                _ => true,
            })
    });
    let omitted = ids
        .windows(2)
        .flat_map(|w| spans[w[0] + 1..w[1]].iter().copied())
        .collect();
    let mut breaks = Vec::with_capacity(ids.len());
    breaks.push(spans[0]);
    for window in ids.windows(3) {
        let (a, t, b) = (spans[window[0]], spans[window[1]], spans[window[2]]);
        if let Some(width) = transition_width(a, t, b, lo, hi, &exact) {
            breaks.extend([t - width, t, t + width]);
        } else {
            breaks.push(t);
        }
    }
    breaks.push(spans[spans.len() - 1]);
    (breaks, omitted)
}

/// The half width of a pair of flanking spans for a change of slope at t. Across a C1 join
/// the normal is continuous but its rate can jump. The symmetric second difference D(h)
/// then has a linear term h times the jump and a quadratic term from the two curvatures.
/// 4 D(h/2) − D(h) keeps the former and cancels the latter. Space the knots so the two
/// extrapolated tangents separate by the accuracy of the fit. This only seeds refinement.
/// The fit still checks the displacement over every new span. No extra knots where the
/// probe fails, the change is unresolved or the grid cannot separate the samples.
///
/// # Preconditions
/// a, t and b are successive breaks in ascending order. The other parameter spans lo to hi.
///
/// # Cost
/// Five evaluations at each end and at the middle of the transverse range. No allocation.
fn transition_width(
    a: f64,
    t: f64,
    b: f64,
    lo: f64,
    hi: f64,
    exact: &impl Fn(f64, f64) -> Result<Vec3, SolveError>,
) -> Option<f64> {
    use pm_numerics::{FIT_ACCURACY, parameter_resolution_at, parameter_step, sqrt};
    let span = smaller_exact(t - a, b - t, "the probe must fit in both adjacent spans");
    // The inner probe is the geometric mean of the span and the parameter resolution.
    let h = 2.0 * sqrt(span * parameter_resolution_at(t));
    if compare_parameters(h * 2.0, span) != Comparison::Less {
        return None;
    }
    let mut largest = 0.0;
    for v in [lo, (lo + hi) / 2.0, hi] {
        let middle = exact(t, v).ok()?;
        let second = |s| -> Option<Vec3> { Some((exact(t - s, v).ok()? - middle) + (exact(t + s, v).ok()? - middle)) };
        let departure = (second(h / 2.0)? * 4.0 - second(h)?).length();
        largest = larger_exact(
            largest,
            departure,
            "the largest sampled slope jump sets the refinement width",
        );
    }
    match classify(largest, FIT_ACCURACY) {
        Comparison::Less | Comparison::Within => None,
        Comparison::Greater => {
            let width = parameter_step(FIT_ACCURACY, largest / h)?;
            let step = width / (2 * pm_geometry::FIT_SAMPLES_PER_SPAN) as f64;
            // Each sample and the check between two samples need distinct parameters.
            (compare_parameters(t - step, t) == Comparison::Less && compare_parameters(t, t + step) == Comparison::Less)
                .then_some(width)
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{
        Circle, Curve, Ellipse2, Frame, LoftBlend, LoftSection, LoftSurface, PCurve, SectionMap, SurfaceCurve,
    };
    use pm_numerics::{FIT_ACCURACY, Range, Vec3, cos, part_bound, part_bounds, sin};

    use pm_geometry::test_support::blend_fixtures::{box_edge_as_data, chamfer, circular, rim_parts, seeds};
    use pm_geometry::test_support::{check_fourth_derivatives, check_surface_derivatives};

    use super::*;
    use crate::blend_build::tests::tubes_in_a_t;
    use crate::surface_test_support::{box_blend, growing_blend, rim_blend};

    /// The places per direction at which an offset is compared with the moved points of its surface.
    const PLACES: usize = 4;

    /// How far the normals of a fitted offset may turn from those of its surface, as 1 − cos: a fit within its
    /// accuracy over spans of about a millimetre turns its normal by about 10⁻⁶.
    const TURN: f64 = 1e-9;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.0, 0.6, 0.8), Vec3::X).expect("not parallel")
    }

    /// A region that lies in the domain of every analytic surface of these tests.
    fn region() -> Box2 {
        Box2::new(Vec2::new(0.2, -0.5), Vec2::new(1.4, 0.9))
    }

    /// The frame mirrored at a plane: left-handed, so that the normals of the surfaces about it point towards their
    /// axis, centre or middle circle.
    fn mirrored() -> Frame {
        let mirrored = frame().transformed(&Transform::from_reflection(Vec3::ZERO, Vec3::Y));
        assert!(mirrored.sigma() < 0.0, "a mirrored frame is left-handed");
        mirrored
    }

    /// The analytic surfaces about a right-handed and about a left-handed frame.
    fn surfaces() -> Vec<Surface> {
        [frame(), mirrored()]
            .into_iter()
            .flat_map(|frame| {
                [
                    Surface::Plane(Plane::new(frame)),
                    Surface::Cylinder(Cylinder::new(frame, 5.0)),
                    Surface::Sphere(Sphere::new(frame, 5.0)),
                    Surface::Torus(Torus::new(frame, 20.0, 5.0)),
                    Surface::Cone(Cone::new(frame, 5.0, 0.4)),
                ]
            })
            .collect()
    }

    /// Checks that `found` is the offset of `surface` by `distance` over `region`: at places of the region the point of
    /// the offset at the moved parameters is the point of the surface moved along its normal, within `close`, and the
    /// normals there agree.
    fn check(surface: &Surface, found: &SurfaceOffset, distance: f64, region: Box2, close: f64) {
        for i in 0..=PLACES {
            for j in 0..=PLACES {
                let u = part_bound(region.min.x, region.max.x, PLACES, i);
                let v = part_bound(region.min.y, region.max.y, PLACES, j);
                let normal = surface.normal(u, v);
                let exact = surface.eval(u, v) + normal * distance;
                let at = Vec2::new(u, v) + found.shift;
                let d = found.surface.eval(at.x, at.y).dist(exact);
                assert!(d < close, "{surface} by {distance}: {d:e} off at ({u}, {v})");
                let turn = 1.0 - found.surface.normal(at.x, at.y).dot(normal);
                assert!(
                    turn < TURN,
                    "{surface} by {distance}: the normal turns by {turn:e} at ({u}, {v})"
                );
            }
        }
    }

    #[test]
    fn the_analytic_surfaces_are_offset_in_closed_form_to_either_side() {
        for surface in surfaces() {
            for distance in [2.0, -1.5] {
                let found = offset(&surface, distance, region()).expect("no centre of curvature within reach");
                assert_eq!(found.deviation, 0.0, "{surface}");
                check(&surface, &found, distance, region(), 1e-12);
            }
        }
    }

    #[test]
    fn the_closed_forms_are_the_fit_within_its_accuracy() {
        // The special cases against the general one: the fit of S + d · n over the region, which every surface has.
        for surface in surfaces() {
            for distance in [2.0, -1.5] {
                let (fitted, deviation) = fitted_offset(&surface, distance, region()).expect("fits");
                assert!(deviation <= FIT_ACCURACY, "{surface}: {deviation:e}");
                let general = SurfaceOffset {
                    surface: Surface::Nurbs(Arc::new(fitted)),
                    shift: Vec2::ZERO,
                    deviation,
                };
                check(&surface, &general, distance, region(), 2.0 * FIT_ACCURACY);
            }
        }
    }

    #[test]
    fn a_fit_over_a_whole_period_closes_with_the_period_of_its_surface() {
        // The closed forms against the general case around the surface: over a region that holds more than a turn of a
        // cylinder, and more than a turn of a torus both ways, the fit closes with the periods of the surface, exactly,
        // and gives the offset at every place of the region, also beyond the first turn.
        let turn = TAU;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 5.0));
        let torus = Surface::Torus(Torus::new(frame(), 20.0, 5.0));
        let around = Box2::new(Vec2::new(0.2, -0.5), Vec2::new(0.2 + turn + 1.0, 0.9));
        let both = Box2::new(Vec2::new(-4.0, 1.5), Vec2::new(turn - 3.0, turn + 2.5));
        for (surface, region, periods) in [
            (&cylinder, around, (Some(turn), None)),
            (&torus, around, (Some(turn), None)),
            (&torus, both, (Some(turn), Some(turn))),
        ] {
            for distance in [2.0, -1.5] {
                let (fitted, deviation) = fitted_offset(surface, distance, region).expect("fits");
                assert!(deviation <= FIT_ACCURACY, "{surface}: {deviation:e}");
                assert_eq!(fitted.periods(), periods, "{surface} over {region:?}");
                let general = SurfaceOffset {
                    surface: Surface::Nurbs(Arc::new(fitted)),
                    shift: Vec2::ZERO,
                    deviation,
                };
                check(surface, &general, distance, region, 2.0 * FIT_ACCURACY);
            }
        }
        // Over less than a period the fit is open, as before.
        let (open, _) = fitted_offset(&cylinder, 2.0, region()).expect("fits");
        assert_eq!(open.periods(), (None, None));
    }

    #[test]
    fn a_slope_change_gets_room_on_both_sides_without_splitting_a_smooth_quadratic() {
        let spans = [-1., 0., 1.];
        let smooth = |u: f64, v| Ok(Vec3::new(u, v, u * u));
        assert_eq!(displaced_breaks(&spans, -1., 1., smooth).0, spans);
        // The middle row carries the largest jump in the first derivative, twice the amplitude.
        let amplitude = 5.;
        let bent = |u: f64, v: f64| Ok(Vec3::new(u, v, u * u + amplitude * (1. - v * v) * u.abs()));
        let (breaks, omitted) = displaced_breaks(&spans, -1., 1., bent);
        assert!(omitted.is_empty());
        let width = FIT_ACCURACY / (2. * amplitude);
        assert_eq!(breaks.len(), 5);
        for (&t, wanted) in breaks.iter().zip([-1., -width, 0., width, 1.]) {
            assert!(pm_numerics::same_parameter(t, wanted), "{breaks:?}");
        }
        let (fit, error) = NurbsSurface::fit(breaks, vec![-1., 1.], [false; 2], bent).expect("a regular graph");
        assert!(error <= FIT_ACCURACY);
        for u in [-width, 0., width] {
            assert!(fit.eval(u, 0.).coincides(bent(u, 0.).unwrap(), FIT_ACCURACY));
        }
    }

    #[test]
    fn the_fit_keeps_the_original_break_when_the_probe_or_the_new_spans_are_unresolved() {
        let spans = [-1., 0., 1.];
        let failed = |_: f64, _: f64| Err(SolveError::Singular);
        assert_eq!(displaced_breaks(&spans, 0., 1., failed).0, spans);
        let steep = |u: f64, v| Ok(Vec3::new(u, v, u.abs() / pm_numerics::PARAMETER_RESOLUTION));
        assert_eq!(displaced_breaks(&spans, 0., 1., steep).0, spans);
    }

    #[test]
    fn terminal_spans_are_compared_in_space_across_the_displaced_surface() {
        let d = LINEAR_RESOLUTION / 2.0;
        let spans = [-d, 0., 0.5, 0.5 + d, 1., 1. + d];
        let flat = |u, v| Ok(Vec3::new(u, v, 0.));
        let (kept, omitted) = displaced_breaks(&spans, 0., 1., flat);
        assert_eq!(kept, [-d, 0.5, 0.5 + d, 1. + d]);
        assert_eq!(omitted, [0., 1.]);
        // Four times the scale in the middle makes both end spans resolvable.
        let stretched = |u: f64, v: f64| flat(u * (1. + 12. * v * (1. - v)), v);
        assert_eq!(displaced_breaks(&spans, 0., 1., stretched).0, spans);
        let singular = |_, _| Err(SolveError::Singular);
        assert_eq!(displaced_breaks(&spans, 0., 1., singular).0, spans);
    }

    #[test]
    fn displacing_a_trim_just_across_a_knot_preserves_both_ends_and_the_original_knot_row() {
        let breaks = vec![-1., 0., 1., 2.];
        let (plane, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| Ok(Vec3::new(x, y, 0.))).unwrap();
        let d = LINEAR_RESOLUTION / 2.;
        let region = Box2::new(Vec2::new(-d, -d), Vec2::new(1. + d, 1. + d));
        let (fit, err) = fitted_offset(&Surface::Nurbs(Arc::new(plane)), 1., region).unwrap();
        assert_eq!(fit.spans(region), (vec![-d, 1. + d], vec![-d, 1. + d]));
        for x in [-d, 0., 1., 1. + d] {
            for y in [-d, 0., 1., 1. + d] {
                assert!(fit.eval(x, y).dist(Vec3::new(x, y, 1.)) <= FIT_ACCURACY);
            }
        }
        assert!(err <= FIT_ACCURACY);
    }

    #[test]
    fn a_nurbs_surface_without_a_pole_carries_its_offset() {
        // A saddle as a NURBS surface has no closed form: its offset is the offset surface on it, exact, with the
        // parameters of the saddle. The special case against the general one: the fit of the moved points.
        let breaks = vec![-1.0, 0.0, 1.0];
        let (saddle, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
            Ok(Vec3::new(4.0 * x, 4.0 * y, x * y))
        })
        .expect("fits");
        let saddle = Surface::Nurbs(Arc::new(saddle));
        let region = Box2::new(Vec2::new(-0.8, -0.6), Vec2::new(0.7, 0.9));
        for distance in [0.5, -0.5] {
            let found = offset(&saddle, distance, region).expect("far from its centres of curvature");
            assert!(matches!(found.surface, Surface::Offset(_)), "{}", found.surface);
            assert_eq!((found.shift, found.deviation), (Vec2::ZERO, 0.0));
            check(&saddle, &found, distance, region, 1e-12);
            let (fitted, deviation) = fitted_offset(&saddle, distance, region).expect("a fit of the moved points");
            assert!(deviation > 0.0 && deviation <= FIT_ACCURACY);
            for (u, v) in [(-0.7, -0.5), (0.0, 0.2), (0.6, 0.8)] {
                let d = found.surface.eval(u, v).dist(fitted.eval(u, v));
                assert!(d < 2.0 * FIT_ACCURACY, "{d:e} at ({u}, {v})");
            }
        }
    }

    /// The wall over a quarter of a circle of radius 2 drawn on a cylinder of radius 20 about z, 1 high along its
    /// normal, as a pad on a round face has it: a loft between the drawn curve and its image on the cylinder of radius
    /// 21, run on straight beyond both ends of the quarter.
    fn wall_drawn_on_a_cylinder() -> Surface {
        let section = |radius: f64| {
            let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
            // A circle of radius 2 in the developed cylinder of radius 20.
            let centre = Vec2::new(0.0, 45.0);
            let (drawn, start) =
                Ellipse2::from_conjugate_diameters(centre, Vec2::new(2.0 / 20.0, 0.0), Vec2::new(0.0, 2.0));
            let cylinder = Surface::Cylinder(Cylinder::new(frame, radius));
            let on = SurfaceCurve::new(cylinder, PCurve::Ellipse2(drawn));
            let map = SectionMap::Affine {
                t_start: start,
                t_end: start + std::f64::consts::FRAC_PI_2,
            };
            LoftSection::new(Curve::Surface(Arc::new(on)), map)
        };
        let loft = LoftSurface::new(vec![section(20.0), section(21.0)], LoftBlend::new(&[0.0, 1.0]));
        Surface::Loft(Arc::new(loft.straight_beyond(Range::new(0.0, 1.0))))
    }

    #[test]
    fn a_wall_over_a_curve_drawn_on_a_cylinder_carries_its_offset_beyond_its_ends() {
        let wall = wall_drawn_on_a_cylinder();
        let region = Box2::new(Vec2::new(-0.2, -0.6), Vec2::new(1.2, 1.6));
        for distance in [0.59, -0.59] {
            let found = offset(&wall, distance, region).expect("regular");
            // An exact one, not a fit: where the wall runs on straight its offset changes the speed of its parameter
            // at once, which no spline of simple knots follows but in spans of a millionth.
            assert!(matches!(found.surface, Surface::Offset(_)), "{}", found.surface);
            assert_eq!((found.shift, found.deviation), (Vec2::ZERO, 0.0));
            for u in [-0.19, -1e-7, 0.0, 0.4, 1.0, 1.0 + 1e-7, 1.19] {
                for v in [-0.5, 0.0, 0.7, 1.5] {
                    let exact = wall.eval(u, v) + wall.normal(u, v) * distance;
                    assert!(found.surface.eval(u, v).dist(exact) < 1e-12, "({u}, {v}) at {distance}");
                }
            }
        }
    }

    #[test]
    fn an_offset_by_no_distance_is_the_surface() {
        for surface in surfaces() {
            let found = offset(&surface, 0.0, region()).expect("the surface itself");
            assert_eq!(found.surface, surface);
            assert_eq!((found.shift, found.deviation), (Vec2::ZERO, 0.0));
        }
    }

    #[test]
    fn an_offset_ends_before_a_centre_of_curvature() {
        // Towards the axis of a cylinder of radius 5, the centre of a sphere and the middle circle of a torus the
        // offset is a surface as long as a radius is left; at the radius and beyond it there is none. Away from them
        // any distance goes.
        // About a left-handed frame the normal points to the axis, and the same holds with the sign turned.
        let curved = [frame(), mirrored()].into_iter().flat_map(|frame| {
            [
                (Surface::Cylinder(Cylinder::new(frame, 5.0)), frame.sigma()),
                (Surface::Sphere(Sphere::new(frame, 5.0)), frame.sigma()),
                (Surface::Torus(Torus::new(frame, 20.0, 5.0)), frame.sigma()),
            ]
        });
        for (surface, away) in curved {
            assert!(offset(&surface, -4.9 * away, region()).is_ok(), "{surface}");
            for distance in [-5.0 * away, -7.0 * away] {
                assert_eq!(
                    offset(&surface, distance, region()).err(),
                    Some(SurfaceOffsetError::Focal),
                    "{surface} by {distance}"
                );
                assert_eq!(
                    fitted_offset(&surface, distance, region()).err(),
                    Some(SurfaceOffsetError::Focal),
                    "{surface} by {distance}, fitted"
                );
            }
            assert!(offset(&surface, 100.0 * away, region()).is_ok(), "{surface}");
        }
    }

    #[test]
    fn the_offset_of_a_ring_past_its_axis_is_found_in_any_copy_of_its_parameters() {
        // A ring of radius 10 whose tube of radius 3 grows to 11: that meets the axis at v = ±acos(−10 / 11) = ±2.71,
        // and the outer part of it lies between. The lower side of the ring, v from 3.6 to 4.71 and whole turns of
        // that, has its offset from −2.68 to −1.57.
        let ring = Surface::Torus(Torus::new(frame(), 10.0, 3.0));
        let below = Box2::new(Vec2::new(0.2, 3.6), Vec2::new(1.1, 4.71));
        for turns in [-2.0, -1.0, 0.0, 1.0] {
            let region = below.translated(Vec2::new(0.0, turns * TAU));
            let found = offset(&ring, 8.0, region).expect("short of the pole");
            assert_eq!(found.shift, Vec2::new(0.0, -(turns + 1.0) * TAU));
            check(&ring, &found, 8.0, region, 1e-12);
            // Short of the axis the tube still closes, and the offset has the parameters of the ring.
            let short = offset(&ring, 6.0, region).expect("a ring");
            assert_eq!(short.shift, Vec2::ZERO);
            check(&ring, &short, 6.0, region, 1e-12);
        }
        // The side next to the axis has gone past it.
        let inner = Box2::new(Vec2::new(0.2, 2.5), Vec2::new(1.1, 3.6));
        let ends = SurfaceOffsetError::SurfaceEnds(DomainLimit::Pole);
        assert_eq!(offset(&ring, 8.0, inner).err(), Some(ends));
    }

    /// The sweep of `profile` along two turns of a helix of the radius 20 and the pitch 24 about z, which starts at
    /// (20, 0, 0) at the parameter 0 and ends at 1, by the screw about z.
    fn along_a_helix(profile: impl FnOnce(Frame) -> Curve) -> Surface {
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let helix = Curve::Surface(Arc::new(SurfaceCurve::helix(&axis, 20.0, 48.0, 2.0, false, 0.0)));
        let across = helix.derivative(0.0).normalized().expect("a helix has a tangent");
        let ring = Frame::new(helix.eval(0.0), across, Vec3::X).expect("not parallel");
        Surface::Sweep(Arc::new(SweepSurface::new(
            profile(ring),
            helix,
            Vec3::Z,
            0.0,
            pm_geometry::Twist::Rate(0.0),
        )))
    }

    #[test]
    fn a_tube_is_offset_as_the_tube_of_the_changed_radius() {
        let region = Box2::new(Vec2::ZERO, Vec2::new(TAU, 1.0));
        // The normal away from the path and, with the circle turned the other way, towards it.
        for turned in [1.0, -1.0] {
            let tube = along_a_helix(|ring| {
                let ring = Frame::new(ring.origin(), ring.z() * turned, ring.x()).expect("not parallel");
                Curve::Circle(Circle::new(ring, 3.0))
            });
            for distance in [2.0, -2.0] {
                let found = offset(&tube, distance, region).expect("short of the bends and of the path");
                let Surface::Sweep(sweep) = &found.surface else {
                    panic!("{} is no tube", found.surface);
                };
                let Curve::Circle(ring) = sweep.profile() else {
                    panic!("{} has no round profile", found.surface);
                };
                assert!((ring.radius() - 3.0 - turned * distance).abs() < 1e-12);
                assert!(found.deviation < 1e-9, "{:e}", found.deviation);
                check(&tube, &found, distance, region, 1e-9);
            }
            // The path, and the centres of its bends at 20.7.
            for distance in [-3.0, 18.0] {
                let found = offset(&tube, turned * distance, region);
                assert_eq!(found.expect_err("focal"), SurfaceOffsetError::Focal);
            }
        }
    }

    #[test]
    fn a_sweep_that_is_no_tube_carries_an_offset_surface() {
        // A circle beside the path, whose points the screw moves across the plane of the circle and along it.
        let beside = along_a_helix(|ring| {
            let frame = Frame::new(ring.origin() + Vec3::X * 2.0, ring.z(), ring.x()).expect("not parallel");
            Curve::Circle(Circle::new(frame, 3.0))
        });
        let region = Box2::new(Vec2::ZERO, Vec2::new(TAU, 1.0));
        let found = offset(&beside, 1.0, region).expect("short of the bends");
        assert!(matches!(found.surface, Surface::Offset(_)), "{}", found.surface);
        check(&beside, &found, 1.0, region, 1e-9);
    }

    #[test]
    fn a_chamfer_on_a_curved_rim_carries_its_offset_over_the_same_sections() {
        let (mantle, top, rim) = rim_parts();
        let start = BlendStart::Edge(seeds(&mantle, &top, &rim, 0.5));
        let bevel = BlendSurface::new(
            BlendSupport::Surface(mantle, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            chamfer(1.0, 0.5),
            rim,
            0.5,
            2.0,
            start,
        )
        .expect("a chamfer over the arc");
        let surface = Surface::Blend(Arc::new(bevel));
        assert!(surface.carries_offset());
        assert!(!rim_blend().carries_offset());
        // Strictly inside the fit, away from the knots where the third derivative can jump.
        let region = Box2::new(Vec2::new(0.6, -1.0), Vec2::new(1.9, 1.0));
        check_fourth_derivatives(&surface, 0.71, 0.4);
        for distance in [-0.25, 0.25] {
            let found = offset(&surface, distance, region).expect("a regular offset");
            assert!(matches!(found.surface, Surface::Offset(_)));
            assert_eq!(found.shift, Vec2::ZERO);
            assert_eq!(found.deviation, 0.0);
            check(&surface, &found, distance, region, LINEAR_RESOLUTION);
            check_surface_derivatives(&found.surface, 0.71, 0.4);
        }
    }

    #[test]
    fn a_round_is_offset_as_the_round_of_the_changed_radius() {
        // The round of radius 2 between the front plane y = 0 and the top plane z = 10, a blend surface: its balls have
        // their centres on the line y = 2, z = 8. Moved along its normal either way it is a blend surface again, whose
        // points lie at one distance from that line, 2 more or less the distance, and within the accuracy of a fit
        // at the moved points of the base.
        let round = box_blend();
        let region = Box2::new(Vec2::new(1.0, -0.7), Vec2::new(9.0, 0.7));
        let from_axis = |surface: &Surface, u: f64, v: f64| {
            let p = surface.eval(u, v);
            Vec3::new(0.0, p.y - 2.0, p.z - 8.0).length()
        };
        let mut radii = Vec::new();
        for distance in [0.5, -0.5] {
            let found = offset(&round, distance, region).expect("short of the centres of the balls");
            assert!(matches!(found.surface, Surface::Blend(_)), "{}", found.surface);
            assert!(found.deviation <= FIT_ACCURACY, "{}", found.deviation);
            assert_eq!(found.shift, Vec2::ZERO);
            check(&round, &found, distance, region, 2.0 * FIT_ACCURACY);
            let radius = from_axis(&found.surface, 5.0, 0.0);
            for (u, v) in [(1.0, -0.7), (3.0, 0.2), (9.0, 0.7)] {
                assert!((from_axis(&found.surface, u, v) - radius).abs() < 2.0 * FIT_ACCURACY);
            }
            radii.push(radius);
            // The special case against the general one: the fit of the moved points.
            let (fitted, _) = fitted_offset(&round, distance, region).expect("a fit of the moved points");
            for (u, v) in [(1.5, -0.6), (5.0, 0.0), (8.5, 0.6)] {
                let d = found.surface.eval(u, v).dist(fitted.eval(u, v));
                assert!(d < 2.0 * FIT_ACCURACY, "{d:e} at ({u}, {v})");
            }
        }
        // One way the radius grew by the distance, the other way it shrank.
        radii.sort_by(f64::total_cmp);
        assert!((radii[0] - 1.5).abs() < 2.0 * FIT_ACCURACY && (radii[1] - 2.5).abs() < 2.0 * FIT_ACCURACY);
    }

    #[test]
    fn a_round_along_a_continued_edge_is_offset_beyond_the_data_of_the_edge() {
        // The edge of the box as data over [0, 10], continued straight on; the round along it holds data over [−2, 12].
        // Its offset over [−1, 11] is the round along the same continued edge: without the continuation its cross
        // sections would end with the data of the edge, and the offset would be the fit.
        let (front, top, edge, continuation) = box_edge_as_data((-30.0, 40.0));
        let base = BlendSurface::new_continued(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(2.0)),
            edge.clone(),
            (0.0, 10.0),
            BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
            Some(continuation),
        )
        .expect("a cross section everywhere")
        .extended(-2.0, 12.0);
        let round = Surface::Blend(Arc::new(base));
        let region = Box2::new(Vec2::new(-1.0, -0.7), Vec2::new(11.0, 0.7));
        for distance in [0.5, -0.5] {
            let found = offset(&round, distance, region).expect("short of the centres of the balls");
            assert!(matches!(found.surface, Surface::Blend(_)), "{}", found.surface);
            check(&round, &found, distance, region, 2.0 * FIT_ACCURACY);
        }
    }

    #[test]
    fn a_round_along_a_curved_edge_is_offset_as_a_round() {
        // The round of radius 1 along the rim of a cylinder under its top plane, curved along its edge.
        let round = rim_blend();
        let region = Box2::new(Vec2::new(0.6, -0.6), Vec2::new(1.9, 0.6));
        for distance in [0.3, -0.3] {
            let found = offset(&round, distance, region).expect("short of the centres of the balls");
            assert!(matches!(found.surface, Surface::Blend(_)), "{}", found.surface);
            assert!(found.deviation <= FIT_ACCURACY, "{}", found.deviation);
            check(&round, &found, distance, region, 2.0 * FIT_ACCURACY);
        }
    }

    #[test]
    fn a_scaled_round_is_offset_as_the_round_of_the_changed_radius() {
        // The rounds of a straight and of a curved edge, scaled up after a reflection and scaled down: their offset by
        // a distance is the image of the offset of the round by that distance over the factor, and the centres of
        // their balls lie the factor times as far.
        let larger = Transform::from_reflection(Vec3::X, Vec3::X).then(&Transform::from_scale(2.5));
        for (round, region) in [
            (box_blend(), Box2::new(Vec2::new(1.0, -0.7), Vec2::new(9.0, 0.7))),
            (rim_blend(), Box2::new(Vec2::new(0.6, -0.6), Vec2::new(1.9, 0.6))),
        ] {
            // The side on which the centres lie, and how far.
            let reach = |surface: &Surface| {
                [NormalSide::Positive, NormalSide::Negative]
                    .into_iter()
                    .find_map(|side| Some((side, offset_reach(surface, side, region)?)))
                    .expect("a round of one radius")
            };
            let (side, centres) = reach(&round);
            for (t, s) in [(larger, 2.5), (Transform::from_scale(0.1), 0.1)] {
                let scaled = round.similar(&t).expect("the image of a round");
                // A reflection turns the normal against the image of the old one.
                let turned = if t.is_mirror() { -s } else { s };
                let (towards, far) = reach(&scaled);
                assert_eq!(towards == side, !t.is_mirror());
                assert!((far - s * centres).abs() < 1e-9, "{far} against {centres} times {s}");
                let by = |share: f64| towards.sign() * far * share;
                assert!(inverted_over(&scaled, by(1.1), region) && !inverted_over(&scaled, by(0.9), region));
                for distance in [0.3, -0.3] {
                    let own = offset(&round, distance, region).expect("short of the centres of the balls");
                    let found = offset(&scaled, turned * distance, region).expect("short of the centres of the balls");
                    assert!(matches!(found.surface, Surface::Blend(_)), "{}", found.surface);
                    let close = 2.0 * FIT_ACCURACY * s.max(1.0);
                    check(&scaled, &found, turned * distance, region, close);
                    for (u, v) in [(1.2, -0.5), (1.5, 0.0), (1.8, 0.6)] {
                        let d = found.surface.eval(u, v).dist(t.apply_point(own.surface.eval(u, v)));
                        assert!(d < close, "{d:e} at ({u}, {v})");
                    }
                }
            }
        }
    }

    #[test]
    fn fitting_a_round_moves_each_row_on_its_own_radii() {
        let round = rim_blend();
        let Surface::Blend(base) = &round else {
            unreachable!("the rim blend is procedural")
        };
        let region = Box2::new(Vec2::new(0.6, -0.6), Vec2::new(1.9, 0.6));
        let radius = base.section().constant_size().expect("a circular rim");
        for distance in [-0.3, 0.3] {
            let (grow, _) = ball_growth(&round, base, radius, distance, base.range().0).expect("a regular section");
            let growth = RadialGrowth::new(base, grow / radius);
            let fitted = growth.fit(&round, distance, region).expect("regular over the rim");
            let rebuilt = offset(&round, distance, region).expect("the supports admit a new round");
            assert!(matches!(rebuilt.surface, Surface::Blend(_)));
            assert!(fitted.deviation <= FIT_ACCURACY);
            for i in 0..=PLACES {
                let u = part_bound(region.min.x, region.max.x, PLACES, i);
                let section = base.section_at(u).expect("a section of the rim");
                for j in 0..=PLACES {
                    let v = part_bound(region.min.y, region.max.y, PLACES, j);
                    let p = fitted.surface.eval(u, v);
                    let (sin_v, cos_v) = sin_cos(v);
                    let moved = round.eval(u, v) + (section.x * cos_v + section.y * sin_v) * (grow / radius);
                    assert!(p.dist(moved) < 2.0 * FIT_ACCURACY);
                    assert!(p.dist(rebuilt.surface.eval(u, v)) < LINEAR_RESOLUTION);
                }
            }
            let trace = Box2::new(region.min, Vec2::new(region.max.x, region.min.y));
            assert_eq!(
                growth.fit(&round, distance, trace).err(),
                Some(SurfaceOffsetError::NotConverged)
            );
        }
    }

    #[test]
    fn a_round_is_offset_as_a_round_by_many_times_its_radius() {
        // The round of radius 1 along the rim of a cylinder of radius 5 under its top plane at height 3: its balls have
        // their centres on the circle of radius 4 about z at height 2. Moved by 30 away from them it is the round of
        // radius 31 about the same circle, whatever the normals of the fit of the base are off by over that distance:
        // its points lie on the radii of the exact cross sections of the base.
        let round = rim_blend();
        let Surface::Blend(base) = &round else {
            unreachable!("the rim blend is procedural")
        };
        let region = Box2::new(Vec2::new(0.6, -0.6), Vec2::new(1.9, 0.6));
        let from_centres = |p: Vec3| {
            let rho = Vec3::new(p.x, p.y, 0.0).length();
            Vec3::new(rho - 4.0, 0.0, p.z - 2.0).length()
        };
        let grown: Vec<SurfaceOffset> = [30.0, -30.0]
            .into_iter()
            .filter_map(|distance| offset(&round, distance, region).ok())
            .collect();
        // One way the radius grows; the other way the distance passes the centres of the balls.
        let [found] = grown.as_slice() else {
            panic!(
                "a round has an offset by many radii to one side only, got {}",
                grown.len()
            )
        };
        assert!(matches!(found.surface, Surface::Blend(_)), "{}", found.surface);
        assert!(found.deviation <= 2.0 * FIT_ACCURACY, "{}", found.deviation);
        for i in 0..=PLACES {
            for j in 0..=PLACES {
                let u = part_bound(region.min.x, region.max.x, PLACES, i);
                let v = part_bound(region.min.y, region.max.y, PLACES, j);
                let p = found.surface.eval(u, v);
                assert!(
                    (from_centres(p) - 31.0).abs() < 2.0 * FIT_ACCURACY,
                    "{p:?} at ({u}, {v})"
                );
                // On the radius of the exact cross section of the base through its point there.
                let section = base.section_at(u).expect("a cross section along the rim");
                let (sin_v, cos_v) = sin_cos(v);
                let on_radius = section.centre + (section.x * cos_v + section.y * sin_v) * 31.0;
                assert!(
                    p.dist(on_radius) < 2.0 * FIT_ACCURACY,
                    "{:e} at ({u}, {v})",
                    p.dist(on_radius)
                );
            }
        }
    }

    #[test]
    fn a_round_that_runs_out_is_offset_by_a_fit() {
        // The round between two tubes that touch at both ends of its edge: the supports are tangent there, and no
        // cross section at an end starts the round between their offsets. Its offset is the fit of every surface.
        let round = Surface::Blend(Arc::new(tubes_in_a_t(7.25, 10.0)));
        let region = Box2::new(Vec2::new(-1.0, -0.3), Vec2::new(1.0, 0.3));
        for distance in [0.5, -0.5] {
            let found = offset(&round, distance, region).expect("far from the centres of curvature");
            assert!(matches!(found.surface, Surface::Nurbs(_)), "{}", found.surface);
            check(&round, &found, distance, region, 2.0 * FIT_ACCURACY);
        }
    }

    #[test]
    fn a_round_whose_support_has_no_offset_has_none() {
        // The round of radius 1 at the foot of a post of radius 3 on the plane z = 0, its balls outside the post. Moved
        // by 4 away from the centres of its balls, its radius were 5 and the post, moved as far towards its axis, no
        // surface: the offset fails with the reason of the support, and no fit of the moved points stands in.
        let floor = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let post = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            3.0,
        ));
        let foot = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            3.0,
        ));
        let base = BlendSurface::new(
            BlendSupport::Surface(post.clone(), NormalSide::Positive),
            BlendSupport::Surface(floor.clone(), NormalSide::Positive),
            circular(Law::Constant(1.0)),
            foot.clone(),
            0.5,
            2.0,
            BlendStart::Edge(seeds(&post, &floor, &foot, 0.5)),
        )
        .expect("a cross section everywhere");
        let round = Surface::Blend(Arc::new(base));
        let region = Box2::new(Vec2::new(0.6, -0.6), Vec2::new(1.9, 0.6));
        let results = [4.0, -4.0].map(|distance| offset(&round, distance, region).map(|found| found.deviation));
        // One way the radius grows and the post has no offset; the other way the distance passes the centres.
        assert_eq!(results, [Err(SurfaceOffsetError::Focal); 2]);
        // By less than the radius of the post the round between the offsets is the offset.
        let grown: Vec<SurfaceOffset> = [2.0, -2.0]
            .into_iter()
            .filter_map(|distance| offset(&round, distance, region).ok())
            .collect();
        let [found] = grown.as_slice() else {
            panic!(
                "the round has an offset to the side its radius grows to only, got {}",
                grown.len()
            )
        };
        assert!(matches!(found.surface, Surface::Blend(_)), "{}", found.surface);
    }

    /// Whether the offset of `surface` by `distance` is regular and faces the same side at one of 25 by 25 places of
    /// `region`, its ends among them.
    fn is_left(surface: &Surface, distance: f64, region: Box2) -> bool {
        let places = || part_bounds(0.0, 1.0, 24);
        places().any(|s| {
            places().any(|t| {
                let at = region.min + Vec2::new((region.max - region.min).x * s, (region.max - region.min).y * t);
                let forms = surface.derivatives(at.x, at.y, 2).fundamental_forms();
                forms.expect("a regular place").principal().stretch(distance) > 0.0
            })
        })
    }

    #[test]
    fn an_offset_reaches_as_far_as_the_farthest_first_centre_of_a_place() {
        // By what the reach says, over boxes of each surface at which its centres lie differently: less leaves a place
        // of the box, more leaves none, and without a reach a place is left by any distance.
        let over = |v0: f64, v1: f64| Box2::new(Vec2::new(0.2, v0), Vec2::new(2.0, v1));
        for frame in [frame(), mirrored()] {
            let ring = Surface::Torus(Torus::new(frame, 20.0, 5.0));
            let apple = Surface::Torus(Torus::new(frame, 3.0, 5.0));
            let lemon = Surface::Torus(Torus::new(frame, -2.0, 4.0));
            let cone = Surface::Cone(Cone::new(frame, 5.0, 0.4));
            let cases = [
                (
                    Surface::Cylinder(Cylinder::new(frame, 5.0)),
                    over(-3.0, 8.0),
                    Some(5.0),
                    None,
                ),
                (
                    Surface::Sphere(Sphere::new(frame, 5.0)),
                    over(-0.4, 1.2),
                    Some(5.0),
                    None,
                ),
                (Surface::Plane(Plane::new(frame)), over(-3.0, 8.0), None, None),
                (
                    cone.clone(),
                    over(-2.0, 4.0),
                    Some((5.0 + 4.0 * sin(0.4)) / cos(0.4)),
                    None,
                ),
                (cone, over(-7.0, -6.0), Some((5.0 - 6.0 * sin(0.4)) / cos(0.4)), None),
                (ring.clone(), over(-1.0, 1.0), Some(5.0), None),
                (ring.clone(), over(2.0, 2.5), Some(5.0), Some(-20.0 / cos(2.0) - 5.0)),
                (ring.clone(), over(3.0, 3.5), Some(5.0), Some(-20.0 / cos(3.5) - 5.0)),
                (
                    ring.clone(),
                    over(2.0 + TAU, 3.0 + TAU),
                    Some(5.0),
                    Some(-20.0 / cos(2.0) - 5.0),
                ),
                (ring, over(1.0, 2.5), Some(5.0), None),
                (apple.clone(), over(1.8, 2.1), Some(5.0), Some(-3.0 / cos(1.8) - 5.0)),
                (apple, over(-0.5, 0.5), Some(5.0), None),
                (lemon.clone(), over(-0.5, 0.7), Some(2.0), None),
                (lemon.clone(), over(0.4, 0.9), Some(4.0 - 2.0 / cos(0.4)), None),
                (lemon, over(-0.9, -0.3), Some(4.0 - 2.0 / cos(0.3)), None),
            ];
            for (surface, region, towards, away) in cases {
                let inwards = NormalSide::of(-frame.sigma());
                let outwards = NormalSide::of(frame.sigma());
                for (side, expected) in [(inwards, towards), (outwards, away)] {
                    let told = offset_reach(&surface, side, region);
                    let is_close = match (told, expected) {
                        (Some(told), Some(expected)) => (told - expected).abs() < 1e-9,
                        (told, expected) => told == expected,
                    };
                    assert!(is_close, "{surface} to {side:?}: {told:?} instead of {expected:?}");
                    let by = |distance: f64| side.sign() * distance;
                    let Some(reach) = told else {
                        assert!(is_left(&surface, by(1e4), region), "{surface} to {side:?}");
                        assert!(!inverted_over(&surface, by(1e4), region));
                        continue;
                    };
                    assert!(is_left(&surface, by(0.999 * reach), region), "{surface} to {side:?}");
                    assert!(!is_left(&surface, by(1.001 * reach), region), "{surface} to {side:?}");
                    assert!(!inverted_over(&surface, by(0.999 * reach), region));
                    for distance in [reach, 1.001 * reach, 3.0 * reach] {
                        assert!(inverted_over(&surface, by(distance), region), "{surface} by {distance}");
                        assert!(
                            offset(&surface, by(distance), region).is_err(),
                            "{surface} by {distance}"
                        );
                    }
                }
                assert!(!inverted_over(&surface, 0.0, region));
            }
        }
    }

    #[test]
    fn a_round_is_inverted_by_a_distance_that_reaches_the_centres_of_its_balls() {
        // The round of radius 2 of the box and the one that runs out between two tubes (radius 10): towards the
        // centres of their balls by the radius or more, whichever way their normals point; a blend whose radius
        // changes is not asked.
        let region = Box2::new(Vec2::new(1.0, -0.7), Vec2::new(9.0, 0.7));
        let inverted = |round: &Surface, distance: f64| inverted_over(round, distance, region);
        for (round, radius) in [
            (box_blend(), 2.0),
            (Surface::Blend(Arc::new(tubes_in_a_t(7.25, 10.0))), 10.0),
        ] {
            let sides = [NormalSide::Positive, NormalSide::Negative];
            let reaches = sides.map(|side| offset_reach(&round, side, region));
            assert!(
                reaches == [Some(radius), None] || reaches == [None, Some(radius)],
                "{round}: to one side only, got {reaches:?}"
            );
            let inwards = if reaches[0].is_some() { 1.0 } else { -1.0 };
            assert!(inverted(&round, inwards * radius) && inverted(&round, inwards * (radius + 0.5)));
            assert!(!inverted(&round, inwards * (radius - 0.5)) && !inverted(&round, -inwards * (radius + 0.5)));
        }
        assert!(!inverted(&growing_blend(), 5.0) && !inverted(&growing_blend(), -5.0));
    }

    #[test]
    fn a_round_offset_to_the_centres_of_its_balls_has_no_offset() {
        // By more than its radius towards the centres of its balls, whichever way its normal points: no surface.
        // The other way any distance goes.
        let round = box_blend();
        let region = Box2::new(Vec2::new(1.0, -0.7), Vec2::new(9.0, 0.7));
        let results = [2.5, -2.5].map(|distance| offset(&round, distance, region).map(|found| found.deviation));
        assert!(
            matches!(
                results,
                [Err(SurfaceOffsetError::Focal), Ok(_)] | [Ok(_), Err(SurfaceOffsetError::Focal)]
            ),
            "{results:?}"
        );
    }

    #[test]
    fn a_blend_whose_radius_changes_is_offset_by_a_fit() {
        // The band of a radius that changes along the edge is not tangent to its balls between the contact points: no
        // round of one radius, and the offset is the fit of every surface.
        let growing = growing_blend();
        let region = Box2::new(Vec2::new(2.0, -0.5), Vec2::new(8.0, 0.5));
        let found = offset(&growing, 0.2, region).expect("far from the centres of curvature");
        assert!(matches!(found.surface, Surface::Nurbs(_)), "{}", found.surface);
        check(&growing, &found, 0.2, region, 2.0 * FIT_ACCURACY);
    }

    #[test]
    fn room_around_a_region_reaches_as_far_as_the_offset_does() {
        // The cone of radius 5 at its origin, towards its axis by 6: the apex of the offset lies between v = 0 and
        // v = 4. Over v in [4, 6] it has its offset; of the room around that, v in [−0.5, 7], it has what lies above
        // the apex.
        let cone = Surface::Cone(Cone::new(frame(), 5.0, 0.4));
        let held = Box2::new(Vec2::new(0.2, 4.0), Vec2::new(1.4, 6.0));
        let around = Box2::new(Vec2::new(0.0, -0.5), Vec2::new(1.6, 7.0));
        assert!(offset(&cone, -6.0, around).is_err());
        let (found, has) = offset_with_room(&cone, -6.0, &[held], &[around]).expect("above the apex");
        check(&cone, &found, -6.0, held, 1e-12);
        assert!(has.contains(held.min) && has.contains(held.max));
        assert_eq!(
            (has.min.x, has.max.x, has.max.y),
            (around.min.x, around.max.x, around.max.y)
        );
        assert!(has.min.y > around.min.y && has.min.y < held.min.y, "{has:?}");
        // The offset over the part it has is the same surface, and it is whole there.
        let again = offset(&cone, -6.0, has).expect("the offset is whole over what it has");
        assert_eq!(again, found);
        // Away from its axis the offset is a surface over all the room.
        let (found, has) = offset_with_room(&cone, 1.0, &[held], &[around]).expect("away from the axis");
        check(&cone, &found, 1.0, around, 1e-12);
        assert_eq!(has, around);
        // No offset over the region itself: none with room.
        let below = Box2::new(Vec2::new(0.2, -0.4), Vec2::new(1.4, 6.0));
        assert!(matches!(
            offset_with_room(&cone, -6.0, &[below], &[around]),
            Err(SurfaceOffsetError::SurfaceEnds(_))
        ));
    }

    #[test]
    fn a_proven_offset_has_the_part_of_its_room_it_is_proven_over() {
        // The graph z = x² / 2 as a NURBS surface: its radius of curvature is (1 + x²) to the power of 1.5, 1 at
        // x = 0, 2 near x = 0.77 and above 11 from x = 2. Towards its centres by 2 it has an offset over x in [2, 3],
        // and none over a region that holds x = 0.
        let breaks = vec![-1.0, 1.0, 4.0];
        let (bowl, _) = NurbsSurface::fit(breaks.clone(), vec![-1.0, 0.0, 1.0], [false; 2], |x, y| {
            Ok(Vec3::new(x, y, 0.5 * x * x))
        })
        .expect("fits");
        let bowl = Surface::Nurbs(Arc::new(bowl));
        // The side the centres of curvature lie on: the side its normal at the middle points to, or the other.
        let inwards = if bowl.normal(0.0, 0.0).z > 0.0 { 2.0 } else { -2.0 };
        let held = Box2::new(Vec2::new(2.0, -0.5), Vec2::new(3.0, 0.5));
        let around = Box2::new(Vec2::new(-0.5, -0.8), Vec2::new(3.5, 0.8));
        assert_eq!(offset(&bowl, inwards, around).err(), Some(SurfaceOffsetError::Focal));
        let (found, has) =
            offset_with_room(&bowl, inwards, &[held], &[around]).expect("far from the bottom of the bowl");
        // Of the room down to x = −0.5 it has what the halving comes to: half of it reaches x = 0.75, below the
        // centres; a quarter does not, and three eighths, down to x = 1.0625, do not either.
        let with_share = |share: f64| {
            Box2::new(
                held.min + (around.min - held.min) * share,
                held.max + (around.max - held.max) * share,
            )
        };
        assert_eq!(has, with_share(0.375));
        assert_eq!(has.min.x, 1.0625);
        assert_eq!(
            offset(&bowl, inwards, with_share(0.5)).err(),
            Some(SurfaceOffsetError::Focal)
        );
        // It is the offset over that part.
        assert_eq!(offset(&bowl, inwards, has).as_ref(), Ok(&found));
        check(&bowl, &found, inwards, has, 2.0 * FIT_ACCURACY);
        // To the other side there is no centre of curvature, and the offset has all the room.
        let (_, has) = offset_with_room(&bowl, -inwards, &[held], &[around]).expect("away from the centres");
        assert_eq!(has, around);
    }

    /// The graph z = x² / 2 over x and y in [−4, 4] as a NURBS surface, and the distance towards its centres of
    /// curvature: its radius of curvature along x is (1 + x²) to the power of 1.5, below 2 for |x| below about 0.77
    /// and above 11 from |x| = 2.
    fn wide_bowl() -> (Surface, f64) {
        let breaks = vec![-4.0, -2.0, 0.0, 2.0, 4.0];
        let (bowl, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
            Ok(Vec3::new(x, y, 0.5 * x * x))
        })
        .expect("fits");
        let bowl = Surface::Nurbs(Arc::new(bowl));
        let inwards = if bowl.normal(0.0, 0.0).z > 0.0 { 2.0 } else { -2.0 };
        (bowl, inwards)
    }

    #[test]
    fn an_offset_over_parts_is_proven_over_each_part_not_over_their_box() {
        // Towards its centres by 2 the bowl has an offset beside x = ±2.5 and none near its bottom, which the box of
        // the two parts holds.
        let (bowl, inwards) = wide_bowl();
        let left = Box2::new(Vec2::new(-3.0, -0.5), Vec2::new(-2.0, 0.5));
        let right = Box2::new(Vec2::new(2.0, -0.5), Vec2::new(3.0, 0.5));
        assert_eq!(
            offset(&bowl, inwards, left.union(&right)).err(),
            Some(SurfaceOffsetError::Focal)
        );
        let found = offset_over(&bowl, inwards, &[left, right]).expect("proven over each part");
        check(&bowl, &found, inwards, left, 2.0 * FIT_ACCURACY);
        check(&bowl, &found, inwards, right, 2.0 * FIT_ACCURACY);
        // A part that reaches the bottom has none.
        let bottom = Box2::new(Vec2::new(-0.5, -0.5), Vec2::new(0.5, 0.5));
        assert_eq!(
            offset_over(&bowl, inwards, &[left, bottom]).err(),
            Some(SurfaceOffsetError::Focal)
        );
        // The general case of one part is the offset over its box, and two parts in one box the same surface.
        assert_eq!(offset_over(&bowl, inwards, &[right]), offset(&bowl, inwards, right));
        let halves = right.split(0, 2.5);
        assert_eq!(
            offset_over(&bowl, inwards, &[halves.0, halves.1]),
            offset(&bowl, inwards, right)
        );
        // A fit is one rectangle: over the box of the parts, where the centres of curvature are.
        let cone = Surface::Cone(Cone::new(frame(), 5.0, 0.4));
        let (low, high) = (
            Box2::new(Vec2::new(0.2, -0.4), Vec2::new(1.4, 0.0)),
            Box2::new(Vec2::new(0.2, 4.0), Vec2::new(1.4, 6.0)),
        );
        assert!(offset_over(&cone, -6.0, &[high]).is_ok());
        assert!(matches!(
            offset_over(&cone, -6.0, &[low, high]),
            Err(SurfaceOffsetError::SurfaceEnds(_))
        ));
    }

    #[test]
    fn room_around_parts_is_taken_by_one_share_for_all() {
        // Each part has room towards the bottom of the bowl; the room is shared out the same for both, as far as the
        // offset is proven over every part with it: down to |x| = 1.0625, as for one part.
        let (bowl, inwards) = wide_bowl();
        let held = [
            Box2::new(Vec2::new(-3.0, -0.5), Vec2::new(-2.0, 0.5)),
            Box2::new(Vec2::new(2.0, -0.5), Vec2::new(3.0, 0.5)),
        ];
        let around = [
            Box2::new(Vec2::new(-3.5, -0.8), Vec2::new(0.5, 0.8)),
            Box2::new(Vec2::new(-0.5, -0.8), Vec2::new(3.5, 0.8)),
        ];
        let (found, has) = offset_with_room(&bowl, inwards, &held, &around).expect("far from the bottom");
        let with_share = |share: f64, k: usize| {
            Box2::new(
                held[k].min + (around[k].min - held[k].min) * share,
                held[k].max + (around[k].max - held[k].max) * share,
            )
        };
        assert_eq!(has, with_share(0.375, 0).union(&with_share(0.375, 1)));
        assert_eq!(
            offset_over(&bowl, inwards, &[with_share(0.375, 0), with_share(0.375, 1)]).as_ref(),
            Ok(&found)
        );
        // Each part alone takes the same share: the general case of the parts one by one.
        for k in 0..2 {
            let (_, alone) =
                offset_with_room(&bowl, inwards, &held[k..=k], &around[k..=k]).expect("far from the bottom");
            assert_eq!(alone, with_share(0.375, k));
        }
        // Away from the centres all the room is a surface.
        let (_, has) = offset_with_room(&bowl, -inwards, &held, &around).expect("away from the centres");
        assert_eq!(has, around[0].union(&around[1]));
    }

    #[test]
    fn a_cone_offset_beyond_its_apex_ends_there() {
        // A cone of radius 5 at its origin, towards its axis by 6: the apex of the offset lies above the origin, and a
        // region that reaches below it has no offset.
        let cone = Surface::Cone(Cone::new(frame(), 5.0, 0.4));
        let found = offset(&cone, -6.0, Box2::new(Vec2::new(0.2, 4.0), Vec2::new(1.4, 6.0))).expect("above the apex");
        check(
            &cone,
            &found,
            -6.0,
            Box2::new(Vec2::new(0.2, 4.0), Vec2::new(1.4, 6.0)),
            1e-12,
        );
        assert!(matches!(
            offset(&cone, -6.0, region()),
            Err(SurfaceOffsetError::SurfaceEnds(_))
        ));
    }
}
