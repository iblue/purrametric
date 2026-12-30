//! What a display colours the faces of a part by to judge their surfaces: the curvatures ([`CurvatureMap`]) and the
//! normals ([`NormalMap`], for stripes, isophotes and the draft against a direction), each as values over the triangles of
//! the meshes the display draws, dense enough that every pixel shows the surface and not the mesh
//! ([`crate::ValueLattice`]).

use pm_geometry::{Surface, SurfaceDerivatives};
use pm_numerics::{Vec2, Vec3, clamp_exact, compare_exact, larger_exact, smaller_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::FaceRef;
use pm_trace::{Module, map_slots};
use std::cmp::Ordering;

use crate::surface_curvature::{curvature_at, curvature_from, mesh_curvatures};
use crate::value_lattice::{LATTICE_MAX_VALUES, Meshed, Quantity, ValueLattice, lattices_of};
use crate::{CurvatureQuantity, CurvatureRanges, PointCurvature};

/// By how much of its range of colours a curvature map may miss the surface: 1/500. A ramp of a few colours passes about
/// a thousand steps of an 8-bit channel, so the colour is off by about two of them, below what an eye tells apart in
/// neighbouring places.
pub const CURVATURE_MAP_TOLERANCE: f64 = 0.002;

/// By how much, in rad, the normals of a normal map may miss those of the surface: about a minute of arc. A draft is
/// asked for in tenths of a degree. A reflection turns by twice the angle, which is a three-hundredth of a stripe where
/// 16 stripes cover half a turn. The six normals of level 1 reach it on a cylinder whose triangles turn by 0.2 rad.
pub const NORMAL_MAP_TOLERANCE: f64 = 3e-4;

/// A scale of colours for one quantity of the curvature.
///
/// Invariant: the range [lo, hi] is finite and lo < hi. Established by [`CurvatureScale::new`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvatureScale {
    quantity: CurvatureQuantity,
    range: [f64; 2],
}

impl CurvatureScale {
    /// The scale of `quantity` over `range`.
    ///
    /// # Parameters
    /// - `quantity`: the quantity the colours stand for.
    /// - `range`: its values at the two ends of the colours, in its unit.
    ///
    /// # Returns
    /// The scale; none unless the range is finite and rises, e.g. for one from outside the kernel.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::{CurvatureQuantity, CurvatureScale};
    ///
    /// assert!(CurvatureScale::new(CurvatureQuantity::Mean, [-0.1, 0.1]).is_some());
    /// assert!(CurvatureScale::new(CurvatureQuantity::Mean, [0.1, 0.1]).is_none());
    /// assert!(CurvatureScale::new(CurvatureQuantity::Radius, [1.0, f64::INFINITY]).is_none());
    /// ```
    pub fn new(quantity: CurvatureQuantity, range: [f64; 2]) -> Option<CurvatureScale> {
        // Finite first: a number from outside may be NaN, which the exact comparison does not take.
        let rises = range.iter().all(|end| end.is_finite())
            && compare_exact(
                range[0],
                range[1],
                "the ends of a range as given, checked as its invariant",
            ) == Ordering::Less;
        rises.then_some(CurvatureScale { quantity, range })
    }

    /// How far apart the colours of the principal curvatures `a` and `b` lie, as a share of the scale. Beyond an end of
    /// the range every value has the colour of the end. A range across 0 has the colour of 0 in its middle and each half
    /// scaled on its own; the share is then taken of the shorter half, so it is never too small.
    fn share_between(&self, a: [f64; 2], b: [f64; 2]) -> f64 {
        let [lo, hi] = self.range;
        let shown = |at: [f64; 2]| {
            clamp_exact(
                self.quantity.of(at),
                lo,
                hi,
                "a value on a scale of colours, whose end is the colour beyond it",
            )
        };
        let across_zero = compare_exact(lo, 0.0, "the end of a scale against the middle of a signed one")
            == Ordering::Less
            && compare_exact(hi, 0.0, "the end of a scale against the middle of a signed one") == Ordering::Greater;
        let length = if across_zero {
            2.0 * smaller_exact(
                -lo,
                hi,
                "the lengths of the halves of a scale, the shorter of which has the finer colours; a tie changes nothing",
            )
        } else {
            hi - lo
        };
        (shown(a) - shown(b)).abs() / length
    }
}

/// The principal curvatures (k1, k2) as a quantity of lattices, which misses by the largest share of any of the scales.
struct Curvatures {
    scales: Vec<CurvatureScale>,
}

/// The quantity that misses by the largest share of any of `scales`.
pub(crate) fn curvatures_over(scales: &[CurvatureScale]) -> impl Quantity<2> + use<> {
    Curvatures {
        scales: scales.to_vec(),
    }
}

/// The principal curvatures of a point as the values of a map; flat where it has none.
fn pair(curvature: Option<PointCurvature>) -> [f64; 2] {
    curvature.map_or([0.0; 2], |c| [c.k1, c.k2])
}

impl Quantity<2> for Curvatures {
    const ORDER: usize = 2;

    fn constant(&self, face: FaceRef<'_>) -> Option<[f64; 2]> {
        match face.surface() {
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Sphere(_) => {
                Some(pair(curvature_at(face, face.uv_box().center())))
            }
            Surface::Cone(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => None,
        }
    }

    fn value(&self, face: FaceRef<'_>, uv: Vec2, at: &SurfaceDerivatives) -> [f64; 2] {
        pair(curvature_from(face, at).or_else(|| curvature_at(face, uv)))
    }

    fn miss(&self, drawn: [f64; 2], exact: [f64; 2]) -> f64 {
        self.scales.iter().fold(0.0, |worst, scale| {
            larger_exact(
                worst,
                scale.share_between(drawn, exact) / CURVATURE_MAP_TOLERANCE,
                "shares of scales, the largest of which counts; a tie changes nothing",
            )
        })
    }
}

/// The curvatures of faces for a map of colours: the principal curvatures over the triangles of their meshes, and the
/// automatic ranges of the quantities a map colours by.
#[derive(Clone, Debug, PartialEq)]
pub struct CurvatureMap {
    /// The automatic ranges over the faces together.
    pub ranges: CurvatureRanges,
    /// The principal curvatures (k1, k2) of each face over the triangles of its mesh, in the order of the faces.
    pub faces: Vec<ValueLattice<2>>,
}

impl CurvatureMap {
    /// The map of `faces`: what it shows at any place of a triangle is the curvature of the surface there within
    /// [`CURVATURE_MAP_TOLERANCE`] of the range of colours, for each quantity over its automatic range, and for that of
    /// `shown` over its range as well.
    ///
    /// The tolerance is measured at places between the nodes ([`crate::ValueLattice`]), so it is an estimate, not a
    /// bound. It is not reached where the curvature has a kink or a jump inside a triangle of the largest level, nor on
    /// the triangles that the limit on the values of all faces keeps at a lower level ([`LATTICE_MAX_VALUES`]): there the
    /// nodes have the curvature of the surface, and what lies between them may miss it by more than the tolerance.
    ///
    /// # Parameters
    /// - `faces`: each face with its mesh.
    /// - `shown`: a scale the map is shown on besides the automatic ones, e.g. a narrower one chosen by hand.
    ///
    /// # Returns
    /// The map. On a plane, a cylinder and a sphere every triangle has level 0 and the same value.
    ///
    /// # Preconditions
    /// Each mesh is one of its face.
    ///
    /// # Cost
    /// One evaluation of the second derivatives per point of the meshes and the sorting of these curvatures for the
    /// ranges; then per triangle of a face whose curvature is not constant about thirty evaluations where level 1 or 2
    /// is enough, about three times as many for every level more. Spread over the threads. The result holds a byte per
    /// triangle and 16 bytes per node ([`crate::lattice_nodes`]).
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::CurvatureMap;
    ///
    /// // Without faces there is nothing to colour.
    /// assert!(CurvatureMap::of(&[], None).faces.is_empty());
    /// ```
    pub fn of(faces: &[Meshed<'_>], shown: Option<CurvatureScale>) -> CurvatureMap {
        let measured = map_slots(Module::Analysis, faces, |&(face, mesh)| mesh_curvatures(face, mesh));
        let ranges = CurvatureRanges::of(
            &faces
                .iter()
                .zip(&measured)
                .map(|(&(_, mesh), curvatures)| (mesh, curvatures.as_slice()))
                .collect::<Vec<_>>(),
        );
        let automatic = CurvatureQuantity::ALL.map(|quantity| {
            CurvatureScale::new(quantity, ranges.of_quantity(quantity)).expect("an automatic range is finite and rises")
        });
        let scales: Vec<CurvatureScale> = automatic.into_iter().chain(shown).collect();
        CurvatureMap {
            ranges,
            faces: lattices_of(faces, &curvatures_over(&scales), LATTICE_MAX_VALUES),
        }
    }
}

/// The normal of a face as a quantity of lattices, which misses by the angle between the normals.
struct Normals;

impl Quantity<3> for Normals {
    const ORDER: usize = 1;

    fn constant(&self, face: FaceRef<'_>) -> Option<[f64; 3]> {
        match face.surface() {
            Surface::Plane(_) => Some(face.normal(face.uv_box().center()).into()),
            Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => None,
        }
    }

    fn value(&self, face: FaceRef<'_>, uv: Vec2, at: &SurfaceDerivatives) -> [f64; 3] {
        at.normal()
            .map_or_else(|| face.normal(uv), |normal| normal * face.facing().normal_sign())
            .into()
    }

    fn miss(&self, drawn: [f64; 3], exact: [f64; 3]) -> f64 {
        // A display makes the normal it lays between the nodes a unit vector. One without a direction misses by all.
        let drawn = Vec3::from(drawn).normalized().unwrap_or(Vec3::ZERO);
        drawn.dist(Vec3::from(exact)) / NORMAL_MAP_TOLERANCE
    }
}

/// The normals of faces for a display that judges them by light: the unit normals out of the material over the triangles
/// of their meshes.
#[derive(Clone, Debug, PartialEq)]
pub struct NormalMap {
    /// The normals of each face over the triangles of its mesh, in the order of the faces.
    pub faces: Vec<ValueLattice<3>>,
}

impl NormalMap {
    /// The map of `faces`: what lies between the nodes of a triangle, made a unit vector, is the normal of the surface
    /// there within [`NORMAL_MAP_TOLERANCE`], measured and limited as for [`CurvatureMap::of`].
    ///
    /// # Parameters
    /// - `faces`: each face with its mesh.
    ///
    /// # Returns
    /// The map. On a plane every triangle has level 0 and the same normal.
    ///
    /// # Preconditions
    /// Each mesh is one of its face.
    ///
    /// # Cost
    /// As [`CurvatureMap::of`] without the ranges, with first derivatives; the result holds 24 bytes per node.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::NormalMap;
    ///
    /// assert!(NormalMap::of(&[]).faces.is_empty());
    /// ```
    pub fn of(faces: &[Meshed<'_>]) -> NormalMap {
        NormalMap {
            faces: lattices_of(faces, &Normals, LATTICE_MAX_VALUES),
        }
    }
}
