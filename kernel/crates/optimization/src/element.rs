//! Linear eight-node isoparametric bricks. The two-point rule in each coordinate integrates the
//! quadratic products on a rectangular brick exactly. A polar cell has straight chords between
//! successive radii, with coincident node pairs on the axis. Its Jacobian is regular at all Gauss points.

use std::{array, sync::Arc};

mod cartesian;
mod incompatible;
pub(crate) use cartesian::Cartesian;
pub(crate) use incompatible::Element;

use pm_geometry::Frame;
use pm_numerics::{Box3, Comparison, Mat3, SINGULAR_PIVOT, Vec3, classify, larger_exact, largest_exact, sqrt};

use crate::{Elasticity, Failure, Material, positive};

/// One displacement per coordinate of each corner.
pub(crate) const DOFS: usize = 3 * CORNERS;
/// The corners are indexed by the bits of the local x, y and z coordinates, low first.
pub(crate) const CORNERS: usize = 1 << 3;
/// Gauss points per brick, with the same signs as the corners.
const POINTS: usize = CORNERS;

/// The normal block and the three shear entries of the material stiffness in its principal axes.
/// Positive definiteness is checked by the constructor.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Law {
    pub(crate) axes: Frame,
    normal: Mat3,
    shear: Vec3,
}

impl Law {
    /// The directions of the displacement components in the material frame.
    fn directions(self) -> [Vec3; 3] {
        [Vec3::X, Vec3::Y, Vec3::Z].map(|d| self.axes.local_vector(d))
    }
}

impl Material {
    /// Inverts the reciprocal compliance in the frame of the print. The isotropic case has
    /// G = E / (2 (1 + ν)) in every plane.
    pub(crate) fn law(self) -> Result<Law, Failure> {
        if !positive(self.density) || !positive(self.strength) {
            return Err(Failure::Material);
        }
        let triple = |value| Vec3::new(value, value, value);
        let (axes, e, nu, g) = match self.elasticity {
            Elasticity::Isotropic { young, poisson } => (
                Frame::WORLD,
                triple(young),
                triple(poisson),
                triple(young / (2.0 * (1.0 + poisson))),
            ),
            Elasticity::Orthotropic {
                build,
                bead,
                young,
                poisson,
                shear,
            } => {
                if !build.is_finite() || !bead.is_finite() {
                    return Err(Failure::Direction);
                }
                let z = build.normalized().filter(|z| z.is_unit()).ok_or(Failure::Direction)?;
                let frame = Frame::new(Vec3::ZERO, z, bead).ok_or(Failure::Direction)?;
                (frame, young, poisson, shear)
            }
        };
        if !(0..3).all(|i| positive(e[i]) && positive(g[i])) || !nu.is_finite() {
            return Err(Failure::Material);
        }
        let (xy, yz, zx) = (-nu.x / e.x, -nu.y / e.y, -nu.z / e.z);
        let compliance = Mat3::from_rows(
            Vec3::new(1.0 / e.x, xy, zx),
            Vec3::new(xy, 1.0 / e.y, yz),
            Vec3::new(zx, yz, 1.0 / e.z),
        );
        if !compliance.values.iter().all(|v| v.is_finite()) {
            return Err(Failure::Material);
        }
        let ([small, _, large], _) = compliance.symmetric_eigen();
        let pivot = SINGULAR_PIVOT * large.abs();
        match classify(small, pivot) {
            Comparison::Less | Comparison::Within => return Err(Failure::Material),
            Comparison::Greater => {}
        }
        let normal = compliance.inverse().ok_or(Failure::Material)?;
        if !normal.values.iter().all(|v| v.is_finite()) {
            return Err(Failure::Material);
        }
        Ok(Law { axes, normal, shear: g })
    }
}

/// Normal and shear components ordered xx, yy, zz, xy, yz, zx. Strains use engineering shear.
/// Contracting a strain with its stress gives twice the strain energy density.
#[derive(Clone, Copy, Debug, Default)]
struct Components {
    normal: Vec3,
    shear: Vec3,
}

impl Components {
    /// Symmetric gradient of one nodal basis function times a displacement, in material coordinates.
    fn strain(g: Vec3, u: Vec3) -> Self {
        Self {
            normal: Vec3::new(g.x * u.x, g.y * u.y, g.z * u.z),
            shear: Vec3::new(g.x * u.y + g.y * u.x, g.y * u.z + g.z * u.y, g.z * u.x + g.x * u.z),
        }
    }

    fn stress(self, law: Law) -> Self {
        let s = self.shear;
        Self {
            normal: law.normal * self.normal,
            shear: Vec3::new(law.shear.x * s.x, law.shear.y * s.y, law.shear.z * s.z),
        }
    }

    fn dot(self, other: Self) -> f64 {
        self.normal.dot(other.normal) + self.shear.dot(other.shear)
    }

    /// The square of the equivalent stress, independent of the frame.
    fn mises_squared(self) -> f64 {
        let n = self.normal;
        let differences = Vec3::new(n.x - n.y, n.y - n.z, n.z - n.x);
        differences.dot(differences) / 2.0 + 3.0 * self.shear.dot(self.shear)
    }
}

/// Shape gradients at one integration point in material coordinates, and volume weight.
#[derive(Clone, Copy, Debug)]
struct Point {
    /// Natural coordinates on the original brick, unchanged by subdivision.
    location: Vec3,
    gradients: [Vec3; CORNERS],
    volume: f64,
}

impl Point {
    fn signs(i: usize) -> Vec3 {
        let at = |bit: usize| if i & (1 << bit) == 0 { -1.0 } else { 1.0 };
        Vec3::new(at(0), at(1), at(2))
    }

    fn location(index: usize) -> Vec3 {
        Self::signs(index) * (1.0 / sqrt(3.0))
    }

    /// Point of the tensor Gauss rule in the natural cube, and its volume weight.
    fn sample(index: usize, part: &Box3) -> (Vec3, f64) {
        let q = Self::location(index);
        let half = (part.max - part.min) * 0.5;
        let p = part.center() + Vec3::new(q.x * half.x, q.y * half.y, q.z * half.z);
        (p, half.x * half.y * half.z)
    }

    /// Derivatives of the eight products (1 ± ξ)(1 ± η)(1 ± ζ)/8.
    fn derivatives(p: Vec3) -> [Vec3; CORNERS] {
        array::from_fn(|i| {
            let s = Self::signs(i);
            let (x, y, z) = (1.0 + s.x * p.x, 1.0 + s.y * p.y, 1.0 + s.z * p.z);
            Vec3::new(s.x * y * z, s.y * z * x, s.z * x * y) * (1.0 / CORNERS as f64)
        })
    }

    /// Gradient transform J⁻ᵀ and volume factor det J at a natural point.
    fn jacobian(positions: &[Vec3; CORNERS], derivatives: [Vec3; CORNERS]) -> Result<(Mat3, f64), Failure> {
        let mut jacobian = Mat3::ZERO;
        for (x, d) in positions.iter().zip(derivatives) {
            jacobian = jacobian + Mat3::outer_product(*x - positions[0], d);
        }
        let volume = jacobian.determinant();
        let scale = jacobian.column(0).length() * jacobian.column(1).length() * jacobian.column(2).length();
        let pivot = SINGULAR_PIVOT * scale;
        match classify(volume, pivot) {
            Comparison::Less | Comparison::Within => return Err(Failure::Resolution),
            Comparison::Greater => {}
        }
        let inverse = jacobian.inverse().ok_or(Failure::Resolution)?.transposed();
        Ok((inverse, volume))
    }

    fn at(index: usize, part: &Box3, positions: &[Vec3; CORNERS], axes: Frame) -> Result<Self, Failure> {
        let (location, weight) = Self::sample(index, part);
        let derivatives = Self::derivatives(location);
        let (inverse, volume) = Self::jacobian(positions, derivatives)?;
        Ok(Self {
            location,
            gradients: derivatives.map(|d| axes.local_vector(inverse * d)),
            volume: volume * weight,
        })
    }

    fn stress(self, displacement: &[Vec3; CORNERS], law: Law) -> Components {
        let mut total = Components::default();
        for (g, &u) in self.gradients.iter().zip(displacement) {
            let strain = Components::strain(*g, u);
            total.normal = total.normal + strain.normal;
            total.shear = total.shear + strain.shear;
        }
        total.stress(law)
    }
}

/// Symmetric stiffness of a single brick or a group of bricks on a coarser level.
#[derive(Clone, Debug)]
pub(crate) struct Stiffness(pub(crate) [[f64; DOFS]; DOFS]);

impl Stiffness {
    /// Add one quadrature point to both triangles in the same order.
    fn add_point(&mut self, point: &Point, law: Law, directions: [Vec3; 3]) {
        let strains: [Components; DOFS] =
            array::from_fn(|i| Components::strain(point.gradients[i / 3], directions[i % 3]));
        for (i, strain) in strains.iter().enumerate() {
            let stress = strain.stress(law);
            for (j, other) in strains[..=i].iter().enumerate() {
                self.0[i][j] += stress.dot(*other) * point.volume;
                self.0[j][i] = self.0[i][j];
            }
        }
    }

    /// Accumulate an element matrix with a quadrature or modulus weight.
    pub(crate) fn add_scaled(&mut self, source: &Self, scale: f64) {
        for (target, row) in self.0.iter_mut().zip(&source.0) {
            for (dst, &v) in target.iter_mut().zip(row) {
                *dst += v * scale;
            }
        }
    }

    /// Stiffness times displacement, in the order of the corners.
    #[inline]
    pub(crate) fn product(&self, u: &[f64; DOFS]) -> [f64; DOFS] {
        // The symmetric matrix lets each row contribute to all outputs in parallel.
        // Every dot product keeps its column order.
        let mut force = [0.0; DOFS];
        for (row, &displacement) in self.0.iter().zip(u) {
            for (f, &entry) in force.iter_mut().zip(row) {
                *f += entry * displacement;
            }
        }
        force
    }
}

/// The same positive tensor Gauss rule per box. On Cartesian cuts
/// the constant gradient transform lets the boxes encode the points.
#[derive(Clone, Debug)]
enum Quadrature {
    Samples {
        points: Arc<[Point]>,
        parts: Option<Arc<[Box3]>>,
    },
    Affine {
        map: cartesian::Map,
        parts: Arc<[Box3]>,
    },
}

impl Quadrature {
    fn visit(&self, mut visit: impl FnMut(&Point)) {
        match self {
            Self::Samples { points, .. } => points.iter().for_each(visit),
            Self::Affine { map, parts } => {
                for part in parts.iter() {
                    for index in 0..POINTS {
                        let (p, w) = Point::sample(index, part);
                        visit(&map.at(p, w));
                    }
                }
            }
        }
    }
}

/// One stiffness matrix for all elements differing only by translation. Each row is a component
/// of the internal force for a vector of nodal displacements in World coordinates.
#[derive(Clone, Debug)]
pub(crate) struct Brick {
    points: Quadrature,
    pub(crate) stiffness: Stiffness,
    pub(crate) volume: f64,
}

impl Brick {
    /// Integrates Bᵀ C B at all Gauss points. Component pairs use the same sum in both triangles.
    pub(crate) fn new(positions: [Vec3; CORNERS], law: Law) -> Result<Self, Failure> {
        Self::sampled(positions, law, None)
    }

    /// Integrate over disjoint boxes in the natural cube [-1,1]³.
    /// The shape functions still belong to the eight parent nodes.
    pub(crate) fn integrated(positions: [Vec3; CORNERS], law: Law, parts: &[Box3]) -> Result<Self, Failure> {
        Self::sampled(positions, law, Some(Arc::from(parts)))
    }

    fn sampled(positions: [Vec3; CORNERS], law: Law, cuts: Option<Arc<[Box3]>>) -> Result<Self, Failure> {
        let corner = Vec3::new(1.0, 1.0, 1.0);
        let full = [Box3::new(-corner, corner)];
        let parts = cuts.as_deref().unwrap_or(&full);
        let mut points = Vec::with_capacity(POINTS * parts.len());
        let mut stiffness = Stiffness([[0.0; DOFS]; DOFS]);
        let directions = law.directions();
        let mut volume = 0.0;
        for part in parts {
            for index in 0..POINTS {
                let point = Point::at(index, part, &positions, law.axes)?;
                points.push(point);
                volume += point.volume;
                stiffness.add_point(&point, law, directions);
            }
        }
        Self::from_quadrature(
            Quadrature::Samples {
                points: points.into(),
                parts: cuts,
            },
            stiffness,
            volume,
        )
    }

    fn from_quadrature(points: Quadrature, stiffness: Stiffness, volume: f64) -> Result<Self, Failure> {
        if !positive(volume) || !stiffness.0.iter().flatten().all(|v| v.is_finite()) {
            return Err(Failure::Material);
        }
        Ok(Self {
            points,
            stiffness,
            volume,
        })
    }

    /// Trilinear basis on the unit cube in the corner order of the stiffness matrix.
    pub(crate) fn weights(fraction: Vec3) -> [f64; CORNERS] {
        array::from_fn(|i| {
            let at = |axis: usize| {
                if i & (1 << axis) == 0 {
                    1.0 - fraction[axis]
                } else {
                    fraction[axis]
                }
            };
            at(0) * at(1) * at(2)
        })
    }

    /// Material boxes in the natural cube. A full element has no cut list.
    pub(crate) fn cuts(&self) -> Option<&Arc<[Box3]>> {
        match &self.points {
            Quadrature::Samples { parts, .. } => parts.as_ref(),
            Quadrature::Affine { parts, .. } => Some(parts),
        }
    }

    /// Convert a natural coordinate on [-1,1]³ to unit interpolation fractions.
    pub(crate) fn fractions(p: Vec3) -> Vec3 {
        (p + Vec3::new(1.0, 1.0, 1.0)) * 0.5
    }

    /// Each point inside a material box is a convex combination of the
    /// eight corner motions, so a maximum of its norm occurs at a corner.
    /// Parent nodes in empty space have no independent physical motion.
    pub(crate) fn peak(&self, motion: [Vec3; CORNERS]) -> f64 {
        let Some(parts) = self.cuts() else {
            return largest_exact(motion.into_iter().map(Vec3::length), 0.0, "largest corner motion");
        };
        let lengths = parts.iter().flat_map(Box3::corners).map(|p| {
            let weights = Self::weights(Self::fractions(p));
            motion
                .iter()
                .zip(weights)
                .fold(Vec3::ZERO, |v, (&u, w)| v + u * w)
                .length()
        });
        largest_exact(lengths, 0.0, "largest occupied corner motion")
    }

    /// The basis-weighted integral of the equivalent stress and the integral
    /// of each basis function. Their ratio after assembly recovers nodal values.
    pub(crate) fn stress_integrals(&self, u: [Vec3; CORNERS], law: Law) -> [(f64, f64); CORNERS] {
        let local = u.map(|v| law.axes.local_vector(v));
        let mut sums = [(0.0, 0.0); CORNERS];
        self.points.visit(|point| {
            let stress = sqrt(point.stress(&local, law).mises_squared());
            let fraction = Self::fractions(point.location);
            for (sum, basis) in sums.iter_mut().zip(Self::weights(fraction)) {
                let w = basis * point.volume;
                sum.0 += w * stress;
                sum.1 += w;
            }
        });
        sums
    }

    /// Mean tensile normal stress across the material of a support element.
    /// Contract the stress tensor with the outward normal in material axes.
    pub(crate) fn pull(&self, motion: [Vec3; CORNERS], law: Law, normal: Vec3) -> f64 {
        let local = motion.map(|v| law.axes.local_vector(v));
        let n = law.axes.local_vector(normal);
        let direction = Components::strain(n, n);
        let mut sum = 0.0;
        self.points.visit(|point| {
            sum += point.volume * point.stress(&local, law).dot(direction);
        });
        larger_exact(0.0, sum / self.volume, "positive part of normal traction")
    }

    /// Twice the energy per unit volume and the largest equivalent stress at any integration point.
    pub(crate) fn response(&self, u: &[f64; DOFS], law: Law) -> (f64, f64) {
        let local = array::from_fn(|i| law.axes.local_vector(Vec3::new(u[3 * i], u[3 * i + 1], u[3 * i + 2])));
        let mut peak = 0.0;
        self.points.visit(|point| {
            peak = larger_exact(
                peak,
                point.stress(&local, law).mises_squared(),
                "maximum of the sampled field",
            );
        });
        let energy: f64 = self.stiffness.product(u).iter().zip(u).map(|(f, x)| f * x).sum();
        (energy / self.volume, sqrt(peak))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn resin(elasticity: Elasticity) -> Material {
        Material {
            density: 1200.0,
            strength: 50.0,
            elasticity,
        }
    }

    fn brick() -> [Vec3; CORNERS] {
        array::from_fn(|i| Vec3::new((i & 1) as f64 * 2.0, (i & 2) as f64, (i & 4) as f64))
    }

    fn motion(f: impl Fn(Vec3) -> Vec3) -> [f64; DOFS] {
        array::from_fn(|i| f(brick()[i / 3])[i % 3])
    }

    #[test]
    fn only_occupied_corners_contribute_to_the_displacement_limit() {
        let law = resin(Elasticity::Isotropic {
            young: 2000.0,
            poisson: 0.25,
        })
        .law()
        .unwrap();
        let whole = Brick::new(brick(), law).unwrap();
        let motion = brick().map(|p| Vec3::X * (p.x * p.y * p.z));
        assert_eq!(whole.peak(motion), 16.0);
        let p = Vec3::new(1., 1., 1.);
        let boxes = [Box3::new(-p, Vec3::ZERO), Box3::new(Vec3::ZERO, p * 0.5)];
        let expected = 16.0 * 0.75 * 0.75 * 0.75;
        let sampled = Brick::integrated(brick(), law, &boxes).unwrap();
        let affine = Cartesian::new(brick(), law).unwrap().integrate(&boxes).unwrap();
        for element in [sampled, affine] {
            assert_eq!(element.peak(motion), expected);
            assert_eq!(element.peak([Vec3::Z; CORNERS]), 1.0);
        }
    }

    #[test]
    fn exact_for_translation_rotation_and_constant_stress() {
        let law = resin(Elasticity::Isotropic {
            young: 2000.0,
            poisson: 0.25,
        })
        .law()
        .unwrap();
        let e = Brick::new(brick(), law).unwrap();
        assert!((e.volume - 16.0).abs() < 1e-12);
        for rigid in [motion(|_| Vec3::X), motion(|p| p.cross(Vec3::Z))] {
            assert!(e.stiffness.product(&rigid).iter().all(|v| v.abs() < 1e-10));
        }
        let u = motion(|p| Vec3::new(0.01 * p.x, -0.0025 * p.y, -0.0025 * p.z));
        let (density, stress) = e.response(&u, law);
        assert!((density - 0.2).abs() < 1e-12 && (stress - 20.0).abs() < 1e-10);
        let shear = motion(|p| Vec3::X * (p.z * 0.01));
        let (_, stress) = e.response(&shear, law);
        assert!((stress - 8.0 * sqrt(3.0)).abs() < 1e-10);
    }

    #[test]
    fn affine_cut_integrals_match_full_gauss_rules_in_rotated_material_axes() {
        let materials = [
            Elasticity::Isotropic {
                young: 2000.0,
                poisson: 0.25,
            },
            Elasticity::Orthotropic {
                build: Vec3::new(1.0, 3.0, -2.0),
                bead: Vec3::new(1.0, 2.0, 3.5),
                poisson: Vec3::new(0.1, 0.2, 0.01),
                young: Vec3::new(3000.0, 2000.0, 500.0),
                shear: Vec3::new(800.0, 200.0, 250.0),
            },
        ];
        let corner = Vec3::new(1.0, 1.0, 1.0);
        let full = Box3::new(-corner, corner);
        let piece = Box3::new(corner * 0.75, corner);
        let cuts = [
            piece,
            Box3::new(-corner, Vec3::new(0.25, 0.5, 1.0)),
            Box3::new(Vec3::new(0.25, -1.0, -1.0), Vec3::new(1.0, 1.0, -0.5)),
        ];
        let u = motion(|p| Vec3::new(p.x * p.y, p.x * p.z, p.z * p.y) * 0.0025);
        let v = array::from_fn(|i| Vec3::new(u[3 * i], u[3 * i + 1], u[3 * i + 2]));
        for material in materials {
            let law = resin(material).law().unwrap();
            assert!(Cartesian::new([Vec3::ZERO; CORNERS], law).is_err());
            for positions in [brick(), brick().map(|p| Vec3::new(p.y, -p.x * 0.125, p.z * 0.5))] {
                let template = Cartesian::new(positions, law).unwrap();
                assert!(template.integrate(&[]).is_err());
                for parts in [&[full][..], &[piece][..], &cuts[..]] {
                    let direct = Brick::integrated(positions, law, parts).unwrap();
                    let cut = template.integrate(parts).unwrap();
                    let near = |a: f64, b: f64| assert!((a - b).abs() <= 1e-12 * (1.0 + a.abs()), "{a} vs {b}");
                    near(direct.volume, cut.volume);
                    for (reference, computed) in direct
                        .stiffness
                        .0
                        .iter()
                        .flatten()
                        .zip(cut.stiffness.0.iter().flatten())
                    {
                        near(*reference, *computed);
                    }
                    let (energy, stress) = direct.response(&u, law);
                    let (new_energy, new_stress) = cut.response(&u, law);
                    near(energy, new_energy);
                    near(stress, new_stress);
                    for ((a, w), (b, t)) in direct
                        .stress_integrals(v, law)
                        .into_iter()
                        .zip(cut.stress_integrals(v, law))
                    {
                        near(a, b);
                        near(w, t);
                    }
                }
            }
        }
    }

    #[test]
    fn rotated_orthotropy_exchanges_moduli_and_rejects_non_physical_data() {
        let material = |build, bead, poisson| {
            resin(Elasticity::Orthotropic {
                build,
                bead,
                poisson,
                young: Vec3::new(3000.0, 2000.0, 500.0),
                shear: Vec3::new(800.0, 200.0, 250.0),
            })
            .law()
        };
        for (build, bead, expected) in [(Vec3::Z, Vec3::X, 30.0), (Vec3::X, Vec3::Y, 5.0)] {
            let law = material(build, bead, Vec3::ZERO).unwrap();
            let e = Brick::new(brick(), law).unwrap();
            let (_, stress) = e.response(&motion(|p| Vec3::X * (p.x * 0.01)), law);
            assert!((stress - expected).abs() < 1e-10);
        }
        assert!(material(Vec3::X, Vec3::X, Vec3::ZERO).is_err());
        assert!(material(Vec3::ZERO, Vec3::X, Vec3::ZERO).is_err());
        assert!(material(Vec3::Z, Vec3::X, Vec3::Z * 5.0).is_err());
        assert!(
            resin(Elasticity::Isotropic {
                young: 1.0,
                poisson: 0.5
            })
            .law()
            .is_err()
        );
    }
}
