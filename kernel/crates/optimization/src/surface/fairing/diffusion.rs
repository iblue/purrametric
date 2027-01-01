//! Surface diffusion on the fitted free sheet. Every scalar displacement
//! lies along a fixed control normal. Flux across an Edge is reciprocal.

mod projection;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, clamp_exact, classify, smaller_exact};

use super::super::CROSSING_MARGIN;
use super::{Net, Projection, Ring, Tie};

/// On a flat regular lattice the two normalized Laplacians have a
/// combined spectral radius of four. The harmonic weight contributes
/// another half, so a quarter step damps the highest mode by one half.
const STEP: f64 = 0.25;
/// On that lattice a ripple spanning six Edges along a row has Laplacian
/// eigenvalue 1/4. Ninety-six steps leave less than half its amplitude,
/// while a twelve-Edge wave retains more than nine tenths.
const PASSES: usize = 96;
/// Both endpoints together may use a quarter of the shortest fitted Edge.
const TRAVEL: f64 = CROSSING_MARGIN / 2.0;

/// One movable control. The initial fit supplies a unit normal, a positive
/// mean squared edge length and a positive projected area per neighbour.
struct Control<'a> {
    ring: &'a Ring,
    origin: Vec3,
    normal: Vec3,
    scale: f64,
    area: f64,
    radius: f64,
    bending: f64,
    flux: f64,
}

impl<'a> Control<'a> {
    /// A collapsed ring has no resolved tangent plane and stays fixed.
    fn new(ring: &'a Ring, positions: &[Vec3], area: Vec3) -> Option<Self> {
        let origin = positions[ring.at];
        let mut radius = f64::INFINITY;
        let mut squared = 0.0;
        for &j in &ring.adjacent {
            let edge = positions[j] - origin;
            squared += edge.dot(edge);
            radius = smaller_exact(
                radius,
                edge.length() * TRAVEL,
                "intersection of travel intervals centred on zero",
            );
        }
        let degree = ring.adjacent.len() as f64;
        let scale = squared / degree;
        let size = pm_numerics::sqrt(scale);
        let projected = area.length();
        match classify(size, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        match classify(projected, LINEAR_RESOLUTION * size) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        Some(Self {
            ring,
            origin,
            normal: area.normalized()?,
            scale,
            area: projected / degree,
            radius,
            bending: 0.0,
            flux: 0.0,
        })
    }

    /// Sum of the incident polygon areas projected onto this control's plane.
    fn projected(&self) -> f64 {
        self.area * self.ring.adjacent.len() as f64
    }

    /// Intersect each motion interval with all incident layer clearances.
    fn limit_travel(controls: &mut [Self], index: &[Option<usize>], positions: &[Vec3], ties: &[Tie]) {
        for tie in ties {
            let travel = tie.travel(positions);
            for i in tie.ends {
                if let Some(k) = index[i] {
                    let radius = &mut controls[k].radius;
                    *radius = smaller_exact(*radius, travel, "intersection of travel intervals centred on zero");
                }
            }
        }
    }

    /// The signed normal component of the umbrella stencil per squared span.
    fn sample(&mut self, positions: &[Vec3]) {
        self.bending = self.ring.sum(positions).dot(self.normal) / (self.scale * self.ring.adjacent.len() as f64);
        self.flux = 0.0;
    }

    fn advance(&self, positions: &mut [Vec3]) {
        let i = self.ring.at;
        let change = STEP * self.flux / self.projected();
        let offset = (positions[i] - self.origin).dot(self.normal) + change;
        positions[i] = self.displaced(offset);
    }

    /// Both stages measure cumulative travel from their own initial position.
    fn displaced(&self, offset: f64) -> Vec3 {
        let distance = clamp_exact(
            offset,
            -self.radius,
            self.radius,
            "projection onto a closed travel interval",
        );
        self.origin + self.normal * distance
    }
}

/// A flow across a control Edge. The same coefficient multiplies the
/// curvature difference at both ends, with opposite signs.
struct Link {
    ends: [usize; 2],
    weight: f64,
}

impl Link {
    /// Limit exchange to the common projected area. The spatial weight
    /// is half the harmonic mean of the two squared spans. The squared
    /// cosine reduces the flow continuously to zero at a right angle.
    fn new(ends: [usize; 2], controls: &[Control<'_>]) -> Option<Self> {
        let [a, b] = ends.map(|i| &controls[i]);
        let length = a.origin.dist(b.origin);
        match a.normal.side_within(b.normal, length, LINEAR_RESOLUTION) {
            Comparison::Within | Comparison::Less => None,
            Comparison::Greater => {
                let area = smaller_exact(a.area, b.area, "common part of two projected area weights");
                let cosine = a.normal.dot(b.normal);
                let weight = area * cosine * cosine * a.scale * b.scale / (a.scale + b.scale);
                Some(Self { ends, weight })
            }
        }
    }

    fn exchange(&self, controls: &mut [Control<'_>]) {
        let [a, b] = self.ends;
        let flux = self.weight * (controls[a].bending - controls[b].bending);
        controls[a].flux += flux;
        controls[b].flux -= flux;
    }
}

impl Tie {
    /// Each side can consume half the clearance remaining above the
    /// separation reserved between opposite contour observations.
    fn travel(&self, positions: &[Vec3]) -> f64 {
        let [a, b] = self.ends;
        let gap = (positions[b] - positions[a]).dot(self.direction);
        let margin = gap - self.width * (1.0 - 2.0 * CROSSING_MARGIN);
        match classify(margin, LINEAR_RESOLUTION) {
            Comparison::Greater => 0.5 * margin,
            Comparison::Less | Comparison::Within => 0.0,
        }
    }
}

impl Net {
    /// Smooth signed curvature along the free skin and along its extensions
    /// into the stock. Both sets retain the positions of protected controls.
    /// The area vectors and metric are those of the fit before diffusion.
    /// Return the free control origins and travel bounds for adjusting
    /// the fit after the stock intersection and volume measurement.
    ///
    /// # Preconditions
    /// The contour is a closed quad net. All slices have the grid's node
    /// numbering, with `normals` available as scratch space. Only moving
    /// controls have rings. The stock mask marks clearance observations.
    /// The positive pitch is that of the material field on either lattice.
    ///
    /// # Cost
    /// One grid index and space linear in the moving rings and net Edges.
    /// Each diffusion pass traverses the rings and their links without
    /// allocations. The final fit visits one connected patch per free ring.
    pub(super) fn diffuse(
        &self,
        rings: &[Ring],
        positions: &mut [Vec3],
        normals: &mut [Vec3],
        ties: &[Tie],
        stock: &[bool],
        pitch: f64,
    ) -> Vec<(usize, Projection)> {
        normals.fill(Vec3::ZERO);
        for (corners, _) in &self.faces {
            let origin = positions[corners[0]];
            let area = Vec3::area_vector(corners.iter().map(|&i| positions[i] - origin));
            for &i in corners {
                normals[i] = normals[i] + area;
            }
        }
        let mut index = vec![None; positions.len()];
        let mut controls = Vec::with_capacity(rings.len());
        for ring in rings {
            if let Some(control) = Control::new(ring, positions, normals[ring.at]) {
                index[ring.at] = Some(controls.len());
                controls.push(control);
            }
        }
        Control::limit_travel(&mut controls, &index, positions, ties);
        let mut links = Vec::with_capacity(self.edges.len());
        for &[a, b] in self.edges.keys() {
            if stock[a] == stock[b]
                && let (Some(i), Some(j)) = (index[a], index[b])
                && let Some(link) = Link::new([i, j], &controls)
            {
                links.push(link);
            }
        }
        for _ in 0..PASSES {
            for control in &mut controls {
                control.sample(positions);
            }
            for link in &links {
                link.exchange(&mut controls);
            }
            for control in &controls {
                control.advance(positions);
            }
        }
        drop(links);

        // Only free interior observations contribute to the limit fit.
        for c in &controls {
            index[c.ring.at] = None;
        }
        controls.retain(|c| !stock[c.ring.at]);
        for (k, c) in controls.iter_mut().enumerate() {
            let i = c.ring.at;
            index[i] = Some(k);
            c.origin = positions[i];
            let span = smaller_exact(
                pm_numerics::sqrt(c.scale),
                pitch,
                "intersection of cell and control travel bounds",
            );
            // Limit the fit to half a voxel and half the local RMS Edge length.
            c.radius = 0.5 * span;
        }
        Control::limit_travel(&mut controls, &index, positions, ties);
        let mobility = self.fit_limits(&controls, &index, positions, normals, pitch);
        if controls
            .iter()
            .all(|c| c.origin.coincides(positions[c.ring.at], LINEAR_RESOLUTION))
        {
            return Vec::new();
        }
        controls
            .iter()
            .zip(mobility)
            .map(|(c, m)| {
                (
                    c.ring.at,
                    Projection {
                        origin: c.origin,
                        motion: c.normal * m,
                        radius: c.radius,
                        area: c.projected() * m / 4.0,
                    },
                )
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_layer_limits_the_combined_motion_of_both_sides() {
        let tie = Tie {
            ends: [0, 1],
            direction: Vec3::X,
            width: 2.0,
        };
        let travel = |distance| tie.travel(&[Vec3::ZERO, Vec3::X * distance + Vec3::Y]);
        assert_eq!(travel(1.5), 0.25);
        assert_eq!(travel(1.0), 0.0);
        assert_eq!(travel(0.75), 0.0);
    }

    #[test]
    fn protected_controls_and_the_stock_boundary_stop_exchange() {
        use crate::surface::{Patch, SIDES};
        let mut net = Net::default();
        for corners in SIDES {
            net.add(corners.to_vec(), Patch::Free, None).unwrap();
        }
        let mut original: [Vec3; 8] =
            std::array::from_fn(|i| Vec3::new((i & 1) as f64, ((i >> 1) & 1) as f64, (i >> 2) as f64));
        original[0].z -= 0.25;
        // Only the two endpoints of one Edge are free to move.
        let rings = [0, 1].map(|at| Ring {
            at,
            adjacent: vec![at ^ 1, at ^ 2, at ^ 4],
            cap: false,
            ties: 0,
        });
        let mut points = original;
        let mut stock = [false; 8];
        stock[0] = true;
        let mut normals = [Vec3::ZERO; 8];
        // The free endpoint has a singular patch by itself. Neither
        // the clearance nor the locked neighbours may pull it.
        assert!(
            net.diffuse(&rings, &mut points, &mut normals, &[], &stock, 1.0)
                .is_empty()
        );
        assert_eq!(points, original);
        stock[1] = true;
        assert!(
            net.diffuse(&rings, &mut points, &mut normals, &[], &stock, 1.0)
                .is_empty()
        );
        assert_ne!(points[0], original[0]);
        assert_ne!(points[1], original[1]);
        assert_eq!(&points[2..], &original[2..]);
    }

    #[test]
    fn unequal_areas_exchange_equal_normal_flux_until_travel_is_exhausted() {
        let mut points = [Vec3::ZERO, Vec3::X, Vec3::Y, -Vec3::Y];
        let first = Ring {
            at: 0,
            adjacent: vec![1, 2, 3],
            cap: false,
            ties: 0,
        };
        let second = Ring {
            at: 1,
            adjacent: vec![0, 2, 3],
            cap: false,
            ties: 0,
        };
        assert!(Control::new(&first, &points, Vec3::ZERO).is_none());
        let mut controls = [
            Control::new(&first, &points, Vec3::Z).unwrap(),
            Control::new(&second, &points, Vec3::Z * 2.0).unwrap(),
        ];
        let link = Link::new([0, 1], &controls).unwrap();
        controls[0].bending = 1.0;
        link.exchange(&mut controls);
        for c in &controls {
            c.advance(&mut points);
        }
        assert!(points[0].z > 0.0);
        assert_eq!(points[0].z, -2.0 * points[1].z);
        for _ in 0..PASSES {
            link.exchange(&mut controls);
            for c in &controls {
                c.advance(&mut points);
            }
        }
        assert_eq!(points[0].z, TRAVEL);
        assert_eq!(points[1].z, -TRAVEL);
        for opposite in [Vec3::X, -Vec3::Z] {
            controls[1].normal = opposite;
            assert!(Link::new([0, 1], &controls).is_none());
        }
    }
}
