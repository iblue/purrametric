//! Convex solids with planar faces, for an operation that takes such a solid from a body or adds it to one with a
//! boolean: described by their corners and faces, cut by planes while they are a description, then built in a world.

use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, Line, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{Comparison, Vec3, classify, floored_tolerance, larger_tolerance};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, Facing, LaneSpec, LoopSpec, World};

/// A corner of a [`Convex`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct Corner {
    /// The point.
    pub point: Vec3,
    /// How far the planes of its faces may lie from it.
    pub tolerance: f64,
}

/// A face of a [`Convex`].
#[derive(Clone, Debug)]
pub(crate) struct ConvexFace {
    /// The plane it lies in, whose normal may point either way.
    pub plane: Plane,
    /// The name of the face.
    pub name: Name,
    /// The indices of its corners in the order of its boundary.
    pub corners: Vec<usize>,
}

/// A convex solid with planar faces.
///
/// Invariant: at least four faces of at least three corners each, every corner index valid, the corners of every face
/// counterclockwise seen from outside, and every edge between two faces. Established by [`Convex::new`] for corners and
/// faces that are those of a convex solid, and kept by [`Convex::cut`].
#[derive(Clone, Debug)]
pub(crate) struct Convex {
    corners: Vec<Corner>,
    faces: Vec<ConvexFace>,
}

impl Convex {
    /// The convex solid with `corners` and `faces`, the corners of each face in either direction of its boundary.
    ///
    /// # Returns
    /// None for a solid without thickness: a face whose plane holds the middle of the corners within their tolerance.
    ///
    /// # Preconditions
    /// The corners and faces are those of a convex solid.
    ///
    /// # Cost
    /// O(corners of the faces).
    pub fn new(corners: Vec<Corner>, mut faces: Vec<ConvexFace>) -> Option<Convex> {
        let middle = Vec3::centroid(corners.iter().map(|c| c.point));
        for face in &mut faces {
            let loop_normal = normal_of(&corners, &face.corners).normalized()?;
            let first = &corners[face.corners[0]];
            match classify((first.point - middle).dot(loop_normal), first.tolerance) {
                Comparison::Greater => {}
                Comparison::Less => face.corners.reverse(),
                Comparison::Within => return None,
            }
        }
        Some(Convex { corners, faces })
    }

    /// The part of the solid on the side of `plane` on which `inside` lies, with a new face named `name` where the
    /// plane cuts it. A corner within its tolerance of the plane lies on it.
    ///
    /// # Returns
    /// The whole solid where the plane passes beside it; none where no corner lies on the side of `inside`, or `inside`
    /// lies on the plane.
    ///
    /// # Cost
    /// O(corners of the faces).
    pub fn cut(&self, plane: &Plane, inside: Vec3, name: Name) -> Option<Convex> {
        let height = |point: Vec3| (point - plane.frame().origin()).dot(plane.frame().z());
        let kept = height(inside);
        let side = |corner: &Corner| classify(height(corner.point) * kept, corner.tolerance * kept.abs());
        let sides: Vec<Comparison> = self.corners.iter().map(side).collect();
        if !sides.contains(&Comparison::Greater) {
            return None;
        }
        if !sides.contains(&Comparison::Less) {
            return Some(self.clone());
        }
        let mut corners = self.corners.clone();
        let mut on_plane: Vec<bool> = sides.iter().map(|&s| s == Comparison::Within).collect();
        let mut crossings: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut faces = Vec::with_capacity(self.faces.len() + 1);
        // Per corner on the plane the next one around the new face, which runs against the faces beside it.
        let mut around: BTreeMap<usize, usize> = BTreeMap::new();
        for face in &self.faces {
            let mut path = Vec::with_capacity(face.corners.len() + 1);
            for (k, &a) in face.corners.iter().enumerate() {
                let b = face.corners[(k + 1) % face.corners.len()];
                if sides[a] != Comparison::Less {
                    path.push(a);
                }
                let crosses = matches!(
                    (sides[a], sides[b]),
                    (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less)
                );
                if crosses {
                    let at = *crossings.entry((a.min(b), a.max(b))).or_insert_with(|| {
                        let (p, q) = (self.corners[a], self.corners[b]);
                        let share = height(p.point) / (height(p.point) - height(q.point));
                        corners.push(Corner {
                            point: p.point + (q.point - p.point) * share,
                            tolerance: larger_tolerance(p.tolerance, q.tolerance),
                        });
                        on_plane.push(true);
                        corners.len() - 1
                    });
                    path.push(at);
                }
            }
            if path.len() < 3 {
                continue;
            }
            for (k, &a) in path.iter().enumerate() {
                let b = path[(k + 1) % path.len()];
                if on_plane[a] && on_plane[b] {
                    around.insert(b, a);
                }
            }
            faces.push(ConvexFace {
                corners: path,
                ..face.clone()
            });
        }
        let (&start, _) = around.first_key_value()?;
        let mut cut = vec![start];
        while let Some(&next) = around.get(&cut[cut.len() - 1])
            && next != start
        {
            cut.push(next);
            if cut.len() > around.len() {
                return None;
            }
        }
        faces.push(ConvexFace {
            plane: *plane,
            name,
            corners: cut,
        });
        Some(Convex { corners, faces })
    }

    /// Builds the solid in `world`, named `name`.
    ///
    /// # Returns
    /// The body; none where the plane of a face does not hold an edge of it, or where a face is no larger than the
    /// tolerance of its corners, so that the side of its plane it faces is not known. The world is as it was then.
    ///
    /// # Cost
    /// O(corners of the faces).
    pub fn build(&self, world: &mut World, name: Name) -> Option<BodyId> {
        let mut curves: BTreeMap<(usize, usize), (Line, f64, f64)> = BTreeMap::new();
        for face in &self.faces {
            for (k, &a) in face.corners.iter().enumerate() {
                let b = face.corners[(k + 1) % face.corners.len()];
                let (a, b) = (a.min(b), a.max(b));
                let (p, q) = (self.corners[a], self.corners[b]);
                let line = Line::new(p.point, (q.point - p.point).normalized()?);
                let tolerance = floored_tolerance(larger_tolerance(p.tolerance, q.tolerance));
                curves.insert((a, b), (line, p.point.dist(q.point), tolerance));
            }
        }
        let mut loops = Vec::with_capacity(self.faces.len());
        for face in &self.faces {
            let mut lanes = Vec::with_capacity(face.corners.len());
            for (k, &a) in face.corners.iter().enumerate() {
                let b = face.corners[(k + 1) % face.corners.len()];
                let direction = if a < b { Direction::Along } else { Direction::Against };
                let key = (a.min(b), a.max(b));
                let (line, length, tolerance) = curves.get_mut(&key)?;
                let (pcurve, shift) = Curve::Line(*line).in_plane(&face.plane, 0.0, *length)?;
                *tolerance = larger_tolerance(*tolerance, floored_tolerance(shift));
                lanes.push((key, direction, pcurve));
            }
            loops.push((self.facing(face)?, lanes));
        }
        let body = world.add_body(BodyKind::Solid, name);
        let shell = world.add_shell(body);
        // Cutting leaves corners that no face has any more.
        let mut vertices = BTreeMap::new();
        for &k in curves.keys().flat_map(|(a, b)| [a, b]) {
            let corner = self.corners[k];
            vertices
                .entry(k)
                .or_insert_with(|| world.add_vertex(corner.point, Some(floored_tolerance(corner.tolerance)), None));
        }
        let edges: BTreeMap<(usize, usize), EdgeId> = curves
            .iter()
            .map(|(&(a, b), &(line, length, tolerance))| {
                let (start, end) = (Some(vertices[&a]), Some(vertices[&b]));
                let edge = world.add_edge(Curve::Line(line), 0.0, length, start, end, Some(tolerance), None);
                ((a, b), edge)
            })
            .collect();
        for (face, (facing, lanes)) in self.faces.iter().zip(loops) {
            let lanes = lanes
                .into_iter()
                .map(|(key, direction, pcurve)| LaneSpec {
                    edge: edges[&key],
                    direction,
                    pcurve,
                })
                .collect();
            let surface = Surface::Plane(face.plane);
            world.add_face(
                shell,
                surface,
                facing,
                face.name.clone(),
                None,
                vec![LoopSpec { lanes }],
            );
        }
        Some(body)
    }

    /// Whether the normal of the plane of `face` points out of the solid. None where the corners do not tell: they lie
    /// no further apart than their tolerance.
    ///
    /// # Cost
    /// O(corners of the face).
    fn facing(&self, face: &ConvexFace) -> Option<Facing> {
        let first = self.corners[face.corners[0]].point;
        let of_face = || face.corners.iter().map(|&k| self.corners[k]);
        let size = of_face().map(|c| c.point.dist(first)).fold(0.0, larger_tolerance);
        let tolerance = of_face().map(|c| c.tolerance).fold(0.0, larger_tolerance);
        let outward = normal_of(&self.corners, &face.corners).normalized()?;
        match outward.side_within(face.plane.frame().z(), size, tolerance) {
            Comparison::Greater => Some(Facing::Outward),
            Comparison::Less => Some(Facing::Inward),
            Comparison::Within => None,
        }
    }
}

/// Twice the area of the polygon through `corners[k]` for the k of `boundary`, along the normal around which it runs
/// counterclockwise.
fn normal_of(corners: &[Corner], boundary: &[usize]) -> Vec3 {
    let first = corners[boundary[0]].point;
    boundary
        .windows(2)
        .map(|pair| (corners[pair[0]].point - first).cross(corners[pair[1]].point - first))
        .fold(Vec3::ZERO, |sum, part| sum + part)
}

#[cfg(test)]
mod tests {
    use pm_analysis::prelude::*;
    use pm_geometry::Frame;
    use pm_naming::Token;
    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;
    use crate::boolean_tests::name_all;

    /// The plane through `point` with the normal `normal`.
    fn plane(point: Vec3, normal: Vec3) -> Plane {
        let normal = normal.normalized().expect("a direction");
        Plane::new(Frame::new(point, normal, normal.any_perpendicular()).expect("a plane"))
    }

    fn named(n: u32) -> Name {
        Name::numbered(None, Token::Side, n)
    }

    /// The pyramid of [`pyramid_over`] over the square of side 6.
    fn pyramid() -> Convex {
        pyramid_over(6.0)
    }

    /// The pyramid over the square from (0, 0, 0) to (side, side, 0) with its apex 6 above the middle, the corners of
    /// its faces in no common direction, and the planes of two of them with their normals into the solid.
    fn pyramid_over(side: f64) -> Convex {
        let points = [
            (0.0, 0.0, 0.0),
            (side, 0.0, 0.0),
            (side, side, 0.0),
            (0.0, side, 0.0),
            (side / 2.0, side / 2.0, 6.0),
        ];
        let corners = points.map(|(x, y, z)| Corner {
            point: Vec3::new(x, y, z),
            tolerance: LINEAR_RESOLUTION,
        });
        let apex = corners[4].point;
        let faces = [
            (Vec3::Z, vec![0, 1, 2, 3], 0),
            (Vec3::new(0.0, -12.0, side), vec![0, 1, 4], 4),
            (Vec3::new(12.0, 0.0, side), vec![4, 2, 1], 4),
            (Vec3::new(0.0, -12.0, -side), vec![2, 3, 4], 4),
            (Vec3::new(-12.0, 0.0, side), vec![3, 4, 0], 4),
        ];
        let faces = faces
            .into_iter()
            .zip(1..)
            .map(|((normal, corners, through), n)| ConvexFace {
                plane: plane(if through == 4 { apex } else { Vec3::ZERO }, normal),
                name: named(n),
                corners,
            });
        Convex::new(corners.to_vec(), faces.collect()).expect("a solid")
    }

    /// The volume of `solid` built in a world, which passes the full check, and its faces.
    fn built(solid: &Convex) -> (f64, usize) {
        let mut world = World::new();
        let body = solid
            .build(&mut world, Name::numbered(None, Token::Body, 1))
            .expect("every edge lies in its planes");
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![]);
        let volume = world.body(body).mass_properties(1e-9).expect("converges").volume;
        (volume, world.body(body).faces().count())
    }

    #[test]
    fn a_convex_solid_is_built_with_its_faces_outwards_whichever_way_they_are_given() {
        let (volume, faces) = built(&pyramid());
        assert!((volume - 72.0).abs() < 1e-9, "{volume}");
        assert_eq!(faces, 5);
    }

    #[test]
    fn a_plane_cuts_a_convex_solid_and_leaves_the_side_of_the_point() {
        let solid = pyramid();
        let (low, high) = (Vec3::new(3.0, 3.0, 1.0), Vec3::new(3.0, 3.0, 5.0));
        // Across the height 3: the tip is an eighth of the pyramid, whichever way the normal points.
        for normal in [Vec3::Z, -Vec3::Z] {
            let across = plane(Vec3::new(0.0, 0.0, 3.0), normal);
            let (stump, stump_faces) = built(&solid.cut(&across, low, named(9)).expect("the stump"));
            let (tip, tip_faces) = built(&solid.cut(&across, high, named(9)).expect("the tip"));
            assert!((stump - 63.0).abs() < 1e-9 && (tip - 9.0).abs() < 1e-9, "{stump} {tip}");
            assert_eq!((stump_faces, tip_faces), (6, 5));
        }
        // Through the apex and two corners of the square: half of it.
        let (half, faces) = built(
            &solid
                .cut(
                    &plane(Vec3::ZERO, Vec3::new(1.0, -1.0, 0.0)),
                    Vec3::new(5.0, 1.0, 0.5),
                    named(9),
                )
                .expect("a half"),
        );
        assert!((half - 36.0).abs() < 1e-9, "{half}");
        assert_eq!(faces, 4);
    }

    #[test]
    fn a_plane_beside_a_convex_solid_leaves_all_of_it_or_nothing() {
        let solid = pyramid();
        let above = plane(Vec3::new(0.0, 0.0, 6.0), Vec3::Z);
        // The apex lies on the plane.
        let whole = solid.cut(&above, Vec3::ZERO, named(9)).expect("all of it");
        assert_eq!(built(&whole).1, 5);
        assert!(solid.cut(&above, Vec3::new(0.0, 0.0, 7.0), named(9)).is_none());
        assert!(solid.cut(&above, Vec3::new(1.0, 1.0, 6.0), named(9)).is_none());
    }

    #[test]
    fn a_face_within_the_tolerance_of_its_corners_is_refused_and_the_world_stays_as_it_was() {
        // The tip of a needle cut off at twice the tolerance below its apex: the cut is a square a hundredth as wide.
        let needle = pyramid_over(0.06);
        let below = plane(Vec3::new(0.0, 0.0, 6.0 - 2.0 * LINEAR_RESOLUTION), Vec3::Z);
        let cut = needle
            .cut(&below, Vec3::ZERO, named(9))
            .expect("the needle without its tip");
        let mut world = World::new();
        let name = || Name::numbered(None, Token::Body, 1);
        assert!(cut.build(&mut world, name()).is_none());
        assert_eq!((world.bodies().iter().count(), world.vertices().iter().count()), (0, 0));
        assert!(needle.build(&mut world, name()).is_some());
    }

    #[test]
    fn corners_in_one_plane_are_no_solid() {
        let flat = pyramid();
        let corners = flat.corners.iter().map(|c| Corner {
            point: Vec3::new(c.point.x, c.point.y, 0.0),
            ..*c
        });
        assert!(Convex::new(corners.collect(), flat.faces.clone()).is_none());
    }
}
