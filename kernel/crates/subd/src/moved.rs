//! A cage moved as a whole: every position the image of its position, the symmetries of its components carried along.

use std::collections::BTreeMap;

use pm_errors::{Bug, BugKind};
use pm_geometry::{Frame, Plane};
use pm_numerics::{Transform, Vec3, total_order_key};
use pm_trace::Module;

use crate::cage::{Cage, Element};
use crate::symmetry::{Site, Symmetry, SymmetryKind};

/// The bits of a position: its coordinates as keys that order exactly as the numbers do.
fn bits(point: Vec3) -> [i64; 3] {
    [
        total_order_key(point.x),
        total_order_key(point.y),
        total_order_key(point.z),
    ]
}

impl Cage {
    /// The cage moved by `motion`, a rigid motion, a similarity or a reflection: the position of every vertex is the
    /// image of its position and the symmetries of the components are carried along, so the result is a valid cage
    /// again. Numbers, tags and handles' order stay; under a reflection every face is turned over, so that the faces of
    /// the image run counter-clockwise seen from outside again.
    ///
    /// The planes of a mirror symmetry are the images of the planes, their normals the images of the normals (they point
    /// into the image of the domain). The axis of a radial symmetry is the image of the axis; under a reflection its
    /// direction is reversed, because a reflection reverses the sense of a turn, so that the image of the wedge is the
    /// wedge the turn of the image describes. A vertex that lies on a plane or on the axis, or on the first half-plane,
    /// is put exactly onto it again (the images of independent coordinates are exact to rounding only), and the second
    /// copy of a vertex on the seam of a radial symmetry is the exact turn of its partner.
    ///
    /// # Parameters
    /// - `motion`: a similarity.
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]); `motion` is a similarity (it maps unit directions to directions of one length).
    ///
    /// # Cost
    /// O(elements log elements): the content of the cage is rebuilt.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::{Transform, Vec3};
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, MirrorSymmetryParameters, NoGeometry, Placement};
    ///
    /// let boxed = BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Centre },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     height: 2.0,
    ///     faces: [2, 1, 1],
    /// };
    /// let whole = Cage::new().apply(&CageOp::Box(boxed), &NoGeometry).expect("a box").cage;
    /// let face = whole.faces().next().expect("a face").0;
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let mirror = CageOp::MirrorSymmetry(MirrorSymmetryParameters { faces: vec![face], planes: vec![plane] });
    /// let half = whole.apply(&mirror, &NoGeometry).expect("symmetric").cage;
    /// // Turned a quarter about the z axis, the plane x = 0 is the plane y = 0 and the cage is still valid.
    /// let turn = Transform::from_rotation(Vec3::Z, std::f64::consts::FRAC_PI_2);
    /// let turned = half.moved(&turn);
    /// assert_eq!(turned.check(), Ok(()));
    /// assert_eq!(turned.expansion().expect("expands").cage().face_count(), whole.face_count());
    /// ```
    pub fn moved(&self, motion: &Transform) -> Cage {
        let mut content = self.content();
        let view = match self.symmetric_view() {
            Ok(view) => view,
            Err(error) => Bug::raise(
                BugKind::Check,
                Module::Subd,
                Vec::new(),
                format!("a cage that is moved violates its symmetric invariants: {error:?}"),
            ),
        };
        let carried: Vec<SymmetryKind> = self
            .symmetries()
            .iter()
            .map(|symmetry| carried_kind(symmetry.kind(), motion))
            .collect();
        let old_groups: Vec<_> = self.symmetries().iter().map(|s| s.kind().group()).collect();
        let new_groups: Vec<_> = carried.iter().map(SymmetryKind::group).collect();

        // The vertices on the first half-plane of a radial symmetry and their second copies, by the exact turn.
        let mut seconds: BTreeMap<[i64; 3], usize> = BTreeMap::new();
        for (k, vertex) in content.vertices.iter().enumerate() {
            let id = self
                .vertex_by_number(vertex.number)
                .expect("a vertex of the content is a vertex of the cage");
            if let Some(symmetry) = view.symmetry_of(Element::Vertex(id))
                && old_groups[symmetry].site(vertex.position) == Site::Second
            {
                seconds.insert(bits(vertex.position), k);
            }
        }
        let mut seam_partners: Vec<(usize, usize, usize)> = Vec::new();
        for (k, vertex) in content.vertices.iter().enumerate() {
            let id = self
                .vertex_by_number(vertex.number)
                .expect("a vertex of the content is a vertex of the cage");
            let Some(symmetry) = view.symmetry_of(Element::Vertex(id)) else {
                continue;
            };
            if old_groups[symmetry].site(vertex.position) == Site::First {
                let turned = old_groups[symmetry].transform(1).apply_point(vertex.position);
                if let Some(&second) = seconds.get(&bits(turned)) {
                    seam_partners.push((symmetry, k, second));
                }
            }
        }

        let old_positions: Vec<Vec3> = content.vertices.iter().map(|v| v.position).collect();
        for (k, vertex) in content.vertices.iter_mut().enumerate() {
            let id = self
                .vertex_by_number(vertex.number)
                .expect("a vertex of the content is a vertex of the cage");
            let moved = motion.apply_point(old_positions[k]);
            vertex.position = match view.symmetry_of(Element::Vertex(id)) {
                Some(symmetry) => {
                    let site = old_groups[symmetry].site(old_positions[k]);
                    new_groups[symmetry].snapped(site, moved)
                }
                None => moved,
            };
        }
        for (symmetry, first, second) in seam_partners {
            let turned = new_groups[symmetry]
                .transform(1)
                .apply_point(content.vertices[first].position);
            content.vertices[second].position = turned;
        }
        if motion.is_mirror() {
            for face in &mut content.faces {
                face.vertices.reverse();
            }
        }
        content.symmetries = self
            .symmetries()
            .iter()
            .zip(carried)
            .map(|(symmetry, kind)| Symmetry::new(symmetry.component(), kind))
            .collect();
        Cage::from_content(&content).expect("the numbers of a cage resolve in its own content")
    }
}

/// The group of a symmetry carried by `motion`: the planes and the axis are the images, and under a reflection the
/// direction of the axis is reversed.
fn carried_kind(kind: &SymmetryKind, motion: &Transform) -> SymmetryKind {
    let image = |frame: &Frame, z: Vec3| {
        Frame::new(motion.apply_point(frame.origin()), z, motion.apply_direction(frame.x()))
            .expect("the image of a frame under a similarity is a frame")
    };
    match kind {
        SymmetryKind::Mirror { planes } => {
            let planes: Vec<Plane> = planes
                .iter()
                .map(|plane| Plane::new(image(plane.frame(), motion.apply_direction(plane.frame().z()))))
                .collect();
            SymmetryKind::mirror(&planes).expect("the images of mutually perpendicular planes are")
        }
        SymmetryKind::Radial { axis, count } => {
            let z = motion.apply_direction(axis.z());
            let z = if motion.is_mirror() { z * -1.0 } else { z };
            SymmetryKind::radial(image(axis, z), *count).expect("the image of a radial symmetry is one")
        }
    }
}
