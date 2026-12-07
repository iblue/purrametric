//! The mesh of the display as the text of an OBJ file: Export Mesh of the surface.

use std::fmt::Write;

use crate::display::SurfaceMesh;

impl SurfaceMesh {
    /// The meshes of all faces as the text of an OBJ file: per face a group `g face k` with its points (`v`), their
    /// normals (`vn`) and its triangles (`f a//a b//b c//c`), the indices counted over the whole file from 1. The
    /// triangles run counter-clockwise seen from the side the normals point to. The text is the same for the same mesh.
    ///
    /// # Cost
    /// O(points + triangles), one allocation that grows.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a surface");
    /// let mesh = layout.mesh(&complex, 1);
    /// let text = mesh.to_obj();
    /// assert_eq!(text.lines().filter(|line| line.starts_with("f ")).count(), mesh.triangle_count());
    /// ```
    pub fn to_obj(&self) -> String {
        let mut text = String::from("# purrametric surface\n");
        let mut first = 1usize;
        for (k, face) in self.faces.iter().enumerate() {
            writeln!(text, "g face {k}").expect("writing to a string does not fail");
            for p in &face.positions {
                writeln!(text, "v {} {} {}", p.x, p.y, p.z).expect("writing to a string does not fail");
            }
            for n in &face.normals {
                writeln!(text, "vn {} {} {}", n.x, n.y, n.z).expect("writing to a string does not fail");
            }
            for triangle in &face.triangles {
                let [a, b, c] = triangle.map(|index| first + index as usize);
                writeln!(text, "f {a}//{a} {b}//{b} {c}//{c}").expect("writing to a string does not fail");
            }
            first += face.positions.len();
        }
        text
    }
}
