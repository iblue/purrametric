//! The exchange of cages as OBJ: Import Mesh reads the faces of a file as a cage, Export Mesh writes a cage.
//!
//! The reader takes the lines `v` and `f` and ignores every other line. A vertex is `v x y z` (more numbers, a weight
//! or a colour, are ignored); a face is `f` with three or more vertices, each `i`, `i/t`, `i//n` or `i/t/n`, where only
//! `i` is used: a positive number counts from the first vertex of the file, a negative one back from the last vertex
//! defined so far. Numbers are read by the standard decimal reader, which rounds correctly and so reads the same text
//! to the same number on every machine.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

use pm_numerics::{
    Comparison, DisjointSets, LINEAR_RESOLUTION, Vec3, compare_with_tolerance, total_order_key,
};

use crate::builder::{Built, CageBuilder};
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageFaceId, CageVertexId};
use crate::ops::Outcome;
use crate::ops::support::checked;
use crate::sharpness::{FACE_SIDES_MAX, Sharpness};
use crate::source::GeometrySource;

/// What the reader of an OBJ file does besides reading faces.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObjOptions {
    /// Vertices of the file that lie at one place (within the linear resolution) but have different indices are welded,
    /// and the edges that two faces that did not share vertex indices now share become creases: the faces were
    /// separate surfaces that meet, and the edge between them is where one ends and the other begins.
    pub creases_at_unwelded_edges: bool,
}

/// Why an OBJ file is no cage. The lines are numbered from 1 in the file; a face is named by the line it is on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ObjError {
    /// A vertex line without three finite numbers.
    BadVertex {
        /// The line.
        line: usize,
    },
    /// A face line with an entry that is no index (not an integer, or 0).
    BadFace {
        /// The line.
        line: usize,
    },
    /// A face with fewer than three vertices.
    FaceTooSmall {
        /// The line.
        line: usize,
    },
    /// A face with more than [`FACE_SIDES_MAX`] vertices.
    FaceTooLarge {
        /// The line.
        line: usize,
    },
    /// A face that has a vertex twice (after the welding of the vertices at one place, if that is asked for).
    FaceRepeatsVertex {
        /// The line.
        line: usize,
    },
    /// A face index that names no vertex.
    IndexOutOfRange {
        /// The line.
        line: usize,
        /// The index as written.
        index: i64,
    },
    /// An edge that more than two faces share, or the faces around a vertex that are not one fan: the lines of the faces
    /// concerned.
    NotManifold {
        /// The lines of the faces, ascending.
        lines: Vec<usize>,
    },
    /// Two faces that share an edge and cannot be turned to run through it in opposite directions together with the
    /// faces between them: the surface has no orientation (a Möbius strip).
    NotOrientable {
        /// The lines of the two faces.
        lines: [usize; 2],
    },
    /// The faces make no valid cage for another reason: a valence or a position the cage does not allow.
    Invalid(CageError),
}

/// The faces of an OBJ file: vertices that faces use, faces oriented consistently, and the edges that are creases.
///
/// Invariant: every face has 3 to [`FACE_SIDES_MAX`] distinct vertices, indices into `positions`, and every vertex is
/// used by a face; the faces of each component are oriented as its first face; the faces make a valid cage
/// ([`ObjMesh::to_cage`] succeeds). Established by [`ObjMesh::parse`], the only constructor.
///
/// # Cost
/// 24 bytes per vertex and about 24 per corner.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjMesh {
    positions: Vec<Vec3>,
    faces: Vec<Vec<u32>>,
    lines: Vec<usize>,
    creases: Vec<[u32; 2]>,
}

/// One face as read: the vertices as written, and where it was.
struct RawFace {
    corners: Vec<usize>,
    line: usize,
}

impl ObjMesh {
    /// Reads the faces of an OBJ text.
    ///
    /// The vertices that no face uses are dropped. A polygon of any size up to [`FACE_SIDES_MAX`] is one face. The faces
    /// of every connected component are turned to run as its first face does. With
    /// [`ObjOptions::creases_at_unwelded_edges`] the vertices at one place are welded first, and the edges that arise
    /// from two edges of the file become creases.
    ///
    /// # Parameters
    /// - `text`: the content of the file.
    /// - `options`: what to do besides reading.
    ///
    /// # Errors
    /// [`ObjError::BadVertex`], [`ObjError::BadFace`], [`ObjError::FaceTooSmall`], [`ObjError::FaceTooLarge`],
    /// [`ObjError::FaceRepeatsVertex`] and [`ObjError::IndexOutOfRange`] for the line at fault;
    /// [`ObjError::NotManifold`] and [`ObjError::NotOrientable`] naming the faces; [`ObjError::Invalid`] for the rest.
    ///
    /// # Cost
    /// O(n log n) for n lines and corners.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{ObjMesh, ObjOptions};
    ///
    /// let text = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nf 1//1 2//1 3//1 4//1\n";
    /// let mesh = ObjMesh::parse(text, &ObjOptions::default()).expect("a quad");
    /// let cage = mesh.to_cage();
    /// assert_eq!((cage.vertex_count(), cage.face_count()), (4, 1));
    /// ```
    pub fn parse(text: &str, options: &ObjOptions) -> Result<ObjMesh, ObjError> {
        let (positions, raw) = read(text)?;
        // The vertices that faces use, numbered in the order of the file.
        let mut used = vec![false; positions.len()];
        for face in &raw {
            for &corner in &face.corners {
                used[corner] = true;
            }
        }
        let mut compact = vec![usize::MAX; positions.len()];
        let mut kept: Vec<Vec3> = Vec::new();
        for (index, position) in positions.iter().enumerate() {
            if used[index] {
                compact[index] = kept.len();
                kept.push(*position);
            }
        }
        let file_faces: Vec<RawFace> = raw
            .into_iter()
            .map(|face| RawFace {
                corners: face.corners.iter().map(|&c| compact[c]).collect(),
                line: face.line,
            })
            .collect();

        // The vertices at one place, welded, and the edges of the file that become one.
        let weld: Vec<usize> = if options.creases_at_unwelded_edges {
            weld_map(&kept)
        } else {
            (0..kept.len()).collect()
        };
        let mut faces: Vec<RawFace> = Vec::with_capacity(file_faces.len());
        for face in &file_faces {
            let corners: Vec<usize> = face.corners.iter().map(|&c| weld[c]).collect();
            let distinct: BTreeSet<usize> = corners.iter().copied().collect();
            if distinct.len() != corners.len() {
                return Err(ObjError::FaceRepeatsVertex { line: face.line });
            }
            faces.push(RawFace {
                corners,
                line: face.line,
            });
        }
        let creases = if options.creases_at_unwelded_edges {
            crease_edges(&file_faces, &weld)
        } else {
            Vec::new()
        };

        orient(&mut faces)?;

        // The welded vertices are gone: number the remaining ones in the order of the file.
        let mut survivor = vec![usize::MAX; kept.len()];
        let mut positions: Vec<Vec3> = Vec::new();
        for (index, &image) in weld.iter().enumerate() {
            if image == index {
                survivor[index] = positions.len();
                positions.push(kept[index]);
            }
        }
        let renumber = |corner: usize| survivor[corner] as u32;
        let mesh = ObjMesh {
            positions,
            lines: faces.iter().map(|face| face.line).collect(),
            faces: faces
                .iter()
                .map(|face| face.corners.iter().map(|&c| renumber(c)).collect())
                .collect(),
            creases: creases
                .into_iter()
                .map(|[a, b]| [renumber(a), renumber(b)])
                .collect(),
        };
        mesh.validate()?;
        Ok(mesh)
    }

    /// The vertices of the mesh.
    pub fn positions(&self) -> &[Vec3] {
        &self.positions
    }

    /// The faces of the mesh as indices into [`ObjMesh::positions`], oriented.
    pub fn faces(&self) -> &[Vec<u32>] {
        &self.faces
    }

    /// The edges that are creases, as pairs of indices into [`ObjMesh::positions`], the smaller first.
    pub fn creases(&self) -> &[[u32; 2]] {
        &self.creases
    }

    /// The cage of the mesh: its vertices and faces numbered in the order of the file, its creases tagged.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{ObjMesh, ObjOptions};
    ///
    /// let text = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    /// let cage = ObjMesh::parse(text, &ObjOptions::default()).expect("a triangle").to_cage();
    /// assert_eq!(cage.check(), Ok(()));
    /// ```
    pub fn to_cage(&self) -> Cage {
        let mut builder = CageBuilder::new(&Cage::new());
        self.add_to(&mut builder);
        builder.finish().cage
    }

    /// Adds the mesh to a builder as new components.
    ///
    /// # Returns
    /// The faces the builder made for the faces of the mesh, in their order.
    pub(crate) fn add_to(&self, builder: &mut CageBuilder) -> Vec<CageFaceId> {
        let vertices: Vec<CageVertexId> = self.positions.iter().map(|&p| builder.add_vertex(p)).collect();
        let faces: Vec<CageFaceId> = self
            .faces
            .iter()
            .map(|face| {
                let corners: Vec<CageVertexId> = face.iter().map(|&c| vertices[c as usize]).collect();
                builder.add_face(&corners)
            })
            .collect();
        for &[a, b] in &self.creases {
            let edge = builder
                .edge_between(vertices[a as usize], vertices[b as usize])
                .expect("a crease lies on an edge of a face");
            builder.set_sharpness(edge, Sharpness::Crease);
        }
        faces
    }

    /// Checks that the mesh makes a valid cage, naming the lines of the faces at fault.
    fn validate(&self) -> Result<(), ObjError> {
        let cage = self.to_cage();
        let lines_at = |vertex: CageVertexId| -> Vec<usize> {
            let mut lines: Vec<usize> = cage
                .faces()
                .filter(|(_, face)| face.corners().contains(&vertex))
                .map(|(_, face)| self.lines[face.number() as usize - 1])
                .collect();
            lines.sort_unstable();
            lines
        };
        let lines_at_edge = |edge| -> Vec<usize> {
            let [a, b] = cage.edge(edge).vertices();
            let mut lines: Vec<usize> = cage
                .faces()
                .filter(|(_, face)| face.corners().contains(&a) && face.corners().contains(&b))
                .map(|(_, face)| self.lines[face.number() as usize - 1])
                .collect();
            lines.sort_unstable();
            lines
        };
        match cage.check() {
            Ok(()) => Ok(()),
            Err(CageError::VertexNotAFan(vertex)) => Err(ObjError::NotManifold {
                lines: lines_at(vertex),
            }),
            Err(CageError::EdgeTooManyFaces(edge)) => Err(ObjError::NotManifold {
                lines: lines_at_edge(edge),
            }),
            Err(other) => Err(ObjError::Invalid(other)),
        }
    }
}

/// Reads the vertices and the faces of a text.
fn read(text: &str) -> Result<(Vec<Vec3>, Vec<RawFace>), ObjError> {
    let mut positions: Vec<Vec3> = Vec::new();
    let mut faces: Vec<RawFace> = Vec::new();
    let mut lines = text.lines().enumerate();
    while let Some((number, first)) = lines.next() {
        let line = number + 1;
        // A line that ends in a backslash goes on in the next one.
        let mut joined = String::new();
        let mut current = first;
        loop {
            let content = current.split('#').next().unwrap_or("");
            match content.trim_end().strip_suffix('\\') {
                Some(head) => {
                    joined.push_str(head);
                    joined.push(' ');
                    match lines.next() {
                        Some((_, next)) => current = next,
                        None => break,
                    }
                }
                None => {
                    joined.push_str(content);
                    break;
                }
            }
        }
        let mut words = joined.split_whitespace();
        match words.next() {
            Some("v") => {
                let numbers: Vec<Option<f64>> = words
                    .take(3)
                    .map(|word| word.parse::<f64>().ok().filter(|number| number.is_finite()))
                    .collect();
                let [Some(x), Some(y), Some(z)] = numbers[..] else {
                    return Err(ObjError::BadVertex { line });
                };
                positions.push(Vec3::new(x, y, z));
            }
            Some("f") => {
                let mut corners: Vec<usize> = Vec::new();
                for word in words {
                    let index = word.split('/').next().unwrap_or("");
                    let Ok(index) = index.parse::<i64>() else {
                        return Err(ObjError::BadFace { line });
                    };
                    // The other entries of a corner are indices of other kinds; they must read, and are not used.
                    if word
                        .split('/')
                        .skip(1)
                        .any(|part| !part.is_empty() && part.parse::<i64>().is_err())
                        || word.split('/').count() > 3
                    {
                        return Err(ObjError::BadFace { line });
                    }
                    let resolved = if index > 0 {
                        index - 1
                    } else if index < 0 {
                        positions.len() as i64 + index
                    } else {
                        return Err(ObjError::BadFace { line });
                    };
                    if resolved < 0 {
                        return Err(ObjError::IndexOutOfRange { line, index });
                    }
                    corners.push(resolved as usize);
                }
                if corners.len() < 3 {
                    return Err(ObjError::FaceTooSmall { line });
                }
                if corners.len() > FACE_SIDES_MAX {
                    return Err(ObjError::FaceTooLarge { line });
                }
                faces.push(RawFace { corners, line });
            }
            _ => {}
        }
    }
    for face in &faces {
        if let Some(&beyond) = face.corners.iter().find(|&&c| c >= positions.len()) {
            return Err(ObjError::IndexOutOfRange {
                line: face.line,
                index: beyond as i64 + 1,
            });
        }
        let distinct: BTreeSet<usize> = face.corners.iter().copied().collect();
        if distinct.len() != face.corners.len() {
            return Err(ObjError::FaceRepeatsVertex { line: face.line });
        }
    }
    Ok((positions, faces))
}

/// For every vertex the smallest vertex at its place (within the linear resolution, transitively).
fn weld_map(positions: &[Vec3]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..positions.len()).collect();
    order.sort_by_key(|&i| (total_order_key(positions[i].x), i));
    let mut sets = DisjointSets::new(positions.len());
    for (rank, &i) in order.iter().enumerate() {
        for &j in &order[rank + 1..] {
            if compare_with_tolerance(positions[j].x, positions[i].x, LINEAR_RESOLUTION) == Comparison::Greater {
                break;
            }
            if positions[i].coincides(positions[j], LINEAR_RESOLUTION) {
                sets.union(i, j);
            }
        }
    }
    // The root of a set is its smallest member.
    (0..positions.len()).map(|i| sets.find(i)).collect()
}

/// The edges (as pairs of welded vertices) that arise from more than one edge of the file.
fn crease_edges(file_faces: &[RawFace], weld: &[usize]) -> Vec<[usize; 2]> {
    let mut sources: BTreeMap<[usize; 2], BTreeSet<[usize; 2]>> = BTreeMap::new();
    for face in file_faces {
        let n = face.corners.len();
        for k in 0..n {
            let (a, b) = (face.corners[k], face.corners[(k + 1) % n]);
            let file = if a < b { [a, b] } else { [b, a] };
            let (wa, wb) = (weld[a], weld[b]);
            if wa == wb {
                continue;
            }
            let welded = if wa < wb { [wa, wb] } else { [wb, wa] };
            sources.entry(welded).or_default().insert(file);
        }
    }
    sources
        .into_iter()
        .filter(|(_, files)| files.len() > 1)
        .map(|(edge, _)| edge)
        .collect()
}

/// Turns the faces of every component to run as its first face does.
///
/// # Errors
/// [`ObjError::NotManifold`] for an edge with more than two faces; [`ObjError::NotOrientable`] for two faces of an edge
/// that no turning of the component makes run in opposite directions.
fn orient(faces: &mut [RawFace]) -> Result<(), ObjError> {
    // The faces on every edge, with the direction each runs through it.
    let mut edges: BTreeMap<[usize; 2], Vec<(usize, bool)>> = BTreeMap::new();
    for (index, face) in faces.iter().enumerate() {
        let n = face.corners.len();
        for k in 0..n {
            let (a, b) = (face.corners[k], face.corners[(k + 1) % n]);
            edges
                .entry(if a < b { [a, b] } else { [b, a] })
                .or_default()
                .push((index, a < b));
        }
    }
    let mut sets = DisjointSets::new(faces.len());
    for sides in edges.values() {
        match sides.as_slice() {
            [_] => {}
            &[(f, forward_f), (g, forward_g)] => sets.union_oriented(f, g, forward_f != forward_g),
            _ => {
                let mut lines: Vec<usize> = sides.iter().map(|&(face, _)| faces[face].line).collect();
                lines.sort_unstable();
                lines.dedup();
                return Err(ObjError::NotManifold { lines });
            }
        }
    }
    for sides in edges.values() {
        if let &[(f, forward_f), (g, forward_g)] = sides.as_slice() {
            let ((_, flip_f), (_, flip_g)) = (sets.find_oriented(f), sets.find_oriented(g));
            // After the turning the two must run in opposite directions.
            if (forward_f != flip_f) == (forward_g != flip_g) {
                return Err(ObjError::NotOrientable {
                    lines: [faces[f].line, faces[g].line],
                });
            }
        }
    }
    for (index, face) in faces.iter_mut().enumerate() {
        if sets.find_oriented(index).1 {
            face.corners.reverse();
        }
    }
    Ok(())
}

impl Cage {
    /// The cage of the faces of an OBJ text: Import Mesh as a function.
    ///
    /// # Parameters
    /// - `text`: the content of the file.
    /// - `options`: see [`ObjOptions`].
    ///
    /// # Errors
    /// See [`ObjMesh::parse`].
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{Cage, ObjOptions};
    ///
    /// let text = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n";
    /// let cage = Cage::from_obj(text, &ObjOptions::default()).expect("a quad");
    /// assert_eq!(cage.face_count(), 1);
    /// ```
    pub fn from_obj(text: &str, options: &ObjOptions) -> Result<Cage, ObjError> {
        Ok(ObjMesh::parse(text, options)?.to_cage())
    }

    /// The cage as an OBJ text: Export Mesh of the cage.
    ///
    /// Vertices and faces are written in the order of their numbers, each after a comment line with its number
    /// (`# vertex 7`, `# face 3`); the edges that carry a tag follow as comments (`# edge 12 crease 3 4`, the numbers
    /// of the two vertices). The text is the same for the same cage. Reading it back gives the same positions and the
    /// same faces, numbered 1 up in the order written.
    ///
    /// # Cost
    /// O(elements log elements).
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{Cage, ObjOptions};
    ///
    /// let text = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    /// let cage = Cage::from_obj(text, &ObjOptions::default()).expect("a triangle");
    /// let written = cage.to_obj();
    /// assert!(written.contains("# vertex 1\nv 0 0 0\n"));
    /// assert!(written.contains("# face 1\nf 1 2 3\n"));
    /// ```
    pub fn to_obj(&self) -> String {
        let mut vertices: Vec<(u32, CageVertexId)> = self.vertices().map(|(id, v)| (v.number(), id)).collect();
        vertices.sort_unstable();
        let position_in_file: BTreeMap<CageVertexId, usize> =
            vertices.iter().enumerate().map(|(k, &(_, id))| (id, k + 1)).collect();
        let mut text = String::new();
        let mut write = |line: std::fmt::Arguments<'_>| {
            text.write_fmt(line).expect("writing to a string does not fail");
            text.push('\n');
        };
        write(format_args!("# purrametric cage"));
        for &(number, id) in &vertices {
            let position = self.vertex(id).position();
            write(format_args!("# vertex {number}"));
            write(format_args!("v {} {} {}", position.x, position.y, position.z));
        }
        let mut faces: Vec<(u32, CageFaceId)> = self.faces().map(|(id, f)| (f.number(), id)).collect();
        faces.sort_unstable();
        for &(number, id) in &faces {
            let corners: Vec<String> = self
                .face(id)
                .corners()
                .iter()
                .map(|corner| position_in_file[corner].to_string())
                .collect();
            write(format_args!("# face {number}"));
            write(format_args!("f {}", corners.join(" ")));
        }
        let mut edges: Vec<(u32, [usize; 2], Sharpness)> = self
            .edges()
            .filter(|(_, e)| e.sharpness() != Sharpness::Smooth)
            .map(|(_, e)| {
                let [a, b] = e.vertices();
                (e.number(), [position_in_file[&a], position_in_file[&b]], e.sharpness())
            })
            .collect();
        edges.sort_by_key(|&(number, _, _)| number);
        for (number, [a, b], sharpness) in edges {
            match sharpness {
                Sharpness::Crease => write(format_args!("# edge {number} crease {a} {b}")),
                Sharpness::Semi(steps) => write(format_args!("# edge {number} semi {steps} {a} {b}")),
                Sharpness::Smooth => {}
            }
        }
        text
    }
}

/// Runs the tool Import Mesh: the faces of the mesh are added as components. They are what the tool created, and
/// their faces are left selected.
///
/// # Errors
/// The violations of [`Cage::check`] that the sum of the cages has: a position outside the model space cannot arise,
/// the mesh was validated.
pub(crate) fn run(cage: &Cage, mesh: &ObjMesh, _context: &dyn GeometrySource) -> Result<Outcome, CageError> {
    let mut builder = CageBuilder::new(cage);
    let faces = mesh.add_to(&mut builder);
    let built: Built = builder.finish();
    let selection = Elements {
        faces,
        ..Elements::default()
    };
    checked(built, selection)
}
