//! The scene a part of the interoperation tests is built in: a [`Part`] to which features are added one after the other,
//! each regenerated, and the lookups that make the references of the next feature from the state the last one left.
//!
//! A reference is made the way the application makes it: from the state, by the name of the object. The objects are
//! found by what a user would point at (a Face made by a feature, an Edge near a place), never by their position in a
//! list of the kernel.

use std::sync::Arc;

use pm_features::{
    BasePlane, ExtrudeExtent, ExtrudeFeature, ExtrudeStart, Feature, FeatureError, FeaturesReference, Located, Part,
    PlaneChoice, PlaneDefinition, PlaneFeature, ProfileResult, SketchFeature, State, SubdFeature, ToolOperation,
};
use pm_geometry::CurveEval;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::Vec3;
use pm_sketch::{ArcEntity, CircleEntity, EntityGeometry, LineEntity, Sketch, SketchEdit, SketchRef};
use pm_subd::{Cage, SubdFaces};
use pm_topology::{EdgeId, FaceId};

use crate::runner::BugFiles;

/// The distance within which the middle of an Edge counts as the place a case points at, in mm: larger than the error
/// of a place read off the cage, smaller than the spacing of the Edges of a cage of three faces per direction.
pub(super) const PICK_RADIUS: f64 = 0.6;

/// Whether two numbers along an axis are the same place within [`PICK_RADIUS`].
pub(super) fn near(a: f64, b: f64) -> bool {
    Vec3::new(a, 0.0, 0.0).coincides(Vec3::new(b, 0.0, 0.0), PICK_RADIUS)
}

/// The scene a part is built in.
///
/// Invariant: every feature but the last one inserted by [`Scene::push`] has regenerated without failing.
pub(super) struct Scene {
    /// The part.
    pub(super) part: Part,
}

impl Scene {
    /// An empty part.
    pub(super) fn new() -> Scene {
        let sink = Arc::new(BugFiles::new(
            std::env::temp_dir().join("purrametric-subd-interop-bugs"),
            "subd-interop".to_string(),
        ));
        Scene { part: Part::new(sink) }
    }

    /// The index of the last feature.
    ///
    /// # Preconditions
    /// The part has a feature.
    pub(super) fn last(&self) -> usize {
        self.part.features().len() - 1
    }

    /// The state after the feature at `at`.
    ///
    /// # Preconditions
    /// The feature regenerated.
    pub(super) fn state_at(&self, at: usize) -> &State {
        self.part.state_after(at).expect("the feature regenerated")
    }

    /// The state after the last feature.
    ///
    /// # Preconditions
    /// The last feature regenerated.
    pub(super) fn state(&self) -> &State {
        self.state_at(self.last())
    }

    /// Inserts `feature` at the end and regenerates it: its index, or the error it fails with. A feature that fails
    /// stays in the part, which is how the part of a test that expects the failure ends.
    pub(super) fn push(&mut self, feature: Feature) -> Result<usize, FeatureError> {
        let at = self.part.insert(feature);
        self.part.regenerate(at).map(|()| at).map_err(|failure| failure.error)
    }

    /// The name for a new feature of kind `kind`.
    pub(super) fn name(&mut self, kind: Token) -> Name {
        self.part.new_feature_name(kind)
    }

    /// Inserts a Subd feature with `cage` and the option `faces`; its index.
    ///
    /// # Preconditions
    /// The cage converts.
    pub(super) fn subd(&mut self, cage: &Cage, faces: SubdFaces) -> usize {
        let name = self.name(Token::Subd);
        self.push(Feature::Subd(SubdFeature::new(name, Arc::new(cage.clone()), faces)))
            .expect("the cage converts")
    }

    /// Inserts a sketch with `edits` on `plane`: its index and the names the edits created.
    ///
    /// # Preconditions
    /// The edits solve.
    pub(super) fn sketch(&mut self, plane: PlaneChoice, edits: &[SketchEdit]) -> (usize, Vec<Vec<Name>>) {
        let name = self.name(Token::Sketch);
        let (sketch, created) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
            .edit(edits)
            .expect("the sketch solves");
        let at = self
            .push(Feature::Sketch(SketchFeature::new(name, plane, false, sketch)))
            .expect("the sketch regenerates");
        (at, created)
    }

    /// Edits the sketch at `at` with `edits`, which may name what it holds (the points a derivation yielded), and
    /// regenerates it: the names the edits created.
    ///
    /// # Preconditions
    /// The feature at `at` is the last one and a sketch in a plane; the edits solve.
    pub(super) fn edit_sketch(&mut self, at: usize, edits: &[SketchEdit]) -> Vec<Vec<Name>> {
        assert_eq!(at, self.last(), "only the last feature is edited");
        let Feature::Sketch(feature) = self.part.features()[at].clone() else {
            panic!("a sketch feature")
        };
        let solved = self
            .state_at(at)
            .sketch(feature.header().name())
            .expect("the feature is a sketch")
            .sketch
            .clone();
        let (sketch, created) = solved.edit(edits).expect("the sketch solves");
        let name = feature.header().name().clone();
        self.part.replace(
            at,
            Feature::Sketch(SketchFeature::placed(name, feature.placement().clone(), sketch)),
        );
        self.part.regenerate(at).expect("the sketch regenerates");
        created
    }

    /// The names of the points of the sketch at `at` other than its origin, in the order of the sketch.
    pub(super) fn point_names(&self, at: usize) -> Vec<Name> {
        let sketch = &self
            .state_at(at)
            .sketch(self.part.features()[at].name())
            .expect("the feature is a sketch")
            .sketch;
        sketch
            .points()
            .filter(|&(id, _)| id != sketch.origin())
            .map(|(_, point)| point.name.clone())
            .collect()
    }

    /// The reference to the region `region` of the sketch at `at`.
    ///
    /// # Preconditions
    /// The sketch has the region.
    pub(super) fn region(&self, at: usize, region: usize) -> Reference {
        let state = self.state_at(at);
        let entry = state
            .sketch(self.part.features()[at].name())
            .expect("the feature is a sketch");
        Reference::new(state, entry.regions[region].name.clone()).expect("the region exists")
    }

    /// The reference to the object `name` of the state after the last feature.
    ///
    /// # Preconditions
    /// The object exists and its name is not ambiguous.
    pub(super) fn reference(&self, name: Name) -> Reference {
        Reference::new(self.state(), name).expect("the object exists")
    }

    /// Extrudes the first region of the sketch at `sketch` by `extent`, starting `start` from the sketch, and does
    /// `operation` with it.
    pub(super) fn extrude(
        &mut self,
        sketch: usize,
        extent: ExtrudeExtent,
        start: ExtrudeStart,
        operation: ToolOperation,
    ) -> Result<usize, FeatureError> {
        let region = self.region(sketch, 0);
        let name = self.name(Token::Extrude);
        self.push(Feature::Extrude(
            ExtrudeFeature::new(name, vec![region], extent, false, ProfileResult::Solid(operation)).with_start(start),
        ))
    }

    /// The reference to the object `name` of the state after the feature at `at`.
    ///
    /// # Preconditions
    /// The object exists there and its name is not ambiguous.
    pub(super) fn reference_in(&self, at: usize, name: Name) -> Reference {
        Reference::new(self.state_at(at), name).expect("the object exists")
    }

    /// The names of the entities of the sketch at `at`, in the order of the sketch.
    pub(super) fn entity_names(&self, at: usize) -> Vec<Name> {
        self.state_at(at)
            .sketch(self.part.features()[at].name())
            .expect("the feature is a sketch")
            .sketch
            .entities()
            .map(|(_, entity)| entity.name.clone())
            .collect()
    }

    /// The Faces of the state after the last feature whose names have the role `role`, as references.
    pub(super) fn faces_with_role(&self, role: Token) -> Vec<Reference> {
        self.state()
            .world()
            .faces()
            .iter()
            .map(|(_, face)| face.name().clone())
            .filter(|name| matches!(name.body(), NameBody::Created { role: r, .. } if *r == role))
            .map(|name| self.reference(name))
            .collect()
    }

    /// The reference to the body number `body` of the state after the last feature, in the order of its bodies.
    ///
    /// # Preconditions
    /// The state has so many bodies.
    pub(super) fn body(&self, body: usize) -> Reference {
        let state = self.state();
        let id = state.bodies()[body];
        self.reference(state.world().body(id).name().clone())
    }

    /// The Faces of the state after the last feature that the feature at `feature` created, as references.
    pub(super) fn faces_created_by(&self, feature: usize) -> Vec<Reference> {
        let creator = self.part.features()[feature].name().clone();
        let state = self.state();
        state
            .world()
            .faces()
            .iter()
            .map(|(_, face)| face.name().clone())
            .filter(|name| matches!(name.body(), NameBody::Created { creator: c, .. } if *c == creator))
            .map(|name| self.reference(name))
            .collect()
    }

    /// Every Face of the body number `body`, as references.
    ///
    /// # Preconditions
    /// The state has so many bodies.
    pub(super) fn faces_of(&self, body: usize) -> Vec<Reference> {
        let state = self.state();
        let id = state.bodies()[body];
        state
            .world()
            .body(id)
            .faces()
            .map(|face| self.reference(state.name_of(Located::Face(face.id()))))
            .collect()
    }

    /// The Edges of the state after the last feature that satisfy `keep`, each with the middle of its curve: those of
    /// the shape `lanes` Lanes (two between Faces, one on a boundary) that lie within `radius` of `place`.
    fn edges_near(&self, lanes: usize, sharp: bool, place: Vec3, radius: f64) -> Vec<EdgeId> {
        let world = self.state().world();
        world
            .edges()
            .iter()
            .map(|(id, _)| id)
            .filter(|&id| {
                let edge = world.edge(id);
                edge.lanes().count() == lanes
                    && (!sharp || !edge.is_smooth())
                    && edge
                        .curve()
                        .eval(0.5 * (edge.t0() + edge.t1()))
                        .coincides(place, radius)
            })
            .collect()
    }

    /// The reference to the one Edge between two Faces that is not smooth (a crease, a corner between Faces) whose
    /// middle lies within [`PICK_RADIUS`] of `place`.
    ///
    /// # Preconditions
    /// Exactly one Edge qualifies.
    pub(super) fn sharp_edge_near(&self, place: Vec3) -> Reference {
        let found = self.edges_near(2, true, place, PICK_RADIUS);
        assert_eq!(
            found.len(),
            1,
            "one sharp Edge near {place:?}, found {}; the middles of the sharp Edges are {:?}",
            found.len(),
            self.edges_near(2, true, place, f64::MAX)
                .into_iter()
                .map(|id| {
                    let edge = self.state().world().edge(id);
                    edge.curve().eval(0.5 * (edge.t0() + edge.t1()))
                })
                .collect::<Vec<_>>()
        );
        self.reference(self.state().name_of(Located::Edge(found[0])))
    }

    /// The references to every Edge between two Faces that is not smooth whose middle satisfies `keep`.
    pub(super) fn sharp_edges(&self, keep: impl Fn(Vec3) -> bool) -> Vec<Reference> {
        let world = self.state().world();
        let ids: Vec<EdgeId> = world
            .edges()
            .iter()
            .map(|(id, _)| id)
            .filter(|&id| {
                let edge = world.edge(id);
                edge.lanes().count() == 2 && !edge.is_smooth() && keep(edge.curve().eval(0.5 * (edge.t0() + edge.t1())))
            })
            .collect();
        ids.into_iter()
            .map(|id| self.reference(self.state().name_of(Located::Edge(id))))
            .collect()
    }

    /// The reference to the one Vertex of the state after the last feature within [`PICK_RADIUS`] of `place`.
    ///
    /// # Preconditions
    /// Exactly one Vertex qualifies.
    pub(super) fn vertex_near(&self, place: Vec3) -> Reference {
        let world = self.state().world();
        let found: Vec<_> = world
            .vertices()
            .iter()
            .filter(|(_, vertex)| vertex.point().coincides(place, PICK_RADIUS))
            .map(|(id, _)| id)
            .collect();
        assert_eq!(found.len(), 1, "one Vertex near {place:?}, found {}", found.len());
        self.reference(self.state().name_of(Located::Vertex(found[0])))
    }

    /// The references to every Edge with one Lane (a boundary of a sheet) whose middle satisfies `keep`.
    pub(super) fn boundary_edges(&self, keep: impl Fn(Vec3) -> bool) -> Vec<Reference> {
        let world = self.state().world();
        let ids: Vec<EdgeId> = world
            .edges()
            .iter()
            .map(|(id, _)| id)
            .filter(|&id| {
                let edge = world.edge(id);
                edge.lanes().count() == 1 && keep(edge.curve().eval(0.5 * (edge.t0() + edge.t1())))
            })
            .collect();
        ids.into_iter()
            .map(|id| self.reference(self.state().name_of(Located::Edge(id))))
            .collect()
    }

    /// The Faces of the state after the last feature with the average of the middles of their Edges: the centre of a
    /// Face as far as a case needs it to point at one.
    fn face_centres(&self) -> Vec<(FaceId, Vec3)> {
        let world = self.state().world();
        world
            .faces()
            .iter()
            .map(|(id, _)| id)
            .filter_map(|id| {
                let (edges, _) = world.edges_and_vertices(&[id]);
                if edges.is_empty() {
                    return None;
                }
                let sum = edges.iter().fold(Vec3::ZERO, |sum, &e| {
                    let edge = world.edge(e);
                    sum + edge.curve().eval(0.5 * (edge.t0() + edge.t1()))
                });
                Some((id, sum * (1.0 / edges.len() as f64)))
            })
            .collect()
    }

    /// The reference to the one Face of the state after the last feature whose centre lies within [`PICK_RADIUS`] of
    /// `place`.
    ///
    /// # Preconditions
    /// Exactly one Face qualifies.
    pub(super) fn face_near(&self, place: Vec3) -> Reference {
        let found = self.faces_within(place, PICK_RADIUS);
        assert_eq!(
            found.len(),
            1,
            "one Face near {place:?}, found {}; the centres of the Faces within three times as far are {:?}",
            found.len(),
            self.face_centres()
                .into_iter()
                .filter(|(_, c)| c.coincides(place, 3.0 * PICK_RADIUS))
                .map(|(_, c)| c)
                .collect::<Vec<_>>()
        );
        found.into_iter().next().expect("one Face")
    }

    /// The references to the Faces of the state after the last feature whose centres lie within `radius` of `place`.
    pub(super) fn faces_within(&self, place: Vec3, radius: f64) -> Vec<Reference> {
        let state = self.state();
        self.face_centres()
            .into_iter()
            .filter(|(_, centre)| centre.coincides(place, radius))
            .map(|(id, _)| self.reference(state.name_of(Located::Face(id))))
            .collect()
    }

    /// Inserts the construction plane parallel to `base` at `distance` along its normal; the choice of it for a sketch.
    pub(super) fn offset_plane(&mut self, base: BasePlane, distance: f64) -> PlaneChoice {
        let name = self.name(Token::Plane);
        let definition = PlaneDefinition::Offset {
            base: PlaneChoice::Base(base),
            distance,
            reverse: false,
        };
        self.push(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)))
            .expect("the plane regenerates");
        PlaneChoice::On(self.reference(name))
    }

    /// The part file of the scene.
    pub(super) fn file(&self) -> String {
        pm_api::file::write_part(&self.part)
    }
}

/// The edits of a rectangle of `width` along x and `height` along y about the centre (cx, cy): four points and four
/// lines.
pub(super) fn rectangle_edits(cx: f64, cy: f64, width: f64, height: f64) -> Vec<SketchEdit> {
    let (hx, hy) = (0.5 * width, 0.5 * height);
    let corners = [
        (cx - hx, cy - hy),
        (cx + hx, cy - hy),
        (cx + hx, cy + hy),
        (cx - hx, cy + hy),
    ];
    let at = |edit: usize| SketchRef::Created { edit, index: 0 };
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..corners.len() {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: at(i),
                end: at((i + 1) % corners.len()),
            }),
            construction: false,
        });
    }
    edits
}

/// The edits of a circle of `radius` about (cx, cy): its centre and the circle.
pub(super) fn circle_edits(cx: f64, cy: f64, radius: f64) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(cx, cy, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: SketchRef::Created { edit: 0, index: 0 },
                radius,
            }),
            construction: false,
        },
    ]
}

/// The edits of the half of a disc of `radius` about (cx, cy) on the side of positive x: the points, then the diameter
/// along y (the first line of the sketch, the axis of a revolution) and the arc over the right half.
pub(super) fn half_disc_edits(cx: f64, cy: f64, radius: f64) -> Vec<SketchEdit> {
    let points = [(cx, cy + radius), (cx, cy - radius), (cx, cy), (cx + radius, cy)];
    let at = |edit: usize| SketchRef::Created { edit, index: 0 };
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: at(0),
            end: at(1),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: at(2),
            start: at(1),
            mid: at(3),
            end: at(0),
        }),
        construction: false,
    });
    edits
}
