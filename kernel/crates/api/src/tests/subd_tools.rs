//! Tests of the tools of the open cage that take geometry of other features, request by request as the UI sends them,
//! on a part that has what they need: curves of a sketch (a line, an arc, an ellipse and a spline), a block with planar
//! Faces, cylinders, the body two crossing cylinders share (its Edges are intersection curves), and sheets of a spline
//! and of an ellipse (NURBS Faces with boundary Edges).

use pm_protocol::feature::{BooleanOperation, FeatureSpec, PlaneChoice};
use pm_protocol::model::{BodyView, CurveKind};
use pm_protocol::sketch::FrameView;
use pm_protocol::subd::{SubdAnchor, SubdCaps, SubdKind, SubdOp, SubdPlacement};

use super::subd_intersection_path::near_profile;
use super::subd_session::{Answer, Cage3, WORLD};
use super::*;

/// The Faces, Edges and Bodies of the part before the Subd feature, found by what they are.
pub(super) struct Model {
    pub(super) cage: Cage3,
    /// The line, the arc, the ellipse and the spline of the sketch of curves.
    pub(super) line: NameId,
    pub(super) arc: NameId,
    pub(super) ellipse: NameId,
    pub(super) spline: NameId,
    /// The line of a sketch on the plane y = 0 beside the start of the intersection curve: a short profile for a sweep
    /// along it ([`near_profile`]).
    pub(super) near_line: NameId,
    /// The sketch of the curves and its feature.
    pub(super) curves_sketch: NameId,
    /// The Faces: a planar one (the lid of the block, z = 10), the mantle of a cylinder of radius 20 about the y axis
    /// (y from 0 to 10), the Face of the sheet of the spline.
    pub(super) lid: NameId,
    pub(super) mantle: NameId,
    pub(super) spline_face: NameId,
    /// Edges by what their curve is, each with the number of Faces it has.
    pub(super) edges: Vec<(NameId, CurveKind, usize)>,
    /// The Face of the cylinder that is a flat end, and the Faces of the whole base view.
    pub(super) end_cap: NameId,
    pub(super) view: ModelView,
}

/// What the UI holds of the main view: its Faces by name and its Bodies, kept up by the views of the replies.
#[derive(Default)]
pub(super) struct Seen {
    faces: std::collections::BTreeMap<NameId, pm_protocol::model::FaceMesh>,
    bodies: Vec<BodyView>,
}

impl Seen {
    pub(super) fn take(&mut self, view: &ModelView) {
        if view.reset {
            self.faces.clear();
        }
        for gone in &view.removed_faces {
            self.faces.remove(gone);
        }
        for face in &view.faces {
            self.faces.insert(face.face, face.clone());
        }
        self.bodies = view.bodies.clone();
    }

    /// Inserts a feature at the end of the part and takes the main view of the reply.
    pub(super) fn insert(&mut self, ui: &mut Ui, spec: FeatureSpec) -> (PartView, Vec<ModelView>) {
        let (view, views) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        self.take(&views[0]);
        (view, views)
    }

    /// The cage of a new Subd feature at the end of the part of `ui`, opened, and the base view the UI then holds: the
    /// Faces and Bodies of the views taken so far, completed by the base view of the opening.
    pub(super) fn open(mut self, ui: Ui) -> (Cage3, ModelView) {
        let (cage, opened) = Cage3::open_in(ui);
        self.take(opened.views.first().expect("the base view"));
        let view = ModelView {
            faces: self.faces.values().cloned().collect(),
            bodies: self.bodies.clone(),
            ..opened.views[0].clone()
        };
        (cage, view)
    }
}

/// The line at y = `y` of the rectangle sketch.
pub(super) fn line_at_y(drawn: &SketchView, y: f64) -> NameId {
    let at_y = |point: NameId| drawn.points.iter().any(|p| p.name == point && p.position[1] == y);
    drawn
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntitySpec::Line { start, end } if at_y(start) && at_y(end)))
        .expect("the rectangle has a side at y")
        .name
}

/// One curve drawn into the open sketch; the name of the entity.
fn draw(ui: &mut Ui, ops: Vec<SketchOp>, entity_in: usize) -> NameId {
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    drawn.created[entity_in][0]
}

impl Model {
    pub(super) fn build() -> Model {
        use pm_protocol::sketch::SplineEndsSpec;
        let mut ui = Ui::new();
        let (region, drawn) = rectangle_on_top(&mut ui);
        let mut seen = Seen::default();
        // The block and the cylinder about the y axis, and the one about the x axis, whose crossing with the first is a
        // body of intersection curves.
        seen.insert(&mut ui, blind(vec![region], 10.0));
        seen.insert(&mut ui, full_turn(region, Some(line_at_x(&drawn, 0.0))));
        seen.insert(&mut ui, full_turn(region, Some(line_at_x(&drawn, 0.0))));
        let (_, views) = seen.insert(&mut ui, full_turn(region, Some(line_at_y(&drawn, 0.0))));
        let cylinders: Vec<NameId> = views[0]
            .bodies
            .iter()
            .filter(|b| b.solid && b.faces.len() == 3)
            .map(|b| b.name)
            .collect();
        assert_eq!(cylinders.len(), 3, "three cylinders");
        let (crossed, _) = seen.insert(
            &mut ui,
            FeatureSpec::Boolean {
                operation: BooleanOperation::Intersect {
                    bodies: vec![cylinders[0], cylinders[2]],
                },
            },
        );
        assert_eq!(
            crossed.features.last().expect("the intersection").status,
            FeatureStatus::Ok
        );
        // The sketch of curves.
        let (part_view, _) = seen.insert(
            &mut ui,
            FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
        );
        let curves_sketch = part_view.features.last().expect("the sketch").name;
        ui.send(RequestBody::OpenSketch {
            feature: curves_sketch,
            quality: None,
        });
        let line = draw(
            &mut ui,
            vec![
                SketchOp::AddPoint {
                    position: [30.0, 0.0, 0.0],
                },
                SketchOp::AddPoint {
                    position: [40.0, 5.0, 0.0],
                },
                SketchOp::AddEntity {
                    geometry: EntitySpec::Line {
                        start: created(0),
                        end: created(1),
                    },
                    construction: false,
                },
            ],
            2,
        );
        let arc = draw(&mut ui, arc_through([30.0, 10.0, 0.0]), 2);
        let ellipse = draw(
            &mut ui,
            vec![
                SketchOp::AddPoint {
                    position: [60.0, 30.0, 0.0],
                },
                SketchOp::AddPoint {
                    position: [70.0, 30.0, 0.0],
                },
                SketchOp::AddShape {
                    shape: ShapeSpec::Ellipse {
                        center: created(0),
                        major: created(1),
                        width: [65.0, 34.0, 0.0],
                    },
                    construction: false,
                },
            ],
            2,
        );
        let spline = draw(
            &mut ui,
            vec![
                SketchOp::AddPoint {
                    position: [0.0, 40.0, 0.0],
                },
                SketchOp::AddPoint {
                    position: [10.0, 50.0, 0.0],
                },
                SketchOp::AddPoint {
                    position: [20.0, 45.0, 0.0],
                },
                SketchOp::AddPoint {
                    position: [30.0, 55.0, 0.0],
                },
                SketchOp::AddEntity {
                    geometry: EntitySpec::InterpolatingSpline {
                        points: vec![created(0), created(1), created(2), created(3)],
                        ends: SplineEndsSpec::Open { start: None, end: None },
                        nodes: None,
                    },
                    construction: false,
                },
            ],
            4,
        );
        part(ui.send(RequestBody::FinishSketch { quality: None }));
        // The sheets of the spline and of the ellipse, 4 mm high.
        seen.insert(&mut ui, surface(vec![spline], 4.0));
        seen.insert(&mut ui, surface(vec![ellipse], 4.0));
        // The sketch of the profile beside the start of the intersection curve, on the plane y = 0 across the curve there:
        // the Front plane, whose x is X and y is Z.
        let (part_view, _) = seen.insert(
            &mut ui,
            FeatureSpec::Sketch {
                placement: PlaneChoice::Base {
                    plane: BasePlane::Front,
                },
                flip: false,
            },
        );
        let near_sketch = part_view.features.last().expect("the sketch").name;
        ui.send(RequestBody::OpenSketch {
            feature: near_sketch,
            quality: None,
        });
        let [near_from, near_to] = near_profile();
        let near_line = draw(
            &mut ui,
            vec![
                SketchOp::AddPoint {
                    position: [near_from.x, near_from.z, 0.0],
                },
                SketchOp::AddPoint {
                    position: [near_to.x, near_to.z, 0.0],
                },
                SketchOp::AddEntity {
                    geometry: EntitySpec::Line {
                        start: created(0),
                        end: created(1),
                    },
                    construction: false,
                },
            ],
            2,
        );
        part(ui.send(RequestBody::FinishSketch { quality: None }));
        let (cage, view) = seen.open(ui);
        let mut faces = Vec::new();
        let mut edges: Vec<(NameId, CurveKind, usize)> = Vec::new();
        for face in &view.faces {
            faces.push(face);
            for edge in &face.edges {
                match edges.iter_mut().find(|e| e.0 == edge.edge) {
                    Some(known) => known.2 += 1,
                    None => edges.push((edge.edge, edge.curve, 1)),
                }
            }
        }
        let by_text = |cage: &Cage3, name: NameId| cage.ui.text(name);
        let body_faces = |solid: bool, count: usize| -> Vec<NameId> {
            view.bodies
                .iter()
                .filter(|b| b.solid == solid && b.faces.len() == count)
                .flat_map(|b| b.faces.clone())
                .collect()
        };
        let planar = |face: NameId| view.faces.iter().any(|f| f.face == face && f.planar);
        let block = body_faces(true, 6);
        let lid = block
            .iter()
            .copied()
            .find(|&f| by_text(&cage, f).contains("· End("))
            .expect("the lid of the block");
        let cylinder = body_faces(true, 3);
        let mantle = cylinder.iter().copied().find(|&f| !planar(f)).expect("a mantle");
        let end_cap = cylinder.iter().copied().find(|&f| planar(f)).expect("an end");
        let sheets: Vec<&BodyView> = view.bodies.iter().filter(|b| !b.solid).collect();
        assert_eq!(sheets.len(), 2, "the sheet of the spline and the sheet of the ellipse");
        let spline_face = sheets
            .iter()
            .flat_map(|b| b.faces.iter().copied())
            .find(|&f| {
                view.faces
                    .iter()
                    .find(|m| m.face == f)
                    .is_some_and(|m| m.edges.iter().any(|e| e.curve == CurveKind::Nurbs))
            })
            .expect("the face of the spline");
        Model {
            cage,
            line,
            arc,
            ellipse,
            spline,
            near_line,
            curves_sketch,
            lid,
            mantle,
            spline_face,
            edges,
            end_cap,
            view,
        }
    }

    /// The Edges whose curve is of a kind, with the number of their Faces.
    pub(super) fn edges_of(&self, kind: CurveKind) -> Vec<(NameId, usize)> {
        self.edges.iter().filter(|e| e.1 == kind).map(|e| (e.0, e.2)).collect()
    }

    /// The Edge whose middle lies at `middle`.
    pub(super) fn edge_at(&self, middle: [f64; 3]) -> NameId {
        self.view
            .faces
            .iter()
            .flat_map(|f| f.edges.iter())
            .find(|e| e.middle.iter().zip(middle).all(|(a, b)| (a - b).abs() < 1e-6))
            .unwrap_or_else(|| panic!("an edge in the middle at {middle:?}"))
            .edge
    }

    /// The point of the Edge `edge` in the middle of its range.
    pub(super) fn middle_of(&self, edge: NameId) -> [f64; 3] {
        self.view
            .faces
            .iter()
            .flat_map(|f| f.edges.iter())
            .find(|e| e.edge == edge)
            .expect("an Edge of a Face of the view")
            .middle
    }

    /// A boundary Edge (one Face) of the sheet of the spline: its curve is a NURBS curve.
    pub(super) fn sheet_boundary(&self) -> NameId {
        self.edges_of(CurveKind::Nurbs)
            .into_iter()
            .find(|e| e.1 == 1)
            .expect("a boundary edge of a spline")
            .0
    }

    /// The faces of the cage in the answers of the UI: those created.
    pub(super) fn faces_created(answer: &Answer) -> usize {
        answer.created.iter().filter(|e| e.kind == SubdKind::Face).count()
    }
}

/// A plane of `faces` faces whose corner is at `origin`, `length` × `width` in the x and y directions.
pub(super) fn plane_at(origin: [f64; 3], length: f64, width: f64, faces: [u32; 2]) -> SubdOp {
    SubdOp::Plane {
        placement: SubdPlacement {
            frame: FrameView { origin, ..WORLD },
            anchor: SubdAnchor::Corner,
        },
        length,
        width,
        faces,
    }
}

#[test]
fn the_round_primitives_are_added_as_components_with_the_faces_their_counts_say() {
    let mut model = Model::build();
    let cage = &mut model.cage;
    let frame = |x: f64| FrameView {
        origin: [x, 0.0, 0.0],
        ..WORLD
    };
    let disc = cage.edit(vec![SubdOp::Disc {
        frame: frame(0.0),
        radius: 10.0,
        inner_radius: 0.0,
        faces_around: 8,
        rings: 1,
    }]);
    assert_eq!(Model::faces_created(&disc), 4 + 8, "a grid of 2 × 2 and a ring of 8");
    let cylinder = cage.edit(vec![SubdOp::Cylinder {
        frame: frame(30.0),
        radius: 5.0,
        height: 12.0,
        faces: [8, 2],
        caps: SubdCaps {
            bottom: true,
            top: true,
        },
        cap_rings: 1,
    }]);
    assert_eq!(Model::faces_created(&cylinder), 16 + 2 * 12);
    let cone = cage.edit(vec![SubdOp::Cone {
        frame: frame(60.0),
        radii: [5.0, 0.0],
        height: 12.0,
        faces: [8, 2],
        caps: SubdCaps {
            bottom: true,
            top: false,
        },
        cap_rings: 1,
    }]);
    assert!(Model::faces_created(&cone) > 8);
    let sphere = cage.edit(vec![SubdOp::Sphere {
        frame: frame(90.0),
        radius: 5.0,
        faces: [8, 4],
    }]);
    assert!(Model::faces_created(&sphere) >= 8 * 4);
    let quadball = cage.edit(vec![SubdOp::Quadball {
        frame: frame(120.0),
        radius: 5.0,
        faces: 2,
    }]);
    assert_eq!(Model::faces_created(&quadball), 24);
    let torus = cage.edit(vec![SubdOp::Torus {
        frame: frame(150.0),
        major_radius: 10.0,
        minor_radius: 3.0,
        faces: [8, 4],
    }]);
    assert_eq!(Model::faces_created(&torus), 32);
    assert!(torus.view.error.is_none(), "the cage of every primitive converts");
    assert!(!cage.held.surface.is_empty());
    // A size that is not positive is the failure of the tool, with the parameter it is about.
    let error = cage.refused(RequestBody::EditSubd {
        ops: vec![SubdOp::Sphere {
            frame: frame(0.0),
            radius: 0.0,
            faces: [8, 4],
        }],
        quality: None,
    });
    assert_eq!(
        super::subd_session::subd_error(error).code,
        "Cage.SizeNotPositive.Radius"
    );
}
