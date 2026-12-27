//! The content of a sketch by name: what a file stores to build the same sketch again.
//!
//! Every object keeps its name, and the counters keep the numbers already drawn, so that a sketch opened from a file
//! names its objects as before and never reuses a number. The objects are listed in the order of their IDs, the order
//! the solver and every list of the sketch follow; a sketch built from its content therefore solves like
//! the original.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_expression::Expression;
use pm_geometry::Frame;
use pm_naming::{Name, NameCounters, Reference};
use pm_numerics::Vec3;

use crate::analysis::analyze_stored;
use crate::constraint::Constraint;
use crate::derivation::{Derivation, DerivationKind};
use crate::entity::{EntityGeometry, TurnCopy};
use crate::error::SketchError;
use crate::own_offset::{LastYield, OffsetSource};
use crate::pattern::{PatternExpressions, PatternLayout, Steps};
use crate::place::{FacesMemory, KeptPlaces, KeptTurns, PointPlace};
use crate::released::ReleasedEntity;
use crate::sketch::{Sketch, SketchSpace};

/// A point of the content: its name and its solved position in the coordinates of the sketch.
#[derive(Clone, Debug, PartialEq)]
pub struct ContentPoint {
    /// The name, e.g. Sketch 1 / SketchPoint 3.
    pub name: Name,
    /// The solved position; z is 0.
    pub position: Vec3,
    /// The names of the derivations it belongs to ([`crate::SketchPoint::derivations`]).
    pub derivations: Vec<Name>,
    /// Its place on the Faces of a Surface Sketch ([`Sketch::place_of_point`]); none in every other sketch, for the
    /// origin, a copy or a point of an instance and for a point the Faces have no place for.
    pub place: Option<PointPlace>,
    /// The point it is the copy of on another turn of a Surface Sketch, by name; none for every other point.
    pub copy: Option<TurnCopy<Name>>,
    /// What it repeats in an instance of a pattern, by name; none for every other point.
    pub instance: Option<ContentInstance>,
}

/// What the content of a Surface Sketch keeps of its Faces besides the places of its points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContentFaces {
    /// How the flat goes around ([`Sketch::turns`]).
    pub turns: KeptTurns,
}

/// An entity of the content, on the names of its points.
#[derive(Clone, Debug, PartialEq)]
pub struct ContentEntity {
    /// The name, e.g. Sketch 1 / Line 4.
    pub name: Name,
    /// The kind on the names of its points; the radius of a circle is the solved one.
    pub geometry: EntityGeometry<Name>,
    /// Construction geometry.
    pub construction: bool,
    /// The names of the derivations it belongs to ([`crate::Entity::derivations`]).
    pub derivations: Vec<Name>,
    /// The entity it is the copy of on another turn of a Surface Sketch, by name; none for every other entity.
    pub copy: Option<TurnCopy<Name>>,
    /// What it repeats in an instance of a pattern, by name; none for every other entity.
    pub instance: Option<ContentInstance>,
}

/// What a point or an entity of an instance repeats, by name.
#[derive(Clone, Debug, PartialEq)]
pub struct ContentInstance {
    /// The pattern.
    pub pattern: Name,
    /// The original, which belongs to no instance of the pattern.
    pub of: Name,
    /// The steps from the original.
    pub steps: Steps,
}

/// A pattern of the content, on the names of its seeds, its steps and its centre ([`crate::SketchPattern`]).
#[derive(Clone, Debug, PartialEq)]
pub struct ContentPattern {
    /// The name, e.g. Sketch 1 / LinearPattern 1.
    pub name: Name,
    /// The entities it repeats.
    pub seeds: Vec<Name>,
    /// Where its instances lie.
    pub layout: PatternLayout<Name, Name>,
    /// The expressions that its numbers of instances follow.
    pub expressions: PatternExpressions,
    /// The instances that are not made, ascending.
    pub skipped: Vec<Steps>,
    /// The entities of instances that the user took over, by their seeds.
    pub taken: Vec<(Name, Steps)>,
}

/// A derivation of the content: everything but what it yields, which the points and entities of the content name it
/// for.
#[derive(Clone, Debug, PartialEq)]
pub struct ContentDerivation {
    /// The name, e.g. Sketch 2 / Convert 1.
    pub name: Name,
    /// What it does with its sources.
    pub kind: DerivationKind,
    /// The objects outside the sketch: at least one, none for the boundary, for a held derivation and for an offset of
    /// entities of the sketch.
    pub sources: Vec<Reference>,
    /// The entities of the sketch an offset is taken from ([`crate::Derivation::own`]).
    pub own: Vec<OffsetSource<Name>>,
    /// Whether its entities are construction geometry.
    pub construction: bool,
    /// Whether it is held ([`crate::Derivation::held`]): it keeps what the points and entities of the content name it
    /// for.
    pub held: bool,
    /// The entities of an offset that the user took over ([`crate::Derivation::released`]).
    pub released: Vec<ReleasedEntity>,
}

/// A constraint of the content, on the names of its points and entities.
#[derive(Clone, Debug, PartialEq)]
pub struct ContentConstraint {
    /// The name, e.g. Sketch 1 / Constraint 12.
    pub name: Name,
    /// The condition.
    pub constraint: Constraint<Name, Name>,
    /// Where its label is (see [`crate::SketchConstraint::label`]).
    pub label: Option<Vec3>,
    /// The expression the dimension follows (see [`crate::SketchConstraint::expression`]).
    pub expression: Option<Expression>,
}

/// Everything a sketch consists of besides its name and frame, by name.
///
/// Invariant (for content returned by [`Sketch::content`]): the objects are in the order of their IDs; every name is
/// unique; every reference names an object of the content of the kind it needs. [`Sketch::from_content`] checks the
/// references and kinds and requires the rest.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchContent {
    /// The space the sketch lies in.
    pub space: SketchSpace,
    /// What a Surface Sketch keeps of its Faces; none in every other sketch.
    pub faces: Option<ContentFaces>,
    /// The next number of every kind of object.
    pub counters: NameCounters,
    /// The next number of a piece after a split or trim.
    pub next_piece: u32,
    /// The derivations.
    pub derivations: Vec<ContentDerivation>,
    /// The points, without the origin.
    pub points: Vec<ContentPoint>,
    /// The entities.
    pub entities: Vec<ContentEntity>,
    /// The constraints.
    pub constraints: Vec<ContentConstraint>,
    /// The patterns.
    pub patterns: Vec<ContentPattern>,
}

impl Sketch {
    /// The content of the sketch by name, in the order of the IDs, without the origin, which every sketch has (see
    /// [`Sketch::new`]), and the planes of the frame, which every spatial sketch has. Fills a gap: a part is saved to a
    /// file.
    ///
    /// # Cost
    /// O(points + entities + constraints), one allocation per list.
    pub fn content(&self) -> SketchContent {
        SketchContent {
            space: self.space(),
            faces: self.faces_memory().map(|_| ContentFaces {
                turns: self.kept_turns(),
            }),
            counters: self.counters().clone(),
            next_piece: self.next_piece(),
            derivations: self
                .derivations()
                .map(|(_, d)| ContentDerivation {
                    name: d.name.clone(),
                    kind: d.kind,
                    sources: d.sources.clone(),
                    own: d.own.iter().map(|s| s.map(|&e| self.entity(e).name.clone())).collect(),
                    construction: d.construction,
                    held: d.held,
                    released: d.released.clone(),
                })
                .collect(),
            points: self
                .points()
                .filter(|&(id, _)| id != self.origin())
                .map(|(id, p)| ContentPoint {
                    name: p.name.clone(),
                    position: p.position,
                    derivations: p.derivations.iter().map(|&d| self.derivation(d).name.clone()).collect(),
                    place: self.place_of_point(id),
                    copy: p.copy.map(|c| TurnCopy {
                        of: self.point(c.of).name.clone(),
                        turn: c.turn,
                    }),
                    instance: p.instance.map(|i| ContentInstance {
                        pattern: self.pattern(i.pattern).name.clone(),
                        of: self.point(i.of).name.clone(),
                        steps: i.steps,
                    }),
                })
                .collect(),
            entities: self
                .entities()
                .filter(|&(id, _)| !self.is_frame_plane(id))
                .map(|(id, e)| ContentEntity {
                    name: e.name.clone(),
                    geometry: self.named_geometry(id),
                    construction: e.construction,
                    derivations: e.derivations.iter().map(|&d| self.derivation(d).name.clone()).collect(),
                    copy: e.copy.map(|c| TurnCopy {
                        of: self.entity(c.of).name.clone(),
                        turn: c.turn,
                    }),
                    instance: e.instance.map(|i| ContentInstance {
                        pattern: self.pattern(i.pattern).name.clone(),
                        of: self.entity(i.of).name.clone(),
                        steps: i.steps,
                    }),
                })
                .collect(),
            constraints: self
                .constraints()
                .map(|(id, c)| ContentConstraint {
                    name: c.name.clone(),
                    constraint: self.named_constraint(id),
                    label: c.label,
                    expression: c.expression.clone(),
                })
                .collect(),
            patterns: self
                .patterns()
                .map(|(_, p)| ContentPattern {
                    name: p.name.clone(),
                    seeds: p.seeds.iter().map(|&e| self.entity(e).name.clone()).collect(),
                    layout: p.layout.map(
                        |&point| self.point(point).name.clone(),
                        |&entity| self.entity(entity).name.clone(),
                    ),
                    expressions: p.expressions.clone(),
                    skipped: p.skipped.iter().copied().collect(),
                    taken: p
                        .taken
                        .iter()
                        .map(|&(seed, steps)| (self.entity(seed).name.clone(), steps))
                        .collect(),
                })
                .collect(),
        }
    }

    /// The sketch named `name` in `frame` with this content, as stored: built, its relations without contact released
    /// and its copies settled as every edit does, and analysed at the stored positions (the degrees of freedom and the
    /// determined objects from the Jacobian there), without a solve. Fills a gap: a part is opened from a file. The
    /// stored positions need not meet the dimensions, nor the stored instances of a pattern its number (a driven one
    /// may have changed since the sketch was solved); whether the sketch solves is found where it is solved, when its
    /// feature regenerates. The content of a solved sketch is a solution, which a solve would keep, so the result
    /// equals the sketch the content was taken from.
    ///
    /// The points and entities of a derivation keep the place they had when the content was taken; the sketch
    /// feature brings them up to date with the model at its next regeneration. An offset within the
    /// sketch whose parallel of a freeform curve a constraint or a pattern of the content takes by its points is held
    /// where it is and follows no more, as nothing takes a parallel so that follows.
    ///
    /// A Surface Sketch keeps the places of its points and R as the content has them, until its feature lays it on its
    /// Faces ([`Sketch::laid_on`]).
    ///
    /// # Preconditions
    /// `frame` is right-handed; every name of the content is unique; positions and radii are finite; every
    /// derivation has at least one source but the boundary and a held derivation, which have none, and the boundary is
    /// not held; only an offset has released entities; at most one derivation is the boundary, and only in a planar
    /// sketch, which it makes a Surface Sketch; the content keeps Faces (`faces`) exactly if it
    /// has the boundary, and only a point of a Surface Sketch that is no copy and repeats no other in a pattern has a
    /// place.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a reference to an object the content lacks; [`SketchError::WrongEntityKind`] for a
    /// reference to an object of another class, a constraint on entities of the wrong kind, a fixed curve or plane that
    /// belongs to no derivation, or an object that repeats another in a pattern and belongs to a derivation or to
    /// another turn as well; those of [`Sketch::restore_copies`] and [`Sketch::restore_patterns`];
    /// [`SketchError::OutOfRange`] for a value outside the range of its dimension;
    /// [`SketchError::WrongEntityKind`] with the name of a constraint that has an expression and no value;
    /// [`SketchError::Degenerate`] for an entity on one point twice or a circle with a negative radius, or a copy that
    /// cannot be brought up to date. An entity that a solve left without a size is none: the sketch had it.
    ///
    /// # Cost
    /// O(objects) for building, then one evaluation of the system and one analysis.
    pub fn from_content(name: Name, frame: Frame, content: SketchContent) -> Result<Sketch, SketchError> {
        let mut sketch = Sketch::from_content_unanalysed(name, frame, content)?;
        let analysis = analyze_stored(&sketch);
        sketch.set_analysis(analysis);
        Ok(sketch)
    }

    /// The sketch named `name` in `frame` with this content, built as [`Sketch::from_content`] builds it, without the
    /// analysis: its degrees of freedom are 0 and no object counts as determined. For a sketch that is shown and used
    /// but never edited and is built at every regeneration (a linked copy of a sketch), where the analysis, a QR
    /// decomposition of the Jacobian, would cost the most of building it and show nowhere; an edit of the sketch
    /// analyses it again.
    ///
    /// # Preconditions
    /// Those of [`Sketch::from_content`].
    ///
    /// # Errors
    /// Those of [`Sketch::from_content`].
    ///
    /// # Cost
    /// O(objects) for building, with the checks of the constraints and the settling of the copies.
    pub fn from_content_unanalysed(name: Name, frame: Frame, content: SketchContent) -> Result<Sketch, SketchError> {
        let mut sketch = Sketch::in_space(name, frame, content.space);
        sketch.restore_counters(content.counters, content.next_piece);
        let mut own_sources = Vec::new();
        for derivation in content.derivations {
            let boundary = derivation.kind == DerivationKind::Boundary;
            assert!(
                !(boundary && derivation.held),
                "the boundary of a Surface Sketch is never held"
            );
            assert_eq!(
                derivation.sources.is_empty(),
                boundary || derivation.held || !derivation.own.is_empty(),
                "a derivation has at least one source, out of the sketch or in it, the boundary and a held one none"
            );
            assert!(
                derivation.own.is_empty()
                    || (matches!(derivation.kind, DerivationKind::Offset { .. }) && !derivation.held),
                "only an offset that follows is taken from entities of its sketch"
            );
            assert!(
                derivation.released.is_empty() || matches!(derivation.kind, DerivationKind::Offset { .. }),
                "the user takes over entities of an offset alone"
            );
            let id = sketch.insert_derivation(Derivation {
                name: derivation.name,
                kind: derivation.kind,
                sources: derivation.sources,
                // Known once the entities are there.
                own: Vec::new(),
                construction: derivation.construction,
                held: derivation.held,
                released: derivation.released,
                last: LastYield::default(),
            });
            if boundary {
                sketch.set_boundary(id);
            }
            if !derivation.own.is_empty() {
                own_sources.push((id, derivation.own));
            }
        }
        assert_eq!(
            content.faces.is_some(),
            sketch.boundary().is_some(),
            "a Surface Sketch keeps its Faces, every other sketch none"
        );
        let mut places = BTreeMap::new();
        // What the copies follow and the instances repeat is known once every object is there: it can have been made
        // after them.
        let (mut copied_points, mut copied_entities) = (Vec::new(), Vec::new());
        let (mut repeated_points, mut repeated_entities) = (Vec::new(), Vec::new());
        for point in content.points {
            assert!(
                point.place.is_none() || (content.faces.is_some() && point.copy.is_none() && point.instance.is_none()),
                "only a point of a Surface Sketch that follows nothing else has a place"
            );
            let follows = [
                !point.derivations.is_empty(),
                point.copy.is_some(),
                point.instance.is_some(),
            ];
            if follows.into_iter().filter(|&follows| follows).count() > 1 {
                return Err(SketchError::WrongEntityKind(point.name));
            }
            if !point.derivations.is_empty() {
                let derivations = sketch.derivation_ids(&point.derivations)?;
                let id = sketch.insert_derived_point(point.name, point.position, derivations);
                places.extend(point.place.map(|place| (id, place)));
                continue;
            }
            let id = sketch.insert_named_point(point.name, point.position);
            places.extend(point.place.map(|place| (id, place)));
            repeated_points.extend(point.instance.map(|instance| (id, instance)));
            copied_points.extend(point.copy.map(|copy| (id, copy)));
        }
        if let Some(faces) = content.faces {
            sketch.set_faces_memory(FacesMemory::Kept(Arc::new(KeptPlaces {
                turns: faces.turns,
                places,
            })));
        }
        for entity in content.entities {
            let geometry = entity.geometry.try_map(|p| sketch.point_id(p))?;
            // Only a derivation yields a fixed curve or plane: the planes of the frame the sketch has with itself.
            if let (EntityGeometry::FixedCurve(_) | EntityGeometry::FixedPlane(_), true, None) =
                (&geometry, entity.derivations.is_empty(), &entity.copy)
            {
                return Err(SketchError::WrongEntityKind(entity.name));
            }
            let name = entity.name.clone();
            let id = sketch.insert_stored_entity(entity.name, geometry, entity.construction)?;
            let follows = [
                !entity.derivations.is_empty(),
                entity.copy.is_some(),
                entity.instance.is_some(),
            ];
            if follows.into_iter().filter(|&follows| follows).count() > 1 {
                return Err(SketchError::WrongEntityKind(name));
            }
            repeated_entities.extend(entity.instance.map(|instance| (id, instance)));
            copied_entities.extend(entity.copy.map(|copy| (id, copy)));
            if !entity.derivations.is_empty() {
                let derivations = sketch.derivation_ids(&entity.derivations)?;
                sketch.set_entity_derivations(id, derivations, entity.construction);
            }
        }
        for (id, own) in own_sources {
            sketch.restore_own_sources(id, &own)?;
        }
        sketch.restore_copies(copied_points, copied_entities)?;
        sketch.restore_patterns(content.patterns, repeated_points, repeated_entities)?;
        for constraint in content.constraints {
            let condition = constraint
                .constraint
                .try_map(|p| sketch.point_id(p), |e| sketch.entity_id(e))?;
            if constraint.expression.is_some() && condition.value().is_none() {
                return Err(SketchError::WrongEntityKind(constraint.name));
            }
            let id = sketch.insert_named_constraint(constraint.name, condition);
            sketch.set_label(id, constraint.label);
            sketch.set_expression(id, constraint.expression);
        }
        sketch.hold_offsets_taken_by_points();
        // Checked against the whole sketch: a relation at a point of two curves needs the constraint that holds the
        // point, wherever that one stands among the constraints.
        for (_, constraint) in sketch.constraints() {
            sketch.check_constraint(&constraint.constraint)?;
        }
        sketch.release_relations();
        if sketch.has_driven_pattern() {
            // Checked, but kept as stored: a number may have changed since the instances were made.
            sketch.clone().settle_followers()?;
        } else {
            sketch.settle_followers()?;
        }
        sketch.settle_copies()?;
        Ok(sketch)
    }
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;
    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;
    use crate::analysis::SketchAnalysis;
    use crate::constraint::{GeometricConstraint, ValueConstraint};
    use crate::edit::{SketchEdit, SketchRef};
    use crate::entity::{CircleEntity, LineEntity};
    use crate::test_support::{empty, ground, sketch_name};

    fn created(edit: usize) -> SketchRef {
        SketchRef::Created { edit, index: 0 }
    }

    /// A line with a fixed start and a length, a circle, and a deleted line in between, so that numbers have gaps.
    fn edited() -> Sketch {
        let (s, _) = empty()
            .edit(&[
                SketchEdit::AddPoint {
                    position: Vec3::new(0.0, 0.0, 0.0),
                },
                SketchEdit::AddPoint {
                    position: Vec3::new(10.0, 0.0, 0.0),
                },
                SketchEdit::AddEntity {
                    geometry: EntityGeometry::Line(LineEntity {
                        start: created(0),
                        end: created(1),
                    }),
                    construction: false,
                },
                SketchEdit::AddPoint {
                    position: Vec3::new(20.0, 5.0, 0.0),
                },
                SketchEdit::AddPoint {
                    position: Vec3::new(25.0, 5.0, 0.0),
                },
                SketchEdit::AddEntity {
                    geometry: EntityGeometry::Line(LineEntity {
                        start: created(3),
                        end: created(4),
                    }),
                    construction: true,
                },
                SketchEdit::AddEntity {
                    geometry: EntityGeometry::Circle(CircleEntity {
                        center: created(3),
                        radius: 4.0,
                    }),
                    construction: false,
                },
                SketchEdit::AddConstraint {
                    constraint: Constraint::Geometric(GeometricConstraint::Fix { point: created(0) }),
                },
                SketchEdit::AddConstraint {
                    constraint: Constraint::Value(ValueConstraint::PointPointDistance {
                        a: created(0),
                        b: created(1),
                        value: 12.0,
                    }),
                },
            ])
            .expect("solves");
        let construction = s
            .entities()
            .find(|(_, e)| e.construction)
            .map(|(_, e)| e.name.clone())
            .expect("the construction line");
        s.remove_entity(&construction).expect("removes")
    }

    #[test]
    fn a_sketch_comes_back_from_its_content() {
        let original = edited();
        let content = original.content();
        // Every point but the origin, which every sketch has.
        assert_eq!(content.points.len(), original.points().count() - 1);
        let restored = Sketch::from_content(sketch_name(), ground(), content.clone()).expect("restores");
        assert_eq!(restored.content(), content);
        assert_eq!(restored.analysis(), original.analysis());
        let (next, names) = restored
            .edit(&[SketchEdit::AddPoint { position: Vec3::ZERO }])
            .expect("solves");
        let (expected, expected_names) = original
            .edit(&[SketchEdit::AddPoint { position: Vec3::ZERO }])
            .expect("solves");
        assert_eq!(names, expected_names);
        assert_eq!(next.content(), expected.content());
    }

    #[test]
    fn unanalysed_a_sketch_comes_back_without_its_analysis_until_it_is_edited() {
        let original = edited();
        let built = Sketch::from_content_unanalysed(sketch_name(), ground(), original.content()).expect("builds");
        assert_eq!(built.content(), original.content());
        assert_eq!(*built.analysis(), SketchAnalysis::default());
        // An edit analyses it as every edit does.
        let (edited, _) = built.edit(&[]).expect("solves");
        assert_eq!(edited.analysis(), original.analysis());
    }

    #[test]
    fn a_sketch_whose_positions_do_not_meet_a_dimension_comes_back_as_stored() {
        let original = edited();
        let mut content = original.content();
        let distance = content
            .constraints
            .iter_mut()
            .find(|c| c.constraint.value().is_some())
            .expect("the distance");
        distance.constraint = distance.constraint.with_value(30.0).expect("a dimension");
        distance.expression = Some(Expression::parse("=d").expect("an expression"));
        let restored = Sketch::from_content(sketch_name(), ground(), content.clone()).expect("restores");
        // As stored: the value and the expression are new, the points have not moved.
        assert_eq!(restored.content(), content);
        assert_eq!(restored.analysis(), original.analysis());
        // A solve meets the new value.
        let solved = restored.solve().expect("solves");
        let (a, b) = match solved.content().constraints.iter().find_map(|c| match &c.constraint {
            Constraint::Value(ValueConstraint::PointPointDistance { a, b, .. }) => Some((a.clone(), b.clone())),
            _ => None,
        }) {
            Some(ends) => ends,
            None => panic!("the distance"),
        };
        let position = |name: &Name| {
            solved
                .points()
                .find(|(_, p)| &p.name == name)
                .map(|(_, p)| p.position)
                .expect("a point")
        };
        assert!((position(&a).dist(position(&b)) - 30.0).abs() <= pm_numerics::LINEAR_RESOLUTION);
    }

    #[test]
    fn an_expression_on_a_constraint_without_a_value_is_refused() {
        let mut content = edited().content();
        let fix = content
            .constraints
            .iter_mut()
            .find(|c| c.constraint.value().is_none())
            .expect("the fix");
        fix.expression = Some(Expression::parse("=d").expect("an expression"));
        let name = fix.name.clone();
        assert_eq!(
            Sketch::from_content(sketch_name(), ground(), content).map(|_| ()),
            Err(SketchError::WrongEntityKind(name))
        );
    }

    #[test]
    fn numbers_are_not_reused_after_restoring() {
        let original = edited();
        let restored = Sketch::from_content(sketch_name(), ground(), original.content()).expect("restores");
        assert_eq!(
            restored.content().counters.peek(Token::Line),
            original.content().counters.peek(Token::Line)
        );
        assert!(restored.content().counters.peek(Token::Line) > 2);
    }

    #[test]
    fn a_reference_to_a_missing_point_is_unknown() {
        let mut content = edited().content();
        let lost = content.points.remove(1).name;
        assert_eq!(
            Sketch::from_content(sketch_name(), ground(), content).map(|_| ()),
            Err(SketchError::Unknown(lost))
        );
    }

    #[test]
    fn a_constraint_on_the_wrong_kind_is_refused() {
        let mut content = edited().content();
        let circle = content
            .entities
            .iter()
            .find(|e| matches!(e.geometry, EntityGeometry::Circle(_)))
            .map(|e| e.name.clone())
            .expect("the circle");
        content.constraints.push(ContentConstraint {
            name: Name::numbered(Some(sketch_name()), Token::Constraint, 99),
            constraint: Constraint::Geometric(GeometricConstraint::HorizontalLine { line: circle.clone() }),
            label: None,
            expression: None,
        });
        assert_eq!(
            Sketch::from_content(sketch_name(), ground(), content).map(|_| ()),
            Err(SketchError::WrongEntityKind(circle))
        );
    }

    #[test]
    fn a_degenerate_entity_is_refused() {
        let mut content = edited().content();
        let line = &mut content.entities[0];
        let name = line.name.clone();
        if let EntityGeometry::Line(l) = &mut line.geometry {
            l.end = l.start.clone();
        }
        assert_eq!(
            Sketch::from_content(sketch_name(), ground(), content).map(|_| ()),
            Err(SketchError::Degenerate(name))
        );
    }

    #[test]
    fn a_sketch_opens_with_a_circle_a_solve_left_without_a_radius_and_not_with_a_negative_one() {
        // A circle about (3, 0) through a point whose distance from its centre a regeneration sets to nothing.
        let (s, names) = empty()
            .edit(&[
                SketchEdit::AddPoint {
                    position: Vec3::new(3.0, 0.0, 0.0),
                },
                SketchEdit::AddPoint {
                    position: Vec3::new(5.0, 0.0, 0.0),
                },
                SketchEdit::AddEntity {
                    geometry: EntityGeometry::Circle(CircleEntity {
                        center: created(0),
                        radius: 2.0,
                    }),
                    construction: false,
                },
            ])
            .expect("applies");
        let on = |point: SketchRef,
                  geometric: fn(SketchRef, SketchRef) -> GeometricConstraint<SketchRef, SketchRef>| {
            SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(geometric(point, SketchRef::Name(names[2][0].clone()))),
            }
        };
        let [center, rim] = [0, 1].map(|k: usize| SketchRef::Name(names[k][0].clone()));
        let held = |point| SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(GeometricConstraint::Fix { point }),
        };
        let (s, held) = s
            .edit(&[
                on(rim.clone(), |point, curve| GeometricConstraint::PointOnCurve {
                    point,
                    curve,
                }),
                held(center.clone()),
                SketchEdit::AddConstraint {
                    constraint: Constraint::Value(ValueConstraint::PointPointDistance {
                        a: center,
                        b: rim,
                        value: 2.0,
                    }),
                },
            ])
            .expect("they hold already");
        let s = s
            .solved_with_values(&[(held[2][0].clone(), 0.0)])
            .expect("the circle shrinks to its centre");
        let content = s.content();
        let EntityGeometry::Circle(circle) = &content.entities[0].geometry else {
            panic!("a circle");
        };
        assert!(circle.radius < LINEAR_RESOLUTION, "{}", circle.radius);
        let opened = Sketch::from_content(sketch_name(), ground(), content.clone()).expect("opens");
        assert_eq!(opened.content(), content);
        assert_eq!(
            opened.regions().err(),
            s.regions().err(),
            "it says the same about the circle as before"
        );
        let mut negative = content;
        let EntityGeometry::Circle(circle) = &mut negative.entities[0].geometry else {
            panic!("a circle");
        };
        circle.radius = -2.0;
        assert_eq!(
            Sketch::from_content(sketch_name(), ground(), negative).err(),
            Some(SketchError::Degenerate(names[2][0].clone()))
        );
    }
}
