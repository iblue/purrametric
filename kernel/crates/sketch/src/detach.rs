//! A sketch taken from where it lies: the content of a copy of a sketch, which keeps what belongs to the sketch and
//! cannot keep what it takes from outside, and the content of a sketch under the name of another.
//!
//! A copy lies elsewhere than its source, or later in the history, so what its source takes from outside itself would
//! yield something else there. The copy therefore keeps the geometry its source has now and lets go of where it came
//! from ([`Sketch::copy_content`]):
//!
//! - **A derivation is held** ([`crate::Derivation::held`]): it keeps what it yields, where it lies now, fixed, and has
//!   no sources anymore. The constraints on it stay.
//! - **The boundary of a Surface Sketch is removed**: it is where the sketch lies, not what it draws. The constraints
//!   on it go; a point of it something of the user still uses becomes a point of the user where it is.
//! - **Copies on other turns of a Surface Sketch are broken**: a copy entity, construction geometry the relations name,
//!   goes with the constraints on it; a copy point something still uses becomes a point of the user where it is, the
//!   others go.
//! - **The Faces are forgotten** with the places of the points on them.
//!
//! What it lets go of is reported ([`CopyLoss`]) by the names of the source, so that the user confirms it before the
//! copy is made. The content is then renamed to the copy ([`SketchContent::renamed`]) and, for a copy on Faces, made a
//! Surface Sketch again ([`SketchContent::on_faces`]).

use pm_geometric_algorithms::Turns;
use pm_naming::{Name, Reference, Token};

use crate::content::{
    ContentConstraint, ContentDerivation, ContentEntity, ContentFaces, ContentInstance, ContentPattern, ContentPoint,
    SketchContent,
};
use crate::derivation::DerivationKind;
use crate::entity::{EntityGeometry, FixedCurveEntity, TurnCopy};
use crate::id::{EntityId, SketchPointId};
use crate::linked::Followed;
use crate::place::KeptTurns;
use crate::released::ReleasedEntity;
use crate::sketch::{Sketch, SketchSpace};

/// What a copy of a sketch does not keep of its source as it is ([`Sketch::copy_content`]), by the names of the
/// source, for the user to confirm before the copy is made.
#[derive(Clone, Debug, PartialEq)]
pub enum CopyLoss {
    /// A derivation is held: it keeps what it yields, where it lies, and loses its sources.
    Held {
        /// The derivation.
        derivation: Name,
        /// What it does.
        kind: DerivationKind,
        /// The objects outside the sketch it took its geometry from, which the copy no longer follows.
        sources: Vec<Reference>,
    },
    /// The boundary of the Faces of a Surface Sketch is removed, with the constraints on it.
    Boundary {
        /// The derivation of the boundary.
        derivation: Name,
        /// The constraints removed with it, sorted.
        constraints: Vec<Name>,
    },
    /// The points and entities on other turns of a Surface Sketch no longer follow their originals.
    Turns {
        /// The copy points that stay as points of the user, sorted.
        points: Vec<Name>,
        /// The copy entities removed, sorted.
        entities: Vec<Name>,
        /// The constraints removed with them, sorted.
        constraints: Vec<Name>,
    },
}

impl Sketch {
    /// The content of a copy of this sketch, by the names of this sketch (module doc): everything that belongs to the
    /// sketch, at its positions, with every derivation held, the boundary of a Surface Sketch removed, its copies on
    /// other turns broken and its Faces forgotten; with what was let go of.
    ///
    /// # Returns
    /// The content, planar or spatial as the sketch and on no Faces, and what it does not keep, in the order of the
    /// module doc: the derivations held in their order, then the boundary, then the turns; empty where the sketch
    /// takes nothing from outside.
    ///
    /// # Cost
    /// A clone of the sketch; O(copies · (entities + constraints)) to break the turns and O(entities + constraints) to
    /// remove the boundary, as removing them in an edit costs; O(objects) for the content.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::Sketch;
    ///
    /// let name = Name::numbered(None, Token::Sketch, 1);
    /// let (sketch, _) = Sketch::new(name, Frame::WORLD).add_point(Vec3::new(3.0, 4.0, 0.0)).expect("a free point");
    /// // A sketch that takes nothing from outside keeps everything.
    /// let (content, lost) = sketch.copy_content();
    /// assert!(lost.is_empty());
    /// assert_eq!(content, sketch.content());
    /// ```
    pub fn copy_content(&self) -> (SketchContent, Vec<CopyLoss>) {
        let (mut work, off) = self.off_faces();
        let ids: Vec<_> = work.live_derivations().map(|(id, _)| id).collect();
        let mut lost = Vec::with_capacity(ids.len() + off.len());
        let (held, followed) = work.held_where(|_| true);
        work = held;
        for (id, Followed { derivation, sources }) in ids.into_iter().zip(followed) {
            let kind = work.derivation(id).kind;
            lost.push(CopyLoss::Held {
                derivation,
                kind,
                sources,
            });
        }
        lost.extend(off);
        (work.content(), lost)
    }

    /// This sketch taken off the Faces it lies on (module doc): its copies on other turns broken, its boundary removed
    /// with the constraints on it, its Faces and the Curves on them forgotten; its derivations stay as they are. For a
    /// sketch that leaves its Faces, e.g. a copy on Faces that is laid into a plane.
    ///
    /// # Returns
    /// The sketch, on no Faces, and what it let go of: the boundary, then the turns; the sketch as it is and nothing
    /// for a sketch on no Faces.
    ///
    /// # Cost
    /// A clone of the sketch; O(copies · (entities + constraints)) to break the turns and O(entities + constraints) to
    /// remove the boundary.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::Sketch;
    ///
    /// let name = Name::numbered(None, Token::Sketch, 1);
    /// let (sketch, _) = Sketch::new(name, Frame::WORLD).add_point(Vec3::new(3.0, 4.0, 0.0)).expect("a free point");
    /// let (off, lost) = sketch.off_faces();
    /// assert!(lost.is_empty());
    /// assert_eq!(off.content(), sketch.content());
    /// ```
    pub fn off_faces(&self) -> (Sketch, Vec<CopyLoss>) {
        let mut work = self.clone();
        // The copies go first: a copy of an entity of the boundary is one of them.
        let turns = work.break_turns();
        let boundary = work.remove_boundary();
        work.forget_faces();
        work.drop_curves_on_faces();
        (work, boundary.into_iter().chain(turns).collect())
    }

    /// Breaks the copies on other turns (module doc): removes every copy entity with the constraints on it, and makes
    /// every copy point a point of the user, or removes it where nothing uses it any more. None where the sketch has no
    /// copies.
    fn break_turns(&mut self) -> Option<CopyLoss> {
        let copies: Vec<EntityId> = self
            .entities()
            .filter(|(_, e)| e.copy.is_some())
            .map(|(id, _)| id)
            .collect();
        let has_points = self.points().any(|(_, p)| p.copy.is_some());
        if copies.is_empty() && !has_points {
            return None;
        }
        let before = self.constraint_names();
        let mut entities: Vec<Name> = copies.iter().map(|&id| self.entity(id).name.clone()).collect();
        for id in copies {
            self.delete_entity(id);
        }
        let points: Vec<SketchPointId> = self
            .points()
            .filter(|(_, p)| p.copy.is_some())
            .map(|(id, _)| id)
            .collect();
        let mut kept = Vec::new();
        for id in points {
            if self.is_point_used(id) {
                kept.push(self.point(id).name.clone());
                self.clear_point_copy(id);
            } else {
                self.remove_point(id);
            }
        }
        entities.sort();
        kept.sort();
        Some(CopyLoss::Turns {
            points: kept,
            entities,
            constraints: self.removed_since(&before),
        })
    }

    /// Removes the boundary of a Surface Sketch with what it yields and the constraints on it (module doc); none for
    /// every other sketch.
    fn remove_boundary(&mut self) -> Option<CopyLoss> {
        let boundary = self.boundary()?;
        let derivation = self.derivation(boundary).name.clone();
        let before = self.constraint_names();
        self.remove_derivation(boundary);
        Some(CopyLoss::Boundary {
            derivation,
            constraints: self.removed_since(&before),
        })
    }

    /// Lets every fixed curve forget the Curve on the Faces it was converted from: the copy lies on no Faces, or on
    /// others.
    fn drop_curves_on_faces(&mut self) {
        let on_faces: Vec<EntityId> = self
            .entities()
            .filter(|(_, e)| matches!(&e.geometry, EntityGeometry::FixedCurve(f) if f.on_faces.is_some()))
            .map(|(id, _)| id)
            .collect();
        for id in on_faces {
            let EntityGeometry::FixedCurve(fixed) = &self.entity(id).geometry else {
                unreachable!("only fixed curves were taken");
            };
            let geometry = EntityGeometry::FixedCurve(FixedCurveEntity {
                on_faces: None,
                ..fixed.clone()
            });
            self.set_geometry(id, geometry);
        }
    }

    /// The names of the constraints, sorted.
    fn constraint_names(&self) -> Vec<Name> {
        let mut names: Vec<Name> = self.constraints().map(|(_, c)| c.name.clone()).collect();
        names.sort();
        names
    }

    /// The constraints of `before` (sorted) the sketch no longer has, sorted.
    fn removed_since(&self, before: &[Name]) -> Vec<Name> {
        let after = self.constraint_names();
        before
            .iter()
            .filter(|name| after.binary_search(name).is_err())
            .cloned()
            .collect()
    }
}

impl ContentInstance {
    /// The same with the sketch `from` named `to`.
    fn renamed(&self, from: &Name, to: &Name) -> ContentInstance {
        ContentInstance {
            pattern: self.pattern.renamed(from, to),
            of: self.of.renamed(from, to),
            steps: self.steps,
        }
    }
}

impl SketchContent {
    /// The content with the sketch `from` named `to` in every name ([`Name::renamed`]): of every point, entity,
    /// constraint, derivation and pattern, and wherever one names another (the points of an entity, the objects of a
    /// constraint, the derivation of an object, the original of a copy or of an object of an instance). The sources of
    /// the derivations, objects outside the sketch, and the expressions of the dimensions, which name variables of the
    /// part, stay; so do the counters, so that the next object is numbered after the last of the content.
    ///
    /// # Parameters
    /// - `from`: the name of the sketch the content was taken from, e.g. Sketch 1.
    /// - `to`: the name of the sketch it is for, e.g. Sketch 7.
    ///
    /// # Cost
    /// O(objects · nodes of their names), one node per renamed name.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::Sketch;
    ///
    /// let (one, seven) = (Name::numbered(None, Token::Sketch, 1), Name::numbered(None, Token::Sketch, 7));
    /// let (sketch, point) = Sketch::new(one.clone(), Frame::WORLD).add_point(Vec3::new(3.0, 4.0, 0.0)).expect("free");
    /// let content = sketch.content().renamed(&one, &seven);
    /// // The point of Sketch 1 is that of Sketch 7 now, with its number.
    /// assert_eq!(content.points[0].name, point.renamed(&one, &seven));
    /// assert_eq!(content.points[0].position, Vec3::new(3.0, 4.0, 0.0));
    /// ```
    pub fn renamed(&self, from: &Name, to: &Name) -> SketchContent {
        let name = |n: &Name| n.renamed(from, to);
        SketchContent {
            derivations: self
                .derivations
                .iter()
                .map(|d| ContentDerivation {
                    name: name(&d.name),
                    own: d.own.iter().map(|s| s.map(name)).collect(),
                    released: d
                        .released
                        .iter()
                        .map(|r| ReleasedEntity {
                            name: name(&r.name),
                            place: r.place,
                        })
                        .collect(),
                    ..d.clone()
                })
                .collect(),
            points: self
                .points
                .iter()
                .map(|p| ContentPoint {
                    name: name(&p.name),
                    derivations: p.derivations.iter().map(name).collect(),
                    copy: p.copy.as_ref().map(|c| TurnCopy {
                        of: name(&c.of),
                        turn: c.turn,
                    }),
                    instance: p.instance.as_ref().map(|i| i.renamed(from, to)),
                    ..p.clone()
                })
                .collect(),
            entities: self
                .entities
                .iter()
                .map(|e| ContentEntity {
                    name: name(&e.name),
                    geometry: e.geometry.map(name),
                    derivations: e.derivations.iter().map(name).collect(),
                    copy: e.copy.as_ref().map(|c| TurnCopy {
                        of: name(&c.of),
                        turn: c.turn,
                    }),
                    construction: e.construction,
                    instance: e.instance.as_ref().map(|i| i.renamed(from, to)),
                })
                .collect(),
            constraints: self
                .constraints
                .iter()
                .map(|c| ContentConstraint {
                    name: name(&c.name),
                    constraint: c.constraint.map(name, name),
                    ..c.clone()
                })
                .collect(),
            patterns: self
                .patterns
                .iter()
                .map(|p| ContentPattern {
                    name: name(&p.name),
                    seeds: p.seeds.iter().map(name).collect(),
                    layout: p.layout.map(name, name),
                    expressions: p.expressions.clone(),
                    skipped: p.skipped.clone(),
                    taken: p.taken.iter().map(|(seed, steps)| (name(seed), *steps)).collect(),
                })
                .collect(),
            ..self.clone()
        }
    }

    /// The content as a Surface Sketch on Faces whose flat goes around by `turns`: with a
    /// boundary that yields nothing yet, which its feature brings up to date from its Faces at its first regeneration
    /// as at every one, and without places, so that its points keep their positions when the feature lays it on its
    /// Faces. A copy of a sketch onto Faces is made so.
    ///
    /// # Parameters
    /// - `sketch`: the name of the sketch the content is for, the owner of the boundary.
    /// - `turns`: how the flat of the Faces goes around.
    ///
    /// # Preconditions
    /// The content is planar, on no Faces and without a boundary, as [`Sketch::copy_content`] gives it, and named for
    /// `sketch`.
    ///
    /// # Cost
    /// O(1).
    pub fn on_faces(mut self, sketch: &Name, turns: Turns) -> SketchContent {
        assert!(
            self.space == SketchSpace::Planar
                && self.faces.is_none()
                && self.derivations.iter().all(|d| d.kind != DerivationKind::Boundary),
            "only a planar sketch on no Faces is laid on Faces"
        );
        let number = self.counters.next(Token::Boundary);
        self.derivations.push(ContentDerivation {
            name: Name::numbered(Some(sketch.clone()), Token::Boundary, number),
            kind: DerivationKind::Boundary,
            sources: Vec::new(),
            own: Vec::new(),
            construction: false,
            held: false,
            released: Vec::new(),
        });
        self.faces = Some(ContentFaces {
            turns: KeptTurns::Known(turns),
        });
        self
    }
}
