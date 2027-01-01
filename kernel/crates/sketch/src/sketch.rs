//! The sketch: its data, the index of its names, reading access, and the low-level changes the editing methods are
//! built from.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_arena::{Arena, PersistentMap};
use pm_expression::Expression;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Frame, Plane, Surface};
use pm_naming::{Evidence, FIRST_NUMBER, Key, Link, LinkKind, NO_RANK, Name, NameCounters, Token};
use pm_numerics::Vec3;

use crate::analysis::SketchAnalysis;
use crate::constraint::{Constraint, GeometricConstraint, SketchConstraint};
use crate::curve_on_faces::CurveOnFaces;
use crate::derivation::{Derivation, DerivationKind, Derived};
use crate::entity::{Entity, EntityGeometry, FixedPlaneEntity, LineEntity, SketchPoint, TurnCopy};
use crate::error::SketchError;
use crate::id::{ConstraintId, DerivationId, EntityId, PatternId, SketchObject, SketchPointId};
use crate::pattern::{InstanceOf, PatternAxis, PatternLayout, SketchPattern};
use crate::place::{FacesLaidFlat, FacesMemory};
use crate::regions::Region;
use crate::solve::{Diagnosis, solve};

/// The space a sketch lies in: the plane z = 0 of its coordinate system, or the whole space of it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum SketchSpace {
    /// Every point lies in the plane z = 0, which is no unknown; the sketch bounds regions and profiles.
    #[default]
    Planar,
    /// Points have three coordinates, all unknowns; the sketch takes points, lines, arcs and splines through fit points
    /// and yields paths and curves, no regions.
    Spatial,
}

/// A plane of the frame of a spatial sketch, by the two axes it holds. The frame of a spatial sketch is that of the
/// world, so the three are the base planes of the part: z = 0 Top, x = 0 Right, y = 0 Front.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FramePlane {
    /// z = 0.
    Xy,
    /// x = 0.
    Yz,
    /// y = 0.
    Zx,
}

impl FramePlane {
    /// The three, in the order of their names (Plane 1, 2, 3).
    pub const ALL: [FramePlane; 3] = [FramePlane::Xy, FramePlane::Yz, FramePlane::Zx];

    /// The unit normal: the axis it does not hold, the cross product of the two it holds in their order.
    pub fn normal(self) -> Vec3 {
        match self {
            FramePlane::Xy => Vec3::Z,
            FramePlane::Yz => Vec3::X,
            FramePlane::Zx => Vec3::Y,
        }
    }
}

/// A sketch: points, entities and constraints in the plane z = 0 of a coordinate system, or in its space
/// ([`SketchSpace`]).
///
/// A sketch is never changed: every editing method changes, solves and analyses in one step and returns a new sketch
/// or an error (see [`Sketch::edit`]); [`Sketch::with_values`] changes values without a solve, and
/// [`Sketch::from_content`] builds a stored sketch without one. Cloning is O(1), because arenas and index share their
/// unchanged parts.
///
/// Invariants: in a planar sketch every point has z exactly 0, in a spatial one every entity is a point, a line, a
/// spline through fit points, an arc, a fixed curve or a fixed plane; entities that meet share the same point; the
/// point `origin` exists, named [`Sketch::origin_name`], and is never removed (the solver holds it at (0, 0)); a
/// spatial sketch has the planes of its frame (`frame_planes`, named [`Sketch::frame_plane_name`]), which are never
/// removed or changed, and a planar one has none; a Surface Sketch is planar and has its boundary (`boundary`, a
/// derivation of kind [`crate::DerivationKind::Boundary`], the only one of its kind), which is never removed or changed
/// in kind, and what it knows of its Faces (`faces`), and every other sketch has neither; every name in `index`
/// denotes a living object with this name, and every object is in `index`; the derivation of every point and entity
/// exists; the pattern and the original of every point and entity of an instance exist, and between edits the instances
/// are those of their patterns ([`crate::pattern`]); only a dimension has an expression; the stored coordinates and
/// radii are the start values of the next solve, and the result of the last one where the sketch was solved (no
/// invariant says that they meet the constraints: [`Sketch::with_values`] and [`Sketch::from_content`] do not solve);
/// `analysis` belongs to the last structural change. Established by [`Sketch::new`], [`Sketch::new_spatial`],
/// [`Sketch::new_on_faces`] and [`Sketch::from_content`] and kept by the editing methods, which solve after every
/// change and, except `drag`, analyse.
///
/// # Cost
/// 1024 bytes inline; on the heap 80 bytes per point, about 150 per entity, 40 per constraint, about 60 per
/// derivation, about 200 per pattern and an entry of the index per object, in nodes shared between versions.
#[derive(Clone, Debug)]
pub struct Sketch {
    name: Name,
    counters: NameCounters,
    next_piece: u32,
    space: SketchSpace,
    frame: Frame,
    origin: SketchPointId,
    /// The planes of the frame of a spatial sketch, in the order of [`FramePlane::ALL`]; none in a planar one.
    frame_planes: Option<[EntityId; 3]>,
    /// The boundary of the Faces of a Surface Sketch; none in every other sketch.
    boundary: Option<DerivationId>,
    /// What a Surface Sketch knows of its Faces; none in every other sketch.
    faces: Option<FacesMemory>,
    points: Arena<SketchPointId, SketchPoint>,
    entities: Arena<EntityId, Entity>,
    constraints: Arena<ConstraintId, SketchConstraint>,
    derivations: Arena<DerivationId, Derivation>,
    patterns: Arena<PatternId, SketchPattern>,
    index: PersistentMap<Name, SketchObject>,
    analysis: SketchAnalysis,
    /// The regions of a sketch laid into a plane of a spatial one ([`Sketch::in_plane_of`]), which keep the names they
    /// have there; none in every other sketch, which forms its own.
    regions: Option<Arc<[Region]>>,
}

impl Sketch {
    /// A planar sketch with the name of its feature (e.g. Sketch 1) and its coordinate system, empty but for its
    /// origin. Fills a gap: the sketch feature creates its sketch empty before the user draws.
    ///
    /// Every sketch has its origin as a point, (0, 0) of its coordinates, which the solver holds there
    /// (see [`Sketch::origin`]). Entities that start there share it, as entities that meet share a point, so that e.g.
    /// a circle whose centre was put on the origin stays there; constraints refer to it as to any point.
    ///
    /// # Preconditions
    /// `frame` is right-handed: z is the normal of the plane, x and y the axes of the sketch.
    pub fn new(name: Name, frame: Frame) -> Sketch {
        Sketch::in_space(name, frame, SketchSpace::Planar)
    }

    /// A spatial sketch with the name of its feature (e.g. 3D Sketch 1) and its coordinate system, empty but for its
    /// origin and the planes of its frame (see [`Sketch::frame_plane`]), as [`Sketch::new`] makes a planar one. Its
    /// points have three coordinates in `frame`.
    ///
    /// # Preconditions
    /// `frame` is right-handed.
    pub fn new_spatial(name: Name, frame: Frame) -> Sketch {
        Sketch::in_space(name, frame, SketchSpace::Spatial)
    }

    /// A Surface Sketch: a planar sketch on the flattening of Faces, with the name of its feature (e.g. "Surface
    /// Sketch 1"), the frame the feature gives it (the tangent plane of the Faces at the origin) and the Faces laid
    /// flat (`faces`), empty but for its origin and the boundary of its Faces: a derivation of kind
    /// [`crate::DerivationKind::Boundary`] that yields `boundary`, made with the sketch and never removed, as a
    /// spatial sketch has the planes of its frame.
    ///
    /// # Preconditions
    /// `frame` is right-handed; `boundary` has the invariants of [`Derived`] and is planar.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a curve of the boundary that is degenerate.
    pub fn new_on_faces(
        name: Name,
        frame: Frame,
        faces: Arc<dyn FacesLaidFlat>,
        boundary: &Derived,
    ) -> Result<Sketch, SketchError> {
        let mut empty = Sketch::new(name, frame);
        empty.set_faces_memory(FacesMemory::Laid(faces));
        let mut work = empty.clone();
        work.add_derivation(DerivationKind::Boundary, Vec::new(), false, boundary)?;
        let boundary = work
            .derivations()
            .find(|(_, d)| d.kind == DerivationKind::Boundary)
            .map(|(id, _)| id)
            .expect("the boundary was just added");
        work.set_boundary(boundary);
        Ok(solve(&work, (&empty).into(), &[], Diagnosis::Conflicts)?.analyzed())
    }

    /// The boundary of the Faces of a Surface Sketch, a derivation the sketch has with itself; none for every other
    /// sketch. A sketch is a Surface Sketch exactly when it has one.
    pub fn boundary(&self) -> Option<DerivationId> {
        self.boundary
    }

    /// What a Surface Sketch knows of its Faces; none in every other sketch.
    pub(crate) fn faces_memory(&self) -> Option<&FacesMemory> {
        self.faces.as_ref()
    }

    /// Sets what a Surface Sketch knows of its Faces, when it is made, restored from its content or laid on Faces.
    ///
    /// # Preconditions
    /// The sketch is planar.
    pub(crate) fn set_faces_memory(&mut self, memory: FacesMemory) {
        assert!(self.space == SketchSpace::Planar, "a Surface Sketch is planar");
        self.faces = Some(memory);
    }

    /// Makes the derivation `id` the boundary of a Surface Sketch, when the sketch is restored from its content.
    ///
    /// # Preconditions
    /// The sketch is planar and has no boundary yet; `id` is a derivation of kind
    /// [`crate::DerivationKind::Boundary`].
    pub(crate) fn set_boundary(&mut self, id: DerivationId) {
        assert!(
            self.space == SketchSpace::Planar && self.boundary.is_none(),
            "a planar sketch has at most one boundary"
        );
        assert!(
            self.derivation(id).kind == DerivationKind::Boundary,
            "the boundary is a derivation of its kind"
        );
        self.boundary = Some(id);
    }

    /// An empty sketch in `space`, with its origin and, in space, the planes of its frame.
    pub(crate) fn in_space(name: Name, frame: Frame, space: SketchSpace) -> Sketch {
        assert!(!frame.is_mirrored(), "the frame of a sketch is right-handed");
        let mut points = Arena::new();
        let origin_name = Sketch::origin_name(&name);
        let origin = points.insert(SketchPoint {
            name: origin_name.clone(),
            position: Vec3::ZERO,
            derivations: Vec::new(),
            follows: false,
            copy: None,
            instance: None,
        });
        let mut index = PersistentMap::new();
        index.set(origin_name, SketchObject::Point(origin));
        let mut entities = Arena::new();
        let frame_planes = match space {
            SketchSpace::Planar => None,
            SketchSpace::Spatial => Some(FramePlane::ALL.map(|plane| {
                let name = Sketch::frame_plane_name(&name, plane);
                let id = entities.insert(Entity {
                    name: name.clone(),
                    geometry: EntityGeometry::FixedPlane(FixedPlaneEntity {
                        origin: Vec3::ZERO,
                        normal: plane.normal(),
                    }),
                    construction: true,
                    derivations: Vec::new(),
                    follows: false,
                    copy: None,
                    instance: None,
                });
                index.set(name, SketchObject::Entity(id));
                id
            })),
        };
        Sketch {
            name,
            counters: NameCounters::new(),
            next_piece: FIRST_NUMBER,
            space,
            frame,
            origin,
            frame_planes,
            boundary: None,
            faces: None,
            points,
            entities,
            constraints: Arena::new(),
            derivations: Arena::new(),
            patterns: Arena::new(),
            index,
            analysis: SketchAnalysis::default(),
            regions: None,
        }
    }

    /// This spatial sketch laid into the plane `plane` (a frame in its coordinates) as a planar one: every point
    /// dropped onto the plane, the frame that of the plane in the world, everything under its name and its ID. The
    /// entities of `bounding` bound its regions, all others are construction geometry. A curve taken over as it is
    /// becomes its image in the plane where it lies in it. A sketch to read (its curves, contours and walls), not to
    /// edit: its constraints are those of the spatial sketch.
    ///
    /// # Preconditions
    /// The sketch is spatial; `plane` is right-handed; the curves of `bounding` lie in it within the linear resolution.
    ///
    /// # Cost
    /// O(points + entities): the arenas are copied where they change.
    pub(crate) fn laid_in(&self, plane: &Frame, bounding: &BTreeSet<EntityId>) -> Sketch {
        assert!(self.space == SketchSpace::Spatial, "a planar sketch lies in its plane");
        let into = plane.to_world().inverse();
        let mut laid = Sketch {
            space: SketchSpace::Planar,
            frame: plane.transformed(&self.frame.to_world()),
            frame_planes: None,
            ..self.clone()
        };
        let points: Vec<SketchPointId> = self.points.iter().map(|(id, _)| id).collect();
        for id in points {
            let point = laid.points.get_mut(id);
            point.position = in_plane(into.apply_point(point.position));
        }
        let own = Plane::new(*plane);
        let flat = Surface::Plane(Plane::new(Frame::WORLD));
        let entities: Vec<EntityId> = self.entities.iter().map(|(id, _)| id).collect();
        for id in entities {
            let entity = laid.entities.get_mut(id);
            entity.construction |= !bounding.contains(&id);
            if let EntityGeometry::FixedCurve(fixed) = &mut entity.geometry
                && let Some((image, _)) = fixed.curve.in_plane(&own, fixed.t0, fixed.t1)
            {
                let (curve, scale, shift) = image.curve_on(&flat);
                fixed.curve = Arc::new(curve);
                (fixed.t0, fixed.t1) = (scale * fixed.t0 + shift, scale * fixed.t1 + shift);
            }
        }
        laid
    }

    /// The sketch with `regions` as its regions, those of a spatial sketch in the plane it is laid into.
    pub(crate) fn with_regions(self, regions: Vec<Region>) -> Sketch {
        Sketch {
            regions: Some(regions.into()),
            ..self
        }
    }

    /// The regions a sketch laid into a plane of a spatial one has from there; none for every other sketch.
    pub(crate) fn laid_regions(&self) -> Option<&[Region]> {
        self.regions.as_deref()
    }

    /// The name of a plane of the frame of the spatial sketch named `sketch`: 3D Sketch 1 / Plane 1, 2 and 3 for the
    /// planes z = 0, x = 0 and y = 0, numbered in the order of [`FramePlane::ALL`].
    pub fn frame_plane_name(sketch: &Name, plane: FramePlane) -> Name {
        let number = FIRST_NUMBER + FramePlane::ALL.iter().position(|&p| p == plane).expect("one of all") as u32;
        Name::numbered(Some(sketch.clone()), Token::Plane, number)
    }

    /// A plane of the frame of a spatial sketch: an entity of the sketch (a [`FixedPlaneEntity`]) that exists with it
    /// and is never removed, as its origin.
    ///
    /// # Preconditions
    /// The sketch is spatial.
    pub fn frame_plane(&self, plane: FramePlane) -> EntityId {
        let planes = self.frame_planes.expect("a spatial sketch has the planes of its frame");
        planes[FramePlane::ALL.iter().position(|&p| p == plane).expect("one of all")]
    }

    /// Whether an entity is a plane of the frame, which the sketch has with itself.
    pub fn is_frame_plane(&self, id: EntityId) -> bool {
        self.frame_plane_of(id).is_some()
    }

    /// The plane of the frame an entity is, if it is one.
    pub fn frame_plane_of(&self, id: EntityId) -> Option<FramePlane> {
        let planes = self.frame_planes?;
        FramePlane::ALL
            .into_iter()
            .zip(planes)
            .find(|&(_, p)| p == id)
            .map(|(plane, _)| plane)
    }

    /// The name of the origin of the sketch named `sketch`, e.g. Sketch 1 / Origin 1.
    pub fn origin_name(sketch: &Name) -> Name {
        Name::numbered(Some(sketch.clone()), Token::Origin, FIRST_NUMBER)
    }

    /// The origin: the point (0, 0) of the sketch's coordinates, fixed there and never removed.
    pub fn origin(&self) -> SketchPointId {
        self.origin
    }

    /// The same sketch in another coordinate system. Fills a gap: the sketch feature determines the frame from its
    /// plane at every regeneration and hands it to the sketch. The coordinates are those of the sketch and do not
    /// change, so nothing needs solving.
    ///
    /// # Preconditions
    /// `frame` is right-handed.
    ///
    /// # Cost
    /// O(1).
    pub fn with_frame(&self, frame: Frame) -> Sketch {
        assert!(!frame.is_mirrored(), "the frame of a sketch is right-handed");
        Sketch { frame, ..self.clone() }
    }

    /// The name of the sketch feature, e.g. Sketch 1; the base of every name in the sketch.
    pub fn name(&self) -> &Name {
        &self.name
    }

    /// The coordinate system: origin and axes of the sketch in space.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The space the sketch lies in.
    pub fn space(&self) -> SketchSpace {
        self.space
    }

    /// The number of coordinates of a point that the solver moves: 2 in a planar sketch, 3 in a spatial one.
    pub(crate) fn dimension(&self) -> usize {
        match self.space {
            SketchSpace::Planar => PLANAR_DIMENSION,
            SketchSpace::Spatial => SPATIAL_DIMENSION,
        }
    }

    /// A position as a point of the sketch has it: in a planar sketch its z dropped, in a spatial one as it is.
    pub(crate) fn placed(&self, position: Vec3) -> Vec3 {
        match self.space {
            SketchSpace::Planar => in_plane(position),
            SketchSpace::Spatial => position,
        }
    }

    /// The result of the last analysis.
    pub fn analysis(&self) -> &SketchAnalysis {
        &self.analysis
    }

    /// Every point, ascending by ID (the order of creation), the copies on other turns of a Surface Sketch included.
    pub fn points(&self) -> impl Iterator<Item = (SketchPointId, &SketchPoint)> + '_ {
        self.points.iter()
    }

    /// Every entity, ascending by ID, the copies on other turns of a Surface Sketch included; the geometry of the
    /// sketch alone is [`Sketch::own_entities`].
    pub fn entities(&self) -> impl Iterator<Item = (EntityId, &Entity)> + '_ {
        self.entities.iter()
    }

    /// Every entity that is geometry of the sketch, ascending by ID: all but the copies on other turns of a Surface
    /// Sketch, which only stand for their originals where relations name them there.
    pub fn own_entities(&self) -> impl Iterator<Item = (EntityId, &Entity)> + '_ {
        self.entities.iter().filter(|(_, e)| e.copy.is_none())
    }

    /// Every constraint, ascending by ID.
    pub fn constraints(&self) -> impl Iterator<Item = (ConstraintId, &SketchConstraint)> + '_ {
        self.constraints.iter()
    }

    /// The point with this ID.
    ///
    /// # Preconditions
    /// The point exists in this sketch.
    pub fn point(&self, id: SketchPointId) -> &SketchPoint {
        self.points.get(id)
    }

    /// The entity with this ID.
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    pub fn entity(&self, id: EntityId) -> &Entity {
        self.entities.get(id)
    }

    /// The constraint with this ID.
    ///
    /// # Preconditions
    /// The constraint exists in this sketch.
    pub fn constraint(&self, id: ConstraintId) -> &SketchConstraint {
        self.constraints.get(id)
    }

    /// The constraint with this ID, if it exists in this sketch (e.g. a version from before a change).
    pub(crate) fn try_constraint(&self, id: ConstraintId) -> Option<&SketchConstraint> {
        self.constraints.try_get(id)
    }

    /// What the name denotes in this sketch.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] if it denotes no object of this sketch.
    ///
    /// # Cost
    /// One lookup in the index.
    pub fn object(&self, name: &Name) -> Result<SketchObject, SketchError> {
        self.index
            .get(name)
            .copied()
            .ok_or_else(|| SketchError::Unknown(name.clone()))
    }

    /// The name of the object with this ID; none where this sketch has none. IDs are never given twice, so it is the
    /// same object as in a sketch that was changed from this one.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn known_as(&self, object: SketchObject) -> Option<&Name> {
        match object {
            SketchObject::Point(id) => self.try_point(id).map(|point| &point.name),
            SketchObject::Entity(id) => self.try_entity(id).map(|entity| &entity.name),
            SketchObject::Constraint(id) => self.constraints.try_get(id).map(|constraint| &constraint.name),
            SketchObject::Derivation(id) => self.derivations.try_get(id).map(|derivation| &derivation.name),
            SketchObject::Pattern(id) => self.patterns.try_get(id).map(|pattern| &pattern.name),
        }
    }

    /// The names of the objects of this sketch that `before` has none of: its points, then its entities, its
    /// constraints, its derivations and its patterns, each in the order of their IDs. What a batch of edits added to
    /// `before`, whichever edit made it and whether it reports it: what an edit creates, the legs and the copies on
    /// other turns made with it, and the geometry a derivation yields. An object the batch only changed keeps its name
    /// and is none of them.
    ///
    /// # Parameters
    /// - `before`: the sketch to compare with, e.g. the one the batch was applied to.
    ///
    /// # Returns
    /// The names, each once.
    ///
    /// # Cost
    /// One lookup in the index of `before` per object of this sketch, and one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{EntityGeometry, LineEntity, Sketch};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("x is not parallel to z");
    /// let sketch = Sketch::new(Name::numbered(None, Token::Sketch, 1), frame);
    /// let (before, start) = sketch.add_point(Vec3::ZERO)?;
    /// let (with_end, end) = before.add_point(Vec3::new(10.0, 0.0, 0.0))?;
    /// let line = EntityGeometry::Line(LineEntity { start, end: end.clone() });
    /// let (after, line) = with_end.add_entity(line, false)?;
    /// // The second point and the line are new; the first point and the origin were there before.
    /// assert_eq!(after.added_since(&before), vec![end, line]);
    /// assert!(before.added_since(&after).is_empty());
    /// # Ok::<(), pm_sketch::SketchError>(())
    /// ```
    pub fn added_since(&self, before: &Sketch) -> Vec<Name> {
        let points = self.points().map(|(_, p)| &p.name);
        let entities = self.entities().map(|(_, e)| &e.name);
        let constraints = self.constraints().map(|(_, c)| &c.name);
        let derivations = self.derivations().map(|(_, d)| &d.name);
        let patterns = self.patterns().map(|(_, p)| &p.name);
        points
            .chain(entities)
            .chain(constraints)
            .chain(derivations)
            .chain(patterns)
            .filter(|name| before.object(name).is_err())
            .cloned()
            .collect()
    }

    /// The points that lie on the curve of the entity by the structure of the sketch: those the entity is built on
    /// that lie on its curve ([`EntityGeometry::points_on_curve`]), its ends first, then those a constraint holds on it
    /// ([`Constraint::held_on_curve`]), ascending by the ID of the constraint. The sketch keeps them on the curve
    /// wherever both move; a point that only lies near the curve is none of them.
    ///
    /// # Cost
    /// O(points of the entity + constraints), without allocation.
    pub(crate) fn points_on(&self, entity: EntityId) -> impl Iterator<Item = SketchPointId> + '_ {
        let held = self
            .constraints()
            .filter_map(|(_, c)| c.constraint.held_on_curve())
            .filter(move |&(_, on)| on == entity)
            .map(|(point, _)| point);
        self.entity(entity).geometry.points_on_curve().chain(held)
    }

    /// Whether the point lies on the curve of the entity by the structure of the sketch ([`Sketch::points_on`]).
    ///
    /// # Cost
    /// O(points of the entity + constraints), without allocation.
    pub(crate) fn is_on_curve(&self, point: SketchPointId, entity: EntityId) -> bool {
        self.points_on(entity).any(|p| p == point)
    }

    /// The common point of two curves, at which the solver formulates their tangency and their continuity:
    ///
    /// 1. where the two meet ([`Sketch::meeting_point`]): an end they share, even if a constraint puts another point on
    ///    both, else an end of the one at a known place of the other. A continuity that is taken by derivatives has its
    ///    parameters only there, so with a spline by control points nothing else counts;
    /// 2. the first point on `a` that is on `b` as well by the structure of the sketch ([`Sketch::points_on`]): a point
    ///    both are built on, or one a constraint holds on a curve. Of a conic only an end counts, as only there its
    ///    points give its tangent;
    /// 3. where the structure has none, of two lines, arcs or circles the first point on `a`, else on `b`, that no solve
    ///    moves and that lies on the other curve, which none moves either ([`Sketch::is_on_unmoved`]): the model puts it
    ///    there. Which of several does not matter: two such curves that are tangent and meet in two points are the same
    ///    line or circle.
    ///
    /// The third rule reads places and holds as long as the model leaves the point there, so nothing may rest on it that
    /// is lost without it: the tangency of these kinds has a formulation without a common point.
    ///
    /// # Parameters
    /// - `a`: the first curve, whose points are tried in their order.
    /// - `b`: the second curve.
    ///
    /// # Returns
    /// The point, or none if neither the structure nor the model puts one on both.
    ///
    /// # Cost
    /// O((p + h) · (q + constraints)) for the p points `a` is built on, the h points constraints hold on it and the q
    /// points `b` is built on, without allocation.
    pub(crate) fn common_point(&self, a: EntityId, b: EntityId) -> Option<SketchPointId> {
        let by_derivatives = |e: EntityId| matches!(self.entity(e).geometry, EntityGeometry::ControlPointSpline(_));
        let meeting = self.meeting_point(a, b);
        if meeting.is_some() || by_derivatives(a) || by_derivatives(b) {
            return meeting;
        }
        let is_told = |p: SketchPointId, e: EntityId| match &self.entity(e).geometry {
            conic @ EntityGeometry::Conic(_) => conic.ends_at(&p),
            _ => true,
        };
        let by_structure = self
            .points_on(a)
            .find(|&p| is_told(p, a) && is_told(p, b) && self.is_on_curve(p, b));
        let by_the_model = |a, b| self.points_on(a).find(|&p| self.is_on_unmoved(p, a, b));
        by_structure
            .or_else(|| by_the_model(a, b))
            .or_else(|| by_the_model(b, a))
    }

    /// Whether `point` is a point of both curves as [`Sketch::common_point`] takes one, of two lines, arcs or circles.
    ///
    /// # Cost
    /// O(points of the curves + constraints), without allocation.
    pub(crate) fn is_on_both(&self, point: SketchPointId, [a, b]: [EntityId; 2]) -> bool {
        match (self.is_on_curve(point, a), self.is_on_curve(point, b)) {
            (true, true) => true,
            (true, false) => self.is_on_unmoved(point, a, b),
            (false, true) => self.is_on_unmoved(point, b, a),
            (false, false) => false,
        }
    }

    /// Whether `point`, a point on `curve`, is one no solve moves and lies on `other`, which none moves either
    /// ([`Sketch::is_unmoved`]), within the linear resolution, as the sketch lies now. On `other` is also what lies on
    /// it beyond its ends, on the straight line or the circle of it: the tangency of an arc holds on all of its circle.
    /// Of lines, arcs and circles only; false for a curve of another kind, a fixed curve on a circle included.
    ///
    /// # Cost
    /// O(1).
    fn is_on_unmoved(&self, point: SketchPointId, curve: EntityId, other: EntityId) -> bool {
        let is_line_or_round = |e: EntityId| {
            matches!(
                self.entity(e).geometry,
                EntityGeometry::Line(_) | EntityGeometry::Arc(_) | EntityGeometry::Circle(_)
            )
        };
        if ![curve, other].into_iter().all(is_line_or_round) || !self.is_fixed(point) || !self.is_unmoved(other) {
            return false;
        }
        let place = self.point(point).position;
        let other = self.entity_curve(other).ok().flatten();
        other.is_some_and(|other| other.carries(place))
    }

    /// True if the name denotes an entity of this sketch that is construction geometry, which bounds no region; false
    /// for any other object and for a name that denotes none.
    ///
    /// # Cost
    /// One lookup in the index.
    pub fn is_construction(&self, name: &Name) -> bool {
        matches!(self.object(name), Ok(SketchObject::Entity(e)) if self.entity(e).construction)
    }

    /// The Curve on the Faces of a Surface Sketch that the entity named `name` was converted from, which is its image
    /// there ([`EntityGeometry::curve_on_faces`]); none for any other entity, for a stroke of a text and for a name
    /// that denotes no entity of this sketch.
    ///
    /// # Cost
    /// One lookup in the index.
    pub fn curve_on_faces(&self, name: &Name) -> Option<&CurveOnFaces> {
        match self.object(name) {
            Ok(SketchObject::Entity(e)) => self.entity(e).geometry.curve_on_faces(),
            Ok(
                SketchObject::Point(_)
                | SketchObject::Constraint(_)
                | SketchObject::Derivation(_)
                | SketchObject::Pattern(_),
            )
            | Err(_) => None,
        }
    }

    /// The geometry of an entity with the names of its points, as the interface shows it.
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    pub fn named_geometry(&self, id: EntityId) -> EntityGeometry<Name> {
        self.entity(id).geometry.map(|&p| self.point(p).name.clone())
    }

    /// A constraint with the names of its points and entities, as the interface shows it.
    ///
    /// # Preconditions
    /// The constraint exists in this sketch.
    pub fn named_constraint(&self, id: ConstraintId) -> Constraint<Name, Name> {
        self.constraint(id)
            .constraint
            .map(|&p| self.point(p).name.clone(), |&e| self.entity(e).name.clone())
    }

    /// The point a name denotes.
    pub(crate) fn point_id(&self, name: &Name) -> Result<SketchPointId, SketchError> {
        match self.object(name)? {
            SketchObject::Point(id) => Ok(id),
            SketchObject::Entity(_)
            | SketchObject::Constraint(_)
            | SketchObject::Derivation(_)
            | SketchObject::Pattern(_) => Err(SketchError::WrongEntityKind(name.clone())),
        }
    }

    /// The entity a name denotes.
    pub(crate) fn entity_id(&self, name: &Name) -> Result<EntityId, SketchError> {
        match self.object(name)? {
            SketchObject::Entity(id) => Ok(id),
            SketchObject::Point(_)
            | SketchObject::Constraint(_)
            | SketchObject::Derivation(_)
            | SketchObject::Pattern(_) => Err(SketchError::WrongEntityKind(name.clone())),
        }
    }

    /// The constraint a name denotes.
    pub(crate) fn constraint_id(&self, name: &Name) -> Result<ConstraintId, SketchError> {
        match self.object(name)? {
            SketchObject::Constraint(id) => Ok(id),
            SketchObject::Point(_)
            | SketchObject::Entity(_)
            | SketchObject::Derivation(_)
            | SketchObject::Pattern(_) => Err(SketchError::WrongEntityKind(name.clone())),
        }
    }

    /// The derivations the names denote, in their order.
    pub(crate) fn derivation_ids(&self, names: &[Name]) -> Result<Vec<DerivationId>, SketchError> {
        names.iter().map(|name| self.derivation_id(name)).collect()
    }

    /// The derivation a name denotes.
    pub(crate) fn derivation_id(&self, name: &Name) -> Result<DerivationId, SketchError> {
        match self.object(name)? {
            SketchObject::Derivation(id) => Ok(id),
            SketchObject::Point(_)
            | SketchObject::Entity(_)
            | SketchObject::Constraint(_)
            | SketchObject::Pattern(_) => Err(SketchError::WrongEntityKind(name.clone())),
        }
    }

    /// True if the point is held where it is: the origin, a point of a derivation, a copy on another turn of a Surface
    /// Sketch (held at its original moved by Rᵗᵘʳⁿ) or a point of an instance of a pattern (held at its original moved
    /// to the instance). Such a point stays when it is merged with another, and two of them cannot be merged.
    pub fn is_held(&self, id: SketchPointId) -> bool {
        let point = self.point(id);
        id == self.origin || point.is_derived() || point.copy.is_some() || point.instance.is_some()
    }

    /// True if no solve moves the point: the origin, a point of a derivation, which follows the model, or a copy of one
    /// on another turn of a Surface Sketch. A point that a constraint fixes is none: the constraint can go.
    pub(crate) fn is_fixed(&self, id: SketchPointId) -> bool {
        let point = self.point(id);
        let original = point.copy.map_or(id, |copy| copy.of);
        original == self.origin || self.point(original).is_taken()
    }

    /// True if no solve moves the entity: one of a derivation, a copy of one on another turn of a Surface Sketch, or a
    /// line between two points that none moves ([`Sketch::is_fixed`]).
    pub(crate) fn is_unmoved(&self, id: EntityId) -> bool {
        let entity = self.entity(id);
        let original = entity.copy.map_or(id, |copy| copy.of);
        let is_between_fixed = match &entity.geometry {
            EntityGeometry::Line(line) => self.is_fixed(line.start) && self.is_fixed(line.end),
            _ => false,
        };
        is_between_fixed || self.entity(original).is_taken()
    }

    /// The points that a constraint fixes where they are. No solve moves them either as long as it is there
    /// ([`Sketch::is_fixed`] tells the points of which that holds always).
    ///
    /// # Cost
    /// O(constraints).
    pub(crate) fn points_fixed_by_constraints(&self) -> BTreeSet<SketchPointId> {
        let fixed = self.constraints().filter_map(|(_, held)| match held.constraint {
            Constraint::Geometric(GeometricConstraint::Fix { point }) => Some(point),
            _ => None,
        });
        fixed.collect()
    }

    /// Why a point cannot be deleted or moved by an edit, as an error: [`SketchError::Origin`] for the origin,
    /// [`SketchError::Derived`] with its name for a point of a derivation or a copy on another turn,
    /// [`SketchError::FollowsSeed`] with it for a point of an instance of a pattern; nothing for a point that is not
    /// held ([`Sketch::is_held`]).
    pub(crate) fn refuse_held(&self, id: SketchPointId) -> Result<(), SketchError> {
        if id == self.origin {
            return Err(SketchError::Origin);
        }
        let point = self.point(id);
        match point.instance {
            _ if point.is_derived() || point.copy.is_some() => Err(SketchError::Derived(point.name.clone())),
            Some(_) => Err(SketchError::FollowsSeed(point.name.clone())),
            None => Ok(()),
        }
    }

    /// Why the editing methods that change an entity on its own refuse it: [`SketchError::Derived`] if it is a copy on
    /// another turn or belongs to a derivation, [`SketchError::FollowsSeed`] if it is of an instance of a pattern,
    /// [`SketchError::Origin`] for a plane of the frame, which the sketch keeps as its origin, otherwise nothing.
    pub(crate) fn refuse_derived(&self, id: EntityId) -> Result<(), SketchError> {
        if self.is_frame_plane(id) {
            return Err(SketchError::Origin);
        }
        let entity = self.entity(id);
        match entity.instance {
            _ if entity.is_derived() || entity.copy.is_some() => Err(SketchError::Derived(entity.name.clone())),
            Some(_) => Err(SketchError::FollowsSeed(entity.name.clone())),
            None => Ok(()),
        }
    }

    /// Includes a newly named Point entity in the analysis. It adds no unknown or equation and is
    /// determined exactly when its point is. A change to the points themselves requires a fresh analysis.
    ///
    /// # Cost
    /// Two binary searches and at most one insertion in the sorted names.
    pub(crate) fn analyze_point_entity(&mut self, name: &Name, point: SketchPointId) {
        if self.analysis.is_determined(&self.point(point).name)
            && let Err(i) = self.analysis.determined.binary_search(name)
        {
            self.analysis.determined.insert(i, name.clone());
        }
    }

    /// Replaces the analysis, after a structural change was solved.
    pub(crate) fn set_analysis(&mut self, analysis: SketchAnalysis) {
        self.analysis = analysis;
    }

    /// Appends a point at `position` (in a planar sketch its z discarded: the plane of the sketch is z = 0) with the
    /// next number of points.
    pub(crate) fn insert_point(&mut self, position: Vec3) -> (SketchPointId, Name) {
        let name = Name::numbered(
            Some(self.name.clone()),
            Token::SketchPoint,
            self.counters.next(Token::SketchPoint),
        );
        (self.insert_named_point(name.clone(), position), name)
    }

    /// Appends a point with this name at `position` (in a planar sketch its z discarded). Every point of a sketch comes
    /// from here.
    ///
    /// # Preconditions
    /// The name is new in the sketch; `position` is finite.
    pub(crate) fn insert_named_point(&mut self, name: Name, position: Vec3) -> SketchPointId {
        self.insert_point_of(name, position, Vec::new())
    }

    /// Appends a point of derivations with this name at `position` (in a planar sketch its z discarded).
    ///
    /// # Preconditions
    /// The name is new in the sketch; `position` is finite; the derivations exist, at least one.
    pub(crate) fn insert_derived_point(
        &mut self,
        name: Name,
        position: Vec3,
        derivations: Vec<DerivationId>,
    ) -> SketchPointId {
        assert!(!derivations.is_empty(), "a derived point belongs to a derivation");
        self.insert_point_of(name, position, derivations)
    }

    /// Appends a point; every point of a sketch comes from here.
    fn insert_point_of(&mut self, name: Name, position: Vec3, derivations: Vec<DerivationId>) -> SketchPointId {
        assert!(position.is_finite(), "a point has finite coordinates, got {position:?}");
        assert!(
            !self.index.contains_key(&name),
            "the name {name:?} is new in the sketch"
        );
        let id = self.points.insert(SketchPoint {
            name: name.clone(),
            position: self.placed(position),
            follows: self.is_of_own_offset(&derivations),
            derivations,
            copy: None,
            instance: None,
        });
        self.index.set(name, SketchObject::Point(id));
        id
    }

    /// The name of a new entity or derivation of this kind: the sketch, the kind and the next number of the kind.
    pub(crate) fn new_entity_name(&mut self, kind: Token) -> Name {
        Name::numbered(Some(self.name.clone()), kind, self.counters.next(kind))
    }

    /// The name of a piece of `original` after a split or trim: the original with a link `Piece` in this sketch and
    /// the next number of pieces, stored so that it does not depend on the geometry.
    pub(crate) fn piece_name(&mut self, original: &Name) -> Name {
        let number = self.next_piece;
        self.next_piece = number
            .checked_add(1)
            .unwrap_or_else(|| panic!("the numbers of pieces of a sketch are exhausted"));
        Name::linked(
            original.clone(),
            Link::new(
                LinkKind::Piece,
                self.name.clone(),
                Key {
                    evidence: Evidence::Stored(vec![number]),
                    rank: NO_RANK,
                    ambiguous: false,
                },
                None,
            ),
        )
    }

    /// Appends an entity with this name.
    ///
    /// # Preconditions
    /// The name is new in the sketch, and the entity's invariant holds.
    pub(crate) fn insert_entity(
        &mut self,
        name: Name,
        geometry: EntityGeometry<SketchPointId>,
        construction: bool,
    ) -> EntityId {
        assert!(
            !self.index.contains_key(&name),
            "the name {name:?} is new in the sketch"
        );
        let id = self.entities.insert(Entity {
            name: name.clone(),
            geometry,
            construction,
            derivations: Vec::new(),
            follows: false,
            copy: None,
            instance: None,
        });
        self.index.set(name, SketchObject::Entity(id));
        id
    }

    /// Marks a point as the copy `copy` on another turn (see [`crate::TurnCopy`]).
    ///
    /// # Preconditions
    /// The point and the original exist; the original is no copy; the turn is not 0.
    pub(crate) fn set_point_copy(&mut self, id: SketchPointId, copy: TurnCopy<SketchPointId>) {
        assert!(
            copy.turn != 0 && self.point(copy.of).copy.is_none(),
            "a copy is of an original on another turn"
        );
        self.points.get_mut(id).copy = Some(copy);
    }

    /// Marks an entity as the copy `copy` on another turn (see [`crate::TurnCopy`]).
    ///
    /// # Preconditions
    /// The entity and the original exist; the original is no copy; the turn is not 0.
    pub(crate) fn set_entity_copy(&mut self, id: EntityId, copy: TurnCopy<EntityId>) {
        assert!(
            copy.turn != 0 && self.entity(copy.of).copy.is_none(),
            "a copy is of an original on another turn"
        );
        self.entities.get_mut(id).copy = Some(copy);
    }

    /// Marks a point as repeating `instance.of` in an instance of a pattern.
    ///
    /// # Preconditions
    /// The point, its original and the pattern exist; the instance is not the seed.
    pub(crate) fn set_point_instance(&mut self, id: SketchPointId, instance: InstanceOf<SketchPointId>) {
        assert!(!instance.steps.is_seed(), "an instance is some steps from its seed");
        self.points.get_mut(id).instance = Some(instance);
    }

    /// Marks an entity as repeating `instance.of` in an instance of a pattern.
    ///
    /// # Preconditions
    /// The entity, its seed and the pattern exist; the instance is not the seed.
    pub(crate) fn set_entity_instance(&mut self, id: EntityId, instance: InstanceOf<EntityId>) {
        assert!(!instance.steps.is_seed(), "an instance is some steps from its seed");
        self.entities.get_mut(id).instance = Some(instance);
    }

    /// Makes the entity construction geometry or not.
    pub(crate) fn set_construction(&mut self, id: EntityId, construction: bool) {
        self.entities.get_mut(id).construction = construction;
    }

    /// The patterns, for their module.
    pub(crate) fn patterns_arena(&self) -> &Arena<PatternId, SketchPattern> {
        &self.patterns
    }

    /// The patterns, writable, for their module.
    pub(crate) fn patterns_arena_mut(&mut self) -> &mut Arena<PatternId, SketchPattern> {
        &mut self.patterns
    }

    /// Appends a pattern with its name.
    ///
    /// # Preconditions
    /// The name is new in the sketch.
    pub(crate) fn insert_pattern(&mut self, pattern: SketchPattern) -> PatternId {
        let name = pattern.name.clone();
        assert!(
            !self.index.contains_key(&name),
            "the name {name:?} is new in the sketch"
        );
        let id = self.patterns.insert(pattern);
        self.index.set(name, SketchObject::Pattern(id));
        id
    }

    /// Removes a pattern with its name (not its instances and its steps).
    pub(crate) fn remove_pattern_only(&mut self, id: PatternId) {
        let pattern = self.patterns.remove(id);
        self.index.remove(&pattern.name);
    }

    /// Makes the points and the entities of the instances of a pattern ones of the user, where they are and under their
    /// names: they no longer follow what they repeat.
    ///
    /// # Cost
    /// O(points + entities).
    pub(crate) fn clear_instances(&mut self, pattern: PatternId) {
        let points: Vec<SketchPointId> = self
            .points()
            .filter(|(_, p)| p.instance.is_some_and(|i| i.pattern == pattern))
            .map(|(id, _)| id)
            .collect();
        for id in points {
            self.points.get_mut(id).instance = None;
        }
        let entities: Vec<EntityId> = self
            .entities()
            .filter(|(_, e)| e.instance.is_some_and(|i| i.pattern == pattern))
            .map(|(id, _)| id)
            .collect();
        for id in entities {
            self.entities.get_mut(id).instance = None;
        }
    }

    /// Makes the copy point `id` a point of the user where it is: it no longer follows its original on its turn.
    ///
    /// # Preconditions
    /// The point exists.
    pub(crate) fn clear_point_copy(&mut self, id: SketchPointId) {
        self.points.get_mut(id).copy = None;
    }

    /// Takes a Surface Sketch off its Faces: it forgets them, with the places of its points, and has no boundary
    /// anymore, so that it is a planar sketch like any other.
    ///
    /// # Preconditions
    /// The derivation of the boundary is removed already, with what it yields.
    pub(crate) fn forget_faces(&mut self) {
        assert!(
            self.boundary.is_none_or(|id| self.derivations.try_get(id).is_none()),
            "the boundary is removed before the sketch forgets its Faces"
        );
        self.boundary = None;
        self.faces = None;
    }

    /// Sets the derivations a point belongs to.
    ///
    /// # Preconditions
    /// The point and the derivations exist; at least one derivation: a point that is of none any more is one of the
    /// user ([`Sketch::free_taken_point`]).
    pub(crate) fn set_point_derivations(&mut self, id: SketchPointId, derivations: Vec<DerivationId>) {
        assert!(!derivations.is_empty(), "a derived point belongs to a derivation");
        let follows = self.is_of_own_offset(&derivations);
        let point = self.points.get_mut(id);
        (point.derivations, point.follows) = (derivations, follows);
    }

    /// Sets the derivations an entity belongs to, and whether it is construction geometry.
    ///
    /// # Preconditions
    /// The entity and the derivations exist; at least one derivation.
    pub(crate) fn set_entity_derivations(&mut self, id: EntityId, derivations: Vec<DerivationId>, construction: bool) {
        assert!(!derivations.is_empty(), "a derived entity belongs to a derivation");
        let follows = self.is_of_own_offset(&derivations);
        let entity = self.entities.get_mut(id);
        (entity.derivations, entity.follows) = (derivations, follows);
        entity.construction = construction;
    }

    /// Makes a point of derivations one of the user where it is, with all that uses it and repeats it. It keeps its ID,
    /// so that an edit goes on with it, and gets the name of a new point, as a derivation may yield another one under
    /// the name it had.
    ///
    /// # Preconditions
    /// The point exists and belongs to a derivation.
    ///
    /// # Cost
    /// That of [`Sketch::rename`] for one point.
    pub(crate) fn free_taken_point(&mut self, id: SketchPointId) {
        let name = self.new_entity_name(Token::SketchPoint);
        let point = self.points.get_mut(id);
        assert!(
            !point.derivations.is_empty(),
            "only a point of a derivation is let go of it"
        );
        (point.derivations, point.follows) = (Vec::new(), false);
        self.rename(vec![(SketchObject::Point(id), name)]);
    }

    /// Makes an entity of derivations one of the user as it is, with its ID, named as a piece of what it was
    /// ([`Sketch::piece_name`]), so that references find it.
    ///
    /// # Preconditions
    /// The entity exists and belongs to a derivation. The caller gives a fixed curve another geometry, as the user has
    /// none.
    ///
    /// # Cost
    /// That of [`Sketch::rename`] for one entity.
    pub(crate) fn free_taken_entity(&mut self, id: EntityId) {
        let entity = self.entities.get_mut(id);
        assert!(
            !entity.derivations.is_empty(),
            "only an entity of a derivation is let go of it"
        );
        (entity.derivations, entity.follows) = (Vec::new(), false);
        let had = entity.name.clone();
        let name = self.piece_name(&had);
        self.rename(vec![(SketchObject::Entity(id), name)]);
    }

    /// Gives points and entities other names, all at once, so that one may take the name another gives up; the
    /// instances of patterns that repeat them are named after them again, and the analysis knows all of them by their
    /// new names.
    ///
    /// # Preconditions
    /// The objects exist, each at most once; they are points and entities; after the change every name of the sketch is
    /// unique.
    ///
    /// # Cost
    /// Two changes of the index per object; O(d log d) for the d determined objects of the analysis; with patterns
    /// O(points + entities) more ([`Sketch::names_of_instances`]).
    pub(crate) fn rename(&mut self, mut names: Vec<(SketchObject, Name)>) {
        if names.is_empty() {
            return;
        }
        names.extend(self.names_of_instances(&names));
        let mut renamed: BTreeMap<Name, Name> = BTreeMap::new();
        for (object, name) in &names {
            let old = match *object {
                SketchObject::Point(id) => std::mem::replace(&mut self.points.get_mut(id).name, name.clone()),
                SketchObject::Entity(id) => std::mem::replace(&mut self.entities.get_mut(id).name, name.clone()),
                SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => {
                    panic!("only points and entities are named after something that changes its name")
                }
            };
            self.index.remove(&old);
            renamed.insert(old, name.clone());
        }
        for (object, name) in names {
            assert!(
                !self.index.contains_key(&name),
                "the name {name:?} is free in the sketch"
            );
            self.index.set(name, object);
        }
        self.analysis.rename(&renamed);
    }

    /// Appends a derivation with its name, without what it yields.
    ///
    /// # Preconditions
    /// The name is new in the sketch.
    pub(crate) fn insert_derivation(&mut self, derivation: Derivation) -> DerivationId {
        let name = derivation.name.clone();
        assert!(
            !self.index.contains_key(&name),
            "the name {name:?} is new in the sketch"
        );
        let id = self.derivations.insert(derivation);
        self.index.set(name, SketchObject::Derivation(id));
        id
    }

    /// The derivations, for the module of derivations.
    pub(crate) fn derivations_arena(&self) -> &Arena<DerivationId, Derivation> {
        &self.derivations
    }

    /// The derivations, writable, for the module of derivations.
    pub(crate) fn derivations_arena_mut(&mut self) -> &mut Arena<DerivationId, Derivation> {
        &mut self.derivations
    }

    /// Removes a derivation with its name (not what it yields).
    pub(crate) fn remove_derivation_only(&mut self, id: DerivationId) {
        let derivation = self.derivations.remove(id);
        self.index.remove(&derivation.name);
    }

    /// Appends a constraint with the next number of constraints.
    pub(crate) fn insert_constraint(
        &mut self,
        constraint: Constraint<SketchPointId, EntityId>,
    ) -> (ConstraintId, Name) {
        let name = Name::numbered(
            Some(self.name.clone()),
            Token::Constraint,
            self.counters.next(Token::Constraint),
        );
        (self.insert_named_constraint(name.clone(), constraint), name)
    }

    /// Appends a constraint with this name.
    ///
    /// # Preconditions
    /// The name is new in the sketch.
    pub(crate) fn insert_named_constraint(
        &mut self,
        name: Name,
        constraint: Constraint<SketchPointId, EntityId>,
    ) -> ConstraintId {
        assert!(
            !self.index.contains_key(&name),
            "the name {name:?} is new in the sketch"
        );
        let id = self.constraints.insert(SketchConstraint {
            name: name.clone(),
            constraint,
            label: None,
            expression: None,
        });
        self.index.set(name, SketchObject::Constraint(id));
        id
    }

    /// The next number of every kind of object.
    pub(crate) fn counters(&self) -> &NameCounters {
        &self.counters
    }

    /// The next number of a piece.
    pub(crate) fn next_piece(&self) -> u32 {
        self.next_piece
    }

    /// Replaces the counters and the next number of a piece, when a sketch is built from its content.
    pub(crate) fn restore_counters(&mut self, counters: NameCounters, next_piece: u32) {
        self.counters = counters;
        self.next_piece = next_piece;
    }

    /// Moves a point (its z discarded).
    pub(crate) fn set_position(&mut self, id: SketchPointId, position: Vec3) {
        self.points.get_mut(id).position = self.placed(position);
    }

    /// Replaces the radius of a circle.
    ///
    /// # Preconditions
    /// The entity is a circle.
    pub(crate) fn set_radius(&mut self, id: EntityId, radius: f64) {
        match &mut self.entities.get_mut(id).geometry {
            EntityGeometry::Circle(c) => c.radius = radius,
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("only a circle has a radius of its own")
            }
        }
    }

    /// Replaces the geometry of an entity, keeping its name.
    pub(crate) fn set_geometry(&mut self, id: EntityId, geometry: EntityGeometry<SketchPointId>) {
        self.entities.get_mut(id).geometry = geometry;
    }

    /// Replaces the condition of a constraint, keeping its name.
    pub(crate) fn set_constraint(&mut self, id: ConstraintId, constraint: Constraint<SketchPointId, EntityId>) {
        self.constraints.get_mut(id).constraint = constraint;
    }

    /// Places the label of a constraint (see [`SketchConstraint::label`]).
    pub(crate) fn set_label(&mut self, id: ConstraintId, label: Option<Vec3>) {
        self.constraints.get_mut(id).label = label;
    }

    /// Sets the expression of a dimension, or removes it (see [`SketchConstraint::expression`]).
    ///
    /// # Preconditions
    /// An expression only on a dimension, a constraint with a value.
    pub(crate) fn set_expression(&mut self, id: ConstraintId, expression: Option<Expression>) {
        let constraint = self.constraints.get_mut(id);
        assert!(
            expression.is_none() || constraint.constraint.value().is_some(),
            "only a dimension follows an expression, not {:?}",
            constraint.name
        );
        constraint.expression = expression;
    }

    /// Removes a point with its name.
    ///
    /// # Preconditions
    /// The point is not the origin.
    pub(crate) fn remove_point(&mut self, id: SketchPointId) {
        assert!(id != self.origin, "the origin of a sketch is never removed");
        let point = self.points.remove(id);
        self.index.remove(&point.name);
    }

    /// Removes an entity with its name (not its constraints and points).
    pub(crate) fn remove_entity_only(&mut self, id: EntityId) {
        let entity = self.entities.remove(id);
        self.index.remove(&entity.name);
    }

    /// Removes a constraint with its name.
    pub(crate) fn delete_constraint(&mut self, id: ConstraintId) {
        let constraint = self.constraints.remove(id);
        self.index.remove(&constraint.name);
    }

    /// The constraints that refer to the entity, ascending by ID.
    ///
    /// # Cost
    /// O(constraints).
    pub(crate) fn constraints_on_entity(&self, entity: EntityId) -> Vec<ConstraintId> {
        self.constraints
            .iter()
            .filter(|(_, c)| c.constraint.entities().contains(&entity))
            .map(|(id, _)| id)
            .collect()
    }

    /// The points of an entity that has to be a line.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with the name of an entity of another kind.
    pub(crate) fn line(&self, id: EntityId) -> Result<&LineEntity<SketchPointId>, SketchError> {
        match &self.entity(id).geometry {
            EntityGeometry::Line(line) => Ok(line),
            _ => Err(SketchError::WrongEntityKind(self.entity(id).name.clone())),
        }
    }

    /// The entities that refer to the point, ascending by ID.
    ///
    /// # Cost
    /// O(entities).
    pub(crate) fn entities_on_point(&self, point: SketchPointId) -> Vec<EntityId> {
        self.entities
            .iter()
            .filter(|(_, e)| e.geometry.points().contains(&point))
            .map(|(id, _)| id)
            .collect()
    }

    /// The constraints that refer to the point, ascending by ID.
    ///
    /// # Cost
    /// O(constraints).
    pub(crate) fn constraints_on_point(&self, point: SketchPointId) -> Vec<ConstraintId> {
        self.constraints
            .iter()
            .filter(|(_, c)| c.constraint.points().contains(&point))
            .map(|(id, _)| id)
            .collect()
    }

    /// Replaces `remove` by `keep` in every entity and constraint and deletes `remove`; the copies of `remove` on other
    /// turns become those of `keep` there, its images in patterns those of `keep`.
    ///
    /// # Preconditions
    /// Both points exist and differ and are no copies of one original; `remove` is not the origin. The caller refuses
    /// an entity that uses both, or an image of each, where it needs two points.
    pub(crate) fn replace_point(&mut self, keep: SketchPointId, remove: SketchPointId) {
        let original = |s: &Sketch, p: SketchPointId| s.point(p).copy.map_or(p, |c| c.of);
        assert!(
            original(self, keep) != original(self, remove),
            "a point is not replaced by a copy of its own original"
        );
        let copies: Vec<(SketchPointId, i32)> = self
            .points()
            .filter_map(|(id, p)| p.copy.filter(|c| c.of == remove).map(|c| (id, c.turn)))
            .collect();
        for (copy, turn) in copies {
            let target = self
                .point_on_turn(keep, turn)
                .expect("a point with copies on other turns lies in a sketch that goes around");
            self.replace_point(target, copy);
        }
        let images: Vec<(SketchPointId, InstanceOf<SketchPointId>)> = self
            .points()
            .filter_map(|(id, p)| Some((id, p.instance.filter(|i| i.of == remove)?)))
            .collect();
        for (image, instance) in images {
            // The instances of a pattern that is gone, or that lost what it lies about, go at the next settling.
            if self.patterns.try_get(instance.pattern).is_some() && self.stands(instance.pattern) {
                let target = self.point_in_instance(instance.pattern, keep, instance.steps);
                self.replace_point(target, image);
            }
        }
        for id in self.patterns.iter().map(|(id, _)| id).collect::<Vec<_>>() {
            if let PatternLayout::Circular { axis, .. } = &mut self.patterns.get_mut(id).layout
                && *axis == PatternAxis::Center(remove)
            {
                *axis = PatternAxis::Center(keep);
            }
        }
        let swap = |p: &SketchPointId| if *p == remove { keep } else { *p };
        for e in self.entities_on_point(remove) {
            let geometry = self.entity(e).geometry.map(swap);
            self.set_geometry(e, geometry);
        }
        for c in self.constraints_on_point(remove) {
            let constraint = self.constraint(c).constraint.map(swap, |e| *e);
            self.set_constraint(c, constraint);
        }
        self.remove_point(remove);
    }

    /// Removes those of `candidates` that nothing uses any more ([`Sketch::is_point_used`]), e.g. the ends of a
    /// deleted line, and those that nothing but `Symmetric` uses, with these relations: a mirror image of a point that
    /// ends no entity says nothing about the geometry. A point the user created on its own is never a candidate; a
    /// point of a derivation goes with its derivation and one of an instance with its pattern, not here; a copy on
    /// another turn stays as long as a relation names it, since the entity is on its original.
    ///
    /// # Cost
    /// O(candidates · (entities + constraints + points)).
    pub(crate) fn remove_unused(&mut self, candidates: &[SketchPointId]) {
        for &p in candidates {
            let Some(point) = self.points.try_get(p) else {
                continue;
            };
            if p == self.origin || point.is_derived() || point.instance.is_some() {
                continue;
            }
            if point.copy.is_none() && self.entities_on_point(p).is_empty() && self.copies_of_point(p).is_empty() {
                let on = self.constraints_on_point(p);
                let mirrored = |c: &ConstraintId| {
                    matches!(
                        self.constraint(*c).constraint,
                        Constraint::Geometric(GeometricConstraint::Symmetric { .. })
                    )
                };
                if on.iter().all(mirrored) {
                    for c in on {
                        self.delete_constraint(c);
                    }
                }
            }
            if !self.is_point_used(p) {
                self.remove_point(p);
            }
        }
    }

    /// True if the point exists in this sketch.
    pub(crate) fn has_point(&self, id: SketchPointId) -> bool {
        self.points.try_get(id).is_some()
    }

    /// True if the entity exists in this sketch.
    pub(crate) fn has_entity(&self, id: EntityId) -> bool {
        self.entities.try_get(id).is_some()
    }

    /// True if the constraint exists in this sketch.
    pub(crate) fn has_constraint(&self, id: ConstraintId) -> bool {
        self.constraints.try_get(id).is_some()
    }

    /// The point with this ID, if it exists in this sketch (e.g. a version from before a change).
    pub(crate) fn try_point(&self, id: SketchPointId) -> Option<&SketchPoint> {
        self.points.try_get(id)
    }

    /// The entity with this ID, if it exists in this sketch.
    pub(crate) fn try_entity(&self, id: EntityId) -> Option<&Entity> {
        self.entities.try_get(id)
    }
}

/// The point in the plane of the sketch: z discarded.
/// The number of coordinates of a point of a planar sketch: x and y, as z is 0.
const PLANAR_DIMENSION: usize = 2;

/// The number of coordinates of a point of a spatial sketch: x, y and z.
const SPATIAL_DIMENSION: usize = 3;

pub(crate) fn in_plane(p: Vec3) -> Vec3 {
    p.xy().with_z(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::LineEntity;
    use crate::test_support::ground;

    #[test]
    fn names_are_numbered_per_kind_and_indexed() {
        let mut s = Sketch::new(Name::numbered(None, Token::Sketch, 1), ground());
        let (a, na) = s.insert_point(Vec3::new(1.0, 2.0, 3.0));
        let (b, nb) = s.insert_point(Vec3::ZERO);
        assert_eq!(s.point(a).position, Vec3::new(1.0, 2.0, 0.0));
        assert_eq!(na.to_text(), "Sketch 1 / SketchPoint 1");
        assert_eq!(nb.to_text(), "Sketch 1 / SketchPoint 2");
        let line = s.new_entity_name(Token::Line);
        let l = s.insert_entity(
            line.clone(),
            EntityGeometry::Line(LineEntity { start: a, end: b }),
            false,
        );
        assert_eq!(s.object(&line), Ok(SketchObject::Entity(l)));
        assert_eq!(s.point_id(&na), Ok(a));
        assert_eq!(s.entity_id(&na), Err(SketchError::WrongEntityKind(na.clone())));
        assert_eq!(s.entities_on_point(a), vec![l]);
        assert_eq!(
            s.named_geometry(l),
            EntityGeometry::Line(LineEntity {
                start: na.clone(),
                end: nb.clone()
            })
        );
        let piece = s.piece_name(&line);
        assert_eq!(piece.root(), line);
        assert_eq!(piece.to_text(), "Sketch 1 / Line 1 ‹Sketch 1: Piece, Stored 1›");
        s.remove_entity_only(l);
        s.remove_unused(&[a, b]);
        assert!(!s.has_point(a) && !s.has_point(b));
        assert_eq!(s.object(&na), Err(SketchError::Unknown(na)));
    }

    #[test]
    fn a_new_frame_keeps_the_coordinates() {
        let mut s = Sketch::new(Name::numbered(None, Token::Sketch, 1), ground());
        let (a, _) = s.insert_point(Vec3::new(1.0, 2.0, 0.0));
        let other = Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Y, Vec3::Z).expect("not parallel");
        let moved = s.with_frame(other);
        assert_eq!(moved.frame(), &other);
        assert_eq!(moved.point(a).position, s.point(a).position);
    }
}
