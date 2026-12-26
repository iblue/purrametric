//! Mirror images of entities at a line.
//!
//! An entity is its points (and the radius of a circle), and its image is the entity of the same kind on the images of
//! its points, with the same construction flag, knots, nodes, degree and handles: an ordinary entity of the sketch. It
//! follows its source by relations that exist, `Symmetric` about the line per point and `EqualRadius` for a circle, and
//! its source follows it.
//!
//! **The image of a point** about a line is one point ([`Sketch::mirror`] finds it in this order):
//!
//! | The point | Its image | The relation added |
//! |---|---|---|
//! | on the line within the linear resolution | itself | `PointOnCurve`, unless the sketch holds it there |
//! | has a `Symmetric` about the line | its partner | none |
//! | its mirrored place is that of a point of a source within the linear resolution | that point | `Symmetric` of the two |
//! | any other | a new point there | `Symmetric` of the two |
//!
//! So sources that share points have images that share theirs, and half a contour with both ends on the line closes.
//! For a point that only shapes curves from beside them (a control point between the ends, a handle, an apex, whether or
//! not its legs are sources as well), the resolution a relation holds stands for the linear one: no curve ends there, so
//! nothing has to close, and a relation that pulled it onto the line would bend its curve. Next to a leg of 0.05 mm, a
//! control point that gives way by a hundred thousandth of a millimetre takes a curvature of 0.003 / mm with it, and
//! the curve that runs on from there follows. The same holds for every point of a curve that is mirrored at a leg of its
//! own, as long as no other source is on it: the line goes along with the shape there.
//!
//! The middle of a circular arc among the sources follows from the other points of its arc: its image is the middle of
//! the image of the arc, without a relation, and nothing else is.
//!
//! **What exists is not made again:** an entity whose image is itself (a line across the axis, a circle around a point
//! of it), and an image that is there already, of the same kind on the same points (the leg of a spline, which comes
//! with the image of its spline, or the images of an earlier mirror). A mirror that has nothing at all to make is
//! refused, so that whoever asks for it learns that everything is there.
//!
//! **Fixed on both sides.** A point and a line from outside the sketch get their relation as well: neither moves in a
//! solve, but both follow the model, and a change that takes the point off the line then contradicts the relation. The
//! relation holds to the constraint resolution, not the linear one, so a fixed point farther than that from a fixed
//! line it lies on otherwise cannot be held there and is refused; two such points are no image of each other.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use pm_naming::Name;
use pm_numerics::{CONSTRAINT_RESOLUTION, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify};

use crate::constraint::{Constraint, GeometricConstraint};
use crate::curve::{Degenerate, EntityCurve, placed_curve};
use crate::entity::{ArcEntity, EntityGeometry};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::loops::SketchSegment;
use crate::sketch::{Sketch, SketchSpace};

/// The line images are mirrored at.
///
/// Invariant: `direction` is a unit vector in the plane of the sketch; `reflection` is the reflection of the plane at
/// the straight line through `line`. Established by [`Sketch::mirror_axis`].
struct Axis {
    line: EntityId,
    origin: Vec3,
    direction: Vec3,
    reflection: Transform,
    /// Whether no solve moves the line ([`Sketch::is_unmoved`]).
    fixed: bool,
}

impl Axis {
    /// How far the point at `p` lies from the straight line.
    fn distance(&self, p: Vec3) -> f64 {
        p.dist(p.nearest_on_line(self.origin, self.direction))
    }
}

/// The images found or made so far, and what they need.
struct Images {
    /// The image of every point that has one so far: the point itself on the line.
    of: BTreeMap<SketchPointId, SketchPointId>,
    /// The relations to add, in their order.
    relations: Vec<Constraint<SketchPointId, EntityId>>,
    /// The middles of the circular arcs among the sources, which follow from the other points of their arcs.
    middles: BTreeSet<SketchPointId>,
}

impl Images {
    /// Notes that `image` is the image of `point` about `line`, with the relation that holds it there.
    fn relate(&mut self, point: SketchPointId, image: SketchPointId, line: EntityId) {
        self.of.insert(point, image);
        if !self.middles.contains(&point) {
            self.relations
                .push(Constraint::Geometric(GeometricConstraint::Symmetric {
                    a: point,
                    b: image,
                    line,
                }));
        }
    }
}

impl Sketch {
    /// Mirrors the entities `sources` at the line `line` (see the module), in the order of their IDs whatever the order
    /// they are given in. The sources stay as they are.
    ///
    /// # Returns
    /// The names created, at least one: per source with a new image its image, followed by the legs of an image that
    /// has some ([`EntityGeometry::leg_pairs`]), then the new points, then the relations.
    ///
    /// # Preconditions
    /// The sketch is planar; there is at least one source.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with `line` if it is no line; [`SketchError::Degenerate`] with it if it is not
    /// longer than the linear resolution, or with an entity without a curve where it was solved;
    /// [`SketchError::NoImage`] with a source that its points do not define: a text or a fixed curve; those of
    /// [`Sketch::refuse_linked_parallel`];
    /// [`SketchError::NotOnEntity`] with a fixed point that lies on the fixed line within the linear resolution, but
    /// farther from it than a relation holds; [`SketchError::AlreadyMirrored`] with `line` if there is nothing to make.
    ///
    /// # Cost
    /// O(points of the sources · (constraints + points of the sources) + sources · entities on a point), and per source
    /// that lies about the line a comparison of two curves.
    pub(crate) fn mirror(&mut self, sources: &[EntityId], line: EntityId) -> Result<Vec<Name>, SketchError> {
        assert!(!sources.is_empty(), "something is mirrored");
        let axis = self.mirror_axis(line)?;
        let sources: BTreeSet<EntityId> = sources.iter().copied().collect();
        for &source in &sources {
            self.refuse_linked_parallel(source)?;
            let entity = self.entity(source);
            match &entity.geometry {
                EntityGeometry::Text(_) | EntityGeometry::FixedCurve(_) | EntityGeometry::FixedPlane(_) => {
                    return Err(SketchError::NoImage(entity.name.clone()));
                }
                EntityGeometry::Point(_)
                | EntityGeometry::Line(_)
                | EntityGeometry::Circle(_)
                | EntityGeometry::Arc(_)
                | EntityGeometry::Ellipse(_)
                | EntityGeometry::EllipticalArc(_)
                | EntityGeometry::Conic(_)
                | EntityGeometry::InterpolatingSpline(_)
                | EntityGeometry::ControlPointSpline(_) => {}
            }
        }
        let mut images = self.images_present(&sources, &axis)?;
        self.find_middles(&sources, &axis, &mut images)?;
        let (mut made, mut points) = (Vec::new(), Vec::new());
        for &source in &sources {
            if self.image_present(source, &axis, &images)?.is_some() {
                continue;
            }
            let entity = self.entity(source).clone();
            for point in entity.geometry.points() {
                if !images.of.contains_key(&point) {
                    let place = axis.reflection.apply_point(self.point(point).position);
                    let (image, name) = self.insert_point(place);
                    images.relate(point, image, line);
                    points.push(name);
                }
            }
            // A copy on another turn is always construction; its image is geometry as the original is.
            let construction = match entity.copy {
                Some(copy) => self.entity(copy.of).construction,
                None => entity.construction,
            };
            let names = self.add_checked_entity(entity.geometry.map(|p| images.of[p]), construction)?;
            if let EntityGeometry::Circle(_) = entity.geometry {
                let image = self.entity_id(&names[0])?;
                let equal = GeometricConstraint::EqualRadius { a: source, b: image };
                images.relations.push(Constraint::Geometric(equal));
            }
            made.extend(names);
        }
        made.extend(points);
        for relation in images.relations {
            self.check_constraint(&relation)?;
            made.push(self.insert_constraint(relation).1);
        }
        if made.is_empty() {
            return Err(SketchError::AlreadyMirrored(self.entity(line).name.clone()));
        }
        Ok(made)
    }

    /// The motion that takes a point to the one a `Symmetric` about the straight line through `line` holds to it: in
    /// the plane the reflection at the line, in space the half turn about it. None for a line that is not longer than
    /// the linear resolution, and for no line.
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    pub(crate) fn symmetry_at(&self, line: EntityId) -> Option<Transform> {
        let ends = self.line(line).ok()?;
        let (origin, end) = (self.point(ends.start).position, self.point(ends.end).position);
        if origin.coincides(end, LINEAR_RESOLUTION) {
            return None;
        }
        let direction = (end - origin).normalized()?;
        Some(match self.space() {
            SketchSpace::Planar => Transform::from_reflection(origin, Vec3::Z.cross(direction)),
            SketchSpace::Spatial => Transform::from_rotation_about(origin, direction, PI),
        })
    }

    /// The axis along the line `line`.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] if it is no line, [`SketchError::Degenerate`] if it is not longer than the
    /// linear resolution.
    fn mirror_axis(&self, line: EntityId) -> Result<Axis, SketchError> {
        let ends = self.line(line)?;
        let (origin, end) = (self.point(ends.start).position, self.point(ends.end).position);
        let Some(reflection) = self.symmetry_at(line) else {
            return Err(SketchError::Degenerate(self.entity(line).name.clone()));
        };
        let direction = (end - origin) * (1.0 / end.dist(origin));
        Ok(Axis {
            line,
            origin,
            direction,
            reflection,
            fixed: self.is_unmoved(line),
        })
    }

    /// The images the points of `sources` have already, but for the middles of arcs: the points on the axis, the
    /// partners of a `Symmetric` about it, and points of the sources on each other's images, with the relations these
    /// need.
    ///
    /// # Errors
    /// [`SketchError::NotOnEntity`] for a fixed point that cannot be held on the fixed axis it lies on (see the module).
    fn images_present(&self, sources: &BTreeSet<EntityId>, axis: &Axis) -> Result<Images, SketchError> {
        let middles: BTreeSet<SketchPointId> = sources
            .iter()
            .filter_map(|&source| middle_of_arc(&self.entity(source).geometry))
            .collect();
        let points: BTreeSet<SketchPointId> = sources
            .iter()
            .flat_map(|&source| self.entity(source).geometry.points())
            .filter(|point| !middles.contains(point))
            .collect();
        let shaping = self.shaping_points(sources, axis.line);
        let mut images = Images {
            of: BTreeMap::new(),
            relations: Vec::new(),
            middles,
        };
        let mut partners = BTreeMap::new();
        for (_, c) in self.constraints() {
            if let Constraint::Geometric(GeometricConstraint::Symmetric { a, b, line }) = c.constraint
                && line == axis.line
            {
                partners.insert(a, b);
                partners.insert(b, a);
            }
        }
        for &point in &points {
            let distance = axis.distance(self.point(point).position);
            let reach = if shaping.contains(&point) {
                CONSTRAINT_RESOLUTION
            } else {
                LINEAR_RESOLUTION
            };
            if !beyond(distance, reach) {
                images.of.insert(point, point);
                if self.is_on_curve(point, axis.line) {
                    continue;
                }
                if axis.fixed && self.is_fixed(point) && beyond(distance, CONSTRAINT_RESOLUTION) {
                    return Err(SketchError::NotOnEntity {
                        point: self.point(point).name.clone(),
                        entity: self.entity(axis.line).name.clone(),
                    });
                }
                images
                    .relations
                    .push(Constraint::Geometric(GeometricConstraint::PointOnCurve {
                        point,
                        curve: axis.line,
                    }));
            } else if let Some(&partner) = partners.get(&point) {
                images.of.insert(point, partner);
            } else if !images.of.contains_key(&point)
                && let Some(partner) = self.mirrored_among(point, &points, &shaping, axis)
            {
                images.relate(point, partner, axis.line);
                images.of.entry(partner).or_insert(point);
            }
        }
        Ok(images)
    }

    /// The points of `sources` that only shape curves from beside them: each source with such a point has a leg to it and
    /// does not run through it ([`EntityGeometry::points_on_curve`]), or is such a leg; or `line` is a leg of the source.
    ///
    /// # Cost
    /// O(points of the sources), and per construction line among them O(points of all entities).
    fn shaping_points(&self, sources: &BTreeSet<EntityId>, line: EntityId) -> BTreeSet<SketchPointId> {
        let (mut shaping, mut others) = (BTreeSet::new(), BTreeSet::new());
        for &source in sources {
            let entity = self.entity(source);
            let shaped = match &entity.geometry {
                EntityGeometry::Line(l) if entity.construction => self.curve_with_leg([l.start, l.end], source),
                _ => None,
            };
            let curve = shaped.map_or(&entity.geometry, |e| &self.entity(e).geometry);
            let mut beside: BTreeSet<SketchPointId> = curve.leg_pairs().into_iter().flatten().collect();
            if curve
                .leg_pairs()
                .into_iter()
                .any(|pair| self.is_line_between(line, pair))
            {
                beside.extend(curve.points());
            } else {
                for point in curve.points_on_curve() {
                    beside.remove(&point);
                }
            }
            for point in entity.geometry.points() {
                if beside.contains(&point) {
                    shaping.insert(point);
                } else {
                    others.insert(point);
                }
            }
        }
        &shaping - &others
    }

    /// The first of `points` that lies where the axis mirrors `point`: within the linear resolution, or, where one of the
    /// two is among `shaping` or no solve moves them and the axis, within the resolution a relation of them holds.
    ///
    /// # Cost
    /// O(points).
    fn mirrored_among(
        &self,
        point: SketchPointId,
        points: &BTreeSet<SketchPointId>,
        shaping: &BTreeSet<SketchPointId>,
        axis: &Axis,
    ) -> Option<SketchPointId> {
        let place = axis.reflection.apply_point(self.point(point).position);
        points.iter().copied().find(|&other| {
            let fixed = axis.fixed && self.is_fixed(point) && self.is_fixed(other);
            let tolerance = if fixed || shaping.contains(&point) || shaping.contains(&other) {
                CONSTRAINT_RESOLUTION
            } else {
                LINEAR_RESOLUTION
            };
            self.point(other).position.coincides(place, tolerance)
        })
    }

    /// Notes the images of the middles of the arcs among `sources` whose image is there already. An arc may be built on
    /// the middle of another, whose image is then found first, so they are gone through until none is found any more.
    ///
    /// # Errors
    /// Those of [`Sketch::image_present`].
    ///
    /// # Cost
    /// That of [`Sketch::image_present`] per arc and round; one round more than arcs are built on each other's middles.
    fn find_middles(&self, sources: &BTreeSet<EntityId>, axis: &Axis, images: &mut Images) -> Result<(), SketchError> {
        loop {
            let known = images.of.len();
            for &source in sources {
                let Some(middle) = middle_of_arc(&self.entity(source).geometry) else {
                    continue;
                };
                if images.of.contains_key(&middle) {
                    continue;
                }
                if let Some(image) = self.image_present(source, axis, images)? {
                    let image = middle_of_arc(&self.entity(image).geometry).expect("the image of an arc is an arc");
                    images.of.insert(middle, image);
                }
            }
            if images.of.len() == known {
                return Ok(());
            }
        }
    }

    /// The image of the entity that the sketch has already: the entity itself where its mirrored curve lies on it, which
    /// a curve of the same length does only as a whole; otherwise one of the same kind on the images of its points and
    /// along its mirrored curve. None if there is none, or an image of its points is not known.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with an entity that has no curve where it was solved.
    ///
    /// # Cost
    /// A comparison of two curves, O(entities) to find those on an image point, and per one of the same kind there
    /// another comparison.
    fn image_present(&self, source: EntityId, axis: &Axis, images: &Images) -> Result<Option<EntityId>, SketchError> {
        let geometry = &self.entity(source).geometry;
        let has_curve = !matches!(geometry, EntityGeometry::Point(_));
        if has_curve && self.mirrored_lies_on(source, source, axis)? {
            return Ok(Some(source));
        }
        let defining = |g: &EntityGeometry<SketchPointId>| {
            let middle = middle_of_arc(g);
            let points: BTreeSet<SketchPointId> = g.points().into_iter().filter(|&p| Some(p) != middle).collect();
            points
        };
        let wanted: Option<BTreeSet<SketchPointId>> =
            defining(geometry).iter().map(|p| images.of.get(p).copied()).collect();
        let Some(wanted) = wanted else {
            return Ok(None);
        };
        let first = *wanted.first().expect("an entity its points define has points");
        for candidate in self.entities_on_point(first) {
            let other = &self.entity(candidate).geometry;
            if other.token() == geometry.token()
                && defining(other) == wanted
                && (!has_curve || self.mirrored_lies_on(source, candidate, axis)?)
            {
                return Ok(Some(candidate));
            }
        }
        Ok(None)
    }

    /// Puts the images of a point that an edit put elsewhere where the point is mirrored now: the partners of its
    /// `Symmetric` relations and theirs, each once, as far as nothing holds them; and the middle of an arc that ends at
    /// such a partner and is the image of an arc at the point, whose middle has its place already. So the images go
    /// along with the point, and the lines they are mirrored at stay, where a solve would share the way among all
    /// three.
    ///
    /// # Cost
    /// O(constraints + entities) per image.
    pub(crate) fn carry_images(&mut self, point: SketchPointId) {
        let mut carried = vec![point];
        let mut next = 0;
        while let Some(&source) = carried.get(next) {
            next += 1;
            for c in self.constraints_on_point(source) {
                let Constraint::Geometric(GeometricConstraint::Symmetric { a, b, line }) =
                    self.constraint(c).constraint
                else {
                    continue;
                };
                let image = if a == source { b } else { a };
                // A line without a direction mirrors nothing: the solve tells what is wrong with it.
                let Ok(axis) = self.mirror_axis(line) else { continue };
                if carried.contains(&image) || self.is_held(image) {
                    continue;
                }
                let mirrored = |s: &Sketch, p: SketchPointId| axis.reflection.apply_point(s.point(p).position);
                self.set_position(image, mirrored(self, source));
                carried.push(image);
                for (arc, of) in self.arcs_mirrored(source, image, &axis) {
                    self.set_position(arc, mirrored(self, of));
                }
            }
        }
    }

    /// The middles of the arcs that end at `image` and are images of arcs that end at `source`, each with the middle of
    /// its source: their centres and both ends lie mirrored at the axis within the linear resolution. Without those
    /// that are held or used by anything else.
    ///
    /// # Cost
    /// O(entities), O(1) per pair of arcs at the two points and per arc at `image` that of [`Sketch::is_middle_alone`].
    fn arcs_mirrored(
        &self,
        source: SketchPointId,
        image: SketchPointId,
        axis: &Axis,
    ) -> Vec<(SketchPointId, SketchPointId)> {
        let arcs = |p: SketchPointId| -> Vec<ArcEntity<SketchPointId>> {
            let arc = |e: EntityId| match &self.entity(e).geometry {
                EntityGeometry::Arc(arc) if arc.start == p || arc.end == p => Some(arc.clone()),
                _ => None,
            };
            self.entities_on_point(p).into_iter().filter_map(arc).collect()
        };
        let is_image = |p: SketchPointId, of: SketchPointId| {
            let mirrored = axis.reflection.apply_point(self.point(of).position);
            mirrored.coincides(self.point(p).position, LINEAR_RESOLUTION)
        };
        let far = |arc: &ArcEntity<SketchPointId>, p: SketchPointId| if arc.start == p { arc.end } else { arc.start };
        let sources = arcs(source);
        let mut middles = Vec::new();
        for arc in arcs(image) {
            let of = sources
                .iter()
                .find(|of| is_image(arc.center, of.center) && is_image(far(&arc, image), far(of, source)));
            if let Some(of) = of
                && self.is_middle_alone(arc.mid)
                && !self.is_held(arc.mid)
            {
                middles.push((arc.mid, of.mid));
            }
        }
        middles
    }

    /// Whether the curve of the entity `source`, mirrored at the axis, lies on the curve of the entity `target` within
    /// the linear resolution ([`SketchSegment::lies_on`]).
    ///
    /// # Preconditions
    /// Both entities have a curve of their own.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the entity that has none where it was solved.
    fn mirrored_lies_on(&self, source: EntityId, target: EntityId, axis: &Axis) -> Result<bool, SketchError> {
        let entity = self.entity(source);
        let mirrored = entity
            .geometry
            .map(|&p| axis.reflection.apply_point(self.point(p).position));
        let mirrored = placed_curve(&mirrored)
            .map_err(|Degenerate| SketchError::Degenerate(entity.name.clone()))?
            .expect("an entity its points define, other than a point, has a curve");
        let segment = SketchSegment::of(entity.name.clone(), mirrored.curve, mirrored.t0, mirrored.t1, false);
        let curve: EntityCurve = self
            .entity_curve(target)?
            .expect("an entity of the same kind has a curve");
        Ok(segment.lies_on(&curve))
    }
}

/// Whether a distance lies beyond `resolution`.
fn beyond(distance: f64, resolution: f64) -> bool {
    match classify(distance, resolution) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// The point in the middle of a circular arc, which its other points define; none of any other entity.
fn middle_of_arc<P: Copy>(geometry: &EntityGeometry<P>) -> Option<P> {
    match geometry {
        EntityGeometry::Arc(ArcEntity { mid, .. }) => Some(*mid),
        EntityGeometry::Point(_)
        | EntityGeometry::Line(_)
        | EntityGeometry::Circle(_)
        | EntityGeometry::Ellipse(_)
        | EntityGeometry::EllipticalArc(_)
        | EntityGeometry::Conic(_)
        | EntityGeometry::InterpolatingSpline(_)
        | EntityGeometry::ControlPointSpline(_)
        | EntityGeometry::Text(_)
        | EntityGeometry::FixedCurve(_)
        | EntityGeometry::FixedPlane(_) => None,
    }
}
