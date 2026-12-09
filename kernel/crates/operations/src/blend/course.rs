//! The courses of the values of a cross section along the runs of a blend: control places on the edges of the body,
//! mapped to the arc length along a run, the path of edges that go on into each other, and the section of each edge of
//! a run, every course over it one polynomial of the fraction of its arc length.
//!
//! A course is a value at every place of its run. Between two control places that follow each other along the run it
//! goes from the one value to the other, straight or smooth by the share of the arc length between them; beyond the
//! outermost control places of an open run it holds their values; around a closed run the control places follow each
//! other. A course without control places is the value of the cross section of the spec.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use pm_geometry::{BallCurve, BlendSection, CurveEval, Law, Sample};
use pm_numerics::{
    Comparison, MIN_FEATURE_FACTOR, Vec3, compare_exact, compare_with_tolerance, equal_exact, larger_exact,
    larger_tolerance,
};
use pm_topology::{EdgeId, VertexId, World};

use super::{BlendError, BlendUnsupported};

/// The courses of the values of the cross section of a chain spec along its runs, built by the feature: the control
/// places of the size (the radius of a circle or of the ball of a conic) and of the rho of a conic, and how a course
/// goes from one control place to the next. Empty lists are the constant values of the section.
///
/// Invariant: per course no two controls name the same place, every value lies in its range (a size not negative, a
/// rho in (0, 1)); courses only on a circle or a conic, of the rho only on a conic. Established by the caller (the
/// feature).
///
/// # Cost
/// 56 bytes and the controls on the heap.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SectionCourses {
    /// The control places of the size, in the order the caller gave them.
    pub size: Vec<Control>,
    /// The control places of the rho of a conic, in the order the caller gave them.
    pub rho: Vec<Control>,
    /// How every course goes between two control places.
    pub transition: Transition,
}

impl SectionCourses {
    /// Whether every course is the constant value of the section: no control places.
    ///
    /// # Cost
    /// O(1).
    pub fn is_constant(&self) -> bool {
        self.size.is_empty() && self.rho.is_empty()
    }

    /// The largest size of `section` along any run of these courses: the largest of its size and the size controls,
    /// the lever of the decisions about a run that must not depend on a place ([`BlendSection::max_size`]).
    ///
    /// # Cost
    /// O(size controls).
    pub fn largest_size(&self, section: &BlendSection) -> f64 {
        self.size.iter().fold(section.max_size(), |most, control| {
            larger_exact(
                most,
                control.value,
                "sizes as the caller gives them, the largest of which; a tie is one",
            )
        })
    }
}
/// A control place of a course with the value there.
#[derive(Clone, Debug, PartialEq)]
pub struct Control {
    /// Where on the edges of the body.
    pub place: ControlPlace,
    /// The value of the course there.
    pub value: f64,
}

/// A place on the edges of the body that a course takes a value at.
#[derive(Clone, Debug, PartialEq)]
pub enum ControlPlace {
    /// A vertex of an edge of the run.
    Vertex(VertexId),
    /// A place inside the path of edges `path`, the edges an edge the caller picked became, in order from `from`: the
    /// share `fraction` of their arc length from `from`. Without `from` only on a ring edge, from the start of its
    /// range.
    Along {
        /// The edges in order from `from`, each continuing the one before at a common vertex.
        path: Vec<EdgeId>,
        /// The vertex the share is measured from, an end of the first edge of the path.
        from: Option<VertexId>,
        /// The share of the arc length of the path, in (0, 1).
        fraction: f64,
    },
}

impl ControlPlace {
    /// The edge of a place inside a path ([`ControlPlace::Along`]) that holds it, and the parameter there; none for a
    /// vertex and for an empty path.
    ///
    /// # Errors
    /// [`BlendError::CourseWithoutLength`] where the arc length of an edge of the path does not converge.
    ///
    /// # Cost
    /// An arc length per edge of the path and the inverse of one.
    pub fn inside_edge(&self, world: &World) -> Result<Option<(EdgeId, f64)>, BlendError> {
        match self {
            ControlPlace::Vertex(_) => Ok(None),
            ControlPlace::Along { path, from, fraction } => {
                Ok(along_path(world, path, *from, *fraction)?.map(|(e, t, _)| (e, t)))
            }
        }
    }
}

/// How a course goes from the value of one control place to that of the next along the run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Transition {
    /// Linearly in the share of the arc length between them.
    #[default]
    Straight,
    /// By the cubic 3t² − 2t³ of that share, stationary at both.
    Smooth,
}

/// A control of a chain spec as an error names it: the index of the spec, the course and the index of the control in
/// it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ControlRef {
    /// The index of the spec among those of the call.
    pub spec: usize,
    /// The course the control belongs to.
    pub course: CourseKind,
    /// The index of the control in its course.
    pub index: usize,
}

/// A place of the courses on the edges a blend would round, for an application to show
/// ([`crate::OperationsWorld::course_markers`]): a vertex of an edge with courses, of a run or made at a control place.
///
/// Invariant: none beyond its fields.
#[derive(Clone, Debug, PartialEq)]
pub struct CourseMarker {
    /// The index of a spec of the edge, among those of the call; of the first of a group of specs with one cross
    /// section and one course.
    pub spec: usize,
    /// The point of the vertex.
    pub point: Vec3,
    /// The vertex, where it is one of the world the markers are asked of; none for a vertex the places of the courses
    /// or the places where the blend runs out make.
    pub vertex: Option<VertexId>,
    /// The size of the section of the edge there: the value of the course of the size, or the size of the section.
    pub size: f64,
    /// The rho of a conic section of the edge there: the value of the course of the rho, or the rho of the section;
    /// none for every other section.
    pub rho: Option<f64>,
    /// The controls placed there; empty for a vertex of a run without a control.
    pub controls: Vec<ControlRef>,
}

/// A course of a cross section.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CourseKind {
    /// The size: the radius, or both offsets of a chamfer.
    Size,
    /// The rho of a conic.
    Rho,
}

/// The values of a course at its places on a run: per place its arc length along the run and the value there.
pub(super) type PlacedValues = [(f64, f64)];

/// A run: edges of the body before the blend that go on into each other, in order, each with whether it runs along
/// the run, its arc length and the arc length of the run at its start.
///
/// Invariant: consecutive edges share the vertex at which the first ends and the second starts in the direction of
/// the run; with `closed` the last goes on into the first; `starts` ascends from 0 and has one entry more than the
/// edges, the length of the run last, each the sum of the one before and the length of the edge between. Established by
/// [`Run::new`].
///
/// # Cost
/// 40 bytes per edge.
#[derive(Clone, Debug)]
pub(super) struct Run {
    edges: Vec<(EdgeId, bool)>,
    lengths: Vec<f64>,
    starts: Vec<f64>,
    closed: bool,
}

/// A place on a run: its arc length along the run, and where it lies on the edges.
#[derive(Clone, Copy, Debug)]
pub(super) struct RunPlace {
    /// The arc length of the run at the place.
    pub s: f64,
    /// The edge of the run the place lies on, an edge that ends there at a vertex.
    pub edge: EdgeId,
    /// The parameter of the place on `edge` where it lies inside it, where the edge is split; none at a vertex.
    pub inside: Option<f64>,
    /// The vertex at the place, where one is there before the courses are placed.
    pub vertex: Option<VertexId>,
    /// The largest tolerance of the edge there and its vertices, of which the minimum size of the place is a multiple.
    pub tol: f64,
}

impl Run {
    /// The run of `edges` in `world`, the body before the blend, in order, each with whether it runs along the run.
    ///
    /// # Errors
    /// [`BlendError::CourseWithoutLength`] for an edge whose arc length does not converge.
    ///
    /// # Cost
    /// One arc length per edge.
    pub fn new(world: &World, edges: Vec<(EdgeId, bool)>, closed: bool) -> Result<Run, BlendError> {
        let mut lengths = Vec::with_capacity(edges.len());
        let mut starts = vec![0.0];
        for &(e, _) in &edges {
            let edge = world.edge(e);
            let length = edge
                .curve()
                .length(edge.t0(), edge.t1())
                .map_err(|_| BlendError::CourseWithoutLength(e))?;
            let start = starts[starts.len() - 1];
            starts.push(start + length);
            lengths.push(length);
        }
        Ok(Run {
            edges,
            lengths,
            starts,
            closed,
        })
    }

    /// The edges of the run in order, each with whether it runs along the run.
    pub fn edges(&self) -> &[(EdgeId, bool)] {
        &self.edges
    }

    /// The length of the run.
    fn length(&self) -> f64 {
        self.starts[self.starts.len() - 1]
    }

    /// The index of `edge` in the run.
    fn index_of(&self, edge: EdgeId) -> Option<usize> {
        self.edges.iter().position(|&(e, _)| e == edge)
    }

    /// The arc length of the run at the share `share` of the arc length of its edge `edge` from the start of the edge,
    /// turned round for an edge against the run: exactly the arc length of the run at a vertex where the share is 0 or
    /// 1, so that both edges there give the same.
    ///
    /// # Preconditions
    /// `edge` belongs to the run.
    ///
    /// # Cost
    /// O(edges of the run).
    pub fn arc_length_at(&self, edge: EdgeId, share: f64) -> f64 {
        let i = self.index_of(edge).expect("the edge belongs to the run");
        let along = if self.edges[i].1 { share } else { 1.0 - share };
        self.starts[i] + along * self.lengths[i]
    }

    /// The place of `place` on the run, where it lies on one of its edges: a vertex of the run at its arc length, a
    /// place inside an edge at the share of its path ([`ControlPlace::Along`]) by arc length
    /// ([`pm_geometry::Curve::at_length_share`]). None where it lies on no edge of the run.
    ///
    /// # Preconditions
    /// The path of a place inside edges is a path of edges of `world` in order from `from`.
    ///
    /// # Errors
    /// [`BlendError::CourseWithoutLength`] where the arc length of an edge of the path does not converge.
    ///
    /// # Cost
    /// O(edges of the run); for a place inside edges an arc length per edge of its path and a search of its share.
    pub fn place_of(&self, world: &World, place: &ControlPlace) -> Result<Option<RunPlace>, BlendError> {
        match place {
            ControlPlace::Vertex(v) => Ok(self.vertices(world).into_iter().find(|p| p.vertex == Some(*v))),
            ControlPlace::Along { path, from, fraction } => {
                let Some((edge, t, share)) = along_path(world, path, *from, *fraction)? else {
                    return Ok(None);
                };
                if self.index_of(edge).is_none() {
                    return Ok(None);
                }
                Ok(Some(RunPlace {
                    s: self.arc_length_at(edge, share),
                    edge,
                    inside: Some(t),
                    vertex: None,
                    tol: world.edge(edge).largest_tolerance(),
                }))
            }
        }
    }

    /// The vertices of the run as places, in order along it: the start of a closed run once, none for a ring edge alone.
    ///
    /// # Cost
    /// O(edges of the run).
    pub fn vertices(&self, world: &World) -> Vec<RunPlace> {
        let n = self.edges.len();
        let count = if self.closed { n } else { n + 1 };
        (0..count)
            .filter_map(|i| {
                // The start along the run of the edge i, the last one the end of the last edge.
                let (e, along) = self.edges[i.min(n - 1)];
                let x = world.edge(e);
                let vertex = if (i < n) == along { x.start() } else { x.end() }?;
                Some(RunPlace {
                    s: self.starts[i],
                    edge: e,
                    inside: None,
                    vertex: Some(vertex.id()),
                    tol: x.largest_tolerance(),
                })
            })
            .collect()
    }

    /// The distance along the run between the arc lengths `a` and `b`: around a closed run the shorter way.
    fn distance(&self, a: f64, b: f64) -> f64 {
        let d = (a - b).abs();
        if !self.closed {
            return d;
        }
        let other = self.length() - d;
        match compare_exact(d, other, "two ways around a closed run, the shorter of which") {
            Ordering::Greater => other,
            Ordering::Less | Ordering::Equal => d,
        }
    }

    /// Whether the places `a` and `b` are one: not surely farther apart along the run than the minimum size,
    /// [`MIN_FEATURE_FACTOR`] times the larger of their tolerances (the minimum size of an object, which a control
    /// place is).
    fn are_one(&self, a: &RunPlace, b: &RunPlace) -> bool {
        let tol = larger_tolerance(a.tol, b.tol);
        match compare_with_tolerance(self.distance(a.s, b.s), MIN_FEATURE_FACTOR * tol, tol) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    }

    /// The course of `controls`, places on the run with their values, by `transition`, as the law of the edge between
    /// the arc lengths `sa` at its start and `sb` at its end ([`Run::course_of`]); the section over an edge of the run
    /// replaces its courses by these ([`Run::section_of`]).
    ///
    /// # Preconditions
    /// `controls` ascend in their arc length and lie apart from each other; no control lies strictly between `sa` and
    /// `sb`; `sa` ≠ `sb`.
    fn law_between(&self, controls: &PlacedValues, transition: Transition, sa: f64, sb: f64) -> Law {
        let n = controls.len();
        assert!(n > 0, "a course of control places has one");
        if n == 1 {
            return Law::Constant(controls[0].1);
        }
        let middle = (sa + sb) / 2.0;
        // The stretch of the edge: between the control places k − 1 and k, held beyond the outermost of an open run,
        // around a closed run from the last to the first.
        let after = controls.iter().filter(|&&(s, _)| self.lies_before(s, middle)).count();
        let wrap = self.closed && (after == 0 || after == n);
        let (from, to) = match after {
            0 if !self.closed => return Law::Constant(controls[0].1),
            k if k == n && !self.closed => return Law::Constant(controls[n - 1].1),
            _ if wrap => (controls[n - 1], controls[0]),
            k => (controls[k - 1], controls[k]),
        };
        if equal_exact(
            &from.1,
            &to.1,
            "control values as given, which a constant course repeats exactly",
        ) {
            return Law::Constant(from.1);
        }
        let samples = (Sample { at: 0.0, value: from.1 }, Sample { at: 1.0, value: to.1 });
        let whole = match transition {
            Transition::Straight => Law::linear(samples.0, samples.1),
            Transition::Smooth => Law::smooth(samples.0, samples.1),
        };
        // Around the wrap the stretch ends at the first control place one length of the run further, and an arc length
        // up to that place is taken there, so that the end of the run and its start, one vertex, give the same share.
        let length = self.length();
        let end = if wrap { to.0 + length } else { to.0 };
        let share = |s: f64| {
            let beyond = wrap
                && compare_exact(s, to.0, "arc lengths of one run, the first control place exact") != Ordering::Greater;
            let s = if beyond { s + length } else { s };
            (s - from.0) / (end - from.0)
        };
        whole.restricted(share(sa), share(sb))
    }

    /// Whether the control place at the arc length `s` lies before `middle`, the middle of an edge, along the run.
    fn lies_before(&self, s: f64, middle: f64) -> bool {
        compare_exact(
            s,
            middle,
            "the arc length of a control place against the middle of an edge apart from it",
        ) == Ordering::Less
    }

    /// The section over the edge of the run between the arc lengths `sa` at its start and `sb` at its end: `section`
    /// with its size replaced by the course of `size` and its rho by that of `rho`, where those have control places,
    /// each the law over the fraction of the arc length of the edge from its start ([`Law::restricted`] of the law of its
    /// stretch); a course without control places keeps the value of `section`. Two edges that share a vertex give the
    /// same values there, exactly, where they pass the same arc length.
    ///
    /// # Preconditions
    /// As for [`Run::law_between`]; a course only on a section of a ball, of the rho only on a conic.
    pub fn section_of(
        &self,
        section: &Arc<BlendSection>,
        (size, rho): (&PlacedValues, &PlacedValues),
        transition: Transition,
        (sa, sb): (f64, f64),
    ) -> Arc<BlendSection> {
        if size.is_empty() && rho.is_empty() {
            return section.clone();
        }
        let course = |controls: &PlacedValues, law: &Law| {
            if controls.is_empty() {
                law.clone()
            } else {
                self.law_between(controls, transition, sa, sb)
            }
        };
        Arc::new(match section.as_ref() {
            BlendSection::Ball { size: ball, curve } => BlendSection::Ball {
                size: ball.with_course(course(size, ball.law())),
                curve: match curve {
                    BallCurve::Arc | BallCurve::Curvature { .. } => {
                        assert!(rho.is_empty(), "a course of the rho only on a conic");
                        curve.clone()
                    }
                    BallCurve::Conic { rho: shape } => BallCurve::Conic {
                        rho: course(rho, shape),
                    },
                },
            },
            BlendSection::Chamfer(..) => unreachable!("a chamfer has no course"),
        })
    }
}

/// The edge of `path` that holds the place at the share `fraction` of its arc length from `from`, the parameter there
/// and the share of the arc length of that edge from its start. None for an empty path.
///
/// # Errors
/// [`BlendError::CourseWithoutLength`] where the arc length of an edge of the path does not converge.
fn along_path(
    world: &World,
    path: &[EdgeId],
    from: Option<VertexId>,
    fraction: f64,
) -> Result<Option<(EdgeId, f64, f64)>, BlendError> {
    let length = |e: EdgeId| {
        let x = world.edge(e);
        x.curve()
            .length(x.t0(), x.t1())
            .map_err(|_| BlendError::CourseWithoutLength(e))
    };
    let lengths = path
        .iter()
        .map(|&e| length(e))
        .collect::<Result<Vec<f64>, BlendError>>()?;
    let total: f64 = lengths.iter().sum();
    let target = fraction * total;
    let mut at = from;
    let mut before = 0.0;
    for (k, &e) in path.iter().enumerate() {
        let x = world.edge(e);
        // From its start where it is entered there, or a ring edge without a vertex to start from.
        let forward = at.is_none_or(|v| x.start().is_some_and(|s| s.id() == v));
        let last = k + 1 == path.len();
        let reached =
            compare_exact(target, before + lengths[k], "arc lengths summed along one path") != Ordering::Greater;
        if reached || last {
            let within = (target - before) / lengths[k];
            let share = if forward { within } else { 1.0 - within };
            let t = x
                .curve()
                .at_length_share(x.t0(), x.t1(), share)
                .map_err(|_| BlendError::CourseWithoutLength(e))?;
            return Ok(Some((e, t, share)));
        }
        before += lengths[k];
        at = if forward { x.end() } else { x.start() }.map(|v| v.id());
    }
    Ok(None)
}

/// A control on a run: its place, its value, and its index in its course.
#[derive(Clone, Copy, Debug)]
pub(super) struct Placed {
    /// Where on the run.
    pub place: RunPlace,
    /// The value of the course there.
    pub value: f64,
    /// The index of the control in its course.
    pub index: usize,
}

/// The controls of `controls` that lie on `run`, ascending in their arc length: a place that is one with an anchor (a
/// vertex, or the place of a control of another course) is that anchor, and places that are one with each other are
/// one control ([`Run::are_one`]). The indices of the controls found on the run go into `found`.
///
/// # Errors
/// [`BlendUnsupported::RunOut`] for a value of zero, an apex, on the edge of its place; [`BlendError::ControlsCoincide`]
/// for two controls at one place with different values, named by `refs` of their indices;
/// [`BlendError::CourseWithoutLength`] as for [`Run::place_of`].
///
/// # Cost
/// That of [`Run::place_of`] per control; O(controls · (anchors + controls)) for the places that are one.
pub(super) fn places_on(
    world: &World,
    run: &Run,
    controls: &[Control],
    (refs, anchors): (impl Fn(usize) -> ControlRef, &[RunPlace]),
    found: &mut BTreeSet<usize>,
) -> Result<Vec<Placed>, BlendError> {
    let mut placed: Vec<Placed> = Vec::new();
    for (index, control) in controls.iter().enumerate() {
        let Some(place) = run.place_of(world, &control.place)? else {
            continue;
        };
        found.insert(index);
        // A value of zero is an apex, where the band closes in a point at the place: not built yet.
        if equal_exact(&control.value, &0.0, "a control value as given; zero alone is an apex") {
            return Err(BlendError::Unsupported(BlendUnsupported::RunOut(place.edge)));
        }
        let place = anchors
            .iter()
            .find(|a| run.are_one(a, &place))
            .copied()
            .unwrap_or(place);
        if let Some(other) = placed.iter().find(|p| run.are_one(&p.place, &place)) {
            if !equal_exact(
                &other.value,
                &control.value,
                "control values as given, equal where they repeat",
            ) {
                return Err(BlendError::ControlsCoincide(refs(other.index), refs(index)));
            }
            continue;
        }
        placed.push(Placed {
            place,
            value: control.value,
            index,
        });
    }
    placed.sort_by(|a, b| {
        compare_exact(a.place.s, b.place.s, "arc lengths of places apart from each other").then(a.index.cmp(&b.index))
    });
    Ok(placed)
}

#[cfg(test)]
#[path = "course_tests.rs"]
mod tests;
