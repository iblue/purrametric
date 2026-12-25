//! What an object outside a sketch is in space, how a 3D sketch takes it, and what its image is in the plane of a
//! sketch, from the numbers of the scene or from the model itself and computed here, without the derivations and the
//! solver under test.

use std::f64::consts::TAU;

use pm_features::State;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Circle, Curve, CurveEval, Frame, Line};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, atan2};

use crate::bench::{FOUND, has_face_in, position};

/// How finely a curve is sampled for a place on it, before the place is refined.
const SAMPLES: u32 = 2000;

/// The halvings of a step that refine a place on a curve to the last digit.
const HALVINGS: u32 = 60;

/// What an object is in space: a point, a piece of a curve or a plane, the xy plane of a frame.
#[derive(Clone, Debug)]
pub enum Shape {
    Point(Vec3),
    Curve(Curve, f64, f64),
    Plane(Frame),
}

/// The segment from `a` to `b`.
pub fn segment(a: Vec3, b: Vec3) -> Shape {
    let (line, length) = Line::from_to(a, b).expect("two places");
    Shape::Curve(Curve::Line(line), 0.0, length)
}

/// The circle about `center` across `axis`.
pub fn ring(center: Vec3, axis: Vec3, radius: f64) -> Shape {
    let frame = Frame::new(center, axis, axis.any_perpendicular()).expect("a frame");
    Shape::Curve(Curve::Circle(Circle::new(frame, radius)), 0.0, TAU)
}

/// The plane through a point across a direction.
pub fn plane(through: Vec3, normal: Vec3) -> Shape {
    Shape::Plane(Frame::new(through, normal, normal.any_perpendicular()).expect("a frame"))
}

impl Shape {
    /// The object as the model has it now: the point where a vertex is, and of a curve the stretch of it from the first
    /// edge that lies on it to the last of those that touch the shape or one another across a gap in it; none where
    /// nothing is left of it. An edge that was cut, shortened or grew on is found so without its name. Where `faces`
    /// names faces, only what bounds one of them counts.
    pub fn in_model(&self, state: &State, faces: &[Name]) -> Option<Shape> {
        let world = state.world();
        let bounds = |edge| faces.is_empty() || world.edge(edge).lanes().any(|l| faces.contains(l.face().name()));
        let (curve, a, b) = match self {
            Shape::Point(p) => {
                let mut vertices = world.vertices().iter();
                let there = vertices.any(|(id, v)| {
                    v.point().dist(*p) < FOUND && world.vertex(id).edges().any(|edge| bounds(edge.id()))
                });
                return there.then(|| self.clone());
            }
            Shape::Plane(frame) => return has_face_in(state, frame).then(|| self.clone()),
            Shape::Curve(curve, a, b) => (curve, *a, *b),
        };
        let mut on: Vec<(f64, f64)> = Vec::new();
        for (_, e) in world.edges().iter().filter(|(id, _)| bounds(*id)) {
            let (t0, t1) = (e.t0(), e.t1());
            let along = |t: f64| place_on(curve, e.curve().eval(t), (a + b) / 2.0);
            let steps = [0.0, 0.25, 0.5, 0.75, 1.0].map(|s| along(t0 + (t1 - t0) * s));
            if steps.iter().all(|(_, apart)| *apart < FOUND) {
                let from = steps.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
                let to = steps.iter().map(|s| s.0).fold(f64::NEG_INFINITY, f64::max);
                // An edge all the way around a circle has no ends.
                on.push(if e.start().is_none() { (a, a + TAU) } else { (from, to) });
            }
        }
        self.spanning(on)
    }

    /// The point where the curve starts.
    pub fn start(&self) -> Shape {
        match self {
            Shape::Curve(curve, a, _) => Shape::Point(curve.eval(*a)),
            Shape::Point(_) | Shape::Plane(_) => self.clone(),
        }
    }

    /// The object as the first sketch of the state has it now: the point where one of its points is, and of a line the
    /// stretch of it from the first line that lies on it to the last of those that touch it.
    pub fn drawn_in(&self, state: &State) -> Option<Shape> {
        let sketch = &state.sketches().next().expect("a sketch").sketch;
        let world = |p: Vec3| sketch.frame().global(p);
        let curve = match self {
            Shape::Point(p) => {
                let there = sketch.points().any(|(_, q)| world(q.position).dist(*p) < FOUND);
                return there.then(|| self.clone());
            }
            Shape::Curve(curve, ..) => curve,
            Shape::Plane(_) => panic!("a sketch draws no plane"),
        };
        let mut on = Vec::new();
        for (id, entity) in sketch.entities() {
            let ends = match sketch.named_geometry(id).ends() {
                Some((a, b)) if entity.geometry.token() == Token::Line => [a, b],
                _ => continue,
            };
            let [a, b] = ends.map(|end| place_on(curve, world(position(sketch, &end)), 0.0));
            if a.1 < FOUND && b.1 < FOUND {
                on.push((a.0.min(b.0), a.0.max(b.0)));
            }
        }
        self.spanning(on)
    }

    /// The stretch of the curve from the first to the last of the pieces of it at `on` that touch the shape.
    fn spanning(&self, mut on: Vec<(f64, f64)>) -> Option<Shape> {
        let Shape::Curve(curve, a, b) = self else {
            panic!("only a curve has pieces")
        };
        on.retain(|&(from, to)| from < b - FOUND && to > a + FOUND);
        let from = on.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
        let to = on.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
        (from < to).then(|| Shape::Curve(curve.clone(), from, to))
    }
}

/// The place of `p` on the line, the circle or the other curve `curve` lies on, near the parameter `near`, and how far
/// `p` is from it.
fn place_on(curve: &Curve, p: Vec3, near: f64) -> (f64, f64) {
    let t = match curve {
        Curve::Line(line) => (p - line.origin()).dot(line.direction()),
        Curve::Circle(circle) => {
            let local = circle.frame().local(p);
            let angle = atan2(local.y, local.x);
            angle + ((near - angle) / TAU).round() * TAU
        }
        _ => {
            let (from, to) = (near - 1.0, near + 1.0);
            curve.project(p, from, to).0
        }
    };
    (t, curve.eval(t).dist(p))
}

/// What the image of an object is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Point,
    /// A straight curve seen end on.
    EndOn,
    Line,
    Circle,
    Arc,
    /// A conic in a plane across the plane of the sketch: a line it covers twice.
    EdgeOn,
    /// A conic seen at an angle.
    Ellipse,
    /// Any other curve.
    Free,
    /// A plane, which has no image.
    Plane,
}

/// The image of a shape in the plane of a sketch.
#[derive(Clone, Debug)]
pub struct Image {
    pub shape: Shape,
    pub frame: Frame,
}

impl Image {
    /// The curve of the object and its range.
    pub fn curve(&self) -> (&Curve, f64, f64) {
        match &self.shape {
            Shape::Curve(curve, a, b) => (curve, *a, *b),
            other => panic!("no curve: {other:?}"),
        }
    }

    /// The range of the curve.
    pub fn range(&self) -> (f64, f64) {
        let (_, a, b) = self.curve();
        (a, b)
    }

    /// The image of the place of the curve at `t`.
    pub fn at(&self, t: f64) -> Vec2 {
        self.frame.local(self.curve().0.eval(t)).xy()
    }

    /// The image of the point, of the middle of the range of a curve, or of the middle of the line a conic seen edge on
    /// is.
    pub fn point(&self) -> Vec2 {
        match (&self.shape, self.kind()) {
            (Shape::Point(p), _) => self.frame.local(*p).xy(),
            (Shape::Curve(..), Kind::EdgeOn) => (self.span()[0] + self.span()[1]) * 0.5,
            (Shape::Curve(_, a, b), _) => self.at((a + b) / 2.0),
            (Shape::Plane(_), _) => panic!("a plane has no image"),
        }
    }

    /// Whether the curve ends where it starts.
    pub fn is_closed(&self) -> bool {
        let (curve, a, b) = self.curve();
        curve.eval(a).dist(curve.eval(b)) < FOUND
    }

    /// The image of the place halfway along the range of the curve, the middle of an arc.
    pub fn halfway(&self) -> Vec2 {
        let (a, b) = self.range();
        self.at((a + b) / 2.0)
    }

    /// What the image is.
    pub fn kind(&self) -> Kind {
        let (curve, a, b) = match &self.shape {
            Shape::Point(_) => return Kind::Point,
            Shape::Plane(_) => return Kind::Plane,
            Shape::Curve(curve, a, b) => (curve, *a, *b),
        };
        let normal = self.frame.z();
        let conic = |axis: Vec3, is_round: bool| {
            if axis.cross(normal).length() < 1e-9 {
                match (is_round, self.is_closed()) {
                    (false, _) => Kind::Ellipse,
                    (true, true) => Kind::Circle,
                    (true, false) => Kind::Arc,
                }
            } else if axis.dot(normal).abs() < 1e-9 {
                Kind::EdgeOn
            } else {
                Kind::Ellipse
            }
        };
        match curve {
            Curve::Line(l) if l.direction().cross(normal).length() * (b - a) < 1e-7 => Kind::EndOn,
            Curve::Line(_) => Kind::Line,
            Curve::Circle(c) => conic(c.frame().z(), true),
            Curve::Ellipse(e) => conic(e.frame().z(), false),
            Curve::Nurbs(_) | Curve::Surface(_) => Kind::Free,
        }
    }

    /// Where the line, the conic or the other curve of the image comes nearest to `p`: the parameter and the distance.
    /// A line runs on beyond its ends, and a conic all the way around, from half a turn before its middle on.
    pub fn nearest(&self, p: Vec2) -> (f64, f64) {
        let (curve, a, b) = self.curve();
        let apart = |t: f64| (self.at(t) - p).length();
        if matches!(self.kind(), Kind::Line | Kind::EdgeOn | Kind::EndOn) {
            let (from, along) = (self.at(a), self.direction());
            let foot = from + along * (p - from).dot(along);
            return (a, (foot - p).length());
        }
        let (a, b) = match curve {
            Curve::Circle(_) | Curve::Ellipse(_) if self.is_closed() => (0.0, TAU),
            Curve::Circle(_) | Curve::Ellipse(_) => ((a + b) / 2.0 - TAU / 2.0, (a + b) / 2.0 + TAU / 2.0),
            _ => (a, b),
        };
        let t = lowest(a, b, apart);
        (t, apart(t))
    }

    /// Whether `p` lies beyond an end of the curve, where the sketch lets it run on: the end is the nearest place, and
    /// `p` lies ahead of it.
    pub fn is_beyond(&self, p: Vec2) -> bool {
        let ((a, b), (t, _)) = (self.range(), self.nearest(p));
        // The end of the image is where the curve turns back or stops, so the way to `p` leads away from all of it.
        let end = self.at(t);
        let away = (p - end).normalized().unwrap_or(Vec2::ZERO);
        let places = (0..=SAMPLES).map(|i| self.at(a + (b - a) * f64::from(i) / f64::from(SAMPLES)));
        places.into_iter().all(|q| (q - end).dot(away) < FOUND)
    }

    /// The direction of the image of the curve at `t`; zero where it stands still.
    pub fn tangent(&self, t: f64) -> Vec2 {
        let along = self.frame.local_vector(self.curve().0.derivative(t)).xy();
        along.normalized().unwrap_or(Vec2::ZERO)
    }

    /// The direction of a straight image: along the line, or along the plane of a conic seen edge on.
    pub fn direction(&self) -> Vec2 {
        let along = match self.curve() {
            (Curve::Circle(c), ..) => c.frame().z().cross(self.frame.z()),
            (Curve::Ellipse(e), ..) => e.frame().z().cross(self.frame.z()),
            (curve, a, _) => curve.derivative(a),
        };
        let along = self.frame.local_vector(along).xy();
        along.normalized().unwrap_or(Vec2::ZERO)
    }

    /// The ends of a straight image, in its direction.
    pub fn span(&self) -> [Vec2; 2] {
        let (_, a, b) = self.curve();
        let along = self.direction();
        [1.0, -1.0].map(|sense| self.at(lowest(a, b, |t| sense * self.at(t).dot(along))))
    }

    /// Whether the image of the curve lies on a straight line.
    pub fn is_straight(&self) -> bool {
        let (a, b) = self.range();
        let (from, middle) = (self.at(a), self.at((a + b) / 2.0));
        let along = (middle - from).normalized().unwrap_or(Vec2::ZERO);
        let places = (0..=SAMPLES).map(|i| self.at(a + (b - a) * f64::from(i) / f64::from(SAMPLES)));
        places.into_iter().all(|p| (p - from).cross(along).abs() < FOUND)
    }

    /// The length of the image of the curve between two parameters.
    pub fn length(&self, from: f64, to: f64) -> f64 {
        let at = |i: u32| self.at(from + (to - from) * f64::from(i) / f64::from(SAMPLES));
        (0..SAMPLES).map(|i| (at(i + 1) - at(i)).length()).sum()
    }

    /// The image of the centre of a conic.
    pub fn center(&self) -> Option<Vec2> {
        let center = match self.curve().0 {
            Curve::Circle(c) => c.frame().origin(),
            Curve::Ellipse(e) => e.frame().origin(),
            _ => return None,
        };
        Some(self.frame.local(center).xy())
    }

    /// The radius of a circle.
    pub fn radius(&self) -> f64 {
        match self.curve().0 {
            Curve::Circle(c) => c.radius(),
            other => panic!("no circle: {other:?}"),
        }
    }

    /// Where the curve pierces the plane of the sketch, in the order along it, each with whether it comes from below;
    /// a place where it only touches the plane once, as one from below.
    pub fn pierces(&self) -> Vec<(Vec2, bool)> {
        let (curve, a, b) = self.curve();
        let height = |t: f64| self.frame.local(curve.eval(t)).z;
        let step = (b - a) / f64::from(SAMPLES);
        // A curve in the plane pierces it nowhere.
        if (0..=SAMPLES).all(|i| height(a + step * f64::from(i)).abs() < FOUND) {
            return Vec::new();
        }
        let mut found: Vec<(Vec2, bool)> = Vec::new();
        let mut add = |t: f64, up: bool| {
            let p = self.at(t);
            if found.iter().all(|(q, _)| (*q - p).length() > FOUND) {
                found.push((p, up));
            }
        };
        // Where the curve comes nearest to the plane without crossing it, it may touch it.
        let touch = lowest(a, b, |t| height(t).abs());
        for i in 0..SAMPLES {
            let (mut lo, mut hi) = (a + step * f64::from(i), a + step * f64::from(i + 1));
            let (low, high) = (height(lo), height(hi));
            if low.abs() < 1e-9 || low * high < 0.0 || (i + 1 == SAMPLES && high.abs() < 1e-9) {
                let up = high > low;
                for _ in 0..HALVINGS {
                    let middle = 0.5 * (lo + hi);
                    if (height(middle) > 0.0) == up {
                        hi = middle
                    } else {
                        lo = middle
                    }
                }
                add(0.5 * (lo + hi), up);
            }
        }
        if found.is_empty() && height(touch).abs() < FOUND {
            found.push((self.at(touch), true));
        }
        found
    }
}

/// The object itself, as a 3D sketch takes it.
impl Image {
    /// What the object is.
    pub fn kind_in_space(&self) -> Kind {
        match &self.shape {
            Shape::Point(_) => Kind::Point,
            Shape::Plane(_) => Kind::Plane,
            Shape::Curve(Curve::Line(_), ..) => Kind::Line,
            Shape::Curve(Curve::Circle(_), ..) if self.is_closed() => Kind::Circle,
            Shape::Curve(Curve::Circle(_), ..) => Kind::Arc,
            Shape::Curve(Curve::Ellipse(_), ..) => Kind::Ellipse,
            Shape::Curve(Curve::Nurbs(_) | Curve::Surface(_), ..) => Kind::Free,
        }
    }

    /// The point, the middle of the range of a curve, or the origin of a plane.
    pub fn middle(&self) -> Vec3 {
        match &self.shape {
            Shape::Point(p) => *p,
            Shape::Curve(curve, a, b) => curve.eval((a + b) / 2.0),
            Shape::Plane(frame) => frame.origin(),
        }
    }

    /// The ends of a curve.
    pub fn ends(&self) -> [Vec3; 2] {
        let (curve, a, b) = self.curve();
        [curve.eval(a), curve.eval(b)]
    }

    /// Where the curve comes nearest to `p`, a conic all the way around: the parameter and the distance.
    pub fn nearest_in_space(&self, p: Vec3) -> (f64, f64) {
        let (curve, a, b) = self.curve();
        let apart = |t: f64| curve.eval(t).dist(p);
        let (a, b) = match curve {
            Curve::Circle(_) | Curve::Ellipse(_) if self.is_closed() => (0.0, TAU),
            Curve::Circle(_) | Curve::Ellipse(_) => ((a + b) / 2.0 - TAU / 2.0, (a + b) / 2.0 + TAU / 2.0),
            _ => (a, b),
        };
        let t = lowest(a, b, apart);
        (t, apart(t))
    }

    /// Whether a curve without a closed form runs on beyond an end to `p`: the end is the nearest place, and `p` lies
    /// ahead of it.
    pub fn runs_on_to(&self, p: Vec3) -> bool {
        let (curve, a, b) = self.curve();
        let (t, _) = self.nearest_in_space(p);
        let ahead = |end: f64, sense: f64| {
            curve.eval(t).dist(curve.eval(end)) < FOUND
                && (p - curve.eval(end)).dot(curve.derivative(end)) * sense > 0.0
        };
        self.kind_in_space() == Kind::Free && !self.is_closed() && (ahead(a, -1.0) || ahead(b, 1.0))
    }

    /// The length of the curve between two parameters.
    pub fn length_in_space(&self, from: f64, to: f64) -> f64 {
        let curve = self.curve().0;
        let at = |i: u32| curve.eval(from + (to - from) * f64::from(i) / f64::from(SAMPLES));
        (0..SAMPLES).map(|i| at(i + 1).dist(at(i))).sum()
    }

    /// The centre of a conic.
    pub fn center_in_space(&self) -> Option<Vec3> {
        match self.curve().0 {
            Curve::Circle(c) => Some(c.frame().origin()),
            Curve::Ellipse(e) => Some(e.frame().origin()),
            _ => None,
        }
    }

    /// How far `p` lies over a plane.
    pub fn height(&self, p: Vec3) -> f64 {
        match &self.shape {
            Shape::Plane(frame) => frame.local(p).z,
            other => panic!("no plane: {other:?}"),
        }
    }
}

/// The place in [`a`, `b`] where `f` is lowest: the lowest of the samples, refined to the last digit.
fn lowest(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
    let mut step = (b - a) / f64::from(SAMPLES);
    let lower = |s: &f64, t: &f64| f(*s).total_cmp(&f(*t));
    let samples = (0..=SAMPLES).map(|i| a + step * f64::from(i));
    let mut t = samples.min_by(lower).expect("samples");
    for _ in 0..HALVINGS {
        let steps = [(t - step).max(a), t, (t + step).min(b)];
        t = steps.into_iter().min_by(lower).expect("three places");
        step *= 0.5;
    }
    t
}
