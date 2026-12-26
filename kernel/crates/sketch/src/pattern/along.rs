//! Where an instance of a pattern along a curve lies: what lies at the start of the curve carried along it by a length,
//! and how the place of a point changes with the points of the curve.
//!
//! **The place.** With C the curve of the path from where the pattern begins on it, and s the length of the way to the
//! instance, a point p goes to C(s) + R (p − C(0)). R is the turn of the tangent from the start to there: in a plane the
//! angle between the two, in space the turn that takes the tangent along without turning about it
//! ([`pm_geometry::ChainCarriage`]). Of a pattern that shifts R is none. Beyond the end of an open path the way goes on
//! straight along the tangent there; around a closed one it goes on around.
//!
//! **Its change** with a point of the path. The curve moves by δC(u) at its parameter u, with the rate δC′(u)
//! ([`PathChange`]). The way to the parameter u grows by g = ∫ T · δC′, T the unit tangent. The way to the instance is
//! given, a length or a share of the whole one, so its parameter moves by δu = (δs − g) / |C′|, and its place by
//! δC + C′ δu.
//!
//! The turn changes by the rotation Ω(u) − R Ω(0). Ω = T × δT + (T × T′) δu + ψ T is how the frame turns that goes along
//! the curve: its tangent as that of the curve does, and about it by ψ = ∫ δT · (T′ × T), what the way there adds in
//! space.

use std::cell::OnceCell;
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::{Arc, LazyLock};

use pm_geometry::{
    ChainCarriage, ChainPiece, Curve, CurveChain, CurveEval, InterpolationChange, KnotVector, MAX_NURBS_DEGREE,
    NodeRule, PointChange, moved_nodes,
};
use pm_numerics::{
    MODEL_SPACING, Mat3, PolynomialPlaces, Quadrature, QuadratureTarget, Transform, Vec3, compare_exact, equal_exact,
    sin_cos,
};

use crate::curve::{Degenerate, PlacedCurve, placed_curve, spline_nodes};
use crate::entity::{ArcEntity, EntityGeometry, HANDLE_REACH};

use crate::id::PatternId;

use super::Steps;
use super::motion::{Axis, Derivative, Lead, Moved};

/// How far along the path an instance lies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Reach {
    /// This share of the whole length, from 0 to 1.
    Share(f64),
    /// This length, at least 0.
    Length(f64),
}

/// The motion that carries the seed of a pattern along a curve to one of its instances, by the points the curve follows
/// from; `K` names a point.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Along<K> {
    /// The curve.
    pub path: Arc<EntityGeometry<K>>,
    /// The places of the fit points, of a closed spline with the first repeated, that the nodes of a spline through
    /// points belong to which has its own: they go with the points ([`pm_geometry::moved_nodes`]). None for every other
    /// curve.
    pub laid: Option<Arc<Vec<Vec3>>>,
    /// How far along it.
    pub reach: Reach,
    /// From the end of the curve towards its start.
    pub reverse: bool,
    /// The instances turn with the tangent; else they are shifted.
    pub turned: bool,
}

impl<K: Copy> Along<K> {
    /// The points the motion follows from.
    pub fn points(&self) -> Vec<K> {
        self.path.points()
    }

    /// The same motion with every point named by `f`.
    pub fn map<Q>(&self, f: impl Fn(K) -> Q) -> Along<Q> {
        Along {
            path: Arc::new(self.path.map(|&k| f(k))),
            laid: self.laid.clone(),
            reach: self.reach,
            reverse: self.reverse,
            turned: self.turned,
        }
    }

    /// The curve with its points where they lie `at`, the nodes of its own gone along.
    fn lying(&self, at: impl Fn(K) -> Vec3) -> EntityGeometry<Vec3> {
        let mut path = self.path.map(|&k| at(k));
        if let (EntityGeometry::InterpolatingSpline(spline), Some(laid)) = (&mut path, &self.laid) {
            let there: Vec<Vec3> = spline.chain().copied().collect();
            let stays = equal_exact(
                &there,
                &**laid,
                "places against those the nodes belong to: where none moved, the nodes stay to the last digit",
            );
            if let (false, Some(nodes)) = (stays, &spline.nodes) {
                spline.nodes = Some(moved_nodes(nodes, laid, &there));
            }
        }
        path
    }

    /// The motion where its points lie `at`; none where they give no curve or one without a length.
    ///
    /// # Cost
    /// That of [`PlacedPath::new`] and [`PlacedPath::motion`].
    pub fn motion(&self, at: impl Fn(K) -> Vec3) -> Option<Transform> {
        PlacedPath::new(&self.lying(at), self.reverse, self.turned)
            .ok()?
            .motion(self.reach)
    }

    /// [`Along::motion`] to the instance `steps` away of `pattern`, with the path of that pattern taken from `placed`
    /// where it lies there as it does now, and kept there.
    ///
    /// # Cost
    /// O(points of the curve) for an instance asked for before, that of [`PlacedPath::motion`] for another one, and that
    /// of [`PlacedPath::new`] more for a path that lies elsewhere.
    pub fn motion_kept(
        &self,
        (pattern, steps): (PatternId, Steps),
        at: impl Fn(K) -> Vec3,
        placed: &mut PlacedPaths,
    ) -> Option<Transform> {
        let instance = self.kept(pattern, at, placed).instance(steps, self.reach);
        Some(instance.carried.as_ref()?.motion)
    }

    /// The path of `pattern` in `placed`, laid anew where it lies elsewhere there than with its points `at`.
    fn kept<'a>(&self, pattern: PatternId, at: impl Fn(K) -> Vec3, placed: &'a mut PlacedPaths) -> &'a mut KeptPath {
        let geometry = self.lying(at);
        let lies_there = |kept: &KeptPath| {
            equal_exact(
                &kept.geometry,
                &geometry,
                "the places a path was laid through against those it has now: laid anew where any is another",
            )
        };
        if !placed.of.get(&pattern).is_some_and(lies_there) {
            let path = PlacedPath::new(&geometry, self.reverse, self.turned).ok();
            placed.of.insert(
                pattern,
                KeptPath {
                    geometry,
                    path,
                    lead: OnceCell::new(),
                    instances: BTreeMap::new(),
                },
            );
        }
        placed.of.get_mut(&pattern).expect("inserted where it was missing")
    }

    /// The point `original` under the motion to the instance `steps` away of `pattern` where the points of the curve lie
    /// `at`, and its derivatives by these, each given to `each` with its point; none where the points give no curve or
    /// one without a length. The path and the instance are taken from `placed` where they lie there as they do now, and
    /// kept there.
    ///
    /// # Cost
    /// O(points of the curve) for a point of an instance asked for before; for another instance that of
    /// [`PlacedPath::motion`], and O(n) at a few places per span of a curve of n points; for a path that lies elsewhere
    /// the same once more and that of [`PlacedPath::new`].
    pub fn moved(
        &self,
        (pattern, steps): (PatternId, Steps),
        original: Vec3,
        at: impl Fn(K) -> Vec3,
        placed: &mut PlacedPaths,
        each: &mut impl FnMut(K, Derivative),
    ) -> Option<Moved> {
        let kept = self.kept(pattern, at, placed);
        kept.instance(steps, self.reach);
        let path = kept.path.as_ref()?;
        let instance = &kept.instances[&steps];
        let carried = instance.carried.as_ref()?;
        let of_path = || kept.lead.get_or_init(|| path.lead(&kept.geometry)).as_ref();
        let of_instance = || path.lead_to(of_path()?, self.reach, carried);
        let lead = instance.lead.get_or_init(of_instance).as_ref()?;
        let place = carried.motion.apply_point(original);
        // The way from where the pattern begins on the path to the point, turned along.
        let arm = Mat3::cross_product(place - lead.base);
        for (point, by) in self.path.points().into_iter().zip(&lead.by_points) {
            let change = match by.turned {
                None => by.shifted,
                Some(turned) => by.shifted - arm * turned,
            };
            each(point, change);
        }
        Some(Moved {
            place,
            by_original: carried.motion.linear(),
        })
    }
}

/// The paths of the patterns of one sketch as they were laid last, and the motions to their instances with what these
/// change by: many points are placed one after the other, and the length of a path is measured once for all of them.
#[derive(Default)]
pub(crate) struct PlacedPaths {
    of: BTreeMap<PatternId, KeptPath>,
}

/// A path that was laid through `geometry`, none where that gives no curve, with the instances found on it.
struct KeptPath {
    geometry: EntityGeometry<Vec3>,
    path: Option<PlacedPath>,
    /// How it changes with its points, once that was asked for; none where the curve has no tangent.
    lead: OnceCell<Option<PathLead>>,
    instances: BTreeMap<Steps, KeptInstance>,
}

impl KeptPath {
    /// The instance `steps` away, which lies at `reach`.
    ///
    /// # Cost
    /// That of [`PlacedPath::carried`] for one not asked for before.
    fn instance(&mut self, steps: Steps, reach: Reach) -> &KeptInstance {
        let path = self.path.as_ref();
        self.instances.entry(steps).or_insert_with(|| KeptInstance {
            carried: path.and_then(|path| path.carried(reach)),
            lead: OnceCell::new(),
        })
    }
}

/// An instance on a kept path; none where it has no place there.
struct KeptInstance {
    carried: Option<Carried>,
    /// How its motion changes with the points of the path, once that was asked for; none where the curve has no
    /// tangent.
    lead: OnceCell<Option<InstanceLead>>,
}

/// How a path changes with its points, as far as that is the same for all its instances.
struct PathLead {
    change: PathChange,
    /// What the whole way adds with each point, signed along the parameter as that to an instance is.
    whole: Vec<Swept>,
    /// The tangent where the pattern begins, and how the curve changes there with each point.
    at_base: Tangent,
    from_base: Vec<PointChange>,
}

/// How the motion to an instance changes with the points of its path.
struct InstanceLead {
    /// Where the motion takes the place where the pattern begins on the path.
    base: Vec3,
    /// By each point, in their order.
    by_points: Vec<MotionChange>,
}

/// The change of a motion with a point: p moves by `shifted` − (m(p) − base) × `turned`, both by the coordinates of
/// that point.
struct MotionChange {
    shifted: Mat3,
    /// The turn; none for a pattern that shifts.
    turned: Option<Mat3>,
}

/// The path of a pattern as it lies, with its length measured.
#[derive(Clone, Debug)]
pub(crate) struct PlacedPath {
    curve: PlacedCurve,
    /// The arc length of the curve.
    length: f64,
    /// What carries the frame along; none for a pattern that shifts.
    carriage: Option<ChainCarriage>,
    reverse: bool,
}

/// How an instance lies on the path.
struct Carried {
    /// The motion of the seed.
    motion: Transform,
    /// The parameter of the curve there.
    t: f64,
    /// How many times the way goes around a closed path before.
    rounds: f64,
    /// How far the way goes on beyond the end of an open path.
    beyond: f64,
}

impl PlacedPath {
    /// The path of the curve of `geometry`, from its start or in `reverse` from its end, whose instances are `turned` or
    /// shifted.
    ///
    /// # Errors
    /// [`Degenerate`] for an entity that has no curve, one whose length does not converge, or one along which no frame
    /// goes.
    ///
    /// # Cost
    /// The curve ([`placed_curve`]), its length, and of a path that turns its tangent cone.
    pub fn new(geometry: &EntityGeometry<Vec3>, reverse: bool, turned: bool) -> Result<PlacedPath, Degenerate> {
        let curve = placed_curve(geometry)?.ok_or(Degenerate)?;
        let piece = ChainPiece::new(curve.curve.clone(), curve.t0, curve.t1, reverse);
        let chain = CurveChain::new(vec![piece], curve.closed);
        let length = curve.curve.length(curve.t0, curve.t1).map_err(|_| Degenerate)?;
        let carriage = match turned {
            true => Some(ChainCarriage::new(&chain).map_err(|_| Degenerate)?),
            false => None,
        };
        Ok(PlacedPath {
            curve,
            length,
            carriage,
            reverse,
        })
    }

    /// The parameters of the curve where the pattern begins and where the path ends.
    fn ends(&self) -> (f64, f64) {
        match self.reverse {
            false => (self.curve.t0, self.curve.t1),
            true => (self.curve.t1, self.curve.t0),
        }
    }

    /// 1 along the parameter of the curve, −1 against it.
    fn sense(&self) -> f64 {
        if self.reverse { -1.0 } else { 1.0 }
    }

    /// The motion of the seed to the instance at `reach`; none where the search for the place does not converge.
    ///
    /// # Cost
    /// One search for a parameter by its length, on a line and an arc in closed form, and O(log n) motions for n times
    /// around a closed curve.
    pub fn motion(&self, reach: Reach) -> Option<Transform> {
        Some(self.carried(reach)?.motion)
    }

    /// The instance at `reach`; none where the search for the place does not converge.
    fn carried(&self, reach: Reach) -> Option<Carried> {
        let share = match reach {
            Reach::Share(share) => share,
            Reach::Length(length) => length / self.length,
        };
        let is_beyond = compare_exact(
            share,
            1.0,
            "a share of a path against the whole: at the end both ways lead to the same place",
        ) == Ordering::Greater;
        let (rounds, share, beyond) = match (is_beyond, self.curve.closed) {
            (false, _) => (0.0, share, 0.0),
            (true, true) => (share.floor(), share - share.floor(), 0.0),
            (true, false) => (0.0, 1.0, (share - 1.0) * self.length),
        };
        let t = self.parameter_at(share)?;
        let curve = &self.curve.curve;
        let onwards = match equal_exact(&beyond, &0.0, "a length set to 0 where the way ends on the path") {
            true => Vec3::ZERO,
            false => curve.derivative(t).normalized()? * (self.sense() * beyond),
        };
        let along = match &self.carriage {
            None => Transform::from_translation(curve.eval(t) - curve.eval(self.ends().0)),
            // The motions once around do not commute with the rest, which begins where they end. A closed curve that a
            // drag draws together has nearly no length, and the way goes around it any number of times. More rounds
            // than an i32 counts, 2 · 10⁹, are taken as that many: by then the share of the last round and the turn
            // are known to a few 10⁻⁷ of a round only, and the instance lies on the curve with some turn or other.
            Some(carriage) => carriage.end().power(rounds as i32).then(&carriage.at(0, t)),
        };
        Some(Carried {
            motion: along.then(&Transform::from_translation(onwards)),
            t,
            rounds,
            beyond,
        })
    }

    /// The parameter of the curve at `share` of its length, from 0 to 1, from where the pattern begins on it; none where
    /// the search does not converge.
    ///
    /// An instance that a relation holds is an equation of the solve, which needs its place much more exactly than to
    /// the linear resolution: the place is as exact as the length is known.
    fn parameter_at(&self, share: f64) -> Option<f64> {
        let PlacedCurve { curve, t0, t1, .. } = &self.curve;
        let from_start = if self.reverse { 1.0 - share } else { share };
        let way = from_start * self.length;
        curve.at_length(*t0, *t1, way, MODEL_SPACING).ok()
    }

    /// How the path changes with the points of `geometry`, through which it is laid; none where the curve has no tangent.
    fn lead(&self, geometry: &EntityGeometry<Vec3>) -> Option<PathLead> {
        let change = PathChange::of(geometry, &self.curve)?;
        let (base, end) = self.ends();
        Some(PathLead {
            whole: self.swept(&change, base, end)?,
            at_base: Tangent::of(self, base)?,
            from_base: change.at(base),
            change,
        })
    }

    /// How the motion of `carried`, the instance at `reach`, changes with the points of the path, which changes by
    /// `path` with them; none where the curve has no tangent.
    fn lead_to(&self, path: &PathLead, reach: Reach, carried: &Carried) -> Option<InstanceLead> {
        let PathLead {
            change,
            whole,
            at_base,
            from_base,
        } = path;
        let (base, _) = self.ends();
        let sense = self.sense();
        let there = self.swept(change, base, carried.t)?;
        let at_instance = Tangent::of(self, carried.t)?;
        let to_place = change.at(carried.t);
        let rotation = carried.motion.linear();
        let by_points = (0..change.count()).map(|k| {
            let round = &whole[k];
            let way = there[k].length + round.length * carried.rounds;
            let given = match reach {
                Reach::Share(share) => round.length * share,
                Reach::Length(_) => Vec3::ZERO,
            };
            let turned = at_instance.turned(&to_place[k]);
            let is_beyond = self.goes_beyond(carried);
            let parameter = match is_beyond {
                true => Vec3::ZERO,
                false => (given - way) * at_instance.inverse_speed,
            };
            let mut place = to_place[k].place + Mat3::outer_product(at_instance.rate, parameter);
            if is_beyond {
                // The rest of the way grows by what the path gets shorter.
                place = place + turned * (sense * carried.beyond) + Mat3::outer_product(at_instance.unit, given - way);
            }
            if self.carriage.is_none() {
                return MotionChange {
                    shifted: place - from_base[k].place,
                    turned: None,
                };
            }
            let twist = there[k].twist + round.twist * carried.rounds;
            let frame = Mat3::cross_product(at_instance.unit) * turned
                + Mat3::outer_product(at_instance.unit.cross(at_instance.bend), parameter)
                + Mat3::outer_product(at_instance.unit, twist);
            let frame_at_base = Mat3::cross_product(at_base.unit) * at_base.turned(&from_base[k]);
            MotionChange {
                shifted: place - rotation * from_base[k].place,
                turned: Some(frame - rotation * frame_at_base),
            }
        });
        Some(InstanceLead {
            base: carried.motion.apply_point(self.curve.curve.eval(base)),
            by_points: by_points.collect(),
        })
    }

    /// Whether the instance lies beyond the end of the path.
    fn goes_beyond(&self, carried: &Carried) -> bool {
        !equal_exact(
            &carried.beyond,
            &0.0,
            "a length set to 0 where the way ends on the path",
        )
    }

    /// What the way along the curve from its parameter `from` to `to`, which may lie before it, adds with each point of
    /// `change`; none where the curve has no tangent.
    fn swept(&self, change: &PathChange, from: f64, to: f64) -> Option<Vec<Swept>> {
        let forwards = compare_exact(from, to, "two parameters of one curve, in either order") != Ordering::Greater;
        let (lo, hi) = if forwards { (from, to) } else { (to, from) };
        let mut swept = match change {
            PathChange::Arc(arc) => self.swept_around(arc, lo, hi),
            PathChange::Controls { knots, .. } if knots.degree() > CUBIC => {
                self.swept_through(&*RATE_PLACES, change, lo, hi)
            }
            PathChange::Line { .. } | PathChange::Through(_) | PathChange::Controls { .. } | PathChange::Fixed => {
                self.swept_through(&*CUBIC_PLACES, change, lo, hi)
            }
        }?;
        if !forwards {
            for swept in &mut swept {
                (swept.length, swept.twist) = (-swept.length, -swept.twist);
            }
        }
        Some(swept)
    }

    /// [`PlacedPath::swept`] from `lo` up to `hi` for an arc. Its tangent turns evenly, so what is summed up are waves
    /// of at most two periods, which one fixed rule over all of it knows to about 1e-11 of themselves.
    ///
    /// # Cost
    /// The tangent and the change at 15 places.
    fn swept_around(&self, change: &ArcChange, lo: f64, hi: f64) -> Option<Vec<Swept>> {
        // An arc has a tangent everywhere or nowhere.
        Tangent::of(self, lo)?;
        let by_point = |t: f64| {
            let [length, twist] = Tangent::of(self, t).map_or([Vec3::ZERO; 2], |tangent| tangent.by_rate());
            change.at(t).map(|moved| {
                let by_point = moved.rate.transposed();
                let (length, twist) = (by_point * length, by_point * twist);
                [length.x, length.y, length.z, twist.x, twist.y, twist.z]
            })
        };
        let sums = Quadrature::kronrod(by_point, lo, hi);
        let swept = sums.map(|[lx, ly, lz, tx, ty, tz]| Swept {
            length: Vec3::new(lx, ly, lz),
            twist: Vec3::new(tx, ty, tz),
        });
        Some(swept.to_vec())
    }

    /// [`PlacedPath::swept`] from `lo` up to `hi` for a curve whose rate changes with its points, over a span, as a
    /// polynomial of a degree below N: the one through its values at the N `places`. So the integrals of its products
    /// with the tangent are those of the shares of these values with it, a few for all points together, taken
    /// adaptively: where the curve turns sharply on a short way, the turn is all there.
    ///
    /// # Cost
    /// Per span the tangent at 7 to 15 places, more where the curve turns sharply, and the change at N places.
    fn swept_through<const N: usize>(
        &self,
        places: &PolynomialPlaces<N>,
        change: &PathChange,
        lo: f64,
        hi: f64,
    ) -> Option<Vec<Swept>> {
        let mut swept = vec![Swept::default(); change.count()];
        for span in change.spans(&self.curve, lo, hi).windows(2) {
            let (a, b) = (span[0], span[1]);
            if equal_exact(
                &a,
                &b,
                "an instance where the way begins has none behind it: nothing is swept there",
            ) {
                continue;
            }
            let by_place = |t: f64| {
                let Some(tangent) = Tangent::of(self, t) else {
                    return [[f64::NAN; 6]; N];
                };
                let [length, twist] = tangent.by_rate();
                let by_rate = [length.x, length.y, length.z, twist.x, twist.y, twist.z];
                places.shares(a, b, t).map(|share| by_rate.map(|by| by * share))
            };
            let target = QuadratureTarget::relative_or_absolute(CHANGE_SHARE, CHANGE_SHARE * (b - a));
            let sums = Quadrature::integrate(by_place, a, b, target).ok()?;
            for (t, [lx, ly, lz, tx, ty, tz]) in places.places(a, b).into_iter().zip(sums) {
                let (length, twist) = (Vec3::new(lx, ly, lz), Vec3::new(tx, ty, tz));
                for (swept, moved) in swept.iter_mut().zip(change.at(t)) {
                    let by_point = moved.rate.transposed();
                    swept.length = swept.length + by_point * length;
                    swept.twist = swept.twist + by_point * twist;
                }
            }
        }
        Some(swept)
    }
}

/// The tangent of a curve at a parameter.
struct Tangent {
    /// The derivative by the parameter.
    rate: Vec3,
    /// One over its length.
    inverse_speed: f64,
    /// The unit tangent.
    unit: Vec3,
    /// The derivative of the unit tangent by the parameter.
    bend: Vec3,
}

impl Tangent {
    /// That of the path at the parameter `t`; none where the curve stands still.
    fn of(path: &PlacedPath, t: f64) -> Option<Tangent> {
        let derivatives = path.curve.curve.derivatives(t, 2);
        let rate = derivatives.at(1);
        let unit = rate.normalized()?;
        let inverse_speed = 1.0 / rate.length();
        Some(Tangent {
            rate,
            inverse_speed,
            unit,
            bend: derivatives.at(2).perpendicular_to(unit) * inverse_speed,
        })
    }

    /// What the change of the rate at the parameter with a point is multiplied with for the change of the length of a
    /// way per parameter there, and for that of its twist ([`Swept`]).
    fn by_rate(&self) -> [Vec3; 2] {
        [self.unit, self.bend.cross(self.unit) * self.inverse_speed]
    }

    /// The change of the unit tangent at the parameter with a point the curve changes by `change` with.
    fn turned(&self, change: &PointChange) -> Mat3 {
        (Mat3::IDENTITY - Mat3::outer_product(self.unit, self.unit)) * change.rate * self.inverse_speed
    }
}

/// What a way along a curve adds with a point the curve follows from: the derivatives by its coordinates.
#[derive(Clone, Copy, Default)]
struct Swept {
    /// Of the length of the way.
    length: Vec3,
    /// Of the angle by which the frame that goes along turns about the tangent.
    twist: Vec3,
}

/// The highest degree of a spline by control points whose rate, of one degree less, is told by [`CUBIC_PLACES`].
const CUBIC: usize = 4;

/// The places per span of a curve at which the change of its rate with its points is taken where it is a polynomial of
/// the degree 3 at most: as many as that has coefficients. With the nodes of a spline through points its rate changes
/// as the spline does, of the degree 3.
static CUBIC_PLACES: LazyLock<PolynomialPlaces<4>> = LazyLock::new(PolynomialPlaces::new);

/// Those places for a spline of a higher degree: as many as the rate of one of the highest has coefficients.
static RATE_PLACES: LazyLock<PolynomialPlaces<MAX_NURBS_DEGREE>> = LazyLock::new(PolynomialPlaces::new);

/// How exactly the change of a way with a point is known, as a share of itself. The changes only lead a solve, whose
/// equations take the exact place: a step leaves about this share of the residual it takes back, so that two steps are
/// enough from a millimetre to the target of a solve. A smaller share would cost more places and save no step.
const CHANGE_SHARE: f64 = 1e-6;

/// How the curve of an entity changes with its points, in their order ([`EntityGeometry::points`]).
enum PathChange {
    /// A line of this length, by the length along it.
    Line { length: f64 },
    /// An arc, by its angle from its start.
    Arc(Box<ArcChange>),
    /// A spline through points.
    Through(Box<InterpolationChange>),
    /// A spline by so many control points, linear in them.
    Controls { knots: KnotVector, count: usize },
    /// A curve of the model, which follows from no point.
    Fixed,
}

impl PathChange {
    /// The changes of the curve `placed` of `geometry`; none for a kind of entity no pattern goes along.
    fn of(geometry: &EntityGeometry<Vec3>, placed: &PlacedCurve) -> Option<PathChange> {
        match geometry {
            EntityGeometry::Line(line) => Some(PathChange::Line {
                length: line.start.dist(line.end),
            }),
            EntityGeometry::Arc(arc) => Some(PathChange::Arc(Box::new(ArcChange::of(arc, placed.t1)?))),
            EntityGeometry::InterpolatingSpline(spline) => {
                let rule = match spline.nodes {
                    None => NodeRule::Centripetal,
                    Some(_) => NodeRule::Along,
                };
                let nodes = spline_nodes(spline).ok()?;
                let ends = spline.derivatives();
                let change = InterpolationChange::new(&nodes, &spline.points, ends, rule, HANDLE_REACH);
                Some(PathChange::Through(Box::new(change)))
            }
            EntityGeometry::ControlPointSpline(spline) => Some(PathChange::Controls {
                knots: spline.knot_vector().ok()?,
                count: spline.points.len(),
            }),
            EntityGeometry::FixedCurve(_) => Some(PathChange::Fixed),
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }

    /// How many points the curve follows from.
    fn count(&self) -> usize {
        match self {
            PathChange::Line { .. } => 2,
            PathChange::Arc(_) => ARC_POINTS,
            PathChange::Through(change) => change.count(),
            PathChange::Controls { count, .. } => *count,
            PathChange::Fixed => 0,
        }
    }

    /// The parameters that divide the range from `lo` to `hi` of `placed` into spans over which the curve is smooth and
    /// which the places of a quadrature do not miss a turn of ([`CurveEval::speed_spans`]).
    fn spans(&self, placed: &PlacedCurve, lo: f64, hi: f64) -> Vec<f64> {
        match self {
            PathChange::Line { .. } | PathChange::Arc(_) | PathChange::Fixed => vec![lo, hi],
            PathChange::Through(_) | PathChange::Controls { .. } => match &placed.curve {
                Curve::Nurbs(curve) => curve.speed_spans(lo, hi),
                _ => unreachable!("the curve of a spline is a NURBS"),
            },
        }
    }

    /// The changes of the curve at its parameter `t` with each of its points.
    fn at(&self, t: f64) -> Vec<PointChange> {
        let alike = |place: f64, rate: f64| PointChange {
            place: Mat3::IDENTITY * place,
            rate: Mat3::IDENTITY * rate,
        };
        match self {
            PathChange::Line { length } => {
                let share = t / length;
                vec![alike(1.0 - share, -1.0 / length), alike(share, 1.0 / length)]
            }
            PathChange::Arc(arc) => arc.at(t).to_vec(),
            PathChange::Through(change) => change.at(t),
            PathChange::Controls { knots, count } => {
                let basis = knots.basis(t, 1);
                let mut changes = vec![alike(0.0, 0.0); *count];
                for r in 0..=knots.degree() {
                    let index = (basis.first() + r as isize).rem_euclid(*count as isize) as usize;
                    let more = alike(basis.at(0, r), basis.at(1, r));
                    changes[index].place = changes[index].place + more.place;
                    changes[index].rate = changes[index].rate + more.rate;
                }
                changes
            }
            PathChange::Fixed => Vec::new(),
        }
    }
}

/// The points of an arc: its centre, its start, its middle and its end, in the order of [`EntityGeometry::points`].
const ARC_POINTS: usize = 4;

/// How an arc changes with its points: by its angle θ from the start, C = c + cos θ q + sin θ (n × q), with q the way
/// from the centre c to the start and n the unit normal of the plane through start, middle and end. A place is followed
/// at the same share of the opening.
struct ArcChange {
    /// q and n × q.
    x: Vec3,
    y: Vec3,
    opening: f64,
    /// The change of c, of q, of n × q (matrices) and of the opening with each point.
    center: [Mat3; ARC_POINTS],
    by_x: [Mat3; ARC_POINTS],
    by_y: [Mat3; ARC_POINTS],
    by_opening: [Vec3; ARC_POINTS],
}

impl ArcChange {
    /// That of `arc`, which opens by `opening`; none for one whose points give no plane.
    fn of(arc: &ArcEntity<Vec3>, opening: f64) -> Option<ArcChange> {
        const NONE: Mat3 = Mat3 { values: [0.0; 9] };
        let (to_mid, to_end) = (arc.mid - arc.start, arc.end - arc.start);
        let across = to_mid.cross(to_end);
        let normal = across.normalized()?;
        let in_plane = Mat3::IDENTITY - Mat3::outer_product(normal, normal);
        // The normal by the middle and by the end; with all three alike it stays.
        let tilt = in_plane * (1.0 / across.length());
        let (by_mid, by_end) = (
            tilt * Mat3::cross_product(to_end) * -1.0,
            tilt * Mat3::cross_product(to_mid),
        );
        let by_normal = [NONE, NONE - by_mid - by_end, by_mid, by_end];
        let x = arc.start - arc.center;
        // The way to the start stays in the plane: it goes with the points of its ends, and with the tilt of the plane.
        let ends = [NONE - in_plane, in_plane, NONE, NONE];
        let by_x: [Mat3; ARC_POINTS] = std::array::from_fn(|k| {
            let lean = by_normal[k].transposed() * x;
            ends[k] - Mat3::outer_product(normal, lean)
        });
        let by_y =
            std::array::from_fn(|k| Mat3::cross_product(normal) * by_x[k] - Mat3::cross_product(x) * by_normal[k]);
        let axis = Axis::through(arc.center, normal);
        let lead = Lead::of(&axis, arc.start, arc.end);
        let direct = [-(lead.by_start + lead.by_end), lead.by_start, Vec3::ZERO, lead.by_end];
        let by_opening = std::array::from_fn(|k| direct[k] + by_normal[k].transposed() * lead.by_direction);
        Some(ArcChange {
            x,
            y: normal.cross(x),
            opening,
            center: [Mat3::IDENTITY, NONE, NONE, NONE],
            by_x,
            by_y,
            by_opening,
        })
    }

    /// The changes at the angle `t`.
    fn at(&self, t: f64) -> [PointChange; ARC_POINTS] {
        let (sin, cos) = sin_cos(t);
        let onwards = self.y * cos - self.x * sin;
        let inwards = -(self.x * cos + self.y * sin);
        let share = t / self.opening;
        std::array::from_fn(|k| PointChange {
            place: self.center[k]
                + self.by_x[k] * cos
                + self.by_y[k] * sin
                + Mat3::outer_product(onwards, self.by_opening[k] * share),
            rate: self.by_y[k] * cos - self.by_x[k] * sin
                + Mat3::outer_product(inwards * share + onwards * (1.0 / self.opening), self.by_opening[k]),
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_geometry::CubicEnds;

    use super::*;
    use crate::entity::{ControlPointSplineEntity, InterpolatingSplineEntity, LineEntity};

    /// A path by the places of its points, which its motions name by their index.
    struct Path {
        name: &'static str,
        geometry: EntityGeometry<usize>,
        places: Vec<Vec3>,
        /// Where the points lay that its own nodes belong to.
        laid: Option<Vec<Vec3>>,
    }

    impl Path {
        fn along(&self, reach: Reach, reverse: bool, turned: bool) -> Along<usize> {
            Along {
                path: Arc::new(self.geometry.clone()),
                laid: self.laid.clone().map(Arc::new),
                reach,
                reverse,
                turned,
            }
        }
    }

    /// A curve that winds through space.
    fn winding() -> Vec<Vec3> {
        vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(6.0, 5.0, 3.0),
            Vec3::new(13.0, 1.0, 7.0),
            Vec3::new(9.0, -7.0, 9.0),
            Vec3::new(1.0, -5.0, 15.0),
        ]
    }

    fn through(points: usize, ends: CubicEnds<usize>, nodes: Option<Vec<f64>>) -> EntityGeometry<usize> {
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..points).collect(),
            ends,
            nodes,
        })
    }

    fn controls(points: usize, closed: bool) -> EntityGeometry<usize> {
        EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points: (0..points).collect(),
            degree: 3,
            closed,
            knots: None,
        })
    }

    /// An arc of the radius 5 by `opening` in a tilted plane.
    fn arc(opening: f64) -> Path {
        let center = Vec3::new(2.0, -1.0, 4.0);
        let x = Vec3::new(1.0, 2.0, -1.0).normalized().expect("a direction");
        let y = Vec3::new(0.5, 0.3, 1.1)
            .perpendicular_to(x)
            .normalized()
            .expect("a direction");
        let on = |angle: f64| {
            let (sin, cos) = sin_cos(angle);
            center + (x * cos + y * sin) * 5.0
        };
        Path {
            name: "arc",
            geometry: EntityGeometry::Arc(ArcEntity {
                center: 0,
                start: 1,
                mid: 2,
                end: 3,
            }),
            places: vec![center, on(0.0), on(opening / 2.0), on(opening)],
            laid: None,
        }
    }

    fn paths() -> Vec<Path> {
        let path = |name, geometry, places| Path {
            name,
            geometry,
            places,
            laid: None,
        };
        let natural = CubicEnds::Open([None, None]);
        let with_handles = [winding(), vec![Vec3::new(2.0, 0.0, 3.0), Vec3::new(3.0, -8.0, 14.0)]].concat();
        let flat: Vec<Vec3> = winding().iter().map(|p| p.xy().with_z(0.0)).collect();
        vec![
            path(
                "line",
                EntityGeometry::Line(LineEntity { start: 0, end: 1 }),
                winding()[..2].to_vec(),
            ),
            arc(1.9),
            arc(4.4),
            path("spline", through(5, natural, None), winding()),
            path("spline in a plane", through(5, natural, None), flat),
            path(
                "spline with handles",
                through(5, CubicEnds::Open([Some(5), Some(6)]), None),
                with_handles,
            ),
            Path {
                name: "spline with nodes of its own",
                geometry: through(5, natural, Some(vec![0.0, 0.3, 0.45, 0.8, 1.0])),
                places: winding(),
                laid: Some(
                    winding()
                        .iter()
                        .map(|&p| p * 1.2 + Vec3::new(p.y, 0.0, 0.3 * p.x))
                        .collect(),
                ),
            },
            path("closed spline", through(5, CubicEnds::Closed, None), winding()),
            path("control points", controls(5, false), winding()),
            path("closed control points", controls(5, true), winding()),
        ]
    }

    /// An instance of some pattern, by which its place on a path is kept.
    fn an_instance() -> (PatternId, Steps) {
        let pattern = pm_arena::Arena::<PatternId, ()>::new().insert(());
        (pattern, Steps::to((2, 1)))
    }

    /// The reaches tried on a path: shares, lengths, and one beyond the end, or on around a closed one.
    const REACHES: [Reach; 5] = [
        Reach::Share(0.37),
        Reach::Share(1.0),
        Reach::Length(3.0),
        Reach::Length(7.7),
        Reach::Length(180.0),
    ];

    /// Checks the derivatives of a point under the motion of `along` against differences of the step `h`, to `near`.
    fn assert_derivatives_are_differences(path: &Path, along: &Along<usize>, h: f64, near: f64) {
        let p = Vec3::new(4.0, -3.0, 2.5);
        let mut by_points: Vec<(usize, Derivative)> = Vec::new();
        let each = &mut |k, d| by_points.push((k, d));
        let moved = along
            .moved(an_instance(), p, |k| path.places[k], &mut PlacedPaths::default(), each)
            .expect("a curve");
        let place = |q: Vec3, at: &dyn Fn(usize) -> Vec3| along.motion(at).expect("a curve").apply_point(q);
        assert!(moved.place.coincides(place(p, &|k| path.places[k]), 1e-12));
        for (axis, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
            let quotient = |place: &dyn Fn(f64) -> Vec3| (place(h) - place(-h)) * (0.5 / h);
            let by_p = quotient(&|h| place(p + e * h, &|k| path.places[k]));
            assert!(moved.by_original.column(axis).coincides(by_p, near));
            for k in 0..path.places.len() {
                // The points of an arc stay on its plane and its circle in a solved sketch alone.
                let by_k = quotient(&|h| place(p, &|i| path.places[i] + if i == k { e * h } else { Vec3::ZERO }));
                let sum = by_points
                    .iter()
                    .filter(|&&(i, _)| i == k)
                    .fold(Vec3::ZERO, |sum, (_, d)| sum + d.column(axis));
                assert!(
                    sum.coincides(by_k, near),
                    "{}, {along:?}, by point {k} along {axis}: {sum:?} against {by_k:?}",
                    path.name
                );
            }
        }
    }

    #[test]
    fn the_derivatives_are_those_of_central_differences() {
        /// The step of the differences: their error is of its square times the third derivatives. Off the plane of a
        /// curve it is far more than the linear resolution, within which the curve would be taken to lie in it.
        const H: f64 = 1e-4;
        /// What the differences leave open: that error, and that of lengths of about 1e-12, which the step divides.
        const NEAR: f64 = 5e-6;
        for path in paths() {
            for reach in REACHES {
                for (reverse, turned) in [(false, false), (false, true), (true, false), (true, true)] {
                    assert_derivatives_are_differences(&path, &path.along(reach, reverse, turned), H, NEAR);
                }
            }
        }
    }

    #[test]
    fn an_instance_where_the_pattern_begins_on_the_path_goes_with_that_place() {
        // No way lies between them, and around a closed curve none but whole rounds.
        for path in paths() {
            for rounds in [0.0, 1.0, 2.0] {
                for (reverse, turned) in [(false, false), (false, true), (true, false), (true, true)] {
                    let along = path.along(Reach::Share(rounds), reverse, turned);
                    assert_derivatives_are_differences(&path, &along, 1e-4, 5e-6);
                }
            }
        }
    }

    #[test]
    fn the_derivatives_hold_beyond_a_sharp_bend() {
        /// As above; the third derivatives by the points are up to the third power of the bend.
        const H: f64 = 1e-6;
        const NEAR: f64 = 2e-3;
        // Half way along, the curve all but stops and goes back beside itself: there it turns by most of a half turn
        // within a hundredth of its parameter.
        let sharp = Path {
            name: "control points with a sharp bend",
            geometry: controls(4, false),
            places: vec![
                Vec3::ZERO,
                Vec3::new(9.9, 10.0, 2.0),
                Vec3::new(0.1, 10.0, -1.0),
                Vec3::new(10.0, 0.0, 3.0),
            ],
            laid: None,
        };
        for reach in [Reach::Share(0.8), Reach::Share(1.0), Reach::Length(30.0)] {
            for turned in [false, true] {
                assert_derivatives_are_differences(&sharp, &sharp.along(reach, false, turned), H, NEAR);
            }
        }
    }

    #[test]
    fn along_a_line_the_instances_are_shifted_whether_they_turn_or_not() {
        let line = &paths()[0];
        let way = line.places[1] - line.places[0];
        let p = Vec3::new(4.0, -3.0, 2.5);
        for turned in [false, true] {
            for (reach, share) in [
                (Reach::Share(0.25), 0.25),
                (Reach::Length(way.length() * 0.5), 0.5),
                // On beyond its end.
                (Reach::Length(way.length() * 3.0), 3.0),
            ] {
                let at = |k: usize| line.places[k];
                let there = line
                    .along(reach, false, turned)
                    .motion(at)
                    .expect("a line")
                    .apply_point(p);
                assert!(there.coincides(p + way * share, 1e-12));
                let back = line
                    .along(reach, true, turned)
                    .motion(at)
                    .expect("a line")
                    .apply_point(p);
                assert!(back.coincides(p - way * share, 1e-12));
            }
        }
    }

    #[test]
    fn along_an_arc_the_instances_turn_about_its_centre() {
        for opening in [1.9, 4.4] {
            let arc = arc(opening);
            let at = |k: usize| arc.places[k];
            let across = (at(1) - at(0)).cross(at(2) - at(0));
            let axis = Axis::through(at(0), across.normalized().expect("an arc less than a full turn"));
            let p = Vec3::new(4.0, -3.0, 2.5);
            for (reach, angle) in [(Reach::Share(0.4), 0.4 * opening), (Reach::Length(5.0), 1.0)] {
                let there = arc.along(reach, false, true).motion(at).expect("an arc").apply_point(p);
                assert!(
                    there.coincides(axis.turn(angle).apply_point(p), 1e-9),
                    "{opening} {reach:?}"
                );
                let shifted = arc
                    .along(reach, false, false)
                    .motion(at)
                    .expect("an arc")
                    .apply_point(p);
                let way = axis.turn(angle).apply_point(at(1)) - at(1);
                assert!(shifted.coincides(p + way, 1e-9), "{opening} {reach:?}");
            }
        }
    }

    #[test]
    fn beyond_the_end_the_way_goes_on_along_the_tangent() {
        let quarter = arc(FRAC_PI_2);
        let at = |k: usize| quarter.places[k];
        let length = 5.0 * FRAC_PI_2;
        let end = quarter
            .along(Reach::Share(1.0), false, true)
            .motion(at)
            .expect("an arc");
        let beyond = quarter
            .along(Reach::Length(length + 2.0), false, true)
            .motion(at)
            .expect("an arc");
        // The tangent at the end of a quarter runs from the start to the centre.
        let onwards = (at(0) - at(1)) * (1.0 / 5.0);
        assert!(beyond.apply_point(at(1)).coincides(at(3) + onwards * 2.0, 1e-9));
        assert!(beyond.apply_vector(Vec3::X).coincides(end.apply_vector(Vec3::X), 1e-12));
    }

    #[test]
    fn around_a_closed_curve_the_way_goes_on_around() {
        for path in paths().iter().filter(|path| path.name.starts_with("closed")) {
            let at = |k: usize| path.places[k];
            let motion = |reach| path.along(reach, false, false).motion(at).expect("a curve");
            let p = Vec3::new(4.0, -3.0, 2.5);
            let there = motion(Reach::Share(1.0)).apply_point(p);
            assert!(
                there.coincides(p, 1e-9),
                "{}: once around is back at the start",
                path.name
            );
            let placed = PlacedPath::new(&path.geometry.map(|&k| at(k)), false, false).expect("a curve");
            let length = placed.length;
            let (once, twice) = (
                motion(Reach::Length(0.3 * length)).apply_point(p),
                motion(Reach::Length(2.3 * length)).apply_point(p),
            );
            assert!(once.coincides(twice, 1e-6), "{}: {once:?} against {twice:?}", path.name);
        }
    }

    #[test]
    fn a_way_many_times_around_a_closed_curve_is_that_round_by_round() {
        for path in paths().iter().filter(|path| path.name.starts_with("closed")) {
            for reverse in [false, true] {
                let geometry = path.geometry.map(|&k| path.places[k]);
                let placed = PlacedPath::new(&geometry, reverse, true).expect("a curve");
                let round = placed.motion(Reach::Length(placed.length)).expect("a place");
                let rest = placed.motion(Reach::Length(0.3 * placed.length)).expect("a place");
                let there = placed.motion(Reach::Length(100.3 * placed.length)).expect("a place");
                let one_by_one = (0..100)
                    .fold(Transform::IDENTITY, |around, _| around.then(&round))
                    .then(&rest);
                let p = Vec3::new(4.0, -3.0, 2.5);
                assert!(
                    there.apply_point(p).coincides(one_by_one.apply_point(p), 1e-6),
                    "{}",
                    path.name
                );
            }
        }
    }

    #[test]
    fn a_way_far_beyond_a_tiny_curve_is_found_at_once() {
        /// The share of its size to which a drag has drawn each curve together, about 10⁻⁴ mm.
        const SHRUNK: f64 = 1e-5;
        for path in paths() {
            let at = |k: usize| path.places[k] * SHRUNK;
            // 1,000 instances 100 mm apart, about 10⁸ times around a closed curve, and more often than an i32 counts.
            for (way, turned) in [(1e5, true), (1e5, false), (1e9, true), (1e9, false)] {
                let motion = path
                    .along(Reach::Length(way), false, turned)
                    .motion(at)
                    .unwrap_or_else(|| panic!("{} by {way}: no place", path.name));
                let start = match path.geometry {
                    EntityGeometry::Arc(_) => at(1),
                    _ => at(0),
                };
                let goes = motion.apply_point(start).dist(start);
                let expected = if path.name.starts_with("closed") { 0.0 } else { way };
                assert!((goes - expected).abs() < 1e-3, "{} by {way}: {goes}", path.name);
            }
        }
    }

    #[test]
    fn a_path_without_a_curve_gives_no_motion() {
        let line = &paths()[0];
        let along = line.along(Reach::Share(0.5), false, true);
        assert_eq!(along.motion(|_| Vec3::X), None);
        let mut given = 0;
        let mut placed = PlacedPaths::default();
        let each = &mut |_, _| given += 1;
        let moved = along.moved(an_instance(), Vec3::X, |_| Vec3::X, &mut placed, each);
        assert!(moved.is_none() && given == 0);
    }

    #[test]
    fn a_kept_path_is_laid_anew_where_its_points_moved() {
        // Two points of an instance and one of the next, with the path where it was and elsewhere: what is kept gives
        // the same as what is laid for one of them alone.
        let (pattern, steps) = an_instance();
        let points = [Vec3::new(4.0, -3.0, 2.5), Vec3::new(-1.0, 6.0, 0.5)];
        for path in paths() {
            for turned in [false, true] {
                let mut kept = PlacedPaths::default();
                for shift in [Vec3::ZERO, Vec3::ZERO, Vec3::new(3.0, 1.0, -2.0)] {
                    let at = |k: usize| path.places[k] + shift * (1.0 + k as f64);
                    for (reach, steps) in [(Reach::Share(0.5), steps), (Reach::Share(1.0), Steps::to((3, 1)))] {
                        let along = path.along(reach, false, turned);
                        assert_eq!(along.motion_kept((pattern, steps), at, &mut kept), along.motion(at));
                        for p in points {
                            let moved = |placed: &mut PlacedPaths| {
                                let mut by_points: Vec<(usize, Derivative)> = Vec::new();
                                let each = &mut |k, d| by_points.push((k, d));
                                let moved = along.moved((pattern, steps), p, at, placed, each).expect("a curve");
                                (moved.place, moved.by_original, by_points)
                            };
                            assert_eq!(moved(&mut kept), moved(&mut PlacedPaths::default()), "{}", path.name);
                        }
                    }
                }
            }
        }
    }
}
