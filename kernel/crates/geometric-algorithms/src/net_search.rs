//! The number of spans per direction of a net that is asked to lie within a tolerance ([`NetSearch`]): equal spans in
//! each direction, so many that the net meets the Surface it stands for and its rows of control points are ordered
//! ([`ORDERED_EXCESS`]), and of all such nets the one with the fewest control points.
//!
//! **Start.** A net that nothing holds is the fit of the Surface along u followed by the fit along v, so each
//! direction needs at least the spans that the lines of the Surface along it need ([`fewest_spans`]). The lines at the
//! held sides have the tolerance of the sides, which is far below that of the net.
//!
//! **Equal spans.** The spans of a direction are equal, so no interval of the net is narrower than its neighbour: each
//! holds places of the fit enough to determine it, and the control points stand evenly up to the ends.
//!
//! **Whole nets.** The lines alone do not decide. The errors of the two directions add up, the held rows of a net are
//! no fit of the Surface, and the order of the rows along one direction depends on the spans along the other: with few
//! of them the rows between the sides lie off the Surface and magnify what it does. So whole nets are fitted
//! ([`NetSearch::settled`]):
//!
//! | Step | Nets tried | Ends with |
//! |---|---|---|
//! | 1 | both counts grow together in the proportion of the start, by doubling and halving | a net within the tolerance; none up to the most spans: [`NetSearchError::NotReached`] |
//! | 2 | the same from there on | a net that is ordered too; none up to the most spans: [`NetSearchError::NotOrdered`] |
//! | 3 | per count along u the most spans along v that leave fewer control points than the best net so far, and where they pass, fewer by doubling and halving | the net with the fewest control points |
//!
//! A net that is not ordered is never the result: a search without one says how near an ordered net comes.
//!
//! What only the finished Face shows (the gap of an Edge, a missed continuity) is told to the search from outside
//! ([`NetSearch::raise`]).

use pm_geometry::{ORDERED_EXCESS, ParameterAxis, SQUARE_SIDES};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance, part_bounds, smaller_exact};

use crate::fewest_spans::{SpanWish, fewest_spans};
use crate::freeform::{FreeformBase, NetSpace};
use crate::passing_count::passing_count;

/// The number of lines of the Surface per direction less one that the start of the search looks at, evenly over the
/// square and with its sides: two per control point of a net of one span of the usual degree 5, so that no bump that
/// such a net could follow lies between two of them.
const LINE_PARTS: usize = 12;

/// What a net has to reach whose spans are searched.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetWish {
    /// The degree per direction.
    pub degree: [usize; 2],
    /// The fewest spans per direction, at least 1.
    pub least: [usize; 2],
    /// The most spans per direction.
    pub most: [usize; 2],
    /// How far a point of the net may lie from the point of the Surface it stands for, in mm.
    pub tolerance: f64,
    /// The sides of the square that are held to an Edge.
    pub held: [bool; SQUARE_SIDES],
    /// How far a held side may lie from its Edge, in mm.
    pub side_tolerance: f64,
}

/// Why a search ends without a net.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NetSearchError<E> {
    /// No net tried up to the most spans lies within the tolerance.
    NotReached {
        /// How far the nearest one lies from the Surface, in mm; none where none is regular.
        deviation: Option<f64>,
    },
    /// Nets lie within the tolerance, but none tried up to the most spans has its rows ordered.
    NotOrdered {
        /// How far the nearest net with ordered rows lies from the Surface, in mm: a tolerance that has a net. None
        /// where the rows of none are ordered.
        deviation: Option<f64>,
    },
    /// As [`NetSearchError::NotOrdered`], but a net with fewer spans than the search starts from lies within the
    /// tolerance with its rows ordered: the held sides ask for more spans than an ordered net has.
    NotOrderedAtSides,
    /// The Surface could not be taken at the places of a count, or the fit of a net failed.
    Failed(E),
}

/// A search for the spans of a net and where it stands.
///
/// Invariant: the counts lie between the fewest and the most of the wish and are never below those the lines of the
/// Surface need. Established by [`NetSearch::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct NetSearch {
    wish: NetWish,
    spans: [usize; 2],
    /// Whether some count up to the most meets the lines of the Surface within the tolerance, in both directions.
    lines_met: bool,
    /// Per direction of the net whether some count meets the held sides along it.
    sides_met: [bool; 2],
}

/// The lines of a Surface over the unit square along the direction `d` at the places `along`, one per place of
/// `across`, from its points `grid` at a grid of places along s and along t (row by row, those of one s together).
fn lines_along<E>(
    grid: &impl Fn(&[f64], &[f64]) -> Result<Vec<Vec3>, E>,
    d: usize,
    along: &[f64],
    across: &[f64],
) -> Result<Vec<Vec<Vec3>>, E> {
    let (n, m) = (along.len(), across.len());
    Ok(match d {
        0 => {
            let points = grid(along, across)?;
            (0..m).map(|j| (0..n).map(|i| points[i * m + j]).collect()).collect()
        }
        _ => grid(across, along)?.chunks(n).map(<[Vec3]>::to_vec).collect(),
    })
}

/// The places across at which the lines of a direction lie that decide its count.
fn across_all() -> Vec<f64> {
    part_bounds(0.0, 1.0, LINE_PARTS).collect()
}

impl NetSearch {
    /// The start of the search for the net that stands for a Surface over the unit square.
    ///
    /// # Parameters
    /// - `grid`: the points of the Surface at a grid of places, those along s and those along t, row by row (the places
    ///   of one s together).
    /// - `wish`: what the net has to reach.
    ///
    /// # Errors
    /// The first error of `grid`.
    ///
    /// # Preconditions
    /// 1 ≤ `least` ≤ `most` in both directions; both tolerances > 0; the kernel has knots of the degrees with `most`
    /// spans.
    ///
    /// # Cost
    /// Per direction and count tried 13 lines of the places of the count ([`freeform_places`]) and their fit; for held
    /// sides two more of each.
    pub fn new<E>(grid: impl Fn(&[f64], &[f64]) -> Result<Vec<Vec3>, E>, wish: NetWish) -> Result<NetSearch, E> {
        let mut search = NetSearch {
            wish,
            spans: wish.least,
            lines_met: true,
            sides_met: [true; 2],
        };
        for d in [0, 1] {
            let asked = SpanWish {
                degree: wish.degree[d],
                least: wish.least[d],
                most: wish.most[d],
                tolerance: wish.tolerance,
                excess: Some(ORDERED_EXCESS),
            };
            let across = across_all();
            let found = fewest_spans(|places| lines_along(&grid, d, places, &across), &asked)?;
            search.spans[d] = found.spans;
            search.lines_met &= found.is_met;
            // Side 0 runs along s at t = 0 and side 2 at t = 1, side 3 along t at s = 0 and side 1 at s = 1.
            let ends = if d == 0 {
                [(0, 0.0), (2, 1.0)]
            } else {
                [(3, 0.0), (1, 1.0)]
            };
            let held = ends.iter().filter(|&&(side, _)| wish.held[side]);
            let sides: Vec<f64> = held.map(|&(_, x)| x).collect();
            if !sides.is_empty() {
                let asked = SpanWish {
                    least: found.spans,
                    tolerance: wish.side_tolerance,
                    excess: None,
                    ..asked
                };
                let needed = fewest_spans(|places| lines_along(&grid, d, places, &sides), &asked)?;
                search.spans[d] = needed.spans;
                search.sides_met[d] = needed.is_met;
            }
        }
        Ok(search)
    }

    /// The space of the net at the counts the search stands at.
    pub fn space(&self) -> NetSpace {
        NetSpace {
            degree: self.wish.degree,
            spans: self.spans,
        }
    }

    /// Whether some count up to the most meets the held sides that run along the direction `d` by a fit along them.
    /// Where none does, a net with more spans does not cure an Edge on them that is too far off.
    ///
    /// # Preconditions
    /// `d` is 0 or 1.
    pub fn sides_met(&self, d: usize) -> bool {
        self.sides_met[d]
    }

    /// Raises the count of direction `d` to at least `spans`, for a fault that only the finished Face shows.
    ///
    /// # Preconditions
    /// `d` is 0 or 1; `spans` is at most the most of the wish in that direction.
    pub fn raise(&mut self, d: usize, spans: usize) {
        let most = self.wish.most[d];
        assert!(spans <= most, "at most {most} spans, got {spans}");
        self.spans[d] = self.spans[d].max(spans);
    }

    /// Of the nets with at least the counts the search stands at, the one with the fewest control points that lies
    /// within the tolerance and whose rows are ordered (see the module); of nets with as many, the one with fewer spans
    /// along u. The search then stands at its counts.
    ///
    /// Not every pair of counts is tried. Per count along u only the two nets with the most spans along v are that
    /// still have fewer control points than the best so far; where neither passes, those with fewer spans along v count
    /// as failing too. More spans mostly pass where fewer do; where they do not, a net with fewer control points can
    /// be missed.
    ///
    /// # Parameters
    /// - `fit`: the net of a space, with its deviation; none where it is not regular. The same net in every call.
    ///
    /// # Errors
    /// [`NetSearchError::NotReached`] where no net lies within the tolerance, [`NetSearchError::NotOrdered`] where none
    /// within it is ordered, [`NetSearchError::NotOrderedAtSides`] where only one with fewer spans is than the search
    /// stands at, [`NetSearchError::Failed`] with the first error of `fit`. The search then stands where it stood.
    ///
    /// # Cost
    /// A fit and the order of its net per net tried: one where the first passes. Otherwise about ten for the first two
    /// steps and up to two per count along u in the third, most of them no larger than the net found. An error costs
    /// the largest net, and where none is ordered one net per count below the start until one is.
    pub fn settled<E>(
        &mut self,
        mut fit: impl FnMut(NetSpace) -> Result<Option<FreeformBase>, E>,
    ) -> Result<FreeformBase, NetSearchError<E>> {
        let degree = self.wish.degree;
        let start = self.spans;
        let (first, most) = self.levels();
        let mut nearest = None;
        let mut nearest_ordered = None;
        let mut net = |spans| {
            let base = fit(NetSpace { degree, spans }).map_err(NetSearchError::Failed)?;
            if let Some(base) = &base {
                nearest = Some(nearer(nearest, base.deviation));
                if is_ordered(base) {
                    nearest_ordered = Some(nearer(nearest_ordered, base.deviation));
                }
            }
            Ok(base)
        };

        // Lines that no count meets are hardly met by a net: the largest decides at once.
        let grown = |level: usize| if self.lines_met { doubled(level) } else { most };
        let within = passing_count(first, most, grown, |level| {
            let base = net(self.together(level))?;
            Ok(base.filter(|base| self.is_near(base)).map(|base| (level, base)))
        })?;
        let Some((level, base)) = within else {
            return Err(NetSearchError::NotReached { deviation: nearest });
        };

        let mut best = (self.together(level), base);
        if !self.passes(&best.1) {
            let ordered = passing_count(level, most, doubled, |level| {
                let spans = self.together(level);
                Ok(net(spans)?.filter(|base| self.passes(base)).map(|base| (spans, base)))
            })?;
            let Some(found) = ordered else {
                // Fewer spans than the start may be ordered: how near they come is what a wish can have.
                for level in (1..first).rev() {
                    let ordered = net(self.together(level))?.filter(is_ordered);
                    match ordered.map(|base| self.is_near(&base)) {
                        Some(true) => return Err(NetSearchError::NotOrderedAtSides),
                        Some(false) => break,
                        None => {}
                    }
                }
                return Err(NetSearchError::NotOrdered {
                    deviation: nearest_ordered,
                });
            };
            best = found;
        }

        let [p, q] = degree;
        for u in start[0]..=self.wish.most[0] {
            // Of nets with as many control points the one with fewer spans along u counts as smaller.
            let allowed = self.points(best.0) - usize::from(u >= best.0[0]);
            let top = (allowed / (u + p)).saturating_sub(q).min(self.wish.most[1]);
            if top < start[1] {
                break;
            }
            // Whether a span ends at a bend of the Surface matters as much as how many there are, so a count that
            // fails says little about its neighbour.
            for v in [top, top - 1] {
                if v < start[1] {
                    continue;
                }
                let Some(base) = net([u, v])?.filter(|base| self.passes(base)) else {
                    continue;
                };
                let fewer = passing_count(start[1], v, doubled, |v| {
                    let base = net([u, v])?;
                    Ok(base.filter(|base| self.passes(base)).map(|base| ([u, v], base)))
                })?;
                best = fewer.unwrap_or(([u, v], base));
                break;
            }
        }
        self.spans = best.0;
        Ok(best.1)
    }

    /// The first and the last level of nets whose two counts grow together ([`NetSearch::together`]): the larger count
    /// the search stands at, and the level at which both directions have the most spans.
    fn levels(&self) -> (usize, usize) {
        let first = self.spans[0].max(self.spans[1]);
        let most = [0, 1].map(|d| (self.wish.most[d] * first).div_ceil(self.spans[d]));
        (first, most[0].max(most[1]))
    }

    /// The counts in the proportion of those the search stands at, rounded up, whose larger one is `level` as far as
    /// the fewest and the most spans allow.
    fn together(&self, level: usize) -> [usize; 2] {
        let (first, _) = self.levels();
        [0, 1].map(|d| {
            (self.spans[d] * level)
                .div_ceil(first)
                .clamp(self.wish.least[d], self.wish.most[d])
        })
    }

    /// The number of control points of a net with these spans.
    fn points(&self, spans: [usize; 2]) -> usize {
        (spans[0] + self.wish.degree[0]) * (spans[1] + self.wish.degree[1])
    }

    /// Whether a net lies within the tolerance of its Surface.
    fn is_near(&self, base: &FreeformBase) -> bool {
        compare_with_tolerance(base.deviation, self.wish.tolerance, LINEAR_RESOLUTION) != Comparison::Greater
    }

    /// Whether a net lies within the tolerance with its rows ordered.
    fn passes(&self, base: &FreeformBase) -> bool {
        self.is_near(base) && is_ordered(base)
    }
}

/// Whether the rows of a net are ordered in both directions.
fn is_ordered(base: &FreeformBase) -> bool {
    let axes = [ParameterAxis::U, ParameterAxis::V];
    axes.iter().all(|&axis| base.surface.net_order(axis).is_ordered())
}

/// The smaller of the distance of the nearest net so far and that of another.
fn nearer(so_far: Option<f64>, deviation: f64) -> f64 {
    so_far.map_or(deviation, |least| {
        smaller_exact(
            least,
            deviation,
            "distances of nets from one Surface, the smallest of which is reported",
        )
    })
}

/// Twice as many, how the counts of a search grow.
fn doubled(count: usize) -> usize {
    2 * count
}

#[cfg(test)]
mod tests {
    use std::convert::Infallible;
    use std::f64::consts::FRAC_PI_2;

    use pm_geometry::{Cylinder, Frame, Frame2, KnotVector, NurbsSurface, Surface, SurfaceEval};
    use pm_numerics::{Box2, Vec2};

    use super::*;
    use crate::freeform::FreeformFitError;

    /// A Surface over a rectangle of its parameters, as a net sees it.
    struct Patch {
        surface: Surface,
        bounds: Box2,
    }

    impl Patch {
        /// A quarter turn of radius 10 along u, 20 high along v.
        fn quarter() -> Patch {
            Patch {
                surface: Surface::Cylinder(Cylinder::new(Frame::WORLD, 10.0)),
                bounds: Box2::new(Vec2::ZERO, Vec2::new(FRAC_PI_2, 20.0)),
            }
        }

        /// A strip straight along u whose lines along v are one span of degree 5 with control points that rise to a
        /// kink and run on straight.
        fn kinked() -> Patch {
            let row = [
                (0.0, 0.0),
                (1.6, 0.45),
                (3.15, 0.88),
                (4.91, 0.0),
                (6.57, 0.01),
                (8.21, 0.0),
            ];
            let knots = |degree| std::sync::Arc::new(KnotVector::clamped_uniform(degree, 1).expect("one span"));
            let points = [0.0, 30.0]
                .iter()
                .flat_map(|&x| row.map(|(y, z)| Vec3::new(x, y, z)))
                .collect();
            let net = NurbsSurface::new(knots(1), knots(5), points, Vec::new()).expect("a regular strip");
            Patch {
                surface: Surface::Nurbs(std::sync::Arc::new(net)),
                bounds: Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)),
            }
        }

        /// A strip 300 long along u and 5 wide along v that ripples by 0.014 along both: along u as the polynomial of
        /// degree 5 whose control points swing the farthest for its size, 21 times as far as itself.
        fn rippled() -> Patch {
            let knots = |degree| std::sync::Arc::new(KnotVector::clamped_uniform(degree, 1).expect("one span"));
            let along = [-1.0, 9.0, -21.0, 21.0, -9.0, 1.0];
            let across = [0.0, 0.05, -0.05, 0.0];
            let points = (0..6)
                .flat_map(|i| (0..4).map(move |j| (i, j)))
                .map(|(i, j)| Vec3::new(60.0 * i as f64, 5.0 / 3.0 * j as f64, along[i] * across[j]))
                .collect();
            let net = NurbsSurface::new(knots(5), knots(3), points, Vec::new()).expect("a regular strip");
            Patch {
                surface: Surface::Nurbs(std::sync::Arc::new(net)),
                bounds: Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)),
            }
        }

        fn grid<E>(&self, ss: &[f64], ts: &[f64]) -> Result<Vec<Vec3>, E> {
            let size = self.bounds.max - self.bounds.min;
            let at = |s: f64, t: f64| self.bounds.min + Vec2::new(size.x * s, size.y * t);
            let places = ss.iter().flat_map(|&s| ts.iter().map(move |&t| at(s, t)));
            Ok(places.map(|uv| self.surface.eval(uv.x, uv.y)).collect())
        }

        fn fit(&self, space: NetSpace) -> Result<Option<FreeformBase>, FreeformFitError> {
            let frame = Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y);
            FreeformBase::in_box(&self.surface, frame, self.bounds, space, 0.0).map(Some)
        }

        fn search(&self, wish: NetWish) -> NetSearch {
            let Ok(search) = NetSearch::new(|ss, ts| self.grid::<Infallible>(ss, ts), wish);
            search
        }

        fn settled(&self, search: &mut NetSearch) -> Result<FreeformBase, NetSearchError<FreeformFitError>> {
            search.settled(|space| self.fit(space))
        }
    }

    fn wish(tolerance: f64) -> NetWish {
        NetWish {
            degree: [5, 5],
            least: [1, 1],
            most: [20, 20],
            tolerance,
            held: [false; 4],
            side_tolerance: 1e-6,
        }
    }

    #[test]
    fn the_net_found_lies_within_the_tolerance_and_with_a_span_less_it_does_not() {
        let patch = Patch::quarter();
        let mut search = patch.search(wish(1e-5));
        let base = patch.settled(&mut search).expect("a net");
        let [u, v] = search.space().spans;
        assert!(u > 1 && v == 1, "round along u, straight along v: {u} x {v}");
        assert!(base.deviation <= 1e-5 + LINEAR_RESOLUTION, "{}", base.deviation);
        assert!(
            [ParameterAxis::U, ParameterAxis::V]
                .iter()
                .all(|&d| base.surface.net_order(d).is_ordered())
        );
        let fewer = NetSpace {
            degree: [5, 5],
            spans: [u - 1, v],
        };
        let missed = patch.fit(fewer).expect("a fit").expect("a regular net");
        assert!(missed.deviation > 1e-5 + LINEAR_RESOLUTION, "{}", missed.deviation);
    }

    #[test]
    fn a_net_that_one_span_meets_takes_more_where_its_rows_are_not_ordered() {
        let patch = Patch::kinked();
        let one = patch.fit(
            patch
                .search(NetWish {
                    most: [1, 1],
                    ..wish(0.01)
                })
                .space(),
        );
        let one = one.expect("a fit").expect("a regular net");
        assert!(one.deviation < 1e-9 && !one.surface.net_order(ParameterAxis::V).is_ordered());
        let mut search = patch.search(wish(0.01));
        let base = patch.settled(&mut search).expect("a net");
        let [u, v] = search.space().spans;
        assert!(u == 1 && v > 1 && v < 6, "{u} x {v}");
        assert!(base.surface.net_order(ParameterAxis::V).is_ordered());
    }

    #[test]
    fn rows_that_only_spans_along_the_other_direction_order_get_them_there() {
        let patch = Patch::rippled();
        let passes = |spans| {
            let space = NetSpace { degree: [5, 5], spans };
            let base = patch.fit(space).expect("a fit").expect("a regular net");
            let is_ordered = |d| base.surface.net_order(d).is_ordered();
            base.deviation <= 0.05 && is_ordered(ParameterAxis::U) && is_ordered(ParameterAxis::V)
        };
        assert!(
            (1..=20).all(|v| !passes([1, v])),
            "spans along v alone do not order the rows along v"
        );
        let mut search = patch.search(wish(0.05));
        assert_eq!(search.space().spans, [1, 1], "each direction alone needs one span");
        patch.settled(&mut search).expect("a net");
        let [u, v] = search.space().spans;
        assert!(passes([u, v]) && u > 1, "{u} x {v}");
        // No pair of counts gives a net with fewer control points that passes.
        let points = |u: usize, v: usize| (u + 5) * (v + 5);
        for a in 1..=20 {
            for b in (1..=20).filter(|&b| points(a, b) < points(u, v)) {
                assert!(
                    !passes([a, b]),
                    "{a} x {b} passes with fewer control points than {u} x {v}"
                );
            }
        }
    }

    #[test]
    fn a_looser_tolerance_never_takes_more_control_points() {
        for patch in [Patch::quarter(), Patch::rippled(), Patch::kinked()] {
            let mut fewest = usize::MAX;
            for tolerance in [1e-5, 1e-4, 1e-3, 1e-2, 1e-1] {
                let base = patch.settled(&mut patch.search(wish(tolerance))).expect("a net");
                let points = base.surface.u_knots().count() * base.surface.v_knots().count();
                assert!(points <= fewest, "{points} at {tolerance}, {fewest} at a tenth of it");
                fewest = points;
            }
        }
    }

    #[test]
    fn without_an_ordered_net_within_the_tolerance_the_search_says_how_near_an_ordered_one_comes() {
        let patch = Patch::kinked();
        let none = patch.settled(&mut patch.search(NetWish {
            most: [1, 1],
            ..wish(0.01)
        }));
        assert_eq!(
            none.expect_err("one net, not ordered"),
            NetSearchError::NotOrdered { deviation: None }
        );
        // Nets of up to two spans along u that are ordered and too far off, denser ones out of order and near.
        let ordered = Patch::quarter();
        let fit = |space: NetSpace| {
            let is_dense = space.spans[0] > 2;
            let from = if is_dense { &patch } else { &ordered };
            let one = NetSpace { spans: [1, 1], ..space };
            Ok::<_, FreeformFitError>(from.fit(one)?.map(|base| FreeformBase {
                deviation: if is_dense { 1e-9 } else { 0.5 / space.spans[0] as f64 },
                ..base
            }))
        };
        for least in [1, 4] {
            // From four on the search meets no ordered net on its way and looks for one below its start.
            let mut search = patch.search(wish(0.01));
            search.raise(0, least);
            let missed = search.settled(fit).expect_err("no net is both");
            assert_eq!(
                missed,
                NetSearchError::NotOrdered { deviation: Some(0.25) },
                "from {least}"
            );
            assert_eq!(search.space().spans[0], least, "the search stays where it stood");
        }
    }

    #[test]
    fn a_net_ordered_and_near_below_the_start_is_told_apart_from_a_tolerance_that_is_too_fine() {
        // One span meets the tolerance in order, every denser net is near and out of order.
        let (kinked, quarter) = (Patch::kinked(), Patch::quarter());
        let fit = |space: NetSpace| {
            let from = if space.spans[0] > 1 { &kinked } else { &quarter };
            let one = NetSpace { spans: [1, 1], ..space };
            Ok::<_, FreeformFitError>(from.fit(one)?.map(|base| FreeformBase {
                deviation: 1e-9,
                ..base
            }))
        };
        let mut search = kinked.search(wish(0.01));
        search.raise(0, 4);
        let missed = search.settled(fit).expect_err("no net from four spans on is ordered");
        assert_eq!(missed, NetSearchError::NotOrderedAtSides);
    }

    #[test]
    fn a_tolerance_that_the_most_spans_miss_is_not_reached() {
        let patch = Patch::quarter();
        let mut search = patch.search(NetWish {
            most: [2, 2],
            ..wish(1e-6)
        });
        let missed = patch.settled(&mut search).expect_err("two spans are too few");
        assert!(
            matches!(missed, NetSearchError::NotReached { deviation: Some(d) } if d > 1e-6),
            "{missed:?}"
        );
        assert_eq!(search.space().spans, [2, 1], "the search stays where it stood");
    }

    #[test]
    fn a_net_that_is_not_regular_asks_for_more_spans_and_an_error_ends_the_search() {
        let patch = Patch::quarter();
        let mut search = patch.search(wish(0.1));
        let found = search.settled(|space| if space.spans[0] < 3 { Ok(None) } else { patch.fit(space) });
        assert!(found.is_ok());
        assert_eq!(search.space().spans, [3, 1]);
        let none = patch
            .search(NetWish {
                most: [1, 1],
                ..wish(0.1)
            })
            .settled(|_| Ok::<_, ()>(None));
        assert_eq!(
            none.expect_err("no net"),
            NetSearchError::NotReached { deviation: None }
        );
        let failed = patch.search(wish(0.1)).settled(|_| Err("lost"));
        assert_eq!(failed.expect_err("no fit"), NetSearchError::Failed("lost"));
    }

    #[test]
    fn a_held_side_takes_the_spans_its_own_tolerance_needs() {
        let patch = Patch::quarter();
        let free = patch.search(wish(0.01)).space().spans;
        // The arcs are the sides 0 and 2, the straight lines 1 and 3.
        let arcs = patch.search(NetWish {
            held: [true, false, false, false],
            ..wish(0.01)
        });
        assert!(arcs.sides_met(0) && arcs.space().spans[0] > free[0], "{arcs:?}");
        let straight = patch.search(NetWish {
            held: [false, true, false, true],
            ..wish(0.01)
        });
        assert!(straight.sides_met(1));
        assert_eq!(straight.space().spans, free);
        let few = patch.search(NetWish {
            held: [true; 4],
            most: [1, 1],
            ..wish(0.01)
        });
        assert_eq!([0, 1].map(|d| few.sides_met(d)), [false, true]);
    }

    #[test]
    fn a_count_is_raised_from_outside_and_never_lowered() {
        let patch = Patch::quarter();
        let mut search = patch.search(NetWish {
            least: [2, 3],
            ..wish(0.01)
        });
        assert_eq!(search.space().spans, [2, 3]);
        search.raise(0, 7);
        search.raise(1, 1);
        assert_eq!(search.space().spans, [7, 3]);
        let base = patch.settled(&mut search).expect("a net");
        assert_eq!(
            (search.space().spans, base.surface.u_knots().intervals().count()),
            ([7, 3], 7)
        );
    }
}
