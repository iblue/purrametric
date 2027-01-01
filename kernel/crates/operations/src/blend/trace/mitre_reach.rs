//! How far two blends reach beyond the Vertex at which both their chains end, for their mitre to begin there.

use super::*;

/// How much longer the way beyond the Vertex becomes with each search for the place where a mitre begins
/// ([`MitredEnd::crossing`]): twice as long. The first search covers what the sheets reach anyway, and a way that is
/// found is at most twice as long as it has to be.
const SEARCH_GROWTH: f64 = 2.0;

/// How far beyond the place where a mitre begins a sheet has to go on, in widths of the strip: a quarter of one. The
/// mitre begins where the contact curves cross and runs from there back towards the Vertex, so that the sheet needs no
/// more than room around that place, for the intersection of both sheets to be followed through it. A sheet that
/// reaches two widths beyond the Vertex ([`BLEND_EXTENSION_LIMIT`]) has that room where two straight Edges turn by up
/// to 120°.
const ROOM_AT_START: f64 = 0.25;

/// The end of a chain whose blend meets that of another chain in a mitre at the Vertex there.
///
/// Invariant: `blend` is the blend of `edge`, whose chain ends at its end `end`, at a Vertex; `width` is that of the
/// widest strip there. Established by the caller of [`crossing_beyond`].
#[derive(Clone, Copy)]
pub(super) struct MitredEnd<'a> {
    pub(super) edge: EdgeRef<'a>,
    /// 0 at t0, 1 at t1.
    pub(super) end: usize,
    pub(super) blend: &'a EdgeBlended,
    pub(super) width: f64,
    /// What this pass keeps along the Edges: it says what the band rests on beyond the Edge.
    pub(super) along: &'a Continuations,
}

/// Where the contact curves of two blends whose chains end at one Vertex cross on a support they share: there their
/// mitre begins ([`crossing_beyond`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum MitreStart {
    /// Before the Vertex on both Edges, or nowhere because the two chains continue each other there or have no contact
    /// curves on a common support. Neither sheet has to reach beyond the Vertex for it.
    Within,
    /// Beyond the Vertex on one Edge at least: how far beyond it on each, in the parameter of the Edge, zero where it
    /// lies before it.
    Beyond([f64; 2]),
    /// Nowhere: the contact curves run past each other on this support as far as it goes. The strips of both blends
    /// take all of it between them (the neck between two columns that run into each other, less wide than the strips),
    /// and the bands cut each other below it.
    Nowhere(FaceId),
    /// Beyond the Vertex, if anywhere: the blends end, or a contact curve cannot be fitted, before they have crossed.
    Unseen,
}

impl MitreStart {
    /// What two supports that both blends share say together: the place farthest beyond the Vertex on each Edge, and
    /// one support on which the contact curves cross answers the question for the others.
    fn with(self, other: Self) -> Self {
        match (self, other) {
            (MitreStart::Beyond(a), MitreStart::Beyond(b)) => MitreStart::Beyond([0, 1].map(|n| {
                larger_exact(
                    a[n],
                    b[n],
                    "ways beyond the Vertex, the longest of which the sheet needs; a tie changes nothing",
                )
            })),
            (found @ MitreStart::Beyond(_), _) | (_, found @ MitreStart::Beyond(_)) => found,
            (none @ MitreStart::Nowhere(_), _) | (_, none @ MitreStart::Nowhere(_)) => none,
            (MitreStart::Unseen, _) | (_, MitreStart::Unseen) => MitreStart::Unseen,
            (MitreStart::Within, MitreStart::Within) => MitreStart::Within,
        }
    }
}

/// A contact curve about the end of a chain.
struct ContactAbout {
    curve: ContactCurve,
    range: (f64, f64),
    /// How it ends beyond the Vertex.
    far: FarSide,
}

/// How a contact curve that is followed beyond the end of its chain ends there.
#[derive(Clone, Copy, PartialEq, Eq)]
enum FarSide {
    /// As far beyond it as was asked for.
    Asked,
    /// At the other end of the Edge, around the closed curve it lies on: there is no more of it.
    Around,
    /// Where the blend has no cross sections any more.
    Ended,
}

impl MitredEnd<'_> {
    /// The parameter of the Edge at the end, and the sign of its change on the way out of the chain.
    fn outwards(&self) -> (f64, f64) {
        if self.end == 0 {
            (self.edge.t0(), -1.0)
        } else {
            (self.edge.t1(), 1.0)
        }
    }

    /// The place `length` before the end, a length, held on the part of the Edge over which the blend holds.
    fn before(&self, length: f64) -> f64 {
        let (t, sign) = self.outwards();
        let (lo, hi) = self.blend.holds(self.edge);
        clamp_exact(
            t - sign * self.edge.curve().parameter_reach(t, length),
            lo,
            hi,
            "a place before the end, held on the part of the Edge that the blend holds",
        )
    }

    /// How far beyond the end the place `u` lies, in the parameter of the Edge; negative before the end.
    fn beyond(&self, u: f64) -> f64 {
        let (t, sign) = self.outwards();
        (u - t) * sign
    }

    /// Whether `sheet`, the piece of the blend with the end, goes on far enough for a mitre that begins `way` beyond
    /// the end, in the parameter of the Edge: up to there and [`ROOM_AT_START`] farther.
    pub(super) fn is_held_by(&self, sheet: &TracedPiece, way: f64) -> bool {
        let end = [sheet.range.0, sheet.range.1][self.end];
        let room = self
            .edge
            .curve()
            .parameter_reach(self.outwards().0, ROOM_AT_START * self.width);
        compare_exact(
            self.beyond(end),
            way + room,
            "the end of a sheet against the place up to which it has to go, which includes room: at a tie it does",
        ) != Ordering::Less
    }

    /// The contact point of `side` at the end, and the direction in which the Edge leaves the chain there. None where
    /// that side has no contact curve (a pole, an apex), the blend no cross section there or the Edge no direction.
    ///
    /// # Cost
    /// One cross section.
    fn leaves(&self, side: SupportSide) -> Option<(Vec3, Vec3)> {
        let blended = &self.blend.blended;
        if self.blend.apex.is_some_and(|a| a.side == side) || blended.touch(side).and_then(Touch::point).is_some() {
            return None;
        }
        let (t, inwards) = self.edge.leaving_end(self.end == 1);
        Some((blended.contact_at(side, t).ok()?, -inwards.normalized()?))
    }

    /// The contact curve of `side` from `back` before the end to `beyond` past it, both as lengths along it; before the
    /// end not beyond the other end of the Edge. None where the blend ends before that part, or no curve can be fitted.
    ///
    /// # Preconditions
    /// The side has a contact curve ([`MitredEnd::leaves`]).
    ///
    /// # Cost
    /// The blend over that range, and the fit of one contact curve.
    fn contact(&self, side: SupportSide, (back, beyond): (f64, f64)) -> Option<ContactAbout> {
        let (curve, (t, sign)) = (self.edge.curve(), self.outwards());
        let (t0, t1) = (self.edge.t0(), self.edge.t1());
        let blended = &self.blend.blended;
        let asked = contact_reach(blended, curve, t, sign, beyond);
        let free = curve.period().map(|period| rest_of_period(t0, t1, period));
        let (past, mut far) = match free {
            Some(free) if compare_parameters(asked, free) != Comparison::Less => (free, FarSide::Around),
            Some(_) | None => (asked, FarSide::Asked),
        };
        let before = self.before(back);
        let range = if self.end == 0 {
            (t - past, before)
        } else {
            (before, t + past)
        };
        let window = sheet_window(curve, (t0, t1), range, self.width);
        let blended = self.along.extended(blended, window);
        let limits = blended.ends_within(range);
        if limits[self.end].is_some() {
            far = FarSide::Ended;
        }
        let range = part_between(
            limits[0].map_or(range.0, |(_, u)| u),
            limits[1].map_or(range.1, |(_, u)| u),
        )?;
        Some(ContactAbout {
            curve: blended.contact(side, range.0, range.1).ok()?,
            range,
            far,
        })
    }

    /// How far before the end the place is sought where the contact curve of `side` crosses that of the side
    /// `other_side` of `other`, as a length on each of them ([`sought_from`]). None where no mitre of theirs begins
    /// beyond the Vertex: also where one of them is no curve.
    ///
    /// # Cost
    /// Two cross sections.
    fn sought(&self, side: SupportSide, (other, other_side): (&MitredEnd<'_>, SupportSide)) -> Option<[f64; 2]> {
        let (from, from_other) = (self.leaves(side)?, other.leaves(other_side)?);
        let width = larger_exact(self.width, other.width, "the wider strip; a tie changes nothing");
        sought_from([from, from_other], width)
    }

    /// Where the contact curve `own` of this end first crosses `others`, that of `other` on the same support, each over
    /// its range: how far beyond the Vertex on each Edge, in its parameter, zero for a place before it. None where they
    /// do not cross.
    ///
    /// # Errors
    /// That of the intersection of both curves.
    ///
    /// # Cost
    /// The intersection of two contact curves.
    fn meets(
        &self,
        (own, range): (&ContactCurve, (f64, f64)),
        other: &MitredEnd<'_>,
        (others, other_range): (&ContactCurve, (f64, f64)),
    ) -> Result<Option<[f64; 2]>, IntersectionError> {
        let tol = larger_tolerance(own.tolerance(), others.tolerance());
        let met = own
            .curve
            .intersect_curve(&others.curve, range.0, range.1, other_range.0, other_range.1, tol)?;
        let first = met.points.iter().min_by(|p, q| {
            compare_exact(
                self.beyond(p.t),
                self.beyond(q.t),
                "crossings along one contact curve, the first of which begins the mitre; at a tie one place",
            )
        });
        Ok(first.map(|p| {
            [self.beyond(p.t), other.beyond(p.s)].map(|way| {
                larger_exact(
                    way,
                    0.0,
                    "a way beyond the Vertex, none for a place before it; a tie changes nothing",
                )
            })
        }))
    }

    /// The contact curve of `side` on `sheet`, the piece of the blend with the end, from `back` before the end to where
    /// the sheet ends beyond it. None where the piece ends before that part or has no contact curve on that side.
    fn on_sheet<'s>(
        &self,
        sheet: &'s TracedPiece,
        side: SupportSide,
        back: f64,
    ) -> Option<(&'s ContactCurve, (f64, f64))> {
        let before = self.before(back);
        let range = if self.end == 0 {
            part_between(sheet.range.0, before)
        } else {
            part_between(before, sheet.range.1)
        };
        Some((sheet.contacts[side.index()].as_ref()?, range?))
    }

    /// Where the contact curve of `side` crosses that of the side `other_side` of `other`, both on `support`, as
    /// [`crossing_beyond`] says.
    ///
    /// # Cost
    /// That of [`crossing_beyond`] for one support.
    fn crossing(
        &self,
        side: SupportSide,
        (other, other_side): (&MitredEnd<'_>, SupportSide),
        support: FaceId,
        first: f64,
        longest: &impl Fn() -> f64,
    ) -> MitreStart {
        let Some(back) = self.sought(side, (other, other_side)) else {
            return MitreStart::Within;
        };
        let mut length = first;
        loop {
            let (Some(a), Some(b)) = (
                self.contact(side, (back[0], length)),
                other.contact(other_side, (back[1], length)),
            ) else {
                return MitreStart::Unseen;
            };
            match self.meets((&a.curve, a.range), other, (&b.curve, b.range)) {
                Ok(Some(ways)) => return MitreStart::Beyond(ways),
                Ok(None) => {}
                Err(_) => return MitreStart::Unseen,
            }
            let searched = compare_exact(
                length,
                longest(),
                "a length searched against the longest there is: at a tie nothing is left to search",
            ) != Ordering::Less;
            match (a.far, b.far) {
                (FarSide::Asked, _) | (_, FarSide::Asked) if !searched => length *= SEARCH_GROWTH,
                (FarSide::Ended, _) | (_, FarSide::Ended) => return MitreStart::Unseen,
                (FarSide::Asked | FarSide::Around, FarSide::Asked | FarSide::Around) => {
                    return MitreStart::Nowhere(support);
                }
            }
        }
    }
}

/// How far before the Vertex the crossing of the two contact curves is sought on each of them, as a length, told by the
/// lines along which their contact points leave it: from one width before the place where the lines cross. None where
/// they cross before the Vertex on both, which needs no length beyond it, and where they go on along each other and
/// cross nowhere: the chains continue each other there.
///
/// # Cost
/// O(1).
fn sought_from([(p, along), (q, other)]: [(Vec3, Vec3); 2], width: f64) -> Option<[f64; 2]> {
    if along.is_parallel_within(other, width, LINEAR_RESOLUTION) {
        // Two Edges that leave the Vertex along each other, the outline turns back on itself: the contact curves cross
        // where the Edges bend apart, if they do.
        return along
            .is_same_direction_within(other, width, LINEAR_RESOLUTION)
            .then_some([width; 2]);
    }
    let (s, t) = Vec3::nearest_on_lines(p, along, q, other);
    let beyond = [s, t].map(|way| classify(way, LINEAR_RESOLUTION));
    beyond.contains(&Comparison::Greater).then(|| {
        [s, t].map(|way| {
            larger_exact(
                width - way,
                0.0,
                "a way back from the Vertex, none where the search begins there; a tie changes nothing",
            )
        })
    })
}

/// The part of a blend between two places on its Edge, if there is one: a blend that ends at the Vertex of its chain
/// leaves none beyond it.
fn part_between(from: f64, to: f64) -> Option<(f64, f64)> {
    match compare_parameters(from, to) {
        Comparison::Less => Some((from, to)),
        Comparison::Within | Comparison::Greater => None,
    }
}

/// The supports that two blends share, each with its side of both.
fn common_supports([a, b]: [&EdgeBlended; 2]) -> impl Iterator<Item = (SupportSide, SupportSide, FaceId)> {
    const SIDES: [SupportSide; 2] = [SupportSide::Left, SupportSide::Right];
    let supports = [a.supports, b.supports];
    [(0, 0), (0, 1), (1, 0), (1, 1)]
        .into_iter()
        .filter(move |&(i, j)| supports[0][i] == supports[1][j])
        .map(move |(i, j)| (SIDES[i], SIDES[j], supports[0][i]))
}

/// What [`crossing_beyond`] finds, as far as `sheets` tell it, the pieces of both blends with these ends as they are
/// traced: their contact curves cross, or no mitre of theirs begins beyond the Vertex. None where the contact curves
/// have to be followed farther than the sheets go.
///
/// # Cost
/// O(1) where the contact curves cross before the Vertex, otherwise one intersection of two contact curves per support
/// they share. Nothing is fitted.
pub(super) fn crossing_on_sheets([a, b]: [MitredEnd<'_>; 2], sheets: [&TracedPiece; 2]) -> Option<MitreStart> {
    let mut start = Some(MitreStart::Within);
    for (side, other_side, _) in common_supports([a.blend, b.blend]) {
        let Some(back) = a.sought(side, (&b, other_side)) else {
            continue;
        };
        let on_sheets = a
            .on_sheet(sheets[0], side, back[0])
            .zip(b.on_sheet(sheets[1], other_side, back[1]));
        let ways = on_sheets.and_then(|(own, others)| a.meets(own, &b, others).ok().flatten());
        start = match (start, ways) {
            (Some(before), Some(ways)) => Some(before.with(MitreStart::Beyond(ways))),
            (None, Some(ways)) => Some(MitreStart::Beyond(ways)),
            // One support on which they cross answers for this one.
            (Some(found @ MitreStart::Beyond(_)), None) => Some(found),
            (_, None) => None,
        };
    }
    start
}

/// Where the contact curves of two blends whose chains end at one Vertex cross on a support they share. Both sheets
/// have to reach that place, for their mitre begins there.
///
/// Where the outline of the support turns back at the Vertex (the tip of a notch, the neck between two columns that run
/// into each other), each contact curve goes on past the Vertex, inside the support, and they cross beyond it on both
/// Edges: w · tan(τ / 2) beyond it for two straight Edges whose outline turns by τ and two strips of the width w, 2.1
/// widths at a notch that opens by 50°, 5.7 at one that opens by 20°. On Edges that bend towards the inside of the
/// support it lies farther still. No tangent plane at the Vertex tells it, so both contact curves are followed: over
/// `first` beyond the Vertex, then over a way that grows by [`SEARCH_GROWTH`], up to `longest`.
///
/// # Parameters
/// - `first`, `longest`: lengths beyond the Vertex, the second asked for only where the first does not suffice.
///
/// # Cost
/// O(1) where the contact curves cross before the Vertex. Otherwise per search the fits of two contact curves and one
/// intersection of them, a search more for every doubling of `first` until the way is long enough. Where the sheets
/// exist, [`crossing_on_sheets`] tells it for less.
pub(super) fn crossing_beyond([a, b]: [MitredEnd<'_>; 2], first: f64, longest: impl Fn() -> f64) -> MitreStart {
    common_supports([a.blend, b.blend]).fold(MitreStart::Within, |start, (side, other_side, support)| {
        start.with(a.crossing(side, (&b, other_side), support, first, &longest))
    })
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;
    use std::sync::Arc;

    use pm_geometry::{BallCurve, BallSize, BlendSection, Law};
    use pm_numerics::{LINEAR_RESOLUTION, Vec3, atan2, cos, sin, sqrt};
    use pm_topology::{BodyId, EdgeId, FaceId, World};

    use super::{MitreStart, MitredEnd, crossing_beyond, crossing_on_sheets, sought_from};
    use crate::blend::definition::Chain;
    use crate::blend::definition::chains_of_whole_edges as chains;
    use crate::blend::trace::{
        Bands, Continuations, EndsTried, PieceEnd, SheetReach, TracedPiece, blend_of_edge, end_widths,
    };
    use crate::blend_tests::{corner_of_two_walls, crossing_columns, end_at_its_vertices};
    use crate::boolean_tests::block;
    use crate::{BlendChainSpec, SectionCourses};

    /// What `ask` says about the ends at the vertex at `corner` of the rounds of `edges` with `radii`, each a chain of
    /// its own. The strip of a round between square faces is as wide as its radius.
    fn of_rounds<T>(
        world: &World,
        body: BodyId,
        (edges, radii): ([EdgeId; 2], [f64; 2]),
        corner: Vec3,
        ask: impl FnOnce(&[Chain], [MitredEnd<'_>; 2]) -> T,
    ) -> T {
        let sections = radii.map(|radius| BlendSection::circular(Law::Constant(radius)));
        of_blends(world, body, (edges, sections, radii[0].max(radii[1])), corner, ask)
    }

    /// What `ask` says about the ends at the vertex at `corner` of the blends of `edges` with `sections`, each a chain
    /// of its own, whose widest strip there is `width` wide.
    fn of_blends<T>(
        world: &World,
        body: BodyId,
        (edges, sections, width): ([EdgeId; 2], [BlendSection; 2], f64),
        corner: Vec3,
        ask: impl FnOnce(&[Chain], [MitredEnd<'_>; 2]) -> T,
    ) -> T {
        let sections = sections.map(Arc::new);
        let specs = [0, 1].map(|n| BlendChainSpec {
            edges: vec![edges[n]],
            section: Arc::clone(&sections[n]),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        });
        let found = chains(world, body, &specs, (|_| false, crate::blend::NARROW_KINK)).expect("both can be rounded");
        let blends = [0, 1].map(|n| {
            let chain = found
                .iter()
                .find(|c| c.edges.contains(&edges[n]))
                .expect("a chain per edge");
            blend_of_edge(world, edges[n], chain, &Continuations::new()).expect("the blend of the edge")
        });
        let along = Continuations::new();
        let ends = [0, 1].map(|n| {
            let edge = world.edge(edges[n]);
            let at_end = edge.end().is_some_and(|v| v.point().dist(corner) < LINEAR_RESOLUTION);
            MitredEnd {
                edge,
                end: usize::from(at_end),
                blend: &blends[n],
                width,
                along: &along,
            }
        });
        ask(&found, ends)
    }

    /// Where the mitre of two rounds begins ([`of_rounds`]), followed over 2 widths first and up to `longest`.
    fn start_of(
        world: &World,
        body: BodyId,
        rounds: ([EdgeId; 2], [f64; 2]),
        corner: Vec3,
        longest: f64,
    ) -> MitreStart {
        of_rounds(world, body, rounds, corner, |_, ends| {
            crossing_beyond(ends, 2.0 * ends[0].width, || longest)
        })
    }

    /// What `ask` says about the ends of two rounds ([`of_rounds`]) and their sheets, which reach `reach` widths beyond
    /// the corner.
    fn of_sheets<T>(
        world: &World,
        body: BodyId,
        rounds: ([EdgeId; 2], [f64; 2]),
        (corner, reach): (Vec3, f64),
        ask: impl FnOnce([MitredEnd<'_>; 2], [&TracedPiece; 2]) -> T,
    ) -> T {
        of_rounds(world, body, rounds, corner, |chains, ends| {
            let edges = ends.map(|end| {
                let chain = chains.iter().position(|c| c.edges.contains(&end.edge.id()));
                (chain.expect("a chain per edge"), end.edge.id())
            });
            let bands = Bands {
                world,
                chains,
                edges: &edges,
                blends: &ends.map(|end| end.blend.clone()),
                ends: &ends.map(|end| {
                    [end.edge.start(), end.edge.end()].map(|v| PieceEnd::Open(v.expect("an open edge").id()))
                }),
                widths: &ends.map(|end| end_widths(world, end.edge.id(), end.blend).expect("a strip at both ends")),
                corners: &BTreeMap::new(),
                caps: &BTreeMap::new(),
                tried: &EndsTried::default(),
                along: ends[0].along,
            };
            let sheets = [0, 1].map(|i| {
                let (end, width) = (ends[i].end, ends[i].width);
                let mut reaches = [SheetReach::default(); 2];
                reaches[end] = SheetReach {
                    need: 0.0,
                    search: reach * width,
                    reach: reach * width,
                    mitre: 0.0,
                    clearance: 0.0,
                };
                let sheet = bands.piece(i, reaches, [None; 2]);
                sheet.expect("a sheet along a straight edge").0
            });
            ask(ends, [&sheets[0], &sheets[1]])
        })
    }

    #[track_caller]
    fn assert_beyond(start: MitreStart, want: [f64; 2], what: &str) {
        let MitreStart::Beyond(found) = start else {
            panic!("{what}: {start:?}, want {want:?} beyond")
        };
        for (found, want) in found.into_iter().zip(want) {
            assert!((found - want).abs() < 1e-6, "{what}: {found} beyond, {want} by hand");
        }
    }

    #[test]
    fn strips_along_straight_edges_cross_beyond_a_corner_that_turns_back_as_far_as_widths_and_opening_say() {
        // At an inner corner of the outline that opens by φ the contact line of the width a crosses that of the width b
        // at (b + a · cos φ) / sin φ beyond the corner on its own edge, for equal widths a / tan(φ / 2). Where the
        // wider strip has passed the corner before it meets the narrow one, the place lies before the corner on the
        // edge of the narrow one.
        for degrees in [10, 50, 90, 130, 170] {
            for widths in [[1.0, 1.0], [1.0, 0.7], [0.1, 1.0]] {
                let mut world = World::new();
                let (body, edges) = corner_of_two_walls(&mut world, degrees, 30.0, false);
                let opens = f64::from(degrees).to_radians();
                let beyond = |a: f64, b: f64| ((b + a * cos(opens)) / sin(opens)).max(0.0);
                let [a, b] = widths;
                assert_beyond(
                    start_of(&world, body, (edges, widths), Vec3::ZERO, 100.0),
                    [beyond(a, b), beyond(b, a)],
                    &format!("{degrees}°, widths {widths:?}"),
                );
            }
        }
    }

    #[test]
    fn the_sheets_tell_the_place_where_a_mitre_begins_as_far_as_they_go() {
        // Strips of the width 1 cross 1 / tan(φ / 2) beyond an inner corner that opens by φ: 0.47, 1 and 2.14.
        for (degrees, reach) in [(130, 2.0), (90, 2.0), (50, 2.0), (50, 2.2)] {
            let mut world = World::new();
            let (body, edges) = corner_of_two_walls(&mut world, degrees, 30.0, false);
            let half = f64::from(degrees).to_radians() / 2.0;
            let beyond = cos(half) / sin(half);
            let sheets = (Vec3::ZERO, reach);
            let start = of_sheets(&world, body, (edges, [1.0; 2]), sheets, crossing_on_sheets);
            let what = format!("{degrees}°, sheets over {reach} widths");
            if beyond < reach {
                assert_beyond(start.expect("the sheets reach the place"), [beyond; 2], &what);
            } else {
                assert_eq!(start, None, "{what}");
            }
        }
    }

    #[test]
    fn a_blend_that_ends_at_the_vertex_shows_no_start_beyond_it() {
        // The curvature round follows the curve of its edge, whose data end at the vertex.
        let section = BlendSection::Ball {
            size: BallSize::Radius(Law::Constant(1.0)),
            curve: BallCurve::Curvature { shape: 0.5, g3: false },
        };
        let mut world = World::new();
        let (body, edges) = corner_of_two_walls(&mut world, 90, 30.0, false);
        let rounds = (edges, [section.clone(), section], 1.0);
        let start = |world: &World| {
            of_blends(world, body, rounds.clone(), Vec3::ZERO, |_, ends| {
                crossing_beyond(ends, 2.0, || 100.0)
            })
        };
        assert_beyond(start(&world), [1.0; 2], "edges that go on beyond the vertex");
        for edge in edges {
            end_at_its_vertices(&mut world, edge);
        }
        assert_eq!(start(&world), MitreStart::Unseen);
    }

    #[test]
    fn a_sheet_holds_the_start_of_a_mitre_with_a_quarter_of_a_width_beyond_it() {
        let mut world = World::new();
        let (body, edges) = corner_of_two_walls(&mut world, 90, 30.0, false);
        let sheets = (Vec3::ZERO, 2.0);
        of_sheets(&world, body, (edges, [3.0; 2]), sheets, |ends, sheets| {
            for (end, sheet) in ends.into_iter().zip(sheets) {
                assert!(end.is_held_by(sheet, 0.0));
                assert!(end.is_held_by(sheet, 1.74 * 3.0));
                assert!(!end.is_held_by(sheet, 1.76 * 3.0));
            }
        });
    }

    #[test]
    fn two_strips_cross_before_a_corner_that_does_not_turn_back() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let corner = Vec3::new(0.0, 0.0, 10.0);
        let edges = [Vec3::X, Vec3::Y].map(|along| {
            let middle = corner + along * 5.0;
            let found = world
                .body(body)
                .edges()
                .find(|e| e.middle().dist(middle) < LINEAR_RESOLUTION);
            found.expect("an edge of the top").id()
        });
        assert_eq!(
            start_of(&world, body, (edges, [1.0, 2.0]), corner, 100.0),
            MitreStart::Within
        );
        // No sheet has to go beyond the corner to tell that.
        let start = of_sheets(&world, body, (edges, [1.0, 2.0]), (corner, 0.0), crossing_on_sheets);
        assert_eq!(start, Some(MitreStart::Within));
    }

    #[test]
    fn strips_that_bend_towards_each_other_cross_farther_beyond_and_nowhere_once_they_take_the_whole_neck() {
        // The contact curves on the top of two columns are circles of the radii R − r about their axes. They cross
        // while the neck of the top is wider than both strips, up to r = 1.5, on each arc as far beyond the corner as
        // the place of their crossing is turned from it about the axis.
        let (columns, apart) = ([10.0, 7.0], 14.0);
        let crossing = |[a, b]: [f64; 2]| {
            let x = (apart * apart + a * a - b * b) / (2.0 * apart);
            (x, sqrt(a * a - x * x))
        };
        let turned = |(x, y): (f64, f64)| [atan2(y, x), atan2(y, apart - x)];
        let corner = crossing(columns);
        for r in [0.5, 1.2, 1.49, 1.51, 3.0] {
            let mut world = World::new();
            let (body, arcs) = crossing_columns(&mut world, columns, apart, 10.0);
            let at = Vec3::new(corner.0, corner.1, 10.0);
            let start = start_of(&world, body, (arcs, [r; 2]), at, 100.0);
            if r < 1.5 {
                let (from, to) = (turned(corner), turned(crossing(columns.map(|radius| radius - r))));
                assert_beyond(start, [from[0] - to[0], from[1] - to[1]], &format!("r = {r}"));
            } else {
                let top = world.body(body).faces().find(|f| {
                    let shared = |edge: EdgeId| world.edge(edge).faces().any(|g| g.id() == f.id());
                    arcs.into_iter().all(shared)
                });
                let top: FaceId = top.expect("both arcs bound the top").id();
                assert_eq!(start, MitreStart::Nowhere(top), "r = {r}");
            }
        }
    }

    #[test]
    fn the_search_begins_one_width_before_the_place_where_the_lines_of_both_contacts_cross() {
        // An inner corner at the origin between walls along +y and +x: the contacts lie one width inside the material,
        // at (−1, 0) and (0, −1), leave along −y and −x, and their lines cross 1 beyond.
        let (left, below) = (Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.0, -1.0, 0.0));
        let inner = [(left, below), (below, left)];
        assert_eq!(sought_from(inner, 1.0), Some([0.0, 0.0]), "from the vertex on");
        assert_eq!(sought_from(inner, 3.0), Some([2.0, 2.0]));
        // At an outer corner the contacts lie at (1, 0) and (0, 1), and the lines cross before it on both.
        assert_eq!(sought_from([(-left, below), (-below, left)], 1.0), None);
        // Strips that go on along each other: one chain continues the other, and nothing crosses.
        assert_eq!(sought_from([(below, Vec3::X), (below, -Vec3::X)], 1.0), None);
        // An outline that turns back on itself: only the bends of the edges tell where the contacts cross.
        assert_eq!(
            sought_from([(below, Vec3::X), (-below, Vec3::X)], 1.5),
            Some([1.5, 1.5])
        );
    }

    #[test]
    fn of_two_common_supports_the_one_on_which_the_contacts_cross_answers_and_the_farther_place_counts() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
        let (face, other) = (faces[0], faces[1]);
        let near_and_far = [MitreStart::Beyond([1.0, 4.0]), MitreStart::Beyond([2.0, 3.0])];
        let in_order = [
            MitreStart::Beyond([2.0, 4.0]),
            MitreStart::Nowhere(face),
            MitreStart::Unseen,
            MitreStart::Within,
        ];
        assert_eq!(near_and_far[0].with(near_and_far[1]), in_order[0]);
        for (k, &first) in in_order.iter().enumerate() {
            for &second in &in_order[k..] {
                assert_eq!(first.with(second), first);
                assert_eq!(second.with(first), first);
            }
        }
        assert_eq!(
            MitreStart::Nowhere(face).with(MitreStart::Nowhere(other)),
            MitreStart::Nowhere(face)
        );
    }
}
