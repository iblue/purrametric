//! The seam between the evaluation of a blend surface (this crate) and the build of its data (which solves the cross
//! sections and fits them): what the build reads of the data, and the only ways its results enter the data of a
//! surface.
//!
//! The data begin as the hull of a definition ([`BlendBuild::new`]), take the limits of the run-outs and the core of
//! that build ([`BlendBuild::set_run_out`], [`BlendBuild::finished`]), and grow only from a surface they already belong
//! to ([`BlendSurface::with_chunks`]). There is no constructor of a surface from a definition and data made elsewhere,
//! so the data of one definition cannot reach a surface of another. What the build computes (the cross sections, the
//! fits, their joins) is its precondition; what is cheap to check (ranges, order, the joints of the chunks, the places
//! of the run-outs) is checked here.

use crate::SectionStop;
use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{Transform, compare_exact};

use super::{
    BlendData, BlendDefinition, BlendFits, BlendStart, BlendSurface, BlendSurfaceError, ChunkEnds, ContactError,
    PlacedValues, RunOutSection, SectionFit, SectionPoint,
};
use crate::continued::ContinuedPieces;
use crate::curve::Continuation;
use crate::domain::DomainLimit;
use crate::pieces::Pieces;

/// A blend surface while its data are built: its definition and the data so far, which hold no chunk of the fit yet.
/// What the build of the core reads ([`BlendBuild::definition`], [`BlendBuild::data`]) before there is a surface.
///
/// States, in this order: the hull ([`BlendBuild::new`]: the continuation of the edge and its arc length, no limits at
/// the run-outs, no chunk); then, for a start between run-outs, the limit at each end that runs out
/// ([`BlendBuild::set_run_out`], once per such end); then the surface ([`BlendBuild::finished`], which takes the core
/// and consumes the build). A build is never evaluated as a surface: its data hold no fit.
///
/// Invariant: the data are those of the definition: begun from it, and every value set since computed by the build of
/// that definition (the precondition of the setters). Established by [`BlendBuild::new`] and kept by the setters.
///
/// # Cost
/// The definition and the data by value, 1872 bytes on 64-bit targets (measured by
/// `the_sizes_of_a_blend_surface_and_its_parts`); the continuation is shared.
pub struct BlendBuild {
    definition: BlendDefinition,
    data: BlendData,
}

impl BlendBuild {
    /// The hull of the data of `definition`: the pieces that continue the edge beyond the ends of the data of its
    /// curve where `continuation` is given (empty otherwise), and the arc length of the edge over [t0, t1] along that
    /// course where the course of the cross section is not constant (0 otherwise); no limits at the run-outs and no
    /// chunk of the fit.
    ///
    /// # Preconditions
    /// `continuation` continues the edge of `definition`.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at t0 where the arc length of the course cannot be measured (the edge cannot be
    /// continued up to an end of [t0, t1]).
    ///
    /// # Cost
    /// For a course that is not constant the arc length of the edge, and the pieces of the continuation over [t0, t1]
    /// beyond the data of the edge; O(1) otherwise.
    pub fn new(
        definition: BlendDefinition,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<BlendBuild, BlendSurfaceError> {
        let (t0, t1) = (definition.t0, definition.t1);
        let measured = !definition.section.is_constant();
        let mut build = BlendBuild {
            definition,
            data: BlendData {
                fits: Arc::new(BlendFits::default()),
                run_outs: [None, None],
                beyond: continuation.map(|c| Arc::new(ContinuedPieces::new(c, ChunkEnds { t0, t1 }))),
                length: 0.0,
            },
        };
        if measured {
            build.data.length = super::BlendCourse::of(&build.definition, &build.data)
                .length(t0, t1)
                .map_err(|error| {
                    let failure = crate::SectionRejection::Solve { at: t0, error };
                    BlendSurfaceError::NoSection(SectionStop::unresolved(t0, failure))
                })?;
        }
        Ok(build)
    }

    /// The definition being built.
    ///
    /// # Cost
    /// O(1).
    pub fn definition(&self) -> &BlendDefinition {
        &self.definition
    }

    /// The data built so far: no chunk of the fit; the limits of the run-outs set so far.
    ///
    /// # Cost
    /// O(1).
    pub fn data(&self) -> &BlendData {
        &self.data
    }

    /// Keeps `limit` as the limit of the cross section at the end `k` of [t0, t1] (0 at t0, 1 at t1), where the
    /// supports become tangent.
    ///
    /// # Preconditions
    /// The start of the definition lies between run-outs and names end `k` as one; no limit is set there yet;
    /// `limit` lies at that end (all checked); it is the limit of the cross section of this definition there, computed
    /// from these data (the build guarantees it).
    ///
    /// # Cost
    /// A copy of 616 bytes.
    pub fn set_run_out(&mut self, k: usize, limit: RunOutSection) {
        let end = if k == 0 { self.definition.t0 } else { self.definition.t1 };
        assert!(
            matches!(self.definition.start, BlendStart::RunOuts(r) if r.touches()[k].is_some())
                && self.data.run_outs[k].is_none()
                && compare_exact(
                    limit.solution.u,
                    end,
                    "the place of a limit as computed, at the end itself"
                ) == Ordering::Equal,
            "a blend runs out once at an end its start names, got end {k} at u = {}",
            limit.solution.u
        );
        self.data.run_outs[k] = Some(limit);
    }

    /// The surface of the definition with the data built and `core` as its fit over [t0, t1]: the core is the only
    /// chunk, and the data end at each end of [t0, t1] where nobody asked beyond them
    /// ([`DomainLimit::EndOfData`]), at a run-out where the cross sections end ([`DomainLimit::NoSection`]); a closed
    /// edge has no ends. Unplaced.
    ///
    /// # Preconditions
    /// `core` lies over [t0, t1], and every end that the start of the definition names as a run-out has its limit
    /// ([`BlendBuild::set_run_out`]; both checked); `core` is the fit of the cross sections of this definition over
    /// [t0, t1], built from these data (the build guarantees it).
    ///
    /// # Cost
    /// The allocation of the list of chunks.
    pub fn finished(self, core: SectionFit) -> BlendSurface {
        let BlendBuild { definition, mut data } = self;
        assert!(
            compare_exact(core.lo, definition.t0, "the start of the core as fitted over [t0, t1]") == Ordering::Equal
                && compare_exact(core.hi, definition.t1, "the end of the core as fitted over [t0, t1]")
                    == Ordering::Equal,
            "the core of a blend lies over [{}, {}], got [{}, {}]",
            definition.t0,
            definition.t1,
            core.lo,
            core.hi
        );
        assert!(
            match definition.start {
                BlendStart::RunOuts(r) => (0..2).all(|k| r.touches()[k].is_some() == data.run_outs[k].is_some()),
                BlendStart::Edge(_) | BlendStart::Section(..) => true,
            },
            "a blend that runs out has its limit at every end its start names before it is finished"
        );
        let ends = if definition.closed {
            [None, None]
        } else {
            [0, 1].map(|k| {
                Some(if data.run_outs[k].is_some() {
                    DomainLimit::NoSection
                } else {
                    DomainLimit::EndOfData
                })
            })
        };
        data.fits = Arc::new(BlendFits {
            chunks: vec![Arc::new(core)],
            core: 0,
            ends,
        });
        BlendSurface {
            definition,
            data,
            placement: Transform::IDENTITY,
            placed: Arc::new(PlacedValues::default()),
        }
    }
}

impl BlendData {
    /// Per end of [t0, t1] (t0, then t1) the limit of the cross section where the supports become tangent there.
    ///
    /// # Cost
    /// O(1).
    pub fn run_outs(&self) -> &[Option<RunOutSection>; 2] {
        &self.run_outs
    }

    /// The arc length of the edge over [t0, t1] along its course where the course of the cross section is not
    /// constant; 0 otherwise.
    ///
    /// # Cost
    /// O(1).
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Whether the data hold a continuation of the edge beyond the ends of the data of its curve, as its creator gave
    /// one to [`BlendBuild::new`].
    ///
    /// # Cost
    /// O(1).
    pub fn continues(&self) -> bool {
        self.beyond.is_some()
    }

    /// The chunks of the fit along u (see [`BlendData`]); empty in a build before its core.
    ///
    /// # Cost
    /// O(1).
    pub fn chunks(&self) -> &[Arc<SectionFit>] {
        &self.fits.chunks
    }

    /// The index of the core among [`BlendData::chunks`].
    ///
    /// # Cost
    /// O(1).
    pub fn core(&self) -> usize {
        self.fits.core
    }

    /// Per end of the data, before (0) and beyond (1), why they end there; empty for a closed edge, whose data repeat.
    ///
    /// # Cost
    /// O(1).
    pub fn ends(&self) -> [Option<DomainLimit>; 2] {
        self.fits.ends
    }
}

impl SectionFit {
    /// The start of the range of the chunk.
    ///
    /// # Cost
    /// O(1).
    pub fn lo(&self) -> f64 {
        self.lo
    }

    /// The end of the range of the chunk.
    ///
    /// # Cost
    /// O(1).
    pub fn hi(&self) -> f64 {
        self.hi
    }

    /// Why the cross sections end at the outer side of the chunk before the end the definition fixes for it; empty
    /// where it reaches that end.
    ///
    /// # Cost
    /// O(1).
    pub fn limit(&self) -> Option<DomainLimit> {
        self.limit
    }

    /// The fit of the cross sections over the range of the chunk.
    ///
    /// # Cost
    /// O(1).
    pub fn spline(&self) -> &Pieces<SectionPoint> {
        &self.spline
    }

    /// The winding of the parameters on periodic supports per period of a closed edge; zero otherwise.
    ///
    /// # Cost
    /// O(1).
    pub fn winding(&self) -> SectionPoint {
        self.winding
    }

    /// The largest deviation of the fit from the exact cross sections, measured at the middle of every span.
    ///
    /// # Cost
    /// O(1).
    pub fn error(&self) -> f64 {
        self.error
    }

    /// Per side (left, right) the errors of the contact points the fit carries: from the exact ones at the places of
    /// all exact cross sections of the fit, and of their images from each other there and between the knots of the
    /// supports.
    ///
    /// # Cost
    /// O(1).
    pub fn contact_error(&self) -> [ContactError; 2] {
        self.contact_error
    }
}

impl BlendSurface {
    /// The definition of the surface.
    ///
    /// # Cost
    /// O(1).
    pub fn definition(&self) -> &BlendDefinition {
        &self.definition
    }

    /// The data of the surface.
    ///
    /// # Cost
    /// O(1).
    pub fn data(&self) -> &BlendData {
        &self.data
    }

    /// The fitted point of the cross section at u, in the space of the definition (see [`SectionPoint`]): the start of
    /// an exact cross section there.
    ///
    /// # Preconditions
    /// u lies within the data ([`BlendSurface::data_range`]), within the parameter resolution of its ends; any u for a
    /// closed edge.
    ///
    /// # Cost
    /// One evaluation of the fit.
    pub fn fitted_point(&self, u: f64) -> SectionPoint {
        self.fitted(u, 0)[0]
    }

    /// This surface with the data extended by chunks beyond its ends: `chunks` hold every chunk of these data in their
    /// order, and new ones before or after them, `core` the index of the core among them, `ends` why the data end on
    /// each side. The same definition and placement; the limits of the run-outs, the continuation and the arc length
    /// shared.
    ///
    /// # Preconditions
    /// The edge is not closed; `chunks` hold the chunks of these data, the same values, consecutively with the core
    /// at `core`, and follow each other along u, each beginning where the one before ends; every chunk beyond the core
    /// ends where the definition fixes its outer end ([`BlendDefinition::chunk_end`]), and only the outermost on each
    /// side may end before with its limit (all checked); every new chunk is the fit of the cross sections of this
    /// definition, joined C2 to the one before it, and `ends` follow from them (the build guarantees these).
    ///
    /// # Cost
    /// A pass over the chunks, and the end the definition fixes for each, O(k) for chunk k.
    pub fn with_chunks(
        &self,
        chunks: Vec<Arc<SectionFit>>,
        core: usize,
        ends: [Option<DomainLimit>; 2],
    ) -> BlendSurface {
        let old = &self.data.fits;
        assert!(
            !self.definition.closed,
            "the data of a closed edge repeat and have no chunks beyond them"
        );
        assert!(
            core >= old.core && core - old.core + old.chunks.len() <= chunks.len(),
            "an extension holds the chunks of the data it extends"
        );
        let first = core - old.core;
        assert!(
            old.chunks.iter().zip(&chunks[first..]).all(|(a, b)| Arc::ptr_eq(a, b)),
            "an extension holds the chunks of the data it extends, in their order"
        );
        assert!(
            chunks.windows(2).all(|w| compare_exact(
                w[0].hi,
                w[1].lo,
                "the ends of consecutive chunks, the outer end of one the start of the next as fitted"
            ) == Ordering::Equal),
            "the chunks of a blend surface follow each other along u"
        );
        // Every chunk beyond the core ends where the definition fixes its outer end, unless it is the outermost on
        // its side and ends before with its limit.
        let last = chunks.len() - 1;
        for (p, chunk) in chunks.iter().enumerate() {
            let ahead = match p.cmp(&core) {
                Ordering::Greater => true,
                Ordering::Less => false,
                Ordering::Equal => continue,
            };
            let outermost = p == 0 || p == last;
            let (end, k) = if ahead {
                (chunk.hi, p - core)
            } else {
                (chunk.lo, core - p)
            };
            assert!(
                match chunk.limit {
                    None => {
                        compare_exact(
                            end,
                            self.definition.chunk_end(ahead, k),
                            "the outer end of a chunk against the end the definition fixes, both computed alike",
                        ) == Ordering::Equal
                    }
                    Some(_) => outermost,
                },
                "chunk {k} {} the core ends at the end its definition fixes, or as the outermost with its limit, \
                 got [{}, {}] with {:?}",
                if ahead { "beyond" } else { "before" },
                chunk.lo,
                chunk.hi,
                chunk.limit
            );
        }
        BlendSurface {
            definition: self.definition.clone(),
            data: BlendData {
                fits: Arc::new(BlendFits { chunks, core, ends }),
                run_outs: self.data.run_outs,
                beyond: self.data.beyond.clone(),
                length: self.data.length,
            },
            placement: self.placement,
            placed: Arc::new(PlacedValues::default()),
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{Vec2, Vec3, VectorSpace};

    use super::*;
    use crate::blend::{BallCurve, BallSize, BlendSection, BlendSupport, Law, NormalSide, Sample};
    use crate::blend_surface::{BesideRunOut, BlendRunOuts, ModelledBall, RunOutEnd, RunOutStart, SectionSolution};
    use crate::eval::SurfaceEval;
    use crate::pieces::PIECE_POINTS;
    use crate::test_support::blend_fixtures::box_parts;

    /// The constant radius of the rounds in the assembly tests.
    const SIZE: BallSize = BallSize::Radius(Law::Constant(2.0));

    /// The definition of the round of the front y = 0 and the top z = 10 of a box along their edge over [0, 10], with
    /// the given `size` along it and the start `start`.
    fn box_definition(size: BallSize, start: BlendStart) -> BlendDefinition {
        let (front, top, edge) = box_parts();
        BlendDefinition::new(
            BlendSupport::Surface(front, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(BlendSection::Ball {
                size,
                curve: BallCurve::Arc,
            }),
            edge,
            (0.0, 10.0),
            start,
        )
        .expect("a circle")
    }

    /// A chunk over [lo, hi] whose fit is the zero point: values a build would not give, which the checks of the seam
    /// do not read.
    fn zero_chunk(lo: f64, hi: f64) -> SectionFit {
        let spline = Pieces::from_bezier(vec![lo, hi], &[[SectionPoint::ZERO; PIECE_POINTS]]);
        SectionFit::new(
            lo,
            hi,
            spline,
            SectionPoint::ZERO,
            0.0,
            [ContactError::on_support(0.0); 2],
            None,
        )
    }

    /// A limit at u with nothing else in it.
    fn limit_at(u: f64) -> RunOutSection {
        let solution = SectionSolution {
            u,
            x: [0.0; 4],
            rate: [0.0; 4],
            ball: Vec3::ZERO,
            ball_rate: Vec3::ZERO,
            radius: 1.0,
            radius_rate: 0.0,
            radius_accel: 0.0,
            contacts: [Vec3::ZERO; 2],
            contact_rates: [Vec3::ZERO; 2],
        };
        RunOutSection {
            solution,
            beside: BesideRunOut::Solved {
                rate: SectionPoint::ZERO,
                anchor: (solution, Vec3::ZERO),
            },
        }
    }

    #[test]
    fn the_part_of_the_way_to_a_run_out_runs_from_its_anchor_in_either_direction() {
        for (anchor, end) in [(2.0, 4.0), (4.0, 2.0)] {
            let ball = ModelledBall {
                way: [anchor, end],
                centre: [Vec3::ZERO; 4],
                normals: [Vec3::Z; 2],
                slip: [Vec3::ZERO; 2],
            };
            for (u, part) in [(anchor, 0.0), (3.0, 0.5), (end, 1.0), (2.0 * anchor - end, -1.0)] {
                let expected = [part, 1.0 / (end - anchor), 0.0];
                assert_eq!(
                    ball.part(u).derivatives(),
                    expected,
                    "at {u} between {anchor} and {end}"
                );
            }
        }
    }

    #[test]
    fn a_build_begins_as_a_hull_with_the_arc_length_of_a_varying_course_only() {
        let start = BlendStart::Edge([Vec2::ZERO; 2]);
        let constant = BlendBuild::new(box_definition(SIZE, start), None).expect("a hull");
        assert_eq!(constant.data().length(), 0.0);
        assert!(constant.data().chunks().is_empty());
        assert!(constant.data().run_outs().iter().all(Option::is_none));
        assert!(!constant.data().continues());
        assert_eq!(constant.definition().t1(), 10.0);
        let growing = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
        let flat = Law::linear(Sample { at: 0.0, value: 2.0 }, Sample { at: 1.0, value: 2.0 });
        for (law, length) in [(flat, 0.0), (growing, 10.0)] {
            for size in [BallSize::Radius(law.clone()), BallSize::Width(law)] {
                let build = BlendBuild::new(box_definition(size, start), None).unwrap();
                assert!((build.data().length() - length).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn a_finished_build_holds_its_core_and_ends_where_nobody_asked_beyond_it() {
        let build = BlendBuild::new(box_definition(SIZE, BlendStart::Edge([Vec2::ZERO; 2])), None).expect("a hull");
        let surface = build.finished(zero_chunk(0.0, 10.0));
        assert_eq!(surface.data_range(), (0.0, 10.0));
        assert_eq!(surface.data().core(), 0);
        assert_eq!(surface.data().ends(), [Some(DomainLimit::EndOfData); 2]);
        let core = &surface.data().chunks()[0];
        assert_eq!((core.lo(), core.hi(), core.limit()), (0.0, 10.0, None));
        assert_eq!(
            (core.winding(), core.error(), core.contact_error()),
            (SectionPoint::ZERO, 0.0, [ContactError::on_support(0.0); 2])
        );
        assert_eq!(core.spline().range(), (0.0, 10.0));
        assert_eq!(surface.fitted_point(5.0), SectionPoint::ZERO);
    }

    #[test]
    fn a_build_that_runs_out_keeps_its_limit_and_its_data_end_there_without_a_section() {
        let ends = [Some(RunOutEnd::Tangent([Vec2::ZERO; 2])), None];
        let start = BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(5.0, [Vec2::ZERO; 2]),
            ends,
        });
        let mut build = BlendBuild::new(box_definition(SIZE, start), None).expect("a hull");
        build.set_run_out(0, limit_at(0.0));
        assert!(build.data().run_outs()[0].is_some_and(|l| l.solution.u == 0.0));
        let surface = build.finished(zero_chunk(0.0, 10.0));
        assert!(surface.runs_out(0) && !surface.runs_out(1));
        assert_eq!(
            surface.data().ends(),
            [Some(DomainLimit::NoSection), Some(DomainLimit::EndOfData)]
        );
    }

    #[test]
    #[should_panic(expected = "a blend that runs out has its limit at every end its start names")]
    fn a_build_finished_without_the_limit_of_a_run_out_is_a_violated_precondition() {
        let start = BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(5.0, [Vec2::ZERO; 2]),
            ends: [Some(RunOutEnd::Tangent([Vec2::ZERO; 2])), None],
        });
        let build = BlendBuild::new(box_definition(SIZE, start), None).expect("a hull");
        let _ = build.finished(zero_chunk(0.0, 10.0));
    }

    #[test]
    #[should_panic(expected = "a chunk holds a fit within the accuracy")]
    fn a_chunk_beyond_the_accuracy_is_a_violated_precondition() {
        let spline = Pieces::from_bezier(vec![0.0, 10.0], &[[SectionPoint::ZERO; PIECE_POINTS]]);
        let _ = SectionFit::new(
            0.0,
            10.0,
            spline,
            SectionPoint::ZERO,
            1.0,
            [ContactError::on_support(0.0); 2],
            None,
        );
    }

    #[test]
    #[should_panic(expected = "a blend runs out once at an end its start names")]
    fn a_limit_at_an_end_the_start_does_not_name_is_a_violated_precondition() {
        let mut build = BlendBuild::new(box_definition(SIZE, BlendStart::Edge([Vec2::ZERO; 2])), None).expect("a hull");
        build.set_run_out(0, limit_at(0.0));
    }

    #[test]
    #[should_panic(expected = "the core of a blend lies over [0, 10]")]
    fn a_core_over_another_range_is_a_violated_precondition() {
        let build = BlendBuild::new(box_definition(SIZE, BlendStart::Edge([Vec2::ZERO; 2])), None).expect("a hull");
        let _ = build.finished(zero_chunk(0.0, 5.0));
    }

    #[test]
    #[should_panic(expected = "a chunk over [0, 5] holds a fit over that range")]
    fn a_chunk_whose_fit_lies_elsewhere_is_a_violated_precondition() {
        let spline = Pieces::from_bezier(vec![0.0, 10.0], &[[SectionPoint::ZERO; PIECE_POINTS]]);
        let _ = SectionFit::new(
            0.0,
            5.0,
            spline,
            SectionPoint::ZERO,
            0.0,
            [ContactError::on_support(0.0); 2],
            None,
        );
    }

    #[test]
    fn a_build_reads_the_supports_of_its_definition() {
        let build = BlendBuild::new(box_definition(SIZE, BlendStart::Edge([Vec2::ZERO; 2])), None).expect("a hull");
        let p = build.definition().support_position(1, Vec2::new(1.0, 2.0));
        assert_eq!(p, build.definition().right().surface().eval(1.0, 2.0));
    }

    /// The round of the box over [0, 10] with the zero core, finished: the data an extension starts from.
    fn finished_box() -> BlendSurface {
        let build = BlendBuild::new(box_definition(SIZE, BlendStart::Edge([Vec2::ZERO; 2])), None).expect("a hull");
        build.finished(zero_chunk(0.0, 10.0))
    }

    /// A chunk over [lo, hi] like [`zero_chunk`], ended with `limit`.
    fn limited_chunk(lo: f64, hi: f64, limit: DomainLimit) -> SectionFit {
        let spline = Pieces::from_bezier(vec![lo, hi], &[[SectionPoint::ZERO; PIECE_POINTS]]);
        SectionFit::new(
            lo,
            hi,
            spline,
            SectionPoint::ZERO,
            0.0,
            [ContactError::on_support(0.0); 2],
            Some(limit),
        )
    }

    #[test]
    fn chunks_at_the_ends_of_their_definition_or_the_outermost_with_its_limit_extend_the_data() {
        // The general case: two chunks ahead at the ends the definition fixes, one behind that ends before its end
        // with its limit as the outermost.
        let b = finished_box();
        let d = b.definition().clone();
        let core = b.data().chunks()[0].clone();
        let (ahead1, ahead2) = (d.chunk_end(true, 1), d.chunk_end(true, 2));
        let behind = d.chunk_end(false, 1) / 2.0;
        let chunks = vec![
            Arc::new(limited_chunk(behind, 0.0, DomainLimit::Folds)),
            core.clone(),
            Arc::new(zero_chunk(10.0, ahead1)),
            Arc::new(zero_chunk(ahead1, ahead2)),
        ];
        let extended = b.with_chunks(chunks, 1, [Some(DomainLimit::Folds), Some(DomainLimit::EndOfData)]);
        assert_eq!(extended.data_range(), (behind, ahead2));
        assert!(Arc::ptr_eq(&extended.data().chunks()[1], &core));
    }

    #[test]
    #[should_panic(expected = "chunk 1 beyond the core ends at the end its definition fixes")]
    fn a_new_chunk_that_ends_elsewhere_without_a_limit_is_a_violated_precondition() {
        let b = finished_box();
        let core = b.data().chunks()[0].clone();
        let _ = b.with_chunks(
            vec![core, Arc::new(zero_chunk(10.0, 11.0))],
            0,
            [Some(DomainLimit::EndOfData); 2],
        );
    }

    #[test]
    #[should_panic(expected = "chunk 1 beyond the core ends at the end its definition fixes, or as the outermost")]
    fn an_inner_chunk_with_a_limit_is_a_violated_precondition() {
        let b = finished_box();
        let d = b.definition().clone();
        let core = b.data().chunks()[0].clone();
        let (ahead1, ahead2) = (d.chunk_end(true, 1), d.chunk_end(true, 2));
        let _ = b.with_chunks(
            vec![
                core,
                Arc::new(limited_chunk(10.0, ahead1, DomainLimit::Folds)),
                Arc::new(zero_chunk(ahead1, ahead2)),
            ],
            0,
            [Some(DomainLimit::EndOfData); 2],
        );
    }

    #[test]
    #[should_panic(expected = "the chunks of a blend surface follow each other along u")]
    fn chunks_that_do_not_join_are_a_violated_precondition() {
        let b = finished_box();
        let d = b.definition().clone();
        let core = b.data().chunks()[0].clone();
        let _ = b.with_chunks(
            vec![core, Arc::new(zero_chunk(10.5, d.chunk_end(true, 1)))],
            0,
            [Some(DomainLimit::EndOfData); 2],
        );
    }

    #[test]
    #[should_panic(expected = "the data of a closed edge repeat and have no chunks beyond them")]
    fn chunks_beyond_a_closed_edge_are_a_violated_precondition() {
        let b = crate::test_support::blend_fixtures::closed_rim();
        let chunks = b.data().chunks().to_vec();
        let _ = b.with_chunks(chunks, 0, [None; 2]);
    }

    #[test]
    #[should_panic(expected = "a blend runs out once at an end its start names")]
    fn a_second_limit_at_one_end_is_a_violated_precondition() {
        let start = BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(5.0, [Vec2::ZERO; 2]),
            ends: [Some(RunOutEnd::Tangent([Vec2::ZERO; 2])), None],
        });
        let mut build = BlendBuild::new(box_definition(SIZE, start), None).expect("a hull");
        build.set_run_out(0, limit_at(0.0));
        build.set_run_out(0, limit_at(0.0));
    }

    #[test]
    #[should_panic(expected = "a blend runs out once at an end its start names, got end 0 at u = 1")]
    fn a_limit_away_from_its_end_is_a_violated_precondition() {
        let start = BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(5.0, [Vec2::ZERO; 2]),
            ends: [Some(RunOutEnd::Tangent([Vec2::ZERO; 2])), None],
        });
        let mut build = BlendBuild::new(box_definition(SIZE, start), None).expect("a hull");
        build.set_run_out(0, limit_at(1.0));
    }

    #[test]
    #[should_panic(expected = "a chunk over [5, 5] holds a fit over that range")]
    fn a_chunk_over_an_empty_range_is_a_violated_precondition() {
        let spline = Pieces::from_bezier(vec![5.0, 10.0], &[[SectionPoint::ZERO; PIECE_POINTS]]);
        let _ = SectionFit::new(
            5.0,
            5.0,
            spline,
            SectionPoint::ZERO,
            0.0,
            [ContactError::on_support(0.0); 2],
            None,
        );
    }
}
