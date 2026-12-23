//! Contours for features: the curves of chosen regions and chosen entities as chains, closed or open, so that extrude,
//! revolve, sweep and loft make sheets of them without each reading regions and entities again.
//!
//! | Chosen | Its contours | Direction of travel |
//! |---|---|---|
//! | regions | every loop of their profiles ([`Sketch::profiles`]): pieces of entities up to where they cross | the outer contour counterclockwise, a hole clockwise, as the profile has them |
//! | entities | whole entities, chained at the points they share ([`Sketch::paths`]) | a closed chain counterclockwise, as the outer contour of the area it encloses; an open chain as its path runs |
//!
//! The front of what a contour sweeps lies right of it, seen from +z. So a closed chain of entities sweeps the same
//! sheet as the loop of the region it bounds, and the wall of a hole faces into the hole. A closed chain that encloses
//! no area within the linear resolution over its extent keeps the direction of its path: nothing turns it.
//!
//! The contours of the regions come first, in the order of the profiles and their loops, then those of the entities
//! in the order of their paths. A piece shorter than the minimum size fails for a chain as for a profile.
//!
//! **Cost:** that of the profiles and of the paths, plus O(segments).

use crate::SketchSpace;
use pm_naming::Name;
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Vec3, classify};

use crate::error::SketchError;
use crate::id::{EntityId, SketchObject};
use crate::loops::{SketchLoop, SketchSegment};
use crate::path::SketchPath;
use crate::profiles::below_minimum_size;
use crate::sketch::Sketch;

/// A contour of chosen regions and entities: a chain of pieces of entities, closed or open.
///
/// Invariant: a closed contour (`ends` empty) has as many corners as segments, or one segment on a closed curve without
/// corners; an open contour (`ends` given) has one corner more than segments, the last the point at the end of its last
/// segment; consecutive segments meet at the corner between them; `sources` is sorted and not empty. Established by
/// [`Sketch::contours`].
#[derive(Clone, Debug, PartialEq)]
pub struct SketchContour {
    /// The segments in the direction of travel, in the coordinates of the sketch (z = 0).
    pub segments: Vec<SketchSegment>,
    /// The point at the start of each segment, and for an open contour the point at the end of the last; empty for a
    /// contour of one segment on a closed curve.
    pub corners: Vec<Vec3>,
    /// For an open contour the names of the points of the sketch at its start and at its end; empty for a closed one.
    pub ends: Option<[Name; 2]>,
    /// What was chosen that the contour comes from, sorted by name: the regions of its profile, or the entities of its
    /// chain.
    pub sources: Vec<Name>,
}

impl SketchContour {
    /// A box that surely contains the contour, in the coordinates of the sketch.
    ///
    /// # Cost
    /// A box per segment.
    pub fn bounding_box(&self) -> Box3 {
        self.segments
            .iter()
            .fold(Box3::empty(), |bounds, s| bounds.union(&s.bounding_box()))
    }
}

impl Sketch {
    /// The contours of the chosen regions and entities (see the module): the loops of the profiles of `regions`, then
    /// the chains of `entities`.
    ///
    /// # Parameters
    /// - `regions`: the names of the regions whose boundaries are contours; may be empty.
    /// - `entities`: the entities that are contours as a whole; may be empty.
    ///
    /// # Returns
    /// The contours, those of the regions first.
    ///
    /// # Preconditions
    /// At least one region or entity; every entity exists in this sketch.
    ///
    /// # Errors
    /// Those of [`Sketch::profiles`] for the regions and of [`Sketch::paths`] for the entities (e.g.
    /// [`SketchError::NotAChain`] where three of them meet at a point); [`SketchError::BelowMinimumSize`] with the
    /// entities of a chain shorter than the minimum size.
    ///
    /// # Cost
    /// See the module.
    pub fn contours(&self, regions: &[Name], entities: &[EntityId]) -> Result<Vec<SketchContour>, SketchError> {
        assert!(
            !regions.is_empty() || !entities.is_empty(),
            "contours are those of at least one region or entity"
        );
        let mut contours = Vec::new();
        if !regions.is_empty() {
            for profile in self.profiles(regions)? {
                contours.extend(profile.loops.into_iter().map(|l| SketchContour {
                    segments: l.segments,
                    corners: l.corners,
                    ends: None,
                    sources: profile.sources.clone(),
                }));
            }
        }
        if !entities.is_empty() {
            let chains: Vec<SketchContour> = self
                .paths(entities)?
                .iter()
                .map(|path| self.chain_contour(path))
                .collect::<Result<_, _>>()?;
            below_minimum_size(chains.iter().flat_map(|c| &c.segments))?;
            contours.extend(chains);
        }
        Ok(contours)
    }

    /// The contour of the chain `path` of entities of this sketch: its pieces as segments, a closed chain of a planar
    /// sketch turned counterclockwise, an open one with the names of the points at its ends.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a curve of a closed chain whose area does not converge.
    fn chain_contour(&self, path: &SketchPath) -> Result<SketchContour, SketchError> {
        let mut sources = path.entities.clone();
        sources.sort();
        // A spatial sketch has no side from which a chain could run counterclockwise.
        if path.chain.is_closed() && self.space() == SketchSpace::Planar {
            let around = segments_of(path);
            let size = around
                .iter()
                .fold(Box3::empty(), |bounds, s| bounds.union(&s.bounding_box()))
                .diagonal();
            let area = SketchLoop {
                segments: around,
                corners: path.corners.clone(),
            }
            .signed_area()?;
            // The area over the extent of the chain against the linear resolution: within it the chain encloses no
            // area, and nothing says which way round is counterclockwise.
            let path = match classify(area, LINEAR_RESOLUTION * size) {
                Comparison::Less => path.reversed(),
                Comparison::Within | Comparison::Greater => path.clone(),
            };
            return Ok(SketchContour {
                segments: segments_of(&path),
                corners: path.corners,
                ends: None,
                sources,
            });
        }
        if path.chain.is_closed() {
            return Ok(SketchContour {
                segments: segments_of(path),
                corners: path.corners.clone(),
                ends: None,
                sources,
            });
        }
        let last = path.entities.len() - 1;
        Ok(SketchContour {
            segments: segments_of(path),
            corners: path.corners.clone(),
            ends: Some([self.end_of(path, 0, false), self.end_of(path, last, true)]),
            sources,
        })
    }

    /// The name of the point of this sketch where piece `piece` of the open chain `path` starts in its direction of
    /// travel, or ends for `at_end`.
    fn end_of(&self, path: &SketchPath, piece: usize, at_end: bool) -> Name {
        let Ok(SketchObject::Entity(entity)) = self.object(&path.entities[piece]) else {
            panic!("a piece of a path comes from an entity of its sketch");
        };
        let curve = self
            .entity_curve(entity)
            .ok()
            .flatten()
            .expect("an entity of a path has a valid curve, checked when the path was made");
        // A piece run against its curve starts at the end of the entity.
        let at_curve_end = at_end != path.chain.pieces()[piece].reversed;
        let point = if at_curve_end { curve.end } else { curve.start };
        let point = point.expect("an entity of an open chain has points at its ends");
        self.point(point).name.clone()
    }
}

/// The pieces of `path` as segments with the names of their entities, in its direction of travel.
fn segments_of(path: &SketchPath) -> Vec<SketchSegment> {
    path.chain
        .pieces()
        .iter()
        .zip(&path.entities)
        .map(|(piece, entity)| {
            SketchSegment::of(entity.clone(), piece.curve.clone(), piece.t0, piece.t1, piece.reversed)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use pm_geometry::CurveEval;
    use pm_numerics::sqrt;

    use super::*;
    use crate::test_support::{arc, circle, empty, line, point};

    /// Checks the invariant: the corners begin the segments, consecutive segments meet, and a closed contour returns.
    fn check(c: &SketchContour) {
        let n = c.segments.len();
        if c.corners.is_empty() {
            assert!(n == 1 && c.ends.is_none(), "one closed curve");
            return;
        }
        assert_eq!(c.corners.len(), if c.ends.is_some() { n + 1 } else { n });
        for (i, s) in c.segments.iter().enumerate() {
            let (start, end) = (s.curve.eval(s.start_parameter()), s.curve.eval(s.end_parameter()));
            assert!(start.dist(c.corners[i]) < 1e-12, "corner {i} begins its segment");
            assert!(
                end.dist(c.corners[(i + 1) % c.corners.len()]) < 1e-12,
                "segment {i} ends at the next corner"
            );
        }
    }

    /// The signed area a closed contour encloses.
    fn area(c: &SketchContour) -> f64 {
        signed_area(&c.segments, &c.corners)
    }

    /// The signed area the closed loop of `segments` with `corners` encloses.
    fn signed_area(segments: &[SketchSegment], corners: &[Vec3]) -> f64 {
        SketchLoop {
            segments: segments.to_vec(),
            corners: corners.to_vec(),
        }
        .signed_area()
        .expect("converges")
    }

    #[test]
    fn a_closed_chain_runs_counterclockwise_however_it_was_drawn_as_the_loop_of_its_region() {
        // A rectangle of 2 by 1 drawn clockwise: its path runs along its first line, clockwise.
        let mut s = empty();
        let p = [(0.0, 0.0), (0.0, 1.0), (2.0, 1.0), (2.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
        let lines: Vec<EntityId> = (0..4).map(|i| line(&mut s, p[i], p[(i + 1) % 4])).collect();
        let path = s.path(&lines).expect("a closed chain");
        assert!(signed_area(&segments_of(&path), &path.corners) < 0.0, "drawn clockwise");
        let chains = s.contours(&[], &lines).expect("one contour");
        assert_eq!(chains.len(), 1);
        check(&chains[0]);
        assert!(chains[0].ends.is_none());
        assert!((area(&chains[0]) - 2.0).abs() < 1e-12, "turned counterclockwise");
        // The loop of the region the lines bound is the same contour, but for where it starts.
        let regions = s.regions().expect("one region");
        let of_region = s.contours(&[regions[0].name.clone()], &[]).expect("one contour");
        assert_eq!(of_region.len(), 1);
        check(&of_region[0]);
        assert!((area(&of_region[0]) - 2.0).abs() < 1e-12);
        let entities = |c: &SketchContour| {
            let mut names: Vec<Name> = c.segments.iter().map(|s| s.entity.clone()).collect();
            names.sort();
            names
        };
        assert_eq!(entities(&chains[0]), entities(&of_region[0]));
    }

    #[test]
    fn an_open_chain_runs_as_its_path_and_names_the_points_at_its_ends() {
        let mut s = empty();
        let a = point(&mut s, 0.0, 0.0);
        let b = point(&mut s, 0.0, 2.0);
        let c = point(&mut s, 1.0, 3.0);
        let m = point(&mut s, 1.0, 2.0);
        let mid = point(&mut s, 1.0 - sqrt(0.5), 2.0 + sqrt(0.5));
        let first = line(&mut s, b, a);
        let bend = arc(&mut s, m, c, mid, b);
        let chains = s.contours(&[], &[bend, first]).expect("one chain");
        assert_eq!(chains.len(), 1);
        check(&chains[0]);
        assert_eq!(
            chains[0].corners[0],
            Vec3::ZERO,
            "from the open end of the first entity"
        );
        assert_eq!(
            chains[0].ends,
            Some([s.point(a).name.clone(), s.point(c).name.clone()]),
            "the points where it starts and ends, each piece run against its entity"
        );
    }

    #[test]
    fn regions_come_before_entities_and_every_chain_is_a_contour_of_its_own() {
        // A circle, its region chosen, and beside it two lines apart from each other, chosen as entities.
        let mut s = empty();
        let centre = point(&mut s, 0.0, 0.0);
        let ring = circle(&mut s, centre, 1.0);
        let p = [(3.0, 0.0), (4.0, 0.0), (5.0, 0.0), (5.0, 2.0)].map(|(x, y)| point(&mut s, x, y));
        let near = line(&mut s, p[0], p[1]);
        let far = line(&mut s, p[2], p[3]);
        let region = s.regions().expect("the disc")[0].name.clone();
        let contours = s.contours(&[region], &[far, near]).expect("three contours");
        assert_eq!(contours.len(), 3);
        contours.iter().for_each(check);
        assert_eq!(contours[0].segments[0].entity, s.entity(ring).name, "the region first");
        assert!(contours[0].ends.is_none() && contours[0].corners.is_empty());
        assert_eq!(
            contours[1].segments[0].entity,
            s.entity(near).name,
            "by the smallest names"
        );
        assert!(contours[1].ends.is_some() && contours[2].ends.is_some());
        let whole = contours[2].bounding_box();
        assert_eq!(
            (whole.min, whole.max),
            (Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 2.0, 0.0))
        );
    }

    #[test]
    fn a_branch_and_a_piece_below_the_minimum_size_are_no_contours() {
        let mut s = empty();
        let p = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (1.0, 1.0), (1.0, 1.0 + 5e-5)].map(|(x, y)| point(&mut s, x, y));
        let a = line(&mut s, p[0], p[1]);
        let b = line(&mut s, p[1], p[2]);
        let c = line(&mut s, p[1], p[3]);
        let short = line(&mut s, p[3], p[4]);
        assert!(matches!(s.contours(&[], &[a, b, c]), Err(SketchError::NotAChain(_))));
        assert_eq!(
            s.contours(&[], &[c, short]),
            Err(SketchError::BelowMinimumSize(vec![s.entity(short).name.clone()]))
        );
        assert!(s.contours(&[], &[a, c]).is_ok());
    }
}
