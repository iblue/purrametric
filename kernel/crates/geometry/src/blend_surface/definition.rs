//! The definition of a blend surface as its build reads it: its parts and the values that follow from them alone, and
//! the supports and the cross section of a fitted point evaluated without data. The build of the data reads the
//! definition only through these; the evaluation of the surface uses them as well.

use std::sync::Arc;

use pm_numerics::{Vec2, Vec3};

use super::{
    BlendDefinition, BlendGuide, BlendRunOuts, BlendStart, RunOutStart, SectionCircle, SectionPoint, SectionShape,
    chunk_end_of,
};
use crate::blend::{BlendSection, BlendSupport, ContactPoint, Law};
use crate::curve::Curve;
use crate::eval::{CurveEval, SurfaceEval};

impl BlendDefinition {
    /// The left support, at negative place on the cross section.
    ///
    /// # Cost
    /// O(1).
    pub fn left(&self) -> &BlendSupport {
        &self.left
    }

    /// The right support, at positive place on the cross section.
    ///
    /// # Cost
    /// O(1).
    pub fn right(&self) -> &BlendSupport {
        &self.right
    }

    /// The cross section, shared with the face.
    ///
    /// # Cost
    /// O(1).
    pub fn section(&self) -> &Arc<BlendSection> {
        &self.section
    }

    /// The blended edge, in the space of the definition.
    ///
    /// # Cost
    /// O(1).
    pub fn edge(&self) -> &Curve {
        &self.edge
    }

    /// The curve whose normal planes carry the balls ([`BlendGuide`]).
    ///
    /// # Cost
    /// O(1).
    pub fn guide(&self) -> &BlendGuide {
        &self.guide
    }

    /// The same definition with the cross sections carried by the normal planes of `spine` instead of the edge
    /// ([`BlendGuide::Spine`]); its start, a cross section ([`RunOutStart::Section`] or [`BlendStart::Section`]), holds
    /// the parameters of the contact points there, which is solved with the full radius.
    ///
    /// # Preconditions
    /// The cross section is a circle of constant radius, at least one support is a surface, the edge is open and the
    /// blend starts at a cross section: one that runs out from there, whose spine is a curve through the centres of
    /// balls of one radius that touch both supports and ends where the blend ends, or one that continues on other
    /// supports a blend over `spine` from a cross section of it (a change of support), whose balls lie in the planes
    /// of that blend. `spine` is defined over [t0, t1].
    ///
    /// # Cost
    /// O(1).
    pub fn guided_by_spine(mut self, spine: Curve) -> BlendDefinition {
        assert!(
            matches!(self.section.as_ref(), BlendSection::Circular(Law::Constant(_)))
                && (matches!(self.left, BlendSupport::Surface(..)) || matches!(self.right, BlendSupport::Surface(..)))
                && self.edge.period().is_none()
                && matches!(
                    self.start,
                    BlendStart::RunOuts(BlendRunOuts {
                        start: RunOutStart::Section(..),
                        ..
                    }) | BlendStart::Section(..)
                ),
            "a spine guides a ball of one radius along an open edge from a cross section, with a support that is a \
             surface, got {:?} from {:?}",
            self.section,
            self.start
        );
        self.guide = BlendGuide::Spine(Arc::new(spine));
        self
    }

    /// The start t0 of the range of the face on the edge.
    ///
    /// # Cost
    /// O(1).
    pub fn t0(&self) -> f64 {
        self.t0
    }

    /// The end t1 of the range of the face on the edge, t0 < t1.
    ///
    /// # Cost
    /// O(1).
    pub fn t1(&self) -> f64 {
        self.t1
    }

    /// Where the first cross section is found.
    ///
    /// # Cost
    /// O(1).
    pub fn start(&self) -> &BlendStart {
        &self.start
    }

    /// Whether u is periodic: the edge is closed and [t0, t1] one period of it.
    ///
    /// # Cost
    /// O(1).
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// Per side the distance of the centre from that support as a fraction of the larger one: 1 on both for a circle,
    /// the offsets over their larger one for a chord.
    ///
    /// # Cost
    /// O(1).
    pub fn offset_scale(&self) -> [f64; 2] {
        self.offset_scale
    }

    /// Whether the cross section is a chord ([`BlendSection::Chamfer`]) and not a circle.
    ///
    /// # Cost
    /// O(1).
    pub fn is_chord(&self) -> bool {
        matches!(self.section.as_ref(), BlendSection::Chamfer(..))
    }

    /// The cross section of the fitted point `p` as a line of the surface, in the space `p` is in: the circle of its
    /// centre and axes, or the line of a chord.
    ///
    /// # Cost
    /// O(1).
    pub fn section_circle(&self, p: &SectionPoint) -> SectionCircle {
        self.section_line(&p.shape())
    }

    /// A support, 0 left, 1 right.
    ///
    /// # Preconditions
    /// `side` is 0 or 1.
    ///
    /// # Cost
    /// O(1).
    pub fn support_at(&self, side: usize) -> &BlendSupport {
        match side {
            0 => &self.left,
            1 => &self.right,
            _ => panic!("a blend has the supports 0 (left) and 1 (right), asked for {side}"),
        }
    }

    /// The point of the support `side` (0 left, 1 right) at its parameters `place`: on a surface at (u, v), on a
    /// curve at the place u along it.
    ///
    /// # Preconditions
    /// `side` is 0 or 1; `place` lies in the domain of the support.
    ///
    /// # Cost
    /// One evaluation of the support.
    pub fn support_position(&self, side: usize, place: Vec2) -> Vec3 {
        match self.support_at(side) {
            BlendSupport::Surface(s, _) => s.eval(place.x, place.y),
            BlendSupport::Curve(c) => c.point(place.x),
        }
    }

    /// (u, v) on the surface of the support `side` of its parameters `place`, which on a curve are not those of the
    /// surface of its face.
    pub(super) fn on_support_surface(&self, side: usize, place: Vec2) -> Vec2 {
        match self.support_at(side) {
            BlendSupport::Surface(..) => place,
            BlendSupport::Curve(c) => c.on_surface(place.x),
        }
    }

    /// The cross section of the fitted point `p` as a line of the surface, in the space `p` is in.
    pub(super) fn section_line(&self, p: &SectionShape) -> SectionCircle {
        SectionCircle {
            centre: p.centre,
            x: p.x,
            y: p.y,
            chord: self.is_chord(),
        }
    }

    /// The contact point with the support `side` (0 left, 1 right) that the fitted point `p` carries, in the space of
    /// the definition: on the support at the parameters of its coordinates `left` or `right`, and on the blend at the
    /// place of that point on the fitted circle ([`SectionCircle::nearest_place`]); with the point of the circle there.
    ///
    /// # Preconditions
    /// `side` is 0 or 1; `p` is a point of a fit of this definition.
    ///
    /// # Cost
    /// An evaluation of the support and an arc tangent.
    pub fn carried_contact(&self, p: &SectionPoint, side: usize) -> (ContactPoint, Vec3) {
        let uv = if side == 0 { p.left } else { p.right };
        let position = self.support_position(side, uv);
        let circle = self.section_line(&p.shape());
        let v = circle.nearest_place(position);
        (ContactPoint { position, uv, v }, circle.at(v))
    }

    /// The outer end of chunk k ≥ 1 beyond [t0, t1] towards growing u (`ahead`) or before it: (2ᵏ − 1) · L / D beyond
    /// that end of the range of length L, with D [`BLEND_FIRST_CHUNK_DIVISOR`](super::BLEND_FIRST_CHUNK_DIVISOR), so
    /// that the chunks double in length from L / D. The ends depend only on the definition, never on the window
    /// somebody asked for.
    ///
    /// # Preconditions
    /// k ≥ 1.
    ///
    /// # Cost
    /// O(k).
    pub fn chunk_end(&self, ahead: bool, k: usize) -> f64 {
        chunk_end_of((self.t0, self.t1), ahead, k)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_numerics::Vec3;

    use super::*;
    use crate::blend::{Law, NormalSide, Sample};
    use crate::blend_surface::{BlendRunOuts, BlendSurfaceError, RunOutEnd, RunOutStart};
    use crate::circle::Circle;
    use crate::frame::Frame;
    use crate::line::Line;
    use crate::surface::Surface;
    use crate::test_support::plane;

    /// The front y = 0 and the top z = 10 of a box with their edge along x, rounded with `section` over [0, 10].
    fn box_definition(section: BlendSection) -> Result<BlendDefinition, BlendSurfaceError> {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        BlendDefinition::new(
            BlendSupport::Surface(front, NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(section),
            edge,
            (0.0, 10.0),
            BlendStart::Edge([Vec2::ZERO; 2]),
        )
    }

    #[test]
    fn a_definition_reads_back_its_parts_and_what_follows_from_them() {
        let d = box_definition(BlendSection::Circular(Law::Constant(2.0))).expect("a circle");
        assert_eq!((d.t0(), d.t1()), (0.0, 10.0));
        assert_eq!(d.start(), &BlendStart::Edge([Vec2::ZERO; 2]));
        assert!(std::ptr::eq(d.support_at(0), d.left()) && std::ptr::eq(d.support_at(1), d.right()));
        assert_eq!(d.edge(), &Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X)));
        assert!(matches!(d.section().as_ref(), BlendSection::Circular(Law::Constant(r)) if *r == 2.0));
        assert!(!d.is_closed() && !d.is_chord());
        assert_eq!(d.offset_scale(), [1.0, 1.0]);
        // The points of the supports at their parameters: the front at (u, v) of its frame, the top likewise.
        let place = Vec2::new(3.0, 4.0);
        assert_eq!(d.support_position(0, place), d.left().surface().eval(3.0, 4.0));
        assert_eq!(d.support_position(1, place), d.right().surface().eval(3.0, 4.0));
        // The chunks beyond the ends double from a quarter of the length of [0, 10].
        assert_eq!([d.chunk_end(true, 1), d.chunk_end(true, 2)], [12.5, 17.5]);
        assert_eq!([d.chunk_end(false, 1), d.chunk_end(false, 2)], [-2.5, -7.5]);
    }

    #[test]
    #[should_panic(expected = "a blend has the supports 0 (left) and 1 (right), asked for 2")]
    fn a_support_other_than_left_and_right_is_a_violated_precondition() {
        let d = box_definition(BlendSection::Circular(Law::Constant(2.0))).expect("a circle");
        d.support_at(2);
    }

    #[test]
    #[should_panic(expected = "a blend has the supports 0 (left) and 1 (right), asked for 2")]
    fn a_contact_with_a_support_other_than_left_and_right_is_a_violated_precondition() {
        let d = box_definition(BlendSection::Circular(Law::Constant(2.0))).expect("a circle");
        let p = SectionPoint {
            centre: Vec3::new(0.0, 2.0, 8.0),
            x: Vec3::new(0.0, -2.0, 0.0),
            y: Vec3::new(0.0, 0.0, 2.0),
            left: Vec2::ZERO,
            right: Vec2::ZERO,
        };
        d.carried_contact(&p, 2);
    }

    #[test]
    fn a_chord_scales_its_offsets_by_the_larger_and_a_varying_one_is_unsupported() {
        let d = box_definition(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0))).expect("a chord");
        assert!(d.is_chord());
        assert_eq!(d.offset_scale(), [0.5, 1.0]);
        let varying = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 }]);
        assert!(matches!(
            box_definition(BlendSection::Chamfer(varying, Law::Constant(2.0))),
            Err(BlendSurfaceError::Unsupported)
        ));
    }

    #[test]
    fn a_definition_over_one_period_of_a_closed_edge_is_closed() {
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let mantle = Surface::Cylinder(crate::cylinder::Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            5.0,
        ));
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let over = |t1: f64| {
            BlendDefinition::new(
                BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
                BlendSupport::Surface(top.clone(), NormalSide::Negative),
                Arc::new(BlendSection::Circular(Law::Constant(1.0))),
                rim.clone(),
                (0.0, t1),
                BlendStart::Edge([Vec2::ZERO; 2]),
            )
            .expect("a circle")
        };
        assert!(over(TAU).is_closed());
        assert!(!over(3.0).is_closed());
    }

    /// The box of [`box_definition`] with a start at the cross section at 5 between run-outs, at both ends a contact
    /// curve meeting the edge: the start of a blend over its spine.
    fn box_between_run_outs() -> BlendDefinition {
        let d = box_definition(BlendSection::Circular(Law::Constant(2.0))).expect("a circle");
        BlendDefinition::new(
            d.left().clone(),
            d.right().clone(),
            d.section().clone(),
            d.edge().clone(),
            (0.0, 10.0),
            BlendStart::RunOuts(BlendRunOuts {
                start: RunOutStart::Section(5.0, [Vec2::ZERO; 2]),
                ends: [Some(RunOutEnd::Meets), Some(RunOutEnd::Meets)],
            }),
        )
        .expect("a circle")
    }

    #[test]
    fn a_definition_guided_by_its_spine_keeps_its_edge_and_is_another_surface() {
        let d = box_between_run_outs();
        assert_eq!(d.guide(), &BlendGuide::Edge);
        // The line of the centres of the ball of r = 2 in the corner of the box.
        let spine = Curve::Line(Line::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X));
        let guided = d.clone().guided_by_spine(spine.clone());
        assert_eq!(guided.guide(), &BlendGuide::Spine(Arc::new(spine)));
        assert_eq!(guided.edge(), d.edge());
        assert_eq!((guided.t0(), guided.t1(), guided.start()), (d.t0(), d.t1(), d.start()));
        assert!(guided != d, "the guide is part of what the surface is");
    }

    #[test]
    fn a_blend_that_continues_another_from_its_cross_section_may_run_over_its_spine() {
        // A change of support: the blend on the new supports starts at a cross section of the blend it continues and
        // keeps its course, its spine, so that both share that cross section.
        let d = box_definition(BlendSection::Circular(Law::Constant(2.0))).expect("a circle");
        let continued = BlendDefinition::new(
            d.left().clone(),
            d.right().clone(),
            d.section().clone(),
            d.edge().clone(),
            (4.0, 10.0),
            BlendStart::Section(4.0, [Vec2::ZERO; 2]),
        )
        .expect("a circle");
        let spine = Curve::Line(Line::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X));
        let guided = continued.clone().guided_by_spine(spine.clone());
        assert_eq!(guided.guide(), &BlendGuide::Spine(Arc::new(spine)));
        assert_eq!(
            (guided.t0(), guided.t1(), guided.start()),
            (4.0, 10.0, continued.start())
        );
    }

    #[test]
    #[should_panic(expected = "a spine guides a ball of one radius along an open edge from a cross section")]
    fn a_spine_of_a_blend_started_at_its_edge_is_a_violated_precondition() {
        let d = box_definition(BlendSection::Circular(Law::Constant(2.0))).expect("a circle");
        let _ = d.guided_by_spine(Curve::Line(Line::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X)));
    }

    #[test]
    #[should_panic(expected = "a blend surface lies over t0 < t1")]
    fn a_definition_over_an_empty_range_is_a_violated_precondition() {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let _ = BlendDefinition::new(
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            BlendSupport::Surface(top, NormalSide::Negative),
            Arc::new(BlendSection::Circular(Law::Constant(1.0))),
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
            (1.0, 1.0),
            BlendStart::Edge([Vec2::ZERO; 2]),
        );
    }
}
