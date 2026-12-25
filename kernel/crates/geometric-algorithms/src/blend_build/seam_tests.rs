//! Tests of the seam between the evaluation of a blend surface and the build of its data, on surfaces the build made:
//! what the evaluation gives the build ([`BlendSurface::fitted_point`], the definition and the data) and takes from it
//! ([`BlendSurface::with_chunks`], the closures of [`BlendSurface::band_folds_with`] and
//! [`BlendSurface::contact_pcurves_with`]), and the closed forms of a folded blend against the general way.

use pm_geometry::SectionStop;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::box_parts;
use pm_geometry::{
    BlendBuild, BlendCourse, BlendSection, BlendStart, BlendSupport, BlendSurfaceError, Blended, DomainLimit, Law,
    NormalSide, SectionFit, SectionProfile, SupportSide, Surface, SurfaceEval,
};
use pm_numerics::{Vec2, Vec3};

use super::tests::box_round;
use crate::prelude::*;

/// The blend of radius 2 of the edge of a box over [0, 10]: folded to a cylinder, or the blend surface.
fn box_blend(on_supports: bool) -> Blended {
    let (front, top, edge) = box_parts();
    let seeds = [&front, &top].map(|s| s.uv_of(Vec3::new(0.0, 0.0, 10.0), Vec2::ZERO).expect("a plane"));
    Surface::blend(
        &BlendSupport::Surface(front, NormalSide::Negative),
        &BlendSupport::Surface(top, NormalSide::Negative),
        &Arc::new(BlendSection::circular(Law::Constant(2.0))),
        &edge,
        0.0,
        10.0,
        on_supports,
        BlendStart::Edge(seeds),
    )
    .expect("a ball of radius 2 between two perpendicular planes")
}

#[test]
fn the_fitted_point_carries_the_circle_and_the_contact_points_of_the_fit() {
    let b = box_round();
    for u in [0.0, 3.3, 10.0] {
        let p = b.fitted_point(u);
        let circle = b.circle(u);
        assert_eq!((p.centre, p.x, p.y), (circle.centre, circle.x, circle.y), "at {u}");
        let line = b.definition().section_circle(&p);
        assert_eq!((line.centre, line.profile), (circle.centre, SectionProfile::Circle));
        // The contact points the fit carries lie on the supports and on the fitted circle, within the fit.
        for side in [0, 1] {
            let (contact, on_circle) = b.definition().carried_contact(&p, side);
            assert!(contact.position.dist(on_circle) < 1e-6, "at {u}, side {side}");
            let exact = b.section_at(u).expect("a cross section").contacts[side].position;
            assert!(contact.position.dist(exact) < 1e-6, "at {u}, side {side}");
        }
    }
}

#[test]
fn the_data_of_a_surface_hold_its_core_and_grow_by_its_chunks_only() {
    let b = box_round();
    assert_eq!((b.data().chunks().len(), b.data().core()), (1, 0));
    assert_eq!(b.data().ends(), [Some(DomainLimit::EndOfData); 2]);
    assert_eq!((b.data().length(), b.data().run_outs()[0].is_none()), (0.0, true));
    let wide = b.extended(-1.0, 11.0);
    assert_eq!((wide.data().chunks().len(), wide.data().core()), (3, 1));
    assert!(Arc::ptr_eq(&wide.data().chunks()[1], &b.data().chunks()[0]));
    // The extension rebuilt from its own chunks is the same surface with the same data.
    let again = b.with_chunks(wide.data().chunks().to_vec(), 1, wide.data().ends());
    assert!(again == wide);
    assert_eq!(again.data_range(), wide.data_range());
    for u in [-1.0, 5.0, 11.0] {
        assert_eq!(again.eval(u, 0.3), wide.eval(u, 0.3));
    }
    // The course of the edge reads the definition and the data alike.
    let course = BlendCourse::of(wide.definition(), wide.data());
    assert_eq!(course.eval(-1.0), Vec3::new(-1.0, 0.0, 10.0));
}

#[test]
#[should_panic(expected = "an extension holds the chunks of the data it extends")]
fn data_without_the_chunks_of_the_surface_are_a_violated_precondition() {
    let b = box_round();
    let other = box_round().extended(-1.0, 11.0);
    let _ = b.with_chunks(other.data().chunks().to_vec(), 1, other.data().ends());
}

/// The places a closure of the build is asked at, in their order.
type Asked = std::cell::RefCell<Vec<f64>>;

#[test]
fn the_closures_of_the_build_are_asked_where_the_evaluation_needs_an_exact_cross_section() {
    // The check of the band asks for the exact cross section at each knot in order, up to the first where the band
    // folds: on the box round at every knot, on the folding round up to the fold.
    for (b, u1) in [(box_round(), 10.0), (super::tests::folding().extended(0.0, 6.0), 6.0)] {
        let asked = Asked::default();
        let folds = b.band_folds_with(0.0, u1, |u| {
            asked.borrow_mut().push(u);
            b.section_at(u)
        });
        assert_eq!(folds, b.band_folds(0.0, u1));
        let knots = b.knots(0.0, u1);
        let up_to = folds.map_or(knots.len(), |f| {
            knots.iter().position(|&k| k == f).expect("a fold at a knot") + 1
        });
        assert_eq!(*asked.borrow(), knots[..up_to].to_vec());
    }
    // Where the build has no cross section, nothing is said to fold, and nothing to fold throughout.
    let b = box_round();
    let none = |u: f64| Err(BlendSurfaceError::NoSection(SectionStop::limit(u)));
    assert_eq!(b.band_folds_with(0.0, 10.0, none), None);
    let folding = super::tests::eccentric_tubes(1.0);
    let folds = |u: &f64| folding.band_folds(*u, *u).is_some();
    let stretch: Vec<f64> = folding.knots(0.0, TAU).into_iter().filter(folds).collect();
    let (from, to) = (stretch[0], stretch[stretch.len() - 1]);
    assert!(folding.band_folds_throughout_with(from, to, |u| folding.section_at(u)));
    assert!(!folding.band_folds_throughout_with(from, to, none));
    // The contact curves the fit carries ask for no exact contact point; where its chunks carry the contact points
    // less accurately than the curves need, every place of the fits is asked once, and the curves are those through
    // the exact points.
    let asked = Asked::default();
    let carried = b.contact_pcurves_with(SupportSide::Left, 0.0, 10.0, |u| {
        asked.borrow_mut().push(u);
        b.contact(u, SupportSide::Left)
    });
    assert!(asked.borrow().is_empty());
    assert_eq!(
        carried.expect("the contact curve"),
        b.contact_pcurves(SupportSide::Left, 0.0, 10.0)
            .expect("the contact curve")
    );
    let core = &b.data().chunks()[0];
    let inaccurate = SectionFit::new(
        core.lo(),
        core.hi(),
        core.spline().clone(),
        core.winding(),
        core.error(),
        [2.0 * pm_geometry::CARRIED_CONTACT_ACCURACY; 2],
        core.limit(),
    );
    let lifted = BlendBuild::new(b.definition().clone(), None)
        .expect("the hull of the box round")
        .finished(inaccurate);
    let exact = lifted.contact_pcurves_with(SupportSide::Left, 0.0, 10.0, |u| {
        asked.borrow_mut().push(u);
        b.contact(u, SupportSide::Left)
    });
    let mut places = asked.borrow().clone();
    assert!(!places.is_empty());
    places.sort_by(f64::total_cmp);
    places.dedup();
    assert_eq!(places.len(), asked.borrow().len(), "each place once");
    assert_eq!(
        exact.expect("the contact curve"),
        lifted
            .exact_contact_pcurves(SupportSide::Left, 0.0, 10.0, |u| b.contact(u, SupportSide::Left))
            .expect("the contact curve")
    );
}

#[test]
fn the_closed_forms_of_a_folded_blend_are_its_general_answers() {
    let folded = box_blend(true);
    assert!(folded.procedural().is_none());
    for u in [0.0, 4.0, 12.0] {
        assert_eq!(folded.folded_centre_at(u), folded.centre_at(u));
        for side in [SupportSide::Left, SupportSide::Right] {
            assert_eq!(Ok(folded.folded_contact_at(side, u)), folded.contact_at(side, u));
        }
        assert_eq!(folded.folded_start_places(u), folded.start_places(u));
    }
    assert_eq!(folded.folded_band_folds(0.0), folded.band_folds(0.0, 10.0));
    assert_eq!(
        folded.folded_contact(SupportSide::Left, 0.0),
        folded.contact(SupportSide::Left, 0.0, 10.0)
    );
    assert_eq!(folded.reference_centre(), folded.centre_at(folded.t_ref));
    let (front, top, edge) = box_parts();
    let folds = Surface::folded_blend(
        &BlendSupport::Surface(front.clone(), NormalSide::Negative),
        &BlendSupport::Surface(top.clone(), NormalSide::Negative),
        &Arc::new(BlendSection::circular(Law::Constant(2.0))),
        &edge,
        (0.0, 10.0),
        true,
        BlendStart::Edge([Vec2::ZERO; 2]),
        None,
    );
    assert!(matches!(folds, Some(Ok(b)) if b == folded));
    let declined = Surface::folded_blend(
        &BlendSupport::Surface(front, NormalSide::Negative),
        &BlendSupport::Surface(top, NormalSide::Negative),
        &Arc::new(BlendSection::circular(Law::Constant(2.0))),
        &edge,
        (0.0, 10.0),
        false,
        BlendStart::Edge([Vec2::ZERO; 2]),
        None,
    );
    assert!(declined.is_none());
}

#[test]
fn a_blend_on_its_surface_takes_the_reference_and_the_extension_of_that_surface() {
    let procedural = box_blend(false);
    let b = procedural.procedural().expect("a blend surface").clone();
    let c = b.section_at(0.0).expect("a cross section");
    let again = Blended::with_reference(b.clone(), c);
    assert!(again == procedural);
    assert_eq!(procedural.reference_centre(), b.placement().apply_point(c.ball));
    let wide = procedural.with_extension(b.extended(-1.0, 11.0));
    assert!(wide == procedural.extended(-1.0, 11.0));
    assert_eq!(
        wide.surface.domain(pm_numerics::Box2::unbounded()),
        procedural
            .extended(-1.0, 11.0)
            .surface
            .domain(pm_numerics::Box2::unbounded())
    );
}

#[test]
#[should_panic(expected = "the closed form of a folded blend")]
fn a_closed_form_of_a_blend_surface_is_a_violated_precondition() {
    let _ = box_blend(false).folded_centre_at(1.0);
}

#[test]
#[should_panic(expected = "the closed form of a folded blend")]
fn the_closed_form_of_the_fold_of_a_band_of_a_blend_surface_is_a_violated_precondition() {
    let _ = box_blend(false).folded_band_folds(0.0);
}

#[test]
#[should_panic(expected = "the closed form of a folded blend")]
fn the_closed_form_of_the_start_places_of_a_blend_surface_is_a_violated_precondition() {
    let _ = box_blend(false).folded_start_places(1.0);
}

#[test]
#[should_panic(expected = "the closed form of a folded blend")]
fn the_closed_form_of_a_contact_point_of_a_blend_surface_is_a_violated_precondition() {
    let _ = box_blend(false).folded_contact_at(SupportSide::Left, 1.0);
}

#[test]
#[should_panic(expected = "the closed form of a folded blend")]
fn the_closed_form_of_a_contact_curve_of_a_blend_surface_is_a_violated_precondition() {
    let _ = box_blend(false).folded_contact(SupportSide::Left, 0.0);
}

#[test]
#[should_panic(expected = "a blend takes the extension of its own blend surface")]
fn the_extension_of_another_surface_is_a_violated_precondition() {
    let procedural = box_blend(false);
    let (front, top, edge) = box_parts();
    let other = Surface::blend(
        &BlendSupport::Surface(front, NormalSide::Negative),
        &BlendSupport::Surface(top, NormalSide::Negative),
        &Arc::new(BlendSection::circular(Law::Constant(3.0))),
        &edge,
        0.0,
        10.0,
        false,
        BlendStart::Edge([Vec2::ZERO; 2]),
    )
    .expect("a ball of radius 3");
    let surface = other.procedural().expect("a blend surface").clone();
    let _ = procedural.with_extension(surface);
}
