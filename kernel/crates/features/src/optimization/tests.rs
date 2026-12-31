//! A study in a part, resumed after an edit and regenerated from the definition alone.

use super::*;
use crate::move_face_tests::face_facing;
use crate::tests::boxes;
use crate::tool_tests::reference;
use crate::{BaseAxis, Part};

fn specimen() -> (Part, Parameters) {
    let (part, names) = boxes(&[(0.0, 0.0, 20.0, 10.0)]);
    let fixed = reference(&part, &face_facing(part.current(), 0, -Vec3::X));
    let end = reference(&part, &face_facing(part.current(), 0, Vec3::X));
    let source = reference(&part, &names[0]);
    let study = Parameters {
        deferred: false,
        source: Some(source),
        time_seconds: None,
        stiffness_loss: 3.0,
        minimum_feature: None,
        resolution: Resolution::Automatic(0),
        material: Material {
            density: 1000.0,
            strength: 30.0,
            elasticity: solver::Elasticity::Isotropic {
                young: 2000.0,
                poisson: 0.0,
            },
        },
        regions: vec![MaterialRegion {
            keep: true,
            selection: Selection::Faces(vec![fixed.clone()], 1.0),
        }],
        shapes: vec![ShapeConstraint::Extrude(Direction::Axis(
            AxisChoice::Base(BaseAxis::Z),
            false,
        ))],
        fixtures: vec![vec![fixed]],
        loads: vec![Load {
            faces: vec![end],
            loading: Loading::Force(Vec3::Y),
            magnitude: Measure {
                value: 5.0,
                unit: Unit::Newton,
            },
        }],
        limits: vec![
            Maximum::Mass(Measure {
                value: 70.0,
                unit: Unit::Percent,
            }),
            Maximum::Stress(Measure {
                value: 100.0,
                unit: Unit::Percent,
            }),
            Maximum::Displacement(Measure {
                value: 1.0,
                unit: Unit::Inch,
            }),
        ],
    };
    (part, study)
}

fn feature(part: &mut Part, parameters: Parameters) -> Feature {
    let name = part.new_feature_name(Token::OptimizeTopology);
    Feature::OptimizeTopology(Box::new(OptimizationFeature::new(name, parameters)))
}

fn edited() -> OptimizationCages {
    let matched = |n| SubdDefinition {
        cage: Arc::new(pm_subd::Cage::new()),
        matches: vec![crate::SubdMatch {
            chain: vec![1, 2],
            target: vec![Reference::restore(
                EntityKind::Edge,
                Name::numbered(None, Token::Line, n),
            )],
            continuity: pm_subd::MatchContinuity::G0,
        }],
    };
    OptimizationCages {
        profile: matched(1),
        thickness: Some(matched(2)),
    }
}

#[test]
fn explicit_cages_hold_their_own_references_and_exclude_solver_checkpoints() {
    let (mut part, parameters) = specimen();
    let Feature::OptimizeTopology(mut study) = feature(&mut part, parameters) else {
        unreachable!()
    };
    let before = study.references().len();
    study.set_checkpoint(Arc::from([1_u8, 2]));
    assert!(study.checkpoint().is_some());
    assert!(study.edited_cages().is_none());
    study.set_edited_cages(edited());
    assert!(study.checkpoint().is_none());
    study.set_checkpoint(Arc::from([3_u8]));
    assert!(study.checkpoint().is_none());
    let saved = study.edited_cages().unwrap();
    let references = study.references();
    assert_eq!(references.len(), before + 2);
    assert_eq!(references[before], &saved.profile.matches[0].target[0]);
    assert_eq!(
        references[before + 1],
        &saved.thickness.as_ref().unwrap().matches[0].target[0]
    );
    let replacement = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Line, 3));
    study.set_reference(before + 1, replacement.clone());
    assert_eq!(study.references()[before + 1], &replacement);
}

#[test]
#[should_panic(expected = "a setup has no result to edit")]
fn a_deferred_study_cannot_have_edited_geometry() {
    let (mut part, mut parameters) = specimen();
    parameters.deferred = true;
    let Feature::OptimizeTopology(mut study) = feature(&mut part, parameters) else {
        unreachable!()
    };
    study.set_edited_cages(edited());
}

#[test]
fn the_feature_adds_a_named_solid_and_reports_only_in_its_own_state() {
    let (mut part, study) = specimen();
    assert!(part.features()[0].start_optimization(part.current()).unwrap().is_none());
    let f = feature(&mut part, study);
    let Feature::OptimizeTopology(ref definition) = f else {
        unreachable!()
    };
    assert_eq!(definition.parameters().loads[0].magnitude.value, 5.0);
    assert_eq!(definition.references().len(), 4);
    let mut run = f.start_optimization(part.current()).unwrap().unwrap();
    let first = run.advance().unwrap();
    assert_eq!(first.iteration, 1);
    let at = part.insert(f);
    part.update_with_optimization(Some(run)).unwrap();
    let state = part.current();
    let report = state.optimization().unwrap();
    assert_eq!(report.solution.history[0], first);
    assert_eq!(state.bodies().len(), 2);
    assert!(state.bodies().contains(&report.source));
    assert_ne!(report.body, report.source);
    assert!(report.solution.mass <= report.solution.best.original_mass * 0.7);
    let name = state.world().body(report.body).name().clone();
    let best = report.solution.best;
    part.set_rollback(at);
    assert_eq!(part.current().bodies().len(), 1);
    assert!(part.current().optimization().is_none());
    part.set_rollback(at + 1);
    part.regenerate(0).unwrap();
    let report = part.current().optimization().unwrap();
    assert_eq!(report.solution.best, best);
    assert_eq!(part.current().world().body(report.body).name(), &name);
}

#[test]
fn a_run_cannot_survive_a_changed_load() {
    let (mut part, mut study) = specimen();
    let original = feature(&mut part, study.clone());
    let mut run = original.start_optimization(part.current()).unwrap().unwrap();
    let first = run.advance().unwrap();
    study.loads[0].magnitude.value *= 2.0;
    let edit = feature(&mut part, study);
    part.insert(edit);
    part.update_with_optimization(Some(run)).unwrap();
    let new = part.current().optimization().unwrap().solution.history[0];
    assert!((new.displacement - first.displacement * 2.0).abs() < 1e-8);
}

#[test]
fn the_feature_reports_invalid_units_and_missing_fixtures_without_adding_a_body() {
    let (mut part, mut study) = specimen();
    study.loads[0].magnitude.unit = Unit::Pound;
    let wrong = feature(&mut part, study.clone());
    assert!(matches!(
        wrong.start_optimization(part.current()),
        Err(FeatureError::Optimization(Failure::Quantity))
    ));
    study.loads[0].magnitude.unit = Unit::PoundForce;
    study.fixtures[0].clear();
    let missing = feature(&mut part, study);
    part.insert(missing);
    assert!(matches!(
        part.update().unwrap_err().error,
        FeatureError::Optimization(Failure::Fixture)
    ));
    assert_eq!(part.current().bodies().len(), 1);
}

#[test]
fn editing_the_history_defers_a_downstream_solve_but_preserves_the_original_version() {
    let (mut part, parameters) = specimen();
    let f = feature(&mut part, parameters);
    let at = part.insert(f);
    part.update().unwrap();
    let original = part.clone();
    let input = part.features()[0].clone();
    part.replace(0, input);
    let Feature::OptimizeTopology(study) = &part.features()[at] else {
        unreachable!()
    };
    assert!(study.parameters().deferred);
    assert!(study.checkpoint().is_none());
    assert_eq!(study.parameters().loads.len(), 1);
    part.update().unwrap();
    assert!(part.current().optimization().is_none());
    assert_eq!(part.current().bodies().len(), 1);
    assert_eq!(original.current().bodies().len(), 2);
    let Feature::OptimizeTopology(original) = &original.features()[at] else {
        unreachable!()
    };
    assert!(!original.parameters().deferred);
    assert!(original.checkpoint().is_some());
}
