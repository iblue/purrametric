//! Optimization through session messages, from a preview to the displayed solution in a reopened file.

use pm_protocol::optimization::*;

use super::*;

fn study(ui: &mut Ui) -> OptimizationSpec {
    let (_, _, views) = block(ui, 20.0);
    let source = views[0].bodies[0].name;
    let base = face_named(ui, &views[0], "Start(");
    let end = face_named(ui, &views[0], "End(");
    OptimizationSpec {
        deferred: false,
        source: Some(source),
        time_seconds: None,
        stiffness_loss: 3.0,
        minimum_feature: None,
        legacy_load_offset: 0.0,
        resolution: VoxelResolution::Automatic { level: 0 },
        density: 2700.0,
        strength: 260.0,
        elasticity: ElasticitySpec::Isotropic {
            young: 70000.0,
            poisson: 0.3,
        },
        regions: vec![MaterialRegionSpec::Faces {
            keep: true,
            faces: vec![base],
            offset: 0.8,
        }],
        shapes: vec![ShapeConstraintSpec::Extrude {
            direction: ManufacturingDirection::Axis {
                axis: AxisChoice::Base { axis: BaseAxis::X },
                flip: false,
            },
        }],
        fixtures: vec![vec![base]],
        loads: vec![LoadSpec {
            faces: vec![end],
            loading: LoadingSpec::Force {
                vector: [0.0, 1.0, 0.0],
            },
            magnitude: EngineeringValue {
                value: 8.0,
                unit: EngineeringUnit::PoundForce,
            },
        }],
        limits: vec![
            OptimizationLimit::Mass {
                maximum: EngineeringValue {
                    value: 70.0,
                    unit: EngineeringUnit::Percent,
                },
            },
            OptimizationLimit::Stress {
                maximum: EngineeringValue {
                    value: 12.0,
                    unit: EngineeringUnit::Ksi,
                },
            },
            OptimizationLimit::Displacement {
                maximum: EngineeringValue {
                    value: 0.05,
                    unit: EngineeringUnit::Inch,
                },
            },
        ],
    }
}

fn insert(study: &OptimizationSpec) -> FeatureEdit {
    FeatureEdit::Insert {
        spec: FeatureSpec::OptimizeTopology {
            study: Box::new(study.clone()),
        },
        expressions: Vec::new(),
    }
}

fn verify_fields(ui: &mut Ui, feature: NameId, view: ViewKind, body: &pm_protocol::model::BodyView) {
    let (reply, header, bytes) = ui.send_raw(RequestBody::OptimizationMap { feature, view });
    let ReplyResult::Ok {
        body: ReplyBody::OptimizationMap { faces },
    } = reply.result
    else {
        panic!("a field map")
    };
    assert_eq!(faces.len(), body.faces.len());
    let mut peaks = [0.0f32; 2];
    let mut fixed = false;
    for (i, face) in faces.iter().enumerate() {
        assert!(body.faces.contains(&face.face));
        let buffers = &header["result"]["body"]["faces"][i];
        let levels = u8s(&bytes, &buffers["levels"]);
        let values = f32s(&bytes, &buffers["values"]);
        assert_eq!(
            values.len(),
            2 * levels.iter().map(|&l| pm_analysis::lattice_nodes(l)).sum::<usize>()
        );
        for pair in values.as_chunks::<2>().0 {
            for j in 0..2 {
                assert!(pair[j].is_finite() && pair[j] >= 0.0);
                peaks[j] = peaks[j].max(pair[j]);
            }
            fixed |= pair[1] < 1e-10;
        }
    }
    assert!(peaks[0] > 0.0 && peaks[1] > 0.0 && fixed);
}

#[test]
fn cancel_resume_commit_undo_redo_and_reopen_one_study() {
    let mut ui = Ui::new();
    let definition = study(&mut ui);
    let edit = insert(&definition);
    let ReplyBody::OptimizationGuides {
        guides: Some(g),
        error: None,
    } = ui.send(RequestBody::OptimizationGuides { edit: edit.clone() })
    else {
        panic!("study guides")
    };
    assert!(g.lines.iter().any(|line| line.mark == OptimizationMark::Fixed));
    assert!(g.lines.iter().any(|line| line.mark == OptimizationMark::Load));
    let advance = || RequestBody::AdvanceOptimization {
        edit: edit.clone(),
        quality: None,
        section: Some(ElementSection {
            side: ElementSide::Shortest,
            position: 0.5,
        }),
    };
    let first = ui.send(advance());
    assert!(
        matches!(first, ReplyBody::OptimizationProgress {progress,mesh:Some(_),stage:OptimizationStage::Layout,net:None,elements:Some(ref sizes)}
            if progress.iteration == 1
                && sizes.iter().map(|e| e.count).sum::<u32>() == progress.cells
                && sizes.windows(2).all(|pair| pair[0].size > pair[1].size))
    );
    ui.send(RequestBody::EndPreview);
    assert_eq!(ui.send(advance()), first);
    let mut steps = 1;
    let (preview, views, _) = loop {
        match ui.send(advance()) {
            ReplyBody::OptimizationProgress {
                progress,
                mesh: Some(_),
                stage,
                net,
                ..
            } => {
                if progress.iteration == steps {
                    assert!(matches!(stage, OptimizationStage::Fit | OptimizationStage::Trim));
                    let Some(net) = net else { continue };
                    assert!(net.edges.iter().flatten().all(|&i| (i as usize) < net.points.len()));
                    continue;
                }
                steps += 1;
                assert_eq!(progress.iteration, steps);
                assert!(progress.rounds > 0 && steps <= progress.total);
            }
            result => break previewed(result),
        }
    };
    let feature = &preview.features[2];
    assert_eq!(feature.status, FeatureStatus::Ok);
    assert_eq!(ui.text(feature.name), "OptimizeTopology 1");
    assert!(steps > 1);
    let report = feature.optimization.as_ref().unwrap();
    assert!(report.history.len() >= steps as usize);
    assert!(report.mass <= report.best.original_mass * 0.7);
    let result = views[0].bodies.iter().find(|b| b.name == report.body).unwrap();
    assert!(result.solid);
    assert_eq!(
        feature.optimization_cages,
        Some(OptimizationCagesView {
            thickness: false,
            edited: false
        })
    );
    assert_eq!(views[0].bodies.len(), 2);
    verify_fields(&mut ui, feature.name, ViewKind::Preview, result);
    ui.send(RequestBody::EndPreview);
    let (committed, _) = part(ui.send(RequestBody::Edit { edit, quality: None }));
    assert_eq!(&committed.features[2], feature);
    verify_fields(&mut ui, feature.name, ViewKind::Main, result);
    let (undone, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(undone.features.len(), 2);
    assert_eq!(views[0].bodies.len(), 1);
    let (redone, _) = part(ui.send(RequestBody::Redo { quality: None }));
    assert_eq!(&redone.features[2], feature);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a part file")
    };
    let (opened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(&opened.features[2], feature);
    verify_fields(&mut ui, feature.name, ViewKind::Main, result);
}

/// The saved definition includes the current editor state but no temporary previews.
fn saved_part(ui: &mut Ui) -> String {
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("an open part")
    };
    content
}

#[test]
fn the_result_cage_is_native_and_edits_survive_undo_save_and_a_load_change() {
    use super::subd_session::vertex;
    use pm_protocol::subd::SubdOp;
    let mut ui = Ui::new();
    let setup = study(&mut ui);
    let (initial, _) = part(ui.send(RequestBody::Edit {
        edit: insert(&setup),
        quality: None,
    }));
    let feature = initial.features[2].name;
    let saved = saved_part(&mut ui);
    let open = |thickness| RequestBody::OpenSubd {
        feature,
        thickness,
        quality: None,
    };
    assert!(matches!(ui.refused(open(Some(true))), RequestError::BadRequest { .. }));
    let ReplyBody::Subd { subd, .. } = ui.send(open(None)) else {
        panic!("the optimized cage")
    };
    assert_eq!(subd.feature, feature);
    assert!(!subd.can_undo);
    assert_eq!(saved_part(&mut ui), saved);
    let freeze = || RequestBody::EditSubd {
        ops: vec![SubdOp::Freeze {
            vertices: vec![vertex(1)],
        }],
        quality: None,
    };
    ui.send(freeze());
    let drawn = saved_part(&mut ui);
    let mut stored: serde_json::Value = serde_json::from_str(&drawn).unwrap();
    let edited = &stored["features"][2];
    assert!(edited.get("optimizationResult").is_none());
    assert_eq!(edited["content"]["profile"]["cage"]["vertices"][0]["frozen"], true);
    ui.send(RequestBody::CancelSubd { quality: None });
    assert_eq!(saved_part(&mut ui), saved);
    ui.send(open(None));
    ui.send(freeze());
    let ReplyBody::SubdClosed {
        part: Some(rebuilt),
        views,
        ..
    } = ui.send(RequestBody::FinishSubd { quality: None })
    else {
        panic!("one history step for the edited cage")
    };
    let edited = &rebuilt.features[2];
    assert_eq!(edited.status, FeatureStatus::Ok);
    assert_eq!(
        edited.optimization_cages,
        Some(OptimizationCagesView {
            thickness: false,
            edited: true
        })
    );
    let report = edited.optimization.as_ref().unwrap();
    let body = views[0].bodies.iter().find(|b| b.name == report.body).unwrap();
    verify_fields(&mut ui, feature, ViewKind::Main, body);
    let (undo, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(undo.features, initial.features);
    let (redo, _) = part(ui.send(RequestBody::Redo { quality: None }));
    assert_eq!(redo.features, rebuilt.features);
    let edited_file = saved_part(&mut ui);
    let (restored, _) = part(ui.send(RequestBody::OpenPart {
        content: edited_file,
        quality: None,
    }));
    assert_eq!(restored.features, rebuilt.features);
    stored["features"][2]["spec"]["study"]["loads"][0]["magnitude"]["value"] = serde_json::json!(4.0);
    let (changed, _) = part(ui.send(RequestBody::OpenPart {
        content: stored.to_string(),
        quality: None,
    }));
    let fresh = changed.features[2].optimization.as_ref().unwrap();
    assert_eq!(fresh.mass, report.mass);
    assert!((fresh.best.displacement * 2.0 - report.best.displacement).abs() < 1e-10);
}

#[test]
fn a_failed_cage_edit_keeps_its_definition_but_no_equilibrium() {
    use super::subd_session::face;
    use pm_protocol::subd::SubdOp;
    let mut ui = Ui::new();
    let setup = study(&mut ui);
    let (initial, _) = part(ui.send(RequestBody::Edit {
        edit: insert(&setup),
        quality: None,
    }));
    let feature = initial.features[2].name;
    let open = || RequestBody::OpenSubd {
        feature,
        thickness: None,
        quality: None,
    };
    ui.send(open());
    ui.send(RequestBody::EditSubd {
        ops: vec![SubdOp::Delete {
            elements: vec![face(1)],
        }],
        quality: None,
    });
    let ReplyBody::SubdClosed {
        part: Some(rebuilt), ..
    } = ui.send(RequestBody::FinishSubd { quality: None })
    else {
        panic!("a failed edit remains part of the feature tree")
    };
    let edited = &rebuilt.features[2];
    assert!(matches!(edited.status, FeatureStatus::Failed { .. }));
    assert!(edited.optimization.is_none());
    assert_eq!(
        edited.optimization_cages,
        Some(OptimizationCagesView {
            thickness: false,
            edited: true
        })
    );
    let content = saved_part(&mut ui);
    let (restored, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(restored.features[2].optimization_cages, edited.optimization_cages);
    assert!(restored.features[2].optimization.is_none());
    assert!(matches!(ui.send(open()), ReplyBody::Subd { .. }));
    assert!(matches!(
        ui.send(RequestBody::CancelSubd { quality: None }),
        ReplyBody::SubdClosed { part: None, .. }
    ));
}

#[test]
fn the_profile_and_thickness_can_be_repaired_independently() {
    use super::subd_session::vertex;
    use pm_protocol::subd::SubdOp;

    let mut ui = Ui::new();
    let setup = study(&mut ui);
    let (initial, _) = part(ui.send(RequestBody::Edit {
        edit: insert(&setup),
        quality: None,
    }));
    let open = |feature, thickness| RequestBody::OpenSubd {
        feature,
        thickness: Some(thickness),
        quality: None,
    };
    let freeze = |number| RequestBody::EditSubd {
        ops: vec![SubdOp::Freeze {
            vertices: vec![vertex(number)],
        }],
        quality: None,
    };
    ui.send(open(initial.features[2].name, false));
    ui.send(freeze(1));
    let mut file: serde_json::Value = serde_json::from_str(&saved_part(&mut ui)).unwrap();
    ui.send(RequestBody::CancelSubd { quality: None });

    // A second control net with the same vertex numbers and a study that cannot solve.
    let study = &mut file["features"][2];
    study["content"]["thickness"] = study["content"]["profile"].clone();
    study["spec"]["study"]["fixtures"] = serde_json::json!([]);
    let (failed, _) = part(ui.send(RequestBody::OpenPart {
        content: file.to_string(),
        quality: None,
    }));
    let feature = &failed.features[2];
    assert!(matches!(feature.status, FeatureStatus::Failed { .. }));
    assert_eq!(
        feature.optimization_cages,
        Some(OptimizationCagesView {
            thickness: true,
            edited: true
        })
    );
    for (thickness, number) in [(true, 2), (false, 3)] {
        ui.send(open(feature.name, thickness));
        ui.send(freeze(number));
        ui.send(RequestBody::FinishSubd { quality: None });
    }
    let model = crate::file::open_part(&saved_part(&mut ui), &pm_font::NoFonts, Arc::new(Count::default())).unwrap();
    let pm_features::Feature::OptimizeTopology(study) = &model.features()[2] else {
        unreachable!()
    };
    let controls = study.edited_cages().unwrap();
    for (definition, flags) in [
        (&controls.profile, [true, false, true]),
        (controls.thickness.as_ref().unwrap(), [true, true, false]),
    ] {
        let cage = &definition.cage;
        for (number, frozen) in (1..).zip(flags) {
            assert_eq!(cage.vertex(cage.vertex_by_number(number).unwrap()).is_frozen(), frozen);
        }
    }
}

#[test]
fn invalid_units_are_an_editable_feature_failure() {
    let mut ui = Ui::new();
    let mut input = study(&mut ui);
    input.loads[0].magnitude.unit = EngineeringUnit::Pound;
    let (p, v, _) = previewed(ui.send(RequestBody::AdvanceOptimization {
        edit: insert(&input),
        quality: None,
        section: None,
    }));
    let FeatureStatus::Failed { error } = &p.features[2].status else {
        panic!("a force must have units of force")
    };
    assert_eq!(error.code, "Optimization.Quantity");
    assert!(p.features[2].optimization.is_none());
    assert_eq!(v[0].bodies.len(), 1);
}

#[test]
fn deferred_studies_survive_missing_picks_and_invalid_values_without_an_equilibrium() {
    let mut ui = Ui::new();
    let mut setup = study(&mut ui);
    setup.deferred = true;
    setup.source = None;
    setup.loads[0].loading = LoadingSpec::Circle { edge: None };
    setup.fixtures[0].clear();
    setup.density = 0.0;
    let (p, v) = part(ui.send(RequestBody::Edit {
        edit: insert(&setup),
        quality: None,
    }));
    assert_eq!(v[0].bodies.len(), 1);
    let feature = &p.features[2];
    assert_eq!(feature.status, FeatureStatus::Ok);
    assert!(feature.optimization.is_none());
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("saved setup")
    };
    let (opened, v) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(&opened.features[2], feature);
    assert_eq!(v[0].bodies.len(), 1);
    let FeatureSpec::OptimizeTopology { study } = &opened.features[2].spec else {
        panic!("setup")
    };
    assert_eq!(**study, setup);
}

fn saved_solution(feature: &pm_features::Feature) -> Option<&[u8]> {
    let pm_features::Feature::OptimizeTopology(study) = feature else {
        panic!("the study is the last feature")
    };
    study.checkpoint()
}

fn regenerate_with_result(content: &str, hit: bool) {
    let mut model = crate::file::open_part(content, &pm_font::NoFonts, Arc::new(Count::default())).unwrap();
    let before = model.features().last().unwrap().clone();
    model.regenerate(0).unwrap();
    let after = model.features().last().unwrap();
    let pm_features::Feature::OptimizeTopology(study) = after else {
        panic!("expected a study");
    };
    assert_eq!(study.parameters().deferred, !hit);
    assert_eq!(model.current().optimization().is_some(), hit);
    if hit {
        let saved = saved_solution(after).expect("a matching result is restored");
        assert!(!saved.is_empty());
        assert!(saved_solution(&before).is_some_and(|prior| std::ptr::eq(saved, prior)));
        assert_eq!(crate::file::write_feature(&before), crate::file::write_feature(after));
    } else {
        assert!(saved_solution(after).is_none());
        assert_eq!(model.current().bodies().len(), 1);
    }
}

#[test]
fn opening_a_part_restores_only_a_checked_equilibrium_and_leaves_other_studies_deferred() {
    let mut ui = Ui::new();
    let setup = study(&mut ui);
    let (p, _) = part(ui.send(RequestBody::Edit {
        edit: insert(&setup),
        quality: None,
    }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a part file")
    };
    let mut json: serde_json::Value = serde_json::from_str(&content).unwrap();
    let item = &mut json["features"][2];
    let encoded = item["optimizationResult"].as_str().unwrap().to_owned();
    assert!(!encoded.is_empty());
    regenerate_with_result(&content, true);
    for value in [
        serde_json::Value::Null,
        serde_json::json!({"unknown":1}),
        serde_json::json!("?"),
        serde_json::json!("AAAA"),
    ] {
        json["features"][2]["optimizationResult"] = value;
        regenerate_with_result(&json.to_string(), false);
    }
    let item = &mut json["features"][2];
    item["optimizationResult"] = serde_json::Value::String(encoded);
    item["spec"]["study"]["loads"][0]["magnitude"]["value"] = serde_json::json!(4.0);
    regenerate_with_result(&json.to_string(), false);
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: json.to_string(),
        quality: None,
    }));
    assert!(p.features[2].optimization.is_some());
    assert!(opened.features[2].optimization.is_none());
    let FeatureSpec::OptimizeTopology { study } = &opened.features[2].spec else {
        panic!("the study remains editable");
    };
    assert!(study.deferred);
    assert_eq!(study.loads[0].magnitude.value, 4.0);
}

#[test]
fn the_timed_split_face_study_refines_beyond_its_original_sampling() {
    let source = include_str!("../../../../parts/bugs/adaptive-bracket.part.json");
    let mut model = crate::file::open_part(source, &pm_font::NoFonts, Arc::new(Count::default())).unwrap();
    model.regenerate(0).unwrap();
    let feature = model.features().last().unwrap();
    let pm_features::Feature::OptimizeTopology(study) = feature else {
        panic!("the final feature is the saved study");
    };
    assert_eq!(study.parameters().time_seconds, Some(180));
    assert_eq!(study.parameters().minimum_feature, Some(1.0));
    assert_eq!(study.parameters().regions.len(), 1);
    let mut run = feature.start_optimization(model.current()).unwrap().unwrap();
    // The full reference solve precedes the density steps. Ten steps
    // complete the first adaptation window of the layout schedule.
    run.advance().unwrap();
    let first = run.advance().unwrap();
    let mut update = first;
    while update.iteration < 11 && update.splits == 0 {
        assert_eq!(run.preview_stage().0, pm_features::optimization::solver::Stage::Layout);
        update = run.advance().unwrap();
    }
    assert!(update.splits > 0, "{update:?}");
    let refined = run.advance().unwrap();
    assert!(refined.cells > first.cells && refined.cells > 1400, "{refined:?}");
    assert_eq!(refined.cells + 7 * update.merges, update.cells + 7 * update.splits);
}
