//! Prints whose loads and supports cover only a part of a stock Face.

use super::*;
use crate::printing::Printing;
use pm_numerics::MEASURE_ACCURACY;

/// Half width of the bracket along X, half length along the build direction Y and half height.
const HALF: Vec3 = Vec3::new(30.0, 90.0, 60.0);
/// The load pad starts here on the top Face, the two support pads end here on the bed.
const PAD: f64 = 52.5;
const FOOT: f64 = 45.0;
const OVERHANG: f64 = std::f64::consts::FRAC_PI_6;
const SHARE: f64 = 0.23;

/// A console printed along Y. It stands on two pads on the bed and is loaded on the far end
/// of its top Face, which continues below the pad.
fn console() -> (World, Study) {
    let (mut world, mut study) = bar();
    let at = |y: f64, z: f64| Vec3::new(-HALF.x, y, z);
    let corners = vec![
        at(-HALF.y, -HALF.z),
        at(HALF.y, -HALF.z),
        at(HALF.y, HALF.z),
        at(PAD, HALF.z),
        at(-HALF.y, HALF.z),
        at(-HALF.y, FOOT),
        at(-HALF.y, -FOOT),
    ];
    let frame = Frame::new(corners[0], Vec3::X, Vec3::Y).unwrap();
    let source = polygon(&mut world, corners, frame, 2.0 * HALF.x);
    let faces = |normal: Vec3, length: f64| -> Vec<_> {
        world
            .body(source)
            .faces()
            .filter(|f| {
                let area = 2.0 * HALF.x * length;
                (f.area().unwrap() - area).abs() < MEASURE_ACCURACY * area
                    && matches!(f.surface(), Surface::Plane(p) if p.frame().z().dot(normal).abs() > 0.5)
            })
            .map(|f| f.id())
            .collect()
    };
    let feet = faces(Vec3::Y, HALF.z - FOOT);
    let pad = faces(Vec3::Z, HALF.y - PAD);
    assert_eq!((feet.len(), pad.len()), (2, 1));
    study.source = source;
    study.retain = vec![Region::Faces(feet.iter().chain(&pad).copied().collect(), 1.0)];
    study.fixed = feet;
    study.loads = vec![(pad, Action::Force(-Vec3::Z * 100.0))];
    study.material = aluminium();
    study.shapes = vec![
        Shape::Print(Vec3::Y, OVERHANG),
        Shape::Mirror(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap()),
    ];
    study.limits = vec![Limit::MassFraction(SHARE)];
    (world, study)
}

/// The overhang on the bed plane of the console, without the lattice of a study.
fn printing() -> Printing {
    let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).unwrap();
    Printing::new(frame, -HALF.y, 1.0, OVERHANG)
}

/// The openings of a layout for an overhang of 45 degrees have round roofs. Neither a net nor a
/// height field stands without support then, and the search goes on with the next relation.
#[test]
fn a_print_whose_openings_have_no_printable_roof_ends_in_a_smooth_net_without_them() {
    let (world, mut study) = console();
    let steep = std::f64::consts::FRAC_PI_4;
    study.shapes[0] = Shape::Print(Vec3::Y, steep);
    study.resolution = Resolution::Adaptive;
    study.time_seconds = Some(15);
    study.stiffness_loss = 10.0;
    let solution = study.start(&world).unwrap().finish().unwrap();
    let report = &solution.report;
    assert!(report.thickness.is_none(), "the cells of the print formed the solid");
    assert!(report.mass <= SHARE * report.best.original_mass);
    let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).unwrap();
    Printing::new(frame, -HALF.y, 1.0, steep)
        .check(solution.prepared.body(solution.body))
        .unwrap();
}

#[test]
fn a_print_with_a_pad_on_part_of_a_wall_gets_one_smooth_net_that_supports_itself() {
    let (world, mut study) = console();
    study.resolution = Resolution::Adaptive;
    study.time_seconds = Some(15);
    study.stiffness_loss = 10.0;
    let solution = study.start(&world).unwrap().finish().unwrap();
    let report = &solution.report;
    assert!(report.thickness.is_none(), "the cells of the print formed the solid");
    assert!(report.mass <= SHARE * report.best.original_mass);
    // The equilibrium of the net is at least as stiff as the last layout.
    let layout = report.history[report.density_iteration.unwrap() - 1];
    assert!(
        report.best.compliance < 1.02 * layout.compliance,
        "{:?} {layout:?}",
        report.best
    );
    printing().check(solution.prepared.body(solution.body)).unwrap();
    // The controls below the bed stand far enough from it for upright walls at the cut.
    let lowest = report
        .cage
        .vertices()
        .map(|(_, v)| v.position().y)
        .fold(f64::INFINITY, f64::min);
    assert!(lowest < -HALF.y - 2.0, "{lowest}");
    let all: Vec<_> = report.cage.vertices().map(|(_, v)| v.position()).collect();
    for p in &all {
        assert!(all.iter().any(|q| q.dist(Vec3::new(-p.x, p.y, p.z)) < 1e-6), "{p:?}");
    }
    let restored = study.restore(&world, &report.checkpoint).unwrap();
    assert_eq!(restored.report.best, report.best);
}

#[test]
fn the_height_field_of_a_mirrored_print_spans_a_wall_with_a_pad_on_its_upper_part() {
    let (mut world, mut study) = console();
    study.resolution = Resolution::Volume(27.0);
    let mut domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let (rules, initial) = crate::design::Rules::new(&mut domain, &system).unwrap();
    // A flange below the pad and a web that shortens towards the free side.
    let material: Vec<_> = domain
        .centers
        .iter()
        .zip(&domain.required)
        .map(|(p, &required)| required || p.z > 48.0 || p.x.abs() < 9.0 && p.y < p.z + 40.0)
        .collect();
    let mut design = rules.restore(&domain.grid, &initial, &material).unwrap();
    design
        .set_level(&rules, |g| Some(if material[g.cells[0]] { 1.0 } else { 0.0 }))
        .unwrap();
    let (id, ..) = domain.trimmed(&design, &mut world, None).unwrap();
    let body = world.body(id);
    printing().check(body).unwrap();
    let mass = body.measure().unwrap().mass.unwrap();
    let volume = design.mass / domain.kg_per_volume;
    assert!((mass.volume - volume).abs() < 0.05 * volume, "{} {volume}", mass.volume);
    assert!(mass.centroid.x.abs() < 1e-6, "{:?}", mass.centroid);
    // The stock plane is one Face over the pad and the free stretch below it.
    let top = world.face(planar(&world, id, Vec3::Z));
    assert!(top.area().unwrap() > 2.0 * HALF.x * (HALF.y - PAD));
}
