//! The codes an import can send: one value of every variant of its failure is mapped, and the codes are those the UI
//! has a text for in each language.

use pm_exchange::{ImportCell, StepError, SyntaxError};
use pm_features::{FeatureError, ImportFailure};
use pm_geometric_algorithms::IntersectionError;
use pm_geometry::NurbsError;
use pm_numerics::Vec3;
use pm_operations::ImportError;

use crate::errors::error_view;
use crate::names::NameTable;

/// The code and the numbers of the failure of an import.
fn view(failure: ImportFailure) -> (String, Vec<f64>) {
    let view = error_view(&FeatureError::Import(failure), &mut NameTable::default());
    (view.code, view.numbers)
}

#[test]
fn every_failure_of_an_import_has_its_code_and_its_numbers() {
    let step = |error: StepError| view(ImportFailure::Step(error));
    let import = |error: ImportError| step(StepError::Import(error));
    let found = [
        view(ImportFailure::Invalid {
            body: 1,
            findings: Vec::new(),
        }),
        step(StepError::Syntax(SyntaxError {
            offset: 12,
            expected: "a token",
        })),
        step(StepError::Missing(7)),
        step(StepError::Malformed(7, "a point")),
        step(StepError::Unsupported(7, "SURFACE_OF_LINEAR_EXTRUSION".to_string())),
        step(StepError::Units("no length unit")),
        step(StepError::NoBody),
        step(StepError::Nurbs(7, NurbsError::NotClamped)),
        import(ImportError::VertexOffCurve { edge: 3, distance: 0.5 }),
        import(ImportError::EmptyEdge(3)),
        import(ImportError::UnsupportedCurve(3)),
        import(ImportError::UnsupportedSurface(4)),
        import(ImportError::Seam(4)),
        import(ImportError::NonManifold(3)),
        import(ImportError::Fit {
            face: 4,
            error: IntersectionError::NotConverged(Vec3::ZERO),
        }),
        import(ImportError::Unbounded(4)),
        import(ImportError::OutsideModel { coordinate: 1e6 }),
        import(ImportError::OutOfTolerance {
            cell: ImportCell::Body(0),
            deviation: 0.5,
        }),
        import(ImportError::OutOfTolerance {
            cell: ImportCell::Face(4),
            deviation: 0.5,
        }),
        import(ImportError::OutOfTolerance {
            cell: ImportCell::Edge(3),
            deviation: 0.5,
        }),
        import(ImportError::OutOfTolerance {
            cell: ImportCell::Vertex(2),
            deviation: 0.5,
        }),
    ];
    let expected: [(&str, &[f64]); 21] = [
        ("Import.Invalid", &[1.0, 0.0]),
        ("Import.Step.Syntax", &[12.0]),
        ("Import.Step.Missing", &[7.0]),
        ("Import.Step.Malformed", &[7.0]),
        ("Import.Step.Unsupported", &[7.0]),
        ("Import.Step.Units", &[]),
        ("Import.Step.NoBody", &[]),
        ("Import.Step.Nurbs", &[7.0]),
        ("Import.Step.Import.VertexOffCurve", &[3.0, 0.5]),
        ("Import.Step.Import.EmptyEdge", &[3.0]),
        ("Import.Step.Import.UnsupportedCurve", &[3.0]),
        ("Import.Step.Import.UnsupportedSurface", &[4.0]),
        ("Import.Step.Import.Seam", &[4.0]),
        ("Import.Step.Import.NonManifold", &[3.0]),
        ("Import.Step.Import.Fit", &[4.0]),
        ("Import.Step.Import.Unbounded", &[4.0]),
        ("Import.Step.Import.OutsideModel", &[1e6, 5e5]),
        ("Import.Step.Import.OutOfTolerance.Body", &[0.0, 0.5]),
        ("Import.Step.Import.OutOfTolerance.Face", &[4.0, 0.5]),
        ("Import.Step.Import.OutOfTolerance.Edge", &[3.0, 0.5]),
        ("Import.Step.Import.OutOfTolerance.Vertex", &[2.0, 0.5]),
    ];
    let expected: Vec<(String, Vec<f64>)> = expected
        .iter()
        .map(|(code, numbers)| (code.to_string(), numbers.to_vec()))
        .collect();
    assert_eq!(found.to_vec(), expected);
}
