//! The fairness of the last fill of a part: how often its curvature swings.
//!
//! One is held to the rate of curvature of an earlier fill, whose surface ends at their common edge; the curve of that
//! edge in the parameter plane wanders by 6·10⁻⁵ mm to both sides of the end. The other is held to the rates of
//! curvature of a lofted and of an extruded Face, which it would not have by itself.

use std::sync::Arc;

use pm_api::file::open_part;
use pm_features::Part;
use pm_geometry::{ParameterAxis, Surface, SurfaceEval};
use pm_numerics::{part_bound, swings_above};
use pm_testing::{BugFiles, COUNTED_SWING, CURVATURE_LINES, CURVATURE_PLACES, curvature_swings, repository_parts};

/// The part whose last fill lies beside an earlier one, below `parts/`.
const FILL: &str = "meownurbs/a-g3-fill-beside-the-end-of-an-earlier-fill-does-not-ring";

/// Where the lines of the fill run whose curvature is judged, as shares of its width from the side opposite to the
/// earlier fill: in the middle, on the way and right beside the common edge.
const LINES: [f64; 3] = [0.5, 0.75, 0.98];

/// The swings of a line that the sides ask for: the curvature across of the earlier fill has three along the common
/// edge.
const ASKED: usize = 3;

/// The part whose last fill lies between a lofted and an extruded Face, below `parts/`.
const BETWEEN: &str = "bugs/report-220236-fill-beside-a-lofted-and-an-extruded-face";

/// The most swings of the mean curvature on all lines across the fill between the two Faces together: two on every
/// line, for the curvature rises beside each Face and falls towards the middle, and a tenth of that for the lines
/// beside the corners, where the sides contradict each other. A fill that rings beside its sides has another one on
/// every second line.
const MOST_ACROSS: usize = 2 * CURVATURE_LINES + CURVATURE_LINES / 5;

/// The part of the file `name` below `parts/`, with every feature built.
fn built(name: &str) -> Part {
    let file = repository_parts().join(format!("{name}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-fair-fills-test"),
        "fair-fills".to_string(),
    ));
    let mut part = open_part(&content, &pm_font::NoFonts, sink).expect("the part reads");
    part.regenerate(0)
        .unwrap_or_else(|failure| panic!("{name} builds: {failure:?}"));
    part
}

#[test]
fn a_fill_held_to_the_rate_of_curvature_of_an_earlier_fill_does_not_ring() {
    let part = built(FILL);
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let fill = state.world().body(*state.bodies().last().expect("a fill"));
    let face = fill.faces().next().expect("a face");
    let Surface::Nurbs(surface) = face.surface() else {
        panic!("a fill is a NURBS, got {:?}", face.surface());
    };
    let range = surface.knot_range();
    for share in LINES {
        let v = range.min.y + (range.max.y - range.min.y) * share;
        let across: Vec<f64> = (0..=CURVATURE_PLACES)
            .map(|k| {
                let u = part_bound(range.min.x, range.max.x, CURVATURE_PLACES, k);
                let d = surface.derivatives(u, v, 2);
                let normal = d.normal().expect("regular");
                let way = normal.cross(d.at(1, 0)).normalized().expect("regular");
                let forms = d.fundamental_forms().expect("regular");
                forms.normal_curvature(d.parameters_of(way).expect("regular"))
            })
            .collect();
        let seen = swings_above(&across, COUNTED_SWING);
        assert!(
            seen.len() <= ASKED,
            "at {share} of the width the curvature across swings by {seen:?}"
        );
    }
}

#[test]
fn a_fill_held_to_the_rates_of_curvature_of_two_faces_does_not_ring_beside_them() {
    let part = built(BETWEEN);
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let fill = state.world().body(*state.bodies().last().expect("a fill"));
    let face = fill.faces().next().expect("a face");
    let across: usize = (0..CURVATURE_LINES)
        .map(|k| curvature_swings(face, ParameterAxis::V, (k as f64 + 0.5) / CURVATURE_LINES as f64))
        .sum();
    assert!(
        across <= MOST_ACROSS,
        "the mean curvature swings {across} times across the fill"
    );
}
