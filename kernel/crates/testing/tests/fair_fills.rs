//! The fairness of a fill: how often the curvature across its side swings along it, on a part whose last fill is held
//! to the rate of curvature of an earlier fill. The surface of that earlier fill ends at their common edge, whose curve
//! in the parameter plane wanders by 6·10⁻⁵ mm to both sides of the end.

use std::sync::Arc;

use pm_api::file::open_part;
use pm_geometry::{Surface, SurfaceEval};
use pm_numerics::{larger_exact, part_bound, smaller_exact, swings};
use pm_testing::{BugFiles, repository_parts};

/// The part, below `parts/`.
const FILL: &str = "meownurbs/a-g3-fill-beside-the-end-of-an-earlier-fill-does-not-ring";

/// Where the lines of the fill run whose curvature is judged, as shares of its width from the side opposite to the
/// earlier fill: in the middle, on the way and right beside the common edge.
const LINES: [f64; 3] = [0.5, 0.75, 0.98];

/// The places along a line: some thirty per span of the fill.
const PLACES: usize = 600;

/// The share of the range of the curvature along a line below which a swing shows in no reflection.
const VISIBLE: f64 = 0.02;

/// The swings of a line that the sides ask for: the curvature across of the earlier fill has three along the common
/// edge.
const ASKED: usize = 3;

#[test]
fn a_fill_held_to_the_rate_of_curvature_of_an_earlier_fill_does_not_ring() {
    let file = repository_parts().join(format!("{FILL}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-fair-fills-test"),
        "fair-fills".to_string(),
    ));
    let mut part = open_part(&content, &pm_font::NoFonts, sink).expect("the part reads");
    part.regenerate(0)
        .unwrap_or_else(|failure| panic!("{FILL} builds: {failure:?}"));
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let fill = state.world().body(*state.bodies().last().expect("a fill"));
    let face = fill.faces().next().expect("a face");
    let Surface::Nurbs(surface) = face.surface() else {
        panic!("a fill is a NURBS, got {:?}", face.surface());
    };
    let range = surface.knot_range();
    for share in LINES {
        let v = range.min.y + (range.max.y - range.min.y) * share;
        let across: Vec<f64> = (0..=PLACES)
            .map(|k| {
                let u = part_bound(range.min.x, range.max.x, PLACES, k);
                let d = surface.derivatives(u, v, 2);
                let normal = d.normal().expect("regular");
                let way = normal.cross(d.at(1, 0)).normalized().expect("regular");
                let forms = d.fundamental_forms().expect("regular");
                forms.normal_curvature(d.parameters_of(way).expect("regular"))
            })
            .collect();
        let reason = "curvatures along one line, the ends of their range";
        let (lo, hi) = across.iter().fold((across[0], across[0]), |(lo, hi), &k| {
            (smaller_exact(lo, k, reason), larger_exact(hi, k, reason))
        });
        let seen: Vec<f64> = swings(&across)
            .into_iter()
            .filter(|swing| *swing > VISIBLE * (hi - lo))
            .collect();
        assert!(
            seen.len() <= ASKED,
            "at {share} of the width the curvature across swings by {seen:?} in the range {lo} to {hi}"
        );
    }
}
