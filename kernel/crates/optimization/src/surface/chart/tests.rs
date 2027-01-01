//! Conservation and compatibility of the two graph sheets.

use super::*;

#[test]
fn diffusion_preserves_both_sheet_totals_and_stops_at_openings_and_fixed_heights() {
    let chart = Chart {
        frame: Projection {
            axes: [0, 1, 2],
            periodic: false,
            count: [5, 1, 10],
        },
        spans: vec![
            Span {
                ends: [1, 6],
                locked: [false, true],
            },
            Span {
                ends: [3, 5],
                locked: [false, false],
            },
            Span {
                ends: [2, 9],
                locked: [true, false],
            },
            Span::default(),
            Span {
                ends: [4, 8],
                locked: [false, false],
            },
        ],
        cost: 0,
        extra: 0,
        bands: 1,
        opposing: false,
        refine: false,
        mixed: false,
    };
    let h = chart.diffuse();
    assert!(h[0][0] > 1.0 && h[1][1] > 5.0);
    assert_eq!(h[0][1], 6.0);
    assert_eq!(h[2][0], 2.0);
    assert_eq!(h[3], [0.0, 0.0]);
    assert_eq!(h[4], [4.0, 8.0]);
    for end in 0..2 {
        let before: usize = chart.spans.iter().map(|s| s.ends[end]).sum();
        let after: f64 = h.iter().map(|p| p[end]).sum();
        assert!((before as f64 - after).abs() < 1e-12);
    }
}

#[test]
fn incident_columns_need_common_material_and_compatible_interfaces() {
    let mut vertex = Vertex::default();
    let mut include = |ends: [usize; 2]| {
        vertex.include(
            Span {
                ends,
                locked: [false; 2],
            },
            ends.map(|z| z as f64),
        )
    };
    assert!(include([0, 2]).is_some());
    assert!(include([1, 3]).is_some());
    assert!(include([2, 4]).is_none());
    let mut vertex = Vertex::default();
    assert!(vertex.fix(0, 1).is_some());
    assert!(vertex.fix(0, 1).is_some());
    assert!(vertex.fix(0, 2).is_none());
}

#[test]
fn separate_tips_follow_a_common_rim_only_with_a_solid_return_path() {
    let frame = Projection {
        axes: [0, 1, 2],
        count: [2, 2, 6],
        periodic: false,
    };
    let spans = [[0, 6], [0, 6], [0, 2], [4, 6]].map(|ends| Span {
        ends,
        locked: [false; 2],
    });
    let connected = |missing: Option<(usize, usize)>| frame.rim_turn([2, 3], 1, &spans, |i, z| Some((i, z)) != missing);
    assert_eq!(connected(None), Some(Turn::Joined));
    assert_eq!(connected(Some((0, 0))), Some(Turn::Joined));
    assert_eq!(connected(Some((0, 2))), None);
    assert_eq!(connected(Some((1, 4))), None);
    assert_eq!(frame.rim_turn([3, 2], 0, &spans, |_, _| true), Some(Turn::Joined));
    let frame = Projection {
        count: [2, 1, 6],
        ..frame
    };
    assert_eq!(frame.rim_turn([0, 1], 1, &spans[2..], |_, _| true), None);
}

#[test]
fn separate_walls_need_a_shared_gap_and_both_heights_in_the_same_row() {
    let frame = Projection {
        axes: [0, 1, 2],
        count: [2, 3, 16],
        periodic: false,
    };
    let spans = [[0, 16], [0, 16], [1, 3], [12, 14], [0, 16], [0, 16]].map(|ends| Span {
        ends,
        locked: [false; 2],
    });
    let tips = |i, z| match i {
        2 => z == 1 || z == 2,
        3 => z == 12 || z == 13,
        _ => z == 1 || z == 13,
    };
    assert_eq!(frame.rim_turn([2, 3], 1, &spans, tips), Some(Turn::Separate));
    assert_eq!(frame.rim_turn([3, 2], 0, &spans, tips), Some(Turn::Separate));
    let crossing = |i, z| tips(i, z) && !matches!((i, z), (0, 1) | (4, 13));
    assert_eq!(frame.rim_turn([2, 3], 1, &spans, crossing), None);
    for row in [0, 2] {
        let solid = |i, z| i / 2 == row || tips(i, z);
        assert_eq!(frame.rim_turn([2, 3], 1, &spans, solid), Some(Turn::Joined));
    }
}
