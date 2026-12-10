//! Tests of the wire form of interference detection: the views of a meeting and the codes of its failures. The
//! requests themselves are tested on a session in the tests of the crate.

use pm_arena::Id;
use pm_naming::{Name, Token};
use pm_numerics::{Box3, SolveError, Vec3};
use pm_operations::{BooleanError, Contact, Meeting, SharedVolume, Undecided};
use pm_protocol::interference::{ContactView, MeetingView};
use pm_topology::BodyId;

use super::*;
use crate::errors::request_error;
use crate::names::NameTable;
use pm_protocol::ErrorView;
use pm_protocol::error::RequestError;

/// A shared volume of 24 mm³ about (9, 8.5, 8).
fn volume() -> SharedVolume {
    SharedVolume {
        volume: 24.0,
        centroid: Vec3::new(9.0, 8.5, 8.0),
        bounds: Box3::new(Vec3::new(8.0, 7.0, 6.0), Vec3::new(10.0, 10.0, 10.0)),
    }
}

/// The error of the one view of an undecided meeting.
fn undecided_error(meeting: &Meeting, names: &mut NameTable) -> ErrorView {
    match meeting_views(meeting, names).as_slice() {
        [MeetingView::Undecided { error }] => error.clone(),
        other => panic!("one undecided view, got {other:?}"),
    }
}

#[test]
fn a_meeting_is_a_view_per_kind_it_has() {
    let mut names = NameTable::new();
    let both = Meeting::Decided {
        shared: Some(volume()),
        contact: Some(Contact::Area { area: 50.0 }),
    };
    assert_eq!(
        meeting_views(&both, &mut names),
        vec![
            MeetingView::Interference {
                volume: 24.0,
                centroid: [9.0, 8.5, 8.0],
                min: [8.0, 7.0, 6.0],
                max: [10.0, 10.0, 10.0],
            },
            MeetingView::Contact {
                contact: ContactView::Area { area: 50.0 }
            },
        ]
    );
    let touch = Meeting::Decided {
        shared: None,
        contact: Some(Contact::Curve { length: 10.0 }),
    };
    assert_eq!(
        meeting_views(&touch, &mut names),
        vec![MeetingView::Contact {
            contact: ContactView::Curve { length: 10.0 }
        }]
    );
    let point = Meeting::Decided {
        shared: None,
        contact: Some(Contact::Point),
    };
    assert_eq!(
        meeting_views(&point, &mut names),
        vec![MeetingView::Contact {
            contact: ContactView::Point
        }]
    );
}

#[test]
fn an_undecided_pair_carries_the_code_of_the_boolean_with_its_objects_and_place() {
    let mut names = NameTable::new();
    let body = Name::numbered(None, Token::Body, 3);
    let failed = Meeting::Undecided(Undecided::Classification {
        error: BooleanError::OpenOperand(BodyId::from_index(0)),
        objects: vec![body.clone()],
        position: Some(Vec3::new(1.0, 2.0, 3.0)),
    });
    let error = undecided_error(&failed, &mut names);
    assert_eq!(error.code, "Interference.Undecided.Operation.Boolean.OpenOperand");
    assert_eq!(error.objects, vec![names.id(&body)]);
    assert_eq!(error.position, Some([1.0, 2.0, 3.0]));
    let tolerance = Meeting::Undecided(Undecided::Classification {
        error: BooleanError::ToleranceExceeded(Vec3::ZERO, 0.01),
        objects: Vec::new(),
        position: Some(Vec3::ZERO),
    });
    let error = undecided_error(&tolerance, &mut names);
    assert_eq!(error.code, "Interference.Undecided.Operation.Boolean.ToleranceExceeded");
    assert_eq!(error.numbers, vec![0.01]);
    let unmeasured = Meeting::Undecided(Undecided::Measure(SolveError::NotConverged));
    let error = undecided_error(&unmeasured, &mut names);
    assert_eq!(error.code, "Interference.Undecided.Measure");
}

#[test]
fn a_refused_request_of_interference_has_its_code() {
    let mut names = NameTable::new();
    let sheet = Name::numbered(None, Token::Body, 7);
    let refusal = Refusal::Interference(InterferenceRefusal::NotSolid(sheet.clone()));
    let RequestError::Refused { error } = request_error(&refusal, &mut names) else {
        panic!("a refusal for a reason of the model")
    };
    assert_eq!(error.code, "Interference.NotSolid");
    assert_eq!(error.objects, vec![names.id(&sheet)]);
    let undecided = Refusal::Interference(InterferenceRefusal::Undecided(Undecided::Measure(
        SolveError::NotConverged,
    )));
    let RequestError::Refused { error } = request_error(&undecided, &mut names) else {
        panic!("a refusal for a reason of the model")
    };
    assert_eq!(error.code, "Interference.Undecided.Measure");
}
