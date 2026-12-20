//! Bugs of the kernel and the boundary that catches them.
//!
//! The kernel fails in two ways. A **failure** (the geometry cannot do it, the input does not fit, a reference is
//! lost) is a `Result` with an error enum and part of every signature. A **bug** (a violated invariant, an ID that
//! points at an empty slot, a face without a name) is never part of a signature: [`Bug::raise`] aborts, and only
//! [`Bug::guard`] at the boundary catches the abort. Within the kernel nobody catches a bug; an operation that
//! "handled" an abort and computed on would hide it.
//!
//! The boundary lies at the feature: the part runs every feature inside `Bug::guard`. The state before the feature
//! stays intact, because the feature worked on a clone of the world and the input was never written, and there is no
//! global state that could be left inconsistent. A cache whose build aborted is empty and is built again on the next
//! access.
//!
//! A second kind of abort passes through the boundary: a stop of the request from outside ([`pm_trace::Stop`]). It is
//! no bug, so `Bug::guard` does not catch it but passes it on to the boundary of the request, which discards the whole
//! request and catches only stops.
//!
//! What a bug carries is for developers: the kind, the module, the objects as names and a text with place and stack.
//! No text reaches a user; the application shows the kind and the number under which the reproduction file was
//! stored.
//!
//! The reproduction file and its sink, and the report that goes to the application, contain types of the feature
//! layer (the state, the features, the kind of operation) and therefore live there, not here.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

use std::any::Any;
use std::backtrace::Backtrace;
use std::panic::{self, AssertUnwindSafe, Location};

use pm_naming::Name;
use pm_trace::{Module, Stop};

/// What kind of bug.
///
/// Two kinds would naturally carry data of higher layers: a failed check its check error, an impossible failure the
/// error of the operation. Here they carry none, because this crate lies below every layer that defines those errors
/// and may not name them. Their data travels as text in [`BugPayload::detail`] (the raising layer formats
/// the error), and the objects concerned in [`BugPayload::objects`]. That suffices, because a bug is for the kernel's
/// developers: the application cannot act on the data of an impossible failure, it shows that a bug occurred, where,
/// and its number.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BugKind {
    /// `get`, `get_mut` or `remove` on an empty slot of an arena: removed, assigned in another version, or never
    /// assigned. Raised by the arena.
    InvalidId,
    /// A method of a body met a violated local invariant, e.g. an edge that would get a third lane, or a loop whose
    /// lanes do not connect. Raised by the topology, with the names of the objects concerned as far as they have
    /// names.
    LocalInvariant,
    /// A check of topology or geometry at the end of a feature found a violation; the check error is in the detail.
    Check,
    /// A face, an edge or a vertex without a name at the end of a feature, raised by the features; or a new face or
    /// body that the naming callback of a feature leaves without a name, raised by the operations.
    Unnamed,
    /// Two objects of a state carry the same name; the name is in the objects. Raised by the features.
    DuplicateName,
    /// An operation reported a failure that the calling feature rules out by its invariants; the failure is in the
    /// detail. Raised by the features.
    ImpossibleFailure,
    /// Two answers of the kernel contradict each other, e.g. the crossings of a test whether a point lies in a face
    /// sum to neither 0 nor −1 (the face overlaps itself or a loop is not closed), or no reference point of the test
    /// is free of degenerate crossings; or a face or a solid that contradicts its validity, e.g. loops that bound no
    /// region in the parameter plane of their face, or a solid whose volume is not positive; or points inside one face
    /// that must lie under one region of a sketch and do not. Raised by the face algorithms, the analysis, the
    /// operations and the features, with the faces or bodies concerned.
    ///
    /// A kind of its own, because such a contradiction is neither a broken invariant of the topology nor a failed
    /// check.
    Inconsistent,
    /// An abort without a [`BugPayload`]: an index out of bounds, a division by zero, a violated precondition in a
    /// lower layer, an `expect`. Arises in any module; [`Bug::guard`] gives it this kind, and [`Bug::raise`] never
    /// does, because whoever raises a bug knows its kind.
    Unspecified,
}

impl BugKind {
    /// The identifier of the kind, as in the source, e.g. `"InvalidId"`: the last segment of the code the application
    /// receives for a bug (`Internal.InvalidId`), and the kind in a reproduction file.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn name(self) -> &'static str {
        match self {
            BugKind::InvalidId => "InvalidId",
            BugKind::LocalInvariant => "LocalInvariant",
            BugKind::Check => "Check",
            BugKind::Unnamed => "Unnamed",
            BugKind::DuplicateName => "DuplicateName",
            BugKind::ImpossibleFailure => "ImpossibleFailure",
            BugKind::Inconsistent => "Inconsistent",
            BugKind::Unspecified => "Unspecified",
        }
    }
}

/// What a bug carries from the place of the abort to the boundary.
///
/// Invariant: `module` is empty exactly for [`BugKind::Unspecified`]: a raised bug names the module that raised it,
/// an abort of the language does not say where it happened. Established by [`Bug::raise`], which never raises
/// `Unspecified`, and [`Bug::guard`]; whoever builds a payload directly, e.g. from a stored file, keeps it.
#[derive(Clone, Debug)]
pub struct BugPayload {
    /// What kind of bug.
    pub kind: BugKind,
    /// The module that raised it; empty for [`BugKind::Unspecified`], where the language does not say.
    pub module: Option<Module>,
    /// Objects the place of the abort named, often empty.
    pub objects: Vec<Name>,
    /// Module, place and stack, and the data of the bug. For developers only, never for a user.
    pub detail: String,
}

/// The number under which the sink of the application stored the reproduction file of a bug.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BugId {
    /// The number.
    pub number: u64,
}

/// Raising and catching bugs.
pub enum Bug {}

impl Bug {
    /// Aborts and does not return; only [`Bug::guard`] catches the abort. `detail` is for developers; the place of
    /// the call and the stack are appended.
    ///
    /// # Preconditions
    /// `kind` is not [`BugKind::Unspecified`], the kind of aborts without a payload.
    ///
    /// # Cost
    /// Captures the stack; only on a bug.
    #[track_caller]
    pub fn raise(kind: BugKind, module: Module, objects: Vec<Name>, detail: String) -> ! {
        assert!(
            kind != BugKind::Unspecified,
            "a raised bug names its kind; Unspecified is the kind of aborts without a payload"
        );
        let location = Location::caller();
        let detail = format!("{detail}\nat {location}\n{}", Backtrace::force_capture());
        panic::panic_any(BugPayload {
            kind,
            module: Some(module),
            objects,
            detail,
        })
    }

    /// Runs `call`. If it aborts, by [`Bug::raise`] or by an abort of the language such as an index out of bounds,
    /// returns the payload; an abort without a [`BugPayload`] becomes [`BugKind::Unspecified`] with the message the
    /// language delivers. Only the boundary at the feature calls this.
    ///
    /// `call` need not be unwind safe: whatever it modified is discarded with the aborted feature, which worked on a
    /// clone. A parallel phase passes an abort of one of its threads on at the join, so it arrives here as well.
    ///
    /// A stop of the request ([`pm_trace::Stopped`]) is no bug: it is passed on unchanged, to the boundary of the
    /// request ([`pm_trace::Stop::run`]).
    ///
    /// # Errors
    /// The payload of the abort.
    pub fn guard<T>(call: impl FnOnce() -> T) -> Result<T, BugPayload> {
        panic::catch_unwind(AssertUnwindSafe(call)).map_err(|abort| {
            if Stop::is_stop(abort.as_ref()) {
                panic::resume_unwind(abort);
            }
            payload(abort)
        })
    }

    /// The message of an abort of the language: the text of a `panic!` with a formatted or a fixed message; empty for
    /// any other payload, e.g. a [`BugPayload`]. Also for whoever catches aborts outside the boundary, such as a
    /// debugger's call into the stopped kernel.
    pub fn message(abort: &(dyn Any + Send)) -> Option<&str> {
        abort
            .downcast_ref::<String>()
            .map(String::as_str)
            .or_else(|| abort.downcast_ref::<&'static str>().copied())
    }
}

/// The payload of an abort, or an unspecified bug with the message of the language.
fn payload(abort: Box<dyn Any + Send>) -> BugPayload {
    match abort.downcast::<BugPayload>() {
        Ok(payload) => *payload,
        Err(other) => BugPayload {
            kind: BugKind::Unspecified,
            module: None,
            objects: Vec::new(),
            detail: Bug::message(&*other)
                .unwrap_or("an abort without a message")
                .to_string(),
        },
    }
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;
    use pm_trace::{StopToken, Stopped, map_slots};

    use super::*;

    #[test]
    fn the_name_of_a_kind_is_its_identifier_in_the_source() {
        let kinds = [
            BugKind::InvalidId,
            BugKind::LocalInvariant,
            BugKind::Check,
            BugKind::Unnamed,
            BugKind::DuplicateName,
            BugKind::ImpossibleFailure,
            BugKind::Inconsistent,
            BugKind::Unspecified,
        ];
        for kind in kinds {
            assert_eq!(kind.name(), format!("{kind:?}"));
        }
    }

    #[test]
    fn guard_returns_the_value() {
        assert_eq!(Bug::guard(|| 42).map_err(|p| p.kind), Ok(42));
    }

    #[test]
    fn guard_catches_a_raised_bug() {
        let face = Name::numbered(None, Token::Extrude, 1);
        let objects = vec![face.clone()];
        let result: Result<(), BugPayload> =
            Bug::guard(|| Bug::raise(BugKind::DuplicateName, Module::Features, objects, "twice".to_string()));
        let payload = result.expect_err("raised");
        assert_eq!(payload.kind, BugKind::DuplicateName);
        assert_eq!(payload.module, Some(Module::Features));
        assert_eq!(payload.objects, vec![face]);
        assert!(payload.detail.starts_with("twice\nat "));
        assert!(payload.detail.contains("lib.rs"));
    }

    #[test]
    fn an_abort_of_the_language_is_unspecified() {
        let index = std::hint::black_box(3);
        let payload = Bug::guard(|| [1, 2, 3][index]).expect_err("out of bounds");
        assert_eq!(payload.kind, BugKind::Unspecified);
        assert_eq!(payload.module, None);
        assert!(payload.detail.contains("index out of bounds"));
    }

    #[test]
    fn the_message_of_an_abort_is_its_text() {
        let formatted: Box<dyn Any + Send> = Box::new(format!("index {}", 3));
        let fixed: Box<dyn Any + Send> = Box::new("fixed");
        let other: Box<dyn Any + Send> = Box::new(7_u32);
        assert_eq!(Bug::message(&*formatted), Some("index 3"));
        assert_eq!(Bug::message(&*fixed), Some("fixed"));
        assert_eq!(Bug::message(&*other), None);
    }

    #[test]
    fn a_violated_precondition_is_unspecified() {
        let payload = Bug::guard(|| assert!(std::hint::black_box(false), "the box needs min <= max")).expect_err("x");
        assert_eq!(payload.kind, BugKind::Unspecified);
        assert_eq!(payload.detail, "the box needs min <= max");
    }

    #[test]
    fn raising_an_unspecified_bug_is_itself_a_violated_precondition() {
        let payload = Bug::guard(|| Bug::raise(BugKind::Unspecified, Module::Naming, Vec::new(), "x".to_string()))
            .expect_err("x");
        assert_eq!((payload.kind, payload.module), (BugKind::Unspecified, None));
        assert!(payload.detail.contains("names its kind"));
    }

    #[test]
    fn an_abort_without_a_message() {
        let payload = Bug::guard(|| panic::panic_any(7_u8)).expect_err("aborted");
        assert_eq!(payload.kind, BugKind::Unspecified);
        assert_eq!(payload.detail, "an abort without a message");
    }

    #[test]
    fn a_bug_in_a_slot_reaches_the_boundary_with_its_payload() {
        // The payload of a bug raised on another thread is no message of the language: it arrives as it was raised.
        let items: Vec<u32> = (0..64).collect();
        let payload = Bug::guard(|| {
            map_slots(Module::Analysis, &items, |&x| {
                if x == 40 {
                    Bug::raise(
                        BugKind::Inconsistent,
                        Module::Analysis,
                        Vec::new(),
                        "slot 40".to_string(),
                    );
                }
            })
        })
        .expect_err("the bug of the slot");
        assert_eq!(payload.kind, BugKind::Inconsistent);
        assert!(payload.detail.starts_with("slot 40"));
    }

    #[test]
    fn a_stop_passes_the_boundary_of_the_feature_to_that_of_the_request() {
        let token = StopToken::new();
        token.stop();
        let mut guarded = None;
        let outcome = Stop::run(&token, || {
            guarded = Some(Bug::guard(|| pm_trace::Trace::count(pm_trace::Counter::NewtonSteps, 1)));
        });
        assert_eq!(outcome, Err(Stopped));
        assert!(guarded.is_none(), "the guard returned neither a value nor a bug");
    }

    #[test]
    fn a_bug_while_a_stop_is_pending_is_still_a_bug() {
        let token = StopToken::new();
        token.stop();
        let outcome = Stop::run(&token, || Bug::guard(|| [1, 2, 3][std::hint::black_box(5)]));
        let payload = outcome.expect("a bug ends no request").expect_err("the bug");
        assert_eq!(payload.kind, BugKind::Unspecified);
    }
}
