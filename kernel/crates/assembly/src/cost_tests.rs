//! The cost of the mates of an assembly of a realistic size: 50 components and 100 mates in 10 independent blocks
//! (mechanisms), each a fixed base with a stack of four blocks that slide along y on it and on each other, one of them
//! held at a distance from the one below, and one redundant parallel. The states the solve finds are asserted; the
//! times of the first solve, of a regeneration that finds every mate holding and of a drag frame are printed and never
//! asserted (a time depends on the machine and its load). Run with `--nocapture` to see them.

use std::time::Instant;

use pm_naming::Name;
use pm_numerics::Vec3;

use crate::solve_tests::{component_state, face, statuses};
use crate::tests::{block, insert};
use crate::*;

/// The mechanisms of the assembly, each an independent block of the solve.
const MECHANISMS: usize = 10;

/// The blocks of a mechanism: its fixed base and the stack on it.
const STACK: usize = 5;

/// How far apart the mechanisms stand along y, in mm: farther than a stack slides in the test.
const MECHANISM_SPACING: f64 = 100.0;

/// The size of a block, in mm: its width along x, its depth along y and its height.
const BLOCK: [f64; 3] = [20.0, 10.0, 10.0];

/// How far each block of a stack starts from where its mates put it, in mm, so that the first solve moves it.
const OFF: f64 = 1.0;

/// The distance the mate of the second and third block keeps between their faces towards +y, in mm.
const HELD_DISTANCE: f64 = 5.0;

/// The frames of the drag that is timed, and the shift of the pointer along y per frame, in mm.
const DRAG_FRAMES: usize = 30;

/// The shift of the pointer along y per drag frame, in mm: a pointer moving a few pixels per frame.
const DRAG_STEP: f64 = 0.5;

/// A mate of `kind` with nothing chosen.
fn mate(kind: MateKind) -> MateSettings {
    MateSettings {
        kind,
        alignment: None,
        side: None,
        limits: None,
    }
}

/// The document of the assembly with its stacks: the names of the blocks of each mechanism, base first.
fn mechanisms() -> (AssemblyDocument, Vec<Vec<Name>>) {
    let mut document = AssemblyDocument::new("Machine".into());
    let [w, d, h] = BLOCK;
    let mut stacks = Vec::new();
    for m in 0..MECHANISMS {
        let y = MECHANISM_SPACING * m as f64;
        let mut stack = Vec::new();
        for level in 0..STACK {
            let off = if level == 0 { 0.0 } else { OFF };
            let at = Vec3::new(off, y + off, h * level as f64 + off);
            stack.push(insert(&mut document, block(w, d, h), "Block", Pose::translation(at)));
        }
        document
            .set_component(
                &stack[0],
                ComponentSettings {
                    fixed: Some(true),
                    ..ComponentSettings::default()
                },
            )
            .expect("a component");
        stacks.push(stack);
    }
    document.regenerate();
    for stack in &stacks {
        for pair in stack.windows(2) {
            let (below, above) = (&pair[0], &pair[1]);
            let on_top = MateKind::Coincident {
                a: face(&document, above, -Vec3::Z),
                b: face(&document, below, Vec3::Z),
            };
            let flush = MateKind::Coincident {
                a: face(&document, above, -Vec3::X),
                b: face(&document, below, -Vec3::X),
            };
            document.add_mate(mate(on_top)).expect("added");
            document.add_mate(mate(flush)).expect("added");
        }
        let held = MateKind::Distance {
            a: face(&document, &stack[2], Vec3::Y),
            b: face(&document, &stack[1], Vec3::Y),
            distance: HELD_DISTANCE,
        };
        let parallel = MateKind::Parallel {
            a: face(&document, &stack[STACK - 1], Vec3::Y),
            b: face(&document, &stack[0], Vec3::Y),
        };
        document.add_mate(mate(held)).expect("added");
        document.add_mate(mate(parallel)).expect("added");
    }
    (document, stacks)
}

#[test]
fn a_drag_frame_of_fifty_components_and_a_hundred_mates() {
    let (mut document, stacks) = mechanisms();
    let started = Instant::now();
    document.regenerate();
    let first = started.elapsed();

    let solution = document.mate_solution(document.root()).expect("solved");
    assert_eq!(solution.mates.len(), 10 * MECHANISMS);
    let per_mechanism = statuses(solution);
    for mechanism in per_mechanism.chunks(10) {
        assert!(mechanism[..9].iter().all(|s| *s == MateStatus::Holds), "{mechanism:?}");
        assert_eq!(mechanism[9], MateStatus::Redundant);
    }
    for stack in &stacks {
        assert_eq!(component_state(solution, &stack[0]), ComponentState::Fixed);
        for block in &stack[1..] {
            assert_eq!(component_state(solution, block), ComponentState::Free(1));
        }
    }

    // A change elsewhere solves again: every mate holds, nothing moves.
    let started = Instant::now();
    let hidden = ComponentSettings {
        hidden: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&stacks[1][1], hidden).expect("a component");
    document.regenerate();
    let holding = started.elapsed();

    // The drag of the top of the first stack along y, frame by frame, as the session makes it.
    let dragged = &stacks[0][STACK - 1];
    let grab = Vec3::ZERO;
    let start = document.component(dragged).expect("a component").pose.apply_point(grab);
    let mut frames = Vec::with_capacity(DRAG_FRAMES);
    for frame in 1..=DRAG_FRAMES {
        let target = start + Vec3::Y * (DRAG_STEP * frame as f64);
        let started = Instant::now();
        document.drag(dragged, grab, target).expect("dragged");
        frames.push(started.elapsed());
    }
    let moved = document.component(dragged).expect("a component").pose.apply_point(grab);
    assert!(
        (moved.y - start.y - DRAG_STEP * DRAG_FRAMES as f64).abs() < 1.0,
        "{moved:?} from {start:?}"
    );
    frames.sort();
    println!(
        "{} components, {} mates in {MECHANISMS} blocks: first solve {first:?}, solve that holds {holding:?}, \
         drag frame median {:?}, slowest {:?}",
        MECHANISMS * STACK,
        document.root_assembly().mates().len(),
        frames[DRAG_FRAMES / 2],
        frames[DRAG_FRAMES - 1],
    );
}
