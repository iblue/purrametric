//! Which Edges a chamfer names that is refused at a place of one of them. An Edge that was chosen stands alone: there is
//! no such chamfer of it. One that propagation took up is followed by the chosen Edge it was taken up from: the chamfer
//! cannot run along the whole chain.

use std::sync::Arc;

use pm_features::prelude::*;
use pm_features::{
    ChamferFeature, Feature, FeatureError, FeatureFailure, Need, OperationError, OperationFailure, Part,
};
use pm_naming::{Name, Reference};
use pm_operations::BlendError;
use pm_testing::{BugFiles, repository_parts};

/// The part, below `parts/`: a chamfer at 60° up the corner of a block, which goes on tangentially to the rim of a bore
/// whose Faces turn by 45° at the least.
const CORNER: &str = "bugs/chamfer-0-002-at-60-degrees-up-a-corner-that-goes-on-to-the-rim-of-a-bore";

/// The part file `name` as saved, not regenerated.
fn read(name: &str) -> Part {
    let file = repository_parts().join(format!("{name}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-edges-taken-up-test"),
        "edges-taken-up".to_string(),
    ));
    let opened = pm_api::file::read_part(&content, &pm_font::NoFonts).expect("the part reads");
    Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply")
}

/// The objects a chamfer names whose chord at its angle misses a Face.
fn edges_missed(failure: FeatureFailure) -> Vec<Name> {
    let FeatureError::Operation(OperationFailure { error, objects, .. }) = failure.error else {
        panic!("the chamfer fails, not {:?}", failure.error);
    };
    assert!(
        matches!(&error, OperationError::Blend(why) if matches!(**why, BlendError::AngleMisses(..))),
        "{error:?}"
    );
    objects
}

#[test]
fn a_chamfer_names_the_chosen_edge_after_one_it_took_up_and_alone_where_it_fails_itself() {
    let mut part = read(CORNER);
    let failure = part.regenerate(0).expect_err("no chord meets the bore along its rim");
    let at = failure.feature;
    let Feature::Chamfer(corner) = part.features()[at].clone() else {
        panic!("the last feature is the chamfer");
    };
    let named = edges_missed(failure);
    let [rim, from] = &named[..] else {
        panic!("the Edge taken up and the chosen one, not {named:?}");
    };
    let state = part.state_before(at).expect("the block and its bore are built");
    let chosen = &corner.sets()[0].targets[0];
    let chosen = chosen.resolve(state, Need::Many).expect("the corner of the block").hits;
    let is_chosen = |edge: &Name| chosen.iter().any(|&hit| state.name_of(hit) == *edge);
    assert!(is_chosen(from) && !is_chosen(rim), "{named:?}");
    let mut sets = corner.sets().to_vec();
    sets[0].targets = vec![Reference::new(state, rim.clone()).expect("the rim exists")];
    let name = part.features()[at].name().clone();
    part.replace(at, Feature::Chamfer(ChamferFeature::new(name, sets, true)));
    let failure = part.regenerate(at).expect_err("nor where the rim itself is chosen");
    assert_eq!(edges_missed(failure), std::slice::from_ref(rim));
}
