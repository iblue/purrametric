//! A tool feature of a part translated from a system that holds one solid of many lumps: such a system adds a tool
//! that touches nothing as a lump of its own and takes a removal that removes nothing, where this kernel reports both
//! as failures of the feature. The translation settles the feature as that system built it.

use pm_features::{Feature, FeatureError, FeatureFailure, ParameterError, Part, ToolOperation};
use pm_naming::{Name, Reference, Token};

/// Settles the tool feature at `at` of `part`, whose regeneration gave `result`, as a system with one solid of many
/// lumps builds it, and returns the result with the name of a second feature where one was made:
///
/// - **Apart:** an `Add` whose tools from the regions `apart` touch no body of its scope
///   ([`ParameterError::NoContact`]): those tools become new bodies, the others are added. The feature keeps its name
///   and the regions that touch; a second feature after it, named by `token`, makes the new bodies; with no region
///   that touches, the feature makes them itself.
/// - **Nothing removed** ([`ParameterError::NothingRemoved`]): the feature is suppressed, the parts stay as they are.
/// - Any other result stays as it is.
///
/// `make` builds the feature from its name, its regions and the operation.
///
/// # Preconditions
/// `at` is the feature `make` built of `regions` and `operation`, regenerated to `result`.
///
/// # Errors
/// The failure of the feature, or of the second one, as it stands after settling.
///
/// # Cost
/// At most two more regenerations of the feature and one of a second feature.
pub fn settle_tool(
    part: &mut Part,
    at: usize,
    result: Result<(), FeatureFailure>,
    make: &dyn Fn(Name, Vec<Reference>, ToolOperation) -> Feature,
    token: Token,
    regions: Vec<Reference>,
    operation: ToolOperation,
) -> (Result<(), FeatureFailure>, Option<Name>) {
    match result {
        Err(FeatureFailure {
            error: FeatureError::Parameter(ParameterError::NoContact(apart)),
            ..
        }) => {
            let name = part.features()[at].name().clone();
            let (separate, joined): (Vec<Reference>, Vec<Reference>) =
                regions.into_iter().partition(|r| apart.contains(r.name()));
            if joined.is_empty() {
                part.replace(at, make(name, separate, ToolOperation::NewBody));
                return (part.regenerate(at), None);
            }
            part.replace(at, make(name, joined, operation));
            if let Err(failure) = part.regenerate(at) {
                return (Err(failure), None);
            }
            let second = part.new_feature_name(token);
            let next = part.insert(make(second.clone(), separate, ToolOperation::NewBody));
            (part.regenerate(next), Some(second))
        }
        Err(FeatureFailure {
            error: FeatureError::Parameter(ParameterError::NothingRemoved),
            ..
        }) => {
            part.suppress(at, true);
            (part.regenerate(at), None)
        }
        other => (other, None),
    }
}
