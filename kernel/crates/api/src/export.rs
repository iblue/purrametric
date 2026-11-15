//! The export of the part to the files of other systems on the wire: the one place where a request names the solids to
//! write with the names the user sees, and the writer of the exchange gives the text of the file.

use pm_exchange::{StepBody, StepHeader, StepWriteError, write_step};
use pm_features::{Located, State};
use pm_protocol::part::NamedBody;

use crate::errors::Refusal;
use crate::names::NameTable;
use crate::sketch::known;

/// The solids `bodies` of `state` as the text of a STEP file ([`write_step`]): AP214, in millimetres, each solid named
/// as the request names it, in its order, in the product `product`, with `file_name` and `time_stamp` in the header.
///
/// # Parameters
/// - `state`: the state whose solids are written, the one the main view shows.
/// - `file_name`: the name of the file, which its header records.
/// - `time_stamp`: when the file is written, as ISO 8601, which its header records.
/// - `product`: the name of the product that holds the solids, e.g. the name of the part.
/// - `bodies`: the solids with their names in the file, in the order of the file.
/// - `names`: the names of the session, to read the bodies asked for.
///
/// # Returns
/// The text of the file.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name that is no body of `state`;
/// [`Refusal::Export`] for no body, a body that is no solid, or geometry the file has no form for whose fit does not
/// converge.
///
/// # Cost
/// That of [`write_step`]: an instance per object, and a fit per face and edge on geometry without a form in the file.
///
/// # Examples
/// ```
/// use pm_api::errors::Refusal;
/// use pm_api::{export::step_file, names::NameTable};
/// use pm_exchange::StepWriteError;
/// use pm_features::State;
///
/// let mut names = NameTable::new();
/// let refused = step_file(&State::empty(), "part.step", "2026-11-14T12:00:00", "part", &[], &mut names);
/// assert!(matches!(refused, Err(Refusal::Export(StepWriteError::NoSolid, None))));
/// ```
pub fn step_file(
    state: &State,
    file_name: &str,
    time_stamp: &str,
    product: &str,
    bodies: &[NamedBody],
    names: &mut NameTable,
) -> Result<String, Refusal> {
    let mut solids = Vec::with_capacity(bodies.len());
    for named in bodies {
        let name = known(named.body, names)?;
        match state.locate(&name) {
            Some(Located::Body(body)) => solids.push(StepBody {
                body,
                name: &named.name,
            }),
            _ => {
                return Err(Refusal::BadRequest(format!(
                    "{} is no body of the state shown",
                    name.to_text()
                )));
            }
        }
    }
    let header = StepHeader {
        file_name,
        time_stamp,
        product,
    };
    let world = state.world();
    write_step(world, &solids, &header)
        .map(|written| written.text)
        .map_err(|error| {
            let object = match &error {
                StepWriteError::NoSolid => None,
                StepWriteError::NotSolid(body) => Some(world.body(*body).name().clone()),
                StepWriteError::Surface(face) | StepWriteError::Region(face) | StepWriteError::Seam(face) => {
                    Some(world.face(*face).name().clone())
                }
                StepWriteError::Curve(edge) | StepWriteError::Gap(edge) => world.edge(*edge).name().cloned(),
            };
            Refusal::Export(error, object)
        })
}
