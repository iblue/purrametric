//! The export of the part to the files of other systems on the wire: the one place where a request names the solids to
//! write with the names the user sees, and the writers of the exchange give the file: STEP as text, STL as bytes.

use pm_exchange::{
    ExchangeBody, StepHeader, StepWriteError, StlAccuracy, StlDeviation, StlFormat, StlOptions, StlWriteError,
    WrittenStl, write_step, write_stl,
};
use pm_features::{Located, State};
use pm_protocol::part::{NamedBody, StlAccuracyView, StlDeviationView, StlFormatView};

use crate::errors::Refusal;
use crate::names::NameTable;
use crate::sketch::known;

/// The most bytes of an STL file: 2²⁸ = 256 MiB. A file of this size holds about 5.4 million triangles binary (about
/// 0.95 million ASCII), whose meshes, check, file and envelope take about 1.1 GB of the 4 GB of addresses of the kernel
/// in WebAssembly, and the envelope and the download about another 0.5 GB in the page; a file a slicer is given rarely
/// has more than a few million triangles. Depends on the memory of the WebAssembly kernel.
pub const STL_MAX_BYTES: usize = 1 << 28;

/// The solids `bodies` of `state` with the names the request gives them, in its order.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name that is no body of `state`.
fn solids<'b>(state: &State, bodies: &'b [NamedBody], names: &mut NameTable) -> Result<Vec<ExchangeBody<'b>>, Refusal> {
    let mut solids = Vec::with_capacity(bodies.len());
    for named in bodies {
        let name = known(named.body, names)?;
        match state.locate(&name) {
            Some(Located::Body(body)) => solids.push(ExchangeBody {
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
    Ok(solids)
}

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
    let solids = solids(state, bodies, names)?;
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

/// The solids `bodies` of `state` as an STL file ([`write_stl`]): in millimetres, closed, within the deviation
/// `accuracy` asks for, binary or ASCII as `format` says, at most [`STL_MAX_BYTES`].
///
/// # Parameters
/// - `state`: the state whose solids are written, the one the main view shows.
/// - `bodies`: the solids with the names an ASCII file gives them, in the order of the file.
/// - `accuracy`: the largest deviation of the file from the solids and the largest angle between neighbouring normals.
/// - `format`: binary or ASCII.
/// - `names`: the names of the session, to read the bodies asked for.
///
/// # Returns
/// The file with the number of its triangles, its deviation and its chord.
///
/// # Errors
/// [`Refusal::BadRequest`] for a fraction, a deviation or an angle that is not positive and finite, a number the
/// session never gave or a name that is no body of `state`; [`Refusal::ExportStl`] for what [`write_stl`] refuses, with
/// the name of the body or the face it names.
///
/// # Cost
/// That of [`write_stl`]: the meshes of the faces at the chord of the file, their joining and check, and the file.
///
/// # Examples
/// ```
/// use pm_api::errors::Refusal;
/// use pm_api::{export::stl_file, names::NameTable};
/// use pm_exchange::StlWriteError;
/// use pm_features::State;
/// use pm_protocol::part::{StlAccuracyView, StlDeviationView, StlFormatView};
///
/// let mut names = NameTable::new();
/// let accuracy = StlAccuracyView { deviation: StlDeviationView::Relative { fraction: 1.0 / 2500.0 }, angle: 0.3 };
/// let refused = stl_file(&State::empty(), &[], &accuracy, StlFormatView::Binary, &mut names);
/// assert!(matches!(refused, Err(Refusal::ExportStl(StlWriteError::NoSolid, None))));
/// ```
pub fn stl_file(
    state: &State,
    bodies: &[NamedBody],
    accuracy: &StlAccuracyView,
    format: StlFormatView,
    names: &mut NameTable,
) -> Result<WrittenStl, Refusal> {
    let deviation = match accuracy.deviation {
        StlDeviationView::Relative { fraction } => StlDeviation::Relative { fraction },
        StlDeviationView::Absolute { mm } => StlDeviation::Absolute { deviation: mm },
    };
    let accuracy = StlAccuracy::checked(deviation, accuracy.angle).ok_or_else(|| {
        Refusal::BadRequest(format!(
            "the deviation and the angle of an STL file are positive and finite, got {accuracy:?}"
        ))
    })?;
    let solids = solids(state, bodies, names)?;
    let options = StlOptions {
        accuracy,
        format: match format {
            StlFormatView::Binary => StlFormat::Binary,
            StlFormatView::Ascii => StlFormat::Ascii,
        },
        max_bytes: STL_MAX_BYTES,
    };
    let world = state.world();
    write_stl(world, &solids, &options).map_err(|error| {
        let object = match error {
            StlWriteError::NoSolid | StlWriteError::TooFine(_) | StlWriteError::TooLarge(_) => None,
            StlWriteError::NotSolid(body) => Some(world.body(body).name().clone()),
            StlWriteError::Incomplete(face) | StlWriteError::Rounding(face) => Some(world.face(face).name().clone()),
        };
        Refusal::ExportStl(error, object)
    })
}
