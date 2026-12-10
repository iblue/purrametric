//! The measures of bodies on the wire: the one place where the mass properties of the analysis become the answer to
//! a measuring request, taken together over the bodies asked for and scaled by the density of the request.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_analysis::MassProperties;
use pm_analysis::prelude::*;
use pm_features::{Located, State};
use pm_numerics::{Mat3, Vec3, compare_exact};
use pm_protocol::NameId;
use pm_protocol::measure::{MassPropertiesView, SolidPropertiesView};
use pm_topology::BodyId;

use crate::errors::Refusal;
use crate::names::NameTable;
use crate::sketch::known;

/// The mass properties of the bodies `bodies` of `state` taken together, for the density `density`: the sum of their
/// areas and, of the solids among them, the volume, the mass, the centre of mass and the moments of inertia at the
/// centre of mass (principal, and along the axes of the world) and at the origin of the world.
///
/// Every body is measured to the accuracy of a measurement ([`pm_numerics::MEASURE_ACCURACY`], relative to its box)
/// and the solids are combined by the parallel-axis theorem ([`MassProperties::combined`]); overlapping solids count
/// twice where they overlap.
///
/// # Parameters
/// - `state`: the state whose bodies are measured.
/// - `bodies`: the names of the bodies, as the session numbered them; empty for every body of `state`. A body named
///   twice counts once.
/// - `density`: the mass per mm³ of every solid, in the unit of mass the answer is to come in.
/// - `names`: the names of the session, to read the names asked for and to number those of the answer.
///
/// # Returns
/// The view, with the measured bodies in the order of the state.
///
/// # Errors
/// [`Refusal::BadRequest`] for a density that is not above 0, not finite or overflows the scaled moments, a number
/// the session never gave, or a name that is no body of `state`; [`Refusal::Measure`] with the first body whose area
/// or mass properties do not converge.
///
/// # Cost
/// That of [`AnalysisBodyRef::measure`] per body: the integrals over every face, the faces in parallel. Selection
/// lookup costs O(log b) per body for b requested bodies, with O(b) temporary storage.
///
/// # Examples
/// ```
/// use pm_api::{measure::mass_properties_view, names::NameTable};
/// use pm_features::State;
///
/// let mut names = NameTable::new();
/// let measured = mass_properties_view(&State::empty(), &[], 1.0, &mut names).expect("valid request");
/// assert_eq!(measured.area, 0.0);
/// assert!(measured.solids.is_none());
/// ```
pub fn mass_properties_view(
    state: &State,
    bodies: &[NameId],
    density: f64,
    names: &mut NameTable,
) -> Result<MassPropertiesView, Refusal> {
    let positive = density.is_finite()
        && compare_exact(
            density,
            0.0,
            "a density as given, checked as a precondition of the request",
        ) == Ordering::Greater;
    if !positive {
        return Err(Refusal::BadRequest(format!("a density is above 0, got {density}")));
    }
    let world = state.world();
    let (mut area, mut solids, mut measured) = (0.0, Vec::new(), Vec::new());
    for body in bodies_asked(state, bodies, names)? {
        let body = world.body(body);
        let measure = body.measure().map_err(|error| Refusal::Measure {
            body: body.name().clone(),
            error,
        })?;
        area += measure.area;
        solids.extend(measure.mass);
        measured.push(names.id(body.name()));
    }
    Ok(MassPropertiesView {
        bodies: measured,
        density,
        area,
        solids: MassProperties::combined(&solids)
            .map(|mass| solid_view(&mass, density))
            .transpose()?,
    })
}

/// The bodies of `state` named in `bodies`, as the session numbered them, in the order of the state, each once; every
/// body of `state` where `bodies` is empty: the bodies a request about bodies of a part takes.
///
/// # Errors
/// [`Refusal::BadRequest`] for a number the session never gave or a name that is no body of `state`.
///
/// # Cost
/// A lookup per name, O(b log b) for b bodies named, and a pass over the bodies of the state.
pub(crate) fn bodies_asked(state: &State, bodies: &[NameId], names: &NameTable) -> Result<Vec<BodyId>, Refusal> {
    let mut chosen: BTreeSet<BodyId> = BTreeSet::new();
    for &id in bodies {
        let name = known(id, names)?;
        match state.locate(&name) {
            Some(Located::Body(body)) => {
                chosen.insert(body);
            }
            _ => {
                return Err(Refusal::BadRequest(format!(
                    "{} is no body of the state shown",
                    name.to_text()
                )));
            }
        }
    }
    Ok(state
        .bodies()
        .iter()
        .copied()
        .filter(|body| bodies.is_empty() || chosen.contains(body))
        .collect())
}

/// The wire form of the mass properties `mass` of solids of density 1, scaled by `density`.
fn solid_view(mass: &MassProperties, density: f64) -> Result<SolidPropertiesView, Refusal> {
    let (moments, axes) = mass.principal();
    let (center_moments, center_products) = moments_and_products(&mass.inertia, density);
    let (origin_moments, origin_products) = moments_and_products(&mass.inertia_about(Vec3::ZERO), density);
    let view = SolidPropertiesView {
        volume: mass.volume,
        mass: density * mass.volume,
        center: mass.centroid.into(),
        principal_moments: moments.map(|moment| density * moment),
        principal_axes: axes.map(Into::into),
        center_moments,
        center_products,
        origin_moments,
        origin_products,
    };
    if !view.mass.is_finite()
        || ![
            view.principal_moments,
            center_moments,
            center_products,
            origin_moments,
            origin_products,
        ]
        .into_iter()
        .flatten()
        .all(f64::is_finite)
    {
        return Err(Refusal::BadRequest(
            "the density overflows the measured mass or inertia".into(),
        ));
    }
    Ok(view)
}

/// The moments (xx, yy, zz) and the products (xy, yz, zx) of the inertia tensor `inertia` of density 1, scaled by
/// `density`. The tensor holds the products negated beside its diagonal; the wire gives them as the integrals they
/// are.
fn moments_and_products(inertia: &Mat3, density: f64) -> ([f64; 3], [f64; 3]) {
    let at = |row: usize, column: usize| density * inertia.row(row).component(column);
    ([at(0, 0), at(1, 1), at(2, 2)], [-at(0, 1), -at(1, 2), -at(2, 0)])
}
