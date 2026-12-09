//! The helix feature: a construction curve, an object of its own with a name (e.g. Helix 1), that winds about the axis
//! of a circle as a straight line in the parameter plane of a cylinder or a cone. A sweep along it makes a thread or a
//! spring; the feature puts the curve into the state and leaves the world unchanged.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_expression::NumberKind;
use pm_geometry::{Curve, CurveChain, Frame, SurfaceCurve};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, sin_cos};
use pm_sketch::EntityGeometry;

use crate::curves::CurveEntry;
use crate::error::{FeatureError, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::reference::{Located, Need, ReferenceError};
use crate::regeneration::Regeneration;
use crate::state::State;

/// The size of a helix by two of its pitch (the rise per revolution), its height and its number of revolutions; the
/// third follows from them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HelixSize {
    /// The pitch and the revolutions: the height is pitch · revolutions.
    PitchRevolutions {
        /// The rise per revolution, in mm.
        pitch: f64,
        /// The number of revolutions, not necessarily whole.
        revolutions: f64,
    },
    /// The height and the revolutions: the pitch is height / revolutions.
    HeightRevolutions {
        /// The rise along the axis from the start to the end, in mm.
        height: f64,
        /// The number of revolutions, not necessarily whole.
        revolutions: f64,
    },
    /// The height and the pitch: the revolutions are height / pitch.
    HeightPitch {
        /// The rise along the axis from the start to the end, in mm.
        height: f64,
        /// The rise per revolution, in mm.
        pitch: f64,
    },
}

impl HelixSize {
    /// The pitch, the height and the number of revolutions, the third from the two given.
    ///
    /// # Errors
    /// [`ParameterError::HelixSize`] with the three for a given value that is not finite or not positive, for a pitch
    /// or a height within the linear resolution, which no helix the kernel can hold rises by, and for one that the
    /// product or quotient of two given values makes infinite.
    pub fn resolved(self) -> Result<(f64, f64, f64), ParameterError> {
        let (pitch, height, revolutions) = match self {
            HelixSize::PitchRevolutions { pitch, revolutions } => (pitch, pitch * revolutions, revolutions),
            HelixSize::HeightRevolutions { height, revolutions } => (height / revolutions, height, revolutions),
            HelixSize::HeightPitch { height, pitch } => (pitch, height, height / pitch),
        };
        let given = match self {
            HelixSize::PitchRevolutions { pitch, revolutions } => [pitch, revolutions],
            HelixSize::HeightRevolutions { height, revolutions } => [height, revolutions],
            HelixSize::HeightPitch { height, pitch } => [height, pitch],
        };
        let positive = |x: f64| {
            x.is_finite()
                && compare_exact(x, 0.0, "a size as the user gave it, whose sign decides") == Ordering::Greater
        };
        let beyond_resolution = |x: f64| {
            x.is_finite()
                && match classify(x, LINEAR_RESOLUTION) {
                    Comparison::Greater => true,
                    Comparison::Less | Comparison::Within => false,
                }
        };
        if given.into_iter().all(positive) && beyond_resolution(pitch) && beyond_resolution(height) {
            Ok((pitch, height, revolutions))
        } else {
            Err(ParameterError::HelixSize {
                pitch,
                height,
                revolutions,
            })
        }
    }
}

/// A helix.
///
/// Invariant: `start_angle` is finite. Established by [`HelixFeature::new`]. The size and the taper are checked when the
/// feature regenerates, so that a value out of range is a failure of the feature the user can repair.
///
/// # Cost
/// About 100 bytes: the header, one reference, the size, three numbers and three flags.
#[derive(Clone, Debug, PartialEq)]
pub struct HelixFeature {
    header: FeatureHeader,
    hidden: bool,
    circle: Reference,
    size: HelixSize,
    taper: f64,
    left_handed: bool,
    start_angle: f64,
    reverse: bool,
}

/// The circle a helix starts on, in space.
struct BaseCircle {
    center: Vec3,
    radius: f64,
    /// The unit normal of the circle, along which the helix rises unless reversed.
    normal: Vec3,
    /// The unit direction from the centre to where the start angle is counted from.
    x: Vec3,
}

impl HelixFeature {
    /// The kinds of objects the circle takes: an entity of a sketch (a circle or an arc of a planar sketch) or an edge
    /// (on a circle).
    pub const CIRCLE_KINDS: [EntityKind; 2] = [EntityKind::SketchEntity, EntityKind::Edge];

    /// A helix feature named `name` (e.g. Helix 1, drawn with [`crate::Part::new_feature_name`]) about the axis of
    /// `circle`, of `size`, with the signed half angle `taper` of its cone (0 for a cylinder, positive widening as it
    /// rises), left- or right-handed, starting at `start_angle` from the x axis of the circle and rising along its normal
    /// or, `reverse`, against it; not suppressed and shown.
    ///
    /// # Preconditions
    /// `start_angle` is finite.
    pub fn new(
        name: Name,
        circle: Reference,
        size: HelixSize,
        taper: f64,
        left_handed: bool,
        start_angle: f64,
        reverse: bool,
    ) -> HelixFeature {
        assert!(
            start_angle.is_finite(),
            "the start angle of a helix is finite, got {start_angle}"
        );
        HelixFeature {
            header: FeatureHeader::new(name),
            hidden: false,
            circle,
            size,
            taper,
            left_handed,
            start_angle,
            reverse,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The numbers the helix has as it is, to read or write: the two of its pitch, its height and its revolutions its
    /// size gives, then the angle of its taper and the angle it starts at.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let revolutions = |r| NumberSlot::Real(NumberKind::Plain, r);
        let mut numbers = match &mut self.size {
            HelixSize::PitchRevolutions { pitch, revolutions: r } => vec![
                (FeatureParameter::Pitch, NumberSlot::length(pitch)),
                (FeatureParameter::Revolutions, revolutions(r)),
            ],
            HelixSize::HeightRevolutions { height, revolutions: r } => vec![
                (FeatureParameter::Height, NumberSlot::length(height)),
                (FeatureParameter::Revolutions, revolutions(r)),
            ],
            HelixSize::HeightPitch { height, pitch } => vec![
                (FeatureParameter::Pitch, NumberSlot::length(pitch)),
                (FeatureParameter::Height, NumberSlot::length(height)),
            ],
        };
        numbers.push((FeatureParameter::Taper, NumberSlot::angle(&mut self.taper)));
        numbers.push((FeatureParameter::StartAngle, NumberSlot::angle(&mut self.start_angle)));
        numbers
    }

    /// True if the curve is hidden: the views of the application do not show it. As for a plane, hiding changes no
    /// state, so a hidden helix regenerates and a sweep can run along it as before.
    pub fn is_hidden(&self) -> bool {
        self.hidden
    }

    /// Hides the curve or shows it again.
    pub fn set_hidden(&mut self, hidden: bool) {
        self.hidden = hidden;
    }

    /// The circle the helix starts on.
    pub fn circle(&self) -> &Reference {
        &self.circle
    }

    /// The size by two of its pitch, height and revolutions.
    pub fn size(&self) -> HelixSize {
        self.size
    }

    /// The signed half angle of the cone, 0 for a cylinder, positive for a helix that widens as it rises.
    pub fn taper(&self) -> f64 {
        self.taper
    }

    /// True for a left-handed helix, which turns clockwise about its axis seen from its tip as it rises.
    pub fn is_left_handed(&self) -> bool {
        self.left_handed
    }

    /// The angle from the x axis of the circle at which the helix starts, counterclockwise about its axis.
    pub fn start_angle(&self) -> f64 {
        self.start_angle
    }

    /// True if the helix rises against the normal of its circle.
    pub fn is_reversed(&self) -> bool {
        self.reverse
    }

    /// The references, in the order of the fields: the circle.
    pub fn references(&self) -> Vec<&Reference> {
        vec![&self.circle]
    }

    /// Replaces reference number `index` in the order of [`HelixFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        assert_eq!(index, 0, "a helix feature has one reference, the circle");
        self.circle = reference;
    }

    /// Regenerates the helix:
    ///
    /// 1. **Size and taper:** the pitch, height and revolutions by [`HelixSize::resolved`]; a taper not below a quarter
    ///    turn in magnitude is [`ParameterError::HelixTaper`].
    /// 2. **Circle:** its centre c, radius r, unit normal n and x axis x: of a circle or an arc of a planar sketch the
    ///    normal and the x axis of the sketch, of an edge on a circle those of the frame of its circle.
    /// 3. **Curve:** the axis a = n, or −n reversed; the frame with the origin c, z = a and x turned about a by the start
    ///    angle; the helix of that frame with the radius r ([`SurfaceCurve::helix`]) over [0, 1]. A radius at its end
    ///    r + h·tan α within the linear resolution is [`ParameterError::HelixRadius`].
    /// 4. **State:** the curve joins the curves of the state as a curve of one piece over [0, 1], named as the feature,
    ///    with its points Start and End ([`CurveEntry::new`]); the world does not change.
    ///
    /// # Errors
    /// [`ParameterError::HelixSize`], [`ParameterError::HelixTaper`], [`ParameterError::HelixRadius`];
    /// [`FeatureError::Reference`] with the index of the reference, with [`ReferenceError::WrongKind`] if it is not of a
    /// kind its place takes or no circle or arc of a planar sketch and no edge on a circle.
    ///
    /// # Cost
    /// The resolution of the reference; O(1) otherwise.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let (_, height, revolutions) = self.size.resolved().map_err(FeatureError::Parameter)?;
        let below_quarter = self.taper.is_finite()
            && compare_exact(
                self.taper.abs(),
                FRAC_PI_2,
                "an angle as the user gave it against a quarter turn, where its tangent ends",
            ) == Ordering::Less;
        if !below_quarter {
            return Err(FeatureError::Parameter(ParameterError::HelixTaper {
                taper: self.taper,
            }));
        }
        let hit = ctx.resolve_among(0, &HelixFeature::CIRCLE_KINDS, Need::One)?.hits[0];
        let base = base_circle(ctx.input(), hit).ok_or(FeatureError::Reference(0, ReferenceError::WrongKind))?;
        let (sine, cosine) = sin_cos(self.taper);
        let end = base.radius + height * sine / cosine;
        match classify(end, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => {
                return Err(FeatureError::Parameter(ParameterError::HelixRadius { radius: end }));
            }
        }
        let axis = if self.reverse { -base.normal } else { base.normal };
        let (s, c) = sin_cos(self.start_angle);
        let start = base.x * c + axis.cross(base.x) * s;
        let frame = Frame::new(base.center, axis, start).expect("the x axis of a circle lies across its normal");
        let helix = SurfaceCurve::helix(&frame, base.radius, height, revolutions, self.left_handed, self.taper);
        let name = self.header.name().clone();
        let chain = CurveChain::single(Curve::Surface(Arc::new(helix)), 0.0, 1.0);
        let entry = CurveEntry::new(name.clone(), chain, vec![name], vec![LINEAR_RESOLUTION; 2], vec![None])
            .map_err(FeatureError::Curve)?;
        ctx.state_mut().push_curve(entry);
        Ok(())
    }
}

/// The circle of `hit` in space: of a circle or an arc of a sketch in a plane ([`crate::SketchEntry::plane`]) with the
/// normal and the x axis of the sketch,
/// of an edge on a circle with those of the frame of its circle; none for another object.
///
/// # Cost
/// O(1).
fn base_circle(input: &State, hit: Located) -> Option<BaseCircle> {
    match hit {
        Located::SketchEntity(s, e) => {
            let entry = input.sketch_at(s);
            let (sketch, frame) = (&entry.sketch, entry.plane()?);
            let center = match &sketch.entity(e).geometry {
                EntityGeometry::Circle(c) => c.center,
                EntityGeometry::Arc(a) => a.center,
                _ => return None,
            };
            let placed = sketch.entity_curve(e).ok().flatten()?;
            let Curve::Circle(circle) = placed.curve else {
                return None;
            };
            Some(BaseCircle {
                center: frame.global(sketch.point(center).position),
                radius: circle.radius(),
                normal: frame.z(),
                x: frame.x(),
            })
        }
        Located::Edge(e) => match input.world().edge(e).curve() {
            Curve::Circle(circle) => Some(BaseCircle {
                center: circle.frame().origin(),
                radius: circle.radius(),
                normal: circle.frame().z(),
                x: circle.frame().x(),
            }),
            _ => None,
        },
        _ => None,
    }
}
