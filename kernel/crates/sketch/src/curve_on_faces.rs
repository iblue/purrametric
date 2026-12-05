//! The Curve on the Faces of a Surface Sketch that a fixed curve of it was converted from: an Edge of the Faces, or a
//! piece of the image of a curve of another Surface Sketch on them. The fixed curve is that Curve laid into the flat;
//! its image on the Faces is the Curve itself, over the range its parameter maps to, where the image of its curve in
//! the flat would lie on the Curve only within the accuracy of the flattening.
//!
//! The derivation that converts the curve hands the Curve over with the fixed curve ([`crate::FixedCurveEntity`]) and
//! yields it anew at every regeneration, as it yields the curve; the sketch carries it as data and never computes with
//! it, as it carries its Faces laid flat. Whoever puts the curves of the sketch onto its Faces takes it from there.

use std::cmp::Ordering;

use pm_geometry::{Curve, PCurve, Surface};
use pm_naming::Name;
use pm_numerics::{compare_exact, same_parameter};

/// The Curve on the Faces of a Surface Sketch that a fixed curve was converted from (module doc), with the affine maps
/// from the parameter t of the fixed curve to the parameters of the Curve and of its curve in the parameter plane of
/// its Face.
///
/// Invariant: the factors of both maps are not zero; `range` ascends and is the range of the fixed curve it is kept
/// for; over it, `curve` at `curve_map.0` · t + `curve_map.1` is the point of `surface` at `pcurve`(`pcurve_map.0` · t +
/// `pcurve_map.1`) (within the tolerance of an Edge, for the Curve of an Edge and its curve on a Face), and lies under
/// the point of the fixed curve at t on the Faces as they were laid flat when it was converted; where `edge` names an
/// Edge, the Curve lies on it, and `ends` are none. Established by the derivation that yields the fixed curve, and kept
/// by [`CurveOnFaces::reparametrized`] and [`CurveOnFaces::within`].
///
/// # Cost
/// The Curve, the curve in the parameter plane and the Surface (each a few hundred bytes, a NURBS shared), three names
/// and about 100 bytes; shared by the fixed curve behind an `Arc`.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveOnFaces {
    /// The Face the Curve lies on, by name.
    pub face: Name,
    /// The Surface of the Face when the curve was converted: on a Face that lies on another Surface since, the Curve
    /// lies no longer.
    pub surface: Surface,
    /// The Curve, in the coordinates of the part: the Curve of the Edge, or of the piece of the image.
    pub curve: Curve,
    /// The parameter of `curve` at the parameter t of the fixed curve, (scale, shift): scale · t + shift.
    pub curve_map: (f64, f64),
    /// The curve of the Curve in the parameter plane of `surface`: the curve of the Edge on the Face, or that of the
    /// piece of the image.
    pub pcurve: PCurve,
    /// The parameter of `pcurve` at the parameter t of the fixed curve, (scale, shift): scale · t + shift.
    pub pcurve_map: (f64, f64),
    /// The range of the parameter of the fixed curve, ascending.
    pub range: (f64, f64),
    /// The Edge of the Face the Curve lies on, by name; none for a Curve inside the Face.
    pub edge: Option<Name>,
    /// Per end of `range`, the Edge of the Face the Curve ends on, crossing it, by name with its parameter there; none
    /// for an end inside the Face, and at both ends of a Curve that lies on an Edge.
    pub ends: [Option<(Name, f64)>; 2],
}

impl CurveOnFaces {
    /// The same Curve kept for a curve whose parameter t′ is the parameter `scale` · t′ + `shift` of the curve this one
    /// is kept for: the maps composed with that one, the range carried back by it, and where the map reverses the
    /// direction (`scale` < 0), the ends of the range, with their Edges, swapped.
    ///
    /// # Parameters
    /// - `scale`: the factor of the parameter of the old curve over that of the new one, not zero.
    /// - `shift`: the offset of the parameter of the old curve.
    ///
    /// # Returns
    /// The Curve with its maps from the parameter of the new curve.
    ///
    /// # Preconditions
    /// `scale` is finite and not zero, `shift` finite.
    ///
    /// # Cost
    /// O(1) besides the clones of the curves, the Surface and the names.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Line2, PCurve, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_sketch::CurveOnFaces;
    ///
    /// // The x axis of the world from 0 to 4, on the plane z = 0, kept for a curve of the same parameter.
    /// let kept = CurveOnFaces {
    ///     face: Name::numbered(None, Token::Face, 1),
    ///     surface: Surface::Plane(Plane::new(Frame::WORLD)),
    ///     curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///     curve_map: (1.0, 0.0),
    ///     pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
    ///     pcurve_map: (1.0, 0.0),
    ///     range: (0.0, 4.0),
    ///     edge: None,
    ///     ends: [Some((Name::numbered(None, Token::SideEdge, 1), 0.5)), None],
    /// };
    /// // For a curve that runs the other way at half the speed: t = −2 t′ + 4, so t′ runs from 0 to 2.
    /// let turned = kept.reparametrized(-2.0, 4.0);
    /// assert_eq!(turned.range, (0.0, 2.0));
    /// assert_eq!(turned.curve_map, (-2.0, 4.0));
    /// assert!(turned.ends[0].is_none() && turned.ends[1].is_some(), "the start is the old end");
    /// ```
    pub fn reparametrized(&self, scale: f64, shift: f64) -> CurveOnFaces {
        let reverses = match compare_exact(
            scale,
            0.0,
            "the factor of an affine map of a parameter, not zero by precondition; its sign tells the direction",
        ) {
            Ordering::Less => true,
            Ordering::Greater => false,
            Ordering::Equal => panic!("the factor of a map of a parameter is not zero"),
        };
        let composed = |(s, h): (f64, f64)| (s * scale, s * shift + h);
        let back = |t: f64| (t - shift) / scale;
        let (r0, r1) = (back(self.range.0), back(self.range.1));
        let (range, ends) = match reverses {
            true => ((r1, r0), [self.ends[1].clone(), self.ends[0].clone()]),
            false => ((r0, r1), self.ends.clone()),
        };
        CurveOnFaces {
            face: self.face.clone(),
            surface: self.surface.clone(),
            curve: self.curve.clone(),
            curve_map: composed(self.curve_map),
            pcurve: self.pcurve.clone(),
            pcurve_map: composed(self.pcurve_map),
            range,
            edge: self.edge.clone(),
            ends,
        }
    }

    /// The same Curve kept for the part [a, b] of the curve: the range [a, b], and of the Edges at the ends those at the
    /// ends of the range that are ends of the part (within the parameter resolution); an end of the part inside the
    /// range lies inside the Face.
    ///
    /// # Parameters
    /// - `a`: the start of the part.
    /// - `b`: its end.
    ///
    /// # Returns
    /// The Curve kept for the part.
    ///
    /// # Preconditions
    /// a < b, both within the range (up to the parameter resolution).
    ///
    /// # Cost
    /// O(1) besides the clones of the curves, the Surface and the names.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Line2, PCurve, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_sketch::CurveOnFaces;
    ///
    /// let edge = |n| Some((Name::numbered(None, Token::SideEdge, n), 0.5));
    /// let kept = CurveOnFaces {
    ///     face: Name::numbered(None, Token::Face, 1),
    ///     surface: Surface::Plane(Plane::new(Frame::WORLD)),
    ///     curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///     curve_map: (1.0, 0.0),
    ///     pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
    ///     pcurve_map: (1.0, 0.0),
    ///     range: (0.0, 4.0),
    ///     edge: None,
    ///     ends: [edge(1), edge(2)],
    /// };
    /// // The first half ends inside the Face; it keeps the Edge at its start.
    /// let half = kept.within(0.0, 2.0);
    /// assert_eq!(half.range, (0.0, 2.0));
    /// assert!(half.ends[0].is_some() && half.ends[1].is_none());
    /// ```
    pub fn within(&self, a: f64, b: f64) -> CurveOnFaces {
        let at_start = same_parameter(a, self.range.0);
        let at_end = same_parameter(b, self.range.1);
        CurveOnFaces {
            range: (a, b),
            ends: [
                self.ends[0].clone().filter(|_| at_start),
                self.ends[1].clone().filter(|_| at_end),
            ],
            ..self.clone()
        }
    }
}
