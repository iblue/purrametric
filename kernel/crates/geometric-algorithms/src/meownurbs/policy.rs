//! The thresholds of the meowNURBS fill, each with what it decides.
//!
//! Ported as they were from an earlier implementation; most of them are measured values, to be replaced by rules
//! derived from the tolerances.

#![allow(dead_code, reason = "ported thresholds: some serve the fills still to be ported")]

/// The thresholds of the fill.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Policy {
    /// A dome's fourth derivatives are central differences of the third,
    /// this share of a span apart (exact within a span of the quintics G3
    /// uses).
    pub dome_fourth_step: f64,
    /// The multipliers' rounds (the full fill's, a dome's) stop where the
    /// worst row improves by less than this share of itself.
    pub alm_stall: f64,
    /// Parameter correction moves a sample this share of a span at most per
    /// round (far feet come from a fill not yet settled).
    pub correct_reach: f64,
    /// meowNURBS: a vertex is fit for G3 where the rate of curvature's
    /// residual (times the piece's length squared) is within this (ten
    /// times `fit_order`'s).
    pub fit_rate: f64,
    /// meowNURBS: a relief's blend counts from this on (a sample within
    /// the relief).
    pub relief_from: f64,
    /// meowNURBS: a derivative laid at an angle below this (rad) off the
    /// face keeps its length (the arc over its chord is the chord).
    pub arc_from: f64,
    /// A height field's continuation (`spline_ls::Continuation`): its
    /// conjugate gradients stop where their correction to the heights (their
    /// error) is within this share of the fill's tolerance.
    pub pcg_correction: f64,
    /// The continuation's costs in iterations of its conjugate gradients
    /// (`spline_ls::Costs`): a banded factorization this much per unit of
    /// its band (measured: 0.19 for systems of n b² below 1e8, 12 to 30
    /// iterations at bands of 66 to 156; 0.10 to 0.15 above, where it runs
    /// in blocks), and a solve by conjugate gradients this much more than
    /// a direct one before its first iteration (a direct solve is 0.55 to
    /// 0.78 of an iteration).
    pub factor_cost: f64,
    pub pcg_start: f64,
    /// Parameters (a band's round the ring) and lengths (of a stretch of
    /// the chain) within this are the same: one knot, a stretch of no
    /// length (kept whole over any plane).
    pub same_knot: f64,
    /// A band's vertices within this of a turn are at one x (a break of both
    /// rims); a guide's foot within this of a rim is at the rim.
    pub same_x: f64,
    /// A piece of a band's rim turning less than this in all (rad) is no
    /// round (a sliver's rounding): it asks for no spans of its own.
    pub turning: f64,
    // the fill and its driver, the full fill, height fields, domes (`fair.rs`)
    /// Spans across the domain's shorter side at least, at first (growing
    /// with the others).
    pub spans_across: f64,
    /// Refinement: spans times this per round; it goes on while the boundary
    /// gets at least this much closer per round.
    pub spans_grow: f64,
    pub refine_gain: f64,
    /// Boundary samples per span length.
    pub samples_per_span: f64,
    /// Energy weight outside the domain (relative).
    pub outside: f64,
    /// A trace of the energy's scale on the diagonal (keeps the unused
    /// corners of the rectangle determined).
    pub tikhonov: f64,
    /// Constraint weight relative to the energy (per unknown, on average).
    pub penalty: f64,
    /// Share of a G2/G3 target's change taken per update.
    pub jet_damp: f64,
    /// G3 rows weigh this much of the others (the most fragile continuity).
    pub g3_weight: f64,
    /// Faces beside two edges at a corner count as one smooth surface when
    /// their normals agree within this (rad); else G1 and up are relaxed there,
    /// within this many spans of the corner.
    pub corner_angle: f64,
    pub corner_spans: f64,
    /// The fill meets its edges within this fraction of its size (and at least
    /// the modelling resolution).
    pub fit_rel: f64,
    /// A vertex turning more than this (rad) is one of a four-sided chain's corners.
    pub side_corner: f64,
    /// A fill by meowNURBS tangent to walls standing round its gap that runs
    /// back between them, behind its chain by more than this share of its size,
    /// is refused.
    pub dive: f64,
    /// A ring is filled over a plane by meowNURBS where it rises along the
    /// plane's normal by at most this many times its width over the plane, at
    /// its steepest (a round about a box's top: once; a rounded square to a
    /// round 60 behind it and 0.2 inside it over the plane: 300 times, a wall
    /// over a strip narrower than a span, which ran out in fins 40 long).
    pub ring_steep: f64,
    /// The plane's normal: tilted up to this much (rad) from the chain's best
    /// fit or its faces' normal (in `TILT_STEPS` steps and `AZIMUTHS`
    /// directions), a tilt costing this much of the least length kept over
    /// the plane.
    pub tilt_max: f64,
    pub tilt_cost: f64,
    /// Tilted planes are tried only when the untilted ones score below this.
    pub tilt_when: f64,
    /// Corners turning less than this (rad) do not count in choosing the plane.
    pub corner_turn: f64,
    /// A kink: the chain turns in space but less than this (rad) over the
    /// plane; samples within this many spans of it weigh this much.
    pub kink_angle: f64,
    /// ... or keeps less than this share of its turn over the plane.
    pub kink_kept: f64,
    pub kink_spans: f64,
    pub kink_weight: f64,
    /// Parameter correction near kinks steps this far toward the foot points.
    pub kink_relax: f64,
    /// A fill reaching farther off its edges' box than this share of its size
    /// is refused (continuity it cannot meet).
    pub far_off: f64,
    /// ... or missing its edges by more than this share of its size.
    pub far_dev: f64,
    /// ... or tangent to the faces beside it, where asked, only within this
    /// (rad).
    pub g1_fail: f64,
    /// The height field's rows meet their tolerances in least squares: G1
    /// within this angle (rad), G2 within this curvature (1/mm); their weight
    /// against the energy starts at this, grows tenfold while the worst row
    /// shrinks to below this share of it, and stops at the last. Rounds of the
    /// G2/G3 targets per weight.
    pub g1_tol: f64,
    pub g2_tol: f64,
    pub weight_start: f64,
    pub weight_gain: f64,
    pub weight_max: f64,
    /// The share of rows the weight is raised for (the rest: data the splines
    /// cannot follow).
    pub rows_met: f64,
    /// A full fill folds where its parameters over the plane keep less than
    /// this share of their area; it is then a height field over the plane,
    /// unless a face beside it asked for tangency turns its normal past this
    /// cosine of the plane's (a wall).
    pub fold_kept: f64,
    pub height_cos: f64,
    /// Control points outside the rim (a height field's spline covers the
    /// rim's rectangle) cost next to no energy and are thrown about
    /// to meet the rim's samples, the net a noise along the rim and the fill
    /// rippling there. Across every knot line, in the rows of control points
    /// reaching outside the rim, the jump of the spline's highest derivative
    /// weighs this much of the plate: the net runs on over the rim as the
    /// polynomial it is inside (no jump for any fill that is one polynomial
    /// there: the inside is not biased, as it would be by an energy of its own
    /// outside).
    pub outside_smooth: f64,
    /// Where the rim runs on (turning less than `corner_turn`) from one piece to
    /// the next and its curvature jumps (a line into a round), a fill with
    /// continuous curvature holds it only tangent to the round's plane there;
    /// forced onto it, it twists to that plane within a span and buckles. Its
    /// position rows within `jump_spans` spans of such a joint are held to this
    /// share of the jump times the span squared instead (falling off to the
    /// tolerance), about what the spline can follow. The rim's curvature
    /// either side: over this share of the fill's size.
    pub jump_tol: f64,
    pub jump_spans: f64,
    pub jump_step: f64,
    /// Variation fairing: the plate's share beside the third derivatives (at
    /// the fill's size: both then curvatures squared), keeping the heights
    /// determined where the rim's rows weigh little.
    pub variation_plate: f64,
    /// Curvature fairing: settled once the heights move less than this
    /// share of the tolerance per round.
    pub fair_settled: f64,
    /// Domes: every edge asked for tangency has its wall standing round the gap
    /// (so no height field), the wall leaving it (away from the face: −into_face)
    /// within `dome_tilt` (rad) of the plane's normal, toward the fill's outward
    /// side. The fill leaves each edge along its wall at `dome_rise` times the
    /// domain's speed (a disc: about a hemisphere; a slot: a half round), its
    /// length and skew there within `dome_shape` of that. Its parameters must
    /// keep `dome_regular` of their mean area in space everywhere (else it
    /// folds).
    pub dome_tilt: f64,
    pub dome_rise: f64,
    pub dome_shape: f64,
    pub dome_regular: f64,
    /// A dome's rectangle reaches this share of the domain's extent past it
    /// on each side (some spans).
    pub dome_pad: f64,
    /// A dome's rows weigh this much against the energy (their tolerances
    /// relative), their multipliers settled until they are within this share
    /// of their tolerances.
    pub dome_penalty: f64,
    pub dome_exact: f64,
    /// G2 of a dome within `g2_tol` and at most this over its size (1/mm: the
    /// dome's own curvature is some 3 over its size).
    pub dome_g2: f64,
    /// Rows within this many spans of a joint of the chain (its curvature
    /// jumping) are met in least squares, their weight falling with the
    /// square of their distance's share of that to at least this.
    pub dome_joint_spans: f64,
    pub dome_joint_weight: f64,
    /// The chain's curvature jumps at a vertex by more than this share (of
    /// itself and one over the fill's size): a joint.
    pub dome_joint_kappa: f64,
    // meowNURBS (`meow.rs`)
    /// The plate's share beside the third derivatives' energy, over the domain's
    /// area (60 over a 60 mm square: the curvature's variation measured on the
    /// surface is lowest about there, and its peaks less than half the third
    /// derivatives' alone).
    pub plate: f64,
    /// The energy's weight outside the domain (the control points just outside
    /// are the slack the fill meets its edges with: a full weight there costs
    /// the fit inside).
    pub outside_meow: f64,
    /// The position's penalty, times the fifth power of a span (the energy's
    /// own size per span), and the derivatives' against it per order: a share
    /// of a span to twice the order (what the splines can follow of a
    /// derivative falls by a span per order), the third's a tenth of that.
    pub weight: f64,
    pub order_span: f64,
    pub order_weight: [f64; 4],
    /// The relief at a vertex: this much of the two pieces' mean length per
    /// radian the normals differ by there, and at least this much of it per
    /// order (first to third); between a piece's two reliefs this share of it
    /// stays in full continuity.
    pub relief: f64,
    pub relief_min: [f64; 3],
    pub relief_keep: f64,
    /// A piece shorter than this share of a span is a sliver (see `solve_meow`).
    pub sliver: f64,
    /// The weight of an order's rows within its relief, against those in full.
    pub relief_weight: f64,
    /// A joint (the chain running on, its curvature jumping) eases the rows
    /// within this many spans of it along the chain, either way, to this weight:
    /// over this share of that length, rising to the full weight over the rest.
    /// Shorter, or heavier, and the ripples are back; longer, or lighter, and
    /// the fill is further off its edges about the joint for nothing.
    pub joint_spans: f64,
    pub joint_weight: f64,
    pub joint_core: f64,
    /// The joints are held after all where the fill, with them eased, ends up
    /// off its edges by more than this share of what it may be at the most
    /// (`far_dev`): joints too tight for the finest grid (a round a span or two
    /// wide in a wide fill), which eased would be refused, or stand far off
    /// them, where held the fill stands, rippled.
    pub joint_far: f64,
    /// A piece fit for its continuity at a vertex where the piece it meets is
    /// not gives way over this many spans.
    pub theirs_spans: f64,
    /// A vertex is fit for a continuity when the normal forced on the fill there
    /// is the face's within this (rad), and the higher orders' residuals (times
    /// the length to their order less one) within this.
    pub fit_angle: f64,
    pub fit_order: f64,
    /// The chain turning by more than this at a vertex: a corner, the edge met
    /// there a curve across this one's face; less: a smooth joint.
    pub joint_turn: f64,
    /// The share of the direction along the face away from the edge in the laid
    /// derivative's direction, per radian the fill before stands off the face.
    pub lay_away: f64,
    /// A piece left apart is tangent to the face beside it the other way, lying
    /// over it, where the fill before's derivative across runs along the face
    /// back from the edge by more than this share of its length, on average
    /// along the piece (a half: within 60° of the face).
    pub lay_over: f64,
    /// A guide's weight per length, times its length over the fill, the fourth
    /// power of the fill's width where it runs, and (1 − s) / s for the strength
    /// s: so that a guide along the middle of a square fill held flat at its
    /// edges, a tenth of its size above it, draws the fill half of the way up at
    /// s = 0.5 (see the tests).
    pub guide_unit: f64,
    /// The width a guide's weight is laid out for is at least this share of the
    /// fill's size (a guide hugging an edge would weigh without bound).
    pub guide_width_min: f64,
    /// The strength a guide has at the most (1 would be an endless weight).
    pub guide_max: f64,
    /// Samples along a guide: this share of a span apart.
    pub guide_spacing: f64,
    /// The rounding of the relief's ramp (the share of its length at each end
    /// the slope rises over).
    pub ramp_round: f64,
    // meowNURBS over a band (`band.rs`)
    /// Spans round the ring: one for every so much (rad) a
    /// piece of a rim turns (a quarter round: four), no shorter than this share
    /// of the band's width (a round with four spans of a 760th of the width
    /// each, 0.2 on a band 60 wide, drew the band in position only 6 past the
    /// other rim along its corner's line: the energy is of the parameters, and
    /// the corner's few spans outweigh the rest of the turn).
    pub span_turn: f64,
    pub span_finest: f64,
    /// From short spans to long ones (round the ring away from a tight piece,
    /// across away from a rim that holds rows) each is this many times the one
    /// before.
    pub grade: f64,
    /// A rim's row is fitted within this (its edges' pcurves are lines of the
    /// grid within ten times that), a row of derivatives within this share of
    /// the first span across at its rim (what it is off by, it is off by from
    /// one span along to the next: a share of the width, 6e-4 of 60, showed as
    /// stripes in the curvature of a corner round of 0.2, its spans 0.08).
    pub rim_fit: f64,
    pub row_fit: f64,
    /// A vertex's rule reaches this many spans into the pieces held either side
    /// (half of a piece at the most).
    pub vertex_spans: f64,
    /// Faces beside two pieces whose normals differ by more than this (rad) at
    /// their vertex meet in a corner.
    pub corner_faces: f64,
    /// The normal's rate of turning along the rim jumps at a joint when the two
    /// rates differ by more than this over the shorter piece's length.
    pub joint_jump: f64,
    /// Targets either side of a vertex agree within this share of their size.
    pub same_target: f64,
    /// A derivative across leaves its rim away from the face beside by at least
    /// this share of its length (the other rim behind the face: the band would
    /// fold back over it).
    pub away_min: f64,
    pub away_round: f64,
    /// Away from its guides the band is held to what it is without them: free
    /// within this share of its reach (see `stay_of`) of a guide's nearest
    /// points, held in full from this share on, by a spring that lets a shift
    /// die out over this share of the reach.
    pub stay_near: f64,
    pub stay_far: f64,
    pub stay_length: f64,
    /// A face whose first fundamental form's determinant is within this has
    /// no jet (`height_jet`: its parameters collapse there).
    pub metric_min: f64,
    /// The fill's edges' curves over it are fitted within this share of its
    /// tolerance.
    pub pcurve_fit: f64,
    /// A band's derivative laid at less than this sine off the face: the arc
    /// over its chord by its series.
    pub arc_series: f64,
    /// A band's corner between two faces: along the edge they meet in where
    /// that leans this share at least along the faces' ways off the rim;
    /// else the mean of the two targets.
    pub corner_lean: f64,
    /// A band's short spans at a rim that holds rows reach this share of
    /// its width at most.
    pub rim_spans: f64,
}

impl Policy {
    /// The policy of the default accuracy.
    /// The thresholds in use.
    pub const DEFAULT: Policy = Policy {
        dome_fourth_step: 1e-4,
        alm_stall: 0.999,
        correct_reach: 0.25,
        fit_rate: 1e-3 * 10.0,
        relief_from: 1e-9,
        arc_from: 1e-6,
        pcg_correction: 1e-3,
        factor_cost: 0.2,
        pcg_start: 0.25,
        same_knot: 1e-12,
        same_x: 1e-9,
        turning: 0.1,
        spans_across: 6.0,
        spans_grow: 1.5,
        refine_gain: 1.25,
        samples_per_span: 3.0,
        outside: 1e-3,
        tikhonov: 1e-12,
        penalty: 1e6,
        jet_damp: 0.5,
        g3_weight: 1e-2,
        corner_angle: 2e-3,
        corner_spans: 1.0,
        fit_rel: 2e-6,
        side_corner: 0.3,
        dive: 0.05,
        ring_steep: 2.0,
        tilt_max: 1.1,
        tilt_cost: 0.05,
        tilt_when: 0.5,
        corner_turn: 0.3,
        kink_angle: 0.01,
        kink_kept: 0.25,
        kink_spans: 2.0,
        kink_weight: 1e-3,
        kink_relax: 1.8,
        far_off: 1.0,
        far_dev: 1e-3,
        g1_fail: 0.05,
        g1_tol: 1e-3,
        g2_tol: 5e-3,
        weight_start: 1e1,
        weight_gain: 0.5,
        weight_max: 1e6,
        rows_met: 0.95,
        fold_kept: 0.3,
        height_cos: 0.2,
        outside_smooth: 0.01,
        jump_tol: 0.1,
        jump_spans: 2.0,
        jump_step: 1.5e-3,
        variation_plate: 1e-2,
        fair_settled: 1.0,
        dome_tilt: 0.7,
        dome_rise: 2.0,
        dome_shape: 1e-3,
        dome_regular: 0.02,
        dome_pad: 0.15,
        dome_penalty: 1e6,
        dome_exact: 0.01,
        dome_g2: 0.02,
        dome_joint_spans: 3.0,
        dome_joint_weight: 1e-3,
        dome_joint_kappa: 0.01,
        plate: 60.0,
        outside_meow: 1e-2,
        weight: 1.3e5,
        order_span: 0.76,
        order_weight: [1.0, 1.0, 1.0, 0.1],
        relief: 0.3,
        relief_min: [0.108, 0.162, 0.216],
        relief_keep: 1.0 / 3.0,
        sliver: 0.25,
        relief_weight: 1e-3,
        joint_spans: 2.0,
        joint_weight: 1e-2,
        joint_core: 0.75,
        joint_far: 0.5,
        theirs_spans: 2.5,
        fit_angle: 5e-4,
        fit_order: 1e-3,
        joint_turn: 0.05,
        lay_away: 0.05,
        lay_over: 0.5,
        guide_unit: 1.0e4,
        guide_width_min: 0.05,
        guide_max: 0.98,
        guide_spacing: 0.5,
        ramp_round: 0.25,
        span_turn: std::f64::consts::FRAC_PI_8,
        span_finest: 1.0 / 400.0,
        grade: 1.5,
        rim_fit: 1e-7,
        row_fit: 5e-5,
        vertex_spans: 2.5,
        corner_faces: 1e-3,
        joint_jump: 1e-4,
        same_target: 1e-6,
        away_min: 0.25,
        away_round: 0.1,
        stay_near: 0.2,
        stay_far: 0.6,
        stay_length: 0.1,
        metric_min: 1e-30,
        pcurve_fit: 0.05,
        arc_series: 1e-4,
        corner_lean: 0.3,
        rim_spans: 0.4,
    };
}
