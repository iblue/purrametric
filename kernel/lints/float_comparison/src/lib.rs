//! The lint `float_comparison` of the kernel: outside `pm-numerics`, floating-point numbers are not compared with
//! operators or comparing methods, but with the functions of `pm-numerics` for the kind of quantity, and those are
//! called as their contracts require (an exact comparison with its reason, a comparison with a tolerance with a named
//! one).
//!
//! Decision: a lint on the typed HIR of the compiler (Dylint), so that a comparison is found by the types of its
//! operands. Rejected: Clippy alone, which has lints for `==` on floats (`float_cmp`) but none for `<`, `min`, `max`,
//! `clamp` or `signum`, and none that knows the functions of the kernel; a search of the text, which does not know
//! whether `a < b` compares integers or floats; a newtype for measured quantities with three-valued comparisons, which
//! would have to carry the whole arithmetic of `f64` through every layer.

#![feature(rustc_private)]
#![warn(unused_extern_crates)]

extern crate rustc_ast;
extern crate rustc_attr_ir;
extern crate rustc_hir;
extern crate rustc_middle;
extern crate rustc_span;

use clippy_utils::consts::ConstEvalCtxt;
use clippy_utils::diagnostics::{span_lint_and_help, span_lint_hir_and_then};
use clippy_utils::is_inside_always_const_context;
use rustc_ast::LitKind;
use rustc_hir::def_id::{CRATE_DEF_ID, DefId, LOCAL_CRATE};
use rustc_attr_ir::Attribute;
use rustc_hir::{BinOpKind, Expr, ExprKind, HirId, Node, Pat, PatKind, UnOp};
use rustc_lint::{LateContext, LateLintPass, LintContext};
use rustc_middle::ty::{self, Ty};
use rustc_span::{Span, sym};

dylint_linting::declare_late_lint! {
    /// ### What it does
    ///
    /// Reports, outside the crate `pm-numerics` and outside the compilation of tests:
    ///
    /// - a comparison operator (`<`, `>`, `<=`, `>=`, `==`, `!=`) whose operands are `f64` or `f32`, or a value of them
    ///   (`Vec3`, `Option<f64>`, a tuple, an array), whose comparison compares its floats exactly;
    /// - a comparing method of `f64` or `f32` (`partial_cmp`, `total_cmp`, `min`, `max`, `clamp`, `signum`,
    ///   `is_sign_negative`, `is_sign_positive`, and `lt`, `le`, `gt`, `ge`, `eq`, `ne`), called or passed as a
    ///   function (`f64::max`, `f64::total_cmp`); a closure given to `sort_by`, `max_by` and the like is found by the
    ///   comparison inside it;
    /// - a test whether a range of floats contains a value (`(lo..=hi).contains(&t)`), and a pattern that matches a
    ///   float by a literal or a range (`0.0..=1.0 =>`);
    /// - a call of `compare_exact`, `smaller_exact`, `larger_exact`, `clamp_exact` or `equal_exact` whose reason is not a
    ///   non-empty string literal;
    /// - an `allow(float_comparison)` on anything smaller than an item: a statement or an expression;
    /// - a call of `compare_with_tolerance`, `classify` or one of the comparisons of `pm-numerics` for a kind of
    ///   quantity (`coincides`, `is_parallel_within`, `is_perpendicular_within`, `side_within`,
    ///   `is_same_direction_within`, `touch_zone`, `is_tangent_within`) whose tolerance is a floating-point literal.
    ///
    /// Integers, `usize` and `Ordering` compare with operators; so does an expression in a constant context (a `const`
    /// item, a `const` block) or one whose operands are both constants.
    ///
    /// ### Why is this bad?
    ///
    /// A comparison of measured quantities has three answers: less, within the tolerance, greater. A two-valued
    /// comparison turns the noise into a side, and an ε at the operator only moves the point where it flips.
    /// Measured quantities are compared with `compare_with_tolerance` and a tolerance named and derived from the
    /// tolerance model, and `Within` is handled explicitly; exactly comparable ones (knots of one curve, values whose
    /// order the construction guarantees) with `compare_exact` and the reason at the call.
    ///
    /// ### Exceptions
    ///
    /// An item that must compare with an operator says why, in the form that compiles without the lint as well:
    /// `#[cfg_attr(dylint_lib = "float_comparison", allow(float_comparison, reason = "..."))]`.
    ///
    /// ### Example
    ///
    /// ```rust
    /// if distance < tol {
    ///     merge();
    /// }
    /// ```
    ///
    /// Use instead:
    ///
    /// ```rust
    /// match compare_with_tolerance(distance, radius, LINEAR_RESOLUTION) {
    ///     Comparison::Less => inside(),
    ///     Comparison::Within => on_the_boundary(),
    ///     Comparison::Greater => outside(),
    /// }
    /// ```
    pub FLOAT_COMPARISON,
    Warn,
    "a comparison of floating-point numbers outside pm-numerics"
}

/// The crate that implements the comparisons: the only one allowed to compare with operators.
const NUMERICS: &str = "pm_numerics";

/// The crates of the standard library, whose containers compare what they hold.
const STANDARD_CRATES: &[&str] = &["core", "alloc", "std"];

/// The methods of `PartialEq` and `PartialOrd`, which compare a type that holds floats as its operators do.
const COMPARISON_TRAIT_METHODS: &[&str] = &["partial_cmp", "lt", "le", "gt", "ge", "eq", "ne"];

/// The comparing methods of `f64` and `f32`.
const COMPARING_METHODS: &[&str] = &[
    "partial_cmp",
    "total_cmp",
    "min",
    "max",
    "clamp",
    "signum",
    "is_sign_negative",
    "is_sign_positive",
    "lt",
    "le",
    "gt",
    "ge",
    "eq",
    "ne",
];

/// The ranges of the standard library whose `contains` compares their bounds with the value.
const RANGES: &[&str] = &["Range", "RangeInclusive", "RangeFrom", "RangeTo", "RangeToInclusive"];

/// The exact comparisons of `pm-numerics` with the index of their reason among the arguments.
const EXACT: &[(&str, usize)] = &[
    ("compare_exact", 2),
    ("smaller_exact", 2),
    ("larger_exact", 2),
    ("smallest_exact", 2),
    ("largest_exact", 2),
    ("clamp_exact", 3),
    ("equal_exact", 2),
];

/// The comparisons of `pm-numerics` with a tolerance, with the index of the tolerance among the arguments (`self`
/// counted for methods).
const WITH_TOLERANCE: &[(&str, usize)] = &[
    ("compare_with_tolerance", 2),
    ("classify", 1),
    ("touch_zone", 2),
    ("is_tangent_within", 2),
    ("coincides", 2),
    ("is_parallel_within", 3),
    ("is_perpendicular_within", 3),
    ("side_within", 3),
    ("is_same_direction_within", 3),
];

/// The help of every report: the rule and the two functions.
const HELP: &str = "compare measured quantities with `pm_numerics::compare_with_tolerance` (or `classify`) and a \
                    named tolerance, handling `Within`; exactly comparable ones with `pm_numerics::compare_exact` and \
                    the reason as a string literal";

impl<'tcx> LateLintPass<'tcx> for FloatComparison {
    fn check_expr(&mut self, cx: &LateContext<'tcx>, expr: &'tcx Expr<'tcx>) {
        if is_exempt(cx, expr.hir_id, expr.span) {
            return;
        }
        match expr.kind {
            ExprKind::Binary(op, lhs, rhs) if is_comparison(op.node) => {
                if is_constant(cx, lhs) && is_constant(cx, rhs) {
                    return;
                }
                if is_float(cx, lhs) {
                    report(
                        cx,
                        expr.span,
                        "comparison operator on floating-point numbers outside pm-numerics",
                    );
                } else if holds_float(cx, cx.typeck_results().expr_ty(lhs)) {
                    report(
                        cx,
                        expr.span,
                        "comparison operator on a type that holds floating-point numbers outside pm-numerics",
                    );
                }
            }
            ExprKind::MethodCall(segment, receiver, args, _) => {
                let name = segment.ident.name.as_str();
                if COMPARING_METHODS.contains(&name) && is_float(cx, receiver) {
                    // From the name of the method on, so that each call of a chain has a place of its own.
                    let call = segment.ident.span.with_hi(expr.span.hi());
                    report(
                        cx,
                        call,
                        "comparing method of a floating-point number outside pm-numerics",
                    );
                }
                if COMPARISON_TRAIT_METHODS.contains(&name)
                    && !is_float(cx, receiver)
                    && holds_float(cx, cx.typeck_results().expr_ty(receiver))
                {
                    let call = segment.ident.span.with_hi(expr.span.hi());
                    report(
                        cx,
                        call,
                        "comparing method of a type that holds floating-point numbers outside pm-numerics",
                    );
                }
                if name == "contains" && is_float_range(cx, receiver) {
                    report(
                        cx,
                        expr.span,
                        "range test of a floating-point number outside pm-numerics",
                    );
                }
                if let Some(def_id) = cx.typeck_results().type_dependent_def_id(expr.hir_id) {
                    // The arguments of a method call leave out `self`.
                    check_arguments(cx, def_id, args, 1);
                }
            }
            ExprKind::Call(callee, args) => {
                if let Some(def_id) = fn_def(cx, callee) {
                    check_arguments(cx, def_id, args, 0);
                }
            }
            ExprKind::Path(_) => {
                if let Some(def_id) = fn_def(cx, expr)
                    && COMPARING_METHODS.contains(&cx.tcx.item_name(def_id).as_str())
                    && is_float_method(cx, expr, def_id)
                {
                    report(
                        cx,
                        expr.span,
                        "comparing method of a floating-point number outside pm-numerics",
                    );
                }
            }
            _ => {}
        }
    }

    fn check_pat(&mut self, cx: &LateContext<'tcx>, pat: &'tcx Pat<'tcx>) {
        if is_exempt(cx, pat.hir_id, pat.span) {
            return;
        }
        if matches!(pat.kind, PatKind::Expr(_) | PatKind::Range(..))
            && cx.typeck_results().pat_ty(pat).peel_refs().is_floating_point()
        {
            report(cx, pat.span, "pattern on a floating-point number outside pm-numerics");
        }
    }

    /// Reports at the level of the crate, not of the node: an `allow` on the node would silence its own report.
    fn check_attribute(&mut self, cx: &LateContext<'tcx>, attr: &'tcx Attribute) {
        let node = cx.tcx.hir_node(cx.last_node_with_lint_attrs);
        let below_an_item = matches!(
            node,
            Node::Expr(_) | Node::Stmt(_) | Node::LetStmt(_) | Node::Arm(_) | Node::Block(_) | Node::ExprField(_)
        );
        if below_an_item && allows_this_lint(attr) {
            span_lint_hir_and_then(
                cx,
                FLOAT_COMPARISON,
                cx.tcx.local_def_id_to_hir_id(CRATE_DEF_ID),
                attr.span(),
                "an exception of the comparison of floats below an item",
                |diag| {
                    diag.help("an exception stands at the item, where it says why");
                },
            );
        }
    }
}

/// True if `attr` is an `allow` that names this lint.
fn allows_this_lint(attr: &Attribute) -> bool {
    attr.has_name(sym::allow)
        && attr
            .meta_item_list()
            .is_some_and(|items| items.iter().any(|item| item.has_name(rustc_span::Symbol::intern("float_comparison"))))
}

/// True where nothing is reported: in a build of tests (its comparisons check, they do not decide), in `pm-numerics`,
/// in code a derive generates, and in a constant context.
fn is_exempt(cx: &LateContext<'_>, hir_id: HirId, span: Span) -> bool {
    cx.sess().is_test_crate()
        || cx.tcx.crate_name(LOCAL_CRATE).as_str() == NUMERICS
        || span.in_derive_expansion()
        || is_inside_always_const_context(cx.tcx, hir_id)
}

/// True for the comparison operators.
fn is_comparison(op: BinOpKind) -> bool {
    matches!(
        op,
        BinOpKind::Lt | BinOpKind::Le | BinOpKind::Gt | BinOpKind::Ge | BinOpKind::Eq | BinOpKind::Ne
    )
}

/// True if `expr` has the type `f64` or `f32`, behind any number of references.
fn is_float(cx: &LateContext<'_>, expr: &Expr<'_>) -> bool {
    cx.typeck_results().expr_ty(expr).peel_refs().is_floating_point()
}

/// True if `ty` is a value of floating-point numbers: an `f64` or an `f32`, a value type of `pm-numerics` (`Vec3`,
/// `Range`, ...) with them, or a tuple, array, slice or container of the standard library (`Option`, `Vec`) of such, behind
/// any number of references.
///
/// Decision: the types of the higher crates stay out, whatever they hold. Their `==` asks for the identity of a definition
/// (`Name`, `Surface`, `Curve`) or a variant (`Containment::Inside`), never for a measured quantity, and most of them are
/// no comparison of numbers at all. Rejected: every type with a float in a field, which reported such comparisons 139 of
/// 178 times.
fn holds_float<'tcx>(cx: &LateContext<'tcx>, ty: Ty<'tcx>) -> bool {
    let ty = ty.peel_refs();
    if ty.is_floating_point() {
        return true;
    }
    match *ty.kind() {
        ty::Tuple(elements) => elements.iter().any(|t| holds_float(cx, t)),
        ty::Array(element, _) | ty::Slice(element) => holds_float(cx, element),
        ty::Adt(adt, args) => {
            let krate = cx.tcx.crate_name(adt.did().krate);
            if krate.as_str() == NUMERICS {
                adt.all_fields()
                    .any(|f| holds_float(cx, cx.tcx.type_of(f.did).instantiate(cx.tcx, args).skip_normalization()))
            } else {
                STANDARD_CRATES.contains(&krate.as_str()) && args.types().any(|t| holds_float(cx, t))
            }
        }
        _ => false,
    }
}

/// True if `expr` is a range of the standard library over `f64` or `f32`, behind any number of references.
fn is_float_range(cx: &LateContext<'_>, expr: &Expr<'_>) -> bool {
    match cx.typeck_results().expr_ty(expr).peel_refs().kind() {
        ty::Adt(adt, args) => {
            cx.tcx.crate_name(adt.did().krate).as_str() == "core"
                && RANGES.contains(&cx.tcx.item_name(adt.did()).as_str())
                && args.types().next().is_some_and(is_float_type)
        }
        _ => false,
    }
}

/// True if `expr` evaluates to a constant at compile time, e.g. a literal or a named constant.
fn is_constant(cx: &LateContext<'_>, expr: &Expr<'_>) -> bool {
    ConstEvalCtxt::new(cx).eval(expr).is_some()
}

/// The function `expr` names, if it is a function item (a path to a free function or an associated one).
fn fn_def(cx: &LateContext<'_>, expr: &Expr<'_>) -> Option<DefId> {
    match cx.typeck_results().expr_ty(expr).kind() {
        ty::FnDef(def_id, _) => Some(*def_id),
        _ => None,
    }
}

/// True if the associated function `def_id`, named by the path `expr`, belongs to `f64` or `f32`: an inherent method
/// of theirs (`f64::max`) or a method of a trait implemented for them (`<f64 as PartialOrd>::partial_cmp`).
fn is_float_method(cx: &LateContext<'_>, expr: &Expr<'_>, def_id: DefId) -> bool {
    if let Some(impl_id) = cx.tcx.inherent_impl_of_assoc(def_id) {
        // The self type of an inherent impl of a primitive is that primitive; there is nothing to normalize.
        return is_float_type(cx.tcx.type_of(impl_id).instantiate_identity().skip_normalization());
    }
    if cx.tcx.trait_of_assoc(def_id).is_some()
        && let ty::FnDef(_, args) = cx.typeck_results().expr_ty(expr).kind()
    {
        // Only the self type is read, which binds no variables of its own.
        return args.skip_binder().types().next().is_some_and(is_float_type);
    }
    false
}

/// True for `f64` and `f32`.
fn is_float_type(ty: Ty<'_>) -> bool {
    ty.peel_refs().is_floating_point()
}

/// Checks the arguments of a call of `def_id` if it is a comparison of `pm-numerics`: the reason of an exact one, the
/// tolerance of one with a tolerance. `skipped` is the number of leading arguments `args` leaves out (`self` of a
/// method call).
fn check_arguments(cx: &LateContext<'_>, def_id: DefId, args: &[Expr<'_>], skipped: usize) {
    if cx.tcx.crate_name(def_id.krate).as_str() != NUMERICS {
        return;
    }
    let name = cx.tcx.item_name(def_id);
    let argument = |table: &[(&str, usize)]| {
        table
            .iter()
            .find(|(n, _)| *n == name.as_str())
            .and_then(|(_, index)| index.checked_sub(skipped))
            .and_then(|index| args.get(index))
    };
    if let Some(reason) = argument(EXACT)
        && !is_reason(reason)
    {
        report(
            cx,
            reason.span,
            "the reason of an exact comparison is not a non-empty string literal",
        );
    }
    if let Some(tol) = argument(WITH_TOLERANCE)
        && is_float_literal(tol)
    {
        report(
            cx,
            tol.span,
            "the tolerance of a comparison is a number chosen at the call",
        );
    }
}

/// True if `expr` is a string literal with more than white space in it.
fn is_reason(expr: &Expr<'_>) -> bool {
    match expr.kind {
        ExprKind::Lit(lit) => matches!(lit.node, LitKind::Str(text, _) if !text.as_str().trim().is_empty()),
        _ => false,
    }
}

/// True if `expr` is a floating-point literal, negated or not.
fn is_float_literal(expr: &Expr<'_>) -> bool {
    match expr.kind {
        ExprKind::Unary(UnOp::Neg, inner) => is_float_literal(inner),
        ExprKind::Lit(lit) => matches!(lit.node, LitKind::Float(..)),
        _ => false,
    }
}

/// Reports `what` at `span` with the rule as help; where a macro that is not the kernel's produced the comparison
/// (e.g. the `==` of `assert_eq!`), at the call of that macro.
fn report(cx: &LateContext<'_>, span: Span, what: &'static str) {
    let span = if span.in_external_macro(cx.sess().source_map()) {
        span.source_callsite()
    } else {
        span
    };
    span_lint_and_help(cx, FLOAT_COMPARISON, span, what, None, HELP);
}

#[test]
fn operators() {
    dylint_testing::ui_test_example(env!("CARGO_PKG_NAME"), "operators");
}

#[test]
fn methods() {
    dylint_testing::ui_test_example(env!("CARGO_PKG_NAME"), "methods");
}

#[test]
fn calls() {
    dylint_testing::ui_test_example(env!("CARGO_PKG_NAME"), "calls");
}

#[test]
fn containers() {
    dylint_testing::ui_test_example(env!("CARGO_PKG_NAME"), "containers");
}

#[test]
fn exceptions() {
    dylint_testing::ui_test_example(env!("CARGO_PKG_NAME"), "exceptions");
}

#[test]
fn a_build_of_tests_is_not_checked() {
    dylint_testing::ui::Test::example(env!("CARGO_PKG_NAME"), "test_build")
        .rustc_flags(["--test"])
        .run();
}
