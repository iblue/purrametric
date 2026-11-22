//! The reading of a FeatureScript program of the library: the operations of the body of its feature function, in
//! order, with their parameters as expressions. Only the shape the library's programs have is read: a preamble of
//! definitions up to `precondition{}`, then a block of statements (blocks, `var` declarations, assignments and calls)
//! in which variables hold queries. A variable is replaced by its value where it is used, so that every operation
//! carries its queries as whole expressions. So is a variable of the part: `assignVariable(context, id, {"name": n,
//! "anyValue": v})` (or `lengthValue`, `angleValue`, `numberValue`) gives `n` the value `v`, and a later
//! `getVariable(context, n)` is `v`. What the operations mean is the business of the translator.

use std::cmp::Ordering;

use pm_numerics::{acos, asin, atan, atan2, compare_exact, cos, sin, sqrt, tan};

/// One degree in radians, the unit `degree` of the programs: a half turn of π is 180 degrees.
pub const DEGREE: f64 = std::f64::consts::PI / 180.0;

/// An expression of the program.
#[derive(Clone, Debug, PartialEq)]
pub enum Expr {
    /// A number.
    Number(f64),
    /// A string, without its quotes.
    String(String),
    /// `true` or `false`.
    Bool(bool),
    /// A name, with its dots, e.g. `FACE` or `NewBodyOperationType.REMOVE`.
    Name(String),
    /// A call of a function by name.
    Call(String, Vec<Expr>),
    /// `[…]`.
    List(Vec<Expr>),
    /// `{"key": value, …}`, in the order written.
    Map(Vec<(String, Expr)>),
    /// `a + b`.
    Add(Box<Expr>, Box<Expr>),
    /// `a - b`.
    Sub(Box<Expr>, Box<Expr>),
    /// `a * b`.
    Mul(Box<Expr>, Box<Expr>),
    /// `a / b`.
    Div(Box<Expr>, Box<Expr>),
    /// `-a`.
    Neg(Box<Expr>),
}

impl Expr {
    /// Calls `visit` with this expression and every expression in it, depth first, each before its parts.
    ///
    /// # Cost
    /// O(nodes of the expression), no allocation.
    pub fn walk(&self, visit: &mut impl FnMut(&Expr)) {
        visit(self);
        match self {
            Expr::Number(_) | Expr::String(_) | Expr::Bool(_) | Expr::Name(_) => {}
            Expr::Call(_, parts) | Expr::List(parts) => parts.iter().for_each(|p| p.walk(visit)),
            Expr::Map(entries) => entries.iter().for_each(|(_, v)| v.walk(visit)),
            Expr::Add(a, b) | Expr::Sub(a, b) | Expr::Mul(a, b) | Expr::Div(a, b) => {
                a.walk(visit);
                b.walk(visit);
            }
            Expr::Neg(a) => a.walk(visit),
        }
    }

    /// The value of `key` if the expression is a map that has it.
    pub fn get(&self, key: &str) -> Option<&Expr> {
        match self {
            Expr::Map(entries) => entries.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    /// The value of a length in millimetres or of a number: the arithmetic of numbers and the unit `mm` (or
    /// `millimeter`), which counts as 1. Empty for anything else, e.g. another unit or a variable of the part, which
    /// the library's programs only use with features the translator does not support.
    pub fn number(&self) -> Option<f64> {
        self.value(&|unit| (unit == "mm" || unit == "millimeter").then_some(1.0))
    }

    /// The value of an angle in radians: the arithmetic of numbers and the units `degree` ([`DEGREE`]) and `radian`
    /// (1). Empty for anything else, e.g. a length or a variable of the part.
    pub fn angle(&self) -> Option<f64> {
        self.value(&|unit| match unit {
            "degree" => Some(DEGREE),
            "radian" => Some(1.0),
            _ => None,
        })
    }

    /// The value of the arithmetic of numbers, `round(…)` to the nearest whole number, `sqrt(…)` of a number not below
    /// 0, `sin`, `cos` and `tan` of an angle ([`Expr::angle`]), `atan`, `atan2`, and `asin` and `acos` of a number from
    /// −1 to 1 as an angle in radians, and of the names `unit` gives a value, e.g. the units of a quantity.
    fn value(&self, unit: &dyn Fn(&str) -> Option<f64>) -> Option<f64> {
        match self {
            Expr::Number(n) => Some(*n),
            Expr::Name(name) => unit(name),
            Expr::Neg(a) => a.value(unit).map(|n| -n),
            Expr::Add(a, b) => Some(a.value(unit)? + b.value(unit)?),
            Expr::Sub(a, b) => Some(a.value(unit)? - b.value(unit)?),
            Expr::Mul(a, b) => Some(a.value(unit)? * b.value(unit)?),
            Expr::Div(a, b) => Some(a.value(unit)? / b.value(unit)?),
            Expr::Call(f, args) => {
                let ratio = |a: &Expr| {
                    let a = a.value(unit)?;
                    let within =
                        compare_exact(a.abs(), 1.0, "a number as the program writes it, a datum") != Ordering::Greater;
                    within.then_some(a)
                };
                match (f.as_str(), args.as_slice()) {
                    ("round", [a]) => Some(a.value(unit)?.round()),
                    ("sqrt", [a]) => {
                        let a = a.value(unit)?;
                        let real =
                            compare_exact(a, 0.0, "a number as the program writes it, a datum") != Ordering::Less;
                        real.then(|| sqrt(a))
                    }
                    ("sin", [a]) => Some(sin(a.angle()?)),
                    ("cos", [a]) => Some(cos(a.angle()?)),
                    ("tan", [a]) => Some(tan(a.angle()?)),
                    ("atan", [a]) => Some(atan(a.value(unit)?)),
                    ("atan2", [y, x]) => Some(atan2(y.value(unit)?, x.value(unit)?)),
                    ("asin", [a]) => Some(asin(ratio(a)?)),
                    ("acos", [a]) => Some(acos(ratio(a)?)),
                    _ => None,
                }
            }
            _ => None,
        }
    }

    /// The value of a count: a whole number of at least 1 without a unit, e.g. the `instanceCount` of a pattern. Empty
    /// for anything else, e.g. a fraction, a length or a variable of the part.
    pub fn count(&self) -> Option<u32> {
        let value = self.value(&|_| None)?;
        // A count as the program writes it is a datum, exactly whole or not.
        let whole = compare_exact(value.fract(), 0.0, "a count as the program writes it, a datum") == Ordering::Equal
            && compare_exact(value, 1.0, "a count as the program writes it, a datum") != Ordering::Less
            && compare_exact(value, f64::from(u32::MAX), "a count as the program writes it, a datum")
                != Ordering::Greater;
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "a whole number from 1 to the largest u32, checked above"
        )]
        whole.then_some(value as u32)
    }

    /// The point of `v(x, y) * mm`, in millimetres.
    pub fn point(&self) -> Option<(f64, f64)> {
        match self {
            Expr::Mul(a, unit) if matches!(unit.as_ref(), Expr::Name(u) if u == "mm" || u == "millimeter") => {
                a.vector()
            }
            _ => None,
        }
    }

    /// The vector of `v(x, y)` or `vector(x, y)` without unit.
    pub fn vector(&self) -> Option<(f64, f64)> {
        match self {
            Expr::Call(name, args) if (name == "v" || name == "vector") && args.len() == 2 => {
                Some((args[0].number()?, args[1].number()?))
            }
            _ => None,
        }
    }

    /// The feature an id names: `id + "F3"` or `id + "F3.opExtrude"` gives `F3` and the rest after the first dot.
    pub fn feature_id(&self) -> Option<(&str, &str)> {
        match self {
            Expr::Add(a, b) if matches!(a.as_ref(), Expr::Name(n) if n == "id") => match b.as_ref() {
                Expr::String(s) => Some(s.split_once('.').unwrap_or((s, ""))),
                _ => None,
            },
            _ => None,
        }
    }
}

/// An operation of the program: a call at the top of a statement, with its arguments after the variables were
/// replaced. Sketch entities are calls on the variable `sketch`.
#[derive(Clone, Debug, PartialEq)]
pub struct Call {
    /// The name of the function, e.g. `extrude` or `skLineSegment`.
    pub function: String,
    /// The arguments.
    pub args: Vec<Expr>,
}

/// Why a program cannot be read: the byte offset and what was expected.
#[derive(Clone, Debug, PartialEq)]
pub struct ProgramError {
    /// The byte offset in the program.
    pub offset: usize,
    /// What was expected, for developers.
    pub expected: &'static str,
}

/// The calls of the body of the feature function, in order.
///
/// # Errors
/// [`ProgramError`] where the body does not follow the shape the reader knows.
///
/// # Cost
/// O(length of the program) plus the copies of the variables where they are used.
pub fn read_program(program: &str) -> Result<Vec<Call>, ProgramError> {
    const START: &str = "precondition{}";
    let start = program.find(START).ok_or(ProgramError {
        offset: 0,
        expected: "precondition{}",
    })?;
    let mut parser = Parser {
        text: program.as_bytes(),
        at: start + START.len(),
        variables: Vec::new(),
        part_variables: Vec::new(),
        calls: Vec::new(),
    };
    parser.expect(b'{', "the block of the feature")?;
    parser.block()?;
    Ok(parser.calls)
}

/// The keys of the parameters of `assignVariable` that hold the value of the variable, one per type of variable.
const VARIABLE_VALUES: [&str; 4] = ["anyValue", "lengthValue", "angleValue", "numberValue"];

/// The reader of the body: position, the variables in scope (innermost last), the variables of the part
/// (`assignVariable`, the last value of each name last) and the calls read so far.
struct Parser<'a> {
    text: &'a [u8],
    at: usize,
    variables: Vec<(String, Expr)>,
    part_variables: Vec<(String, Expr)>,
    calls: Vec<Call>,
}

impl Parser<'_> {
    fn error(&self, expected: &'static str) -> ProgramError {
        ProgramError {
            offset: self.at,
            expected,
        }
    }

    fn skip(&mut self) {
        while self.at < self.text.len() && self.text[self.at].is_ascii_whitespace() {
            self.at += 1;
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.skip();
        self.text.get(self.at).copied()
    }

    fn eat(&mut self, c: u8) -> bool {
        if self.peek() == Some(c) {
            self.at += 1;
            true
        } else {
            false
        }
    }

    fn expect(&mut self, c: u8, expected: &'static str) -> Result<(), ProgramError> {
        if self.eat(c) { Ok(()) } else { Err(self.error(expected)) }
    }

    /// The statements up to the closing brace of a block, which is consumed. The variables declared in it go out of
    /// scope at its end.
    fn block(&mut self) -> Result<(), ProgramError> {
        let scope = self.variables.len();
        loop {
            match self.peek() {
                Some(b'}') => {
                    self.at += 1;
                    self.variables.truncate(scope);
                    return Ok(());
                }
                Some(b'{') => {
                    self.at += 1;
                    self.block()?;
                }
                Some(_) => self.statement()?,
                None => return Err(self.error("the end of a block")),
            }
        }
    }

    /// `var x;`, `var x = e;`, `const x = e;`, `x = e;` or `e;`.
    fn statement(&mut self) -> Result<(), ProgramError> {
        let save = self.at;
        let word = self.word();
        if word == "var" || word == "const" {
            let name = self.word();
            if name.is_empty() {
                return Err(self.error("the name of a variable"));
            }
            let value = if self.eat(b'=') {
                self.expression()?
            } else {
                Expr::Name(name.clone())
            };
            self.record(&value);
            self.variables.push((name, value));
        } else if !word.is_empty() && self.peek() == Some(b'=') {
            self.at += 1;
            let value = self.expression()?;
            self.record(&value);
            match self.variables.iter_mut().rev().find(|(n, _)| *n == word) {
                Some(slot) => slot.1 = value,
                None => return Err(self.error("an assignment to a declared variable")),
            }
        } else {
            self.at = save;
            let value = self.expression()?;
            self.record(&value);
        }
        self.expect(b';', "';' after a statement")
    }

    /// Notes a call at the top of a statement as an operation; an `assignVariable` also gives its variable of the part
    /// its value (see the module).
    fn record(&mut self, value: &Expr) {
        if let Expr::Call(function, args) = value {
            if function == "assignVariable"
                && let Some(map) = args.get(2)
                && let Some(Expr::String(name)) = map.get("name")
                && let Some(value) = VARIABLE_VALUES.iter().find_map(|key| map.get(key))
            {
                self.part_variables.push((name.clone(), value.clone()));
            }
            self.calls.push(Call {
                function: function.clone(),
                args: args.clone(),
            });
        }
    }

    /// A name: letters, digits, `_` and `.`; empty if none starts here.
    fn word(&mut self) -> String {
        self.skip();
        let start = self.at;
        while self.at < self.text.len()
            && (self.text[self.at].is_ascii_alphanumeric() || matches!(self.text[self.at], b'_' | b'.'))
        {
            self.at += 1;
        }
        if start < self.at && self.text[start].is_ascii_digit() {
            self.at = start;
            return String::new();
        }
        String::from_utf8_lossy(&self.text[start..self.at]).into_owned()
    }

    /// A sum or difference of products, from left to right.
    fn expression(&mut self) -> Result<Expr, ProgramError> {
        let mut left = self.product()?;
        loop {
            if self.eat(b'+') {
                left = Expr::Add(Box::new(left), Box::new(self.product()?));
            } else if self.eat(b'-') {
                left = Expr::Sub(Box::new(left), Box::new(self.product()?));
            } else {
                return Ok(left);
            }
        }
    }

    /// A product or quotient of factors, from left to right.
    fn product(&mut self) -> Result<Expr, ProgramError> {
        let mut left = self.unary()?;
        loop {
            if self.eat(b'*') {
                left = Expr::Mul(Box::new(left), Box::new(self.unary()?));
            } else if self.eat(b'/') {
                left = Expr::Div(Box::new(left), Box::new(self.unary()?));
            } else {
                return Ok(left);
            }
        }
    }

    fn unary(&mut self) -> Result<Expr, ProgramError> {
        if self.eat(b'-') {
            return Ok(Expr::Neg(Box::new(self.unary()?)));
        }
        self.primary()
    }

    fn primary(&mut self) -> Result<Expr, ProgramError> {
        match self.peek() {
            Some(b'"' | b'\'') => self.string().map(Expr::String),
            Some(b'[') => {
                self.at += 1;
                Ok(Expr::List(self.items(b']')?))
            }
            Some(b'{') => {
                self.at += 1;
                let mut entries = Vec::new();
                if self.eat(b'}') {
                    return Ok(Expr::Map(entries));
                }
                loop {
                    let key = self.string()?;
                    self.expect(b':', "':' in a map")?;
                    entries.push((key, self.expression()?));
                    if self.eat(b'}') {
                        return Ok(Expr::Map(entries));
                    }
                    self.expect(b',', "',' or '}' in a map")?;
                }
            }
            Some(b'(') => {
                self.at += 1;
                let inner = self.expression()?;
                self.expect(b')', "')'")?;
                Ok(inner)
            }
            Some(c)
                if c.is_ascii_digit() || (c == b'.' && self.text.get(self.at + 1).is_some_and(u8::is_ascii_digit)) =>
            {
                self.number()
            }
            Some(_) => {
                let name = self.word();
                if name.is_empty() {
                    return Err(self.error("an expression"));
                }
                if self.eat(b'(') {
                    let args = self.items(b')')?;
                    // A variable of the part is its value; one never assigned stays a call.
                    if name == "getVariable"
                        && let Some(Expr::String(variable)) = args.get(1)
                        && let Some((_, value)) = self.part_variables.iter().rev().find(|(n, _)| n == variable)
                    {
                        return Ok(value.clone());
                    }
                    return Ok(Expr::Call(name, args));
                }
                Ok(match name.as_str() {
                    "true" => Expr::Bool(true),
                    "false" => Expr::Bool(false),
                    _ => match self.variables.iter().rev().find(|(n, _)| *n == name) {
                        Some((_, value)) => value.clone(),
                        None => Expr::Name(name),
                    },
                })
            }
            None => Err(self.error("an expression")),
        }
    }

    /// Expressions separated by commas up to `close`, which is consumed; a trailing comma is allowed.
    fn items(&mut self, close: u8) -> Result<Vec<Expr>, ProgramError> {
        let mut items = Vec::new();
        loop {
            if self.eat(close) {
                return Ok(items);
            }
            items.push(self.expression()?);
            if !self.eat(b',') {
                self.expect(close, "',' or the end of a list")?;
                return Ok(items);
            }
        }
    }

    /// A string in double or single quotes; after a backslash `n`, `t` and `r` are a line feed, a tab and a carriage
    /// return, every other byte is taken as it is (`\"`, `\'`, `\\`).
    fn string(&mut self) -> Result<String, ProgramError> {
        let quote = match self.peek() {
            Some(q @ (b'"' | b'\'')) => q,
            _ => return Err(self.error("a string")),
        };
        self.at += 1;
        let mut bytes = Vec::new();
        loop {
            match self.text.get(self.at) {
                None => return Err(self.error("the end of a string")),
                Some(b'\\') => {
                    if let Some(&c) = self.text.get(self.at + 1) {
                        bytes.push(match c {
                            b'n' => b'\n',
                            b't' => b'\t',
                            b'r' => b'\r',
                            other => other,
                        });
                    }
                    self.at += 2;
                }
                Some(&c) if c == quote => {
                    self.at += 1;
                    return Ok(String::from_utf8_lossy(&bytes).into_owned());
                }
                Some(&c) => {
                    bytes.push(c);
                    self.at += 1;
                }
            }
        }
    }

    fn number(&mut self) -> Result<Expr, ProgramError> {
        let start = self.at;
        while self.at < self.text.len() {
            let c = self.text[self.at];
            let exponent_sign = matches!(c, b'+' | b'-') && matches!(self.text[self.at - 1], b'e' | b'E');
            if c.is_ascii_digit() || matches!(c, b'.' | b'e' | b'E') || exponent_sign {
                self.at += 1;
            } else {
                break;
            }
        }
        String::from_utf8_lossy(&self.text[start..self.at])
            .parse()
            .map(Expr::Number)
            .map_err(|_| self.error("a number"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PROGRAM: &str = r#"FeatureScript 1511;
import(path : "onshape/std/geometry.fs", version : "1511.0");
const mm = millimeter;
function v(x, y){return vector(x, y);}
export const myFeature = defineFeature(function(context is Context, id is Id, definition is map)
    precondition{}
    {
        {
            var Q0;
            Q0=qCreatedBy(makeId("Top.planeOp"),FACE);
            var sketch = newSketch(context, id + "F0", { "sketchPlane" : qUnion([Q0])});
            skLineSegment(sketch, "E0.top", {"start": v(-28.5, 3.4e-2) * mm, "end": v(28.575, -1E+1) * mm});
            skCircle(sketch, "E1", {"center": v(0, 0) * mm, "radius": 6 * mm, "construction": true});
            skSolve(sketch);
        }
        {
            var Q0;
            {var subQ2=sQuery(id+"F0.wireOp",EDGE,"E0.top");Q0=makeQuery(id+"F0.imprint","IMPRINT",FACE,
                {"disambiguationData":[TD([[makeQuery(id+"F0.imprint","IMPRINT",EDGE,{"derivedFrom":subQ2}),-1.0]])]});}
            extrude(context, id + "F1",
                {"entities" : qUnion([Q0]), "operationType" : NewBodyOperationType.REMOVE, "depth" : -25 * mm});
        }
    });
"#;

    #[test]
    fn a_walk_visits_every_expression_before_its_parts() {
        let expr = Expr::Call(
            "f".to_string(),
            vec![
                Expr::Add(
                    Box::new(Expr::Name("id".to_string())),
                    Box::new(Expr::String("F0".to_string())),
                ),
                Expr::Map(vec![("k".to_string(), Expr::Neg(Box::new(Expr::Number(2.0))))]),
            ],
        );
        let mut seen = Vec::new();
        expr.walk(&mut |e| {
            seen.push(match e {
                Expr::Call(f, _) => f.clone(),
                Expr::Add(..) => "+".to_string(),
                Expr::Name(n) | Expr::String(n) => n.clone(),
                Expr::Map(_) => "{}".to_string(),
                Expr::Neg(_) => "-".to_string(),
                Expr::Number(x) => x.to_string(),
                _ => "?".to_string(),
            })
        });
        assert_eq!(seen, ["f", "+", "id", "F0", "{}", "-", "2"]);
    }

    #[test]
    fn the_calls_come_in_order_with_their_variables_replaced() {
        let calls = read_program(PROGRAM).expect("reads");
        let names: Vec<&str> = calls.iter().map(|c| c.function.as_str()).collect();
        assert_eq!(
            names,
            [
                "qCreatedBy",
                "newSketch",
                "skLineSegment",
                "skCircle",
                "skSolve",
                "sQuery",
                "makeQuery",
                "extrude"
            ]
        );
        let sketch = &calls[1];
        assert_eq!(sketch.args[1].feature_id(), Some(("F0", "")));
        let plane = sketch.args[2].get("sketchPlane").expect("a plane");
        assert_eq!(
            *plane,
            Expr::Call(
                "qUnion".into(),
                vec![Expr::List(vec![Expr::Call(
                    "qCreatedBy".into(),
                    vec![
                        Expr::Call("makeId".into(), vec![Expr::String("Top.planeOp".into())]),
                        Expr::Name("FACE".into())
                    ]
                )])]
            )
        );
        let line = &calls[2].args[2];
        assert_eq!(line.get("start").and_then(Expr::point), Some((-28.5, 0.034)));
        assert_eq!(line.get("end").and_then(Expr::point), Some((28.575, -10.0)));
        assert_eq!(calls[3].args[2].get("construction"), Some(&Expr::Bool(true)));
        let extrude = &calls[7].args[2];
        assert_eq!(extrude.get("depth").and_then(Expr::number), Some(-25.0));
        let Some(Expr::Call(_, union)) = extrude.get("entities") else {
            panic!("a union");
        };
        let Expr::List(queries) = &union[0] else {
            panic!("a list");
        };
        let Expr::Call(function, args) = &queries[0] else {
            panic!("a call");
        };
        assert_eq!(function, "makeQuery");
        assert_eq!(args[0].feature_id(), Some(("F0", "imprint")));
    }

    #[test]
    fn a_program_without_the_body_or_with_a_broken_statement_fails() {
        assert_eq!(
            read_program("FeatureScript 1511;").err().map(|e| e.expected),
            Some("precondition{}")
        );
        let broken = "precondition{}\n{\n extrude(context, id + \"F1\", {\"depth\" 5});\n}";
        assert_eq!(read_program(broken).err().map(|e| e.expected), Some("':' in a map"));
        let undeclared = "precondition{}\n{\n Q0 = 1;\n}";
        assert_eq!(
            read_program(undeclared).err().map(|e| e.expected),
            Some("an assignment to a declared variable")
        );
    }

    #[test]
    fn a_backslash_escapes_line_breaks_tabs_and_quotes() {
        let program = "precondition{}\n{\n f(\"a\\nb\\t\\\"c\\\\\", 'd\\'e');\n}";
        let calls = read_program(program).expect("reads");
        assert_eq!(calls[0].args[0], Expr::String("a\nb\t\"c\\".into()));
        assert_eq!(calls[0].args[1], Expr::String("d'e".into()));
    }

    #[test]
    fn arithmetic_constants_and_single_quotes_read() {
        let program = "precondition{}\n{\n const g = {\"E1\": [1, 2]};\n \
                       extrude(context, id + \"F1\", {\"depth\" : (8 - 2.5) * mm, \"a\" : 1 / 4 * mm, \
                       \"b\" : getVariable(context, 'h1') * mm, \"c\" : .25 * mm});\n}";
        let calls = read_program(program).expect("reads");
        let map = &calls[0].args[2];
        assert_eq!(map.get("depth").and_then(Expr::number), Some(5.5));
        assert_eq!(map.get("a").and_then(Expr::number), Some(0.25));
        assert_eq!(map.get("b").and_then(Expr::number), None);
        assert_eq!(
            map.get("c").and_then(Expr::number),
            Some(0.25),
            "a number without its leading zero"
        );
        let Some(Expr::Mul(variable, _)) = map.get("b") else {
            panic!("a product");
        };
        let Expr::Call(function, args) = variable.as_ref() else {
            panic!("a call");
        };
        assert_eq!(function, "getVariable");
        assert_eq!(args[1], Expr::String("h1".into()));
    }

    #[test]
    fn numbers_and_points_need_their_unit() {
        let e = Expr::Mul(Box::new(Expr::Number(2.0)), Box::new(Expr::Name("inch".into())));
        assert_eq!(e.number(), None);
        let p = Expr::Call("v".into(), vec![Expr::Number(1.0), Expr::Number(2.0)]);
        assert_eq!(p.point(), None);
        assert_eq!(p.vector(), Some((1.0, 2.0)));
    }

    #[test]
    fn an_angle_is_read_in_radians_from_degrees_or_radians_and_a_length_is_none() {
        let times = |n: f64, unit: &str| Expr::Mul(Box::new(Expr::Number(n)), Box::new(Expr::Name(unit.into())));
        assert_eq!(times(180.0, "degree").angle(), Some(std::f64::consts::PI));
        assert_eq!(times(2.0, "radian").angle(), Some(2.0));
        assert_eq!(
            Expr::Neg(Box::new(times(90.0, "degree"))).angle(),
            Some(-std::f64::consts::FRAC_PI_2)
        );
        assert_eq!(times(2.0, "mm").angle(), None);
        assert_eq!(times(2.0, "degree").number(), None);
        assert_eq!(Expr::Number(0.5).angle(), Some(0.5));
    }

    #[test]
    fn a_count_is_a_whole_number_of_at_least_one_without_a_unit() {
        assert_eq!(Expr::Number(4.0).count(), Some(4));
        assert_eq!(
            Expr::Div(Box::new(Expr::Number(8.0)), Box::new(Expr::Number(2.0))).count(),
            Some(4)
        );
        assert_eq!(Expr::Number(1.0).count(), Some(1));
        let rounded = Expr::Call("round".into(), vec![Expr::Number(3.0)]);
        assert_eq!(rounded.count(), Some(3));
        assert_eq!(Expr::Number(0.0).count(), None);
        assert_eq!(Expr::Number(2.5).count(), None);
        assert_eq!(Expr::Number(-3.0).count(), None);
        let length = Expr::Mul(Box::new(Expr::Number(4.0)), Box::new(Expr::Name("mm".into())));
        assert_eq!(length.count(), None);
    }

    #[test]
    fn a_variable_of_the_part_is_its_value_where_it_is_used() {
        let program = "precondition{}\n{\nassignVariable(context, id + \"F0\", {\"name\" : \"w\", \"anyValue\" : 4});\n\
            assignVariable(context, id + \"F1\", {\"variableType\" : VariableType.LENGTH, \"name\" : \"h\", \
            \"lengthValue\" : 2 * mm});\n\
            f(context, id + \"F2\", {\"a\" : (getVariable(context, 'w')) * mm, \"b\" : getVariable(context, \"h\"), \
            \"c\" : getVariable(context, 'x')});\n}";
        let calls = read_program(program).expect("read");
        let map = &calls[2].args[2];
        assert_eq!(map.get("a").and_then(Expr::number), Some(4.0));
        assert_eq!(map.get("b").and_then(Expr::number), Some(2.0));
        assert!(
            matches!(map.get("c"), Some(Expr::Call(f, _)) if f == "getVariable"),
            "unknown stays a call"
        );
    }

    #[test]
    fn a_square_root_is_read_of_a_number_not_below_zero() {
        let root = |n: f64| Expr::Call("sqrt".into(), vec![Expr::Number(n)]);
        assert_eq!(root(4.0).number(), Some(2.0));
        let length = Expr::Mul(Box::new(root(9.0)), Box::new(Expr::Name("mm".into())));
        assert_eq!(length.number(), Some(3.0));
        assert_eq!(root(-1.0).number(), None);
    }

    #[test]
    fn the_trigonometry_of_a_program_takes_angles_and_gives_radians() {
        let call = |f: &str, args: Vec<Expr>| Expr::Call(f.to_string(), args);
        let degrees = |n: f64| Expr::Mul(Box::new(Expr::Number(n)), Box::new(Expr::Name("degree".into())));
        let close = |a: Option<f64>, b: f64| assert!(a.is_some_and(|a| (a - b).abs() < 1e-12), "{a:?} instead of {b}");
        close(call("sin", vec![degrees(30.0)]).number(), 0.5);
        close(call("cos", vec![degrees(60.0)]).number(), 0.5);
        close(call("tan", vec![degrees(45.0)]).number(), 1.0);
        close(
            call("atan", vec![Expr::Number(1.0)]).angle(),
            std::f64::consts::FRAC_PI_4,
        );
        close(
            call("atan2", vec![Expr::Number(1.0), Expr::Number(0.0)]).angle(),
            std::f64::consts::FRAC_PI_2,
        );
        close(
            call("asin", vec![Expr::Number(0.5)]).angle(),
            std::f64::consts::FRAC_PI_6,
        );
        assert_eq!(
            call("acos", vec![Expr::Number(2.0)]).number(),
            None,
            "no angle has a cosine of 2"
        );
    }
}
