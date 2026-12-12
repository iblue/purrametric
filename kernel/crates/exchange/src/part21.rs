//! The exchange structure of STEP (ISO 10303-21): the instances of the data section as records with their
//! parameters, without the meaning of any entity, read from text ([`Part21::parse`]) and written as text
//! ([`Part21::to_text`]). Reading and writing the meaning is the business of the mapping onto the kernel.
//!
//! Written text reads back to the same instances: a real as the shortest decimal that parses to the same number, a
//! string with the apostrophe doubled. Characters outside the printable ASCII of the basic alphabet are written as the
//! standard's escapes (`\X2\…\X0\`, a backslash doubled), which the reader keeps as written.

use std::collections::BTreeMap;
use std::fmt::{self, Write};

use pm_trace::{Counter, Trace};

/// A parameter of an instance.
#[derive(Clone, Debug, PartialEq)]
pub enum Parameter {
    /// An integer.
    Integer(i64),
    /// A real number.
    Real(f64),
    /// A string, with the escape of the apostrophe resolved; other escapes are kept as written.
    String(String),
    /// A binary, `"…"`: its hexadecimal digits as written, the first giving the number of unused bits of the last
    /// digit.
    Binary(String),
    /// An enumeration value without its dots, e.g. `T` or `MILLI`.
    Enumeration(String),
    /// A reference to another instance by its number.
    Reference(u64),
    /// A list.
    List(Vec<Parameter>),
    /// A typed value, e.g. `LENGTH_MEASURE(1.E-8)`.
    Typed(String, Box<Parameter>),
    /// The unset value `$`.
    Unset,
    /// The derived value `*`.
    Derived,
}

impl Parameter {
    /// The number of the instance a reference refers to; empty for any other parameter.
    pub fn as_reference(&self) -> Option<u64> {
        match *self {
            Parameter::Reference(number) => Some(number),
            _ => None,
        }
    }

    /// The value of a real or an integer; empty for any other parameter, a typed value too.
    pub fn as_number(&self) -> Option<f64> {
        match *self {
            Parameter::Real(r) => Some(r),
            Parameter::Integer(i) => Some(i as f64),
            _ => None,
        }
    }

    /// The value of the enumerations `T` and `F`; empty for any other parameter, the unknown `U` too.
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Parameter::Enumeration(e) if e == "T" => Some(true),
            Parameter::Enumeration(e) if e == "F" => Some(false),
            _ => None,
        }
    }

    /// The items of a list; empty for any other parameter.
    pub fn as_list(&self) -> Option<&[Parameter]> {
        match self {
            Parameter::List(items) => Some(items),
            _ => None,
        }
    }
}

/// An instance of the data section: a simple one with one entity, or a complex one with several partial entities
/// (e.g. a rational B-spline curve), each with its own parameters.
///
/// Invariant: an instance has at least one part, the parts of a complex one in the order of the file (which the
/// standard sorts by name). Established by [`Part21::parse`]; the parts are private, so nothing else changes them.
#[derive(Clone, Debug, PartialEq)]
pub struct Instance {
    parts: Vec<(String, Vec<Parameter>)>,
}

impl Instance {
    /// A simple instance: one entity with its parameters.
    ///
    /// # Parameters
    /// - `name`: the name of the entity, in upper case, e.g. `CARTESIAN_POINT`.
    /// - `parameters`: its parameters in the order of the schema.
    ///
    /// # Returns
    /// The instance.
    ///
    /// # Preconditions
    /// `name` is upper case, letters, digits and `_`, starting with a letter.
    ///
    /// # Examples
    /// ```
    /// use pm_exchange::{Instance, Parameter};
    ///
    /// let point = Instance::simple("CARTESIAN_POINT", vec![Parameter::String(String::new())]);
    /// assert_eq!(point.simple_name(), Some("CARTESIAN_POINT"));
    /// ```
    pub fn simple(name: &str, parameters: Vec<Parameter>) -> Instance {
        assert_entity_name(name);
        Instance {
            parts: vec![(name.to_string(), parameters)],
        }
    }

    /// A complex instance: several partial entities, each with its own parameters, sorted by name as the standard
    /// orders them, e.g. a rational B-spline curve.
    ///
    /// # Parameters
    /// - `parts`: the partial entities with their parameters, in any order.
    ///
    /// # Returns
    /// The instance with its parts sorted by name.
    ///
    /// # Preconditions
    /// At least two parts, with distinct names as for [`Instance::simple`].
    ///
    /// # Examples
    /// ```
    /// use pm_exchange::{Instance, Parameter};
    ///
    /// let si = vec![Parameter::Enumeration("MILLI".to_string()), Parameter::Enumeration("METRE".to_string())];
    /// let unit = Instance::complex(vec![("SI_UNIT".to_string(), si), ("LENGTH_UNIT".to_string(), Vec::new())]);
    /// assert_eq!(unit.parts()[0].0, "LENGTH_UNIT");
    /// assert_eq!(unit.simple_name(), None);
    /// ```
    pub fn complex(mut parts: Vec<(String, Vec<Parameter>)>) -> Instance {
        assert!(parts.len() >= 2, "a complex instance has at least two parts");
        parts.sort_by(|a, b| a.0.cmp(&b.0));
        assert!(
            parts.windows(2).all(|w| w[0].0 != w[1].0),
            "the parts of a complex instance have distinct names"
        );
        for (name, _) in &parts {
            assert_entity_name(name);
        }
        Instance { parts }
    }

    /// The partial entities: name in upper case and parameters, at least one.
    pub fn parts(&self) -> &[(String, Vec<Parameter>)] {
        &self.parts
    }

    /// The first partial entity, the only one of a simple instance: its name and its parameters.
    pub fn first_part(&self) -> (&str, &[Parameter]) {
        let (name, parameters) = &self.parts[0];
        (name, parameters)
    }

    /// The parameters of the partial entity `name`, if the instance has it.
    pub fn part(&self, name: &str) -> Option<&[Parameter]> {
        self.parts.iter().find(|(n, _)| n == name).map(|(_, p)| p.as_slice())
    }

    /// The name of a simple instance; empty for a complex one.
    pub fn simple_name(&self) -> Option<&str> {
        match self.parts.as_slice() {
            [(name, _)] => Some(name),
            _ => None,
        }
    }
}

/// The keyword an exchange structure begins with, followed by a semicolon.
const EXCHANGE_STRUCTURE_START: &str = "ISO-10303-21";

/// The data section of an exchange structure: the instances by their number.
///
/// Invariant: every number occurs once. Established by [`Part21::parse`].
#[derive(Clone, Debug, Default)]
pub struct Part21 {
    instances: BTreeMap<u64, Instance>,
}

/// Why an exchange structure cannot be read: the byte offset in the file and what was expected there.
#[derive(Clone, Debug, PartialEq)]
pub struct SyntaxError {
    /// The byte offset of the place.
    pub offset: usize,
    /// What was expected, for developers.
    pub expected: &'static str,
}

impl Part21 {
    /// Reads the data sections of an exchange structure. It begins with `ISO-10303-21;`, as the standard requires,
    /// which tells it from text of other kinds; the header section is skipped; comments are allowed anywhere between
    /// tokens. Strings may contain any bytes; they are kept as far as they are text.
    ///
    /// # Errors
    /// [`SyntaxError`] at the first place that does not follow the syntax, at the start for a text that does not
    /// begin as an exchange structure, or for an instance number that occurs twice.
    ///
    /// # Cost
    /// O(bytes); one record per instance.
    pub fn parse(text: &[u8]) -> Result<Part21, SyntaxError> {
        let mut lexer = Lexer { text, at: 0 };
        lexer.skip()?;
        let start = lexer.at;
        let begins = matches!(lexer.next(), Ok(Token::Keyword(k)) if k == EXCHANGE_STRUCTURE_START);
        if !begins {
            return Err(SyntaxError {
                offset: start,
                expected: "ISO-10303-21 at the start of an exchange structure",
            });
        }
        lexer.expect(Token::Semicolon, "';' after ISO-10303-21")?;
        let mut instances = BTreeMap::new();
        while let Some(data) = lexer.find_keyword(b"DATA")? {
            lexer.at = data;
            lexer.expect(Token::Semicolon, "';' after DATA")?;
            loop {
                match lexer.next()? {
                    Token::Keyword(k) if k == "ENDSEC" => {
                        lexer.expect(Token::Semicolon, "';' after ENDSEC")?;
                        break;
                    }
                    Token::Instance(number) => {
                        Trace::count(Counter::StepInstances, 1);
                        let at = lexer.at;
                        lexer.expect(Token::Equals, "'=' after an instance number")?;
                        let instance = lexer.instance()?;
                        lexer.expect(Token::Semicolon, "';' after an instance")?;
                        if instances.insert(number, instance).is_some() {
                            return Err(SyntaxError {
                                offset: at,
                                expected: "an instance number that occurs once",
                            });
                        }
                    }
                    _ => {
                        return Err(SyntaxError {
                            offset: lexer.at,
                            expected: "an instance or ENDSEC",
                        });
                    }
                }
            }
        }
        Ok(Part21 { instances })
    }

    /// The instance with this number.
    pub fn get(&self, number: u64) -> Option<&Instance> {
        self.instances.get(&number)
    }

    /// All instances in the order of their numbers.
    pub fn instances(&self) -> impl Iterator<Item = (u64, &Instance)> + '_ {
        self.instances.iter().map(|(&n, i)| (n, i))
    }

    /// Adds an instance with the next number, one more than the largest so far (1 for the first).
    ///
    /// # Parameters
    /// - `instance`: the instance; its references may name instances added later.
    ///
    /// # Returns
    /// Its number, for the references of others.
    ///
    /// # Cost
    /// O(log instances).
    ///
    /// # Examples
    /// ```
    /// use pm_exchange::{Instance, Parameter, Part21};
    ///
    /// let mut file = Part21::default();
    /// let a = file.push(Instance::simple("DIRECTION", vec![Parameter::String(String::new())]));
    /// let b = file.push(Instance::simple("VECTOR", vec![Parameter::Reference(a)]));
    /// assert_eq!((a, b), (1, 2));
    /// ```
    pub fn push(&mut self, instance: Instance) -> u64 {
        let number = self.instances.last_key_value().map_or(1, |(&n, _)| n + 1);
        self.instances.insert(number, instance);
        number
    }

    /// The exchange structure as text: the header section with the instances `header` (e.g. `FILE_DESCRIPTION`,
    /// `FILE_NAME`, `FILE_SCHEMA`, which have no numbers), then one data section with every instance by its number,
    /// one per line.
    ///
    /// # Parameters
    /// - `header`: the instances of the header section, in order.
    ///
    /// # Returns
    /// The text, which [`Part21::parse`] reads back to the same instances.
    ///
    /// # Preconditions
    /// Every real of the instances is finite.
    ///
    /// # Cost
    /// O(size of the text), one allocation that grows with it.
    ///
    /// # Examples
    /// ```
    /// use pm_exchange::{Instance, Parameter, Part21};
    ///
    /// let mut file = Part21::default();
    /// file.push(Instance::simple("CARTESIAN_POINT", vec![Parameter::String(String::new())]));
    /// let text = file.to_text(&[]);
    /// assert!(text.contains("#1=CARTESIAN_POINT('');"));
    /// assert_eq!(Part21::parse(text.as_bytes()).expect("well formed").instances().count(), 1);
    /// ```
    pub fn to_text(&self, header: &[Instance]) -> String {
        let mut text = format!("{EXCHANGE_STRUCTURE_START};\nHEADER;\n");
        for instance in header {
            writeln!(text, "{instance};").expect("writing to a string does not fail");
        }
        text.push_str("ENDSEC;\nDATA;\n");
        for (number, instance) in &self.instances {
            writeln!(text, "#{number}={instance};").expect("writing to a string does not fail");
        }
        text.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        text
    }
}

/// Asserts that `name` is a name of an entity as the standard writes it: an upper-case letter, then upper-case letters,
/// digits and underscores.
fn assert_entity_name(name: &str) {
    let mut chars = name.chars();
    assert!(
        chars.next().is_some_and(|c| c.is_ascii_uppercase())
            && chars.all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_'),
        "an entity is named in upper case, got {name:?}"
    );
}

/// A parameter as the standard writes it.
impl fmt::Display for Parameter {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Parameter::Integer(i) => write!(f, "{i}"),
            Parameter::Real(r) => write_real(f, *r),
            Parameter::String(s) => write_string(f, s),
            Parameter::Binary(hex) => write!(f, "\"{hex}\""),
            Parameter::Enumeration(e) => write!(f, ".{e}."),
            Parameter::Reference(n) => write!(f, "#{n}"),
            Parameter::List(items) => write_list(f, items),
            Parameter::Typed(name, value) => write!(f, "{name}({value})"),
            Parameter::Unset => f.write_str("$"),
            Parameter::Derived => f.write_str("*"),
        }
    }
}

/// An instance as the standard writes it: `NAME(…)`, or a complex one as `(A(…)B(…))`.
impl fmt::Display for Instance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let complex = self.parts.len() > 1;
        if complex {
            f.write_str("(")?;
        }
        for (name, parameters) in &self.parts {
            f.write_str(name)?;
            write_list(f, parameters)?;
        }
        if complex {
            f.write_str(")")?;
        }
        Ok(())
    }
}

/// `(a,b,…)`.
fn write_list(f: &mut fmt::Formatter<'_>, items: &[Parameter]) -> fmt::Result {
    f.write_str("(")?;
    for (i, item) in items.iter().enumerate() {
        if i > 0 {
            f.write_str(",")?;
        }
        write!(f, "{item}")?;
    }
    f.write_str(")")
}

/// A real with a decimal point, as the standard requires, and the shortest digits that read back to the same number:
/// the exponent form of the language, which prints the shortest such digits, with the point inserted after a single
/// digit (`1E-5` → `1.E-5`).
///
/// # Preconditions
/// `r` is finite: the standard has no form for infinity or NaN.
fn write_real(f: &mut fmt::Formatter<'_>, r: f64) -> fmt::Result {
    assert!(r.is_finite(), "a real of a STEP file is finite, got {r}");
    let text = format!("{r:E}");
    let (mantissa, exponent) = text.split_once('E').expect("the exponent form has an exponent");
    if mantissa.contains('.') {
        write!(f, "{mantissa}E{exponent}")
    } else {
        write!(f, "{mantissa}.E{exponent}")
    }
}

/// A string in apostrophes: an apostrophe doubled, a backslash doubled, and every character outside the printable
/// ASCII as the escape of its code point, `\X2\00FC\X0\` for ü, `\X4\0001F600\X0\` beyond the 16 bits of the first,
/// as the standard writes the characters beyond its basic alphabet.
fn write_string(f: &mut fmt::Formatter<'_>, s: &str) -> fmt::Result {
    f.write_str("'")?;
    for c in s.chars() {
        match c {
            '\'' => f.write_str("''")?,
            '\\' => f.write_str("\\\\")?,
            ' '..='~' => f.write_char(c)?,
            _ if u32::from(c) > u32::from(u16::MAX) => write!(f, "\\X4\\{:08X}\\X0\\", u32::from(c))?,
            _ => write!(f, "\\X2\\{:04X}\\X0\\", u32::from(c))?,
        }
    }
    f.write_str("'")
}

/// A token of the exchange structure.
#[derive(Clone, Debug, PartialEq)]
enum Token {
    /// A keyword (entity name or section name), in upper case.
    Keyword(String),
    /// `#n` before `=`, or as a parameter.
    Instance(u64),
    Integer(i64),
    Real(f64),
    String(String),
    Binary(String),
    Enumeration(String),
    Open,
    Close,
    Comma,
    Equals,
    Semicolon,
    Dollar,
    Star,
}

/// The reader of tokens over the bytes of the file.
struct Lexer<'a> {
    text: &'a [u8],
    at: usize,
}

impl Lexer<'_> {
    /// The offset just after the next keyword `word` that stands alone (not part of a longer name or a string), or
    /// empty if none follows before the end of the input.
    ///
    /// # Errors
    /// [`SyntaxError`] for a token that does not follow the syntax before it, e.g. an unclosed comment or string.
    fn find_keyword(&mut self, word: &[u8]) -> Result<Option<usize>, SyntaxError> {
        loop {
            self.skip()?;
            if self.at >= self.text.len() {
                return Ok(None);
            }
            if let Token::Keyword(k) = self.next()?
                && k.as_bytes() == word
            {
                return Ok(Some(self.at));
            }
        }
    }

    fn error(&self, expected: &'static str) -> SyntaxError {
        SyntaxError {
            offset: self.at,
            expected,
        }
    }

    fn expect(&mut self, token: Token, expected: &'static str) -> Result<(), SyntaxError> {
        if self.next()? == token {
            Ok(())
        } else {
            Err(self.error(expected))
        }
    }

    /// Skips white space and comments.
    fn skip(&mut self) -> Result<(), SyntaxError> {
        loop {
            while self.at < self.text.len() && self.text[self.at].is_ascii_whitespace() {
                self.at += 1;
            }
            if self.text[self.at..].starts_with(b"/*") {
                let end = self.text[self.at + 2..]
                    .windows(2)
                    .position(|w| w == b"*/")
                    .ok_or_else(|| self.error("the end of a comment"))?;
                self.at += end + 4;
            } else {
                return Ok(());
            }
        }
    }

    fn next(&mut self) -> Result<Token, SyntaxError> {
        self.skip()?;
        let Some(&c) = self.text.get(self.at) else {
            return Err(self.error("more of the file"));
        };
        let single = match c {
            b'(' => Some(Token::Open),
            b')' => Some(Token::Close),
            b',' => Some(Token::Comma),
            b'=' => Some(Token::Equals),
            b';' => Some(Token::Semicolon),
            b'$' => Some(Token::Dollar),
            b'*' => Some(Token::Star),
            _ => None,
        };
        if let Some(token) = single {
            self.at += 1;
            return Ok(token);
        }
        match c {
            b'#' => {
                self.at += 1;
                let digits = self.take_while(|b| b.is_ascii_digit());
                digits
                    .parse()
                    .map(Token::Instance)
                    .map_err(|_| self.error("an instance number"))
            }
            b'\'' => self.string(),
            b'.' => {
                self.at += 1;
                let name = self.take_while(|b| b.is_ascii_alphanumeric() || b == b'_');
                if self.text.get(self.at) != Some(&b'.') {
                    return Err(self.error("the closing dot of an enumeration"));
                }
                self.at += 1;
                Ok(Token::Enumeration(name))
            }
            b'"' => {
                self.at += 1;
                let hex = self.take_while(|b| b.is_ascii_hexdigit());
                if self.text.get(self.at) != Some(&b'"') {
                    return Err(self.error("the closing quote of a binary"));
                }
                self.at += 1;
                Ok(Token::Binary(hex))
            }
            b'+' | b'-' | b'0'..=b'9' => self.number(),
            c if c.is_ascii_alphabetic() || c == b'!' => {
                let name = self.take_while(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-' || b == b'!');
                Ok(Token::Keyword(name.to_ascii_uppercase()))
            }
            _ => Err(self.error("a token")),
        }
    }

    fn take_while(&mut self, accept: impl Fn(u8) -> bool) -> String {
        let start = self.at;
        while self.at < self.text.len() && accept(self.text[self.at]) {
            self.at += 1;
        }
        String::from_utf8_lossy(&self.text[start..self.at]).into_owned()
    }

    /// A string in apostrophes; two apostrophes stand for one.
    fn string(&mut self) -> Result<Token, SyntaxError> {
        self.at += 1;
        let mut bytes = Vec::new();
        loop {
            match self.text.get(self.at) {
                None => return Err(self.error("the closing apostrophe of a string")),
                Some(b'\'') if self.text.get(self.at + 1) == Some(&b'\'') => {
                    bytes.push(b'\'');
                    self.at += 2;
                }
                Some(b'\'') => {
                    self.at += 1;
                    return Ok(Token::String(String::from_utf8_lossy(&bytes).into_owned()));
                }
                Some(&b) => {
                    bytes.push(b);
                    self.at += 1;
                }
            }
        }
    }

    /// An integer, or a real if it has a decimal point (the standard requires one; an exponent alone does not make
    /// a real). A real beyond the range of `f64` (`1.E999`, which the parser reads as infinity) is a syntax error:
    /// the reader computes with the numbers of the file, and a distance from an infinite coordinate is NaN, which
    /// no comparison of the kernel accepts.
    fn number(&mut self) -> Result<Token, SyntaxError> {
        let text = self.take_while(|b| b.is_ascii_digit() || matches!(b, b'+' | b'-' | b'.' | b'E' | b'e'));
        if text.contains('.') {
            text.parse::<f64>()
                .ok()
                .filter(|r| r.is_finite())
                .map(Token::Real)
                .ok_or_else(|| self.error("a real number within the range of f64"))
        } else {
            text.parse().map(Token::Integer).map_err(|_| self.error("an integer"))
        }
    }

    /// The right side of an instance: `NAME(…)` or `(NAME(…) NAME(…) …)`.
    fn instance(&mut self) -> Result<Instance, SyntaxError> {
        match self.next()? {
            Token::Keyword(name) => {
                let parameters = self.parameter_list()?;
                Ok(Instance {
                    parts: vec![(name, parameters)],
                })
            }
            Token::Open => {
                let mut parts = Vec::new();
                loop {
                    match self.next()? {
                        Token::Keyword(name) => parts.push((name, self.parameter_list()?)),
                        Token::Close if !parts.is_empty() => return Ok(Instance { parts }),
                        _ => return Err(self.error("a partial entity or ')'")),
                    }
                }
            }
            _ => Err(self.error("an entity")),
        }
    }

    /// `( parameter, … )`, possibly empty.
    fn parameter_list(&mut self) -> Result<Vec<Parameter>, SyntaxError> {
        self.expect(Token::Open, "'(' before parameters")?;
        let mut parameters = Vec::new();
        let mut token = self.next()?;
        if token == Token::Close {
            return Ok(parameters);
        }
        loop {
            parameters.push(self.parameter(token)?);
            match self.next()? {
                Token::Comma => token = self.next()?,
                Token::Close => return Ok(parameters),
                _ => return Err(self.error("',' or ')' after a parameter")),
            }
        }
    }

    /// The parameter that starts with `token`.
    fn parameter(&mut self, token: Token) -> Result<Parameter, SyntaxError> {
        Ok(match token {
            Token::Integer(i) => Parameter::Integer(i),
            Token::Real(r) => Parameter::Real(r),
            Token::String(s) => Parameter::String(s),
            Token::Binary(b) => Parameter::Binary(b),
            Token::Enumeration(e) => Parameter::Enumeration(e),
            Token::Instance(n) => Parameter::Reference(n),
            Token::Dollar => Parameter::Unset,
            Token::Star => Parameter::Derived,
            Token::Open => {
                self.at -= 1;
                Parameter::List(self.parameter_list()?)
            }
            Token::Keyword(name) => {
                let mut inner = self.parameter_list()?;
                if inner.len() != 1 {
                    return Err(self.error("one parameter in a typed value"));
                }
                Parameter::Typed(name, Box::new(inner.remove(0)))
            }
            _ => return Err(self.error("a parameter")),
        })
    }
}

#[cfg(test)]
mod tests {
    use pm_trace::{TraceLevel, monotonic_clock};

    use super::*;

    /// The share of its size by which a real may change on its way through the text and still be the same real: a
    /// few units in the last place, far below what a real written with too few digits changes by.
    const SAME_REAL: f64 = 4.0 * f64::EPSILON;

    const FILE: &[u8] = b"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('a DATA; in a string'),'2;1');
ENDSEC;
DATA;
/* a comment with DATA; */
#1=CARTESIAN_POINT('',(0.,-1.5,2.E-3));
#2 = DIRECTION('it''s',(0.,0.,1.));
#3=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-08),#3,'distance_accuracy_value','');
#5=B_SPLINE_CURVE_WITH_KNOTS('',3,(#1,#1),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);
#6=EDGE_CURVE('',$,*,#5,.T.);
ENDSEC;
END-ISO-10303-21;
";

    #[test]
    fn every_instance_read_is_counted() {
        let (parsed, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            Part21::parse(FILE).expect("parses")
        });
        assert_eq!(parsed.instances().count(), 6);
        assert_eq!(record.expect("recorded").counters.get(Counter::StepInstances), 6);
    }

    #[test]
    fn instances_simple_and_complex_with_their_parameters() {
        let file = Part21::parse(FILE).expect("parses");
        assert_eq!(file.instances().count(), 6);
        let point = file.get(1).expect("#1");
        assert_eq!(point.simple_name(), Some("CARTESIAN_POINT"));
        assert_eq!(
            point.part("CARTESIAN_POINT").expect("the part")[1],
            Parameter::List(vec![Parameter::Real(0.0), Parameter::Real(-1.5), Parameter::Real(2e-3)])
        );
        let direction = file.get(2).expect("#2");
        assert_eq!(direction.first_part().1[0], Parameter::String("it's".to_string()));
        let unit = file.get(3).expect("#3");
        assert_eq!(unit.simple_name(), None);
        assert_eq!(
            unit.part("SI_UNIT").expect("SI_UNIT"),
            &[
                Parameter::Enumeration("MILLI".to_string()),
                Parameter::Enumeration("METRE".to_string())
            ]
        );
        assert_eq!(unit.part("NAMED_UNIT").expect("NAMED_UNIT"), &[Parameter::Derived]);
        let measure = &file.get(4).expect("#4").first_part().1[0];
        assert_eq!(
            *measure,
            Parameter::Typed("LENGTH_MEASURE".to_string(), Box::new(Parameter::Real(1e-8)))
        );
        let spline = file.get(5).expect("#5").first_part().1;
        assert_eq!(spline[1], Parameter::Integer(3));
        assert_eq!(
            file.get(6).expect("#6").first_part().1[1..3],
            [Parameter::Unset, Parameter::Derived]
        );
    }

    #[test]
    fn a_parameter_gives_its_value_only_as_its_own_kind() {
        let reference = Parameter::Reference(7);
        let real = Parameter::Real(1.5);
        let integer = Parameter::Integer(3);
        let typed = Parameter::Typed("LENGTH_MEASURE".to_string(), Box::new(Parameter::Real(1.5)));
        let (yes, no) = (
            Parameter::Enumeration("T".to_string()),
            Parameter::Enumeration("F".to_string()),
        );
        let unknown = Parameter::Enumeration("U".to_string());
        let list = Parameter::List(vec![Parameter::Unset]);
        assert_eq!(reference.as_reference(), Some(7));
        assert_eq!(real.as_reference(), None);
        assert_eq!(real.as_number(), Some(1.5));
        assert_eq!(integer.as_number(), Some(3.0));
        assert_eq!(typed.as_number(), None);
        assert_eq!(reference.as_number(), None);
        assert_eq!(yes.as_bool(), Some(true));
        assert_eq!(no.as_bool(), Some(false));
        assert_eq!(unknown.as_bool(), None);
        assert_eq!(list.as_bool(), None);
        assert_eq!(list.as_list(), Some(&[Parameter::Unset][..]));
        assert_eq!(reference.as_list(), None);
    }

    #[test]
    fn a_complex_instance_has_its_parts_in_the_order_of_the_file() {
        let file = Part21::parse(FILE).expect("parses");
        let unit = file.get(3).expect("#3");
        let names: Vec<&str> = unit.parts().iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(names, ["LENGTH_UNIT", "NAMED_UNIT", "SI_UNIT"]);
        assert_eq!(unit.first_part(), ("LENGTH_UNIT", &[][..]));
        assert_eq!(file.get(1).expect("#1").parts().len(), 1);
    }

    #[test]
    fn a_binary_is_a_parameter_of_its_own() {
        let file = Part21::parse(b"ISO-10303-21;\nDATA;\n#1=A(\"0F3\",'0F3');\nENDSEC;").expect("parses");
        assert_eq!(
            file.get(1).expect("#1").first_part().1,
            &[
                Parameter::Binary("0F3".to_string()),
                Parameter::String("0F3".to_string())
            ]
        );
    }

    #[test]
    fn an_unclosed_comment_or_string_before_the_data_is_an_error() {
        let comment = b"ISO-10303-21;\nHEADER;\n/* open\nENDSEC;\nDATA;\n#1=A();\nENDSEC;";
        assert_eq!(
            Part21::parse(comment).expect_err("fails").expected,
            "the end of a comment"
        );
        let string = b"ISO-10303-21;\nHEADER;\nFILE_NAME('open);\n";
        assert_eq!(
            Part21::parse(string).expect_err("fails").expected,
            "the closing apostrophe of a string"
        );
    }

    #[test]
    fn text_that_does_not_begin_as_an_exchange_structure_is_an_error_at_its_start() {
        for text in [&b"solid cube\nendsolid cube\n"[..], b"  DATA;\n#1=A();\nENDSEC;", b""] {
            let error = Part21::parse(text).expect_err("fails");
            let start = text.iter().take_while(|b| b.is_ascii_whitespace()).count();
            assert_eq!(error.offset, start, "{text:?}");
            assert_eq!(error.expected, "ISO-10303-21 at the start of an exchange structure");
        }
        let unended = Part21::parse(b"ISO-10303-21\nDATA;").expect_err("fails");
        assert_eq!(unended.expected, "';' after ISO-10303-21");
        // Comments and white space may stand before it.
        assert!(Part21::parse(b"/* written by hand */\n ISO-10303-21;\nHEADER;\nENDSEC;\nEND-ISO-10303-21;").is_ok());
    }

    #[test]
    fn a_file_without_data_has_no_instances() {
        let file = Part21::parse(b"ISO-10303-21;\nHEADER;\nENDSEC;\nEND-ISO-10303-21;\n").expect("parses");
        assert_eq!(file.instances().count(), 0);
    }

    #[test]
    fn syntax_errors_name_the_place() {
        let broken = b"ISO-10303-21;\nDATA;\n#1=LINE('',#2,#3;\nENDSEC;";
        let error = Part21::parse(broken).expect_err("fails");
        assert_eq!(error.expected, "',' or ')' after a parameter");
        let twice = b"ISO-10303-21;\nDATA;\n#1=A();\n#1=B();\nENDSEC;";
        assert_eq!(
            Part21::parse(twice).expect_err("fails").expected,
            "an instance number that occurs once"
        );
        let unclosed = b"ISO-10303-21;\nDATA;\n#1=A('open);\nENDSEC;";
        assert!(Part21::parse(unclosed).is_err());
    }

    #[test]
    fn a_real_beyond_the_range_of_f64_is_a_syntax_error() {
        let overflowing = b"ISO-10303-21;\nDATA;\n#1=CARTESIAN_POINT('',(1.E999,0.,0.));\nENDSEC;";
        let error = Part21::parse(overflowing).expect_err("fails");
        assert_eq!(error.expected, "a real number within the range of f64");
        let large = b"ISO-10303-21;\nDATA;\n#1=CARTESIAN_POINT('',(1.E300,-1.E-300,0.));\nENDSEC;";
        assert!(Part21::parse(large).is_ok(), "finite reals of any size are read");
    }

    /// The first instance of `text` as read back.
    fn read_back(file: &Part21) -> Part21 {
        Part21::parse(file.to_text(&[]).as_bytes()).expect("written text is well formed")
    }

    #[test]
    fn written_reals_read_back_to_the_same_reals() {
        let reals = [
            0.0,
            -0.0,
            1.0,
            -2.5,
            0.1,
            1e-5,
            std::f64::consts::PI,
            123_456_789.123_456_78,
            f64::MIN_POSITIVE,
            f64::MAX,
            -f64::MAX,
            5e-324,
            1.0 / 3.0,
        ];
        let mut file = Part21::default();
        let coordinates = reals.iter().map(|&r| Parameter::Real(r)).collect();
        file.push(Instance::simple("CARTESIAN_POINT", vec![Parameter::List(coordinates)]));
        let back = read_back(&file);
        let list = back.get(1).expect("the point").first_part().1[0]
            .as_list()
            .expect("a list");
        for (written, read) in reals.iter().zip(list) {
            let read = read.as_number().expect("a real");
            assert!(
                (read - written).abs() <= SAME_REAL * written.abs(),
                "{written} came back as {read}"
            );
        }
        assert!(file.to_text(&[]).contains("(0.E0,-0.E0,1.E0,-2.5E0,1.E-1,1.E-5,"));
    }

    #[test]
    fn written_instances_read_back_to_the_same_instances() {
        let mut file = Part21::default();
        let unit = Instance::complex(vec![
            (
                "SI_UNIT".to_string(),
                vec![
                    Parameter::Enumeration("MILLI".to_string()),
                    Parameter::Enumeration("METRE".to_string()),
                ],
            ),
            ("NAMED_UNIT".to_string(), vec![Parameter::Derived]),
            ("LENGTH_UNIT".to_string(), Vec::new()),
        ]);
        let first = file.push(unit.clone());
        let measure = Instance::simple(
            "UNCERTAINTY_MEASURE_WITH_UNIT",
            vec![
                Parameter::Typed("LENGTH_MEASURE".to_string(), Box::new(Parameter::Real(1e-5))),
                Parameter::Reference(first),
                Parameter::String("it's the gap".to_string()),
                Parameter::Unset,
                Parameter::List(vec![Parameter::Integer(-3), Parameter::Binary("0F".to_string())]),
            ],
        );
        file.push(measure.clone());
        let back = read_back(&file);
        assert_eq!(back.get(1), Some(&unit));
        assert_eq!(back.get(2), Some(&measure));
        assert_eq!(back.instances().count(), 2);
        let text = file.to_text(&[]);
        assert!(
            text.contains("#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));"),
            "{text}"
        );
        assert!(text.contains("'it''s the gap'"));
    }

    #[test]
    fn the_header_comes_before_the_data_and_the_text_ends_with_its_sections() {
        let mut file = Part21::default();
        file.push(Instance::simple("DIRECTION", vec![Parameter::String(String::new())]));
        let schema = Instance::simple(
            "FILE_SCHEMA",
            vec![Parameter::List(vec![Parameter::String("S".to_string())])],
        );
        let text = file.to_text(&[schema]);
        assert_eq!(
            text,
            concat!(
                "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('S'));\nENDSEC;\n",
                "DATA;\n#1=DIRECTION('');\nENDSEC;\nEND-ISO-10303-21;\n"
            )
        );
        assert_eq!(
            file.push(Instance::simple("VECTOR", Vec::new())),
            2,
            "numbers go on from the largest"
        );
    }

    #[test]
    fn characters_beyond_the_basic_alphabet_are_escaped() {
        let mut file = Part21::default();
        file.push(Instance::simple(
            "PRODUCT",
            vec![Parameter::String("Bügel\\2 😀".to_string())],
        ));
        let text = file.to_text(&[]);
        assert!(
            text.contains("'B\\X2\\00FC\\X0\\gel\\\\2 \\X4\\0001F600\\X0\\'"),
            "{text}"
        );
        assert!(text.is_ascii());
        assert!(Part21::parse(text.as_bytes()).is_ok());
    }

    #[test]
    #[should_panic(expected = "a real of a STEP file is finite")]
    fn an_infinite_real_is_a_violated_precondition() {
        let mut file = Part21::default();
        file.push(Instance::simple(
            "CARTESIAN_POINT",
            vec![Parameter::Real(f64::INFINITY)],
        ));
        let _ = file.to_text(&[]);
    }

    #[test]
    #[should_panic(expected = "an entity is named in upper case")]
    fn an_entity_in_lower_case_is_a_violated_precondition() {
        let _ = Instance::simple("point", Vec::new());
    }
}
