//! The exchange structure of STEP (ISO 10303-21): the instances of the data section as records with their
//! parameters, without the meaning of any entity. Reading the meaning is the business of the mapping onto the kernel.

use std::collections::BTreeMap;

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
    /// Reads the data sections of an exchange structure. The header section is skipped; comments are allowed
    /// anywhere between tokens. Strings may contain any bytes; they are kept as far as they are text.
    ///
    /// # Errors
    /// [`SyntaxError`] at the first place that does not follow the syntax, or for an instance number that occurs
    /// twice.
    ///
    /// # Cost
    /// O(bytes); one record per instance.
    pub fn parse(text: &[u8]) -> Result<Part21, SyntaxError> {
        let mut lexer = Lexer { text, at: 0 };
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
    use super::*;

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
        let file = Part21::parse(b"DATA;\n#1=A(\"0F3\",'0F3');\nENDSEC;").expect("parses");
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
    fn a_file_without_data_has_no_instances() {
        let file = Part21::parse(b"ISO-10303-21;\nHEADER;\nENDSEC;\nEND-ISO-10303-21;\n").expect("parses");
        assert_eq!(file.instances().count(), 0);
    }

    #[test]
    fn syntax_errors_name_the_place() {
        let broken = b"DATA;\n#1=LINE('',#2,#3;\nENDSEC;";
        let error = Part21::parse(broken).expect_err("fails");
        assert_eq!(error.expected, "',' or ')' after a parameter");
        let twice = b"DATA;\n#1=A();\n#1=B();\nENDSEC;";
        assert_eq!(
            Part21::parse(twice).expect_err("fails").expected,
            "an instance number that occurs once"
        );
        let unclosed = b"DATA;\n#1=A('open);\nENDSEC;";
        assert!(Part21::parse(unclosed).is_err());
    }

    #[test]
    fn a_real_beyond_the_range_of_f64_is_a_syntax_error() {
        let overflowing = b"DATA;\n#1=CARTESIAN_POINT('',(1.E999,0.,0.));\nENDSEC;";
        let error = Part21::parse(overflowing).expect_err("fails");
        assert_eq!(error.expected, "a real number within the range of f64");
        let large = b"DATA;\n#1=CARTESIAN_POINT('',(1.E300,-1.E-300,0.));\nENDSEC;";
        assert!(Part21::parse(large).is_ok(), "finite reals of any size are read");
    }
}
