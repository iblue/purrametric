//! The parse of the text of an expression by recursive descent into a postfix program: the tokens of the text, then
//! the grammar of the language over them.

use std::f64::consts::PI;

use crate::MAX_NESTING;
use crate::error::{ExpressionError, Operation};
use crate::quantity::Quantity;

/// The millimetres of a centimetre.
pub const MILLIMETRES_PER_CENTIMETRE: f64 = 10.0;

/// The millimetres of a metre.
pub const MILLIMETRES_PER_METRE: f64 = 1000.0;

/// The millimetres of an inch, exact by its definition.
pub const MILLIMETRES_PER_INCH: f64 = 25.4;

/// The units of the language, lowercase, with the factor to millimetres or degrees and their quantity. `°` is a unit
/// as well; it is no identifier and is told apart by the tokens.
const UNITS: [(&str, f64, Quantity); 5] = [
    ("mm", 1.0, Quantity::Length),
    ("cm", MILLIMETRES_PER_CENTIMETRE, Quantity::Length),
    ("m", MILLIMETRES_PER_METRE, Quantity::Length),
    ("in", MILLIMETRES_PER_INCH, Quantity::Length),
    ("deg", 1.0, Quantity::Angle),
];

/// The functions of the language, lowercase.
pub(crate) const FUNCTIONS: [(&str, Function); 5] = [
    ("sqrt", Function::Sqrt),
    ("sin", Function::Sin),
    ("cos", Function::Cos),
    ("tan", Function::Tan),
    ("abs", Function::Abs),
];

/// The name of π in the language, lowercase.
pub(crate) const PI_NAME: &str = "pi";

/// The words of the language a variable may not be named, lowercase: `pi`, the functions and the units.
pub(crate) fn reserved_words() -> impl Iterator<Item = &'static str> {
    std::iter::once(PI_NAME)
        .chain(FUNCTIONS.iter().map(|(name, _)| *name))
        .chain(UNITS.iter().map(|(name, _, _)| *name))
}

/// A function of one argument.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Function {
    /// The square root of a plain value.
    Sqrt,
    /// The sine of an angle in degrees.
    Sin,
    /// The cosine of an angle in degrees.
    Cos,
    /// The tangent of an angle in degrees.
    Tan,
    /// The magnitude of a value of any quantity.
    Abs,
}

/// An operator of two operands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Binary {
    /// a + b.
    Add,
    /// a − b.
    Subtract,
    /// a · b.
    Multiply,
    /// a / b.
    Divide,
    /// a to the power b.
    Power,
}

/// One step of the postfix program of an expression, run on a stack of values. Places count characters of the kept
/// text of the expression.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Instruction {
    /// Pushes a finite literal in millimetres or degrees, or π.
    Literal {
        /// The number, converted by its unit.
        value: f64,
        /// Its quantity.
        quantity: Quantity,
    },
    /// Pushes the value of the variable of this occurrence of a name.
    Variable {
        /// The index of the occurrence among the occurrences of the expression.
        occurrence: u32,
    },
    /// Changes the sign of the top value.
    Negate,
    /// Replaces the two top values by their combination.
    Binary {
        /// Which operator.
        operator: Binary,
        /// Where it stands.
        at: u32,
    },
    /// Replaces the top value by the function of it.
    Function {
        /// Which function.
        function: Function,
        /// Where its name stands.
        at: u32,
    },
}

/// An occurrence of a variable name in the text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Occurrence {
    /// The name.
    pub(crate) name: String,
    /// Where it starts, in characters of the kept text.
    pub(crate) at: usize,
    /// Its length in characters.
    pub(crate) len: usize,
}

/// The parse of a text: its program and the occurrences of names in text order.
pub(crate) struct Parsed {
    /// The postfix program.
    pub(crate) program: Vec<Instruction>,
    /// The occurrences of variable names, in the order of the text.
    pub(crate) occurrences: Vec<Occurrence>,
}

/// What a token of the text is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    /// A number, without its unit.
    Number(f64),
    /// A name: a variable, a function, `pi` or a unit, told apart by the parse.
    Name,
    /// `°`.
    Degree,
    /// `+`.
    Plus,
    /// `-`.
    Minus,
    /// `*`.
    Star,
    /// `/`.
    Slash,
    /// `^`.
    Caret,
    /// `(`.
    Open,
    /// `)`.
    Close,
    /// The end of the text.
    End,
}

/// A token: its kind and its place in characters of the kept text.
#[derive(Clone, Copy, Debug)]
struct Token {
    kind: Kind,
    at: usize,
    len: usize,
}

/// The tokens of `chars`, the last one [`Kind::End`].
///
/// # Errors
/// [`ExpressionError::Syntax`] at a character no token starts with, with the places of the kept text.
fn tokens(chars: &[char]) -> Result<Vec<Token>, ExpressionError> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c.is_whitespace() {
            i += 1;
            continue;
        }
        let single = |kind| Token { kind, at: i, len: 1 };
        let token = match c {
            '+' => single(Kind::Plus),
            '-' => single(Kind::Minus),
            '*' => single(Kind::Star),
            '/' => single(Kind::Slash),
            '^' => single(Kind::Caret),
            '(' => single(Kind::Open),
            ')' => single(Kind::Close),
            '°' => single(Kind::Degree),
            '0'..='9' | '.' | ',' => number(chars, i)?,
            c if c.is_ascii_alphabetic() || c == '_' => {
                let len = chars[i..]
                    .iter()
                    .take_while(|c| c.is_ascii_alphanumeric() || **c == '_')
                    .count();
                Token {
                    kind: Kind::Name,
                    at: i,
                    len,
                }
            }
            _ => return Err(ExpressionError::Syntax { at: i }),
        };
        i += token.len;
        out.push(token);
    }
    out.push(Token {
        kind: Kind::End,
        at: chars.len(),
        len: 0,
    });
    Ok(out)
}

/// The number that starts at `start`: digits with a point (`.` or `,`) and digits, at least one digit, and an exponent
/// only where digits follow its `e` and sign.
///
/// # Errors
/// [`ExpressionError::Syntax`] at `start` for a point without a digit.
fn number(chars: &[char], start: usize) -> Result<Token, ExpressionError> {
    let digits = |from: usize| chars[from..].iter().take_while(|c| c.is_ascii_digit()).count();
    let mut i = start + digits(start);
    let whole = i - start;
    let mut fraction = 0;
    if i < chars.len() && matches!(chars[i], '.' | ',') {
        fraction = digits(i + 1);
        i += 1 + fraction;
    }
    if whole + fraction == 0 {
        return Err(ExpressionError::Syntax { at: start });
    }
    if i < chars.len() && matches!(chars[i], 'e' | 'E') {
        let signed = usize::from(i + 1 < chars.len() && matches!(chars[i + 1], '+' | '-'));
        let exponent = digits(i + 1 + signed);
        if exponent > 0 {
            i += 1 + signed + exponent;
        }
    }
    let text: String = chars[start..i]
        .iter()
        .map(|c| if *c == ',' { '.' } else { *c })
        .collect();
    let value = text
        .parse::<f64>()
        .expect("digits with a point and an exponent of digits are a number of Rust's grammar");
    Ok(Token {
        kind: Kind::Number(value),
        at: start,
        len: i - start,
    })
}

/// The recursive descent over the tokens of a text.
struct Parser<'t> {
    chars: &'t [char],
    tokens: Vec<Token>,
    next: usize,
    depth: usize,
    parsed: Parsed,
}

/// Parses the kept text `chars` (without the leading `=` and outer whitespace) into its program.
///
/// # Errors
/// [`ExpressionError::Syntax`] where the text is no expression; [`ExpressionError::NoValue`] with
/// [`Operation::Overflow`] at a literal beyond the range of `f64`. Places count characters of `chars`.
pub(crate) fn parse(chars: &[char]) -> Result<Parsed, ExpressionError> {
    let mut parser = Parser {
        chars,
        tokens: tokens(chars)?,
        next: 0,
        depth: 0,
        parsed: Parsed {
            program: Vec::new(),
            occurrences: Vec::new(),
        },
    };
    parser.sum()?;
    let end = parser.peek();
    if end.kind != Kind::End {
        return Err(ExpressionError::Syntax { at: end.at });
    }
    Ok(parser.parsed)
}

impl Parser<'_> {
    fn peek(&self) -> Token {
        self.tokens[self.next]
    }

    fn advance(&mut self) -> Token {
        let token = self.tokens[self.next];
        if token.kind != Kind::End {
            self.next += 1;
        }
        token
    }

    /// The lowercase text of a name token.
    fn word(&self, token: Token) -> String {
        self.chars[token.at..token.at + token.len]
            .iter()
            .map(char::to_ascii_lowercase)
            .collect()
    }

    fn emit(&mut self, instruction: Instruction) {
        self.parsed.program.push(instruction);
    }

    /// One level deeper for a parenthesis, a sign or a function call at `at`.
    fn enter(&mut self, at: usize) -> Result<(), ExpressionError> {
        if self.depth >= MAX_NESTING {
            return Err(ExpressionError::Syntax { at });
        }
        self.depth += 1;
        Ok(())
    }

    fn leave(&mut self) {
        self.depth -= 1;
    }

    fn expect(&mut self, kind: Kind) -> Result<(), ExpressionError> {
        let token = self.advance();
        if token.kind == kind {
            Ok(())
        } else {
            Err(ExpressionError::Syntax { at: token.at })
        }
    }

    /// sum = product { ( "+" | "-" ) product }
    fn sum(&mut self) -> Result<(), ExpressionError> {
        self.product()?;
        loop {
            let token = self.peek();
            let operator = match token.kind {
                Kind::Plus => Binary::Add,
                Kind::Minus => Binary::Subtract,
                _ => return Ok(()),
            };
            self.advance();
            self.product()?;
            self.binary(operator, token.at);
        }
    }

    /// product = power { ( "*" | "/" ) power }
    fn product(&mut self) -> Result<(), ExpressionError> {
        self.power()?;
        loop {
            let token = self.peek();
            let operator = match token.kind {
                Kind::Star => Binary::Multiply,
                Kind::Slash => Binary::Divide,
                _ => return Ok(()),
            };
            self.advance();
            self.power()?;
            self.binary(operator, token.at);
        }
    }

    /// power = primary [ "^" power ], right-associative: the operands in their order, then the operators from the
    /// last to the first, without a recursion per operator.
    fn power(&mut self) -> Result<(), ExpressionError> {
        self.primary()?;
        let mut carets = Vec::new();
        while self.peek().kind == Kind::Caret {
            carets.push(self.advance().at);
            self.primary()?;
        }
        for at in carets.into_iter().rev() {
            self.binary(Binary::Power, at);
        }
        Ok(())
    }

    fn binary(&mut self, operator: Binary, at: usize) {
        self.emit(Instruction::Binary {
            operator,
            at: place(at),
        });
    }

    /// primary = "(" sum ")" | ("-" | "+") power | function "(" sum ")" | "pi" | variable | number [ unit ]
    fn primary(&mut self) -> Result<(), ExpressionError> {
        let token = self.advance();
        match token.kind {
            Kind::Open => {
                self.enter(token.at)?;
                self.sum()?;
                self.expect(Kind::Close)?;
                self.leave();
                Ok(())
            }
            Kind::Minus | Kind::Plus => {
                self.enter(token.at)?;
                self.power()?;
                self.leave();
                if token.kind == Kind::Minus {
                    self.emit(Instruction::Negate);
                }
                Ok(())
            }
            Kind::Number(value) => self.literal(token, value),
            Kind::Name => self.name(token),
            Kind::Degree | Kind::Star | Kind::Slash | Kind::Caret | Kind::Close | Kind::End => {
                Err(ExpressionError::Syntax { at: token.at })
            }
        }
    }

    /// A number and its unit, if one follows.
    fn literal(&mut self, token: Token, value: f64) -> Result<(), ExpressionError> {
        let unit = self.peek();
        let (factor, quantity) = match unit.kind {
            Kind::Degree => (1.0, Quantity::Angle),
            Kind::Name => {
                let word = self.word(unit);
                match UNITS.iter().find(|(name, _, _)| *name == word) {
                    Some((_, factor, quantity)) => (*factor, *quantity),
                    None => (1.0, Quantity::Plain),
                }
            }
            _ => (1.0, Quantity::Plain),
        };
        if quantity != Quantity::Plain {
            self.advance();
        }
        let value = value * factor;
        if !value.is_finite() {
            return Err(ExpressionError::NoValue {
                operation: Operation::Overflow,
                at: token.at,
            });
        }
        self.emit(Instruction::Literal { value, quantity });
        Ok(())
    }

    /// A name: a function and its argument, `pi`, or a variable; a unit here follows no number.
    fn name(&mut self, token: Token) -> Result<(), ExpressionError> {
        let word = self.word(token);
        if let Some((_, function)) = FUNCTIONS.iter().find(|(name, _)| *name == word) {
            self.expect(Kind::Open)?;
            self.enter(token.at)?;
            self.sum()?;
            self.expect(Kind::Close)?;
            self.leave();
            self.emit(Instruction::Function {
                function: *function,
                at: place(token.at),
            });
            return Ok(());
        }
        if word == PI_NAME {
            self.emit(Instruction::Literal {
                value: PI,
                quantity: Quantity::Plain,
            });
            return Ok(());
        }
        if UNITS.iter().any(|(name, _, _)| *name == word) {
            return Err(ExpressionError::Syntax { at: token.at });
        }
        let occurrence = u32::try_from(self.parsed.occurrences.len()).expect("fewer than 2³² names in a text");
        self.parsed.occurrences.push(Occurrence {
            name: self.chars[token.at..token.at + token.len].iter().collect(),
            at: token.at,
            len: token.len,
        });
        self.emit(Instruction::Variable { occurrence });
        Ok(())
    }
}

/// A place in a text as stored in an instruction.
fn place(at: usize) -> u32 {
    u32::try_from(at).expect("a text of fewer than 2³² characters")
}
