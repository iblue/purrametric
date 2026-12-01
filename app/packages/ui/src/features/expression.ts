// What the user types as the value of a dimension: a number or an expression with units, e.g. `25,4`, `1in`,
// `2*(10+5)`, `sqrt(2)*10mm` or `90-30deg`. It knows + − * / ^ (power), parentheses, a leading minus, `pi`, `sqrt`,
// `sin`, `cos` and `tan` (of degrees), a decimal comma or point, and the units mm, cm, m and in for lengths, deg and °
// for angles; a length comes out in millimetres, an angle in degrees. A density is a plain number of grams per cubic
// centimetre and takes no unit; its wire value is in grams per cubic millimetre. Curvatures (1/mm), Gaussian
// curvatures (1/mm²), percentages, factors and numbers of revolutions are plain numbers too; a percentage is sent as a
// share.

/**
 * Whether an expression is a length, an angle, a density, a curvature, a Gaussian curvature, a percentage, a factor or
 * a number of revolutions: the units it may use and the unit its result is in. A density has none to use; it is entered
 * and shown in g/cm³, sent in g/mm³. Curvatures are entered as they are sent, in 1/mm and 1/mm², without units; a
 * percentage is entered in percent and sent as a share; a factor and a number of revolutions (of a helix, not
 * necessarily whole) are entered as they are sent.
 */
export type ExpressionUnit =
  'length' | 'angle' | 'density' | 'curvature' | 'gaussianCurvature' | 'percent' | 'factor' | 'revolutions';

/** Percent per share. */
const PERCENT_PER_SHARE = 100;

/** Millimetres per centimetre. */
const MM_PER_CM = 10;

/** Cubic millimetres per cubic centimetre, for densities entered in g/cm³ and sent in g/mm³. */
const MM3_PER_CM3 = MM_PER_CM ** 3;

/** Millimetres per metre. */
const MM_PER_M = 1000;

/** Millimetres per inch, by its definition. */
const MM_PER_INCH = 25.4;

/** The units an expression may follow a number with: the kind of value and the factor to the result's unit. */
const UNITS: Readonly<Record<string, { readonly unit: ExpressionUnit; readonly factor: number }>> = {
  mm: { unit: 'length', factor: 1 },
  cm: { unit: 'length', factor: MM_PER_CM },
  m: { unit: 'length', factor: MM_PER_M },
  in: { unit: 'length', factor: MM_PER_INCH },
  deg: { unit: 'angle', factor: 1 },
  '°': { unit: 'angle', factor: 1 },
};

/** Radians per degree. */
export const RADIANS_PER_DEGREE = Math.PI / 180;

/** The functions of an expression, of one argument; the trigonometric ones of degrees. */
const FUNCTIONS: Readonly<Record<string, (x: number) => number>> = {
  sqrt: Math.sqrt,
  sin: (x) => Math.sin(x * RADIANS_PER_DEGREE),
  cos: (x) => Math.cos(x * RADIANS_PER_DEGREE),
  tan: (x) => Math.tan(x * RADIANS_PER_DEGREE),
};

/** A token of an expression: a number, a name (a unit, a function, `pi`), or a sign. */
type Token =
  | { readonly kind: 'number'; readonly value: number }
  | { readonly kind: 'name'; readonly name: string }
  | { readonly kind: 'sign'; readonly sign: string };

/** The tokens of a text, or none if it holds a character an expression has no use for. */
function tokenize(text: string): Token[] | null {
  const found: Token[] = [];
  const pattern = /\s*(?:(\d+(?:[.,]\d*)?|[.,]\d+)|([A-Za-z]+|°)|([-+*/^()]))/y;
  let rest = text.trim();
  while (rest.length > 0) {
    pattern.lastIndex = 0;
    const match = pattern.exec(rest);
    if (match === null) {
      return null;
    }
    const [whole, number, name, sign] = match;
    if (number !== undefined) {
      found.push({ kind: 'number', value: Number(number.replace(',', '.')) });
    } else if (name !== undefined) {
      found.push({ kind: 'name', name: name.toLowerCase() });
    } else if (sign !== undefined) {
      found.push({ kind: 'sign', sign });
    }
    rest = rest.slice(whole.length).trimStart();
  }
  return found;
}

/** Reads an expression from its tokens by recursive descent. */
class Reader {
  private at = 0;

  constructor(
    private readonly tokens: readonly Token[],
    private readonly unit: ExpressionUnit,
  ) {}

  /** The whole expression, or none if it is not one. */
  read(): number | null {
    const value = this.sum();
    return value !== null && this.at === this.tokens.length ? value : null;
  }

  private peekSign(): string | null {
    const next = this.tokens[this.at];
    return next?.kind === 'sign' ? next.sign : null;
  }

  private sum(): number | null {
    let value = this.product();
    while (value !== null && (this.peekSign() === '+' || this.peekSign() === '-')) {
      const sign = this.peekSign();
      this.at += 1;
      const next = this.product();
      value = next === null ? null : sign === '+' ? value + next : value - next;
    }
    return value;
  }

  private product(): number | null {
    let value = this.power();
    while (value !== null && (this.peekSign() === '*' || this.peekSign() === '/')) {
      const sign = this.peekSign();
      this.at += 1;
      const next = this.power();
      value = next === null ? null : sign === '*' ? value * next : value / next;
    }
    return value;
  }

  private power(): number | null {
    const base = this.unary();
    if (base === null || this.peekSign() !== '^') {
      return base;
    }
    this.at += 1;
    const exponent = this.power();
    return exponent === null ? null : base ** exponent;
  }

  private unary(): number | null {
    if (this.peekSign() === '-') {
      this.at += 1;
      const value = this.unary();
      return value === null ? null : -value;
    }
    return this.primary();
  }

  private primary(): number | null {
    const next = this.tokens[this.at];
    if (next === undefined) {
      return null;
    }
    this.at += 1;
    switch (next.kind) {
      case 'number':
        return this.withUnit(next.value);
      case 'sign':
        return next.sign === '(' ? this.parenthesized() : null;
      case 'name': {
        if (next.name === 'pi') {
          return Math.PI;
        }
        const f = FUNCTIONS[next.name];
        if (f === undefined || this.peekSign() !== '(') {
          return null;
        }
        this.at += 1;
        const argument = this.parenthesized();
        return argument === null ? null : f(argument);
      }
    }
  }

  /** The rest of a parenthesized expression, its opening parenthesis read. */
  private parenthesized(): number | null {
    const value = this.sum();
    if (value === null || this.peekSign() !== ')') {
      return null;
    }
    this.at += 1;
    return value;
  }

  /** A number with the unit that may follow it, in the result's unit; none for a unit of the other kind. */
  private withUnit(value: number): number | null {
    const next = this.tokens[this.at];
    const unit = next?.kind === 'name' ? UNITS[next.name] : undefined;
    if (unit === undefined) {
      return value;
    }
    this.at += 1;
    return unit.unit === this.unit ? value * unit.factor : null;
  }
}

/**
 * The value of what the user typed: a length in millimetres or an angle in degrees, or none if the text is no
 * expression, uses a unit of the other kind, or has no finite value.
 *
 * # Preconditions
 * None.
 */
export function evaluateExpression(text: string, unit: ExpressionUnit): number | null {
  const found = tokenize(text);
  if (found === null || found.length === 0) {
    return null;
  }
  const value = new Reader(found, unit).read();
  return value !== null && Number.isFinite(value) ? value : null;
}

/**
 * A wire value in its input unit: degrees for angles, millimetres for lengths, g/cm³ for densities (g/mm³ on the wire).
 *
 * # Preconditions
 * None.
 */
export function displayValue(unit: ExpressionUnit, value: number): number {
  switch (unit) {
    case 'density':
      return value * MM3_PER_CM3;
    case 'angle':
      return value / RADIANS_PER_DEGREE;
    case 'percent':
      return value * PERCENT_PER_SHARE;
    case 'length':
    case 'curvature':
    case 'gaussianCurvature':
    case 'factor':
    case 'revolutions':
      return value;
  }
}

/**
 * The wire value of an entered value: radians for angles, millimetres for lengths, g/mm³ for densities.
 *
 * # Preconditions
 * None.
 */
export function wireValue(unit: ExpressionUnit, entered: number): number {
  switch (unit) {
    case 'density':
      return entered / MM3_PER_CM3;
    case 'angle':
      return entered * RADIANS_PER_DEGREE;
    case 'percent':
      return entered / PERCENT_PER_SHARE;
    case 'length':
    case 'curvature':
    case 'gaussianCurvature':
    case 'factor':
    case 'revolutions':
      return entered;
  }
}

/**
 * Which values a field accepts: `positive` only values greater than 0 (a length, a radius, the angle of a turn),
 * `nonNegative` 0 and greater values (the distance of a construction plane from its base and its angle about its line,
 * where 0 gives the plane it is measured from and a button turns it to the other side), `any` every finite value, 0
 * and negative ones too (e.g. the twist of a sweep, which turns either way and through any number of turns), `acute`
 * an angle above 0 and below a right angle (the angle of a chamfer), `belowHalfTurn` an angle above 0 and below a half
 * turn (the full angle of a cone, e.g. of a countersink or a drill point, or the angle between two lines of a sketch),
 * `belowFullTurn` an angle above 0 and below a full turn (the opening angle of an arc), `share` a share from 0 to the
 * whole, 1 on the wire (where a construction point lies along its curve). Whether a value of the range is valid for the
 * model is the kernel's decision.
 */
export type ValueRange =
  'positive' | 'nonNegative' | 'any' | 'acute' | 'belowHalfTurn' | 'belowFullTurn' | 'share' | 'fraction';

/** A right angle on the wire: the end of the `acute` range, by the definition of an acute angle. */
export const RIGHT_ANGLE = Math.PI / 2;

/** A half turn on the wire: the end of the `belowHalfTurn` range, where a cone flattens into a plane. */
export const HALF_TURN = Math.PI;

/** A full turn on the wire: the end of the `belowFullTurn` range, and as far as a revolution can turn. */
export const FULL_TURN = 2 * Math.PI;

/**
 * The value on the wire of what the user typed, or none if the text is no expression (see `evaluateExpression`) or its
 * value lies outside `range`. This is what an input passes on.
 *
 * # Preconditions
 * None.
 */
export function enteredWireValue(text: string, unit: ExpressionUnit, range: ValueRange): number | null {
  const entered = evaluateExpression(text, unit);
  if (entered === null) {
    return null;
  }
  switch (range) {
    case 'positive':
      return entered > 0 ? wireValue(unit, entered) : null;
    case 'nonNegative':
      return entered >= 0 ? wireValue(unit, entered) : null;
    case 'any':
      return wireValue(unit, entered);
    case 'acute': {
      const value = wireValue(unit, entered);
      return value > 0 && value < RIGHT_ANGLE ? value : null;
    }
    case 'belowHalfTurn': {
      const value = wireValue(unit, entered);
      return value > 0 && value < HALF_TURN ? value : null;
    }
    case 'belowFullTurn': {
      const value = wireValue(unit, entered);
      return value > 0 && value < FULL_TURN ? value : null;
    }
    case 'share': {
      const value = wireValue(unit, entered);
      return value >= 0 && value <= 1 ? value : null;
    }
    case 'fraction': {
      const value = wireValue(unit, entered);
      return value > 0 && value < 1 ? value : null;
    }
  }
}

/**
 * The value on the wire of what the user typed, or none if the text is no expression of a positive value: the
 * `positive` range of `enteredWireValue`. Whether a length may be zero or negative is the kernel's decision; this is
 * what an input passes on.
 *
 * # Preconditions
 * None.
 */
export function positiveWireValue(text: string, unit: ExpressionUnit): number | null {
  return enteredWireValue(text, unit, 'positive');
}
