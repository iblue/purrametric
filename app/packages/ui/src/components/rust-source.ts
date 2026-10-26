// The kernel's Rust source as the source panel shows it: parsed once per file, its lines split into highlighted pieces,
// and the variable under the pointer as an expression the debugger evaluates. Parsing is syntax only; what a name means
// comes from the debugger.
import type { SyntaxNode, Tree } from '@lezer/common';
import { highlightCode, tagHighlighter, tags } from '@lezer/highlight';
import { parser } from '@lezer/rust';

/** A piece of a line: its text, where it starts in the file, and the classes of its highlighting (empty for none). */
export interface Segment {
  readonly text: string;
  /** Offset of its first character in the file. */
  readonly from: number;
  /** The `tok-*` class of its kind (see [`HIGHLIGHTER`]), e.g. `tok-keyword`, or empty for plain text. */
  readonly classes: string;
}

/**
 * The kinds of tokens the source panel colours, as classes of the style. A token takes the class of its most specific
 * tag that has one, so the name of a function called or defined is `tok-function`, though it is a variable or property.
 */
const HIGHLIGHTER = tagHighlighter([
  { tag: tags.comment, class: 'tok-comment' },
  {
    tag: [
      tags.function(tags.variableName),
      tags.function(tags.definition(tags.variableName)),
      tags.function(tags.propertyName),
    ],
    class: 'tok-function',
  },
  { tag: tags.keyword, class: 'tok-keyword' },
  { tag: [tags.string, tags.special(tags.string), tags.escape], class: 'tok-string' },
  { tag: [tags.number, tags.bool, tags.atom, tags.literal], class: 'tok-constant' },
  { tag: [tags.typeName, tags.className, tags.namespace], class: 'tok-type' },
  { tag: tags.macroName, class: 'tok-macro' },
  { tag: tags.meta, class: 'tok-meta' },
  { tag: tags.propertyName, class: 'tok-property' },
  { tag: tags.definition(tags.variableName), class: 'tok-definition' },
]);

/**
 * Parses a Rust source. A source with syntax errors still parses, with error nodes where it breaks.
 *
 * # Cost
 * Linear in the length of the source.
 */
export function parseRust(text: string): Tree {
  return parser.parse(text);
}

/**
 * The lines of a source, each as its highlighted pieces, without the empty line after a final line break. A token
 * across lines (a block comment, a string) is split at the line breaks.
 *
 * # Preconditions
 * `tree` is the parse of `text`.
 */
export function highlightedLines(text: string, tree: Tree): readonly (readonly Segment[])[] {
  const lines: Segment[][] = [[]];
  let offset = 0;
  highlightCode(
    text,
    tree,
    HIGHLIGHTER,
    (piece, classes) => {
      lines.at(-1)?.push({ text: piece, from: offset, classes });
      offset += piece.length;
    },
    () => {
      lines.push([]);
      // The line break itself.
      offset += 1;
    },
  );
  return lines.length > 1 && lines.at(-1)?.length === 0 ? lines.slice(0, -1) : lines;
}

/** A variable under the pointer: the expression the debugger evaluates, and its name if it is no member. */
export interface HoverTarget {
  /** The expression in the source, without spaces, e.g. `body` or `self.curve.start`. */
  readonly expression: string;
  /** The name of the variable, or none for a member, whose declaration the debugger does not know. */
  readonly name: string | null;
}

/** The nodes of names that can name a variable: in an expression, a pattern, or `self`. */
const NAMES = new Set(['Identifier', 'BoundIdentifier', 'self']);

/** The nodes in which a name is part of a path or a macro, not a variable, e.g. `bar` in `Foo::bar`. */
const NOT_VARIABLES = new Set(['ScopedIdentifier', 'ScopedTypeIdentifier', 'MacroInvocation']);

/**
 * The token trees of a macro's arguments, e.g. of `println!`: the parser keeps their tokens without the expressions
 * they form, so a name after a `.` there is a field whose chain is unknown.
 */
const TOKEN_TREES = new Set(['ParenthesizedTokens', 'BracketedTokens', 'BracedTokens']);

/** Whether a node is a chain of fields on a variable, e.g. `self.curve.start`, without calls or indexing. */
function isFieldChain(node: SyntaxNode): boolean {
  if (NAMES.has(node.name)) {
    return true;
  }
  return node.name === 'FieldExpression' && node.firstChild !== null && isFieldChain(node.firstChild);
}

/**
 * The variable or member under an offset of a source: a name of a variable, or a field of one (the chain of fields up
 * to it), but not a method called, a path, a type or a macro.
 *
 * # Preconditions
 * `tree` is the parse of `text`.
 */
export function hoverTarget(tree: Tree, text: string, offset: number): HoverTarget | null {
  const node = tree.resolveInner(offset, 1);
  const parent = node.parent;
  if (NAMES.has(node.name)) {
    if (parent !== null && NOT_VARIABLES.has(parent.name)) {
      return null;
    }
    if (parent !== null && TOKEN_TREES.has(parent.name) && text.slice(0, node.from).trimEnd().endsWith('.')) {
      return null;
    }
    const name = text.slice(node.from, node.to);
    return { expression: name, name };
  }
  if (node.name !== 'FieldIdentifier' || parent?.name !== 'FieldExpression' || !isFieldChain(parent)) {
    return null;
  }
  const call = parent.parent;
  if (call?.name === 'CallExpression' && call.firstChild?.from === parent.from && call.firstChild.to === parent.to) {
    return null;
  }
  return { expression: text.slice(parent.from, parent.to).replaceAll(/\s+/g, ''), name: null };
}
