import { describe, expect, it } from 'vitest';

import { highlightedLines, hoverTarget, parseRust } from './rust-source';

/** The hover target at the first occurrence of `word` in `text`, after `skip` earlier ones. */
function targetAt(text: string, word: string, skip = 0) {
  let offset = text.indexOf(word);
  for (let i = 0; i < skip; i += 1) {
    offset = text.indexOf(word, offset + 1);
  }
  return hoverTarget(parseRust(text), text, offset);
}

describe('highlightedLines', () => {
  const text = 'fn f(a: u32) -> Point {\n    /* a\n b */ let s = "x"; // c\n}\n';
  const lines = highlightedLines(text, parseRust(text));

  it('splits the source into its lines, without the empty line after the final break, and keeps every character', () => {
    expect(lines).toHaveLength(4);
    expect(lines.map((line) => line.map((s) => s.text).join('')).join('\n')).toBe(text.slice(0, -1));
  });

  it('gives every piece its offset in the file', () => {
    for (const piece of lines.flat()) {
      expect(text.slice(piece.from, piece.from + piece.text.length)).toBe(piece.text);
    }
  });

  it('colours keywords, types, functions, strings and comments, a block comment on each of its lines', () => {
    const classOf = (word: string) => lines.flat().find((s) => s.text === word)?.classes;
    expect(classOf('fn')).toBe('tok-keyword');
    expect(classOf('u32')).toBe('tok-type');
    expect(classOf('f')).toBe('tok-function');
    expect(classOf('"x"')).toBe('tok-string');
    expect(classOf('// c')).toBe('tok-comment');
    expect(lines[1]?.at(-1)).toMatchObject({ text: '/* a', classes: 'tok-comment' });
    expect(lines[2]?.[0]).toMatchObject({ text: ' b */', classes: 'tok-comment' });
  });

  it('has one empty line for an empty source', () => {
    expect(highlightedLines('', parseRust(''))).toEqual([[]]);
  });
});

describe('hoverTarget', () => {
  const text =
    'fn f(&self, a: u32) { let x = self.curve.start; x.y.z(a); Foo::bar(x); let w = x . y; println!("{}", x.v); }';

  it('takes a variable by its name, in a pattern, an expression, or self', () => {
    expect(targetAt(text, 'a:')).toEqual({ expression: 'a', name: 'a' });
    expect(targetAt(text, 'x =')).toEqual({ expression: 'x', name: 'x' });
    expect(targetAt(text, 'self', 1)).toEqual({ expression: 'self', name: 'self' });
  });

  it('takes a field as the chain of fields up to it, without spaces and without a name', () => {
    expect(targetAt(text, 'curve')).toEqual({ expression: 'self.curve', name: null });
    expect(targetAt(text, 'start')).toEqual({ expression: 'self.curve.start', name: null });
    expect(targetAt(text, 'y;')).toEqual({ expression: 'x.y', name: null });
  });

  it('takes a variable among the arguments of a macro, but not a field of one there', () => {
    expect(targetAt(text, 'x.v')).toEqual({ expression: 'x', name: 'x' });
    expect(targetAt(text, 'v)')).toBeNull();
  });

  it('takes no method called, no part of a path, no macro, no type and no keyword', () => {
    expect(targetAt(text, 'z(')).toBeNull();
    expect(targetAt(text, 'bar')).toBeNull();
    expect(targetAt(text, 'Foo')).toBeNull();
    expect(targetAt(text, 'println')).toBeNull();
    expect(targetAt(text, 'u32')).toBeNull();
    expect(targetAt(text, 'let')).toBeNull();
  });
});
