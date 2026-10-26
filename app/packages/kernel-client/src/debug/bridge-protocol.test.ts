import { describe, expect, it } from 'vitest';

import { bytesTextIn, declarationIn, isRecord } from './bridge-protocol';

describe('declarationIn', () => {
  it('reads the declaration the gdb command prints, with its line break', () => {
    expect(declarationIn('{"path": "/kernel/main.rs", "line": 121}\n')).toEqual({ path: '/kernel/main.rs', line: 121 });
  });

  it('reads none where gdb knows none, and from an answer that is no declaration', () => {
    expect(declarationIn('null\n')).toBeNull();
    expect(declarationIn('Undefined command: "pm-declaration".')).toBeNull();
    expect(declarationIn('{"path": "/kernel/main.rs"}')).toBeNull();
  });
});

describe('bytesTextIn', () => {
  it('reads the text and whether it was cut', () => {
    expect(bytesTextIn('{"text": "hallo\\nwelt \\u00e4", "truncated": true}\n')).toEqual({
      text: 'hallo\nwelt ä',
      truncated: true,
    });
  });

  it('reads none from an answer that is no text', () => {
    expect(bytesTextIn('{"text": "a"}')).toBeNull();
    expect(bytesTextIn('')).toBeNull();
  });
});

describe('isRecord', () => {
  it('takes objects and arrays, but not null or other values', () => {
    expect(isRecord({ a: 1 })).toBe(true);
    expect(isRecord([])).toBe(true);
    expect(isRecord(null)).toBe(false);
    expect(isRecord('a')).toBe(false);
  });
});
