import { describe, expect, it } from 'vitest';

import { holdsBytes } from './debug-text';

describe('holdsBytes', () => {
  it('takes sequences of u8 as gdb names them, also behind references and pointers', () => {
    for (const type of [
      'alloc::vec::Vec<u8, alloc::alloc::Global>',
      '&[u8]',
      '&mut [u8]',
      '[u8; 4]',
      '*mut alloc::vec::Vec<u8, alloc::alloc::Global>',
      '&alloc::collections::vec_deque::VecDeque<u8, alloc::alloc::Global>',
      'alloc::boxed::Box<[u8], alloc::alloc::Global>',
    ]) {
      expect({ type, bytes: holdsBytes(type) }).toEqual({ type, bytes: true });
    }
  });

  it('refuses other elements, strings and single bytes', () => {
    for (const type of [
      'alloc::vec::Vec<u32, alloc::alloc::Global>',
      '&[u16]',
      'alloc::vec::Vec<alloc::vec::Vec<u8, alloc::alloc::Global>, alloc::alloc::Global>',
      'alloc::string::String',
      'u8',
      '&[i8]',
    ]) {
      expect({ type, bytes: holdsBytes(type) }).toEqual({ type, bytes: false });
    }
  });
});
