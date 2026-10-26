import { describe, expect, it } from 'vitest';

import { shownPath } from './DebugPanel';
import { nameKeys } from './name-keys';

describe('nameKeys', () => {
  it('keys rows by their names, and a name that occurs again by how often it occurred before', () => {
    expect(nameKeys(['p', 'Registers', 'p', 'Registers', 'p'])).toEqual([
      'p#0',
      'Registers#0',
      'p#1',
      'Registers#1',
      'p#2',
    ]);
    expect(nameKeys([])).toEqual([]);
  });
});

describe('shownPath', () => {
  it('shows a path inside the kernel relative to it, and any other as it is', () => {
    expect(shownPath('/kernel/crates/a.rs', '/kernel')).toBe('crates/a.rs');
    expect(shownPath('/kernels/a.rs', '/kernel')).toBe('/kernels/a.rs');
    expect(shownPath('/kernel/crates/a.rs', null)).toBe('/kernel/crates/a.rs');
  });
});
