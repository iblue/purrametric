import type { BasePlaneView, Revived } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import type { Connection } from './app-store';
import { basePlanesOf } from './selectors';

describe('basePlanesOf', () => {
  it('gives the base planes of the handshake once the session is ready', () => {
    const basePlanes: readonly Revived<BasePlaneView>[] = [];
    const connection: Connection = { status: 'ready', build: 'test', basePlanes };
    expect(basePlanesOf(connection)).toBe(basePlanes);
  });

  it('gives none before a session is open', () => {
    const states: readonly Connection[] = [
      { status: 'connecting' },
      { status: 'incompatible', kernelVersion: 0 },
      { status: 'unreachable' },
    ];
    for (const connection of states) {
      expect(basePlanesOf(connection)).toEqual([]);
    }
  });
});
