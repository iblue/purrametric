import { PROTOCOL_VERSION } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import type { Preferences, ViewMemory } from './ui-store';
import { keepView, recallView, VIEW_MEMORY_KEY } from './view-memory';

/** A storage in memory. */
function storage(): Preferences & { readonly items: Map<string, string> } {
  const items = new Map<string, string>();
  return {
    items,
    read: (key) => items.get(key) ?? null,
    write: (key, value) => {
      items.set(key, value);
      return true;
    },
  };
}

const VIEW: ViewMemory = {
  camera: { orientation: [0, 0, 0.6, 0.8], target: [1, 2, 3], height: 40 },
  basePlanesShown: false,
  originShown: true,
  displayStyle: 'wireframe',
  commandTab: 'debug',
  featureTab: 'features',
  debugColumn: 'tests',
  evaluateTool: 'xray',
  activeField: 'regions',
  held: {
    mode: { kind: 'sketch', feature: 4 },
    selection: [5],
    nodes: [
      { id: 4, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
      { id: 5, body: { type: 'numbered', owner: 4, kind: 'Line', number: 2 } },
    ],
  },
};

describe('view memory', () => {
  it('keeps the view and recalls it as it was', () => {
    const kept = storage();
    keepView(kept, VIEW);
    expect(recallView(kept)).toEqual(VIEW);
    expect(recallView(storage())).toBeNull();
    expect(recallView(null)).toBeNull();
  });

  it('recalls every display style', () => {
    const kept = storage();
    for (const displayStyle of ['shadedWithEdges', 'shadedWithEdgesAndTriangles', 'shaded', 'wireframe'] as const) {
      keepView(kept, { ...VIEW, displayStyle });
      expect(recallView(kept)?.displayStyle).toBe(displayStyle);
    }
  });

  it('recalls the tab in front and the tab of features the user worked on', () => {
    const kept = storage();
    for (const commandTab of ['features', 'surfaces', 'sketch', 'evaluate', 'assembly', 'debug'] as const) {
      for (const featureTab of ['features', 'surfaces'] as const) {
        keepView(kept, { ...VIEW, commandTab, featureTab });
        expect(recallView(kept)).toMatchObject({ commandTab, featureTab });
      }
    }
  });

  it('recalls nothing of what is no view', () => {
    const kept = storage();
    for (const broken of [
      'not json',
      '{}',
      JSON.stringify({ protocol: PROTOCOL_VERSION, view: { ...VIEW, commandTab: 'other' } }),
      JSON.stringify({ protocol: PROTOCOL_VERSION, view: { ...VIEW, featureTab: 'sketch' } }),
      JSON.stringify({ protocol: PROTOCOL_VERSION, view: { ...VIEW, displayStyle: 'hiddenLine' } }),
      JSON.stringify({
        protocol: PROTOCOL_VERSION,
        view: { ...VIEW, camera: { orientation: [0, 0, 1], target: [0, 0, 0], height: 1 } },
      }),
      JSON.stringify({ protocol: PROTOCOL_VERSION + 1, view: VIEW }),
      JSON.stringify({ protocol: PROTOCOL_VERSION, view: { ...VIEW, held: { mode: { kind: 'other' } } } }),
    ]) {
      kept.items.set(VIEW_MEMORY_KEY, broken);
      expect(recallView(kept)).toBeNull();
    }
  });

  it('keeps nothing and recalls nothing from a storage that refuses', () => {
    const refusing: Preferences = { read: () => null, write: () => false };
    keepView(refusing, VIEW);
    expect(recallView(refusing)).toBeNull();
  });
});
