import type { NameNode } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { heldIds, heldNames, type HeldMode, renamedHeld } from './held';
import { REGION_NAMES } from './held.fixture';
import { addNames, EMPTY_NAMES } from './names';

/** A sketch (1), a region of it (2), a line of it (3), a face created from the line (4) and a name without a node. */
const NODES: NameNode[] = [
  { id: 1, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
  { id: 2, body: { type: 'created', creator: 1, role: 'Region', sources: [] } },
  { id: 3, body: { type: 'numbered', owner: 1, kind: 'Line', number: 1 } },
  { id: 4, body: { type: 'created', creator: 1, role: 'Side', sources: [3] } },
];
const TABLE = addNames(EMPTY_NAMES, NODES);
const MISSING = 99;

const EDITING: HeldMode = {
  kind: 'editFeature',
  spec: {
    type: 'extrude',
    profile: [2],
    extent: { type: 'symmetric', length: 4 },
    flip: false,
    start: { type: 'sketch' },
    draft: null,
    secondDraft: null,
    direction: null,
    result: { type: 'solid', operation: { type: 'newBody' } },
  },
  target: null,
  awaiting: [],
  preview: false,
};

describe('heldNames', () => {
  it('holds the nodes of every held name and of the names they embed, each once', () => {
    const held = heldNames(EDITING, [4, 2], TABLE, REGION_NAMES);
    expect(held.mode).toEqual(EDITING);
    expect(held.selection).toEqual([4, 2]);
    expect(held.nodes.map((node) => node.id).toSorted((a, b) => a - b)).toEqual([1, 2, 3, 4]);
  });

  it('leaves out of the selection a name the table does not hold', () => {
    const held = heldNames({ kind: 'model' }, [MISSING, 3], TABLE, REGION_NAMES);
    expect(held.selection).toEqual([3]);
    expect(held.nodes.map((node) => node.id).toSorted((a, b) => a - b)).toEqual([1, 3]);
  });

  it('holds the model when the mode names what the table does not hold', () => {
    const held = heldNames({ kind: 'sketch', feature: MISSING }, [3], TABLE, REGION_NAMES);
    expect(held.mode).toEqual({ kind: 'model' });
    expect(held.nodes.map((node) => node.id).toSorted((a, b) => a - b)).toEqual([1, 3]);
  });
});

describe('heldIds', () => {
  it('lists the names of the mode, then of the selection, each once', () => {
    const held = heldNames({ ...EDITING, target: 1 }, [3, 2], TABLE, REGION_NAMES);
    expect(heldIds(held, REGION_NAMES)).toEqual([1, 2, 3]);
  });
});

describe('the objects picked for a draft', () => {
  const picks = [{ type: 'origin' }, { type: 'on', reference: 4 }, { type: 'base', plane: 'Top' }] as const;

  it('are held with their nodes and renamed with the parameters', () => {
    const held = heldNames({ ...EDITING, picks }, [], TABLE, REGION_NAMES);
    expect(heldIds(held, REGION_NAMES)).toEqual([2, 4]);
    expect(held.nodes.map((node) => node.id).toSorted((a, b) => a - b)).toEqual([1, 2, 3, 4]);
    expect(renamedHeld(held, (name) => name + 10, REGION_NAMES).mode).toMatchObject({
      spec: { profile: [12] },
      picks: [{ type: 'origin' }, { type: 'on', reference: 14 }, { type: 'base', plane: 'Top' }],
    });
  });

  it('make the page the model where one is not known any more', () => {
    const lost = [{ type: 'on', reference: MISSING }] as const;
    expect(heldNames({ ...EDITING, picks: lost }, [], TABLE, REGION_NAMES).mode).toEqual({ kind: 'model' });
  });
});

describe('renamedHeld', () => {
  it('replaces every name of the mode, the draft and the selection', () => {
    const held = heldNames({ ...EDITING, target: 1 }, [3], TABLE, REGION_NAMES);
    const renamed = renamedHeld(held, (id) => id + 10, REGION_NAMES);
    expect(renamed.mode).toMatchObject({ kind: 'editFeature', target: 11, spec: { profile: [12] }, preview: false });
    expect(renamed.selection).toEqual([13]);
    expect(
      renamedHeld(heldNames({ kind: 'sketch', feature: 1 }, [], TABLE, REGION_NAMES), (id) => id + 10, REGION_NAMES)
        .mode,
    ).toEqual({
      kind: 'sketch',
      feature: 11,
    });
  });
});
