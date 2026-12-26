import { describe, expect, it } from 'vitest';

import { MIRROR_TOOL, mirrorPicks } from './mirror-tool';
import { LINE_1, MODEL, MODEL_LOOKUP, SURFACE_LOOKUP, TEST_LOOKUP, TOOL_CONTEXT } from './sketch.fixture';
import type { SketchHit, Snap } from './snap';
import { instantiate, NO_PREVIEW, type ToolContext, type ToolEvent } from './tools';

/** The second line and the circle of the test sketch. */
const LINE_2 = 4;
const CIRCLE = 6;

/** A position beside everything, where a click lies in these tests: only what is hit counts. */
const ANYWHERE: Snap = {
  position: [1, 2, 0],
  target: { kind: 'free' },
  inference: null,
  alignments: [],
  paths: [],
  guideOrigins: [],
};

/** The pointer pressed or moved on a hit. */
function on(type: 'down' | 'move', hit: SketchHit | null): ToolEvent {
  return {
    type,
    input: { snap: ANYWHERE, position: ANYWHERE.position, hit, screen: { x: 0, y: 0 }, toggle: false },
  };
}

function curve(name: number, turn = 0): SketchHit {
  return { kind: 'curve', name, turn, position: ANYWHERE.position };
}

/** The tools' context with a selection, after the line was chosen to be picked. */
function selected(...selection: readonly number[]): ToolContext {
  return { ...TOOL_CONTEXT, selection, mirrorPicks: 'line' };
}

/** The operation that mirrors entities at a line of the sketch. */
function mirror(entities: readonly number[], line: number) {
  return {
    type: 'mirror',
    entities: entities.map((name) => ({ type: 'name', name })),
    line: { type: 'name', name: line },
  };
}

describe('mirrorPicks', () => {
  it('follows the choice as long as there is something to mirror', () => {
    expect(mirrorPicks('sources', [LINE_2], TEST_LOOKUP)).toBe('sources');
    expect(mirrorPicks('line', [LINE_2], TEST_LOOKUP)).toBe('line');
    expect(mirrorPicks('line', [], TEST_LOOKUP)).toBe('sources');
    expect(mirrorPicks('line', [1], TEST_LOOKUP)).toBe('sources');
  });
});

/** The effects of a click on an entity to mirror, and of taking it back. */
function toggles(name: number) {
  return [
    { type: 'mirrorPicks', picks: 'sources' },
    { type: 'select', names: [name], toggle: true },
  ];
}

/** What the tool begins with when something is selected. */
function begin(...selection: readonly number[]) {
  return instantiate(MIRROR_TOOL).begin({ ...TOOL_CONTEXT, selection, mirrorPicks: 'sources' });
}

describe('MIRROR_TOOL', () => {
  it('begins with the line if something to mirror is selected, and else with the entities', () => {
    expect(begin(LINE_2)).toEqual([{ type: 'mirrorPicks', picks: 'line' }]);
    expect(begin()).toEqual([{ type: 'mirrorPicks', picks: 'sources' }]);
    expect(begin(1)).toEqual([{ type: 'mirrorPicks', picks: 'sources' }]);
  });

  it('forgets the line under the pointer after an undo, and asks for entities if it took them away', () => {
    const tool = instantiate(MIRROR_TOOL);
    tool.handle(on('move', curve(LINE_1)), selected(CIRCLE));
    tool.revise(TEST_LOOKUP);
    expect(tool.draft(ANYWHERE, selected(CIRCLE))).toBeNull();
    // Nothing is selected any more: a click on a line picks it as an entity.
    expect(tool.handle(on('down', curve(LINE_1)), selected())).toEqual(toggles(LINE_1));
  });

  it('previews over a line and mirrors the selection there with a click', () => {
    const tool = instantiate(MIRROR_TOOL);
    const context = selected(CIRCLE, LINE_2);
    expect(tool.handle(on('move', curve(LINE_1)), context)).toEqual([]);
    expect(tool.draft(ANYWHERE, context)).toEqual([mirror([CIRCLE, LINE_2], LINE_1)]);
    expect(tool.preview(ANYWHERE)).toEqual({ ...NO_PREVIEW, picked: [LINE_1] });
    expect(tool.handle(on('down', curve(LINE_1)), context)).toEqual([
      { type: 'batch', ops: [mirror([CIRCLE, LINE_2], LINE_1)] },
    ]);
  });

  it('mirrors at the copy of a line on another turn and at a straight edge of the model', () => {
    const turned = instantiate(MIRROR_TOOL).handle(on('down', curve(LINE_1, 1)), {
      ...selected(CIRCLE),
      lookup: SURFACE_LOOKUP,
    });
    const line = { type: 'onTurn', of: { type: 'name', name: LINE_1 }, turn: 1 };
    expect(turned).toEqual([{ type: 'batch', ops: [{ ...mirror([CIRCLE], LINE_1), line }] }]);
    const edge = instantiate(MIRROR_TOOL).handle(on('down', curve(MODEL.line)), {
      ...selected(CIRCLE),
      lookup: MODEL_LOOKUP,
    });
    expect(edge).toEqual([{ type: 'batch', ops: [mirror([CIRCLE], MODEL.line)] }]);
  });

  it('takes no other curve, no point and nothing for the line', () => {
    const tool = instantiate(MIRROR_TOOL);
    const context = { ...selected(LINE_2), lookup: MODEL_LOOKUP };
    for (const hit of [curve(CIRCLE), curve(MODEL.circle), { kind: 'point', name: 1, turn: 0 } as const, null]) {
      expect(tool.handle(on('down', hit), context)).toEqual([]);
      expect(tool.draft(ANYWHERE, context)).toBeNull();
      expect(tool.preview(ANYWHERE)).toEqual(NO_PREVIEW);
    }
  });

  it('means what it picks: lines once the line is asked for, before every curve', () => {
    const tool = instantiate(MIRROR_TOOL);
    const context = { ...selected(LINE_2), lookup: MODEL_LOOKUP };
    const names = [LINE_1, CIRCLE, MODEL.line, MODEL.circle, MODEL.face, 1];
    expect(names.filter((name) => tool.prefers(context)?.(name))).toEqual([LINE_1, MODEL.line]);
    const sources = { ...context, mirrorPicks: 'sources' } as const;
    expect(names.filter((name) => tool.prefers(sources)?.(name))).toEqual([LINE_1, CIRCLE, MODEL.line, MODEL.circle]);
  });

  it('adds the entities clicked to the selection until enter goes on to the line', () => {
    const tool = instantiate(MIRROR_TOOL);
    expect(tool.handle(on('down', curve(LINE_2)), selected())).toEqual(toggles(LINE_2));
    // A line is an entity to mirror now, not the line to mirror at.
    const picking = { ...selected(LINE_2), mirrorPicks: 'sources' } as const;
    tool.handle(on('move', curve(LINE_1)), picking);
    expect(tool.draft(ANYWHERE, picking)).toBeNull();
    expect(tool.handle(on('down', curve(LINE_1)), picking)).toEqual(toggles(LINE_1));
    expect(tool.handle({ type: 'enter' }, picking)).toEqual([{ type: 'mirrorPicks', picks: 'line' }]);
    expect(tool.handle(on('down', { kind: 'point', name: 1, turn: 0 }), picking)).toEqual([]);
  });

  it('takes back the entities clicked one by one, the last one first', () => {
    const tool = instantiate(MIRROR_TOOL);
    const picking = (...selection: readonly number[]) =>
      ({ ...selected(...selection), mirrorPicks: 'sources' }) as const;
    expect(tool.canGoBack()).toBe(false);
    tool.handle(on('down', curve(LINE_2)), picking());
    tool.handle(on('down', curve(CIRCLE)), picking(LINE_2));
    // A click takes the line out again; a point is nothing to mirror, and no click to take back.
    tool.handle(on('down', curve(LINE_2)), picking(LINE_2, CIRCLE));
    tool.handle(on('down', { kind: 'point', name: 1, turn: 0 }), picking(CIRCLE));
    expect(tool.goBack(picking(CIRCLE))).toEqual(toggles(LINE_2));
    // On the way to the line as well, which then asks for the entities again.
    expect(tool.goBack(selected(LINE_2, CIRCLE))).toEqual(toggles(CIRCLE));
    expect(tool.canGoBack()).toBe(true);
    // Taken out on the page in the meantime: it does not come back.
    expect(tool.goBack(picking())).toEqual([]);
    expect(tool.canGoBack()).toBe(false);
  });

  it('forgets the clicks on what the sketch no longer holds', () => {
    const tool = instantiate(MIRROR_TOOL);
    tool.handle(on('down', curve(CIRCLE)), selected());
    tool.revise(TEST_LOOKUP);
    expect(tool.canGoBack()).toBe(true);
    tool.revise({ ...TEST_LOOKUP, entity: () => null });
    expect(tool.canGoBack()).toBe(false);
  });

  it('goes back from the line to the entities on escape, then leaves', () => {
    const tool = instantiate(MIRROR_TOOL);
    expect(tool.handle({ type: 'escape' }, selected(LINE_2))).toEqual([{ type: 'mirrorPicks', picks: 'sources' }]);
    expect(tool.handle({ type: 'escape' }, { ...selected(LINE_2), mirrorPicks: 'sources' })).toEqual([
      { type: 'exitTool' },
    ]);
    expect(tool.handle({ type: 'escape' }, selected())).toEqual([{ type: 'exitTool' }]);
  });

  it('selects the images and leaves once they are made', () => {
    const tool = instantiate(MIRROR_TOOL);
    // The circle stands for the image; a point and a constraint were made with it.
    const applied = { type: 'applied', created: [[CIRCLE, 7, 13]] } as const;
    expect(tool.handle(applied, selected(LINE_2))).toEqual([
      { type: 'select', names: [CIRCLE], toggle: false },
      { type: 'exitTool' },
    ]);
  });

  it('leaves the selection where only relations were missing, and stays with a refusal', () => {
    expect(instantiate(MIRROR_TOOL).handle({ type: 'applied', created: [[13]] }, selected(LINE_2))).toEqual([
      { type: 'exitTool' },
    ]);
    const tool = instantiate(MIRROR_TOOL);
    expect(tool.handle({ type: 'refused' }, selected(LINE_2))).toEqual([]);
    expect(tool.handle(on('down', curve(LINE_1)), selected(LINE_2))).toHaveLength(1);
  });
});
