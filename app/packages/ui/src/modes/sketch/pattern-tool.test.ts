import { named } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { SELECT_TOOL } from './editing-tools';
import { changedPattern, existingPattern, newPattern, type PatternDraft, withDirection } from './pattern-draft';
import { isPatternTool, openingPattern, patternOnPage, patternTool } from './pattern-tool';
import { lookupSketch } from './sketch-model';
import { LINE_1, PATTERN, PATTERN_SKETCH, TEST_LOOKUP, TEST_SKETCH, TOOL_CONTEXT } from './sketch.fixture';
import type { SketchHit } from './snap';
import { instantiate, type ToolContext, type ToolEffect, type ToolEvent, type ToolInput } from './tools';

/** The circle of the test sketch. */
const CIRCLE = 6;

const LINEAR = patternTool('linear');

const PATTERN_LOOKUP = lookupSketch(PATTERN_SKETCH);

/** The pointer pressed on a hit, or on the marker of an instance. */
function press(hit: SketchHit | null, instance: ToolInput['instance'] = null): ToolEvent {
  return {
    type: 'down',
    input: { snap: null, position: [1, 2, 0], hit, instance, screen: { x: 0, y: 0 }, toggle: false },
  };
}

function curve(name: number): SketchHit {
  return { kind: 'curve', name, turn: 0, position: [1, 2, 0] };
}

/** The context while the page holds a pattern and one of its fields takes the clicks. */
function open(pattern: PatternDraft, activeField: string | null): ToolContext {
  return { ...TOOL_CONTEXT, pattern, activeField };
}

/** What the tool asks for after an event. */
function effects(event: ToolEvent, context: ToolContext) {
  return LINEAR.handle([], event, context).effects;
}

/** The effects that leave the page with the entity repeated selected. */
const LEFT = [{ type: 'select', names: [CIRCLE], toggle: false }, { type: 'exitTool' }];

const NEW = newPattern('linear', [CIRCLE], TEST_LOOKUP);
const EXISTING = existingPattern(PATTERN.view, PATTERN_LOOKUP);

describe('the tools of the patterns', () => {
  it('begin with what is selected as what is repeated, which the page holds from then on', () => {
    expect(LINEAR.begin?.({ ...TOOL_CONTEXT, selection: [CIRCLE, 13] }).effects).toEqual([
      { type: 'select', names: [], toggle: false },
      { type: 'pattern', draft: NEW, field: 'patternFirst' },
    ]);
    expect(patternTool('circular').begin?.(TOOL_CONTEXT).effects).toEqual([
      { type: 'select', names: [], toggle: false },
      { type: 'pattern', draft: newPattern('circular', [], TEST_LOOKUP), field: 'patternSeeds' },
    ]);
  });

  it('begin with the pattern they were chosen for as it is then, and no field that takes clicks', () => {
    const chosen = { ...TOOL_CONTEXT, editedPattern: PATTERN.name };
    expect(LINEAR.begin?.({ ...chosen, lookup: PATTERN_LOOKUP }).effects.at(-1)).toEqual({
      type: 'pattern',
      draft: EXISTING,
      field: null,
    });
    // It went before the tool began.
    expect(LINEAR.begin?.(chosen).effects).toEqual([{ type: 'exitTool' }]);
  });

  it('pick with the active field and leave what it does not take', () => {
    const [picked] = effects(press(curve(LINE_1)), open(NEW, 'patternSeeds'));
    expect(picked).toMatchObject({ draft: { seeds: [CIRCLE, LINE_1] }, field: 'patternSeeds' });
    const [along] = effects(press(curve(LINE_1)), open(NEW, 'patternFirst'));
    expect(along).toMatchObject({ draft: { seeds: [CIRCLE], layout: { first: { along: { name: LINE_1 } } } } });
    expect(effects(press(curve(CIRCLE)), open(NEW, 'patternFirst'))).toEqual([]);
    expect(effects(press(null), open(NEW, 'patternSeeds'))).toEqual([]);
    expect(effects(press(curve(LINE_1)), open(NEW, null))).toEqual([]);
  });

  it('mean what the active field takes: a line along a direction, any curve to repeat, the origin as a centre', () => {
    const tool = instantiate(LINEAR);
    const meant = (field: string | null) =>
      [LINE_1, CIRCLE, 1].filter((name) => tool.prefers(open(NEW, field))?.(name));
    expect(meant('patternFirst')).toEqual([LINE_1]);
    expect(meant('patternSeeds')).toEqual([LINE_1, CIRCLE]);
    expect(tool.prefers(open(NEW, null))).toBeNull();
    const about = newPattern('circular', [CIRCLE], TEST_LOOKUP);
    expect(instantiate(patternTool('circular')).prefers(open(about, 'patternCenter'))).toBeNull();
  });

  it('skip the instance whose marker is clicked, in front of what lies under it, and bring it back', () => {
    const second = { first: 2, second: 1 };
    const [skipped] = effects(press(curve(LINE_1), second), open(NEW, 'patternSeeds'));
    expect(skipped).toMatchObject({ draft: { seeds: [CIRCLE], skipped: [second] } });
    const [back] = effects(press(null, { first: 3, second: 1 }), open(EXISTING, null));
    expect(back).toMatchObject({ draft: { skipped: [], changed: true } });
  });

  it('make the pattern on Enter and leave once it is made, or on Escape', () => {
    expect(effects({ type: 'enter' }, open(NEW, null))).toMatchObject([
      { type: 'batch', ops: [{ type: 'addPattern' }] },
    ]);
    expect(effects({ type: 'applied', created: [] }, open(NEW, null))).toEqual(LEFT);
    expect(effects({ type: 'escape' }, open(NEW, null))).toEqual(LEFT);
    expect(effects({ type: 'refused' }, open(NEW, null))).toEqual([]);
    expect(effects({ type: 'enter' }, open(newPattern('linear', [], TEST_LOOKUP), null))).toEqual([]);
  });

  it('make no step of the history of a pattern the user left as it was', () => {
    const context = { ...open(EXISTING, null), lookup: PATTERN_LOOKUP };
    expect(effects({ type: 'enter' }, context)).toEqual(LEFT);
    const more = withDirection(EXISTING, 'first', { count: 5 });
    expect(effects({ type: 'enter' }, { ...context, pattern: more })).toMatchObject([
      { type: 'batch', ops: [{ type: 'setPattern', pattern: named(PATTERN.name) }] },
    ]);
  });

  it('hold what the page describes ready wherever the pointer is, but for a pattern left as it is', () => {
    const tool = instantiate(LINEAR);
    expect(tool.draft(null, open(NEW, null))).toMatchObject([{ type: 'addPattern' }]);
    expect(tool.draft(null, open(EXISTING, null))).toBeNull();
    expect(tool.draft(null, open(withDirection(EXISTING, 'first', { count: 5 }), null))).toHaveLength(1);
    expect(tool.draft(null, TOOL_CONTEXT)).toBeNull();
    // Chosen, but not begun: the pattern is that of the tool before it.
    expect(instantiate(patternTool('circular')).draft(null, open(NEW, null))).toBeNull();
  });
});

describe('openingPattern', () => {
  it('chooses the tool of the kind of a pattern of the sketch for it', () => {
    expect(openingPattern(PATTERN.name, PATTERN_SKETCH)).toEqual({
      sketchTool: 'linearPattern',
      editedPattern: PATTERN.name,
      dimension: null,
    });
    const layout = { type: 'circularAboutLine', axis: LINE_1, count: 3, turn: null } as const;
    const aboutLine = { ...PATTERN_SKETCH, patterns: [{ ...PATTERN.view, layout }] };
    expect(openingPattern(PATTERN.name, aboutLine)?.sketchTool).toBe('circularPattern');
    const path = { type: 'alongCurve', path: LINE_1, count: 3, spacing: { type: 'even' } } as const;
    const curved = { ...PATTERN.view, layout: { ...path, reverse: false, turned: true } };
    expect(openingPattern(PATTERN.name, { patterns: [curved] })?.sketchTool).toBe('curvePattern');
    expect(openingPattern(PATTERN.name, TEST_SKETCH)).toBeNull();
  });
});

describe('patternOnPage', () => {
  it('is the pattern the tool that is chosen holds, not one a tool before it still takes clicks for', () => {
    expect(patternOnPage({ sketchTool: 'linearPattern', sketchPattern: NEW })).toBe(NEW);
    expect(patternOnPage({ sketchTool: 'line', sketchPattern: NEW })).toBeNull();
    expect(patternOnPage({ sketchTool: 'circularPattern', sketchPattern: NEW })).toBeNull();
    expect(patternOnPage({ sketchTool: 'linearPattern', sketchPattern: null })).toBeNull();
    const tools = ['linearPattern', 'circularPattern', 'curvePattern', 'mirror'] as const;
    expect(tools.map(isPatternTool)).toEqual([true, true, true, false]);
  });
});

/** A double click on an entity. */
function twice(name: number): ToolEvent {
  const input: ToolInput = {
    snap: null,
    position: [1, 2, 0],
    hit: curve(name),
    screen: { x: 0, y: 0 },
    toggle: false,
  };
  return { type: 'doubleClick', input };
}

describe('a double click with the select tool', () => {
  it('on an instance or the step opens the page of the pattern, on what it repeats nothing', () => {
    const [instance] = PATTERN.instances;
    const context = { ...TOOL_CONTEXT, lookup: PATTERN_LOOKUP };
    const tool = instantiate(SELECT_TOOL);
    for (const name of [instance.entity, PATTERN.step]) {
      expect(tool.handle(twice(name), context)).toEqual([{ type: 'editPattern', pattern: PATTERN.name }]);
    }
    expect(tool.handle(twice(CIRCLE), context)).toEqual([]);
  });
});

/** A tool of a pattern on its page: what the page holds goes on with every effect, as the controller carries it out. */
function onPage(kind: 'linear' | 'circular' | 'curve', draft: PatternDraft, activeField: string) {
  const tool = instantiate(patternTool(kind));
  let held = draft;
  const carryOut = (asked: readonly ToolEffect[]) => {
    for (const effect of asked) {
      if (effect.type === 'pattern') {
        held = effect.draft;
      }
    }
  };
  return {
    tool,
    held: () => held,
    press: (hit: SketchHit | null, instance: ToolInput['instance'] = null) => {
      carryOut(tool.handle(press(hit, instance), open(held, activeField)));
    },
    /** A change on the page itself. */
    change: (edit: (draft: PatternDraft) => PatternDraft) => {
      held = edit(held);
    },
    undo: () => {
      carryOut(tool.goBack(open(held, activeField)));
    },
  };
}

describe('an undo on the page of a pattern', () => {
  it('takes back the entities clicked one by one, and leaves what was changed on the page since', () => {
    const page = onPage('linear', newPattern('linear', [], TEST_LOOKUP), 'patternSeeds');
    expect(page.tool.canGoBack()).toBe(false);
    page.press(curve(CIRCLE));
    page.press(curve(LINE_1));
    page.change((draft) => withDirection(draft, 'first', { size: 25 }));
    page.undo();
    expect(page.held()).toMatchObject({ seeds: [CIRCLE], layout: { first: { size: 25 } } });
    // A click that took one out puts it back.
    page.press(curve(CIRCLE));
    expect(page.held().seeds).toEqual([]);
    page.undo();
    expect(page.held().seeds).toEqual([CIRCLE]);
    page.undo();
    expect(page.held().seeds).toEqual([]);
    expect(page.tool.canGoBack()).toBe(false);
  });

  it('does not bring back what was taken out on the page since', () => {
    const page = onPage('linear', NEW, 'patternSeeds');
    page.press(curve(LINE_1));
    page.change((draft) => changedPattern(draft, { seeds: [] }));
    page.undo();
    expect(page.held().seeds).toEqual([]);
  });

  it('brings back the line a direction ran along, the centre, and an instance that was skipped', () => {
    const along = onPage('linear', NEW, 'patternFirst');
    along.press(curve(LINE_1));
    expect(along.held().layout).toMatchObject({ first: { along: { name: LINE_1 } } });
    along.press(null, { first: 2, second: 1 });
    along.undo();
    expect(along.held().skipped).toEqual([]);
    along.undo();
    expect(along.held().layout).toEqual(NEW.layout);
    const about = newPattern('circular', [LINE_1], TEST_LOOKUP);
    const center = onPage('circular', about, 'patternCenter');
    center.press(curve(CIRCLE));
    expect(center.held().layout).not.toEqual(about.layout);
    center.undo();
    expect(center.held().layout).toEqual(about.layout);
    const over = newPattern('curve', [CIRCLE], TEST_LOOKUP);
    const path = onPage('curve', over, 'patternPath');
    path.press(curve(LINE_1));
    expect(path.held().layout).toMatchObject({ path: { name: LINE_1 } });
    path.undo();
    expect(path.held().layout).toEqual(over.layout);
  });

  it('forgets a click on what the sketch no longer holds, and all on a pattern that is read again', () => {
    const { tool, press: click } = onPage('linear', newPattern('linear', [], TEST_LOOKUP), 'patternSeeds');
    click(curve(CIRCLE));
    tool.revise(lookupSketch({ ...TEST_SKETCH, entities: [] }));
    expect(tool.goBack(open(newPattern('linear', [], TEST_LOOKUP), 'patternSeeds'))).toMatchObject([
      { type: 'pattern', draft: { seeds: [] } },
    ]);
    const existing = onPage('linear', EXISTING, 'patternSeeds');
    existing.press(curve(LINE_1));
    existing.tool.revise(PATTERN_LOOKUP);
    expect(existing.tool.canGoBack()).toBe(false);
  });
});
