import type { NameId } from '@purrametric/protocol';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import type { PointerInput } from './controller';
import { combinedHandles, type HandlesController } from './handles';

/** A controller of handles that takes what `takes` says and records what it was asked. */
function recording(takes: { move: boolean; down: boolean }, dragging = false, hovered: NameId | null = null) {
  const calls: string[] = [];
  const controller: HandlesController = {
    pointerDown: () => {
      calls.push('down');
      return takes.down;
    },
    pointerMove: () => {
      calls.push('move');
      return takes.move;
    },
    pointerUp: () => {
      calls.push('up');
      return dragging;
    },
    pointerLeave: () => {
      calls.push('leave');
    },
    wheel: () => false,
    paint: () => {
      calls.push('paint');
    },
    dragging: () => dragging,
    hoveredObject: () => hovered,
    dispose: () => {
      calls.push('dispose');
    },
  };
  return { controller, calls };
}

const INPUT: PointerInput = {
  screen: { x: 0, y: 0 },
  button: 0,
  toggle: false,
  suppressSnap: false,
  behind: false,
  fine: false,
};

describe('combinedHandles', () => {
  it('gives a move to the first that takes it, and the ones after it forget what they hovered', () => {
    const first = recording({ move: false, down: false });
    const second = recording({ move: true, down: false });
    const third = recording({ move: true, down: false });
    const handles = combinedHandles([first.controller, second.controller, third.controller]);
    expect(handles.pointerMove(INPUT)).toBe(true);
    expect([first.calls, second.calls, third.calls]).toEqual([['move'], ['move'], ['leave']]);
  });

  it('gives every move to the one that drags', () => {
    const first = recording({ move: true, down: false });
    const dragging = recording({ move: true, down: false }, true);
    const handles = combinedHandles([first.controller, dragging.controller]);
    expect(handles.pointerMove(INPUT)).toBe(true);
    expect(handles.dragging()).toBe(true);
    expect([first.calls, dragging.calls]).toEqual([[], ['move']]);
  });

  it('gives a press to the first that takes it, and paints, ends and disposes every one', () => {
    const first = recording({ move: false, down: true });
    const second = recording({ move: false, down: true });
    const handles = combinedHandles([first.controller, second.controller]);
    expect(handles.pointerDown(INPUT)).toBe(true);
    expect(handles.pointerUp()).toBe(false);
    handles.paint({ context: silentContext(), project: () => null, pixel: 1, occluded: () => false, theme: 'light' });
    handles.pointerLeave();
    handles.dispose();
    expect(first.calls).toEqual(['down', 'up', 'paint', 'leave', 'dispose']);
    expect(second.calls).toEqual(['up', 'paint', 'leave', 'dispose']);
  });

  it('stands for the object of the first whose handle under the pointer stands for one', () => {
    const none = recording({ move: false, down: false });
    const first = recording({ move: true, down: false }, false, 7);
    const second = recording({ move: true, down: false }, false, 8);
    expect(combinedHandles([none.controller, first.controller, second.controller]).hoveredObject()).toBe(7);
    expect(combinedHandles([none.controller]).hoveredObject()).toBeNull();
  });
});
