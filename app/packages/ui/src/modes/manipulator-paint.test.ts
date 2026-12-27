import { emphasisCssColor, type OverlayContext } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { type ManipulatorFrame, type Projection, shownHandles, WORLD_FRAME_AXES } from './manipulator';
import {
  AXIS_COLORS,
  CENTRE_COLOR,
  colorOf,
  HANDLE_HOT_LINE_WIDTH,
  HANDLE_LINE_WIDTH,
  paintHandles,
  RECEDING_OPACITY,
} from './manipulator-paint';

/** A view from above: x to the right, y up the screen; one millimetre is one pixel. */
const FROM_ABOVE: Projection = (p) => ({ x: p[0], y: -p[1] });

const FRAME: ManipulatorFrame = { origin: [100, 100, 0], axes: WORLD_FRAME_AXES };

/** A stroke on the overlay: its colour, width and opacity. */
interface Stroke {
  readonly color: string;
  readonly width: number;
  readonly opacity: number;
}

/** An overlay from above whose context records its strokes. */
function recordingOverlay(): { readonly overlay: OverlayContext; readonly strokes: Stroke[] } {
  const strokes: Stroke[] = [];
  const state = { strokeStyle: '', lineWidth: 0, globalAlpha: 1 };
  const context = silentContext({
    get strokeStyle() {
      return state.strokeStyle;
    },
    set strokeStyle(color: string) {
      state.strokeStyle = color;
    },
    get lineWidth() {
      return state.lineWidth;
    },
    set lineWidth(width: number) {
      state.lineWidth = width;
    },
    get globalAlpha() {
      return state.globalAlpha;
    },
    set globalAlpha(opacity: number) {
      state.globalAlpha = opacity;
    },
    stroke: () => strokes.push({ color: state.strokeStyle, width: state.lineWidth, opacity: state.globalAlpha }),
  });
  return { overlay: { context, project: FROM_ABOVE, pixel: 1, occluded: () => false, theme: 'light' }, strokes };
}

describe('the colours of the handles', () => {
  it('are those of their axes, for a square that of the axis it is the plane of, and grey for the centre box', () => {
    expect(colorOf({ kind: 'move', axis: 0 })).toBe(AXIS_COLORS[0]);
    expect(colorOf({ kind: 'turn', axis: 2 })).toBe(AXIS_COLORS[2]);
    expect(colorOf({ kind: 'plane', axes: [0, 1] })).toBe(AXIS_COLORS[2]);
    expect(colorOf({ kind: 'scaleAll' })).toBe(CENTRE_COLOR);
  });
});

describe('the painted handles', () => {
  const shown = shownHandles(FROM_ABOVE, FRAME, 1).filter(({ handle }) => handle.kind === 'move');

  it('show the hovered one hot and the others in their colours', () => {
    const { overlay, strokes } = recordingOverlay();
    paintHandles(overlay, shown, null, { kind: 'move', axis: 1 });
    expect(strokes).toEqual([
      { color: AXIS_COLORS[0], width: HANDLE_LINE_WIDTH, opacity: 1 },
      { color: emphasisCssColor('hover'), width: HANDLE_HOT_LINE_WIDTH, opacity: 1 },
    ]);
  });

  it('show the dragged one hot, not the hovered one, and let the others recede', () => {
    const { overlay, strokes } = recordingOverlay();
    paintHandles(overlay, shown, { kind: 'move', axis: 0 }, { kind: 'move', axis: 1 });
    expect(strokes).toEqual([
      { color: emphasisCssColor('hover'), width: HANDLE_HOT_LINE_WIDTH, opacity: 1 },
      { color: AXIS_COLORS[1], width: HANDLE_LINE_WIDTH, opacity: RECEDING_OPACITY },
    ]);
  });
});
