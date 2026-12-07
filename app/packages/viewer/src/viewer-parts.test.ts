import { describe, expect, it } from 'vitest';

import type { ScreenPoint } from './api';
import type { CameraPose, Viewport } from './camera/camera';
import { depthReach, ScreenProjection, standardOrientation } from './camera/camera';
import { arrowHead, paintDebugMarkers } from './debug-overlay';
import {
  EMPHASIS_ERROR,
  EMPHASIS_FADED,
  EMPHASIS_HOVER,
  EMPHASIS_LEVELS,
  EMPHASIS_NONE,
  EMPHASIS_OFFERED,
  EMPHASIS_SELECTED,
  emphasisCode,
  entryFor,
  resolveEmphasis,
} from './emphasis';
import { CLICK_TOLERANCE_PX, dragZoomFactor, gestureFor, Navigation, staysClick, wheelZoomFactor } from './navigation';
import { paintPlaneLabels, paintTriad, type PlaneLabelContext, projectForOverlay, type TriadContext } from './overlay';
import {
  DEBUG_ARROW_HEAD_ANGLE,
  DEBUG_ARROW_HEAD_PIXELS,
  PLANE_LABEL_INSET,
  TRIAD_AXIS_PIXELS,
  TRIAD_LABEL_GAP,
  TRIAD_MARGIN,
} from './render/palette';
import { assembleDebugGeometry } from './scene/debug-geometry';
import { silentContext } from './testing/context';
import { debugPoints, debugValue } from './testing/fixtures';
import { drawingBufferSize, fitDrawingBuffer } from './viewer';

const NONE = { ctrl: false, shift: false, alt: false };

describe('gestureFor', () => {
  it('orbits, pans and zooms with the middle button and with Alt and the left button', () => {
    expect(gestureFor(1, NONE)).toBe('orbit');
    expect(gestureFor(1, { ...NONE, ctrl: true })).toBe('pan');
    expect(gestureFor(1, { ...NONE, shift: true })).toBe('zoom');
    expect(gestureFor(0, { ...NONE, alt: true })).toBe('orbit');
    expect(gestureFor(0, { ...NONE, alt: true, ctrl: true })).toBe('pan');
  });

  it('pans with the right button and leaves the left button to the UI', () => {
    expect(gestureFor(2, NONE)).toBe('pan');
    expect(gestureFor(0, NONE)).toBeNull();
    expect(gestureFor(0, { ...NONE, ctrl: true })).toBeNull();
  });
});

describe('staysClick', () => {
  it('takes a press as a click up to the tolerance, in any direction, and as a drag beyond it', () => {
    const at = { x: 10, y: 10 };
    expect(staysClick(at, at)).toBe(true);
    expect(staysClick(at, { x: 10 + CLICK_TOLERANCE_PX, y: 10 })).toBe(true);
    expect(staysClick(at, { x: 10, y: 10 - CLICK_TOLERANCE_PX - 1 })).toBe(false);
    expect(staysClick(at, { x: 13, y: 13 })).toBe(false);
  });
});

describe('zoom factors', () => {
  it('zooms in when the wheel turns away and out when it turns back, symmetrically', () => {
    expect(wheelZoomFactor(-100)).toBeLessThan(1);
    expect(wheelZoomFactor(100) * wheelZoomFactor(-100)).toBeCloseTo(1, 12);
  });

  it('zooms out when dragging down, and a drag back undoes it', () => {
    expect(dragZoomFactor(10)).toBeGreaterThan(1);
    expect(dragZoomFactor(10) * dragZoomFactor(-10)).toBeCloseTo(1, 12);
    expect(dragZoomFactor(0)).toBe(1);
  });
});

describe('emphasis', () => {
  it('resolves an object in several sets to the one of highest priority', () => {
    const resolved = resolveEmphasis([
      { emphasis: 'selected', names: [1, 2, 3] },
      { emphasis: 'error', names: [2, 3] },
      { emphasis: 'hover', names: [3] },
    ]);
    expect(resolved.names.get(1)).toBe('selected');
    expect(resolved.names.get(2)).toBe('error');
    expect(resolved.names.get(3)).toBe('hover');
    expect(resolved.basePlanes.size).toBe(0);
  });

  it('lets what is offered give way to every emphasis of its own, and fading give way to the offer', () => {
    const resolved = resolveEmphasis([
      { emphasis: 'faded', names: [1, 2, 3, 4, 5] },
      { emphasis: 'offered', names: [2, 3, 4, 5] },
      { emphasis: 'selected', names: [3] },
      { emphasis: 'error', names: [4] },
      { emphasis: 'hover', names: [5] },
    ]);
    expect([1, 2, 3, 4, 5].map((name) => resolved.names.get(name))).toEqual([
      'faded',
      'offered',
      'selected',
      'error',
      'hover',
    ]);
  });

  it('codes the emphases and looks them up in tables', () => {
    expect(
      (['faded', 'offered', 'hover', 'selected', 'error'] as const).map((emphasis) => emphasisCode(emphasis)),
    ).toEqual([EMPHASIS_FADED, EMPHASIS_OFFERED, EMPHASIS_HOVER, EMPHASIS_SELECTED, EMPHASIS_ERROR]);
    const table = ['a', 'b', 'c', 'd', 'e', 'f'] as const;
    expect(entryFor(table, EMPHASIS_NONE)).toBe('a');
    expect(entryFor(table, EMPHASIS_OFFERED)).toBe('c');
    expect(entryFor(table, EMPHASIS_ERROR)).toBe('f');
    expect(() => entryFor(table, EMPHASIS_LEVELS)).toThrow(`no emphasis code ${EMPHASIS_LEVELS}`);
  });
});

describe('projectForOverlay', () => {
  const viewport: Viewport = { width: 200, height: 100 };
  const pose: CameraPose = { orientation: standardOrientation('top'), target: [0, 0, 0], height: 10 };
  const projection = new ScreenProjection(pose, viewport);
  const reach = depthReach(pose, null);

  it('projects world points and points of a frame', () => {
    expect(projectForOverlay(projection, reach, [0, 0, 0])).toEqual({ x: 100, y: 50 });
    const frame = { origin: [1, 0, 0], x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] } as const;
    const s = projectForOverlay(projection, reach, [1, 0, 0], frame);
    // The frame's point (1, 0) is the world point (1, 1): right of and above the middle by 10 pixels each.
    expect(s?.x).toBeCloseTo(110, 9);
    expect(s?.y).toBeCloseTo(40, 9);
  });

  it('gives none for points behind the camera', () => {
    expect(projectForOverlay(projection, reach, [0, 0, reach * 2])).toBeNull();
    expect(projectForOverlay(projection, reach, [0, 0, -reach * 2])).not.toBeNull();
  });
});

/** A context that records the lines it strokes and the texts it writes. */
function triadRecorder() {
  const lines: [ScreenPoint, ScreenPoint][] = [];
  const texts: [string, ScreenPoint][] = [];
  let start: ScreenPoint = { x: 0, y: 0 };
  let end: ScreenPoint = start;
  const context: TriadContext = {
    save: () => undefined,
    restore: () => undefined,
    beginPath: () => undefined,
    moveTo: (x, y) => {
      start = { x, y };
    },
    lineTo: (x, y) => {
      end = { x, y };
    },
    stroke: () => lines.push([start, end]),
    fillText: (text, x, y) => texts.push([text, { x, y }]),
    lineWidth: 1,
    lineCap: 'butt',
    font: '',
    textAlign: 'start',
    textBaseline: 'alphabetic',
    strokeStyle: '',
    fillStyle: '',
  };
  return { context, lines, texts };
}

describe('paintDebugMarkers', () => {
  it('draws the points of values placed freely, and leaves those on the model to the renderer', () => {
    const debug = assembleDebugGeometry([
      debugValue('placed freely', [debugPoints([[0, 0, 0]])]),
      debugValue(
        'on the model',
        [
          debugPoints([
            [1, 0, 0],
            [2, 0, 0],
          ]),
        ],
        [],
        'onModel',
      ),
    ]);
    const dots: ScreenPoint[] = [];
    // A context that records the centres of the dots and accepts every other call.
    const recorder = {
      arc: (x: number, y: number) => {
        dots.push({ x, y });
      },
    };
    const pose: CameraPose = { orientation: standardOrientation('top'), target: [0, 0, 0], height: 10 };
    const projection = new ScreenProjection(pose, { width: 100, height: 100 });
    paintDebugMarkers(silentContext(recorder), projection, 0.1, debug);
    expect(dots).toEqual([projection.point([0, 0, 0])]);
  });
});

describe('paintTriad', () => {
  it('draws the axes from the corner turned with the view, the one towards the viewer last', () => {
    const viewport: Viewport = { width: 200, height: 100 };
    const pose: CameraPose = { orientation: standardOrientation('top'), target: [5, 5, 5], height: 10 };
    const { context, lines, texts } = triadRecorder();
    // Seen from the top: x to the right, y up the screen, z towards the viewer, seen end-on.
    paintTriad(context, new ScreenProjection(pose, viewport), 10 / 100, ['X', 'Y', 'Z'], 100);
    const center = { x: TRIAD_MARGIN + TRIAD_AXIS_PIXELS, y: 100 - TRIAD_MARGIN - TRIAD_AXIS_PIXELS };
    const ends = lines.map(([, e]) => [e.x - center.x, e.y - center.y].map((v) => Math.round(v * 1e6) / 1e6));
    expect(ends).toEqual([
      [TRIAD_AXIS_PIXELS, 0],
      [0, -TRIAD_AXIS_PIXELS],
      [0, 0],
    ]);
    expect(texts.map(([text]) => text)).toEqual(['X', 'Y', 'Z']);
    const x = texts[0]?.[1];
    expect(x?.x).toBeCloseTo(center.x + TRIAD_AXIS_PIXELS + TRIAD_LABEL_GAP, 9);
  });
});

/** A context that records the texts with their place and alignment. */
function labelRecorder() {
  const texts: { text: string; at: ScreenPoint; align: string; baseline: string }[] = [];
  const context: PlaneLabelContext = {
    save: () => undefined,
    restore: () => undefined,
    fillText: (text, x, y) =>
      texts.push({ text, at: { x, y }, align: context.textAlign, baseline: context.textBaseline }),
    font: '',
    textAlign: 'start',
    textBaseline: 'alphabetic',
    fillStyle: '',
  };
  return { context, texts };
}

describe('paintPlaneLabels', () => {
  const top = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
  const front = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 0, 1], z: [0, -1, 0] } as const;
  const label = (plane: 'Top' | 'Front', frame: typeof top | typeof front) => ({
    shape: { owner: { kind: 'basePlane' as const, plane }, frame, halfSize: 10 },
    text: plane,
    code: EMPHASIS_NONE,
  });

  it('labels a plane inside its corner nearest the top left of the view, and leaves out one seen edge on', () => {
    // Seen from the top at 2.5 pixels per millimetre: the top plane faces the viewer, the front plane is a line.
    const pose: CameraPose = { orientation: standardOrientation('top'), target: [0, 0, 0], height: 40 };
    const projection = new ScreenProjection(pose, { width: 200, height: 100 });
    const { context, texts } = labelRecorder();
    paintPlaneLabels(context, projection, [label('Top', top), label('Front', front)]);
    const corner = projection.point([-10, 10, 0]);
    expect(texts).toEqual([
      {
        text: 'Top',
        at: { x: corner.x + PLANE_LABEL_INSET, y: corner.y + PLANE_LABEL_INSET },
        align: 'left',
        baseline: 'top',
      },
    ]);
  });
});

describe('drawingBufferSize', () => {
  it('scales the CSS size by the pixel ratio and rounds to whole pixels', () => {
    expect(drawingBufferSize({ width: 200, height: 100 }, 1)).toEqual({ width: 200, height: 100 });
    expect(drawingBufferSize({ width: 201, height: 101 }, 1.5)).toEqual({ width: 302, height: 152 });
  });

  it('keeps at least one pixel each way', () => {
    expect(drawingBufferSize({ width: 1, height: 1 }, 0.25)).toEqual({ width: 1, height: 1 });
  });
});

/** A canvas that counts the writes of its size, each of which would clear its drawing buffer. */
function countingCanvas(width: number, height: number) {
  const canvas = {
    writes: 0,
    get width() {
      return width;
    },
    set width(value: number) {
      canvas.writes += 1;
      width = value;
    },
    get height() {
      return height;
    },
    set height(value: number) {
      canvas.writes += 1;
      height = value;
    },
  };
  return canvas;
}

describe('fitDrawingBuffer', () => {
  it('writes a changed size and reports the change', () => {
    const canvas = countingCanvas(200, 100);
    expect(fitDrawingBuffer(canvas, { width: 300, height: 150 })).toBe(true);
    expect([canvas.width, canvas.height, canvas.writes]).toEqual([300, 150, 2]);
  });

  it('writes only the side that changed', () => {
    const canvas = countingCanvas(200, 100);
    expect(fitDrawingBuffer(canvas, { width: 200, height: 93 })).toBe(true);
    expect([canvas.width, canvas.height, canvas.writes]).toEqual([200, 93, 1]);
  });

  it('leaves a canvas of the same size untouched, so that what it shows is not cleared', () => {
    const canvas = countingCanvas(200, 100);
    expect(fitDrawingBuffer(canvas, { width: 200, height: 100 })).toBe(false);
    expect(canvas.writes).toBe(0);
  });
});

/** The length of a stroke of an arrow head and its angle to the shaft, which points from the tip back to the start. */
function strokeOf(tip: ScreenPoint, end: ScreenPoint, back: ScreenPoint): { length: number; angle: number } {
  const length = Math.hypot(end.x - tip.x, end.y - tip.y);
  const angle = Math.acos(((end.x - tip.x) * back.x + (end.y - tip.y) * back.y) / length / Math.hypot(back.x, back.y));
  return { length, angle };
}

describe('arrowHead', () => {
  it('puts two strokes of the head length at the head angle to the shaft, one on each side', () => {
    const start = { x: 10, y: 20 };
    const tip = { x: 110, y: -30 };
    const head = arrowHead(start, tip);
    expect(head).not.toBeNull();
    const back = { x: start.x - tip.x, y: start.y - tip.y };
    for (const end of head ?? []) {
      const { length, angle } = strokeOf(tip, end, back);
      expect(length).toBeCloseTo(DEBUG_ARROW_HEAD_PIXELS);
      expect(angle).toBeCloseTo(DEBUG_ARROW_HEAD_ANGLE);
    }
    const [a, b] = head ?? [tip, tip];
    const side = (p: ScreenPoint) => Math.sign(back.x * (p.y - tip.y) - back.y * (p.x - tip.x));
    expect(side(a)).toBe(-side(b));
  });

  it('gives a shaft shorter than the head a head as long as the shaft, as the general case scaled', () => {
    const tip = { x: 0, y: 0 };
    const short = arrowHead({ x: 4, y: 0 }, tip);
    const long = arrowHead({ x: 400, y: 0 }, tip);
    const factor = 4 / DEBUG_ARROW_HEAD_PIXELS;
    for (const [s, l] of [0, 1].map((i) => [short?.[i], long?.[i]] as const)) {
      expect(s?.x).toBeCloseTo((l?.x ?? Number.NaN) * factor);
      expect(s?.y).toBeCloseTo((l?.y ?? Number.NaN) * factor);
    }
  });

  it('gives no head to an arrow without length on screen', () => {
    expect(arrowHead({ x: 5, y: 5 }, { x: 5, y: 5 })).toBeNull();
  });
});

describe('Navigation with Alt', () => {
  /** An element that records its listeners, and a pointer press on it with Alt at a position. */
  function pressedWithAlt(altNavigates: (at: ScreenPoint) => boolean): boolean {
    const listeners = new Map<string, (event: unknown) => void>();
    const element = {
      addEventListener: (type: string, listener: (event: unknown) => void) => listeners.set(type, listener),
      getBoundingClientRect: () => ({ left: 0, top: 0 }),
      setPointerCapture: () => {},
    };
    let moved = false;
    const target = {
      orbit: () => {
        moved = true;
      },
      pan: () => {},
      zoomAt: () => {},
      center: () => ({ x: 0, y: 0 }),
      altNavigates,
    };
    // The element has what the navigation asks of it; the tests of the gestures below drive its listeners directly.
    // oxlint-disable-next-line typescript/no-unsafe-type-assertion
    new Navigation(element as unknown as HTMLElement, target);
    const press = {
      button: 0,
      altKey: true,
      ctrlKey: false,
      shiftKey: false,
      pointerType: 'mouse',
      pointerId: 1,
      clientX: 10,
      clientY: 10,
      preventDefault: () => {},
    };
    listeners.get('pointerdown')?.(press);
    listeners.get('pointermove')?.({ ...press, clientX: 30, clientY: 30 });
    return moved;
  }

  it('moves the view where the UI does not take the press, and leaves the press to the UI where it does', () => {
    expect(pressedWithAlt(() => true)).toBe(true);
    expect(pressedWithAlt(() => false)).toBe(false);
    expect(pressedWithAlt((at) => at.x < 5)).toBe(false);
    expect(pressedWithAlt((at) => at.x > 5)).toBe(true);
  });
});
