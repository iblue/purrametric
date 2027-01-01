// Tests of how the nets of a Freeform are drawn: the control points by what they do and in the colour of what is picked
// and hovered, the needles with their factor, and the text at the farthest place.
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { NET, nodeAt, REPORT } from '../features/freeform.fixture';
import { baseColor } from './control-points';
import { type NetsPaint, paintNeedles, paintNets, needleScale } from './freeform-paint';
import { KNOB_RIM_COLOR, MARK_HOVER_COLOR, NET_POINT_COLOR, PICKED_COLOR } from './knob';
import type { Projection } from './manipulator';

/** The view from above, ten pixels per millimetre. */
const TOP_VIEW: Projection = (point) => ({ x: 10 * point[0], y: -10 * point[1] });

/** Nothing picked, hovered or dragged. */
const QUIET: NetsPaint = { picked: null, hovered: null, manipulator: null, box: null };

/** The overlay seen from above that hands its fills and strokes to `methods`. */
function overlay(methods: Parameters<typeof silentContext>[0]) {
  return {
    context: silentContext(methods),
    project: TOP_VIEW,
    pixel: 0.1,
    occluded: () => false,
    theme: 'light' as const,
  };
}

/** The colours the control points are filled in, in the order of the nodes. */
function fills(paint: NetsPaint): readonly string[] {
  const filled: string[] = [];
  const methods = { fillStyle: '', fill: () => void filled.push(methods.fillStyle) };
  paintNets(overlay(methods), REPORT, paint);
  return filled;
}

describe('paintNets', () => {
  it('draws a control point as a knob where it moves, a diamond where it slides and a dot where it stays', () => {
    const drawn = fills(QUIET);
    expect([drawn[nodeAt(2, 0)], drawn[nodeAt(2, 1)], drawn[nodeAt(2, 3)]]).toEqual([
      baseColor('light'),
      KNOB_RIM_COLOR,
      NET_POINT_COLOR,
    ]);
  });

  it('colours the picked ones and the one under the pointer', () => {
    const node = nodeAt(2, 4);
    const drawn = fills({
      ...QUIET,
      picked: { face: 7, nodes: [nodeAt(2, 3)] },
      hovered: { kind: 'node', net: NET, node },
    });
    expect([drawn[nodeAt(2, 3)], drawn[node], drawn[nodeAt(3, 3)]]).toEqual([
      PICKED_COLOR,
      MARK_HOVER_COLOR,
      NET_POINT_COLOR,
    ]);
  });

  it('has a colour of its own for a control point that is picked, under the pointer, free and held', () => {
    expect(new Set([PICKED_COLOR, MARK_HOVER_COLOR, NET_POINT_COLOR, baseColor('light')]).size).toBe(4);
  });
});

describe('the needles', () => {
  it('are drawn longer by a round factor until the longest can be seen, and never shorter', () => {
    // 40 pixels of 0.1 mm are 4 mm.
    expect(needleScale(8, 0.1)).toBe(1);
    expect(needleScale(0, 0.1)).toBe(1);
    expect(needleScale(0.04, 0.1)).toBe(100);
  });

  it('name the distance of the face that went farthest with the factor', () => {
    const labels: (readonly [number, number])[] = [];
    const farther = {
      ...NET,
      face: 8,
      deviation: 0.04,
      needles: [
        [
          [0, 0, 0],
          [0, 0, 0.04],
        ] as const,
      ],
    };
    paintNeedles(overlay({ measureText: () => ({ width: 10 }) }), { faces: [NET, farther], cuts: [] }, (d, s) => {
      labels.push([d, s]);
      return '';
    });
    expect(labels).toEqual([[0.04, 100]]);
  });
});
