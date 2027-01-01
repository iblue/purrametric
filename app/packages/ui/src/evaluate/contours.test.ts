import { type ComposedView, EMPTY_VIEW, EMPTY_VIEWS } from '@purrametric/protocol';
import { change, mesh } from '@purrametric/protocol/testing';
import type { AssemblyDocument } from '@purrametric/store';
import type { Vec3 } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { assemblyDocument, at, BRACKET, VIEW } from '../assembly/assembly.fixture';
import { automaticDistance, contourAnalysis, contourBounds, contourDistance } from './contours';
import { type ContourSettings, DEFAULT_EVALUATE_SETTINGS } from './settings';

const SETTINGS: ContourSettings = DEFAULT_EVALUATE_SETTINGS.contours;

/** A box 100 mm by 40 mm and 24 mm high. */
const BOX = { min: [0, 0, 0], max: [100, 40, 24] } as const;

/** A box a kernel sends for a view, which reaches beyond the faces. */
const LOOSE = { min: [-50, -50, -50], max: [50, 50, 50] } as const;

/** A view of one face through the points. */
function viewOf(points: readonly Vec3[]): ComposedView {
  const face = change({ faces: [mesh(1, 2)] }).faces[0];
  if (face === undefined) {
    throw new Error('the change has the face');
  }
  return {
    ...EMPTY_VIEW,
    bodies: [{ name: 2, solid: false, faces: [1] }],
    faces: new Map([[1, { ...face, positions: new Float32Array(points.flat()) }]]),
    bounds: { min: [...LOOSE.min], max: [...LOOSE.max] },
  };
}

const PART = { mode: { kind: 'model' }, assembly: null } as const;

describe('contourBounds', () => {
  const main = viewOf([
    [0, 0, 1],
    [3, 0, 2],
    [0, 4, -1],
  ]);

  it('lie closely around the faces of the model, and are the same for the same faces', () => {
    const state = { ...PART, views: { ...EMPTY_VIEWS, Main: main } };
    const bounds = contourBounds(state);
    expect(bounds).toEqual({ min: [0, 0, -1], max: [3, 4, 2] });
    expect(contourBounds({ ...state, views: { ...state.views, Main: { ...main } } })).toBe(bounds);
  });

  it('are the origin for a model without a face', () => {
    expect(contourBounds({ ...PART, views: EMPTY_VIEWS })).toEqual({ min: [0, 0, 0], max: [0, 0, 0] });
  });

  it('hold the components of an assembly where its view places them, not where a drag does', () => {
    const document: AssemblyDocument = {
      ...assemblyDocument({
        ...VIEW,
        occurrences: VIEW.occurrences.filter(({ definition }) => definition === BRACKET),
      }),
      meshes: new Map([[BRACKET, main]]),
    };
    const state = { ...PART, assembly: document, views: EMPTY_VIEWS };
    // The components 11, 12 and 16 lie at 11 mm, 12 mm and 16 mm along x.
    expect(contourBounds(state)).toEqual({ min: [11, 0, -1], max: [19, 4, 2] });
    const moved = document.view.occurrences.map((occurrence) => ({ ...occurrence, pose: at([100, 0, 0]) }));
    const dragged = { ...document, placed: { occurrences: moved, mates: [] } };
    expect(contourBounds({ ...state, assembly: dragged })).toBe(contourBounds(state));
  });
});

describe('automaticDistance', () => {
  it('is a round step that lays about two dozen lines over the height along the direction', () => {
    expect(automaticDistance(SETTINGS, BOX)).toBe(1);
    expect(automaticDistance({ ...SETTINGS, direction: [1, 0, 0] }, BOX)).toBe(5);
    // A model a trace higher than a round step allows keeps the step.
    expect(automaticDistance(SETTINGS, { min: BOX.min, max: [100, 40, 24.1] })).toBe(1);
  });

  it('follows the diagonal along the view and for a flat model', () => {
    const diagonal = automaticDistance({ ...SETTINGS, along: 'view' }, BOX);
    expect(diagonal).toBe(5);
    expect(automaticDistance(SETTINGS, { min: [0, 0, 0], max: [100, 40, 0] })).toBe(5);
  });

  it('is a millimetre for a model without a size', () => {
    expect(automaticDistance(SETTINGS, { min: [1, 1, 1], max: [1, 1, 1] })).toBe(1);
  });
});

describe('contourDistance', () => {
  it('is the one the user set once it is not automatic', () => {
    expect(contourDistance({ ...SETTINGS, distance: 0.3 }, BOX)).toBe(1);
    expect(contourDistance({ ...SETTINGS, auto: false, distance: 0.3 }, BOX)).toBe(0.3);
  });
});

describe('contourAnalysis', () => {
  it('hands the settings on as the viewer draws them', () => {
    expect(contourAnalysis(SETTINGS, BOX)).toEqual({
      kind: 'contours',
      axis: [0, 0, 1],
      distance: 1,
      offset: 0,
      strongEvery: SETTINGS.every,
      width: SETTINGS.width,
      color: null,
      banded: false,
      bounds: BOX,
    });
    const own = { ...SETTINGS, along: 'view', strong: false, autoColor: false, color: 0x00ff00 } as const;
    expect(contourAnalysis(own, BOX)).toMatchObject({ axis: 'view', strongEvery: 0, color: [0, 1, 0] });
  });
});
