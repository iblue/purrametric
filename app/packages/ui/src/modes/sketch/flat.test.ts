import {
  type ComposedView,
  EMPTY_VIEW,
  type FaceMesh,
  type LaidFacesView,
  type Revived,
  type TurnView,
} from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { flatView, MAIN_TURN, nearestTurn, offTurn, onTurn, turnedDirection, turnsShown, wrappedView } from './flat';
import { SURFACE_LOOKUP, SURFACE_SKETCH, TEST_LOOKUP, TEST_SKETCH } from './sketch.fixture';

/** A frame whose plane z = 0 is the plane x = 5 of the world, its x axis along +y and its y axis along +z. */
const FRAME = { origin: [5, 0, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] } as const;

/** The mesh of a Face of the model as the base view shows it: one triangle in space. */
function shownFace(face: number, body: number): Revived<FaceMesh> {
  return {
    face,
    body,
    feature: 40,
    planar: false,
    positions: new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 1]),
    normals: new Float32Array(9),
    sideNormals: new Float32Array(9),
    triangles: new Uint32Array([0, 1, 2]),
    edges: [],
    vertices: [],
  };
}

/** A view of a body 30 with the Faces 1 and 2 and a body 31 with the Face 3, each with a look. */
const BASE: ComposedView = {
  ...EMPTY_VIEW,
  bodies: [
    { name: 30, solid: true, faces: [1, 2] },
    { name: 31, solid: true, faces: [3] },
  ],
  faces: new Map([
    [1, shownFace(1, 30)],
    [2, shownFace(2, 30)],
    [3, shownFace(3, 31)],
  ]),
  looks: new Map(
    [1, 2, 3].map((face) => [
      face,
      {
        material: 'steel',
        color: null,
        roughness: null,
        layer: null,
        buildDirection: null,
        axis: null,
        toolDiameter: null,
        scale: null,
      },
    ]),
  ),
  bounds: { min: [0, 0, 0], max: [1, 1, 1] },
};

/** The Face 1 laid as a square of two triangles from (0, 0) to (2, 1) in the flat, and the Face 9 the base lacks. */
const LAID: Revived<LaidFacesView> = {
  faces: [
    {
      face: 1,
      flat: new Float32Array([0, 0, 2, 0, 2, 1, 0, 1]),
      positions: new Float32Array([0, 0, 0, 2, 0, 0, 2, 0, 1, 0, 0, 1]),
      normals: new Float32Array([0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0]),
      sideNormals: new Float32Array(18).fill(-1),
      triangles: new Uint32Array([0, 1, 2, 0, 2, 3]),
      outline: [new Uint32Array([0, 1, 2, 3])],
    },
    {
      face: 9,
      flat: new Float32Array([0, 0, 1, 0, 0, 1]),
      positions: new Float32Array(9),
      normals: new Float32Array(9),
      sideNormals: new Float32Array(9),
      triangles: new Uint32Array([0, 1, 2]),
      outline: [new Uint32Array([0, 1, 2])],
    },
  ],
  joins: [],
  cuts: [],
};

describe('flatView', () => {
  it('lays the Faces into the plane of the sketch, facing along its normal, as the Faces they are', () => {
    const view = flatView(BASE, LAID, FRAME);
    const face = view.faces.get(1);
    expect(face?.positions).toEqual(new Float32Array([5, 0, 0, 5, 2, 0, 5, 2, 1, 5, 0, 1]));
    expect(face?.normals).toEqual(new Float32Array([1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0]));
    // Three sides per triangle.
    expect(face?.sideNormals).toEqual(new Float32Array(Array.from({ length: 6 }, () => [1, 0, 0]).flat()));
    expect(face?.triangles).toEqual(new Uint32Array([0, 1, 2, 0, 2, 3]));
    expect([face?.body, face?.feature, face?.planar]).toEqual([30, 40, false]);
    expect(face?.edges).toEqual([]);
    expect(view.bounds).toEqual({ min: [5, 0, 0], max: [5, 2, 1] });
  });

  it('shows nothing else of the model: only the laid Faces, their bodies and their looks', () => {
    const view = flatView(BASE, LAID, FRAME);
    expect([...view.faces.keys()]).toEqual([1]);
    expect(view.bodies).toEqual([{ name: 30, solid: true, faces: [1] }]);
    expect([...view.looks.keys()]).toEqual([1]);
    expect(view.sketches).toEqual([]);
  });

  it('leaves out a Face the base does not show, and shows nothing where it shows none of them', () => {
    const hidden: ComposedView = { ...BASE, bodies: [], faces: new Map(), looks: new Map() };
    const view = flatView(hidden, LAID, FRAME);
    expect(view.faces.size).toBe(0);
    expect(view.bodies).toEqual([]);
    expect(view.bounds).toBeNull();
  });
});

describe('wrappedView', () => {
  it('shows each laid Face by its laid mesh, with its own edges and vertices at its points past the laid ones', () => {
    const edge = {
      edge: 50,
      curve: 'line',
      indices: new Uint32Array([0, 1, 2]),
      tangents: new Float32Array(9),
      curvatures: new Float32Array(9),
      middle: [0.5, 0, 0],
    } as const;
    const edged: ComposedView = {
      ...BASE,
      faces: new Map([
        ...BASE.faces,
        [1, { ...shownFace(1, 30), edges: [edge], vertices: [{ vertex: 60, index: 2 }] }],
      ]),
    };
    const view = wrappedView(edged, LAID);
    const face = view.faces.get(1);
    const [laid] = LAID.faces;
    expect(face?.triangles).toBe(laid?.triangles);
    expect(face?.sideNormals).toBe(laid?.sideNormals);
    // The four laid corners, then the three points of the Face's own mesh.
    expect(face?.positions).toEqual(new Float32Array([...(laid?.positions ?? []), 0, 0, 0, 1, 0, 0, 0, 1, 1]));
    expect(face?.normals).toEqual(new Float32Array([...(laid?.normals ?? []), ...new Float32Array(9)]));
    expect(face?.edges[0]?.indices).toEqual(new Uint32Array([4, 5, 6]));
    expect(face?.edges[0]?.middle).toEqual([0.5, 0, 0]);
    expect(face?.vertices).toEqual([{ vertex: 60, index: 6 }]);
    expect([face?.face, face?.body, face?.feature, face?.planar]).toEqual([1, 30, 40, false]);
  });

  it('shows the rest of the model as it is, and no laid Face the base does not show', () => {
    const view = wrappedView(BASE, LAID);
    expect(view.faces.get(2)).toBe(BASE.faces.get(2));
    expect(view.faces.get(3)).toBe(BASE.faces.get(3));
    expect(view.faces.has(9)).toBe(false);
    expect(view.bodies).toBe(BASE.bodies);
    expect(view.looks).toBe(BASE.looks);
    expect(view.bounds).toBe(BASE.bounds);
    // The base itself is left as it was.
    expect(BASE.faces.get(1)?.triangles).toEqual(new Uint32Array([0, 1, 2]));
  });
});

/** The turn `k` of a band once around which is 10 long. */
function shifted(k: number): Revived<TurnView> {
  return { turn: k, motion: [1, 0, 10 * k, 0], label: null, clip: null };
}

describe('nearestTurn', () => {
  const band = [shifted(0), shifted(-1), shifted(1)];

  it('takes the turn on which the copy of a point lies nearest the place', () => {
    expect(nearestTurn(band, [1, 0, 0], [12, 0, 0]).turn).toBe(1);
    expect(nearestTurn(band, [1, 0, 0], [-8, 3, 0]).turn).toBe(-1);
    expect(nearestTurn(band, [1, 0, 0], [2, 0, 0]).turn).toBe(0);
  });

  it('takes the first of turns at equal distance, in the order given', () => {
    // The copies at 0 and 10 lie 5 from the place.
    expect(nearestTurn(band, [0, 0, 0], [5, 0, 0]).turn).toBe(0);
    expect(nearestTurn([shifted(1), shifted(0)], [0, 0, 0], [5, 0, 0]).turn).toBe(1);
  });

  it('turns about a point as the motion says, and takes the main turn without turns', () => {
    // A quarter turn about the origin carries (1, 0) to (0, 1).
    const quarter: Revived<TurnView> = { turn: 1, motion: [0, 1, 0, 0], label: null, clip: null };
    expect(nearestTurn([MAIN_TURN, quarter], [1, 0, 0], [0, 2, 0]).turn).toBe(1);
    expect(nearestTurn([], [1, 0, 0], [50, 0, 0])).toBe(MAIN_TURN);
  });
});

describe('onTurn', () => {
  it('moves a point by the motion of its turn, keeping its height', () => {
    // A quarter turn about the point (1, 0): c = 0, s = 1 and the shift that keeps (1, 0) in place.
    const turn = { turn: 1, motion: [0, 1, 1, -1] as [number, number, number, number], label: null, clip: null };
    expect(onTurn(turn, [1, 0, 3])).toEqual([1, 0, 3]);
    expect(onTurn(turn, [2, 0, 0])).toEqual([1, 1, 0]);
  });

  it('leaves a point of the main turn where it is', () => {
    const main = { turn: 0, motion: [1, 0, 0, 0] as [number, number, number, number], label: null, clip: null };
    expect(onTurn(main, [4, -2, 0])).toEqual([4, -2, 0]);
  });
});

describe('offTurn', () => {
  it('moves a point of a turn back onto the main turn, as onTurn moves it there', () => {
    // A quarter turn about the point (1, 0).
    const turn = { turn: 1, motion: [0, 1, 1, -1] as [number, number, number, number], label: null, clip: null };
    expect(offTurn(turn, [1, 1, 2])).toEqual([2, 0, 2]);
    expect(offTurn(turn, onTurn(turn, [-3, 4, 0]))).toEqual([-3, 4, 0]);
  });

  it('leaves a point of the main turn where it is', () => {
    expect(offTurn(MAIN_TURN, [4, -2, 1])).toEqual([4, -2, 1]);
  });
});

describe('turnedDirection', () => {
  it('turns a direction by the rotation of the motion, not its shift', () => {
    const quarter = { turn: 1, motion: [0, 1, 7, 9] as [number, number, number, number], label: null, clip: null };
    expect(turnedDirection(quarter, [1, 0])).toEqual([0, 1]);
    const beside = { turn: -1, motion: [1, 0, -40, 0] as [number, number, number, number], label: null, clip: null };
    expect(turnedDirection(beside, [0.6, 0.8])).toEqual([0.6, 0.8]);
  });
});

describe('turnsShown', () => {
  it('lists the turns of a Surface Sketch with the main turn first', () => {
    expect(turnsShown(SURFACE_SKETCH).map(({ turn }) => turn)).toEqual([0, -1, 1]);
  });

  it('gives a sketch in a plane its main turn alone', () => {
    expect(turnsShown(TEST_SKETCH)).toEqual([MAIN_TURN]);
  });

  it('is what the lookup of a sketch gives, by turn', () => {
    expect(SURFACE_LOOKUP.turns).toEqual(turnsShown(SURFACE_SKETCH));
    expect(SURFACE_LOOKUP.turn(1)?.motion).toEqual([1, 0, 40, 0]);
    expect(SURFACE_LOOKUP.turn(2)).toBeNull();
    expect(TEST_LOOKUP.turn(0)).toBe(MAIN_TURN);
    expect(TEST_LOOKUP.turn(1)).toBeNull();
  });
});
