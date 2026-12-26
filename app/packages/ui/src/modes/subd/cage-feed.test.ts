// What the feed gives the viewer of the open cage, as the kernel reports it: the whole cage first, then only what
// changed, the surface, the display, the dimming and the emphasis; and the element a hit of the viewer is.
import { cageView, triangleMesh } from '@purrametric/protocol/testing';
import { CAGE_EDGE_CREASE, CAGE_VERTEX_CORNER } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { CageFeed } from './cage-feed';
import { edge, face, openCage, type OpenCage, vertex } from './subd.fixture';

/** The cage open and a feed on its viewer double, synced with it. */
async function fed() {
  const context = await openCage();
  const feed = new CageFeed(context.viewer);
  const sync = () => feed.sync(context.app.store.getState().subd);
  sync();
  return { ...context, feed, sync };
}

/** An edit of the kernel double, which reports what the double has `next`. */
async function edited(context: OpenCage): Promise<void> {
  await context.app.actions.editSubd([]);
}

describe('the cage as first shown', () => {
  it('is the arrays of the elements, with the place of an element as its id, and a surface on the cage faces', async () => {
    const { viewer } = await fed();
    expect(viewer.cage?.vertices.ids).toEqual(Uint32Array.from([0, 1, 2, 3, 4, 5]));
    expect(viewer.cage?.faces.ids).toEqual(Uint32Array.from([0, 1]));
    expect(viewer.cage?.faces.offsets).toEqual(Uint32Array.from([0, 4, 8]));
    expect(viewer.subdSurface).toHaveLength(1);
    expect(viewer.cageDisplay).toBe('both');
    expect(viewer.surfaceDimmed).toBe(false);
  });

  it('marks the boundary edges and leaves the one between the quads smooth', async () => {
    const { viewer } = await fed();
    const kinds = [...(viewer.cage?.edges.kinds ?? [])];
    expect(kinds).toHaveLength(7);
    expect(kinds.filter((kind) => kind === 0)).toHaveLength(1);
  });

  it('turns a hit back into the element, and a hit of an id the cage lacks into none', async () => {
    const { feed } = await fed();
    expect(feed.elementOf('cageFace', 1)).toEqual(face(2));
    expect(feed.elementOf('cageVertex', 0)).toEqual(vertex(1));
    expect(feed.elementOf('cageEdge', 0)).toEqual(edge(1));
    expect(feed.elementOf('cageEdge', 99)).toBeNull();
  });
});

describe('a change of the cage', () => {
  it('that only moves vertices or changes tags is given as changes, by index, and sets nothing anew', async () => {
    const context = await fed();
    context.kernel.next = {
      vertices: {
        numbers: Uint32Array.from([2]),
        images: new Uint32Array(1),
        positions: Float32Array.from([100, 0, 7]),
        flags: Uint32Array.from([1]),
      },
    };
    const before = context.viewer.cage;
    await edited(context);
    context.sync();
    expect(context.viewer.cage).toBe(before);
    const [changes] = context.viewer.cageChanges;
    expect(changes?.moved?.indices).toEqual(Uint32Array.from([1]));
    expect(changes?.moved?.positions).toEqual(Float32Array.from([100, 0, 7]));
    expect(changes?.vertexFlags?.indices).toEqual(Uint32Array.from([1]));
    expect(changes?.vertexFlags?.flags).toEqual(Uint8Array.from([CAGE_VERTEX_CORNER]));
  });

  it('of an edge crease is given as the tag of the edge', async () => {
    const context = await fed();
    context.kernel.next = {
      edges: {
        numbers: Uint32Array.from([1]),
        images: new Uint32Array(1),
        vertices: Uint32Array.from([1, 2]),
        vertexImages: new Uint32Array(2),
        sharpness: Float32Array.from([2]),
        flags: Uint32Array.from([1]),
      },
    };
    await edited(context);
    context.sync();
    const [changes] = context.viewer.cageChanges;
    expect(changes?.edgeTags?.kinds).toEqual(Uint8Array.from([CAGE_EDGE_CREASE]));
    expect(changes?.edgeTags?.sharpness[0]).toBeCloseTo(0.5);
  });

  it('that removes a face sets the cage and the surface anew', async () => {
    const context = await fed();
    const whole = cageView(
      [
        [0, 0, 0],
        [100, 0, 0],
        [200, 0, 0],
        [0, 100, 0],
        [100, 100, 0],
        [200, 100, 0],
      ],
      [[1, 2, 5, 4]],
    );
    context.kernel.next = { ...whole, reset: true, surface: [triangleMesh(8)], removedSurface: [7] };
    await edited(context);
    context.sync();
    expect(context.viewer.cage?.faces.ids).toEqual(Uint32Array.from([0]));
    expect(context.viewer.subdSurface?.[0]?.id).toBe(8);
  });
});

describe('an empty cage', () => {
  it('is none for the viewer, however often a request that changes nothing answers with it', async () => {
    const context = await fed();
    context.kernel.next = { ...cageView([], []), reset: true, surface: [], removedSurface: [7] };
    await edited(context);
    context.sync();
    expect(context.viewer.cage).toBeNull();
    await edited(context);
    context.sync();
    expect(context.viewer.cage).toBeNull();
    expect(context.viewer.cageChanges).toEqual([]);
  });
});

describe('what is shown beside the cage', () => {
  it('dims the surface while the cage cannot be converted, and shows it again after', async () => {
    const context = await fed();
    context.kernel.conversionError = { code: 'Subd.Test', elements: [], names: [], numbers: [] };
    await edited(context);
    context.sync();
    expect(context.viewer.surfaceDimmed).toBe(true);
    context.kernel.conversionError = null;
    await edited(context);
    context.sync();
    expect(context.viewer.surfaceDimmed).toBe(false);
  });

  it('gives the selected and the hovered elements to the viewer by their places', async () => {
    const context = await fed();
    context.app.actions.setSubdSelection([face(2), vertex(1)]);
    context.app.actions.setSubdHover([edge(3)]);
    context.sync();
    expect([...(context.viewer.cageEmphasis?.selected.faces ?? [])]).toEqual([1]);
    expect([...(context.viewer.cageEmphasis?.selected.vertices ?? [])]).toEqual([0]);
    expect([...(context.viewer.cageEmphasis?.hovered.edges ?? [])]).toEqual([2]);
  });

  it('changes the display of the viewer with the choice', async () => {
    const context = await fed();
    context.app.actions.setSubdDisplay('smooth');
    context.sync();
    expect(context.viewer.cageDisplay).toBe('smooth');
  });

  it('removes everything from the view when no cage is open', async () => {
    const context = await fed();
    context.feed.sync(null);
    expect(context.viewer.cage).toBeNull();
    expect(context.viewer.subdSurface).toBeNull();
    expect(context.feed.elementOf('cageFace', 0)).toBeNull();
  });
});

describe('the influence of the selection', () => {
  it('is given as the shares that changed, and again in full where the cage is given anew', async () => {
    const { feed, viewer, app, kernel, sync } = await fed();
    feed.setInfluence(new Map([[2, 0.25]]));
    expect(viewer.cageChanges.at(-1)?.influence).toEqual({
      indices: Uint32Array.from([1]),
      weights: Float32Array.from([0.25]),
    });
    const given = viewer.cageChanges.length;
    feed.setInfluence(new Map([[2, 0.25]]));
    expect(viewer.cageChanges).toHaveLength(given);
    feed.setInfluence(
      new Map([
        [2, 0.25],
        [3, 0.1],
      ]),
    );
    expect(viewer.cageChanges.at(-1)?.influence?.indices).toEqual(Uint32Array.from([2]));
    // A face taken away is another cage for the viewer.
    kernel.next = { removed: [face(2)] };
    await app.actions.editSubd([]);
    sync();
    expect(viewer.cageChanges.at(-1)?.influence?.indices).toEqual(Uint32Array.from([1, 2]));
    feed.setInfluence(null);
    expect(viewer.cageChanges.at(-1)?.influence?.weights).toEqual(Float32Array.from([0, 0]));
  });
});

describe('the look back', () => {
  it('gives the viewer the shape before the last change, and the cage as it is afterwards', async () => {
    const context = await fed();
    context.kernel.next = {
      vertices: {
        numbers: Uint32Array.from([2]),
        images: new Uint32Array(1),
        positions: Float32Array.from([100, 0, 7]),
        flags: Uint32Array.from([0]),
      },
    };
    await edited(context);
    context.sync();
    context.app.actions.lookBackSubd(true);
    context.sync();
    expect(context.viewer.cageChanges.at(-1)?.moved?.positions).toEqual(Float32Array.from([100, 0, 0]));
    context.app.actions.lookBackSubd(false);
    context.sync();
    expect(context.viewer.cageChanges.at(-1)?.moved?.positions).toEqual(Float32Array.from([100, 0, 7]));
  });
});
