// The manipulator on the kernel double and the viewer double, which sees one millimetre as one pixel from above: a drag
// of an arrow changes the amount of the Transform tool at every step, the kernel is asked to preview it, and the release
// applies it as one edit.
import { describe, expect, it, vi } from 'vitest';

import type { PointerInput } from '../controller';
import { createManipulator, NEUTRAL_AMOUNT } from './manipulator-controller';
import { face, openCage, type OpenCage } from './subd.fixture';
import { followPreview } from './tool-run';

/** A pointer event of the primary button at a position of the screen. */
const at = (x: number, y: number, behind = false): PointerInput => ({
  screen: { x, y },
  button: 0,
  toggle: false,
  suppressSnap: false,
  behind,
});

/** Where the arrow along x of a manipulator at the centre of the first face is grabbed: on its shaft. */
const GRAB = { x: 50 + 0.75 * 90, y: -50 } as const;

/** The mode open with the first face selected, and a manipulator at its centre. */
async function selected(): Promise<OpenCage & { readonly manipulator: ReturnType<typeof createManipulator> }> {
  const context = await openCage();
  const manipulator = createManipulator(context.app, context.viewer);
  followPreview(context.app);
  context.app.actions.setSubdSelection([face(1)]);
  return { ...context, manipulator };
}

/** The values of the tool the store holds. */
function values(context: OpenCage) {
  return context.app.store.getState().subd?.tool?.values;
}

describe('a drag of an arrow', () => {
  it('is not taken where no handle is, and is where one is', async () => {
    const { manipulator } = await selected();
    expect(manipulator.takes({ x: 5000, y: 5000 })).toBe(false);
    expect(manipulator.takes(GRAB)).toBe(true);
    expect(manipulator.pointerDown(at(5000, 5000))).toBe(false);
  });

  it('is not offered without a selection', async () => {
    const context = await openCage();
    const manipulator = createManipulator(context.app, context.viewer);
    expect(manipulator.takes(GRAB)).toBe(false);
  });

  it('moves along the axis by the distance of the pointer in mm, with the Transform tool chosen by the press', async () => {
    const context = await selected();
    const { manipulator } = context;
    expect(manipulator.pointerDown(at(GRAB.x, GRAB.y))).toBe(true);
    expect(manipulator.dragging()).toBe(true);
    expect(context.app.store.getState().subd?.tool?.id).toBe('transform');
    expect(values(context)).toMatchObject(NEUTRAL_AMOUNT);
    manipulator.pointerMove(at(GRAB.x + 10, GRAB.y));
    expect(values(context)).toMatchObject({ moveX: 10, moveY: 0, moveZ: 0 });
    manipulator.pointerMove(at(GRAB.x + 25, GRAB.y + 30));
    // Across the axis changes nothing.
    expect(values(context)).toMatchObject({ moveX: 25, moveY: 0, moveZ: 0 });
  });

  it('asks the kernel for a preview of the amount, from the state before the drag, and applies it once on release', async () => {
    const context = await selected();
    const { manipulator, transport } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    await vi.waitFor(() => expect(transport.requestsOf('previewSubd').length).toBeGreaterThan(0));
    const preview = transport.requestsOf('previewSubd').at(-1);
    expect(preview?.ops[0]).toMatchObject({ type: 'transform', motion: { type: 'translation', offset: [20, 0, 0] } });
    expect(transport.requestsOf('editSubd')).toHaveLength(0);
    manipulator.pointerUp();
    await vi.waitFor(() => expect(transport.requestsOf('editSubd')).toHaveLength(1));
    expect(transport.requestsOf('editSubd')[0]?.ops[0]).toMatchObject({
      type: 'transform',
      motion: { type: 'translation', offset: [20, 0, 0] },
    });
    expect(manipulator.dragging()).toBe(false);
    await vi.waitFor(() => expect(values(context)).toMatchObject(NEUTRAL_AMOUNT));
  });

  it('is given up by Escape without an edit, and the amount returns to none', async () => {
    const context = await selected();
    const { manipulator, transport } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    expect(manipulator.cancel()).toBe(true);
    expect(manipulator.cancel()).toBe(false);
    expect(values(context)).toMatchObject(NEUTRAL_AMOUNT);
    manipulator.pointerUp();
    expect(transport.requestsOf('editSubd')).toHaveLength(0);
  });

  it('is given up where the pointer leaves the view', async () => {
    const context = await selected();
    const { manipulator } = context;
    manipulator.pointerDown(at(GRAB.x, GRAB.y));
    manipulator.pointerMove(at(GRAB.x + 20, GRAB.y));
    manipulator.pointerLeave();
    expect(manipulator.dragging()).toBe(false);
    expect(values(context)).toMatchObject(NEUTRAL_AMOUNT);
  });

  it('with Alt extrudes the faces by a distance of zero first, as an edit of its own, and drags what was made', async () => {
    const context = await selected();
    const { manipulator, transport } = context;
    // The extrusion leaves the new faces selected, as the kernel does.
    context.kernel.leaves = [face(1)];
    expect(manipulator.pointerDown(at(GRAB.x, GRAB.y, true))).toBe(true);
    await vi.waitFor(() => expect(transport.requestsOf('editSubd')).toHaveLength(1));
    expect(transport.requestsOf('editSubd')[0]?.ops[0]).toMatchObject({ type: 'extrudeFaces', distance: 0 });
    await vi.waitFor(() => expect(manipulator.dragging()).toBe(true));
  });
});

describe('a drag of the box in the centre', () => {
  it('scales along every axis by the ratio of the distances of the pointer from the centre', async () => {
    const context = await selected();
    const { manipulator } = context;
    // The centre of the first face lies at (50, -50) on the screen; grab the box a few pixels off it.
    manipulator.pointerDown(at(50 + 5, -50));
    manipulator.pointerMove(at(50 + 10, -50));
    expect(values(context)).toMatchObject({ scaleX: 2, scaleY: 2, scaleZ: 2 });
  });
});
