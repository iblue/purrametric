// The influence of the selection on the kernel double: when the kernel is asked for it, and what is passed on.
import { settle } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import { DEFAULT_HANDLE_SETTINGS, type HandleSettings } from './handle-settings';
import { followInfluence, type Influence } from './influence';
import { face, openCage, vertex } from './subd.fixture';
import { defaultValues } from './tool';
import { toolById } from './tool-registry';

/** The settings of the handle with a softness of some rings. */
const rings = (count: number): HandleSettings => ({
  ...DEFAULT_HANDLE_SETTINGS,
  softness: { ...DEFAULT_HANDLE_SETTINGS.softness, rings: count },
});

/** The cage open and followed, with what was passed on. */
async function followed() {
  const context = await openCage();
  const passed: (Influence | null)[] = [];
  const stop = followInfluence(context.app, context.ui, (influence) => passed.push(influence));
  const asked = () => context.transport.requestsOf('subdInfluence');
  return { ...context, passed, stop, asked };
}

describe('the influence of the selection', () => {
  it('is not asked for without a selection or without softness', async () => {
    const { app, ui, asked, passed } = await followed();
    app.actions.setSubdSelection([vertex(1)]);
    app.actions.setSubdSelection([]);
    ui.setState({ handleSettings: rings(2) });
    await settle();
    expect(asked()).toHaveLength(0);
    expect(passed).toEqual([]);
  });

  it('is asked for once for a selection and a softness, and passed on as the kernel answers it', async () => {
    const { app, ui, asked, passed, kernel } = await followed();
    app.actions.setSubdSelection([vertex(1)]);
    ui.setState({ handleSettings: rings(2) });
    app.actions.setSubdHover([face(1)]);
    await settle();
    expect(asked()).toHaveLength(1);
    expect(asked()[0]).toMatchObject({
      elements: [vertex(1)],
      soft: { reach: { type: 'rings', count: 2 }, falloff: 'smooth' },
    });
    expect(passed).toEqual([kernel.influence]);
    // Another softness and another selection are asked for anew.
    ui.setState({ handleSettings: rings(3) });
    app.actions.setSubdSelection([face(2)]);
    await settle();
    expect(asked()).toHaveLength(3);
  });

  it('goes at once with the softness, the selection or the choice of another tool', async () => {
    const { app, ui, passed } = await followed();
    const shown = async () => {
      app.actions.setSubdSelection([face(1)]);
      app.actions.setSubdTool(null);
      ui.setState({ handleSettings: rings(1) });
      await settle();
      expect(passed.at(-1)).not.toBeNull();
    };
    await shown();
    ui.setState({ handleSettings: DEFAULT_HANDLE_SETTINGS });
    expect(passed.at(-1)).toBeNull();
    await shown();
    app.actions.setSubdSelection([]);
    expect(passed.at(-1)).toBeNull();
    await shown();
    app.actions.setSubdTool({ id: 'extrude', values: defaultValues(toolById('extrude')), selective: true });
    expect(passed.at(-1)).toBeNull();
  });

  it('is that of before the drag during a preview, and asked for anew after an edit', async () => {
    const { app, ui, asked } = await followed();
    app.actions.setSubdSelection([face(1)]);
    ui.setState({ handleSettings: rings(1) });
    await settle();
    await app.actions.previewSubd([]);
    await settle();
    expect(asked()).toHaveLength(1);
    await app.actions.endSubdPreview();
    await settle();
    const before = asked().length;
    app.actions.setSubdSelection([face(1)]);
    await app.actions.editSubd([]);
    app.actions.setSubdSelection([face(1)]);
    await settle();
    expect(asked().length).toBeGreaterThan(before);
  });

  it('passes nothing on once it is stopped', async () => {
    const { app, ui, passed, stop } = await followed();
    app.actions.setSubdSelection([face(1)]);
    ui.setState({ handleSettings: rings(1) });
    stop();
    await settle();
    expect(passed).toEqual([]);
  });
});
