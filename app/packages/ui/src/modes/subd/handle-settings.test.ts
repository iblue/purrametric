// The settings of the handle: how a stored text is read back, what they are for the tool Transform and for the kernel, and
// that they are kept.
import { describe, expect, it } from 'vitest';

import { MemoryPreferences } from '../../components/shell.fixture';
import { createUiStore, initialHandleSettings, keepHandleSettings } from '../../ui-store';
import {
  DEFAULT_HANDLE_SETTINGS,
  HANDLE_SETTINGS_KEY,
  type HandleSettings,
  isSoft,
  parseHandleSettings,
  sameSettings,
  settingsOfValues,
  softSelectionOf,
  valuesOfSettings,
} from './handle-settings';
import { defaultValues } from './tool';
import { DEFAULT_REACH, DEFAULT_RINGS, RINGS_MAX, TRANSFORM_TOOL } from './tools-shape';

/** Settings that differ from the default in every field. */
const CHOSEN: HandleSettings = {
  space: 'view',
  softness: { reach: 'length', rings: 3, length: 7.5, falloff: 'bulge' },
};

describe('the settings of the handle', () => {
  it('are the default where nothing or nothing of ours is stored', () => {
    for (const text of [null, '{', 'null', '3', '[1]', '{}']) {
      expect(parseHandleSettings(text)).toEqual(DEFAULT_HANDLE_SETTINGS);
    }
  });

  it('are read back as they were stored, and every invalid one is its default alone', () => {
    expect(parseHandleSettings(JSON.stringify(CHOSEN))).toEqual(CHOSEN);
    expect(parseHandleSettings(JSON.stringify({ ...CHOSEN, space: 'sideways' }))).toEqual({
      ...CHOSEN,
      space: DEFAULT_HANDLE_SETTINGS.space,
    });
    const { reach, rings, length, falloff } = DEFAULT_HANDLE_SETTINGS.softness;
    const invalid = [
      [{ reach: 'far' }, { reach }],
      [{ rings: -1 }, { rings }],
      [{ rings: 1.5 }, { rings }],
      [{ rings: RINGS_MAX + 1 }, { rings }],
      [{ length: -1 }, { length }],
      [{ length: null }, { length }],
      [{ falloff: 'steep' }, { falloff }],
    ] as const;
    for (const [stored, read] of invalid) {
      const text = JSON.stringify({ ...CHOSEN, softness: { ...CHOSEN.softness, ...stored } });
      expect(parseHandleSettings(text).softness).toEqual({ ...CHOSEN.softness, ...read });
    }
  });

  it('are kept while they are followed', () => {
    const preferences = new MemoryPreferences();
    const ui = createUiStore('en');
    const stop = keepHandleSettings(ui, preferences);
    ui.setState({ handleSettings: CHOSEN });
    expect(preferences.read(HANDLE_SETTINGS_KEY)).toBe(JSON.stringify(CHOSEN));
    expect(initialHandleSettings(preferences)).toEqual(CHOSEN);
    stop();
    ui.setState({ handleSettings: DEFAULT_HANDLE_SETTINGS });
    expect(initialHandleSettings(preferences)).toEqual(CHOSEN);
    expect(initialHandleSettings(null)).toEqual(DEFAULT_HANDLE_SETTINGS);
  });

  it('are values of the tool Transform and are found in them again', () => {
    expect(settingsOfValues({ ...defaultValues(TRANSFORM_TOOL), ...valuesOfSettings(CHOSEN) })).toEqual(CHOSEN);
    // Without softness the switch is off, and the amounts are those the page of the tool starts with.
    const off = valuesOfSettings(DEFAULT_HANDLE_SETTINGS);
    expect(off).toMatchObject({ soft: false, rings: DEFAULT_RINGS, reachLength: DEFAULT_REACH });
    expect(settingsOfValues(off)).toEqual(DEFAULT_HANDLE_SETTINGS);
  });

  it('are the same for values that differ in the motion alone', () => {
    const values = { ...defaultValues(TRANSFORM_TOOL), ...valuesOfSettings(CHOSEN) };
    expect(sameSettings(values, { ...values, moveX: 5 })).toBe(true);
    expect(sameSettings(values, { ...values, space: 'world' })).toBe(false);
  });
});

describe('the softness', () => {
  it('is a soft selection of the kernel by the amount in use, and none at 0', () => {
    expect(isSoft(CHOSEN.softness)).toBe(true);
    expect(softSelectionOf(CHOSEN)).toEqual({ reach: { type: 'length', value: 7.5 }, falloff: 'bulge' });
    const rings: HandleSettings = { ...CHOSEN, softness: { ...CHOSEN.softness, reach: 'rings' } };
    expect(softSelectionOf(rings)).toEqual({ reach: { type: 'rings', count: 3 }, falloff: 'bulge' });
    const none: HandleSettings = { ...CHOSEN, softness: { ...CHOSEN.softness, length: 0 } };
    expect(isSoft(none.softness)).toBe(false);
    expect(softSelectionOf(none)).toBeNull();
  });
});
