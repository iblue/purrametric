import { describe, expect, it } from 'vitest';

import { RECENT_COMMANDS_KEY, recentCommand, withRecentCommand } from './commands/recent-commands';
import { MemoryPreferences } from './components/shell.fixture';
import {
  createUiStore,
  DEFAULT_PANELS,
  initialLocale,
  initialPanelSizes,
  initialRecentCommands,
  isFeatureTab,
  keepRecentCommands,
  LOCALE_KEY,
  PANEL_KEYS,
  pageConfirmed,
  type Preferences,
  resizePanel,
  shadowsShown,
  type Unwrapped,
  withCommandTab,
} from './ui-store';

describe('the tabs of the command toolbar', () => {
  it('start on Features, where new features build solids', () => {
    const { commandTab, featureTab } = createUiStore('en').getState();
    expect([commandTab, featureTab]).toEqual(['features', 'features']);
  });

  it('keep the tab of features the user chose last while another tab is in front', () => {
    const ui = createUiStore('en');
    expect((['features', 'surfaces', 'sketch', 'evaluate', 'assembly', 'debug'] as const).filter(isFeatureTab)).toEqual(
      ['features', 'surfaces'],
    );
    ui.setState(withCommandTab('surfaces'));
    expect(ui.getState()).toMatchObject({ commandTab: 'surfaces', featureTab: 'surfaces' });
    ui.setState(withCommandTab('sketch'));
    expect(ui.getState()).toMatchObject({ commandTab: 'sketch', featureTab: 'surfaces' });
    ui.setState(withCommandTab('evaluate'));
    expect(ui.getState()).toMatchObject({ commandTab: 'evaluate', featureTab: 'surfaces' });
    ui.setState(withCommandTab('features'));
    expect(ui.getState()).toMatchObject({ commandTab: 'features', featureTab: 'features' });
  });
});

describe('panel sizes', () => {
  it('start from the style without stored sizes, and from a stored positive size', () => {
    const preferences = new MemoryPreferences();
    expect(initialPanelSizes(null)).toEqual(DEFAULT_PANELS);
    expect(initialPanelSizes(preferences)).toEqual(DEFAULT_PANELS);
    preferences.write(PANEL_KEYS.leftWidth, '320');
    preferences.write(PANEL_KEYS.sourceHeight, 'tall');
    expect(initialPanelSizes(preferences)).toEqual({ leftWidth: 320, sourceHeight: null });
    preferences.write(PANEL_KEYS.leftWidth, '-5');
    expect(initialPanelSizes(preferences).leftWidth).toBeNull();
  });

  it('count a storage that keeps nothing as empty, and keep a size in the state without it', () => {
    const refusing: Preferences = { read: () => null, write: () => false };
    expect(initialPanelSizes(refusing)).toEqual(DEFAULT_PANELS);
    const ui = createUiStore('en');
    resizePanel(ui, refusing, 'sourceHeight', 240);
    expect(ui.getState().panels).toEqual({ leftWidth: null, sourceHeight: 240 });
  });

  it('keep a resized panel in the state and across reloads', () => {
    const preferences = new MemoryPreferences();
    const ui = createUiStore('en', initialPanelSizes(preferences));
    resizePanel(ui, preferences, 'leftWidth', 350);
    expect(ui.getState().panels.leftWidth).toBe(350);
    expect(initialPanelSizes(preferences).leftWidth).toBe(350);
  });
});

describe('the recent commands of the panels', () => {
  it('start empty without stored ones, and from stored ones that have the shape', () => {
    const preferences = new MemoryPreferences();
    expect(initialRecentCommands(null)).toEqual({});
    expect(initialRecentCommands(preferences)).toEqual({});
    preferences.write(RECENT_COMMANDS_KEY, JSON.stringify({ subd: { create: 'subd.torus' } }));
    expect(recentCommand(initialRecentCommands(preferences), 'subd', 'create')).toBe('subd.torus');
    preferences.write(RECENT_COMMANDS_KEY, '{"subd": 3}');
    expect(initialRecentCommands(preferences)).toEqual({});
  });

  it('are kept across reloads whenever they change, until kept no more', () => {
    const preferences = new MemoryPreferences();
    const ui = createUiStore('en');
    const stop = keepRecentCommands(ui, preferences);
    expect(preferences.read(RECENT_COMMANDS_KEY)).toBeNull();
    ui.setState({ recentCommands: withRecentCommand(ui.getState().recentCommands, 'sketch', 'draw', 'tool.arc') });
    expect(recentCommand(initialRecentCommands(preferences), 'sketch', 'draw')).toBe('tool.arc');
    stop();
    ui.setState({ recentCommands: withRecentCommand(ui.getState().recentCommands, 'sketch', 'draw', 'tool.slot') });
    expect(recentCommand(initialRecentCommands(preferences), 'sketch', 'draw')).toBe('tool.arc');
  });

  it('start the store with the ones it is given, and keep nothing in a page whose storage refuses', () => {
    const ui = createUiStore('en', DEFAULT_PANELS, null, undefined, { features: { shapes: 'loft' } });
    expect(recentCommand(ui.getState().recentCommands, 'features', 'shapes')).toBe('loft');
    const refusing: Preferences = { read: () => null, write: () => false };
    keepRecentCommands(ui, refusing);
    ui.setState({ recentCommands: withRecentCommand(ui.getState().recentCommands, 'features', 'shapes', 'hole') });
    expect(recentCommand(ui.getState().recentCommands, 'features', 'shapes')).toBe('hole');
  });
});

describe('initialLocale', () => {
  it('takes the stored language if it is one of ours, else the one the browser prefers', () => {
    const preferences = new MemoryPreferences();
    expect(initialLocale(null, ['en-US'])).toBe('en');
    expect(initialLocale(preferences, ['fr', 'de-AT'])).toBe('de');
    preferences.write(LOCALE_KEY, 'en');
    expect(initialLocale(preferences, ['de'])).toBe('en');
    preferences.write(LOCALE_KEY, 'fr');
    expect(initialLocale(preferences, ['de'])).toBe('de');
  });
});

describe('shadowsShown', () => {
  const camera = { orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 10 } as const;

  it('is the share of the flat while the shadows fade or rest there', () => {
    for (const shadows of [0, 0.4, 1]) {
      const unwrapped: Unwrapped = { camera, shown: { kind: 'flat', shadows, fading: 'in' }, strain: null };
      expect(shadowsShown(unwrapped)).toBe(shadows);
    }
  });

  it('is whole wrapped and while the Faces move', () => {
    expect(shadowsShown(null)).toBe(1);
    expect(shadowsShown({ camera, shown: { kind: 'moving', toward: 'flat', stage: null }, strain: null })).toBe(1);
  });
});

describe('the confirmation of a page', () => {
  it('lets a page be applied that asks nothing or whose question the user confirmed', () => {
    expect(pageConfirmed({ pageConfirmation: null })).toBe(true);
    expect(pageConfirmed({ pageConfirmation: { key: '10:copy', confirmed: false } })).toBe(false);
    expect(pageConfirmed({ pageConfirmation: { key: '10:copy', confirmed: true } })).toBe(true);
  });

  it('starts with no question and an empty clipboard', () => {
    const state = createUiStore('en').getState();
    expect(state.pageConfirmation).toBeNull();
    expect(state.clipboard).toBeNull();
  });
});
