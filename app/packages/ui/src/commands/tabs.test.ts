// The panels of the tabs of the command toolbar: every command of a tab is in exactly one panel, each panel promotes a
// few of its commands, and the tabs list their panels in the order the registries name.
import { describe, expect, it } from 'vitest';

import { FEATURE_GROUP_ORDER, FEATURE_GROUP_PANELS, type FeatureGroup } from '../features/feature-module';
import { featurePanels, FEATURES } from '../features/registry';
import { DICTIONARIES, LOCALES, translate } from '../i18n/i18n';
import { SUBD_COMMANDS, SUBD_TAB_PANELS } from '../modes/subd/commands';
import { SUBD_TOOLS, TOOL_PANELS } from '../modes/subd/tool-registry';
import type { CommandTab } from '../ui-store';
import { MAX_PROMOTED } from './panel';
import { COMMAND_TAB_PANELS, commandById, commandsOnTab, tabCommands } from './registry';
import { FURTHER_NAMES_PREFIX, furtherNamesKey } from './search';

const TABS = [
  'features',
  'surfaces',
  'subd',
  'sketch',
  'evaluate',
  'assembly',
  'debug',
] as const satisfies readonly CommandTab[];

/** The group of the feature whose command is `id`. */
function groupOf(id: string): FeatureGroup | null {
  const owner = Object.values(FEATURES).find((module) => module.toolbar.includes(id));
  return owner === undefined ? null : owner.group;
}

/** The ids of the panels of a tab, in order. */
function panelIds(tab: CommandTab): readonly string[] {
  return COMMAND_TAB_PANELS[tab].map((entry) => entry.id);
}

/** The promoted commands of the panel `id` of a tab. */
function promotedOf(tab: CommandTab, id: string): readonly string[] {
  return COMMAND_TAB_PANELS[tab].find((entry) => entry.id === id)?.promoted ?? [];
}

/** The tab a command is listed under, among the tabs Features, Surfaces and SubD, while `current` is open. */
function tabOf(current: CommandTab, id: string): CommandTab | undefined {
  return tabCommands(['features', 'surfaces', 'subd'], current).find((entry) => entry.id === id)?.tab;
}

describe('the panels of the tabs of the command toolbar', () => {
  it.each(TABS)('lists every command of the %s tab in exactly one panel, in no empty section', (tab) => {
    const ids = commandsOnTab(tab);
    expect(ids.filter((id, at) => ids.indexOf(id) !== at)).toEqual([]);
    for (const entry of COMMAND_TAB_PANELS[tab]) {
      expect(entry.sections.filter((section) => section.length === 0)).toEqual([]);
    }
    for (const id of ids) {
      expect(commandById(id).id).toBe(id);
    }
  });

  it.each(TABS)('gives each panel of the %s tab its own id and a name in both languages', (tab) => {
    const ids = panelIds(tab);
    expect(ids.filter((id, at) => ids.indexOf(id) !== at)).toEqual([]);
    for (const entry of COMMAND_TAB_PANELS[tab]) {
      for (const locale of ['en', 'de'] as const) {
        expect(DICTIONARIES[locale][entry.label]).not.toBe('');
      }
    }
  });

  it.each(TABS)('promotes one to %s commands of each panel of the tab, each of its own commands', (tab) => {
    for (const entry of COMMAND_TAB_PANELS[tab]) {
      expect(entry.promoted.length).toBeGreaterThanOrEqual(1);
      expect(entry.promoted.length).toBeLessThanOrEqual(MAX_PROMOTED);
      for (const id of entry.promoted) {
        expect(entry.sections.flat()).toContain(id);
      }
    }
  });

  it('gives every feature on a tab a group, and none that is on no tab', () => {
    for (const module of Object.values(FEATURES)) {
      expect(module.group === null).toBe(module.tabs.length === 0);
      expect(module.toolbar.length > 0).toBe(module.tabs.length > 0);
    }
  });

  it('uses every group of features on a tab, and lists them in the order of the groups on both tabs of features', () => {
    for (const group of FEATURE_GROUP_ORDER) {
      expect(Object.values(FEATURES).some((module) => module.group === group)).toBe(true);
    }
    for (const tab of ['features', 'surfaces'] as const) {
      const groups = featurePanels(tab).map((entry) => groupOf(entry.sections.flat()[0] ?? ''));
      expect(groups).toEqual(FEATURE_GROUP_ORDER.filter((group) => groups.includes(group)));
      for (const entry of featurePanels(tab)) {
        expect(new Set(entry.sections.flat().map(groupOf)).size).toBe(1);
      }
    }
  });

  it('names for every group of features a panel that promotes commands of the group', () => {
    for (const group of FEATURE_GROUP_ORDER) {
      const members = Object.values(FEATURES)
        .filter((module) => module.group === group)
        .flatMap((module) => module.toolbar);
      for (const id of FEATURE_GROUP_PANELS[group].promoted) {
        expect(members).toContain(id);
      }
    }
  });

  it('lists the Features tab by panel: sketches, reference, creating, modifying, copies, combining, design, tools', () => {
    expect(panelIds('features')).toEqual([
      'sketches',
      'reference',
      'shapes',
      'modify',
      'copies',
      'combine',
      'design',
      'tools',
    ]);
    expect(promotedOf('features', 'design')).toEqual(['optimizeTopology']);
    expect(promotedOf('features', 'tools')).toEqual(['equations']);
    expect(promotedOf('features', 'sketches')).toEqual(['sketch']);
    expect(promotedOf('features', 'shapes')).toEqual(['extrude', 'revolve', 'sweep']);
    expect(promotedOf('features', 'modify')).toEqual(['fillet', 'chamfer', 'hollow']);
    expect(promotedOf('features', 'copies')).toEqual(['mirror', 'linearPattern', 'circularPattern']);
  });

  it('lists the Surfaces tab by panel, with the boundaries and what trims, knits and thickens sheets', () => {
    expect(panelIds('surfaces')).toEqual([
      'sketches',
      'reference',
      'shapes',
      'boundaries',
      'modify',
      'copies',
      'combine',
    ]);
    expect(promotedOf('surfaces', 'boundaries')).toEqual(['planarSurface', 'meowNurbs']);
    expect(promotedOf('surfaces', 'modify')).toEqual(['trimSurface', 'knit', 'thicken']);
  });

  it('lists the SubD tab in eight panels: the cage, creating, modifying, shaping, symmetry, selecting, display, inspecting', () => {
    expect(panelIds('subd')).toEqual(['cage', 'create', 'modify', 'shape', 'symmetry', 'select', 'display', 'inspect']);
    expect(promotedOf('subd', 'cage')).toEqual(['editSubd', 'finishSubd']);
    expect(promotedOf('subd', 'create')).toEqual(['subd.box', 'subd.sphere', 'subd.cylinder']);
    expect(promotedOf('subd', 'inspect')).toEqual(['subd.check']);
  });

  it('puts every tool of the SubD registry in one panel of the tab, in the order of the registry', () => {
    const tools = SUBD_TAB_PANELS.flatMap((entry) => entry.sections.flat()).filter((id) => id.startsWith('subd.'));
    for (const tool of SUBD_TOOLS) {
      expect(tools).toContain(`subd.${tool.id}`);
    }
    expect(TOOL_PANELS.flatMap((entry) => entry.sections.flat()).map((tool) => `subd.${tool.id}`)).toEqual(
      SUBD_TOOLS.map((tool) => `subd.${tool.id}`),
    );
  });

  it('keeps the commands that apply a tool and end it, and cancel the mode, off the bar: the corner of the view has them', () => {
    const listed = commandsOnTab('subd');
    for (const id of ['subd.apply', 'subd.endTool', 'cancelSubd']) {
      expect(SUBD_COMMANDS.some((entry) => entry.id === id) || id === 'cancelSubd').toBe(true);
      expect(listed).not.toContain(id);
    }
  });

  it('shows the display of the cage as one segmented control of its three states, and the kinds of elements beside the selection queries', () => {
    const display = COMMAND_TAB_PANELS.subd.find((entry) => entry.id === 'display');
    expect(display?.look).toBe('segmented');
    expect(display?.promoted).toEqual(['subd.displayBox', 'subd.displayBoth', 'subd.displaySmooth']);
    const select = COMMAND_TAB_PANELS.subd.find((entry) => entry.id === 'select');
    expect(select?.look).toBe('segmented');
    expect(select?.promoted).toEqual(['subd.kindVertices', 'subd.kindEdges', 'subd.kindFaces']);
    expect(select?.sections.flat().length).toBeGreaterThan(select?.promoted.length ?? 0);
    for (const entry of COMMAND_TAB_PANELS.subd.filter((candidate) => candidate.look === 'buttons')) {
      expect(entry.promoted.length).toBeGreaterThan(0);
    }
  });

  it('puts the commands of one kind in one panel of the Sketch tab', () => {
    const panels = COMMAND_TAB_PANELS.sketch;
    const holding = (id: string) => panels.findIndex((entry) => entry.sections.flat().includes(id));
    expect(holding('tool.line')).toBe(holding('tool.point'));
    expect(holding('tool.dimension')).toBe(holding('constraint.parallel'));
    expect(holding('showHandles')).toBe(holding('tool.trim'));
    expect(holding('construction')).toBe(holding('sketchComb'));
    expect(holding('convertEntities')).toBe(holding('intersectionPoints'));
  });

  it('lists every tool and every kind of constraint of the sketcher on the Sketch tab', () => {
    const listed = commandsOnTab('sketch');
    const known = new Set(listed);
    for (const id of ['tool.select', 'tool.line', 'tool.bridge', 'constraint.horizontal', 'constraint.onPlane']) {
      expect(known.has(id)).toBe(true);
    }
    expect(listed.filter((id) => id.startsWith('constraint.'))).toHaveLength(19);
  });

  it('lists a command that is on several tabs once, under the open tab if it is on it', () => {
    expect(tabCommands(['features', 'surfaces'], 'sketch').filter((entry) => entry.id === 'extrude')).toHaveLength(1);
    expect(tabOf('sketch', 'extrude')).toBe('features');
    expect(tabOf('surfaces', 'extrude')).toBe('surfaces');
    expect(tabOf('features', 'extrude')).toBe('features');
    expect(tabOf('surfaces', 'fillet')).toBe('features');
    expect(tabOf('features', 'subd.box')).toBe('subd');
  });

  it('lists the commands of the tabs it is given only, in the order of the tabs', () => {
    const ids = tabCommands(['evaluate', 'features'], 'features').map((entry) => entry.id);
    expect(ids.indexOf('measure')).toBeLessThan(ids.indexOf('sketch'));
    expect(ids).not.toContain('subd.box');
    expect(tabCommands([], 'features')).toEqual([]);
  });

  it('groups the Evaluate tab so that the analyses of the surface and the displays stay together', () => {
    expect(COMMAND_TAB_PANELS.evaluate.map((entry) => entry.sections)).toContainEqual([
      ['zebra', 'contours', 'sides', 'draftAnalysis', 'curvature', 'comb', 'continuity'],
    ]);
    expect(COMMAND_TAB_PANELS.evaluate.map((entry) => entry.sections)).toContainEqual([['appearance', 'xray']]);
  });
});

describe('the further names of the commands', () => {
  const keys = Object.keys(DICTIONARIES.en).filter((key) => key.startsWith(FURTHER_NAMES_PREFIX));

  it('belong to commands the search lists', () => {
    const listed = new Set(tabCommands(TABS, 'features').map(({ id }) => id));
    for (const key of keys) {
      const id = key.slice(FURTHER_NAMES_PREFIX.length);
      expect([id, listed.has(id)]).toEqual([id, true]);
      expect(furtherNamesKey(id)).toBe(key);
    }
    expect(furtherNamesKey('noSuchCommand')).toBeNull();
  });

  it('are names, each once, and none is the name of the command itself', () => {
    for (const locale of LOCALES) {
      for (const key of keys) {
        const id = key.slice(FURTHER_NAMES_PREFIX.length);
        const command = commandById(id);
        const names = (DICTIONARIES[locale] as Readonly<Record<string, string>>)[key]?.split(',') ?? [];
        const trimmed = names.map((name) => name.trim().toLowerCase());
        const own = translate(locale, command.searchLabel ?? command.label).toLowerCase();
        expect([locale, id, trimmed.filter((name) => name === '' || name === own)]).toEqual([locale, id, []]);
        expect([locale, id, new Set(trimmed).size]).toEqual([locale, id, trimmed.length]);
      }
    }
  });
});
