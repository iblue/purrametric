// The groups of the tabs of the command toolbar: every command of a tab is in exactly one group, no group is empty, and
// the tabs list their groups in the order the registries name.
import { describe, expect, it } from 'vitest';

import { FEATURE_GROUP_ORDER, type FeatureGroup } from '../features/feature-module';
import { featureGroups, FEATURES } from '../features/registry';
import { SUBD_TAB_GROUPS } from '../modes/subd/commands';
import { TOOL_GROUPS } from '../modes/subd/tool-registry';
import type { CommandTab } from '../ui-store';
import { SEPARATOR } from './command';
import { COMMAND_TAB_GROUPS, COMMAND_TABS, commandById } from './registry';

const TABS = ['features', 'surfaces', 'subd', 'sketch', 'evaluate', 'debug'] as const satisfies readonly CommandTab[];

/** The group of the feature whose command is `id`. */
function groupOf(id: string): FeatureGroup | null {
  const owner = Object.values(FEATURES).find((module) => module.toolbar.includes(id));
  return owner === undefined ? null : owner.group;
}

describe('the groups of the tabs of the command toolbar', () => {
  it.each(TABS)('lists every command of the %s tab in exactly one group, and no group is empty', (tab) => {
    const groups = COMMAND_TAB_GROUPS[tab];
    expect(groups.filter((group) => group.length === 0)).toEqual([]);
    const ids = groups.flat();
    expect(ids.filter((id, at) => ids.indexOf(id) !== at)).toEqual([]);
    for (const id of ids) {
      expect(commandById(id).id).toBe(id);
    }
  });

  it.each(TABS)('separates the groups of the %s tab, and only them', (tab) => {
    const list = COMMAND_TABS[tab];
    expect(list.filter((id) => id === SEPARATOR)).toHaveLength(COMMAND_TAB_GROUPS[tab].length - 1);
    expect(list.filter((id) => id !== SEPARATOR)).toEqual(COMMAND_TAB_GROUPS[tab].flat());
    expect(list[0]).not.toBe(SEPARATOR);
    expect(list.at(-1)).not.toBe(SEPARATOR);
    expect(list.some((id, at) => id === SEPARATOR && list[at + 1] === SEPARATOR)).toBe(false);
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
      const groups = featureGroups(tab).map((commands) => groupOf(commands[0] ?? ''));
      expect(groups).toEqual(FEATURE_GROUP_ORDER.filter((group) => groups.includes(group)));
      for (const commands of featureGroups(tab)) {
        expect(new Set(commands.map(groupOf)).size).toBe(1);
      }
    }
  });

  it('lists the Features tab by group: sketches, reference geometry, shapes, edges, shell, copies, combining', () => {
    expect(featureGroups('features')).toEqual([
      ['sketch', 'spatialSketch', 'surfaceSketch'],
      ['plane', 'constructionPoint', 'helix'],
      ['extrude', 'revolve', 'sweep', 'loft', 'hole'],
      ['fillet', 'chamfer'],
      ['hollow'],
      ['mirror', 'linearPattern', 'circularPattern', 'transform'],
      ['boolean', 'deleteFace', 'deleteBody', 'splitLine'],
    ]);
  });

  it('lists the SubD tab by group: the primitives together, then creating from curves, topology, shape, creases, symmetry, selection, display, check', () => {
    const [edit, finish, primitives, fromOthers, topology, ...rest] = SUBD_TAB_GROUPS;
    expect(edit).toEqual(['editSubd']);
    expect(finish).toEqual(['finishSubd']);
    expect(primitives).toEqual([
      'subd.box',
      'subd.plane',
      'subd.disc',
      'subd.cylinder',
      'subd.cone',
      'subd.sphere',
      'subd.quadball',
      'subd.torus',
    ]);
    expect(fromOthers).toEqual([
      'subd.extrudeCurves',
      'subd.revolve',
      'subd.sweep',
      'subd.pipe',
      'subd.loft',
      'subd.fromFaces',
      'subd.importMesh',
    ]);
    expect(topology?.[0]).toBe('subd.face');
    expect(rest.map((group) => group[0])).toEqual([
      'subd.transform',
      'subd.crease',
      'subd.mirrorSymmetry',
      'subd.kindVertices',
      'subd.displayBox',
      'subd.check',
    ]);
    expect(rest.at(-1)).toEqual(['subd.check', 'subd.exportCage', 'subd.exportSurface']);
    expect(TOOL_GROUPS.flat().map((tool) => `subd.${tool.id}`)).toEqual(
      SUBD_TAB_GROUPS.slice(2, 2 + TOOL_GROUPS.length).flat(),
    );
  });

  it('groups the Sketch tab so that commands of one kind stay together', () => {
    const groups = COMMAND_TAB_GROUPS.sketch;
    const holding = (id: string) => groups.findIndex((group) => group.includes(id));
    expect(holding('tool.line')).toBe(holding('tool.point'));
    expect(holding('tool.dimension')).toBe(holding('constraint.parallel'));
    expect(holding('showHandles')).toBe(holding('convertSpline'));
    expect(holding('strainTint')).toBe(holding('sketchComb'));
    expect(holding('tool.trim')).toBe(holding('tool.bridge'));
  });

  it('groups the Evaluate tab so that the analyses of the surface and the displays stay together', () => {
    expect(COMMAND_TAB_GROUPS.evaluate).toContainEqual(['zebra', 'draft', 'curvature', 'comb', 'continuity']);
    expect(COMMAND_TAB_GROUPS.evaluate).toContainEqual(['appearance', 'xray']);
  });
});
