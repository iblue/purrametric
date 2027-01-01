import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import {
  composeView,
  EMPTY_VIEW,
  type FaceMesh,
  type FeatureSpec,
  PROTOCOL_VERSION,
  type Revived,
} from '@purrametric/protocol';
import { type AppState, createApp, memoryFonts, memoryLibrary, named } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { currentCommandContext, ariaKeyShortcuts, matches, shortcutText } from '../commands/command';
import type { UiEnvironment } from '../commands/command';
import { createUiStore } from '../ui-store';
import { COMMANDS, commandById, commandsOnTab, featureMenu } from '../commands/registry';
import { dimensionBatch } from '../components/DimensionEditor';
import {
  DEFAULT_OFFSET,
  type DimensionDraft,
  dimensionExpressionOps,
  existingDimension,
  existingOffsetDraft,
  offsetDraft,
} from '../modes/sketch/dimensions';
import { type MessageKey, type MessageParams, translate } from '../i18n/i18n';

import {
  awaitedEnds,
  DEFAULT_EXTRUDE_LENGTH,
  directionShown,
  directionShownAtLength,
  endFieldId,
  endKind,
  extentKind,
  newExtrude,
  offsetOf,
  optionsFor,
  withExtentKind,
  withExtent,
  withExtrudeResult,
  withStartKind,
} from './extrude-feature';
import {
  nameListField,
  optionalNameField,
  type PickedObject,
  selectedEdges,
  selectedFaces,
  selectedSolidFaces,
  type SpecOf,
} from './feature-module';
import { MIN_LOFT_SECTIONS, newLoft } from './loft-feature';
import { newDeleteBody } from './delete-body-feature';
import { newDeleteFace } from './delete-face-feature';
import { DEFAULT_EXTEND_DISTANCE, newExtendSurface } from './extend-surface-feature';
import { DEFAULT_OFFSET_DISTANCE, newOffsetSurface } from './offset-surface-feature';
import { DEFAULT_KNIT_RESULT, DEFAULT_KNIT_TOLERANCE, newKnit } from './knit-feature';
import { newUnknit } from './unknit-feature';
import { DEFAULT_THICKEN_SIDE, DEFAULT_THICKNESS, newThicken } from './thicken-feature';
import { DEFAULT_HOLLOW_SIDE, DEFAULT_WALL, newHollow } from './hollow-feature';
import { DEFAULT_LIP_HEIGHT, DEFAULT_LIP_WIDTH, newLip } from './lip-feature';
import { DEFAULT_PIPE_RADIUS, newPipeCut } from './pipe-cut-feature';
import type { Handle } from '../modes/manipulator';
import { DEFAULT_MOVE_DISTANCE, MOVE_FACE_MANIPULATOR, NEUTRAL_MOTION, newMoveFace } from './move-face-feature';
import { newDraft } from './draft-feature';
import { newRib } from './rib-feature';
import { PLANAR_CURVE, PLANAR_SKETCH, stateWithSketches } from './testing';
import { DEFAULT_DRAFT_ANGLE } from './extrude-feature';
import {
  commonContinuity,
  continuityTags,
  DEFAULT_CONTINUITY,
  DEFAULT_FAIRING,
  DEFAULT_MEOW_STRENGTH,
  newMeowNurbs,
  nextContinuity,
  withContinuity,
  withFairing,
  withPieceContinuity,
  withNet,
} from './meownurbs-feature';
import { newPlanarSurface } from './planar-surface-feature';
import { complete as mirrorComplete, newMirror } from './mirror-feature';
import { newLinearPattern, secondAcross, upToReference } from './linear-pattern-feature';
import { newCircularPattern, withSpacingMode } from './circular-pattern-feature';
import { DEFAULT_ANGLE, DEFAULT_DISTANCE, DEFAULT_FACTOR, newMotion, newTransform } from './transform-feature';
import { pickedAxis } from './pattern';
import {
  DEFAULT_CIRCULAR_COUNT,
  DEFAULT_LINEAR_COUNT,
  DEFAULT_LINEAR_SPACING,
  sameInstance,
  toggledSkip,
} from './pattern-instances';
import { bodiesSeed, type SeedSpec, seedComplete, startingSeed, withSeedKind } from './seed';
import { DEFAULT_CHAMFER_ANGLE, DEFAULT_CHAMFER_WIDTH, measureOfKind, newChamfer } from './chamfer-feature';
import {
  crossSectionOfKind,
  DEFAULT_CONIC_RHO,
  DEFAULT_FILLET_RADIUS,
  newFillet,
  overflowAtFault,
  overflowOptions,
} from './fillet-feature';
import { newTrimSurface, pickedSheet } from './trim-surface-feature';
import { withToolKind } from './trim-tool';
import { newCutWithSurface } from './cut-with-surface-feature';
import { featurePanels, FEATURES, fieldBasePlanes, placementCommands, SPEC_NAMES, SPEC_NUMBERS } from './registry';
import { DEFAULT_REVOLVE_ANGLE, isAxis, newRevolve, withExtentKind as withRevolveExtentKind } from './revolve-feature';
import { canStandOn, chosenPlane, DEFAULT_PLANE_CHOICE, startingChoice } from './plane-choice';
import { DEFAULT_PLANE_DISTANCE, newPlane, PLANE_MEASURES } from './plane-feature';
import { newSketch } from './sketch-feature';
import { DEFAULT_SWEEP_TWIST, isPathCurve, newSweep, SWEEP_FEATURE, withOrientation } from './sweep-feature';
import {
  newOperation,
  operationComplete,
  operationOf,
  selectedProfile,
  tabResultKind,
  withOperationKind,
  withResultKind,
} from './tool-body';

/** The German texts. */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('de', key, params);
}

describe('withExtentKind', () => {
  const blind = { type: 'oneSide' as const, end: { type: 'blind' as const, length: 7 } };

  it('keeps the length when switching to mid plane or two directions', () => {
    expect(withExtentKind(blind, 'symmetric')).toEqual({ type: 'symmetric', length: 7 });
    expect(withExtentKind(blind, 'twoSides')).toEqual({
      type: 'twoSides',
      first: { type: 'blind', length: 7 },
      second: { type: 'blind', length: 7 },
    });
    expect(withExtentKind({ type: 'symmetric', length: 4 }, 'blind')).toEqual({
      type: 'oneSide',
      end: { type: 'blind', length: 4 },
    });
  });

  it('keeps the extent until a vertex, a face or a body is picked', () => {
    expect(withExtentKind(blind, 'upToVertex')).toBe(blind);
    expect(withExtentKind(blind, 'upToFace')).toBe(blind);
    expect(withExtentKind(blind, 'upToBody')).toBe(blind);
    expect(withExtentKind({ type: 'symmetric', length: 4 }, 'upToFace')).toEqual({
      type: 'oneSide',
      end: { type: 'blind', length: 4 },
    });
  });

  it('goes up to the next body on one side without a length', () => {
    expect(withExtentKind(blind, 'upToNext')).toEqual({ type: 'oneSide', end: { type: 'upToNext', offset: 0 } });
  });

  it('goes through all on one side without a length, and a blind end after it takes the default length', () => {
    const throughAll = withExtentKind(blind, 'throughAll');
    expect(throughAll).toEqual({ type: 'oneSide', end: { type: 'throughAll' } });
    expect(withExtentKind(throughAll, 'blind')).toEqual({
      type: 'oneSide',
      end: { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH },
    });
    expect(withExtentKind(throughAll, 'twoSides')).toEqual({
      type: 'twoSides',
      first: { type: 'throughAll' },
      second: { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH },
    });
  });
});

describe('withOperationKind', () => {
  it('keeps the scope, and fills an empty one with every body', () => {
    expect(withOperationKind({ type: 'remove', scope: [3] }, 'add', [3, 4])).toEqual({ type: 'add', scope: [3] });
    expect(withOperationKind({ type: 'newBody' }, 'remove', [3, 4])).toEqual({ type: 'remove', scope: [3, 4] });
    expect(withOperationKind({ type: 'intersect', scope: [] }, 'add', [5])).toEqual({ type: 'add', scope: [5] });
  });

  it('drops the scope for a new body', () => {
    expect(withOperationKind({ type: 'remove', scope: [3] }, 'newBody', [3, 4])).toEqual({ type: 'newBody' });
  });
});

describe('the start of the extrude page', () => {
  it('starts an offset by the default length and keeps the start of the kind chosen again', () => {
    const offset = { type: 'offset' as const, distance: -3 };
    expect(withStartKind({ type: 'sketch' }, 'offset')).toEqual({ type: 'offset', distance: DEFAULT_EXTRUDE_LENGTH });
    expect(withStartKind(offset, 'offset')).toBe(offset);
    expect(withStartKind(offset, 'sketch')).toEqual({ type: 'sketch' });
  });
});

describe('the drafts of the extrude page', () => {
  const draft = { angle: 0.1, outward: true };
  const twoSides = {
    type: 'twoSides' as const,
    first: { type: 'blind' as const, length: 3 },
    second: { type: 'blind' as const, length: 2 },
  };
  const spec = {
    type: 'extrude' as const,
    profile: [1],
    extent: twoSides,
    flip: false,
    result: { type: 'solid' as const, operation: { type: 'newBody' as const } },
    start: { type: 'sketch' as const },
    draft,
    secondDraft: draft,
    direction: null,
  };

  it('keep the second draft only with two sides', () => {
    expect(withExtent(spec, twoSides).secondDraft).toBe(draft);
    const oneSide = withExtent(spec, { type: 'oneSide', end: { type: 'blind', length: 3 } });
    expect([oneSide.draft, oneSide.secondDraft]).toEqual([draft, null]);
    expect(withExtent(spec, { type: 'symmetric', length: 4 }).secondDraft).toBeNull();
  });

  it('are gone from a surface, whose contours have no outside', () => {
    const surface = withExtrudeResult(spec, 'surface', stateWithFaces([]));
    expect([surface.draft, surface.secondDraft]).toEqual([null, null]);
  });
});

describe('the extent kind of the extrude page', () => {
  const blind = { type: 'oneSide' as const, end: { type: 'blind' as const, length: 7 } };
  const upToVertex = { type: 'oneSide' as const, end: { type: 'upToVertex' as const, vertex: 3, offset: 0 } };
  const twoSides = { type: 'twoSides' as const, first: blind.end, second: upToVertex.end };

  it('is the kind of the parameters while no vertex is awaited', () => {
    expect(extentKind(blind, [])).toBe('blind');
    expect(extentKind(upToVertex, [])).toBe('upToVertex');
    expect(extentKind({ type: 'symmetric', length: 4 }, [])).toBe('symmetric');
    expect(extentKind(twoSides, [])).toBe('twoSides');
    expect(endKind(twoSides, 'first', [])).toBe('blind');
    expect(endKind(twoSides, 'second', [])).toBe('upToVertex');
  });

  it('is up to an object while its field is awaited, although the end is blind until it is picked', () => {
    expect(extentKind(blind, [endFieldId('end', 'upToVertex')])).toBe('upToVertex');
    expect(extentKind(blind, [endFieldId('end', 'upToFace')])).toBe('upToFace');
    expect(endKind(twoSides, 'first', [endFieldId('first', 'upToVertex')])).toBe('upToVertex');
    expect(endKind(twoSides, 'second', [endFieldId('second', 'upToBody')])).toBe('upToBody');
    expect(endKind(twoSides, 'first', [endFieldId('second', 'upToBody')])).toBe('blind');
  });

  it('awaits the object of a one-sided extent up to a vertex, a face or a body until it is picked', () => {
    expect(awaitedEnds(blind, 'upToVertex')).toEqual(['end.upToVertex']);
    expect(awaitedEnds(upToVertex, 'upToVertex')).toEqual([]);
    expect(awaitedEnds(upToVertex, 'upToFace')).toEqual(['end.upToFace']);
    expect(awaitedEnds(blind, 'upToBody')).toEqual(['end.upToBody']);
    expect(awaitedEnds(blind, 'upToNext')).toEqual([]);
    expect(awaitedEnds(blind, 'blind')).toEqual([]);
    expect(awaitedEnds({ type: 'symmetric', length: 4 }, 'symmetric')).toEqual([]);
  });

  it('puts the button that reverses the direction in front of the length of the end in the direction', () => {
    expect(directionShownAtLength(blind, [])).toBe(true);
    expect(directionShownAtLength(twoSides, [])).toBe(true);
  });

  it('puts it in front of the choice of the extent where that end has no length, and leaves it out if symmetric', () => {
    expect(directionShownAtLength(upToVertex, [])).toBe(false);
    expect(directionShownAtLength(blind, [endFieldId('end', 'upToVertex')])).toBe(false);
    expect(directionShownAtLength(twoSides, [endFieldId('first', 'upToFace')])).toBe(false);
    expect(directionShownAtLength({ type: 'twoSides', first: upToVertex.end, second: blind.end }, [])).toBe(false);
    expect(directionShownAtLength({ type: 'symmetric', length: 4 }, [])).toBe(false);
  });

  it('is up to the next body as the parameters have it, awaits nothing, and puts the button at the choice', () => {
    const next = { type: 'oneSide' as const, end: { type: 'upToNext' as const, offset: 0 } };
    expect(extentKind(next, [])).toBe('upToNext');
    expect(directionShownAtLength(next, [])).toBe(false);
  });

  it('is through all as the parameters have it, awaits nothing, and puts the button at the choice', () => {
    const throughAll = { type: 'oneSide' as const, end: { type: 'throughAll' as const } };
    expect(extentKind(throughAll, [])).toBe('throughAll');
    expect(awaitedEnds(blind, 'throughAll')).toEqual([]);
    expect(directionShownAtLength(throughAll, [])).toBe(false);
    expect(directionShown('throughAll')).toBe(true);
  });

  it('is through all on both sides for two sides each through all, however chosen, without a direction', () => {
    const throughAll = { type: 'throughAll' as const };
    const both = { type: 'twoSides' as const, first: throughAll, second: throughAll };
    expect(withExtentKind(blind, 'throughAllBoth')).toEqual(both);
    expect(extentKind(both, [])).toBe('throughAllBoth');
    expect(extentKind({ ...both, second: blind.end }, [])).toBe('twoSides');
    expect(awaitedEnds(blind, 'throughAllBoth')).toEqual([]);
    expect(directionShownAtLength(both, [])).toBe(false);
    expect(directionShown('throughAllBoth')).toBe(false);
    expect(directionShown('symmetric')).toBe(false);
    expect(withExtentKind(both, 'blind')).toEqual({
      type: 'oneSide',
      end: { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH },
    });
  });
});

describe('the feature modules', () => {
  const extrusion = {
    type: 'extrude' as const,
    profile: [] as number[],
    extent: { type: 'oneSide' as const, end: { type: 'blind' as const, length: 10 } },
    flip: false,
    start: { type: 'sketch' as const },
    draft: null,
    secondDraft: null,
    direction: null,
    result: { type: 'solid' as const, operation: { type: 'newBody' as const } },
  };

  it('preview an extrusion only with regions and a scope where one is needed', () => {
    expect(FEATURES.extrude.previewable(extrusion)).toBe(false);
    expect(FEATURES.extrude.previewable({ ...extrusion, profile: [1] })).toBe(true);
    expect(
      FEATURES.extrude.complete({
        ...extrusion,
        profile: [1],
        result: { type: 'solid', operation: { type: 'remove', scope: [] } },
      }),
    ).toBe(false);
  });

  it('preview and complete an extrusion through all, which has no length to check', () => {
    const cut = {
      ...extrusion,
      profile: [1],
      extent: {
        type: 'twoSides' as const,
        first: { type: 'throughAll' as const },
        second: { type: 'throughAll' as const },
      },
      result: { type: 'solid' as const, operation: { type: 'remove' as const, scope: [2] } },
    };
    expect(FEATURES.extrude.previewable(cut)).toBe(true);
    expect(FEATURES.extrude.complete(cut)).toBe(true);
    const zero = { type: 'blind' as const, length: 0 };
    expect(FEATURES.extrude.complete({ ...cut, extent: { ...cut.extent, second: zero } })).toBe(false);
  });

  it('toggle a picked region in the regions field', () => {
    const [regions] = FEATURES.extrude.fields(extrusion);
    const hit = { kind: 'region' as const, name: 5 };
    const state = createApp({
      transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
      storage: null,
      library: memoryLibrary(() => 0),
      fonts: memoryFonts(),
      now: () => 0,
      specNames: SPEC_NAMES,
      specNumbers: SPEC_NUMBERS,
      earlier: null,
    }).store.getState();
    const once = regions?.pick(extrusion, hit, state);
    expect(once?.profile).toEqual([5]);
    expect(once && regions?.pick(once, hit, state)?.profile).toEqual([]);
    expect(regions?.pick(extrusion, { kind: 'edge', name: 6 }, state)).toBeNull();
  });

  it('take the object of an end up to a face, a body or a vertex in its field, and make the end blind without it', () => {
    const state = stateWithFaces([]);
    const field = (id: string) => {
      const found = FEATURES.extrude.fields(extrusion).find((candidate) => candidate.id === id);
      if (found === undefined) {
        throw new Error(`the extrusion has no field ${id}`);
      }
      return found;
    };
    const faceField = field(endFieldId('end', 'upToFace'));
    const onFace = faceField.pick(extrusion, { kind: 'face', name: 1 }, state);
    expect(onFace?.extent).toEqual({
      type: 'oneSide',
      end: { type: 'upToFace', face: { type: 'on', reference: 1 }, offset: 0 },
    });
    const onTop = faceField.pick(extrusion, { kind: 'basePlane', plane: 'Top' }, state);
    expect(onTop && faceField.items(onTop)).toEqual([{ kind: 'basePlane', plane: 'Top' }]);
    expect(faceField.pick(extrusion, { kind: 'vertex', name: 4 }, state)).toBeNull();
    const body = field(endFieldId('end', 'upToBody'));
    const toBody = body.pick(extrusion, { kind: 'face', name: 2 }, state);
    expect(toBody?.extent).toEqual({ type: 'oneSide', end: { type: 'upToBody', body: 9, offset: 0 } });
    expect(toBody && body.items(toBody)).toEqual([{ kind: 'name', name: 9 }]);
    expect(toBody && faceField.items(toBody)).toEqual([]);
    const vertex = field(endFieldId('end', 'upToVertex'));
    const toPoint = vertex.pick(extrusion, { kind: 'sketchPoint', name: 11 }, state);
    expect(toPoint?.extent).toEqual({ type: 'oneSide', end: { type: 'upToVertex', vertex: 11, offset: 0 } });
    expect(vertex.pick(extrusion, { kind: 'origin' }, state)).toBeNull();
    expect(toBody && body.remove(toBody, { kind: 'name', name: 9 }).extent).toEqual({
      type: 'oneSide',
      end: { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH },
    });
  });

  it('keep the offset of an end when another object of its kind is picked, and pick the direction', () => {
    const state = stateWithFaces([]);
    const field = (id: string) => {
      const found = FEATURES.extrude.fields(extrusion).find((candidate) => candidate.id === id);
      if (found === undefined) {
        throw new Error(`the extrusion has no field ${id}`);
      }
      return found;
    };
    const faceField = field(endFieldId('end', 'upToFace'));
    const before = {
      ...extrusion,
      extent: {
        type: 'oneSide' as const,
        end: { type: 'upToFace' as const, face: { type: 'on' as const, reference: 1 }, offset: 2.5 },
      },
    };
    const again = faceField.pick(before, { kind: 'face', name: 3 }, state);
    expect(again?.extent).toEqual({
      type: 'oneSide',
      end: { type: 'upToFace', face: { type: 'on', reference: 3 }, offset: 2.5 },
    });
    expect(offsetOf(before.extent.end)).toBe(2.5);
    expect(offsetOf({ type: 'blind', length: 3 })).toBe(0);
    const direction = field('direction');
    const along = direction.pick(extrusion, { kind: 'edge', name: 7 }, state);
    expect(along?.direction).toEqual({ type: 'on', reference: 7 });
    expect(along && direction.items(along)).toEqual([{ kind: 'name', name: 7 }]);
    expect(along && direction.pick(along, { kind: 'edge', name: 7 }, state)?.direction).toBeNull();
    expect(direction.pick(extrusion, { kind: 'vertex', name: 4 }, state)).toBeNull();
  });

  it('offer the overflow of a translated fillet only on a part that holds it', () => {
    expect(overflowOptions('keepEdge').map((option) => option.value)).toEqual([
      'byConvexity',
      'keepEdge',
      'keepSurface',
    ]);
    expect(overflowOptions('keepEdgeOrFallback').map((option) => option.value)).toContain('keepEdgeOrFallback');
  });

  it('mark the overflow of a fillet only where keeping the edge is why it failed', () => {
    const fillet = {
      type: 'fillet' as const,
      sets: [{ targets: [1], size: 1, controls: [] }],
      sizeKind: 'radius' as const,
      propagate: true,
      propagatesOver: 'bodyAsRounded' as const,
      overflow: 'keepEdge' as const,
      crossSection: { type: 'circular' as const },
      transition: 'straight' as const,
    };
    expect(overflowAtFault(fillet, 'Operation.Blend.Overflow')).toBe(true);
    expect(overflowAtFault(fillet, 'Operation.Blend.TooBig')).toBe(false);
    expect(overflowAtFault(fillet, 'Operation.Blend.UnresolvedSection')).toBe(false);
    expect(overflowAtFault(fillet, 'Operation.Blend.UnverifiedBoundary')).toBe(false);
    expect(overflowAtFault(fillet, 'Operation.Blend.WrongMaterial')).toBe(false);
    expect(overflowAtFault(fillet, null)).toBe(false);
    expect(overflowAtFault({ ...fillet, overflow: 'keepSurface' }, 'Operation.Blend.Overflow')).toBe(false);
  });

  it('give a fillet one selection field per set', () => {
    const fillet = {
      type: 'fillet' as const,
      sets: [
        { targets: [], size: 1, controls: [] },
        { targets: [2], size: 2, controls: [] },
      ],
      sizeKind: 'radius' as const,
      propagate: true,
      propagatesOver: 'bodyAsRounded' as const,
      overflow: 'byConvexity' as const,
      crossSection: { type: 'circular' as const },
      transition: 'straight' as const,
    };
    expect(FEATURES.fillet.fields(fillet).map((field) => field.id)).toEqual([
      'set:0',
      'controls:0',
      'from:0',
      'set:1',
      'controls:1',
      'from:1',
    ]);
    expect(FEATURES.fillet.complete(fillet)).toBe(false);
  });
});

describe('the commands', () => {
  it('register every feature: its commands, its buttons on the tabs it names, its entries in the menu of the tree', () => {
    for (const module of Object.values(FEATURES)) {
      for (const command of module.commands) {
        expect(commandById(command.id).id).toBe(command.id);
      }
      for (const id of module.toolbar) {
        for (const tab of module.tabs) {
          expect(commandsOnTab(tab)).toContain(id);
        }
      }
      for (const id of module.treeMenu) {
        expect(commandById(id).id).toBe(id);
      }
    }
    // The 3D sketch, which the command toolbar once lacked, starts on both tabs of features.
    expect(commandsOnTab('features')).toContain('spatialSketch');
    expect(commandsOnTab('surfaces')).toContain('spatialSketch');
  });

  it('list only commands of the registry in the tabs', () => {
    for (const tab of ['features', 'surfaces', 'subd', 'sketch', 'evaluate', 'assembly', 'debug'] as const) {
      for (const id of commandsOnTab(tab)) {
        expect(commandById(id).id).toBe(id);
      }
    }
  });

  it('have unique ids', () => {
    expect(new Set(COMMANDS.map((command) => command.id)).size).toBe(COMMANDS.length);
  });

  it('match shortcuts with their modifiers', () => {
    const undo = commandById('undo').shortcut;
    const press = { key: 'Z', ctrlKey: true, metaKey: false, shiftKey: false, altKey: false };
    expect(undo && matches(undo, press)).toBe(true);
    expect(undo && matches(undo, { ...press, ctrlKey: false })).toBe(false);
    expect(undo && shortcutText(undo, t)).toBe(`${translate('de', 'key.ctrl')}+Z`);
    expect(shortcutText({ key: 'f11', ctrl: false, shift: true }, t)).toBe(`${translate('de', 'key.shift')}+F11`);
    expect(shortcutText({ key: 'delete', ctrl: true, shift: true }, t)).toBe(
      `${translate('de', 'key.ctrl')}+${translate('de', 'key.shift')}+${translate('de', 'key.delete')}`,
    );
  });

  it('name shortcuts for aria-keyshortcuts with the modifiers before the key', () => {
    expect(ariaKeyShortcuts({ key: 's', ctrl: false, shift: false })).toBe('S');
    expect(ariaKeyShortcuts({ key: 'z', ctrl: true, shift: false })).toBe('Control+Z');
    expect(ariaKeyShortcuts({ key: 'f11', ctrl: false, shift: true })).toBe('Shift+F11');
    expect(ariaKeyShortcuts({ key: 'delete', ctrl: true, shift: true })).toBe('Control+Shift+Delete');
    expect(ariaKeyShortcuts({ key: ' ', ctrl: false, shift: false })).toBe('Space');
    expect(shortcutText({ key: ' ', ctrl: false, shift: false }, (key) => translate('de', key))).toBe(
      translate('de', 'key.space'),
    );
  });
});

/** The batch that offsets objects 20 and 21 by `distance` as construction geometry. */
function offsetBatch(distance: number) {
  return [{ type: 'derive', kind: { type: 'offset', distance }, sources: [20, 21], construction: true }];
}

describe('dimensionBatch', () => {
  const angle = { type: 'angle' as const, lineA: named(1), lineB: named(2), value: 0, supplementary: false };
  const draft: DimensionDraft = {
    target: { kind: 'new', constraint: angle },
    title: 'dimension.title.angle',
    unit: 'angle',
    range: 'belowHalfTurn',
    value: 0,
    expression: null,
  };

  it('adds a dimension with the entered value in radians', () => {
    const [op] = dimensionBatch(draft, '90') ?? [];
    expect(op?.type === 'addConstraint' && op.constraint.type === 'angle' && op.constraint.value).toBeCloseTo(
      Math.PI / 2,
    );
  });

  it('sets the value of an existing dimension, which keeps its name', () => {
    const existing: DimensionDraft = {
      target: { kind: 'existing', constraint: 7 },
      title: 'dimension.title.length',
      unit: 'length',
      range: 'positive',
      value: 3,
      expression: null,
    };
    expect(dimensionBatch(existing, '4,5')).toEqual([{ type: 'setValue', constraint: named(7), value: 4.5 }]);
  });

  it('places a new dimension with the value it measures and then gives the one it created the expression', () => {
    const measured = { ...draft, value: 0.5 };
    expect(dimensionExpressionOps(measured, '=a/2')).toEqual([
      { type: 'addConstraint', constraint: { ...angle, value: 0.5 } },
      { type: 'setExpression', constraint: { type: 'created', op: 0, index: 0 }, expression: '=a/2' },
    ]);
  });

  it('gives an existing dimension the expression by its name, and the distance of an offset none', () => {
    const existing = existingDimension(7, { type: 'radius', circle: 5, value: 2 }, 'r');
    expect(existing.expression).toBe('r');
    expect(dimensionExpressionOps(existing, 'r*2')).toEqual([
      { type: 'setExpression', constraint: named(7), expression: 'r*2' },
    ]);
    expect(dimensionExpressionOps(offsetDraft({ entities: [], sources: [20, 21] }, true), 'w')).toBeNull();
  });

  it('refuses what is no number in the range of the dimension', () => {
    expect(dimensionBatch(draft, 'abc')).toBeNull();
    expect(dimensionBatch(draft, '-1')).toBeNull();
    // An angle between two lines lies below a half turn: 1200° (as typed in bug report 2026-11-15-230345) is none.
    expect(dimensionBatch(draft, '1200')).toBeNull();
    expect(dimensionBatch(draft, '180')).toBeNull();
    expect(dimensionBatch(draft, '179')).not.toBeNull();
  });

  it('offsets by a positive distance, to the other side if reversed, and not by zero or less', () => {
    const offset = offsetDraft({ entities: [], sources: [20, 21] }, true);
    expect(offset.value).toBe(DEFAULT_OFFSET);
    expect(dimensionBatch(offset, '2')).toEqual(offsetBatch(2));
    expect(dimensionBatch(offset, '2', true)).toEqual(offsetBatch(-2));
    expect(dimensionBatch(offset, '0')).toBeNull();
    expect(dimensionBatch(offset, '-2')).toBeNull();
  });

  it('offsets the curves of the sketch by one operation and the objects of the model by another', () => {
    const own = { type: 'offsetEntities', entities: [named(4), named(6)], distance: 2, construction: true };
    expect(dimensionBatch(offsetDraft({ entities: [4, 6], sources: [] }, true), '2')).toEqual([own]);
    expect(dimensionBatch(offsetDraft({ entities: [4, 6], sources: [20, 21] }, true), '2')).toEqual([
      own,
      ...offsetBatch(2),
    ]);
  });

  it('changes the distance of an existing offset, which keeps its name, as a new offset by it would be', () => {
    const existing = existingOffsetDraft({
      name: 30,
      kind: { type: 'offset', distance: -3 },
      sources: [20],
      construction: false,
      held: false,
      link: null,
    });
    expect(existing).toEqual({
      target: { kind: 'existingOffset', derivation: 30 },
      title: 'dimension.title.offset',
      unit: 'length',
      range: 'positive',
      value: -3,
      expression: null,
    });
    if (existing === null) {
      return;
    }
    expect(dimensionBatch(existing, '4', true)).toEqual([
      { type: 'setDerivationKind', derivation: named(30), kind: { type: 'offset', distance: -4 } },
    ]);
    const fresh = dimensionBatch(offsetDraft({ entities: [], sources: [20] }, false), '4', true);
    expect(fresh?.[0]?.type === 'derive' && fresh[0].kind).toEqual({ type: 'offset', distance: -4 });
    expect(
      existingOffsetDraft({
        name: 31,
        kind: { type: 'convert' },
        sources: [20],
        construction: true,
        held: false,
        link: null,
      }),
    ).toBeNull();
    // An offset held by a copy keeps what it yields.
    expect(
      existingOffsetDraft({
        name: 32,
        kind: { type: 'offset', distance: 2 },
        sources: [],
        construction: false,
        held: true,
        link: null,
      }),
    ).toBeNull();
  });

  it('takes the range of an existing dimension from its kind', () => {
    const arc = { type: 'arcAngle' as const, arc: 5, value: 1 };
    const opening = existingDimension(8, arc, null);
    expect(opening.range).toBe('belowFullTurn');
    expect(dimensionBatch(opening, '270')).not.toBeNull();
    expect(dimensionBatch(opening, '360')).toBeNull();
    expect(existingDimension(9, { ...angle, lineA: 1, lineB: 2 }, null).range).toBe('belowHalfTurn');
    expect(existingDimension(10, { type: 'radius', circle: 5, value: 2 }, null).range).toBe('positive');
  });

  it('gives a side only to a distance of an offset', () => {
    expect(dimensionBatch(draft, '90', true)).toEqual(dimensionBatch(draft, '90'));
  });
});

/** A face of the main view, without points. */
function face(name: number, planar: boolean): Revived<FaceMesh> {
  const empty = new Float32Array(0);
  const triangles = new Uint32Array(0);
  return {
    face: name,
    body: 9,
    feature: 21,
    planar,
    positions: empty,
    normals: empty,
    sideNormals: empty,
    triangles,
    edges: [],
    vertices: [],
  };
}

/** The construction plane of the main view of `stateWithFaces`. */
const PLANE = 30;

/** A construction curve, a helix, of the model of the tests. */
const HELIX = 31;

/** The middle of the edge 5 of `stateWithFaces`, as the kernel reports it. */
const EDGE_MIDDLE: [number, number, number] = [1, 2, 3];

/** The middle of the line 7 of a sketch of `stateWithFaces`, as the kernel reports it. */
const LINE_MIDDLE: [number, number, number] = [4, 5, 6];

/** A piece of the line 7 of a sketch of `stateWithFaces`, between two points of the sketch on it. */
const LINE_PIECE = 13;

/** The middle of the piece `LINE_PIECE`, as the kernel reports it. */
const PIECE_MIDDLE: [number, number, number] = [4, 5, 7];

/** A piece of the edge 5 of `stateWithFaces`, between a point a sketch put on it and an end. */
const EDGE_PIECE = 14;

/** The middle of the piece `EDGE_PIECE`, as the kernel reports it. */
const EDGE_PIECE_MIDDLE: [number, number, number] = [1, 2, 4];

/**
 * The state of an app whose main view has a planar face 1 with a straight edge 5 and its piece 14 and a curved face 2,
 * both of the solid 9, a sketch 20 with a region 6, a line 7 with its piece 13, an arc 8, an ellipse 10, a spline 11 and a text 12
 * (which has no middle), and a construction plane 30, with a selection; with `sheet` also the surface body 11 of the
 * planar face 3.
 */
function stateWithFaces(selection: readonly number[], sheet = false): AppState {
  const initial = createApp({
    transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  }).store.getState();
  const empty = new Float32Array(0);
  const edge = {
    edge: 5,
    curve: 'line' as const,
    indices: new Uint32Array(0),
    tangents: empty,
    curvatures: empty,
    middle: EDGE_MIDDLE,
  };
  const frame = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
  const region = {
    name: 6,
    positions: empty,
    triangles: new Uint32Array(0),
    inSketchProfile: true,
    startsReversed: false,
    laid: null,
  };
  const main = composeView(EMPTY_VIEW, {
    kind: 'Main',
    reset: true,
    bodies: [{ name: 9, solid: true, faces: [1, 2] }, ...(sheet ? [{ name: 11, solid: false, faces: [3] }] : [])],
    faces: [{ ...face(1, true), edges: [edge] }, face(2, false), ...(sheet ? [{ ...face(3, true), body: 11 }] : [])],
    removedFaces: [],
    threads: [],
    looks: [],
    faceLooks: [],
    bounds: null,
    sketches: [
      {
        feature: 20,
        regionGaps: [],
        pieces: [{ name: LINE_PIECE, entity: 7, polyline: empty, middle: PIECE_MIDDLE }],
        frame,
        points: [],
        curves: [
          { entity: 7, curve: 'line', polylines: [empty], middle: LINE_MIDDLE },
          { entity: 8, curve: 'circle', polylines: [empty], middle: [0, 0, 1] },
          { entity: 10, curve: 'ellipse', polylines: [empty], middle: [0, 0, 2] },
          { entity: 11, curve: 'nurbs', polylines: [empty], middle: [0, 0, 3] },
          { entity: 12, curve: null, polylines: [empty], middle: null },
        ],
        regions: [region],
      },
    ],
    planes: [{ name: PLANE, frame: { ...frame, origin: [0, 0, 5] } }],
    points: [],
    curves: [{ name: HELIX, polyline: empty, middle: [0, 0, 4], points: [] }],
    edgePieces: [{ name: EDGE_PIECE, edge: 5, polyline: empty, middle: EDGE_PIECE_MIDDLE }],
  });
  return { ...initial, selection, views: { ...initial.views, Main: main } };
}

describe('newExtrude', () => {
  it('extrudes the selected regions one side blind by the default length, added to every body of the part', () => {
    expect(newExtrude(stateWithFaces([6, 1]), 'solid')).toEqual({
      type: 'extrude',
      profile: [6],
      extent: { type: 'oneSide', end: { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH } },
      flip: false,
      start: { type: 'sketch' },
      draft: null,
      secondDraft: null,
      direction: null,
      result: { type: 'solid', operation: { type: 'add', scope: [9] } },
    });
  });
});

describe('the result of a feature with a tool body', () => {
  it('is a new body without a scope, else an operation on the scope it is given', () => {
    expect(operationOf('newBody', [3])).toEqual({ type: 'newBody' });
    expect(operationOf('intersect', [3])).toEqual({ type: 'intersect', scope: [3] });
  });

  it('is complete as a new body, or with a scope', () => {
    expect(operationComplete({ type: 'newBody' })).toBe(true);
    expect(operationComplete({ type: 'add', scope: [] })).toBe(false);
    expect(operationComplete({ type: 'add', scope: [9] })).toBe(true);
  });

  it('of a new feature adds to every body of the part, and its profile is the selected regions', () => {
    const state = stateWithFaces([7, 6, 1]);
    expect(newOperation(state)).toEqual({ type: 'add', scope: [9] });
    expect(selectedProfile(state, 'solid')).toEqual([6]);
  });

  it('of a new feature is a new body on a part without bodies', () => {
    const state = stateWithFaces([]);
    expect(newOperation({ ...state, views: { ...state.views, Main: EMPTY_VIEW } })).toEqual({ type: 'newBody' });
  });
});

describe('a feature that builds sheets', () => {
  const surface = {
    type: 'extrude' as const,
    profile: [] as number[],
    extent: { type: 'oneSide' as const, end: { type: 'blind' as const, length: 10 } },
    flip: false,
    start: { type: 'sketch' as const },
    draft: null,
    secondDraft: null,
    direction: null,
    result: { type: 'surface' as const },
  };
  const solid = { ...surface, result: { type: 'solid' as const, operation: { type: 'newBody' as const } } };

  it('is complete with a region or a curve, without a scope', () => {
    expect(FEATURES.extrude.complete(surface)).toBe(false);
    expect(FEATURES.extrude.complete({ ...surface, profile: [6] })).toBe(true);
    expect(FEATURES.extrude.complete({ ...surface, profile: [7] })).toBe(true);
    expect(FEATURES.extrude.previewable({ ...surface, profile: [7] })).toBe(true);
  });

  it('takes regions and curves of sketches, edges and construction curves into its profile in the order picked, where solids take regions alone', () => {
    const state = stateWithFaces([]);
    const [profile] = FEATURES.extrude.fields(surface);
    expect(profile?.kinds).toEqual(['region', 'sketchCurve', 'edge', 'curve']);
    const withCurve = profile?.pick(surface, { kind: 'sketchCurve', name: 7 }, state);
    expect(withCurve?.profile).toEqual([7]);
    const withBoth = withCurve && profile?.pick(withCurve, { kind: 'region', name: 6 }, state);
    expect(withBoth?.profile).toEqual([7, 6]);
    expect(withBoth && profile?.items(withBoth)).toEqual([
      { kind: 'name', name: 7 },
      { kind: 'name', name: 6 },
    ]);
    expect(withBoth && profile?.remove(withBoth, { kind: 'name', name: 7 }).profile).toEqual([6]);
    expect(withCurve && profile?.pick(withCurve, { kind: 'sketchCurve', name: 7 }, state)?.profile).toEqual([]);
    expect(profile?.pick(surface, { kind: 'edge', name: 5 }, state)?.profile).toEqual([5]);
    expect(profile?.pick(surface, { kind: 'curve', name: 4 }, state)?.profile).toEqual([4]);
    // The field of solids has the same id, so that it stays active, and takes no curve.
    const [regions] = FEATURES.extrude.fields(solid);
    expect(regions?.id).toBe(profile?.id);
    expect(regions?.kinds).toEqual(['region']);
    expect(regions?.pick(solid, { kind: 'sketchCurve', name: 7 }, state)).toBeNull();
    expect(regions?.pick(solid, { kind: 'edge', name: 5 }, state)).toBeNull();
  });

  it('has no scope: its sheets are new bodies', () => {
    const state = stateWithFaces([]);
    const scope = FEATURES.extrude.fields(surface).find((field) => field.id === 'scope');
    expect(scope?.items(surface)).toEqual([]);
    expect(scope?.pick(surface, { kind: 'face', name: 1 }, state)).toBeNull();
  });

  it('becomes solids of its regions with the operation of a new feature, and sheets of the same profile', () => {
    const state = stateWithFaces([]);
    const sheets = { ...surface, profile: [7, 6, 8] };
    expect(withResultKind(sheets, 'surface', state)).toBe(sheets);
    expect(withResultKind(sheets, 'solid', state)).toEqual({
      ...sheets,
      profile: [6],
      result: { type: 'solid', operation: { type: 'add', scope: [9] } },
    });
    const solids = { ...solid, profile: [6] };
    expect(withResultKind(solids, 'surface', state)).toEqual({ ...solids, result: { type: 'surface' } });
  });

  it('ends at a length: an end up to the next body or up to a body becomes blind, and the page offers neither', () => {
    const state = stateWithFaces([]);
    const cutting = {
      ...solid,
      profile: [6],
      extent: {
        type: 'twoSides' as const,
        first: { type: 'upToNext' as const, offset: 0 },
        second: { type: 'upToBody' as const, body: 9, offset: 0 },
      },
    };
    const blind = { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH };
    expect(withExtrudeResult(cutting, 'surface', state)).toEqual({
      ...cutting,
      result: { type: 'surface' },
      extent: { type: 'twoSides', first: blind, second: blind },
    });
    const kept = {
      ...cutting,
      extent: {
        type: 'twoSides' as const,
        first: { type: 'upToVertex' as const, vertex: 4, offset: 0 },
        second: { type: 'throughAll' as const },
      },
    };
    expect(withExtrudeResult(kept, 'surface', state).extent).toEqual(kept.extent);
    expect(withExtrudeResult(cutting, 'solid', state)).toEqual(cutting);
    const options = [
      { value: 'blind' as const, label: 'extent.blind' as const },
      { value: 'upToNext' as const, label: 'extrude.extent.upToNext' as const },
      { value: 'upToBody' as const, label: 'extrude.extent.upToBody' as const },
      { value: 'upToFace' as const, label: 'extrude.extent.upToFace' as const },
    ];
    expect(optionsFor(options, 'solid')).toEqual(options);
    expect(optionsFor(options, 'surface').map((option) => option.value)).toEqual(['blind', 'upToFace']);
  });

  it('builds sheets of the selected regions and curves where new features build sheets, solids of regions else', () => {
    // 6 is a region, 7 and 8 are curves of a sketch, 1 is a face.
    const state = stateWithFaces([7, 1, 6, 8]);
    expect(selectedProfile(state, 'surface')).toEqual([7, 6, 8]);
    expect(selectedProfile(state, 'surface', [8])).toEqual([7, 6]);
    expect(selectedProfile(state, 'solid')).toEqual([6]);
    expect(newExtrude(state, 'surface')).toEqual({
      type: 'extrude',
      profile: [7, 6, 8],
      extent: { type: 'oneSide', end: { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH } },
      flip: false,
      start: { type: 'sketch' },
      draft: null,
      secondDraft: null,
      direction: null,
      result: { type: 'surface' },
    });
    // Curves alone are no profile of a solid: the page opens without one.
    const ofCurves = newExtrude(stateWithFaces([7, 1]), 'solid');
    expect([ofCurves.profile, ofCurves.result.type]).toEqual([[], 'solid']);
  });

  it('builds what the tab of features the user works on says, and shows sheets in full', () => {
    expect(tabResultKind({ featureTab: 'features' })).toBe('solid');
    expect(tabResultKind({ featureTab: 'surfaces' })).toBe('surface');
    const state = stateWithFaces([6]);
    expect(FEATURES.extrude.defaultPreview(newExtrude(state, 'solid'))).toBe('ghost');
    expect(FEATURES.extrude.defaultPreview(newExtrude(state, 'surface'))).toBe('full');
    expect(FEATURES.loft.defaultPreview(newLoft(state, 'surface'))).toBe('full');
    expect(FEATURES.revolve.defaultPreview(newRevolve(state, 'surface'))).toBe('full');
    expect(FEATURES.sweep.defaultPreview(newSweep(state, 'surface'))).toBe('full');
    expect(FEATURES.mirror.defaultPreview(newMirror(state, 'surface'))).toBe('ghost');
  });

  it('takes the first selected line as the axis of a revolution and the other curves as the profile of sheets', () => {
    // 7 is a line of a sketch, 8 another curve: the line is the axis, whatever the revolution builds.
    const sheets = newRevolve(stateWithFaces([7, 8, 6]), 'surface');
    expect([sheets.axis, sheets.profile, sheets.result.type]).toEqual([7, [8, 6], 'surface']);
    const solids = newRevolve(stateWithFaces([7, 8, 6]), 'solid');
    expect([solids.axis, solids.profile, solids.result.type]).toEqual([7, [6], 'solid']);
  });

  it('holds its regions and curves as its names', () => {
    const spec = { ...surface, profile: [1, 2, 3] };
    expect(SPEC_NAMES.names(spec)).toEqual([1, 2, 3]);
    expect(SPEC_NAMES.renamed(spec, (id) => id + 100)).toEqual({ ...spec, profile: [101, 102, 103] });
  });
});

describe('newRevolve', () => {
  it('turns the selected regions a full turn about the selected line, added to every body of the part', () => {
    expect(newRevolve(stateWithFaces([6, 1, 7]), 'solid')).toEqual({
      type: 'revolve',
      profile: [6],
      axis: 7,
      extent: { type: 'oneSide', angle: DEFAULT_REVOLVE_ANGLE },
      flip: false,
      result: { type: 'solid', operation: { type: 'add', scope: [9] } },
    });
  });

  it('awaits the axis if no line or circle is selected', () => {
    expect(newRevolve(stateWithFaces([6, 10]), 'solid').axis).toBeNull();
    expect(newRevolve(stateWithFaces([6, 8]), 'solid').axis).toBe(8);
  });
});

describe('the axis of a revolution', () => {
  it('is a line or a circle of a sketch or an edge, of the curves', () => {
    const state = stateWithFaces([]);
    for (const axis of [7, 8, 5]) {
      expect(isAxis(state, axis)).toBe(true);
    }
    for (const other of [10, 11, 1, 6, 99]) {
      expect(isAxis(state, other)).toBe(false);
    }
  });

  it('takes a picked face, which the kernel turns about where it is a face of revolution', () => {
    const state = stateWithFaces([]);
    const spec = newRevolve(stateWithFaces([6]), 'solid');
    const axis = FEATURES.revolve.fields(spec).find((field) => field.id === 'axis');
    expect(axis?.pick(spec, { kind: 'face', name: 1 }, state)?.axis).toBe(1);
  });

  it('is replaced by a new pick, removed by picking it again, and refuses what gives no axis', () => {
    const state = stateWithFaces([]);
    const spec = newRevolve(stateWithFaces([6]), 'solid');
    const axis = FEATURES.revolve.fields(spec).find((field) => field.id === 'axis');
    const picked = axis?.pick(spec, { kind: 'sketchCurve', name: 7 }, state);
    expect(picked?.axis).toBe(7);
    expect(picked && axis?.pick(picked, { kind: 'edge', name: 5 }, state)?.axis).toBe(5);
    expect(picked && axis?.pick(picked, { kind: 'sketchCurve', name: 7 }, state)?.axis).toBeNull();
    expect(axis?.pick(spec, { kind: 'sketchCurve', name: 10 }, state)).toBeNull();
    expect(picked && axis?.remove(picked, { kind: 'name', name: 7 }).axis).toBeNull();
  });

  it('completes the revolution, with its regions and positive angles', () => {
    const spec = newRevolve(stateWithFaces([6, 7]), 'solid');
    expect(FEATURES.revolve.complete(spec)).toBe(true);
    expect(FEATURES.revolve.complete({ ...spec, axis: null })).toBe(false);
    expect(FEATURES.revolve.complete({ ...spec, profile: [] })).toBe(false);
    expect(FEATURES.revolve.complete({ ...spec, extent: { type: 'twoSides', first: 1, second: 0 } })).toBe(false);
  });
});

describe('the extent of a revolution', () => {
  it('keeps the total angle when its kind changes, split into halves for two directions', () => {
    const oneSide = { type: 'oneSide' as const, angle: 2 };
    expect(withRevolveExtentKind(oneSide, 'symmetric')).toEqual({ type: 'symmetric', angle: 2 });
    expect(withRevolveExtentKind(oneSide, 'twoSides')).toEqual({ type: 'twoSides', first: 1, second: 1 });
    expect(withRevolveExtentKind({ type: 'twoSides', first: 0.5, second: 1 }, 'oneSide')).toEqual({
      type: 'oneSide',
      angle: 1.5,
    });
  });
});

describe('newSweep', () => {
  it('sweeps the selected regions along the selected lines, arcs and ellipses without a twist and a direction, added to every body of the part', () => {
    expect(newSweep(stateWithFaces([8, 6, 5, 10, 7]), 'solid')).toEqual({
      type: 'sweep',
      profile: [6],
      path: [8, 5, 10, 7],
      twist: DEFAULT_SWEEP_TWIST,
      result: { type: 'solid', operation: { type: 'add', scope: [9] } },
      direction: null,
      orientation: 'followsPath',
    });
  });

  it('loses its twist and its direction with a profile that keeps its direction, and shows neither', () => {
    const turning: SpecOf<'sweep'> = {
      ...newSweep(stateWithFaces([8, 6]), 'solid'),
      twist: 1,
      direction: { type: 'base', axis: 'Z' },
    };
    const kept = withOrientation(turning, 'kept');
    expect(kept).toEqual({ ...turning, orientation: 'kept', twist: DEFAULT_SWEEP_TWIST, direction: null });
    expect(SWEEP_FEATURE.numbers(turning)).toEqual([{ type: 'twist' }]);
    expect(SWEEP_FEATURE.numbers(kept)).toEqual([]);
    const [ofTurning, ofKept] = [turning, kept].map((spec) => SWEEP_FEATURE.fields(spec).map(({ id }) => id));
    expect(ofTurning).toContain('direction');
    expect(ofKept).not.toContain('direction');
    expect(withOrientation(kept, 'followsPath')).toEqual({ ...kept, orientation: 'followsPath' });
  });

  it('keeps preselected edges in the profile of a surface sweep', () => {
    const sweep = newSweep(stateWithFaces([5, 7]), 'surface');
    expect(sweep.profile).toEqual([5]);
    expect(sweep.path).toEqual([7]);
  });

  it('takes sketch curves, edges and helices into the path and refuses faces', () => {
    const state = stateWithFaces([]);
    expect([7, 8, 5, 10, 11, 1, HELIX].map((name) => isPathCurve(state, name))).toEqual([
      true,
      true,
      true,
      true,
      true,
      false,
      true,
    ]);
    const spec = newSweep(state, 'solid');
    const path = FEATURES.sweep.fields(spec).find((field) => field.id === 'path');
    const picked = path?.pick(spec, { kind: 'sketchCurve', name: 8 }, state);
    expect(picked?.path).toEqual([8]);
    expect(path?.pick(spec, { kind: 'sketchCurve', name: 10 }, state)?.path).toEqual([10]);
    expect(path?.kinds).toContain('edge');
    expect(path?.pick(spec, { kind: 'edge', name: 5 }, state)?.path).toEqual([5]);
    expect(path?.pick(spec, { kind: 'curve', name: HELIX }, state)?.path).toEqual([HELIX]);
    expect(FEATURES.sweep.complete({ ...spec, profile: [6] })).toBe(false);
    expect(picked && FEATURES.sweep.complete({ ...picked, profile: [6] })).toBe(true);
  });
});

describe('newLoft', () => {
  it('accepts a whole planar Face as a section and rejects a curved Face', () => {
    const state = stateWithFaces([6]);
    for (const kind of ['solid', 'surface'] as const) {
      const spec = newLoft(state, kind);
      const sections = FEATURES.loft.fields(spec).find((field) => field.id === 'regions');
      const picked = sections?.pick(spec, { kind: 'face', name: 1 }, state);
      expect(picked?.profile).toEqual([6, 1]);
      expect(picked && sections?.pick(picked, { kind: 'face', name: 1 }, state)?.profile).toEqual([6]);
      expect(sections?.pick(spec, { kind: 'face', name: 2 }, state)).toBeNull();
    }
  });

  it('lofts the selected regions in the order selected without a start, connections, guides or points, added to every body', () => {
    expect(newLoft(stateWithFaces([8, 6, 5, 10, 7]), 'solid')).toEqual({
      type: 'loft',
      profile: [6],
      start: null,
      connections: [],
      guides: [],
      radial: true,
      influence: 'toNextSharp',
      firstPoint: null,
      lastPoint: null,
      result: { type: 'solid', operation: { type: 'add', scope: [9] } },
    });
  });

  it('takes a vertex, a point of a sketch or of a construction curve or the origin as the point it begins or ends in, the same pick clearing it', () => {
    const state = stateWithFaces([]);
    const spec = newLoft(state, 'solid');
    const first = FEATURES.loft.fields(spec).find((field) => field.id === 'firstPoint');
    const last = FEATURES.loft.fields(spec).find((field) => field.id === 'lastPoint');
    expect(first?.kinds).toEqual(['vertex', 'sketchPoint', 'curvePoint', 'origin']);
    const apex = last?.pick(spec, { kind: 'sketchPoint', name: 12 }, state);
    expect(apex?.lastPoint).toEqual({ type: 'on', reference: 12 });
    expect(apex && last?.items(apex)).toEqual([{ kind: 'name', name: 12 }]);
    expect(apex && last?.pick(apex, { kind: 'sketchPoint', name: 12 }, state)?.lastPoint).toBeNull();
    expect(apex && last?.pick(apex, { kind: 'vertex', name: 13 }, state)?.lastPoint).toEqual({
      type: 'on',
      reference: 13,
    });
    const origin = first?.pick(spec, { kind: 'origin' }, state);
    expect(origin?.firstPoint).toEqual({ type: 'origin' });
    expect(origin && first?.items(origin)).toEqual([{ kind: 'origin' }]);
    expect(origin && first?.remove(origin, { kind: 'origin' }).firstPoint).toBeNull();
    expect(first?.pick(spec, { kind: 'face', name: 17 }, state)).toBeNull();
    expect(apex && last?.renamed(apex, (name) => name + 100).lastPoint).toEqual({ type: 'on', reference: 112 });
  });

  it('holds the entities of its connections in a field that takes no pick and drops a connection with an entity', () => {
    const state = stateWithFaces([]);
    const spec = {
      ...newLoft(state, 'solid'),
      profile: [6, 9],
      connections: [
        {
          points: [
            { entity: 20, at: 0 },
            { entity: 30, at: 0.5 },
          ],
        },
        {
          points: [
            { entity: 21, at: 1 },
            { entity: 30, at: 0.25 },
          ],
        },
      ],
    };
    const connections = FEATURES.loft.fields(spec).find((field) => field.id === 'connections');
    expect(connections?.kinds).toEqual([]);
    expect(connections?.items(spec)).toEqual([
      { kind: 'name', name: 20 },
      { kind: 'name', name: 30 },
      { kind: 'name', name: 21 },
    ]);
    expect(connections?.pick(spec, { kind: 'edge', name: 20 }, state)).toBeNull();
    expect(connections?.remove(spec, { kind: 'name', name: 21 }).connections).toEqual([spec.connections[0]]);
    expect(connections?.remove(spec, { kind: 'name', name: 30 }).connections).toEqual([]);
  });

  it('takes one point of a sketch or a vertex as its start, which a new pick replaces and the same pick clears', () => {
    const state = stateWithFaces([]);
    const spec = newLoft(state, 'solid');
    const start = FEATURES.loft.fields(spec).find((field) => field.id === 'start');
    const picked = start?.pick(spec, { kind: 'sketchPoint', name: 12 }, state);
    expect(picked?.start).toBe(12);
    expect(picked && start?.pick(picked, { kind: 'sketchPoint', name: 13 }, state)?.start).toBe(13);
    expect(picked && start?.pick(picked, { kind: 'sketchPoint', name: 12 }, state)?.start).toBeNull();
    expect(start?.pick(spec, { kind: 'vertex', name: 3 }, state)?.start).toBe(3);
    expect(start?.pick(spec, { kind: 'edge', name: 3 }, state)).toBeNull();
    expect(picked && start?.remove(picked, { kind: 'name', name: 12 }).start).toBeNull();
    expect(picked && start?.items(picked)).toEqual([{ kind: 'name', name: 12 }]);
  });

  it('takes curves of sketches, edges and construction curves as guides, a pick toggling one, and no point', () => {
    const state = stateWithFaces([]);
    const spec = newLoft(state, 'solid');
    const guides = FEATURES.loft.fields(spec).find((field) => field.id === 'guides');
    expect(guides?.kinds).toEqual(['sketchCurve', 'edge', 'curve']);
    const curve = guides?.pick(spec, { kind: 'sketchCurve', name: 14 }, state);
    expect(curve?.guides).toEqual([14]);
    const both = curve && guides?.pick(curve, { kind: 'edge', name: 15 }, state);
    expect(both?.guides).toEqual([14, 15]);
    expect(both && guides?.pick(both, { kind: 'sketchCurve', name: 14 }, state)?.guides).toEqual([15]);
    expect(guides?.pick(spec, { kind: 'sketchPoint', name: 16 }, state)).toBeNull();
    expect(guides?.pick(spec, { kind: 'face', name: 17 }, state)).toBeNull();
    expect(both && guides?.remove(both, { kind: 'name', name: 15 }).guides).toEqual([14]);
    expect(both && guides?.items(both)).toEqual([
      { kind: 'name', name: 14 },
      { kind: 'name', name: 15 },
    ]);
    expect(curve && FEATURES.loft.complete({ ...curve, profile: [6, 9] })).toBe(true);
  });

  it('is complete with two sections at least, a point counted, and a scope where the operation needs one', () => {
    const spec = { ...newLoft(stateWithFaces([]), 'solid'), profile: [6, 9] };
    expect(MIN_LOFT_SECTIONS).toBe(2);
    expect(FEATURES.loft.complete(spec)).toBe(true);
    expect(FEATURES.loft.complete({ ...spec, profile: [6] })).toBe(false);
    expect(FEATURES.loft.complete({ ...spec, profile: [6], lastPoint: { type: 'origin' } })).toBe(true);
    expect(
      FEATURES.loft.complete({ ...spec, profile: [], firstPoint: { type: 'origin' }, lastPoint: { type: 'origin' } }),
    ).toBe(false);
    expect(FEATURES.loft.complete({ ...spec, result: { type: 'solid', operation: { type: 'add', scope: [] } } })).toBe(
      false,
    );
    expect(FEATURES.loft.fields(spec).map((field) => field.label)).toEqual([
      'loft.sections',
      'loft.start',
      'loft.guides',
      'loft.firstPoint',
      'loft.lastPoint',
      'toolBody.scope',
      'loft.connections',
    ]);
  });

  it('builds sheets of sections of regions, curves or edges, without an operation, and drops them for a solid', () => {
    const state = stateWithFaces([]);
    const solid = { ...newLoft(state, 'solid'), profile: [6] };
    const surface = withResultKind(solid, 'surface', state);
    expect(surface.result).toEqual({ type: 'surface' });
    const sections = FEATURES.loft.fields(surface).find((field) => field.id === 'regions');
    expect(sections?.kinds).toEqual(['region', 'face', 'sketchCurve', 'edge']);
    expect(sections?.hint).toBe('loft.contourSectionsHint');
    expect(FEATURES.loft.fields(solid).find((field) => field.id === 'regions')?.kinds).toEqual(['region', 'face']);
    const withCurve = sections?.pick(surface, { kind: 'sketchCurve', name: 14 }, state);
    expect(withCurve?.profile).toEqual([6, 14]);
    expect(withCurve && FEATURES.loft.complete(withCurve)).toBe(true);
    // A scope takes no pick while the loft builds sheets.
    const scope = FEATURES.loft.fields(surface).find((field) => field.id === 'scope');
    expect(scope?.pick(surface, { kind: 'face', name: 10 }, state)).toBeNull();
    const withEdge = withCurve && sections?.pick(withCurve, { kind: 'edge', name: 15 }, state);
    expect(withEdge?.profile).toEqual([6, 14, 15]);
    expect(withEdge && withResultKind(withEdge, 'solid', state)).toEqual(solid);
  });

  it('takes the selected edges into the sections of new sheets, besides regions and curves', () => {
    // 6 is a region, 7 and 8 are curves of a sketch, 5 is an edge, 1 is a face.
    const state = stateWithFaces([7, 5, 1, 6, 8, 2]);
    expect(newLoft(state, 'surface').profile).toEqual([7, 5, 1, 6, 8]);
    expect(newLoft(state, 'solid').profile).toEqual([1, 6]);
    // Other features that build sheets take no edges into their profile.
    expect(selectedProfile(state, 'surface')).toEqual([7, 6, 8]);
  });
});

/** A chamfer of one set. */
const chamferOf = (targets: readonly number[], measure: SpecOf<'chamfer'>['sets'][number]['measure']) =>
  ({
    type: 'chamfer',
    sets: [{ targets, measure }],
    propagate: true,
    propagatesOver: 'bodyAsRounded',
    corner: 'face',
  }) as const;

describe('a chamfer', () => {
  const measures = {
    equal: { type: 'equal', width: 2 },
    twoOffsets: { type: 'twoOffsets', first: 2, second: 3, flip: true },
    offsetAngle: { type: 'offsetAngle', width: 2, angle: 0.5, flip: true },
  } as const;

  it('starts on what the fillet starts on, with equal offsets', () => {
    expect(newChamfer(stateWithFaces([5, 1, 6, 9]))).toEqual({
      type: 'chamfer',
      sets: [
        { targets: newFillet(stateWithFaces([5, 1, 6, 9])).sets[0]?.targets, measure: { type: 'equal', width: 1 } },
      ],
      propagate: true,
      propagatesOver: 'bodyAsRounded',
      corner: 'face',
    });
    expect(newChamfer(stateWithFaces([1, 6]), { kind: 'edge', name: 5 }).sets[0]?.targets).toEqual([5]);
    expect(DEFAULT_CHAMFER_WIDTH).toBe(1);
  });

  it('keeps the first length and the side when its measure changes kind', () => {
    expect(measureOfKind(measures.equal, 'twoOffsets')).toEqual({
      type: 'twoOffsets',
      first: 2,
      second: 2,
      flip: false,
    });
    expect(measureOfKind(measures.equal, 'offsetAngle')).toEqual({
      type: 'offsetAngle',
      width: 2,
      angle: DEFAULT_CHAMFER_ANGLE,
      flip: false,
    });
    expect(measureOfKind(measures.twoOffsets, 'equal')).toEqual({ type: 'equal', width: 2 });
    expect(measureOfKind(measures.twoOffsets, 'offsetAngle')).toMatchObject({ width: 2, flip: true });
    expect(measureOfKind(measures.offsetAngle, 'twoOffsets')).toEqual({
      type: 'twoOffsets',
      first: 2,
      second: 2,
      flip: true,
    });
    expect(measureOfKind(measures.offsetAngle, 'equal')).toEqual({ type: 'equal', width: 2 });
    expect(measureOfKind(measures.twoOffsets, 'twoOffsets')).toMatchObject({ first: 2, flip: true });
  });

  it('is complete with targets in every set and valid numbers', () => {
    const zero = { type: 'offsetAngle', width: 1, angle: 0, flip: false } as const;
    const rightAngle = { type: 'offsetAngle', width: 1, angle: Math.PI / 2, flip: false } as const;
    expect(FEATURES.chamfer.complete(chamferOf([1], measures.equal))).toBe(true);
    expect(FEATURES.chamfer.complete(chamferOf([1], measures.twoOffsets))).toBe(true);
    expect(FEATURES.chamfer.complete(chamferOf([1], measures.offsetAngle))).toBe(true);
    expect(FEATURES.chamfer.complete(chamferOf([], measures.equal))).toBe(false);
    expect(FEATURES.chamfer.complete(chamferOf([1], zero))).toBe(false);
    expect(FEATURES.chamfer.complete(chamferOf([1], rightAngle))).toBe(false);
    expect(
      FEATURES.chamfer.complete({
        type: 'chamfer',
        sets: [],
        propagate: true,
        propagatesOver: 'bodyAsRounded',
        corner: 'face',
      }),
    ).toBe(false);
    expect(FEATURES.chamfer.previewModes).toBe(true);
  });

  it('has one selection field per set, like a fillet', () => {
    const chamfer = {
      type: 'chamfer',
      sets: [
        { targets: [1], measure: measures.equal },
        { targets: [], measure: measures.twoOffsets },
      ],
      propagate: true,
      propagatesOver: 'bodyAsRounded',
      corner: 'face',
    } as const;
    expect(FEATURES.chamfer.fields(chamfer).map((field) => field.id)).toEqual(['set:0', 'set:1']);
    expect(SPEC_NAMES.names(chamfer)).toEqual([1]);
    expect(SPEC_NAMES.renamed(chamfer, (name) => name + 100)).toMatchObject({ sets: [{ targets: [101] }, {}] });
  });
});

describe('crossSectionOfKind', () => {
  it('starts a conic at the parabola, keeps its rho while it stays a conic and drops it for the circle', () => {
    const circle = { type: 'circular' as const };
    expect(crossSectionOfKind('conic', circle)).toEqual({ type: 'conic', rho: DEFAULT_CONIC_RHO });
    const conic = { type: 'conic' as const, rho: 0.3 };
    expect(crossSectionOfKind('conic', conic)).toEqual(conic);
    expect(crossSectionOfKind('circular', conic)).toEqual(circle);
  });
});

describe('newFillet', () => {
  it('rounds the selected faces and edges with the default radius, nothing else of the selection', () => {
    expect(newFillet(stateWithFaces([5, 1, 6, 9]))).toEqual({
      type: 'fillet',
      sets: [{ targets: [5, 1], size: DEFAULT_FILLET_RADIUS, controls: [] }],
      sizeKind: 'radius',
      propagate: true,
      propagatesOver: 'bodyAsRounded',
      overflow: 'byConvexity',
      crossSection: { type: 'circular' },
      transition: 'straight',
    });
  });

  it('rounds the edge it is placed on as if it were the only selected object', () => {
    expect(newFillet(stateWithFaces([1, 6]), { kind: 'edge', name: 5 })).toEqual(newFillet(stateWithFaces([5])));
  });
});

describe('the registry of features', () => {
  it('lists the commands of the Features tab in panels, the commands of a panel in one section', () => {
    expect(featurePanels('features').map((entry) => entry.sections)).toEqual([
      [['sketch', 'spatialSketch', 'surfaceSketch', 'transformSketch', 'pasteSketch']],
      [['plane', 'constructionPoint', 'helix', 'projectCurve', 'editCurve']],
      [['extrude', 'revolve', 'sweep', 'loft', 'hole', 'rib']],
      [['fillet', 'chamfer', 'hollow', 'moveFace', 'draft', 'lip', 'pipeCut']],
      [['mirror', 'linearPattern', 'circularPattern', 'transform']],
      [['boolean', 'cutWithSurface', 'deleteFace', 'deleteBody', 'splitLine']],
      [['optimizeTopology']],
    ]);
  });

  it('lists on the Surfaces tab the commands of the features that work with sheets, in panels', () => {
    expect(featurePanels('surfaces').map((entry) => entry.sections)).toEqual([
      [['sketch', 'spatialSketch', 'surfaceSketch', 'transformSketch', 'pasteSketch']],
      [['plane', 'constructionPoint', 'helix', 'projectCurve', 'editCurve']],
      [['extrude', 'revolve', 'sweep', 'loft']],
      [['planarSurface', 'meowNurbs']],
      [
        [
          'pipeCut',
          'offsetSurface',
          'extendSurface',
          'freeform',
          'rebuildFace',
          'editNet',
          'alignSurface',
          'trimSurface',
          'mutualTrim',
          'enclose',
          'knit',
          'unknit',
          'thicken',
        ],
      ],
      [['mirror', 'linearPattern', 'circularPattern', 'transform']],
      [['boolean', 'cutWithSurface', 'deleteFace', 'deleteBody', 'splitLine']],
    ]);
  });

  it('lists a feature that only works with sheets on the Surfaces tab alone', () => {
    expect(FEATURES.trimSurface.tabs).toEqual(['surfaces']);
    expect(commandsOnTab('features')).not.toContain('trimSurface');
    expect(FEATURES.extendSurface.tabs).toEqual(['surfaces']);
    expect(commandsOnTab('features')).not.toContain('extendSurface');
    expect(FEATURES.fillet.tabs).toEqual(['features']);
    expect(commandsOnTab('surfaces')).not.toContain('fillet');
  });

  it('offers a sketch and a plane on a plane or a planar face, a point and a blend on an edge, a helix on a circle, nothing on a curved face', () => {
    const state = stateWithFaces([]);
    expect(placementCommands(state, { kind: 'basePlane', plane: 'Top' })).toEqual(['sketch', 'plane']);
    expect(placementCommands(state, { kind: 'face', name: 1 })).toEqual(['sketch', 'plane']);
    expect(placementCommands(state, { kind: 'plane', name: PLANE })).toEqual(['sketch', 'plane']);
    expect(placementCommands(state, { kind: 'plane', name: 31 })).toEqual([]);
    expect(placementCommands(state, { kind: 'face', name: 2 })).toEqual([]);
    expect(placementCommands(state, { kind: 'edge', name: 5 })).toEqual(['constructionPoint', 'fillet', 'chamfer']);
    expect(placementCommands(state, { kind: 'sketchCurve', name: 7 })).toEqual(['constructionPoint']);
    expect(placementCommands(state, { kind: 'sketchCurve', name: 8 })).toEqual(['constructionPoint', 'helix']);
    expect(placementCommands(state, { kind: 'vertex', name: 3 })).toEqual([]);
  });

  it('shows the base planes among the objects of a draft', () => {
    expect(fieldBasePlanes({ type: 'sketch', placement: { type: 'base', plane: 'Right' }, flip: false })).toEqual([
      'Right',
    ]);
    expect(fieldBasePlanes({ type: 'sketch', placement: { type: 'on', reference: 1 }, flip: false })).toEqual([]);
    expect(fieldBasePlanes(newPlane(stateWithFaces([]), { kind: 'basePlane', plane: 'Front' }))).toEqual(['Front']);
  });
});

describe('newSketch', () => {
  it('places the sketch on the plane or face it is opened on, before the selection', () => {
    expect(newSketch(stateWithFaces([1]), { kind: 'basePlane', plane: 'Front' }).placement).toEqual({
      type: 'base',
      plane: 'Front',
    });
    expect(newSketch(stateWithFaces([]), { kind: 'face', name: 2 }).placement).toEqual({ type: 'on', reference: 2 });
    expect(newSketch(stateWithFaces([1]), { kind: 'plane', name: PLANE }).placement).toEqual({
      type: 'on',
      reference: PLANE,
    });
  });

  it('places the sketch on the one selected face or plane, else on the default plane', () => {
    expect(newSketch(stateWithFaces([1])).placement).toEqual({ type: 'on', reference: 1 });
    expect(newSketch(stateWithFaces([PLANE])).placement).toEqual({ type: 'on', reference: PLANE });
    expect(newSketch(stateWithFaces([1, 2])).placement).toEqual(DEFAULT_PLANE_CHOICE);
    // A round face, on which no sketch lies.
    expect(newSketch(stateWithFaces([2])).placement).toEqual(DEFAULT_PLANE_CHOICE);
    expect(newSketch(stateWithFaces([]), { kind: 'edge', name: 7 }).placement).toEqual(DEFAULT_PLANE_CHOICE);
  });

  it('takes a planar face for its plane, and no round one', () => {
    const state = stateWithFaces([]);
    const spec = newSketch(state);
    const placement = FEATURES.sketch.fields(spec)[0];
    expect(placement?.pick(spec, { kind: 'face', name: 1 }, state)).toMatchObject({
      placement: { type: 'on', reference: 1 },
    });
    expect(placement?.pick(spec, { kind: 'face', name: 2 }, state)).toBeNull();
  });

  it('can be placed on base planes, the faces the kernel reports as planar and the planes of the view', () => {
    const s = stateWithFaces([]);
    expect(canStandOn(s, { kind: 'basePlane', plane: 'Right' })).toBe(true);
    expect(canStandOn(s, { kind: 'plane', name: PLANE })).toBe(true);
    expect(canStandOn(s, { kind: 'plane', name: 31 })).toBe(false);
    expect(canStandOn(s, { kind: 'face', name: 1 })).toBe(true);
    expect(canStandOn(s, { kind: 'face', name: 2 })).toBe(false);
    expect(canStandOn(s, { kind: 'face', name: 3 })).toBe(false);
    expect(canStandOn(s, { kind: 'edge', name: 7 })).toBe(false);
  });
});

/** The base of a new plane, which is one at a distance from it. */
function baseOf(spec: ReturnType<typeof newPlane>) {
  if (spec.definition.type !== 'offset') {
    throw new Error('a new plane lies at a distance from its base');
  }
  return spec.definition.base;
}

describe('newPlane', () => {
  it('lies at the default distance from the plane or face it is opened on, before the selection', () => {
    expect(newPlane(stateWithFaces([1]), { kind: 'plane', name: PLANE })).toEqual({
      type: 'plane',
      definition: {
        type: 'offset',
        base: { type: 'on', reference: PLANE },
        distance: DEFAULT_PLANE_DISTANCE,
        reverse: false,
      },
      flip: false,
    });
    expect(baseOf(newPlane(stateWithFaces([]), { kind: 'basePlane', plane: 'Right' }))).toEqual({
      type: 'base',
      plane: 'Right',
    });
  });

  it('lies on the one selected face or plane, else on the default plane', () => {
    expect(baseOf(newPlane(stateWithFaces([1])))).toEqual({ type: 'on', reference: 1 });
    expect(baseOf(newPlane(stateWithFaces([1, PLANE])))).toEqual(DEFAULT_PLANE_CHOICE);
    expect(baseOf(newPlane(stateWithFaces([]), { kind: 'edge', name: 5 }))).toEqual(DEFAULT_PLANE_CHOICE);
  });

  it('takes a base plane, a face or a plane into its field and falls back to the default plane', () => {
    const [field] = FEATURES.plane.fields(newPlane(stateWithFaces([])));
    const state = stateWithFaces([]);
    const spec = newPlane(state);
    expect(field?.kinds).toEqual(['basePlane', 'face', 'plane']);
    const onPlane = field?.pick(spec, { kind: 'plane', name: PLANE }, state);
    expect(onPlane && baseOf(onPlane)).toEqual({ type: 'on', reference: PLANE });
    expect(field?.items(onPlane ?? spec)).toEqual([{ kind: 'name', name: PLANE }]);
    expect(field?.pick(spec, { kind: 'edge', name: 5 }, state)).toBeNull();
    const removed = onPlane && field?.remove(onPlane, { kind: 'name', name: PLANE });
    expect(removed && baseOf(removed)).toEqual(DEFAULT_PLANE_CHOICE);
    expect(FEATURES.plane.complete(spec) && FEATURES.plane.previewable(spec)).toBe(true);
  });

  it('measures its distance in lengths and nothing else', () => {
    expect(PLANE_MEASURES.unit({ type: 'distance' })).toBe('length');
    const spec = newPlane(stateWithFaces([]));
    expect(PLANE_MEASURES.value(spec, { type: 'distance' })).toBe(DEFAULT_PLANE_DISTANCE);
    expect(PLANE_MEASURES.value(spec, { type: 'extent' })).toBeNull();
    expect(baseOf(PLANE_MEASURES.withValue(spec, { type: 'distance' }, 4))).toEqual(baseOf(spec));
    expect(PLANE_MEASURES.withValue(spec, { type: 'distance' }, 4).definition).toMatchObject({ distance: 4 });
    expect(PLANE_MEASURES.withValue(spec, { type: 'first' }, 4)).toBe(spec);
  });
});

/** A renaming for tests: every name 100 further. */
const plus = (id: number) => id + 100;

describe('SPEC_NAMES', () => {
  it('reads and replaces the face of a sketch on a face, and nothing of one on a base plane', () => {
    const onFace = { type: 'sketch', placement: { type: 'on', reference: 3 }, flip: false } as const;
    expect(SPEC_NAMES.names(onFace)).toEqual([3]);
    expect(SPEC_NAMES.renamed(onFace, plus)).toEqual({ ...onFace, placement: { type: 'on', reference: 103 } });
    const plane = {
      type: 'plane',
      definition: { type: 'offset', base: { type: 'on', reference: 4 }, distance: 2, reverse: true },
      flip: true,
    } as const;
    expect(SPEC_NAMES.names(plane)).toEqual([4]);
    expect(SPEC_NAMES.renamed(plane, plus)).toEqual({
      ...plane,
      definition: { ...plane.definition, base: { type: 'on', reference: 104 } },
    });
    const onBase = { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false } as const;
    expect(SPEC_NAMES.names(onBase)).toEqual([]);
    expect(SPEC_NAMES.renamed(onBase, plus)).toEqual(onBase);
  });

  it('reads and replaces the regions, the vertices of both ends and the scope of an extrusion', () => {
    const spec = {
      type: 'extrude',
      profile: [1, 2],
      extent: {
        type: 'twoSides',
        first: { type: 'upToVertex', vertex: 3, offset: 0 },
        second: { type: 'upToVertex', vertex: 4, offset: 0 },
      },
      flip: true,
      start: { type: 'sketch' },
      draft: null,
      secondDraft: null,
      direction: null,
      result: { type: 'solid', operation: { type: 'add', scope: [5] } },
    } as const;
    expect(SPEC_NAMES.names(spec).toSorted((a, b) => a - b)).toEqual([1, 2, 3, 4, 5]);
    expect(SPEC_NAMES.renamed(spec, plus)).toEqual({
      ...spec,
      profile: [101, 102],
      extent: {
        type: 'twoSides',
        first: { type: 'upToVertex', vertex: 103, offset: 0 },
        second: { type: 'upToVertex', vertex: 104, offset: 0 },
      },
      result: { type: 'solid', operation: { type: 'add', scope: [105] } },
    });
    const blind = {
      ...spec,
      extent: { type: 'oneSide', end: { type: 'blind', length: 2 } },
      result: { type: 'solid', operation: { type: 'newBody' } },
    } as const;
    expect(SPEC_NAMES.renamed(blind, plus)).toEqual({ ...blind, profile: [101, 102] });
    const upTo = {
      ...blind,
      extent: {
        type: 'twoSides',
        first: { type: 'upToFace', face: { type: 'on', reference: 6 }, offset: 0 },
        second: { type: 'upToBody', body: 7, offset: 0 },
      },
    } as const;
    expect(SPEC_NAMES.names(upTo).toSorted((a, b) => a - b)).toEqual([1, 2, 6, 7]);
    expect(SPEC_NAMES.renamed(upTo, plus)).toEqual({
      ...upTo,
      profile: [101, 102],
      extent: {
        type: 'twoSides',
        first: { type: 'upToFace', face: { type: 'on', reference: 106 }, offset: 0 },
        second: { type: 'upToBody', body: 107, offset: 0 },
      },
    });
    const onBase = {
      ...blind,
      extent: { type: 'oneSide', end: { type: 'upToFace', face: { type: 'base', plane: 'Top' }, offset: 0 } },
    } as const;
    expect(SPEC_NAMES.names(onBase).toSorted((a, b) => a - b)).toEqual([1, 2]);
  });

  it('reads and replaces the regions, the axis and the scope of a revolution, and the path of a sweep', () => {
    const revolve = {
      type: 'revolve',
      profile: [1],
      axis: 2,
      extent: { type: 'symmetric', angle: 1 },
      flip: false,
      result: { type: 'solid', operation: { type: 'add', scope: [3] } },
    } as const;
    expect(SPEC_NAMES.names(revolve)).toEqual([1, 2, 3]);
    expect(SPEC_NAMES.renamed(revolve, plus)).toEqual({
      ...revolve,
      profile: [101],
      axis: 102,
      result: { type: 'solid', operation: { type: 'add', scope: [103] } },
    });
    const sweep = {
      type: 'sweep',
      profile: [1],
      path: [4, 5],
      twist: 0.5,
      result: { type: 'solid', operation: { type: 'newBody' } },
      direction: { type: 'on', reference: 6 },
      orientation: 'followsPath',
    } as const;
    expect(SPEC_NAMES.names(sweep)).toEqual([1, 4, 5, 6]);
    expect(SPEC_NAMES.renamed(sweep, plus)).toEqual({
      ...sweep,
      profile: [101],
      path: [104, 105],
      direction: { type: 'on', reference: 106 },
    });
    const loft = {
      type: 'loft',
      profile: [1, 2],
      start: 4,
      connections: [],
      guides: [7],
      radial: true,
      influence: 'toNextSharp',
      firstPoint: null,
      lastPoint: { type: 'on', reference: 8 },
      result: { type: 'solid', operation: { type: 'remove', scope: [3] } },
    } as const;
    expect(SPEC_NAMES.names(loft)).toEqual([1, 2, 4, 7, 8, 3]);
    expect(SPEC_NAMES.renamed(loft, plus)).toEqual({
      ...loft,
      profile: [101, 102],
      start: 104,
      guides: [107],
      lastPoint: { type: 'on', reference: 108 },
      result: { type: 'solid', operation: { type: 'remove', scope: [103] } },
    });
    const withoutStart = { ...loft, start: null };
    expect(SPEC_NAMES.renamed(withoutStart, plus)).toEqual({
      ...withoutStart,
      profile: [101, 102],
      guides: [107],
      lastPoint: { type: 'on', reference: 108 },
      result: { type: 'solid', operation: { type: 'remove', scope: [103] } },
    });
    const connected = {
      ...loft,
      connections: [
        {
          points: [
            { entity: 5, at: 0 },
            { entity: 6, at: 0.5 },
          ],
        },
      ],
    };
    expect(SPEC_NAMES.names(connected)).toEqual([1, 2, 4, 7, 8, 3, 5, 6]);
    expect(SPEC_NAMES.renamed(connected, plus)).toMatchObject({
      connections: [
        {
          points: [
            { entity: 105, at: 0 },
            { entity: 106, at: 0.5 },
          ],
        },
      ],
    });
  });

  it('reads and replaces the targets of every set of a fillet, a name in two sets once', () => {
    const spec = {
      type: 'fillet',
      sets: [
        { targets: [1, 2], size: 1, controls: [] },
        { targets: [2, 3], size: 2, controls: [] },
      ],
      sizeKind: 'radius',
      propagate: true,
      propagatesOver: 'bodyAsRounded',
      overflow: 'byConvexity',
      crossSection: { type: 'circular' },
      transition: 'straight',
    } as const;
    expect(SPEC_NAMES.names(spec)).toEqual([1, 2, 3]);
    expect(SPEC_NAMES.renamed(spec, plus)).toEqual({
      ...spec,
      sets: [
        { targets: [101, 102], size: 1, controls: [] },
        { targets: [102, 103], size: 2, controls: [] },
      ],
    });
  });
});

describe('nameListField', () => {
  interface Held {
    readonly names: readonly number[];
    readonly other: string;
  }
  const texts = { id: 'held', label: 'toolBody.regions', hint: 'toolBody.regionsHint', kinds: ['edge'] } as const;
  const get = (spec: Held) => spec.names;
  const set = (spec: Held, names: readonly number[]): Held => ({ ...spec, names });
  const field = nameListField(texts, get, set);
  const spec: Held = { names: [4, 5], other: 'kept' };
  const state = stateWithFaces([]);

  it('shows the names as items', () => {
    expect(field.items(spec)).toEqual([
      { kind: 'name', name: 4 },
      { kind: 'name', name: 5 },
    ]);
  });

  it('toggles a picked object of its kinds and keeps the rest of the parameters', () => {
    expect(field.pick(spec, { kind: 'edge', name: 6 }, state)).toEqual({ names: [4, 5, 6], other: 'kept' });
    expect(field.pick(spec, { kind: 'edge', name: 4 }, state)).toEqual({ names: [5], other: 'kept' });
  });

  it('refuses an object of another kind and a base plane', () => {
    expect(field.pick(spec, { kind: 'face', name: 6 }, state)).toBeNull();
    expect(field.pick(spec, { kind: 'basePlane', plane: 'Top' }, state)).toBeNull();
  });

  it('toggles the name `accept` makes of the hit, or refuses the hit if it makes none', () => {
    const accepted = nameListField(texts, get, set, (hit: PickedObject, held) =>
      hit.kind === 'face' && held.other === 'kept' ? 9 : null,
    );
    expect(accepted.pick(spec, { kind: 'face', name: 1 }, state)).toEqual({ names: [4, 5, 9], other: 'kept' });
    expect(accepted.pick(spec, { kind: 'edge', name: 4 }, state)).toBeNull();
    expect(accepted.pick({ ...spec, other: '' }, { kind: 'face', name: 1 }, state)).toBeNull();
  });

  it('removes a name item and ignores a base plane', () => {
    expect(field.remove(spec, { kind: 'name', name: 4 })).toEqual({ names: [5], other: 'kept' });
    expect(field.remove(spec, { kind: 'basePlane', plane: 'Top' })).toBe(spec);
  });

  it('renames every name', () => {
    expect(field.renamed(spec, (name) => name + 10)).toEqual({ names: [14, 15], other: 'kept' });
  });
});

describe('optionalNameField', () => {
  interface Held {
    readonly name: number | null;
    readonly other: string;
  }
  const texts = { id: 'held', label: 'loft.start', hint: 'loft.startHint', kinds: ['vertex'] } as const;
  const field = optionalNameField(
    texts,
    (spec: Held) => spec.name,
    (spec: Held, name: number | null): Held => ({ ...spec, name }),
  );
  const spec: Held = { name: 4, other: 'kept' };
  const state = stateWithFaces([]);

  it('shows the name as an item, none while empty', () => {
    expect(field.items(spec)).toEqual([{ kind: 'name', name: 4 }]);
    expect(field.items({ ...spec, name: null })).toEqual([]);
  });

  it('replaces the name by a picked object of its kinds, clears it by the same, and refuses another kind', () => {
    expect(field.pick(spec, { kind: 'vertex', name: 6 }, state)).toEqual({ name: 6, other: 'kept' });
    expect(field.pick(spec, { kind: 'vertex', name: 4 }, state)).toEqual({ name: null, other: 'kept' });
    expect(field.pick(spec, { kind: 'edge', name: 6 }, state)).toBeNull();
  });

  it('is emptied by removing and renames its name', () => {
    expect(field.remove(spec, { kind: 'name', name: 4 })).toEqual({ name: null, other: 'kept' });
    expect(field.renamed(spec, (name) => name + 10)).toEqual({ name: 14, other: 'kept' });
    const empty = { ...spec, name: null };
    expect(field.renamed(empty, (name) => name + 10)).toBe(empty);
  });
});

describe('chosenPlane', () => {
  it('is the object it is given, then the one selected face or plane, and else none', () => {
    expect(chosenPlane(stateWithFaces([1]), { kind: 'basePlane', plane: 'Right' })).toEqual({
      type: 'base',
      plane: 'Right',
    });
    expect(chosenPlane(stateWithFaces([1]), { kind: 'edge', name: 7 })).toEqual({ type: 'on', reference: 1 });
    expect(chosenPlane(stateWithFaces([]), null)).toBeNull();
    expect(chosenPlane(stateWithFaces([1, 2]), null)).toBeNull();
  });
});

describe('startingChoice', () => {
  it('prefers the object it is given, then the one selected face or plane, then the default plane', () => {
    expect(startingChoice(stateWithFaces([1]), { kind: 'basePlane', plane: 'Right' })).toEqual({
      type: 'base',
      plane: 'Right',
    });
    expect(startingChoice(stateWithFaces([1]), null)).toEqual({ type: 'on', reference: 1 });
    expect(startingChoice(stateWithFaces([1]), { kind: 'edge', name: 7 })).toEqual({ type: 'on', reference: 1 });
    expect(startingChoice(stateWithFaces([]), null)).toEqual(DEFAULT_PLANE_CHOICE);
  });
});

describe('the delete features', () => {
  it('accepts Bodies directly and deduplicates their Faces in selection order', () => {
    const state = stateWithFaces([11, 6, 1, 9, 3], true);
    expect(newDeleteBody(state)).toEqual({ type: 'deleteBody', bodies: [11, 9] });
  });

  it('start from the selected faces, and from the bodies of the selected faces, each once', () => {
    // 1 and 2 are faces of the body 9, 6 is a region of a sketch.
    const state = stateWithFaces([1, 6, 2]);
    expect(newDeleteFace(state)).toEqual({ type: 'deleteFace', faces: [1, 2], option: 'delete' });
    expect(newDeleteBody(state)).toEqual({ type: 'deleteBody', bodies: [9] });
    expect(newDeleteFace(stateWithFaces([]))).toEqual({ type: 'deleteFace', faces: [], option: 'delete' });
  });

  it('are complete with something to delete, and show what remains in full', () => {
    const faces = { type: 'deleteFace' as const, faces: [1], option: 'delete' as const };
    const bodies = { type: 'deleteBody' as const, bodies: [9] };
    expect(FEATURES.deleteFace.complete(faces)).toBe(true);
    expect(FEATURES.deleteFace.complete({ ...faces, faces: [] })).toBe(false);
    expect(FEATURES.deleteBody.complete(bodies)).toBe(true);
    expect(FEATURES.deleteBody.previewable({ ...bodies, bodies: [] })).toBe(false);
    expect(FEATURES.deleteFace.defaultPreview(faces)).toBe('full');
    expect(FEATURES.deleteBody.defaultPreview(bodies)).toBe('full');
  });

  it('pick faces, and bodies by a face, a pick toggling one', () => {
    const state = stateWithFaces([]);
    const none = { type: 'deleteFace' as const, faces: [], option: 'patch' as const };
    const faces = FEATURES.deleteFace.fields(none)[0];
    const picked = faces?.pick(none, { kind: 'face', name: 1 }, state);
    expect(picked).toEqual({ ...none, faces: [1] });
    expect(picked && faces?.pick(picked, { kind: 'face', name: 1 }, state)).toEqual(none);
    expect(faces?.pick(none, { kind: 'edge', name: 3 }, state)).toBeNull();
    const bodies = FEATURES.deleteBody.fields({ type: 'deleteBody', bodies: [] })[0];
    expect(bodies?.pick({ type: 'deleteBody', bodies: [] }, { kind: 'face', name: 1 }, state)).toEqual({
      type: 'deleteBody',
      bodies: [9],
    });
    expect(SPEC_NAMES.names({ type: 'deleteFace', faces: [1, 2], option: 'delete' })).toEqual([1, 2]);
    expect(SPEC_NAMES.renamed({ type: 'deleteBody', bodies: [9] }, (name) => name + 100)).toEqual({
      type: 'deleteBody',
      bodies: [109],
    });
  });
});

describe('the trim surface feature', () => {
  const atBodies = {
    type: 'trimSurface' as const,
    targets: [11],
    tool: { type: 'bodies' as const, bodies: [9] },
    keep: 'front' as const,
  };
  const atPlane = {
    ...atBodies,
    tool: { type: 'plane' as const, plane: { type: 'base' as const, plane: 'Right' as const } },
  };

  it('starts from the surface bodies of the selected faces, at bodies still to pick, keeping the front', () => {
    // 1 is a face of the solid 9, 3 the face of the surface body 11.
    expect(newTrimSurface(stateWithFaces([1, 3], true))).toEqual({ ...atBodies, tool: { type: 'bodies', bodies: [] } });
    expect(newTrimSurface(stateWithFaces([1])).targets).toEqual([]);
  });

  it('is complete with a surface to trim and a body or a plane to trim it at, and shows the result in full', () => {
    expect(FEATURES.trimSurface.complete(atBodies)).toBe(true);
    expect(FEATURES.trimSurface.complete({ ...atBodies, targets: [] })).toBe(false);
    expect(FEATURES.trimSurface.complete({ ...atBodies, tool: { type: 'bodies', bodies: [] } })).toBe(false);
    expect(FEATURES.trimSurface.previewable(atPlane)).toBe(true);
    expect(FEATURES.trimSurface.defaultPreview(atBodies)).toBe('full');
  });

  it('picks surface bodies to trim and any body to trim at, each by a face', () => {
    const state = stateWithFaces([], true);
    const empty = { ...atBodies, targets: [], tool: { type: 'bodies' as const, bodies: [] } };
    const [targets, tool] = FEATURES.trimSurface.fields(empty);
    expect(targets?.pick(empty, { kind: 'face', name: 3 }, state)).toEqual({ ...empty, targets: [11] });
    expect(targets?.pick(empty, { kind: 'face', name: 1 }, state)).toBeNull();
    expect(pickedSheet({ kind: 'edge', name: 5 }, state)).toBeNull();
    expect(tool?.pick(empty, { kind: 'face', name: 1 }, state)).toEqual({
      ...empty,
      tool: { type: 'bodies', bodies: [9] },
    });
    expect(tool?.pick(empty, { kind: 'face', name: 3 }, state)).toEqual({
      ...empty,
      tool: { type: 'bodies', bodies: [11] },
    });
  });

  it('takes a plane picked into the field of the bodies as the tool, and keeps that field the active one', () => {
    const state = stateWithFaces([], true);
    const [, bodies] = FEATURES.trimSurface.fields(atBodies);
    expect(bodies?.kinds).toEqual(['face', 'basePlane', 'plane']);
    expect(bodies?.pick(atBodies, { kind: 'basePlane', plane: 'Right' }, state)).toEqual(atPlane);
    expect(bodies?.pick(atBodies, { kind: 'plane', name: PLANE }, state)?.tool).toEqual({
      type: 'plane',
      plane: { type: 'on', reference: PLANE },
    });
    // A face stands for its body while the tool is bodies, not for the plane it lies in.
    expect(bodies?.pick(atBodies, { kind: 'face', name: 3 }, state)?.tool).toEqual({ type: 'bodies', bodies: [9, 11] });
    const [, plane] = FEATURES.trimSurface.fields(atPlane);
    expect(plane?.id).toBe(bodies?.id);
  });

  it('picks a plane to trim at once the tool is a plane, and forgets the tool of the other kind', () => {
    const state = stateWithFaces([], true);
    expect(withToolKind(atBodies, 'bodies')).toBe(atBodies);
    const plane = withToolKind(atBodies, 'plane');
    expect(plane.tool).toEqual({ type: 'plane', plane: { type: 'base', plane: 'Top' } });
    const [, tool] = FEATURES.trimSurface.fields(plane);
    expect(tool?.pick(plane, { kind: 'basePlane', plane: 'Right' }, state)).toEqual(atPlane);
    expect(tool?.pick(plane, { kind: 'plane', name: PLANE }, state)?.tool).toEqual({
      type: 'plane',
      plane: { type: 'on', reference: PLANE },
    });
    expect(withToolKind(atPlane, 'bodies').tool).toEqual({ type: 'bodies', bodies: [] });
  });

  it('holds its names in its fields, those of the tool of either kind', () => {
    expect(SPEC_NAMES.names(atBodies)).toEqual([11, 9]);
    expect(SPEC_NAMES.names({ ...atPlane, tool: { type: 'plane', plane: { type: 'on', reference: PLANE } } })).toEqual([
      11,
      PLANE,
    ]);
    expect(SPEC_NAMES.names(atPlane)).toEqual([11]);
    expect(SPEC_NAMES.renamed(atBodies, (name) => name + 100)).toEqual({
      ...atBodies,
      targets: [111],
      tool: { type: 'bodies', bodies: [109] },
    });
  });
});

describe('the cut with surface feature', () => {
  const atBodies = {
    type: 'cutWithSurface' as const,
    targets: [9],
    tool: { type: 'bodies' as const, bodies: [11] },
    keep: 'front' as const,
  };
  const atPlane = {
    ...atBodies,
    tool: { type: 'plane' as const, plane: { type: 'base' as const, plane: 'Right' as const } },
  };

  it('starts from the solids of the selected faces, at bodies still to pick, keeping the front', () => {
    // 1 is a face of the solid 9, 3 the face of the surface body 11.
    expect(newCutWithSurface(stateWithFaces([1, 3], true))).toEqual({
      ...atBodies,
      tool: { type: 'bodies', bodies: [] },
    });
    expect(newCutWithSurface(stateWithFaces([3], true)).targets).toEqual([]);
  });

  it('is complete with a solid to cut and a body or a plane to cut it at, and shows the result in full', () => {
    expect(FEATURES.cutWithSurface.complete(atBodies)).toBe(true);
    expect(FEATURES.cutWithSurface.complete({ ...atBodies, targets: [] })).toBe(false);
    expect(FEATURES.cutWithSurface.complete({ ...atBodies, tool: { type: 'bodies', bodies: [] } })).toBe(false);
    expect(FEATURES.cutWithSurface.previewable(atPlane)).toBe(true);
    expect(FEATURES.cutWithSurface.defaultPreview(atBodies)).toBe('full');
  });

  it('picks solids to cut by a face, and a body or a plane to cut at in the one field of the tool', () => {
    const state = stateWithFaces([], true);
    const empty = { ...atBodies, targets: [], tool: { type: 'bodies' as const, bodies: [] } };
    const [targets, tool] = FEATURES.cutWithSurface.fields(empty);
    expect(targets?.pick(empty, { kind: 'face', name: 1 }, state)).toEqual({ ...empty, targets: [9] });
    expect(targets?.pick(empty, { kind: 'face', name: 3 }, state)).toBeNull();
    expect(tool?.pick(empty, { kind: 'face', name: 3 }, state)).toEqual({
      ...empty,
      tool: { type: 'bodies', bodies: [11] },
    });
    expect(tool?.pick(empty, { kind: 'basePlane', plane: 'Right' }, state)).toEqual({ ...empty, tool: atPlane.tool });
    const [, plane] = FEATURES.cutWithSurface.fields(atPlane);
    expect(plane?.id).toBe(tool?.id);
    expect(withToolKind(atPlane, 'bodies').tool).toEqual({ type: 'bodies', bodies: [] });
  });

  it('is listed on both tabs of features among what combines bodies', () => {
    expect(FEATURES.cutWithSurface.tabs).toEqual(['features', 'surfaces']);
    expect(FEATURES.cutWithSurface.group).toBe('combine');
  });

  it('holds its names in its fields, those of the tool of either kind', () => {
    expect(SPEC_NAMES.names(atBodies)).toEqual([9, 11]);
    expect(SPEC_NAMES.names(atPlane)).toEqual([9]);
    expect(SPEC_NAMES.renamed(atBodies, (name) => name + 100)).toEqual({
      ...atBodies,
      targets: [109],
      tool: { type: 'bodies', bodies: [111] },
    });
  });
});

describe('the linear pattern', () => {
  const first = {
    direction: { type: 'base' as const, axis: 'X' as const },
    flip: false,
    spacing: 10,
    count: 2,
    upTo: null,
    increment: 0,
    varySketch: false,
  };
  const linear = {
    type: 'linearPattern' as const,
    seed: bodiesSeed([9]),
    first,
    second: null,
    seedOnly: false,
    skip: [],
    propagate: false,
    vary: { variations: [], modified: [] },
  };

  it('starts with the body of the selected face, once along X', () => {
    expect(newLinearPattern(stateWithFaces([1, 2]))).toEqual({
      ...linear,
      first: { ...first, spacing: DEFAULT_LINEAR_SPACING, count: DEFAULT_LINEAR_COUNT },
    });
    expect(newLinearPattern(stateWithFaces([])).seed).toEqual(bodiesSeed([9]));
  });

  it('starts a second direction across the first', () => {
    expect(secondAcross(first).direction).toEqual({ type: 'base', axis: 'Y' });
    expect(secondAcross({ ...first, direction: { type: 'on', reference: 5 } }).direction).toEqual({
      type: 'base',
      axis: 'X',
    });
    expect(secondAcross({ ...first, spacing: 7 })).toMatchObject({ spacing: 7, count: DEFAULT_LINEAR_COUNT });
  });

  it('takes a direction from an edge, a sketch curve, a face or a plane, and falls back to X', () => {
    const state = stateWithFaces([]);
    const [direction] = FEATURES.linearPattern.fields(linear);
    expect(direction?.id).toBe('first');
    const onEdge = direction?.pick(linear, { kind: 'edge', name: 5 }, state);
    expect(onEdge).toEqual({ ...linear, first: { ...first, direction: { type: 'on', reference: 5 } } });
    expect(direction?.items(onEdge ?? linear)).toEqual([{ kind: 'name', name: 5 }]);
    expect(direction?.items(linear)).toEqual([]);
    expect(direction?.pick(onEdge ?? linear, { kind: 'edge', name: 5 }, state)).toEqual(linear);
    expect(direction?.remove(onEdge ?? linear, { kind: 'name', name: 5 })).toEqual(linear);
    expect(direction?.pick(linear, { kind: 'vertex', name: 7 }, state)).toBeNull();
    expect(SPEC_NAMES.renamed(onEdge ?? linear, (name) => name + 100)).toMatchObject({
      seed: bodiesSeed([109]),
      first: { direction: { type: 'on', reference: 105 } },
    });
  });

  it('picks the scope of the operation of the copies of bodies by faces, and none for new bodies', () => {
    const state = stateWithFaces([]);
    const scope = FEATURES.linearPattern.fields(linear).find((field) => field.id === 'scope');
    expect(scope?.pick(linear, { kind: 'face', name: 2 }, state)).toBeNull();
    const adding = {
      ...linear,
      seed: { type: 'bodies' as const, bodies: [9], operation: { type: 'add' as const, scope: [] } },
    };
    expect(scope?.pick(adding, { kind: 'face', name: 2 }, state)?.seed).toEqual({
      type: 'bodies',
      bodies: [9],
      operation: { type: 'add', scope: [9] },
    });
  });

  it('has a field for the second direction only while there is one', () => {
    const two = { ...linear, second: secondAcross(first) };
    expect(FEATURES.linearPattern.fields(linear).map((field) => field.id)).toEqual([
      'first',
      'firstUpTo',
      'firstFrom',
      'features',
      'bodies',
      'scope',
      'planes',
    ]);
    expect(FEATURES.linearPattern.fields(two).map((field) => field.id)).toEqual([
      'first',
      'second',
      'firstUpTo',
      'firstFrom',
      'secondUpTo',
      'secondFrom',
      'features',
      'bodies',
      'scope',
      'planes',
    ]);
  });

  it('reaches up to a picked reference, measured from a picked point of the seed, until the reference is removed', () => {
    const state = stateWithFaces([]);
    const fields = FEATURES.linearPattern.fields(linear);
    const reference = fields.find((field) => field.id === 'firstUpTo');
    const from = fields.find((field) => field.id === 'firstFrom');
    const reaching = reference?.pick(linear, { kind: 'plane', name: PLANE }, state);
    expect(reaching?.first.upTo).toEqual({
      reference: PLANE,
      offset: 0,
      reverseOffset: false,
      given: 'spacing',
      from: null,
    });
    expect(reference?.pick(linear, { kind: 'edge', name: 5 }, state)).toBeNull();
    const measured = from?.pick(reaching ?? linear, { kind: 'vertex', name: 4 }, state);
    expect(measured?.first.upTo?.from).toBe(4);
    expect(from?.pick(linear, { kind: 'vertex', name: 4 }, state)).toEqual(linear);
    expect(reference?.remove(measured ?? linear, { kind: 'name', name: PLANE }).first.upTo).toBeNull();
    expect(upToReference({ ...first, upTo: null, increment: 0, varySketch: false }, 3).upTo?.reference).toBe(3);
  });

  it('is complete with a body or a feature', () => {
    expect(FEATURES.linearPattern.complete(linear)).toBe(true);
    expect(FEATURES.linearPattern.previewable({ ...linear, seed: bodiesSeed([]) })).toBe(false);
    expect(
      FEATURES.linearPattern.complete({ ...linear, seed: { type: 'features', features: [4], geometry: false } }),
    ).toBe(true);
  });
});

/** A linear pattern of `seed` along X. */
function linearOf(seed: SeedSpec) {
  return {
    type: 'linearPattern' as const,
    seed,
    first: {
      direction: { type: 'base' as const, axis: 'X' as const },
      flip: false,
      spacing: 10,
      count: 2,
      upTo: null,
      increment: 0,
      varySketch: false,
    },
    second: null,
    seedOnly: false,
    skip: [],
    propagate: false,
    vary: { variations: [], modified: [] },
  } as const;
}

/** A computed feature of the tree named `name` with `spec`. */
function featureRow(name: number, spec: Revived<FeatureSpec>) {
  return {
    name,
    spec,
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'ok' as const },
    warnings: [],
  };
}

describe('the seed of a pattern or a mirror', () => {
  it('takes features by their rows in the tree, and a pick of the other kind switches the seed', () => {
    const state = stateWithFaces([]);
    const fields = FEATURES.linearPattern.fields(linearOf(bodiesSeed([9])));
    const features = fields.find((field) => field.id === 'features');
    const bodyField = fields.find((field) => field.id === 'bodies');
    const picked = features?.pick(linearOf(bodiesSeed([9])), { kind: 'feature', name: 4 }, state);
    expect(picked?.seed).toEqual({ type: 'features', features: [4], geometry: false });
    // A pick keeps Geometry pattern as the seed had it.
    expect(
      features?.pick(linearOf({ type: 'features', features: [4], geometry: true }), { kind: 'face', name: 1 }, state)
        ?.seed,
    ).toEqual({
      type: 'features',
      features: [4, 21],
      geometry: true,
    });
    expect(
      bodyField?.pick(
        linearOf({ type: 'features', features: [4], geometry: false }),
        { kind: 'feature', name: 4 },
        state,
      ),
    ).toBeNull();
    expect(
      bodyField?.pick(linearOf({ type: 'features', features: [4], geometry: false }), { kind: 'face', name: 1 }, state)
        ?.seed,
    ).toEqual(bodiesSeed([9]));
  });

  it('takes construction planes picked in the view or by their rows in the tree', () => {
    const state = stateWithFaces([]);
    const fields = FEATURES.linearPattern.fields(linearOf(bodiesSeed([9])));
    const planes = fields.find((field) => field.id === 'planes');
    const picked = planes?.pick(linearOf(bodiesSeed([9])), { kind: 'plane', name: PLANE }, state);
    expect(picked?.seed).toEqual({ type: 'planes', planes: [PLANE] });
    expect(planes?.pick(linearOf({ type: 'planes', planes: [] }), { kind: 'face', name: 1 }, state)).toBeNull();
    expect(withSeedKind({ type: 'planes', planes: [PLANE] }, 'bodies')).toEqual(bodiesSeed([]));
  });

  it('takes a feature also by one of its faces, as the kernel names the feature of the face', () => {
    const state = stateWithFaces([]);
    const fields = FEATURES.linearPattern.fields(linearOf({ type: 'features', features: [], geometry: false }));
    const features = fields.find((field) => field.id === 'features');
    const picked = features?.pick(
      linearOf({ type: 'features', features: [], geometry: false }),
      { kind: 'face', name: 1 },
      state,
    );
    expect(picked?.seed).toEqual({ type: 'features', features: [21], geometry: false });
  });

  it('renames only the names of its own kind', () => {
    const renamed = SPEC_NAMES.renamed(
      linearOf({ type: 'features', features: [4], geometry: false }),
      (name) => name + 100,
    );
    expect(renamed).toMatchObject({ seed: { type: 'features', features: [104], geometry: false } });
    expect(SPEC_NAMES.names(linearOf({ type: 'features', features: [4], geometry: false }))).toEqual([4]);
  });

  it('switches its kind empty, and stays as it is when switched to its own kind', () => {
    const seed: SeedSpec = bodiesSeed([9]);
    expect(withSeedKind(seed, 'features')).toEqual({ type: 'features', features: [], geometry: false });
    expect(withSeedKind(seed, 'bodies')).toBe(seed);
    expect(seedComplete({ type: 'features', features: [], geometry: false })).toBe(false);
  });

  it('starts with the features selected in the tree that change bodies, else with bodies', () => {
    const sketch = featureRow(20, newSketch(stateWithFaces([])));
    const extrude = featureRow(21, linearOf(bodiesSeed([9])));
    const part = {
      features: [sketch, extrude],
      rollback: 2,
      canUndo: false,
      canRedo: false,
      variables: [],
      appearance: { part: null, features: [], faces: [] },
    };
    const state = { ...stateWithFaces([]), part };
    expect(startingSeed({ ...state, selection: [20, 21] })).toEqual({
      type: 'features',
      features: [21],
      geometry: false,
    });
    expect(startingSeed({ ...state, selection: [20] })).toEqual(bodiesSeed([9]));
  });
});

describe('the instances to skip', () => {
  it('skips an instance clicked once and brings it back when clicked again, the others kept in their order', () => {
    const skip = [{ first: 2, second: 1 }];
    const added = toggledSkip(skip, { first: 1, second: 3 });
    expect(added).toEqual([
      { first: 2, second: 1 },
      { first: 1, second: 3 },
    ]);
    expect(toggledSkip(added, { first: 2, second: 1 })).toEqual([{ first: 1, second: 3 }]);
  });

  it('tells instances apart by both indices', () => {
    expect(sameInstance({ first: 2, second: 1 }, { first: 2, second: 1 })).toBe(true);
    expect(sameInstance({ first: 2, second: 1 }, { first: 1, second: 2 })).toBe(false);
  });
});

describe('the circular pattern', () => {
  it('starts with the body of the selected face, spread evenly over a full turn about Z', () => {
    expect(newCircularPattern(stateWithFaces([1]))).toEqual({
      type: 'circularPattern',
      seed: bodiesSeed([9]),
      axis: { type: 'base', axis: 'Z' },
      flip: false,
      first: { spacing: { type: 'equal', total: 2 * Math.PI }, count: DEFAULT_CIRCULAR_COUNT, increment: 0 },
      second: null,
      skip: [],
      propagate: false,
      vary: { variations: [], modified: [] },
    });
  });

  it('keeps the instances of a full turn where they are when the spacing changes its kind', () => {
    const equal = { spacing: { type: 'equal' as const, total: 2 * Math.PI }, count: 6, increment: 0 };
    const instance = withSpacingMode(equal, 'instance');
    expect(instance).toEqual({ spacing: { type: 'instance', angle: Math.PI / 3 }, count: 6, increment: 0 });
    expect(withSpacingMode(instance, 'equal')).toEqual(equal);
    expect(withSpacingMode(equal, 'equal')).toBe(equal);
    // Equal spacing takes no increment: switching to it drops one.
    expect(withSpacingMode({ ...instance, increment: 0.1 }, 'equal')).toEqual(equal);
  });

  it('takes the axis from a picked object and only from one that can give a line or a direction', () => {
    expect(pickedAxis({ kind: 'face', name: 1 })).toEqual({ type: 'on', reference: 1 });
    expect(pickedAxis({ kind: 'sketchCurve', name: 4 })).toEqual({ type: 'on', reference: 4 });
    expect(pickedAxis({ kind: 'plane', name: 8 })).toEqual({ type: 'on', reference: 8 });
    expect(pickedAxis({ kind: 'region', name: 6 })).toBeNull();
    expect(pickedAxis({ kind: 'basePlane', plane: 'Top' })).toBeNull();
    expect(pickedAxis({ kind: 'origin' })).toBeNull();
  });
});

/** A seed of the bodies `names`, each copy a body of its own. */
const bodySeed = bodiesSeed;

describe('the mirror feature', () => {
  const mirror = {
    type: 'mirror' as const,
    plane: { type: 'on' as const, reference: 1 },
    seed: { ...bodySeed([9]), operation: { type: 'add' as const, scope: [9] } },
    propagate: false,
  };

  it('starts in the selected planar face with the body of that face, added to its image (merge solids)', () => {
    expect(newMirror(stateWithFaces([1]), 'solid')).toEqual(mirror);
  });

  it('keeps the image a body of its own where new features build sheets, which the kernel does not unite', () => {
    expect(newMirror(stateWithFaces([1]), 'surface')).toEqual({ ...mirror, seed: bodySeed([9]) });
  });

  it('starts in the default plane with the one body of the part where nothing is selected', () => {
    expect(newMirror(stateWithFaces([]), 'solid')).toEqual({ ...mirror, plane: DEFAULT_PLANE_CHOICE });
  });

  it('starts in a selected construction plane, which is no body', () => {
    expect(newMirror(stateWithFaces([PLANE]), 'solid')).toEqual({ ...mirror, plane: { type: 'on', reference: PLANE } });
  });

  it('is complete with a body', () => {
    expect(mirrorComplete(mirror)).toBe(true);
    expect(mirrorComplete({ ...mirror, seed: bodySeed([]) })).toBe(false);
    expect(FEATURES.mirror.previewable({ ...mirror, seed: bodySeed([]) })).toBe(false);
  });

  it('takes a plane and the bodies of picked faces, and falls back to the default plane', () => {
    const state = stateWithFaces([]);
    const [plane, features, bodyField] = FEATURES.mirror.fields(mirror);
    expect([plane?.id, features?.id, bodyField?.id]).toEqual(['plane', 'features', 'bodies']);
    const onBase = plane?.pick(mirror, { kind: 'basePlane', plane: 'Right' }, state);
    expect(onBase).toEqual({ ...mirror, plane: { type: 'base', plane: 'Right' } });
    expect(fieldBasePlanes(onBase ?? mirror)).toEqual(['Right']);
    expect(plane?.remove(mirror, { kind: 'name', name: 1 })).toEqual({ ...mirror, plane: DEFAULT_PLANE_CHOICE });
    // A face stands for its body: picked again, the body leaves the list.
    // The operation of the copies stays as the bodies change.
    const none = { ...mirror, seed: { ...mirror.seed, bodies: [] } };
    expect(bodyField?.pick(mirror, { kind: 'face', name: 2 }, state)).toEqual(none);
    expect(bodyField?.pick(none, { kind: 'face', name: 2 }, state)).toEqual(mirror);
    expect(bodyField?.pick(mirror, { kind: 'edge', name: 5 }, state)).toBeNull();
  });

  it('reads and replaces the names of its plane and its bodies', () => {
    expect(SPEC_NAMES.names(mirror)).toEqual([1, 9]);
    expect(SPEC_NAMES.renamed(mirror, (name) => name + 100)).toEqual({
      ...mirror,
      plane: { type: 'on', reference: 101 },
      seed: { ...bodySeed([109]), operation: { type: 'add', scope: [109] } },
    });
    expect(SPEC_NAMES.names({ ...mirror, plane: DEFAULT_PLANE_CHOICE })).toEqual([9]);
  });
});

describe('the thicken feature', () => {
  // 3 is the face of the surface body 11, 1 a face of the solid 9.
  const thicken = { type: 'thicken' as const, bodies: [11], thickness: 4, side: 'both' as const };

  it('starts from the surface bodies of the selected faces, thickened in front by the default', () => {
    const started = newThicken(stateWithFaces([1, 3, 3], true));
    expect(started).toEqual({ ...thicken, thickness: DEFAULT_THICKNESS, side: DEFAULT_THICKEN_SIDE });
    expect(newThicken(stateWithFaces([1], true)).bodies).toEqual([]);
    expect(newThicken(stateWithFaces([9, 11], true)).bodies).toEqual([11]);
  });

  it('is complete with a surface body, stands on the Surfaces tab and shows a ghost over the input', () => {
    expect(FEATURES.thicken.complete(thicken)).toBe(true);
    expect(FEATURES.thicken.previewable(thicken)).toBe(true);
    expect(FEATURES.thicken.complete({ ...thicken, bodies: [] })).toBe(false);
    expect(FEATURES.thicken.defaultPreview(thicken)).toBe('ghost');
    expect(FEATURES.thicken.tabs).toEqual(['surfaces']);
  });

  it('holds its names in its field', () => {
    expect(SPEC_NAMES.names({ ...thicken, bodies: [11, 9] })).toEqual([11, 9]);
    expect(SPEC_NAMES.renamed(thicken, (name) => name + 100)).toEqual({ ...thicken, bodies: [111] });
  });
});

describe('the rib feature', () => {
  // 7 and 8 are curves of the sketch 20 (with the text 12 that has no curve), 1 a face of the solid 9, 3 the face of
  // the surface body 11.
  const rib = {
    type: 'rib' as const,
    profile: [7],
    wall: { type: 'symmetric' as const, thickness: DEFAULT_THICKNESS },
    flip: false,
    scope: [9],
  };

  it('starts from the selected curves on every solid, the default thickness on both sides, to their front', () => {
    expect(newRib(stateWithFaces([8, 1, 7, 6], true))).toEqual({ ...rib, profile: [8, 7] });
  });

  it('starts from every curve of a selected sketch in a plane where no curve is selected', () => {
    expect(newRib(stateWithSketches([PLANAR_SKETCH], false)).profile).toEqual([PLANAR_CURVE]);
    expect(newRib(stateWithSketches([PLANAR_CURVE], false)).profile).toEqual([PLANAR_CURVE]);
    expect(newRib(stateWithFaces([1])).profile).toEqual([]);
  });

  it('is complete with a curve and a solid, stands on the Features tab and shows a ghost over the input', () => {
    expect(FEATURES.rib.complete(rib)).toBe(true);
    expect(FEATURES.rib.previewable(rib)).toBe(true);
    expect(FEATURES.rib.complete({ ...rib, profile: [] })).toBe(false);
    expect(FEATURES.rib.complete({ ...rib, scope: [] })).toBe(false);
    expect(FEATURES.rib.defaultPreview(rib)).toBe('ghost');
    expect(FEATURES.rib.tabs).toEqual(['features']);
  });

  it('numbers its thickness, and of two sides the second one', () => {
    expect(FEATURES.rib.numbers(rib)).toEqual([{ type: 'thickness' }]);
    const two = { ...rib, wall: { type: 'twoSides' as const, front: 1, back: 2 } };
    expect(FEATURES.rib.numbers(two)).toEqual([{ type: 'thickness' }, { type: 'secondThickness' }]);
  });

  it('holds its names in its fields', () => {
    expect(SPEC_NAMES.names({ ...rib, profile: [7, 8] })).toEqual([7, 8, 9]);
    expect(SPEC_NAMES.renamed(rib, (name) => name + 100)).toEqual({ ...rib, profile: [107], scope: [109] });
  });
});

describe('the hollow feature', () => {
  // 1 and 2 are faces of the solid 9, 3 the face of the surface body 11.
  const hollow = {
    type: 'hollow' as const,
    faces: [1],
    bodies: [] as number[],
    thickness: 3,
    side: 'outside' as const,
  };

  it('opens the selected faces of solids, with walls of the default thickness inside', () => {
    expect(newHollow(stateWithFaces([1, 3, 7], true))).toEqual({
      type: 'hollow',
      faces: [1],
      bodies: [],
      thickness: DEFAULT_WALL,
      side: DEFAULT_HOLLOW_SIDE,
    });
  });

  it('hollows the solids selected as such closed, unless a face of them is selected', () => {
    expect(newHollow(stateWithFaces([9, 11], true))).toMatchObject({ faces: [], bodies: [9] });
    expect(newHollow(stateWithFaces([9, 1], true))).toMatchObject({ faces: [1], bodies: [] });
  });

  it('is complete with a face or a solid, stands on the Features tab and shows a ghost over the input', () => {
    expect(FEATURES.hollow.complete(hollow)).toBe(true);
    expect(FEATURES.hollow.complete({ ...hollow, faces: [], bodies: [9] })).toBe(true);
    expect(FEATURES.hollow.complete({ ...hollow, faces: [] })).toBe(false);
    expect(FEATURES.hollow.defaultPreview(hollow)).toBe('ghost');
    expect(FEATURES.hollow.tabs).toEqual(['features']);
  });

  it('takes a solid to hollow closed by a face of it, never a surface body', () => {
    const state = stateWithFaces([], true);
    const bodies = FEATURES.hollow.fields(hollow).find((field) => field.id === 'bodies');
    expect(bodies?.pick(hollow, { kind: 'face', name: 2 }, state)).toEqual({ ...hollow, bodies: [9] });
    expect(bodies?.pick(hollow, { kind: 'face', name: 3 }, state)).toBeNull();
  });

  it('holds its names in its fields', () => {
    const both = { ...hollow, bodies: [9] };
    expect(SPEC_NAMES.names(both)).toEqual([1, 9]);
    expect(SPEC_NAMES.renamed(both, (name) => name + 100)).toEqual({ ...both, faces: [101], bodies: [109] });
  });
});

describe('the move face feature', () => {
  // 1 and 2 are faces of the solid 9, 3 the face of the surface body 11.
  const moved = { type: 'moveFace' as const, faces: [1], distance: 3, flip: true, motion: NEUTRAL_MOTION };

  it('starts with the selected faces of solids and moves nothing until a handle is dragged', () => {
    expect(DEFAULT_MOVE_DISTANCE).toBe(0);
    expect(NEUTRAL_MOTION).toEqual({ space: 'face', shift: [0, 0, 0], axis: 'z', angle: 0, factor: 1 });
    expect(newMoveFace(stateWithFaces([1, 3, 7], true))).toEqual({
      type: 'moveFace',
      faces: [1],
      distance: DEFAULT_MOVE_DISTANCE,
      flip: false,
      motion: NEUTRAL_MOTION,
    });
  });

  it('is complete with a face, stands on the Features tab and shows a ghost over the input', () => {
    expect(FEATURES.moveFace.complete(moved)).toBe(true);
    expect(FEATURES.moveFace.previewable(moved)).toBe(true);
    expect(FEATURES.moveFace.complete({ ...moved, faces: [] })).toBe(false);
    expect(FEATURES.moveFace.defaultPreview(moved)).toBe('ghost');
    expect(FEATURES.moveFace.tabs).toEqual(['features']);
    expect(FEATURES.moveFace.group).toBe('modify');
  });

  it('takes faces of solids only, a pick toggling one', () => {
    const state = stateWithFaces([], true);
    const [faces] = FEATURES.moveFace.fields(moved);
    expect(faces?.pick(moved, { kind: 'face', name: 2 }, state)).toEqual({ ...moved, faces: [1, 2] });
    expect(faces?.pick(moved, { kind: 'face', name: 1 }, state)).toEqual({ ...moved, faces: [] });
    expect(faces?.pick(moved, { kind: 'face', name: 3 }, state)).toBeNull();
    expect(faces?.pick(moved, { kind: 'edge', name: 5 }, state)).toBeNull();
  });

  it('holds its names in its field', () => {
    expect(SPEC_NAMES.names({ ...moved, faces: [1, 2] })).toEqual([1, 2]);
    expect(SPEC_NAMES.renamed(moved, (name) => name + 100)).toEqual({ ...moved, faces: [101] });
  });

  it('has six numbers, which its fields enter: the distance, the shift, the angle and the factor', () => {
    expect(SPEC_NUMBERS(moved)).toEqual([
      { type: 'distance' },
      { type: 'vector', axis: 'x' },
      { type: 'vector', axis: 'y' },
      { type: 'vector', axis: 'z' },
      { type: 'angle' },
      { type: 'factor' },
    ]);
  });

  it('has a manipulator whose arrows and squares change the shift, whose box the factor, whose arcs the one turn', () => {
    const numbers = (spec: typeof moved, handle: Handle) => MOVE_FACE_MANIPULATOR.numbers(spec, handle);
    expect(numbers(moved, { kind: 'move', axis: 1 })).toEqual([{ type: 'vector', axis: 'y' }]);
    expect(numbers(moved, { kind: 'plane', axes: [2, 0] })).toEqual([
      { type: 'vector', axis: 'z' },
      { type: 'vector', axis: 'x' },
    ]);
    expect(numbers(moved, { kind: 'scaleAll' })).toEqual([{ type: 'factor' }]);
    expect(numbers(moved, { kind: 'scale', axis: 0 })).toBeNull();
    // Without a turn every arc can begin one; with one, only the arc about its axis is there.
    expect(numbers(moved, { kind: 'turn', axis: 0 })).toEqual([{ type: 'angle' }]);
    const turning = { ...moved, motion: { ...NEUTRAL_MOTION, axis: 'y' as const, angle: 0.5 } };
    expect(numbers(turning, { kind: 'turn', axis: 1 })).toEqual([{ type: 'angle' }]);
    expect(numbers(turning, { kind: 'turn', axis: 0 })).toBeNull();
    expect(numbers(turning, { kind: 'turn', axis: 2 })).toBeNull();
  });

  it('adds a drag to the numbers it changes, on whole steps, and leaves the others as they are', () => {
    const manipulator = MOVE_FACE_MANIPULATOR;
    const start = { ...moved, motion: { ...NEUTRAL_MOTION, shift: [0.25, 1, 2] as [number, number, number] } };
    expect(manipulator.shifted(start, [0, 2.6, -0.7]).motion.shift).toEqual([0.25, 4, 1]);
    expect(manipulator.shifted(start, [0, 2.6, -0.7])).toMatchObject({ faces: [1], distance: 3, flip: true });
    // An arc of another axis begins the turn about it; the arc of the axis of the turn adds to its angle.
    const degree = Math.PI / 180;
    const about = manipulator.turned(start, 0, 30.4 * degree).motion;
    expect(about.axis).toBe('x');
    expect(about.angle).toBeCloseTo(30 * degree);
    const further = manipulator.turned({ ...start, motion: about }, 0, -50 * degree).motion;
    expect(further.axis).toBe('x');
    expect(further.angle).toBeCloseTo(-20 * degree);
    expect(further.shift).toEqual([0.25, 1, 2]);
    // The factor multiplies, in tenths, and stays above 0.
    expect(manipulator.scaled(start, 1.52).motion.factor).toBeCloseTo(1.5);
    const doubled = { ...start, motion: { ...start.motion, factor: 2 } };
    expect(manipulator.scaled(doubled, 0.5).motion.factor).toBeCloseTo(1);
    expect(manipulator.scaled(start, 0.01).motion.factor).toBeCloseTo(0.1);
  });
});

describe('the lip feature', () => {
  // 1 and 2 are faces of the solid 9, 5 an edge of face 1, 3 the face of the surface body 11.
  const lip = {
    type: 'lip' as const,
    kind: 'lip' as const,
    rim: [1],
    edges: [5],
    width: 2,
    height: 1,
    propagate: true,
  };

  it('takes the selected edges of solids as the chain and the selected faces of solids as the rim', () => {
    expect([DEFAULT_LIP_WIDTH, DEFAULT_LIP_HEIGHT]).toEqual([1, 1]);
    expect(newLip(stateWithFaces([1, 5, 3, 7], true))).toEqual({
      type: 'lip',
      kind: 'lip',
      rim: [1],
      edges: [5],
      width: DEFAULT_LIP_WIDTH,
      height: DEFAULT_LIP_HEIGHT,
      propagate: true,
    });
  });

  it('is complete with an edge and a rim face, stands on the Features tab and shows a ghost over the input', () => {
    expect(FEATURES.lip.complete(lip)).toBe(true);
    expect(FEATURES.lip.previewable(lip)).toBe(true);
    expect(FEATURES.lip.complete({ ...lip, edges: [] })).toBe(false);
    expect(FEATURES.lip.complete({ ...lip, rim: [] })).toBe(false);
    expect(FEATURES.lip.defaultPreview(lip)).toBe('ghost');
    expect(FEATURES.lip.tabs).toEqual(['features']);
    expect(FEATURES.lip.group).toBe('modify');
  });

  it('takes edges for the chain and faces of solids for the rim, a pick toggling one', () => {
    const state = stateWithFaces([], true);
    const [edges, rim] = FEATURES.lip.fields(lip);
    expect(edges?.pick(lip, { kind: 'edge', name: 5 }, state)).toEqual({ ...lip, edges: [] });
    expect(edges?.pick(lip, { kind: 'face', name: 2 }, state)).toBeNull();
    expect(rim?.pick(lip, { kind: 'face', name: 2 }, state)).toEqual({ ...lip, rim: [1, 2] });
    expect(rim?.pick(lip, { kind: 'face', name: 3 }, state)).toBeNull();
  });

  it('holds its names in its fields', () => {
    expect(SPEC_NAMES.names(lip)).toEqual([5, 1]);
    expect(SPEC_NAMES.renamed(lip, (name) => name + 100)).toEqual({ ...lip, rim: [101], edges: [105] });
  });

  it('has two numbers, its height and its width, which its fields enter', () => {
    expect(SPEC_NUMBERS(lip)).toEqual([{ type: 'height' }, { type: 'width' }]);
  });
});

describe('the pipe cut feature', () => {
  // 1 and 2 are faces of the solid 9, 5 an edge of face 1, 3 the face of the surface body 11, 7 a curve of a sketch.
  const cut = { type: 'pipeCut' as const, edges: [5], faces: [3], radius: DEFAULT_PIPE_RADIUS };

  it('takes the selected edges and the selected faces of solids and of surface bodies, cut with the default radius', () => {
    expect(DEFAULT_PIPE_RADIUS).toBe(2);
    expect(newPipeCut(stateWithFaces([1, 5, 3, 7], true))).toEqual({
      type: 'pipeCut',
      edges: [5],
      faces: [1, 3],
      radius: DEFAULT_PIPE_RADIUS,
    });
    expect(newPipeCut(stateWithFaces([], true))).toEqual({
      type: 'pipeCut',
      edges: [],
      faces: [],
      radius: DEFAULT_PIPE_RADIUS,
    });
  });

  it('is complete with an edge or a face, stands on both tabs and shows a ghost over the input', () => {
    expect(FEATURES.pipeCut.complete(cut)).toBe(true);
    expect(FEATURES.pipeCut.complete({ ...cut, faces: [] })).toBe(true);
    expect(FEATURES.pipeCut.complete({ ...cut, edges: [] })).toBe(true);
    expect(FEATURES.pipeCut.complete({ ...cut, edges: [], faces: [] })).toBe(false);
    expect(FEATURES.pipeCut.previewable({ ...cut, edges: [], faces: [] })).toBe(false);
    expect(FEATURES.pipeCut.defaultPreview(cut)).toBe('ghost');
    expect(FEATURES.pipeCut.tabs).toEqual(['features', 'surfaces']);
    expect(FEATURES.pipeCut.group).toBe('modify');
  });

  it('takes edges and faces of any body, a pick toggling one', () => {
    const state = stateWithFaces([], true);
    const [edges, faces] = FEATURES.pipeCut.fields(cut);
    expect(edges?.pick(cut, { kind: 'edge', name: 5 }, state)).toEqual({ ...cut, edges: [] });
    expect(edges?.pick(cut, { kind: 'face', name: 2 }, state)).toBeNull();
    expect(faces?.pick(cut, { kind: 'face', name: 2 }, state)).toEqual({ ...cut, faces: [3, 2] });
    expect(faces?.pick(cut, { kind: 'face', name: 3 }, state)).toEqual({ ...cut, faces: [] });
  });

  it('holds its names in its fields and has no numbers', () => {
    expect(SPEC_NAMES.names(cut)).toEqual([5, 3]);
    expect(SPEC_NAMES.renamed(cut, (name) => name + 100)).toEqual({ ...cut, edges: [105], faces: [103] });
    expect(SPEC_NUMBERS(cut)).toEqual([]);
  });
});

describe('the draft feature', () => {
  // 1 and 2 are faces of the solid 9, 1 planar, 3 the face of the surface body 11.
  const drafted = {
    type: 'draft' as const,
    neutral: { type: 'on' as const, reference: 1 },
    faces: [2],
    angle: DEFAULT_DRAFT_ANGLE,
    flip: false,
    propagate: false,
  };

  it('drafts the selected faces of solids by the default angle about the default plane', () => {
    expect(newDraft(stateWithFaces([2, 3, 7], true))).toEqual({ ...drafted, neutral: DEFAULT_PLANE_CHOICE });
  });

  it('is complete with a face, stands on the Features tab and shows a ghost over the input', () => {
    expect(FEATURES.draft.complete(drafted)).toBe(true);
    expect(FEATURES.draft.previewable(drafted)).toBe(true);
    expect(FEATURES.draft.complete({ ...drafted, faces: [] })).toBe(false);
    expect(FEATURES.draft.previewable({ ...drafted, faces: [] })).toBe(false);
    expect(FEATURES.draft.defaultPreview(drafted)).toBe('ghost');
    expect(FEATURES.draft.tabs).toEqual(['features']);
    expect(FEATURES.draft.group).toBe('modify');
  });

  it('has its angle as its one number', () => {
    expect(FEATURES.draft.numbers(drafted)).toEqual([{ type: 'draft' }]);
  });

  it('takes a neutral plane first, which falls back to the default plane, and then faces of solids only', () => {
    const state = stateWithFaces([], true);
    const [neutral, faces] = FEATURES.draft.fields(drafted);
    expect([neutral?.id, faces?.id]).toEqual(['neutral', 'faces']);
    expect(neutral?.hint).toBe('draft.neutralHint');
    const onBase = neutral?.pick(drafted, { kind: 'basePlane', plane: 'Right' }, state);
    expect(onBase).toEqual({ ...drafted, neutral: { type: 'base', plane: 'Right' } });
    expect(fieldBasePlanes(onBase ?? drafted)).toEqual(['Right']);
    expect(neutral?.remove(drafted, { kind: 'name', name: 1 })).toEqual({ ...drafted, neutral: DEFAULT_PLANE_CHOICE });
    expect(faces?.pick(drafted, { kind: 'face', name: 1 }, state)).toEqual({ ...drafted, faces: [2, 1] });
    expect(faces?.pick(drafted, { kind: 'face', name: 2 }, state)).toEqual({ ...drafted, faces: [] });
    expect(faces?.pick(drafted, { kind: 'face', name: 3 }, state)).toBeNull();
    expect(faces?.pick(drafted, { kind: 'edge', name: 5 }, state)).toBeNull();
  });

  it('holds its names in its fields', () => {
    expect(SPEC_NAMES.names(drafted)).toEqual([1, 2]);
    expect(SPEC_NAMES.renamed(drafted, (name) => name + 100)).toEqual({
      ...drafted,
      neutral: { type: 'on', reference: 101 },
      faces: [102],
    });
    expect(SPEC_NAMES.names({ ...drafted, neutral: DEFAULT_PLANE_CHOICE })).toEqual([2]);
  });
});

describe('the selected faces of solids', () => {
  it('are the selected faces of solids in the order of the selection, without faces of sheets and other objects', () => {
    // 1 and 2 are faces of the solid 9, 3 the face of the surface body 11, 7 no face.
    expect(selectedSolidFaces(stateWithFaces([2, 3, 7, 1], true))).toEqual([2, 1]);
    expect(selectedSolidFaces(stateWithFaces([], true))).toEqual([]);
  });
});

describe('the selected faces and edges of any body', () => {
  it('are the selected faces and edges of solids and of sheets in the order of the selection, without other objects', () => {
    // 1 and 2 are faces of the solid 9, 3 the face of the surface body 11, 5 an edge of face 1, 7 a curve of a sketch.
    const state = stateWithFaces([2, 5, 3, 7, 1], true);
    expect(selectedFaces(state)).toEqual([2, 3, 1]);
    expect(selectedEdges(state)).toEqual([5]);
    expect(selectedFaces(stateWithFaces([], true))).toEqual([]);
    expect(selectedEdges(stateWithFaces([], true))).toEqual([]);
  });
});

describe('the knit feature', () => {
  // 3 is the face of the surface body 11, 1 a face of the solid 9.
  const knit = { type: 'knit' as const, bodies: [11], result: 'solid' as const, tolerance: null };

  it('starts from the surface bodies of the selected faces, each once, knit into a surface body', () => {
    expect(DEFAULT_KNIT_RESULT).toBe('sheet');
    expect(newKnit(stateWithFaces([1, 3, 3], true))).toEqual({ ...knit, result: 'sheet' });
    expect(newKnit(stateWithFaces([1], true)).bodies).toEqual([]);
    expect(newKnit(stateWithFaces([9, 11], true)).bodies).toEqual([11]);
  });

  it('is complete with a surface body, stands on the Surfaces tab alone and shows the result as a ghost', () => {
    expect(FEATURES.knit.complete(knit)).toBe(true);
    expect(FEATURES.knit.previewable(knit)).toBe(true);
    expect(FEATURES.knit.complete({ ...knit, bodies: [] })).toBe(false);
    expect(FEATURES.knit.defaultPreview(knit)).toBe('ghost');
    expect(FEATURES.knit.tabs).toEqual(['surfaces']);
    expect(commandsOnTab('features')).not.toContain('knit');
  });

  it('picks surface bodies by a face, each toggled by a pick, and no solid', () => {
    const state = stateWithFaces([], true);
    const empty = { ...knit, bodies: [] };
    const [bodies] = FEATURES.knit.fields(empty);
    const picked = bodies?.pick(empty, { kind: 'face', name: 3 }, state);
    expect(picked).toEqual(knit);
    expect(picked && bodies?.pick(picked, { kind: 'face', name: 3 }, state)).toEqual(empty);
    expect(bodies?.pick(empty, { kind: 'face', name: 1 }, state)).toBeNull();
    expect(bodies?.pick(empty, { kind: 'edge', name: 5 }, state)).toBeNull();
  });

  it('holds its names in its field', () => {
    expect(SPEC_NAMES.names({ ...knit, bodies: [11, 9] })).toEqual([11, 9]);
    expect(SPEC_NAMES.renamed(knit, (name) => name + 100)).toEqual({ ...knit, bodies: [111] });
  });

  it('has the tolerance of the gap control as its number where it has one', () => {
    expect(FEATURES.knit.numbers(knit)).toEqual([]);
    expect(FEATURES.knit.numbers({ ...knit, tolerance: DEFAULT_KNIT_TOLERANCE })).toEqual([{ type: 'tolerance' }]);
  });
});

describe('the unknit feature', () => {
  // 1 and 2 are faces of the solid 9, 3 the face of the surface body 11, 5 an edge of face 1.
  const unknit = { type: 'unknit' as const, faces: [1], bodies: [] as number[], together: true, keep: false };

  it('takes the selected faces off, those side by side together, without a copy', () => {
    expect(newUnknit(stateWithFaces([1, 3, 7], true))).toEqual({ ...unknit, faces: [1, 3] });
    expect(newUnknit(stateWithFaces([], true))).toEqual({ ...unknit, faces: [] });
  });

  it('takes the bodies selected as such apart, unless a face of them is selected', () => {
    expect(newUnknit(stateWithFaces([9, 11], true))).toEqual({ ...unknit, faces: [], bodies: [9, 11] });
    expect(newUnknit(stateWithFaces([9, 1], true))).toEqual(unknit);
  });

  it('is complete with a face or a body, stands on the Surfaces tab alone and shows the result', () => {
    expect(FEATURES.unknit.complete(unknit)).toBe(true);
    expect(FEATURES.unknit.complete({ ...unknit, faces: [], bodies: [9] })).toBe(true);
    expect(FEATURES.unknit.complete({ ...unknit, faces: [] })).toBe(false);
    expect(FEATURES.unknit.defaultPreview(unknit)).toBe('full');
    expect(FEATURES.unknit.tabs).toEqual(['surfaces']);
    expect(commandsOnTab('features')).not.toContain('unknit');
  });

  it('takes a body of either kind by a face of it, and no other object', () => {
    const state = stateWithFaces([], true);
    const bodies = FEATURES.unknit.fields(unknit).find((field) => field.id === 'bodies');
    expect(bodies?.pick(unknit, { kind: 'face', name: 2 }, state)).toEqual({ ...unknit, bodies: [9] });
    expect(bodies?.pick(unknit, { kind: 'face', name: 3 }, state)).toEqual({ ...unknit, bodies: [11] });
    expect(bodies?.pick(unknit, { kind: 'edge', name: 5 }, state)).toBeNull();
  });

  it('holds its names in its fields and has no number', () => {
    const both = { ...unknit, bodies: [9] };
    expect(SPEC_NAMES.names(both)).toEqual([1, 9]);
    expect(SPEC_NAMES.renamed(both, (name) => name + 100)).toEqual({ ...both, faces: [101], bodies: [109] });
    expect(FEATURES.unknit.numbers(both)).toEqual([]);
  });
});

describe('the planar surface feature', () => {
  // 6 is a region, 7 and 8 are curves of a sketch, 5 is an edge, 1 a face.
  const planar = { type: 'planarSurface' as const, boundary: [7, 5] };

  it('starts from the selected regions, curves of sketches, edges and pieces of either, in the order selected', () => {
    expect(newPlanarSurface(stateWithFaces([5, 1, 6, 8]))).toEqual({ type: 'planarSurface', boundary: [5, 6, 8] });
    expect(newPlanarSurface(stateWithFaces([EDGE_PIECE, 6, LINE_PIECE])).boundary).toEqual([EDGE_PIECE, 6, LINE_PIECE]);
    expect(newPlanarSurface(stateWithFaces([1])).boundary).toEqual([]);
  });

  it('is complete with something that bounds, stands on the Surfaces tab alone and shows the result in full', () => {
    expect(FEATURES.planarSurface.complete(planar)).toBe(true);
    expect(FEATURES.planarSurface.previewable(planar)).toBe(true);
    expect(FEATURES.planarSurface.complete({ ...planar, boundary: [] })).toBe(false);
    expect(FEATURES.planarSurface.defaultPreview(planar)).toBe('full');
    expect(FEATURES.planarSurface.tabs).toEqual(['surfaces']);
    expect(commandsOnTab('features')).not.toContain('planarSurface');
  });

  it('picks regions, curves of sketches, edges, pieces of either and construction curves into one boundary, each toggled by a pick, and no face', () => {
    const state = stateWithFaces([]);
    const empty = { ...planar, boundary: [] };
    const [boundary] = FEATURES.planarSurface.fields(empty);
    // The pieces come before the curve and the edge they are cut from: the piece under the pointer is picked.
    expect(boundary?.kinds).toEqual(['region', 'sketchPiece', 'sketchCurve', 'edgePiece', 'edge', 'curve']);
    const line = boundary?.pick(empty, { kind: 'sketchCurve', name: 7 }, state);
    const both = line && boundary?.pick(line, { kind: 'edge', name: 5 }, state);
    expect(both).toEqual(planar);
    expect(both && boundary?.pick(both, { kind: 'region', name: 6 }, state)?.boundary).toEqual([7, 5, 6]);
    expect(both && boundary?.pick(both, { kind: 'sketchCurve', name: 7 }, state)?.boundary).toEqual([5]);
    expect(boundary?.pick(empty, { kind: 'edgePiece', name: EDGE_PIECE }, state)?.boundary).toEqual([EDGE_PIECE]);
    expect(boundary?.pick(empty, { kind: 'face', name: 1 }, state)).toBeNull();
  });

  it('holds its names in its field', () => {
    expect(SPEC_NAMES.names(planar)).toEqual([7, 5]);
    expect(SPEC_NAMES.renamed(planar, (name) => name + 100)).toEqual({ ...planar, boundary: [107, 105] });
  });
});

describe('the meowNURBS feature', () => {
  // 7 and 8 are curves of a sketch, 5 is an edge, 6 a region, 1 a face.
  const meow = {
    type: 'meowNurbs' as const,
    boundary: [
      { piece: 7, continuity: 'G0' as const },
      { piece: 5, continuity: 'G2' as const },
    ],
    guides: [8],
    strength: 0.5,
    fairing: 'meowNurbs' as const,
  };

  it('starts from the selected curves of sketches, edges and the pieces of both, each in position only, without guides', () => {
    expect(newMeowNurbs(stateWithFaces([5, 1, 6, 8, LINE_PIECE, EDGE_PIECE]))).toEqual({
      type: 'meowNurbs',
      boundary: [
        { piece: 5, continuity: DEFAULT_CONTINUITY },
        { piece: 8, continuity: DEFAULT_CONTINUITY },
        { piece: LINE_PIECE, continuity: DEFAULT_CONTINUITY },
        { piece: EDGE_PIECE, continuity: DEFAULT_CONTINUITY },
      ],
      guides: [],
      strength: DEFAULT_MEOW_STRENGTH,
      fairing: DEFAULT_FAIRING,
    });
    expect(newMeowNurbs(stateWithFaces([1, 6])).boundary).toEqual([]);
  });

  it('is solved on its own net until one is chosen, and again once the choice is taken back', () => {
    const chosen = withNet(meow, { degree: [3, 5], spans: [1, 2] });
    expect(chosen).toEqual({ ...meow, net: { degree: [3, 5], spans: [1, 2] } });
    expect(withNet(chosen, null)).toEqual(meow);
  });

  it('drops the guides when faired by the thin plate, which takes none, and keeps them by meowNURBS', () => {
    expect(withFairing(meow, 'thinPlate')).toEqual({ ...meow, fairing: 'thinPlate', guides: [] });
    expect(withFairing({ ...meow, fairing: 'thinPlate' }, 'meowNurbs')).toEqual(meow);
  });

  it('is complete with a piece of a boundary, stands on the Surfaces tab alone and shows the result in full', () => {
    expect(FEATURES.meowNurbs.complete(meow)).toBe(true);
    expect(FEATURES.meowNurbs.previewable(meow)).toBe(true);
    expect(FEATURES.meowNurbs.previewModes).toBe(true);
    expect(FEATURES.meowNurbs.complete({ ...meow, boundary: [] })).toBe(false);
    expect(FEATURES.meowNurbs.defaultPreview(meow)).toBe('full');
    expect(FEATURES.meowNurbs.tabs).toEqual(['surfaces']);
    expect(commandsOnTab('features')).not.toContain('meowNurbs');
  });

  it('picks curves of sketches, edges, the pieces of both and construction curves into the boundary, a new piece in position only', () => {
    const state = stateWithFaces([]);
    const [boundary, guides] = FEATURES.meowNurbs.fields(meow);
    // Where a curve or an edge is cut, the viewer picks the piece under the pointer; elsewhere the curve or the edge.
    expect(boundary?.kinds).toEqual(['sketchPiece', 'sketchCurve', 'edgePiece', 'edge', 'curve']);
    expect(guides?.kinds).toEqual(['sketchPiece', 'sketchCurve', 'edgePiece', 'edge', 'curve']);
    const ofEdge = boundary?.pick(meow, { kind: 'edgePiece', name: EDGE_PIECE }, state);
    expect(ofEdge?.boundary).toEqual([...meow.boundary, { piece: EDGE_PIECE, continuity: DEFAULT_CONTINUITY }]);
    expect(guides?.pick(meow, { kind: 'edgePiece', name: EDGE_PIECE }, state)?.guides).toEqual([8, EDGE_PIECE]);
    const added = boundary?.pick(meow, { kind: 'sketchCurve', name: 10 }, state);
    expect(added?.boundary).toEqual([...meow.boundary, { piece: 10, continuity: DEFAULT_CONTINUITY }]);
    const piece = boundary?.pick(meow, { kind: 'sketchPiece', name: LINE_PIECE }, state);
    expect(piece?.boundary).toEqual([...meow.boundary, { piece: LINE_PIECE, continuity: DEFAULT_CONTINUITY }]);
    expect(piece && boundary?.pick(piece, { kind: 'sketchPiece', name: LINE_PIECE }, state)).toEqual(meow);
    expect(guides?.pick(meow, { kind: 'sketchPiece', name: LINE_PIECE }, state)?.guides).toEqual([8, LINE_PIECE]);
    expect(boundary?.pick(meow, { kind: 'sketchCurve', name: 7 }, state)?.boundary).toEqual([meow.boundary[1]]);
    expect(boundary?.pick(meow, { kind: 'region', name: 6 }, state)).toBeNull();
    expect(boundary?.pick(meow, { kind: 'face', name: 1 }, state)).toBeNull();
    expect(boundary?.remove(meow, { kind: 'name', name: 5 }).boundary).toEqual([meow.boundary[0]]);
    expect(guides?.pick(meow, { kind: 'edge', name: 5 }, state)?.guides).toEqual([8, 5]);
    expect(guides?.pick(meow, { kind: 'sketchCurve', name: 8 }, state)?.guides).toEqual([]);
  });

  it('sets the continuity of one piece or of all, and tells whether all pieces have the same', () => {
    expect(commonContinuity(meow)).toBe('mixed');
    expect(commonContinuity({ ...meow, boundary: [] })).toBe(DEFAULT_CONTINUITY);
    const all = withContinuity(meow, 'G1');
    expect(all.boundary.map((piece) => piece.continuity)).toEqual(['G1', 'G1']);
    expect(commonContinuity(all)).toBe('G1');
    const one = withPieceContinuity(all, 5, 'G3');
    expect(one.boundary).toEqual([
      { piece: 7, continuity: 'G1' },
      { piece: 5, continuity: 'G3' },
    ]);
    expect(withPieceContinuity(all, 99, 'G3')).toEqual(all);
  });

  it('steps the continuity of a piece through the levels, after the highest the lowest again', () => {
    const levels = ['G0', 'G1', 'G2', 'G3'] as const;
    expect(levels.map((level) => nextContinuity(level))).toEqual(['G1', 'G2', 'G3', 'G0']);
  });

  it('tags every piece at its middle with its continuity, and a click on a tag steps the continuity of its piece', () => {
    const tags = continuityTags(stateWithFaces([]), meow);
    expect(tags.map(({ key, position, look, object }) => ({ key, position, look, object }))).toEqual([
      { key: '7', position: LINE_MIDDLE, look: { kind: 'tag', text: 'meowNurbs.tag.G0' }, object: 7 },
      { key: '5', position: EDGE_MIDDLE, look: { kind: 'tag', text: 'meowNurbs.tag.G2' }, object: 5 },
    ]);
    expect(tags.map((tag) => tag.clicked)).toEqual([
      withPieceContinuity(meow, 7, 'G1'),
      withPieceContinuity(meow, 5, 'G3'),
    ]);
    expect(FEATURES.meowNurbs.markers).toBe(continuityTags);
  });

  it('tags a piece of a curve or an edge at the middle of the piece, not of its curve or edge', () => {
    const tags = continuityTags(stateWithFaces([]), {
      ...meow,
      boundary: [
        { piece: LINE_PIECE, continuity: 'G0' },
        { piece: EDGE_PIECE, continuity: 'G1' },
      ],
    });
    expect(tags.map(({ position, object }) => ({ position, object }))).toEqual([
      { position: PIECE_MIDDLE, object: LINE_PIECE },
      { position: EDGE_PIECE_MIDDLE, object: EDGE_PIECE },
    ]);
  });

  it('tags no piece the input does not show and no text of a sketch, which has no middle', () => {
    const pieces = {
      ...meow,
      boundary: [
        { piece: 99, continuity: 'G1' as const },
        { piece: 12, continuity: 'G0' as const },
      ],
    };
    expect(continuityTags(stateWithFaces([]), pieces)).toEqual([]);
  });

  it('holds its names in its fields and keeps the continuity of each piece when they are renamed', () => {
    expect(SPEC_NAMES.names(meow)).toEqual([7, 5, 8]);
    expect(SPEC_NAMES.renamed(meow, (name) => name + 100)).toEqual({
      ...meow,
      boundary: [
        { piece: 107, continuity: 'G0' },
        { piece: 105, continuity: 'G2' },
      ],
      guides: [108],
    });
  });
});

describe('the offset surface feature', () => {
  const offset = { type: 'offsetSurface' as const, faces: [1], distance: 3, flip: false };

  it('starts from the selected faces, offset by the default distance to the side they face', () => {
    // 5 is an edge, 1 a face.
    expect(newOffsetSurface(stateWithFaces([1, 5]))).toEqual({ ...offset, distance: DEFAULT_OFFSET_DISTANCE });
    expect(newOffsetSurface(stateWithFaces([5])).faces).toEqual([]);
  });

  it('is complete with a face to offset and shows the result as a ghost over the input', () => {
    expect(FEATURES.offsetSurface.complete(offset)).toBe(true);
    expect(FEATURES.offsetSurface.previewable(offset)).toBe(true);
    expect(FEATURES.offsetSurface.complete({ ...offset, faces: [] })).toBe(false);
    expect(FEATURES.offsetSurface.defaultPreview(offset)).toBe('ghost');
    expect(FEATURES.offsetSurface.tabs).toEqual(['surfaces']);
  });

  it('picks faces, each toggled by a pick, and nothing else', () => {
    const state = stateWithFaces([]);
    const empty = { ...offset, faces: [] };
    const [faces] = FEATURES.offsetSurface.fields(empty);
    const picked = faces?.pick(empty, { kind: 'face', name: 1 }, state);
    expect(picked).toEqual(offset);
    expect(picked && faces?.pick(picked, { kind: 'face', name: 1 }, state)).toEqual(empty);
    expect(faces?.pick(empty, { kind: 'edge', name: 5 }, state)).toBeNull();
  });

  it('holds its names in its field', () => {
    expect(SPEC_NAMES.names({ ...offset, faces: [1, 7] })).toEqual([1, 7]);
    expect(SPEC_NAMES.renamed(offset, (name) => name + 100)).toEqual({ ...offset, faces: [101] });
  });
});

describe('the extend surface feature', () => {
  const extension = {
    type: 'extendSurface' as const,
    edges: [5],
    shape: 'sameSurface' as const,
    end: { type: 'distance' as const, distance: 3 },
  };
  const upTo = {
    ...extension,
    shape: 'linear' as const,
    end: { type: 'upToSurface' as const, plane: { type: 'on' as const, reference: 7 } },
  };

  it('starts from the selected edges, extended on their surfaces by the default distance', () => {
    // 5 is an edge, 1 a face.
    expect(newExtendSurface(stateWithFaces([1, 5]))).toEqual({
      ...extension,
      end: { type: 'distance', distance: DEFAULT_EXTEND_DISTANCE },
    });
    expect(newExtendSurface(stateWithFaces([1])).edges).toEqual([]);
  });

  it('is complete with an edge to extend and shows the result as a ghost over the input', () => {
    expect(FEATURES.extendSurface.complete(extension)).toBe(true);
    expect(FEATURES.extendSurface.previewable(extension)).toBe(true);
    expect(FEATURES.extendSurface.complete({ ...extension, edges: [] })).toBe(false);
    expect(FEATURES.extendSurface.defaultPreview(extension)).toBe('ghost');
  });

  it('picks edges, each toggled by a pick, and nothing else', () => {
    const state = stateWithFaces([]);
    const empty = { ...extension, edges: [] };
    const [edges] = FEATURES.extendSurface.fields(empty);
    const picked = edges?.pick(empty, { kind: 'edge', name: 5 }, state);
    expect(picked).toEqual(extension);
    expect(picked && edges?.pick(picked, { kind: 'edge', name: 5 }, state)).toEqual(empty);
    expect(edges?.pick(empty, { kind: 'face', name: 1 }, state)).toBeNull();
  });

  it('has the distance as its number, and a field of the plane only up to a surface', () => {
    expect(FEATURES.extendSurface.numbers(extension)).toEqual([{ type: 'distance' }]);
    expect(FEATURES.extendSurface.numbers(upTo)).toEqual([]);
    expect(FEATURES.extendSurface.fields(extension).map((field) => field.id)).toEqual(['edges']);
    expect(FEATURES.extendSurface.fields(upTo).map((field) => field.id)).toEqual(['edges', 'target']);
  });

  it('holds its names in its fields, the plane of an end up to a surface among them', () => {
    expect(SPEC_NAMES.names({ ...extension, edges: [5, 7] })).toEqual([5, 7]);
    expect(SPEC_NAMES.renamed(extension, (name) => name + 100)).toEqual({ ...extension, edges: [105] });
    expect(SPEC_NAMES.names(upTo)).toEqual([5, 7]);
    expect(SPEC_NAMES.renamed(upTo, (name) => name + 100)).toEqual({
      ...upTo,
      edges: [105],
      end: { type: 'upToSurface', plane: { type: 'on', reference: 107 } },
    });
  });
});

describe('the transform feature', () => {
  const moved = { type: 'transform' as const, bodies: [9], motion: newMotion('translate'), copy: false };

  it('starts with the body of the selected face, translated by zero and not copied', () => {
    expect(newTransform(stateWithFaces([1, 2]))).toEqual(moved);
    expect(newTransform(stateWithFaces([])).bodies).toEqual([9]);
  });

  it('starts with the bodies selected as such, as with the bodies of selected faces', () => {
    expect(newTransform(stateWithFaces([9], true)).bodies).toEqual([9]);
    expect(newTransform(stateWithFaces([11, 1, 9], true)).bodies).toEqual([11, 9]);
    expect(newTransform(stateWithFaces([], true)).bodies).toEqual([]);
  });

  it('starts every kind of motion about Z or at the origin', () => {
    const z = { type: 'base', axis: 'Z' };
    expect(newMotion('translate')).toEqual({ type: 'translate', vector: [0, 0, 0] });
    expect(newMotion('along')).toEqual({ type: 'along', direction: z, distance: DEFAULT_DISTANCE, flip: false });
    expect(newMotion('between')).toEqual({ type: 'between', from: { type: 'origin' }, to: { type: 'origin' } });
    expect(newMotion('rotate')).toEqual({ type: 'rotate', axis: z, angle: DEFAULT_ANGLE, flip: false });
    expect(newMotion('scale')).toEqual({ type: 'scale', centre: { type: 'origin' }, factor: DEFAULT_FACTOR });
  });

  it('is complete with a body', () => {
    expect(FEATURES.transform.complete(moved)).toBe(true);
    expect(FEATURES.transform.previewable({ ...moved, bodies: [] })).toBe(false);
    expect(FEATURES.transform.defaultPreview(moved)).toBe('ghost');
  });

  it('picks the objects of its motion in the fields of its kind and holds their names', () => {
    const state = stateWithFaces([]);
    expect(FEATURES.transform.fields(moved).map((field) => field.id)).toEqual(['bodies']);
    const along = { ...moved, motion: newMotion('along') };
    const [, direction] = FEATURES.transform.fields(along);
    const picked = direction?.pick(along, { kind: 'edge', name: 5 }, state);
    expect(picked).toEqual({ ...along, motion: { ...along.motion, direction: { type: 'on', reference: 5 } } });
    const between = { ...moved, motion: newMotion('between') };
    const [, from, to] = FEATURES.transform.fields(between);
    const fromPicked = from?.pick(between, { kind: 'sketchPoint', name: 12 }, state);
    const both = fromPicked && to?.pick(fromPicked, { kind: 'vertex', name: 13 }, state);
    expect(both).toEqual({
      ...between,
      motion: { type: 'between', from: { type: 'on', reference: 12 }, to: { type: 'on', reference: 13 } },
    });
    const rotate = { ...moved, motion: newMotion('rotate') };
    const [, axis] = FEATURES.transform.fields(rotate);
    expect(axis?.pick(rotate, { kind: 'region', name: 6 }, state)).toBeNull();
    const scale = { ...moved, motion: newMotion('scale') };
    const [, centre] = FEATURES.transform.fields(scale);
    expect(centre?.pick(scale, { kind: 'point', name: 14 }, state)).toEqual({
      ...scale,
      motion: { type: 'scale', centre: { type: 'on', reference: 14 }, factor: DEFAULT_FACTOR },
    });
    expect(both && SPEC_NAMES.names(both)).toEqual([9, 12, 13]);
    expect(both && SPEC_NAMES.renamed(both, (name) => name + 100)).toEqual({
      ...between,
      bodies: [109],
      motion: { type: 'between', from: { type: 'on', reference: 112 }, to: { type: 'on', reference: 113 } },
    });
  });
});

/** An environment that is never asked. */
const NO_ENVIRONMENT: UiEnvironment = {
  openFont: () => Promise.resolve({ kind: 'cancelled' }),
  openFile: () => Promise.resolve({ kind: 'cancelled' }),
  saveFile: () => Promise.resolve('cancelled'),
  openPage: () => undefined,
  confirm: () => false,
  copyText: () => Promise.resolve(false),
  nextFrame: () => () => undefined,
  motion: () => 'full',
  onMotionChange: () => () => undefined,
  systemTheme: () => 'light',
  onSystemThemeChange: () => () => undefined,
  onPixelRatioChange: () => () => undefined,
};

/** A sketch of every kind: in a plane, in space and on Faces. */
const SKETCH_SPECS: readonly Revived<FeatureSpec>[] = [
  { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false },
  { type: 'spatialSketch' },
  { type: 'surfaceSketch', faces: [1], origin: { type: 'near', face: 0, point: [0, 0, 0] } },
];

describe('the commands of a sketch in the tree', () => {
  it.each(SKETCH_SPECS)(
    'edit, hide and show a sketch of the kind $type, so that one hidden as consumed can be shown again',
    async (spec) => {
      expect(featureMenu([spec.type])).toEqual(expect.arrayContaining(['editSketch', 'hideSketch', 'showSketch']));
      const emptyPart = {
        features: [],
        rollback: 0,
        canUndo: false,
        canRedo: false,
        variables: [],
        appearance: { part: null, features: [], faces: [] },
      };
      const transport = new ScriptedTransport((request) =>
        request.body.type === 'hello'
          ? { kind: 'ok', body: { type: 'hello', version: PROTOCOL_VERSION, build: 'test', basePlanes: [] } }
          : { kind: 'ok', body: { type: 'part', part: emptyPart, views: [], around: null, translated: null } },
      );
      const app = createApp({
        transport,
        storage: null,
        library: memoryLibrary(() => 0),
        fonts: memoryFonts(),
        now: () => 0,
        specNames: SPEC_NAMES,
        specNumbers: SPEC_NUMBERS,
        earlier: null,
      });
      await app.actions.start();
      // The sketch as the kernel shows it once a later feature consumes it: hidden, inside that feature.
      const sketch = {
        name: 5,
        spec,
        drivers: [],
        suppressed: false,
        hidden: true,
        consumedBy: 6,
        status: { type: 'ok' as const },
        warnings: [],
      };
      app.store.setState({ part: { ...emptyPart, features: [sketch], rollback: 1 }, selection: [5] });
      const context = currentCommandContext(app, createUiStore('en'), NO_ENVIRONMENT, null, null, null);
      expect(commandById('hideSketch').enabled(context)).toBe(false);
      expect(commandById('editSketch').enabled(context)).toBe(true);
      const show = commandById('showSketch');
      expect(show.enabled(context)).toBe(true);
      show.run(context);
      expect(transport.requestsOf('edit')).toEqual([
        { type: 'edit', edit: { type: 'hide', feature: 5, hidden: false }, quality: null },
      ]);
    },
  );
});

describe('the context menu of a feature in the tree', () => {
  it('offers what every feature has and the commands of its own kind, never those of another kind', () => {
    const modules = Object.values(FEATURES);
    for (const module of modules) {
      const menu = featureMenu([module.kind]);
      expect(menu).toEqual(expect.arrayContaining(['editFeature', 'suppress', 'deleteFeature']));
      expect(menu).toEqual(expect.arrayContaining([...module.treeMenu]));
      const foreign = modules.flatMap((other) => other.treeMenu).filter((entry) => !module.treeMenu.includes(entry));
      for (const entry of foreign) {
        expect(menu).not.toContain(entry);
      }
    }
    // A SubD feature: its own command, and nothing of sketches, planes, points or helices.
    expect(featureMenu(['subd'])).toEqual([
      'editFeature',
      'editSubd',
      'suppress',
      'unsuppress',
      'rollbackHere',
      'rollbackToEnd',
      'deleteFeature',
    ]);
  });

  it('offers for several features the commands that all their kinds have', () => {
    expect(featureMenu(['sketch', 'surfaceSketch'])).toEqual(featureMenu(['sketch']));
    const every = featureMenu(['extrude']);
    expect(featureMenu(['sketch', 'extrude'])).toEqual(every);
    expect(featureMenu(['subd', 'sketch'])).toEqual(every);
  });
});
