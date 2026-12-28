import { PROTOCOL_VERSION, SUBD_ERROR_CODES, SUBD_FEATURE_CODES, SUBD_PARAMETERS } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { FURTHER_NAMES_PREFIX } from '../commands/search';
import { plainNumber } from '../features/expression';
import {
  errorMessage,
  noticeMessage,
  requestErrorMessage,
  subdErrorMessage,
  translationStopMessage,
  warningMessage,
} from './errors';
import {
  DEFAULT_LOCALE,
  DICTIONARIES,
  formatEntry,
  formatNumber,
  formatRoundedEntry,
  formatMeasures,
  formatTime,
  formatTurn,
  isMessageKey,
  pluralKey,
  listMessage,
  listText,
  LOCALES,
  type Message,
  messageText,
  parametersOf,
  type Locale,
  preferredLocale,
  translate,
  translateMessage,
} from './i18n';
import { VIEW } from '../assembly/assembly.fixture';
import { nameVocabulary } from './vocabulary';

const ENGLISH = Object.keys(DICTIONARIES.en).toSorted();

describe('formatMeasures', () => {
  it('keeps significant digits across differently sized measurements and translates separators', () => {
    expect(formatMeasures('en', [1234.5678])).toEqual(['1,234.57']);
    expect(formatMeasures('de', [0.0012345678])).toEqual(['0,00123457']);
    expect(formatMeasures('en', [12345678])).toEqual(['12,345,678']);
  });

  it('rounds a group together and suppresses negative zero and quadrature noise', () => {
    expect(formatMeasures('en', [12.345678, -0.00000001, 0.25])).toEqual(['12.3457', '0', '0.25']);
    expect(formatMeasures('de', [0, -0])).toEqual(['0', '0']);
    expect(formatMeasures('en', [])).toEqual([]);
    expect(formatMeasures('en', [1e-12])).toEqual(['0']);
  });
});

describe('the dictionaries', () => {
  it('have the same keys in every language', () => {
    for (const locale of LOCALES) {
      expect(Object.keys(DICTIONARIES[locale]).toSorted()).toEqual(ENGLISH);
    }
  });

  it('use the same parameters in every language', () => {
    for (const locale of LOCALES) {
      const dictionary = DICTIONARIES[locale];
      for (const key of ENGLISH.filter(isMessageKey)) {
        expect([key, parametersOf(dictionary[key])]).toEqual([key, parametersOf(DICTIONARIES.en[key])]);
      }
    }
  });

  it('say what the user can do in the one line the status bar has', () => {
    // A window 1400 px wide leaves the hint about 1040 px of the line, and a character takes up to 6.2 px of it.
    const longest = 168;
    for (const locale of LOCALES) {
      const hints = ENGLISH.filter(isMessageKey).filter((key) => key.startsWith('hint.'));
      const cut = hints.filter((key) => DICTIONARIES[locale][key].length > longest);
      expect([locale, cut]).toEqual([locale, []]);
    }
  });

  it('have no empty text', () => {
    for (const locale of LOCALES) {
      for (const text of Object.values(DICTIONARIES[locale])) {
        expect(text.trim()).not.toBe('');
      }
    }
  });

  it('call a sketch and what holds it by one word each', () => {
    const others = { en: /\brelations?\b/iu, de: /\bSketch(?:e|es|s)?\b|\bRelation(?:en)?\b/u };
    // The relation of a mate, between components, is a word of its own; and what a command is called elsewhere, by which
    // the search finds it, is in the words of others.
    const said = (locale: Locale) =>
      Object.entries(DICTIONARIES[locale]).filter(
        ([key, text]) => others[locale].test(text) && key !== 'tip.mate' && !key.startsWith(FURTHER_NAMES_PREFIX),
      );
    expect(LOCALES.map((locale) => said(locale))).toEqual(LOCALES.map(() => []));
    const constraints = Object.entries(DICTIONARIES.de).filter(([key]) => /constraint/iu.test(key));
    expect(constraints.filter(([, text]) => text.includes('Bedingung'))).toEqual([]);
  });

  it('have a text for every token of the names the first features create', () => {
    const tokens = ['Sketch', 'Extrude', 'Fillet', 'Point', 'Line', 'Circle', 'Arc', 'Region', 'Side', 'Start', 'End'];
    for (const token of [...tokens, 'StartEdge', 'EndEdge', 'SideEdge', 'Body', 'SketchPoint', 'Constraint']) {
      expect(Object.hasOwn(DICTIONARIES.en, `token.${token}`)).toBe(true);
    }
  });

  it('have a text in both languages for the tokens of the names a SubD creates', () => {
    for (const locale of LOCALES) {
      for (const token of ['Subd', 'CageVertex', 'CageEdge', 'CageFace', 'Patch', 'VertexCap', 'FaceCap']) {
        expect([locale, token, Object.hasOwn(DICTIONARIES[locale], `token.${token}`)]).toEqual([locale, token, true]);
      }
    }
  });
});

describe('the codes of an import', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Import.Invalid',
      ...['Syntax', 'Missing', 'Malformed', 'Unsupported', 'Units', 'NoBody', 'Nurbs'].map(
        (code) => `Import.Step.${code}`,
      ),
      ...[
        'VertexOffCurve',
        'EmptyEdge',
        'UnsupportedCurve',
        'UnsupportedSurface',
        'Seam',
        'Fit',
        'Unbounded',
        'OutOfTolerance.Body',
        'OutOfTolerance.Face',
        'OutOfTolerance.Edge',
        'OutOfTolerance.Vertex',
      ].map((code) => `Import.Step.Import.${code}`),
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
    }
  });
});

/**
 * A stop of a translation at the third feature of its file for the cause `code`, with `left` features behind it: of
 * the feature the user named `label`, in the part `part` of an assembly (none: the part of the file itself).
 */
function stoppedFor(code: string, left: number, label: string | null, part: string | null) {
  return {
    part,
    label,
    cause: { code: `Translation.${code}`, objects: [], numbers: [3, left], position: null },
    detail: 'for developers',
  };
}

describe('the translation of a file of the earlier application', () => {
  it('has a text in both languages for every code that refuses a file', () => {
    for (const locale of LOCALES) {
      for (const code of ['NotLocated', 'Malformed', 'Unsupported']) {
        const key = `error.Translation.${code}`;
        expect([locale, key, Object.hasOwn(DICTIONARIES[locale], key)]).toEqual([locale, key, true]);
      }
    }
    const refused = { code: 'Translation.NotLocated', objects: [], numbers: [], position: null };
    expect(messageText(requestErrorMessage('en', { type: 'refused', error: refused }, nameOf))).toBe(
      DICTIONARIES.en['error.Translation.NotLocated'],
    );
  });

  it('has a text in both languages for every cause of a stop, and none falls back to the general one', () => {
    for (const locale of LOCALES) {
      const unknown = messageText(translationStopMessage(locale, stoppedFor('Other', 0, null, null)));
      expect(unknown).toContain('Translation.Other');
      for (const code of ['Unsupported', 'Unresolved', 'Malformed', 'Failed']) {
        const text = messageText(translationStopMessage(locale, stoppedFor(code, 0, null, null)));
        expect(text, `${locale} ${code}`).not.toContain('Translation.');
        expect(text, `${locale} ${code}`).not.toContain('{');
      }
    }
  });

  it('says where a translation ended, why, and how many features follow', () => {
    expect(messageText(translationStopMessage('en', stoppedFor('Unsupported', 0, null, null)))).toBe(
      'The translation of the file ended at its feature 3. ' +
        'This application has no counterpart yet for that feature or for one of its options.',
    );
    expect(messageText(translationStopMessage('en', stoppedFor('Failed', 1, 'Groove', null)))).toBe(
      'The translation of the file ended at its feature 3, “Groove”. ' +
        'That feature is translated, but it fails in this application. The feature after it is not translated.',
    );
    expect(messageText(translationStopMessage('en', stoppedFor('Unresolved', 4, null, 'Bracket')))).toBe(
      'The translation of the part “Bracket” ended at its feature 3. ' +
        'Something that feature refers to was not found in the translated part. ' +
        'The 4 features after it are not translated.',
    );
    expect(messageText(translationStopMessage('de', stoppedFor('Malformed', 2, 'Nut', 'Halter')))).toBe(
      'Die Übersetzung des Bauteils „Halter“ endete an seinem Feature 3, „Nut“. ' +
        'Dieses Feature hat nicht die Form, die seine Datei Features seiner Art gibt. ' +
        'Die 2 Features danach sind nicht übersetzt.',
    );
    // The notice of the store is that message.
    const told = stoppedFor('Unsupported', 1, 'Groove', null);
    expect(noticeMessage('en', { kind: 'translationStopped', stop: told }, nameOf)).toEqual(
      translationStopMessage('en', told),
    );
  });
});

describe('the codes of a meowNURBS fill', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Parameter.StrengthOutOfRange',
      'Parameter.GuideNotCurve',
      ...['NotClosed', 'NotClosed.Apart', 'NotClosed.OnClosed', 'NotClosed.OnPiece'].flatMap((code) => [
        `Operation.Meow.${code}`,
        `Operation.Planar.${code}`,
      ]),
      ...['NotAChain', 'TooManyChains', 'NoDomain', 'Singular', 'ContinuityNotMet', 'Folds', 'Surface', 'Invalid'].map(
        (code) => `Operation.Meow.${code}`,
      ),
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
    }
  });
});

describe('the codes of a Surface Sketch', () => {
  it('have a text in both languages', () => {
    const codes = [
      'NotTangent',
      'NoFlattening',
      'DevelopmentsDoNotFit',
      'NoSmoothCover',
      'FlatteningOverlaps',
      'FlatteningFolds',
      'FlatteningFails',
      'SketchOnFaces',
    ]
      .map((code) => `Parameter.${code}`)
      .concat(['Sketch.LeavesFaces', 'Sketch.NotOnFaces', 'Sketch.NoOtherTurn', 'Sketch.OverlapsItself']);
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
    }
  });
});

describe('the refusal of a change of a sketch that what holds already forbids', () => {
  it('names every constraint the change contradicts, in both languages', () => {
    const error = { code: 'Sketch.Against', objects: [3, 4], numbers: [], position: null };
    for (const locale of LOCALES) {
      const text = messageText(errorMessage(locale, error, nameOf));
      expect(text).toContain('#3');
      expect(text).toContain('#4');
    }
  });
});

describe('the codes of the mirror of a sketch', () => {
  it('have a text in both languages, and an edge outside the sketch is told to be converted first', () => {
    for (const locale of LOCALES) {
      const dictionary = DICTIONARIES[locale];
      expect(Object.hasOwn(dictionary, 'error.Sketch.NoImage')).toBe(true);
      expect(Object.hasOwn(dictionary, 'error.Sketch.AlreadyMirrored')).toBe(true);
      expect(dictionary['error.Sketch.SourceOutside']).toContain(dictionary['command.convertEntities']);
    }
  });
});

describe('the codes of the patterns of a sketch', () => {
  it('have a text in both languages', () => {
    const codes = ['NotRepeatable', 'InstanceCount', 'SkipSeed', 'PatternOfItself', 'FollowsSeed', 'StepOfPattern'];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.Sketch.${code}`)]).toEqual([
          locale,
          code,
          true,
        ]);
      }
    }
  });
});

describe('the codes of the offset of curves of a sketch', () => {
  it('have a text in both languages', () => {
    for (const locale of LOCALES) {
      for (const code of ['OffsetOfItself', 'FollowsSource', 'NotOffsettable']) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.Sketch.${code}`)]).toEqual([
          locale,
          code,
          true,
        ]);
      }
    }
  });
});

describe('the codes of a chamfer', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Parameter.LengthNotPositive',
      'Parameter.EdgeInTwoSets',
      'Parameter.NothingToBlend',
      'Parameter.ChamferAngleOutOfRange',
      'Operation.Blend.TooBig',
      'Operation.Blend.UnresolvedSection',
      'Operation.Blend.UnverifiedBoundary',
      'Operation.Blend.WrongMaterial',
      'Operation.Blend.CannotRunOut',
      'Operation.Blend.AngleMisses',
      'Operation.Blend.Overflow',
      'Operation.Blend.NoCap',
      'Operation.Blend.SheetOpen',
      'Operation.Blend.WallBeyondEnd',
      'Operation.Blend.TakesAnotherEdge',
      'Operation.Blend.Unsupported.Strip',
      'Operation.Blend.Unsupported.Vertex',
      'Operation.Blend.Unsupported.Surface',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
      expect(Object.hasOwn(DICTIONARIES[locale], 'token.Chamfer')).toBe(true);
      expect(Object.hasOwn(DICTIONARIES[locale], 'tip.chamfer')).toBe(true);
    }
  });
});

describe('the codes of a Move Face', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Parameter.LengthNotPositive',
      'Parameter.NotSolid',
      'Parameter.NothingLeft',
      'Parameter.OnlyBlends',
      'Reference.Lost',
      'Operation.Offset.SurfaceEnds',
      'Operation.Offset.Collapses',
      'Operation.Offset.VertexSplits',
      'Operation.Offset.VertexEnds',
      'Operation.Thicken.VertexEnds',
      'Operation.Offset.OverlapsAtRim',
      'Operation.Offset.EdgeLost',
      'Operation.Offset.Steps',
      'Operation.Offset.Crosses',
      'Operation.Offset.LoopsPass',
      'Operation.Offset.Unclosed',
      'Operation.Offset.BlendInTheWay',
      'Operation.Offset.Blend',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
    }
  });
});

describe('the codes of a Thicken', () => {
  it('have a text in both languages that tells the edge and the angle where the faces part', () => {
    for (const locale of LOCALES) {
      const text = DICTIONARIES[locale]['error.Operation.Thicken.FacesPart'];
      expect([locale, text.includes('{o0}'), text.includes('{a0}°')]).toEqual([locale, true, true]);
    }
  });
});

describe('the codes of an Offset Surface', () => {
  it('have a text in both languages that tells the face and the distance where nothing is left', () => {
    for (const locale of LOCALES) {
      const text = DICTIONARIES[locale]['error.Operation.Offset.NothingLeft'];
      expect([locale, text.includes('{o0}'), text.includes('{n0}')]).toEqual([locale, true, true]);
    }
  });
});

describe('the codes of a Hollow', () => {
  it('have a text in both languages that names where the walls are uneven', () => {
    for (const locale of LOCALES) {
      const text = DICTIONARIES[locale]['error.Operation.Offset.UnevenWall'];
      expect([locale, text.includes('{o0}')]).toEqual([locale, true]);
    }
  });
});

describe('the codes of a draft', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Parameter.DraftAngleOutOfRange',
      'Parameter.DraftOnSurface',
      'Parameter.DraftOblique',
      'Parameter.DirectionInSketchPlane',
      'Operation.Sweep.DraftCollapses',
      'Operation.Sweep.DraftCrosses',
      'Operation.Sweep.Unsupported',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
    }
  });
});

describe('the codes of a mutual trim', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Parameter.NotSheet',
      'Parameter.NotSolid',
      'Parameter.TooFewBodies',
      'Parameter.NothingDivided',
      'Parameter.NothingLeft',
      'Parameter.PiecesCrowded',
      'Operation.Knit.NotOrientable',
      'Operation.Knit.Unresolved',
      'Operation.Knit.IntersectionFailed.Coincident',
      'Operation.Knit.IntersectionFailed.Tangential',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
    }
  });
});

describe('the codes of a pipe cut', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Parameter.NoEdges',
      'Parameter.LengthNotPositive',
      'Parameter.NothingLeft',
      'Operation.PipeCut.Folds',
      'Operation.PipeCut.UnsupportedEdge',
      'Operation.PipeCut.Cusp',
      'Operation.PipeCut.ToleranceExceeded',
      'Operation.PipeCut.BelowMinimumSize',
      'Operation.PipeCut.SeamedRing',
      'Operation.PipeCut.NoRing',
      'Operation.PipeCut.IntersectionFailed.NotConverged',
      'Operation.PipeCut.IntersectionFailed.Coincident',
      'Operation.PipeCut.IntersectionFailed.Tangential',
      'Operation.PipeCut.IntersectionFailed.Unsupported',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
    }
  });
});

describe('the codes of an extrusion of curves in space', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Parameter.ProfileOfSketchAndEdges',
      'Parameter.ProfileBranches',
      'Parameter.ProfileAlongPath',
      'Parameter.ProfileInNoPlane',
      'Parameter.ProfileWithoutSide',
      'Parameter.EndTrimsSurface',
      'Operation.Sweep.CrossesItself',
      'Operation.Sweep.AlongProfile',
      'Operation.Sweep.ClosedPath',
      'Operation.Sweep.TooShort',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
      expect([locale, Object.hasOwn(DICTIONARIES[locale], 'extrude.contoursHint')]).toEqual([locale, true]);
    }
  });
});

describe('the codes of the shapes of Extend Surface and of the tolerance of a knit', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Operation.Extend.TargetNotReached',
      'Operation.Extend.CornerNotBuilt',
      'Parameter.EndNotForShape',
      'Parameter.ToleranceAboveBound',
    ];
    const keys = [
      'extendSurface.shape',
      'extendSurface.shape.sameSurface',
      'extendSurface.shape.linear',
      'extendSurface.shape.soft',
      'extendSurface.end',
      'extendSurface.end.distance',
      'extendSurface.end.upToSurface',
      'extendSurface.target',
      'extendSurface.targetHint',
      'knit.gapControl',
      'knit.tolerance',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
      for (const key of keys) {
        expect([locale, key, Object.hasOwn(DICTIONARIES[locale], key)]).toEqual([locale, key, true]);
      }
    }
  });
});

describe('the codes of a loft', () => {
  it('have a text in both languages', () => {
    const codes = [
      'Parameter.TooFewSections',
      'Parameter.SectionNotConnected',
      'Parameter.StartNotOnSection',
      'Operation.Loft.SectionAlongLoft',
      'Operation.Loft.LoopCountMismatch',
      'Operation.Loft.HolesAmbiguous',
      'Operation.Loft.TooShort',
      'Operation.Loft.PieceTooShort',
      'Operation.Loft.Reverses.Start',
      'Operation.Loft.Reverses.End',
      'Operation.Loft.Folds',
      'Operation.Loft.NotConverged',
      'Operation.Loft.CrossesItself',
      'Operation.Loft.ConnectionsCross',
      'Parameter.ConnectionNotOnSection',
      'Parameter.GuideNotCurve',
      'Operation.Loft.GuideMissesSection',
      'Operation.Loft.GuideMeetsSectionTwice',
      'Operation.Loft.GuideReverses',
      'Operation.Loft.GuideTurnsBack',
      'Operation.Loft.GuideCorner',
      'Parameter.GuidesBranch',
      'Parameter.SectionBranches',
      'Operation.Loft.SectionFolds',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
      for (const key of [
        'token.Loft',
        'tip.loft',
        'loft.sections',
        'loft.sectionsHint',
        'loft.start',
        'loft.startHint',
        'loft.guides',
        'loft.guidesHint',
      ]) {
        expect([locale, key, Object.hasOwn(DICTIONARIES[locale], key)]).toEqual([locale, key, true]);
      }
    }
  });
});

describe('the codes of a hole', () => {
  /** The measures of a hole, the last segment of the code of a measure not above 0. */
  const MEASURES = [
    'Diameter',
    'Depth',
    'HeadDiameter',
    'HeadDepth',
    'HeadAngle',
    'TipAngle',
    'ThreadDiameter',
    'ThreadPitch',
    'ThreadDepth',
  ];

  it('have a text in both languages, for every measure', () => {
    const codes = [
      ...MEASURES.map((measure) => `Parameter.HoleMeasureNotPositive.${measure}`),
      'Parameter.HoleAngleNotBelowHalfTurn.HeadAngle',
      'Parameter.HoleAngleAboveHalfTurn.TipAngle',
      'Parameter.HeadNotWiderThanBore',
      'Parameter.HeadTooDeep',
      'Parameter.ThreadNotWiderThanBore',
      'Parameter.ThreadTooDeep',
      'Parameter.HoleStartUndecided',
      'Parameter.EmptyScope',
      'Parameter.NothingRemoved',
      'Operation.LineCrossings.InSurface',
      'Operation.LineCrossings.IntersectionFailed.NotConverged',
      'Operation.LineCrossings.IntersectionFailed.Coincident',
      'Operation.LineCrossings.IntersectionFailed.Tangential',
      'Operation.LineCrossings.IntersectionFailed.Unsupported',
    ];
    for (const locale of LOCALES) {
      for (const code of codes) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
      expect(Object.hasOwn(DICTIONARIES[locale], 'tip.hole')).toBe(true);
    }
  });

  it('give the faces of a hole a word and a noun by their roles', () => {
    for (const role of ['Hole', 'Bore', 'Counterbore', 'Shoulder', 'Countersink', 'Entry', 'Tip']) {
      expect([role, Object.hasOwn(DICTIONARIES.en, `token.${role}`)]).toEqual([role, true]);
    }
    for (const role of ['Bore', 'Counterbore', 'Shoulder', 'Countersink', 'Entry', 'Tip']) {
      expect([role, Object.hasOwn(DICTIONARIES.en, `role.${role}`)]).toEqual([role, true]);
    }
  });

  it('name the measure and its value', () => {
    const error = { code: 'Parameter.HeadNotWiderThanBore', objects: [], numbers: [4, 5], position: null };
    expect(messageText(errorMessage('en', error, nameOf))).toBe(
      translate('en', 'error.Parameter.HeadNotWiderThanBore', { n0: 4, n1: 5 }),
    );
    expect(messageText(errorMessage('en', error, nameOf))).toContain('4 mm');
  });
});

describe('translate', () => {
  it('replaces parameters and formats numbers for the language', () => {
    expect(translate('en', 'tree.bodies', { count: 3 })).toBe(DICTIONARIES.en['tree.bodies'].replace('{count}', '3'));
    expect(translate('de', 'error.Parameter.LengthNotPositive', { n0: -2.5 })).toBe(
      DICTIONARIES.de['error.Parameter.LengthNotPositive'].replace('{n0}', '-2,5'),
    );
  });

  it('keeps a parameter without value visible', () => {
    expect(translate('en', 'tree.bodies')).toBe(DICTIONARIES.en['tree.bodies']);
  });

  it('rounds to the shown digits', () => {
    expect(formatNumber('en', 9.999999)).toBe('10');
    expect(formatNumber('en', 1234.567)).toBe('1,234.57');
    expect(formatNumber('de', 1.234)).toBe('1,23');
  });

  it('shows the size of a value too small for two digits after the point, and noise as 0', () => {
    expect(formatNumber('en', 0.0006)).toBe('0.0006');
    expect(formatNumber('de', 0.005_63)).toBe('0,0056');
    expect(formatNumber('en', 0.000_000_9)).toBe('0');
  });

  it('writes a number into a field as the field reads it, with the digits it was typed with', () => {
    for (const locale of LOCALES) {
      for (const value of [1234.5, 3.175, -0.0006, 0, 9.999999, 1e6]) {
        const read = plainNumber(formatEntry(locale, value));
        expect(read).toBeCloseTo(value, 4);
        expect(plainNumber(formatRoundedEntry(locale, value))).not.toBeNull();
      }
    }
    expect(formatEntry('de', 1234.5)).toBe('1234,5');
    expect(formatEntry('en', 9.999999)).toBe('10');
    expect(formatRoundedEntry('en', 1234.567)).toBe('1234.57');
  });

  it('shows a negative value that rounds to 0 without a sign, and any other with it', () => {
    expect(formatNumber('en', -0.000_000_4)).toBe('0');
    expect(formatNumber('en', -0)).toBe('0');
    expect(formatNumber('en', -0.01)).toBe('-0.01');
  });

  it('formats each language as its own once the other one formatted', () => {
    const value = 1234.5;
    const first = LOCALES.map((locale) => formatNumber(locale, value));
    const again = LOCALES.toReversed().map((locale) => formatNumber(locale, value));
    expect(again.toReversed()).toEqual(first);
    expect(first).toEqual(LOCALES.map((locale) => new Intl.NumberFormat(locale).format(value)));
  });

  it('labels a turn with its sign, the main turn without one', () => {
    expect(formatTurn('en', 1)).toBe('+1');
    expect(formatTurn('en', -2)).toBe('-2');
    expect(formatTurn('de', 0)).toBe('0');
  });
});

/** An object as a piece of a message, called by its number. */
function object(name: number): Message[number] {
  return { kind: 'object', name, text: `#${name}` };
}

describe('translateMessage', () => {
  it('keeps the objects among the values as pieces between the words of the text', () => {
    expect(translateMessage('en', 'error.Sketch.NotOnEntity', { o0: [object(3)], o1: [object(4)] })).toEqual(
      DICTIONARIES.en['error.Sketch.NotOnEntity']
        .split(/(\{o\d\})/)
        .filter((piece) => piece !== '')
        .map((piece) => (piece === '{o0}' ? object(3) : piece === '{o1}' ? object(4) : { kind: 'text', text: piece })),
    );
  });

  it('writes texts and numbers into the words around them, numbers as the language does', () => {
    expect(translateMessage('de', 'error.Parameter.LengthNotPositive', { n0: -2.5 })).toEqual([
      { kind: 'text', text: DICTIONARIES.de['error.Parameter.LengthNotPositive'].replace('{n0}', '-2,5') },
    ]);
    expect(translateMessage('en', 'notice.stored', { name: 'Bracket' })).toEqual([
      { kind: 'text', text: DICTIONARIES.en['notice.stored'].replace('{name}', 'Bracket') },
    ]);
  });

  it('keeps a parameter without value visible', () => {
    expect(translateMessage('en', 'tree.bodies')).toEqual([{ kind: 'text', text: DICTIONARIES.en['tree.bodies'] }]);
  });

  it('is the text of the key once its pieces are joined', () => {
    const values = { o0: [object(3)], o1: [object(4)] };
    expect(messageText(translateMessage('en', 'error.Sketch.NotOnEntity', values))).toBe(
      translate('en', 'error.Sketch.NotOnEntity', { o0: '#3', o1: '#4' }),
    );
  });
});

describe('listMessage', () => {
  it('puts the words of the language between the items, which stay pieces of their own', () => {
    expect(listMessage('en', [object(1), object(2), object(3)])).toEqual([
      object(1),
      { kind: 'text', text: ', ' },
      object(2),
      { kind: 'text', text: ', and ' },
      object(3),
    ]);
    expect(listMessage('de', [object(1), object(2)])).toEqual([object(1), { kind: 'text', text: ' und ' }, object(2)]);
  });

  it('is one item alone, and nothing without items', () => {
    expect(listMessage('en', [object(1)])).toEqual([object(1)]);
    expect(listMessage('en', [])).toEqual([]);
  });

  it('reads as the list of the texts of its items', () => {
    const items = [object(1), object(2), object(3)];
    expect(messageText(listMessage('de', items))).toBe(listText('de', ['#1', '#2', '#3']));
  });
});

describe('formatTime', () => {
  /** The middle of a day in the middle of a month, which is the same day in every time zone. */
  const NOON = Date.UTC(2026, 10, 12, 12, 0);

  it('gives the date with the month in the language and the year', () => {
    expect(formatTime('en', NOON)).toMatch(/Nov 12, 2026/);
    expect(formatTime('de', NOON)).toMatch(/12\.11\.2026/);
  });
});

describe('the codes of an assembly', () => {
  /** Every code of an error of an assembly, its file and its edit in context the kernel sends. */
  const CODES = [
    'File.Format',
    'File.Version',
    'File.PoseNotRigid',
    'File.DefinitionCycle',
    'File.DefinitionMissing',
    'File.DefinitionUnused',
    'Definition.Cycle',
    'Definition.Missing',
    'Definition.Unused',
    'Definition.NotAPart',
    'Definition.MirrorPlaced',
    'Definition.ContentKind',
    'Definition.Measure.Area',
    'Definition.Measure.MassProperties',
    'Definition.MirrorImage.Surface',
    'Definition.MirrorImage.Curve',
    'Definition.MirrorImage.Tolerance',
    ...[
      'DefinitionIds',
      'RootNotAssembly',
      'MirrorOfMirror',
      'TwoMirrors',
      'Names',
      'Counters',
      'Seeds',
      'Carriers',
      'MirrorPlaced',
      'Mates',
    ].map((variant) => `Assembly.Malformed.${variant}`),
    ...['Unsupported', 'SameOccurrence', 'RadiiDiffer', 'Conflict', 'Unsolved', 'LimitsUnsettled', 'Reference'].map(
      (variant) => `Mate.${variant}`,
    ),
    ...['DistanceNegative', 'AngleOutOfRange', 'LimitsReversed', 'MateMalformed'].map(
      (variant) => `Parameter.${variant}`,
    ),
    'Assembly.UnknownName',
    'Assembly.PatternUnsupported',
    'Assembly.NotASeed',
    'Reference.Lost',
    'Reference.Suppressed',
    'Component.NotAPart',
    'Component.PoseOutside',
    'Pattern',
    'Mirror.PlaneLost',
    'InContext.Lost',
    'InContext.Itself',
    'InContext.Mixed',
    'InContext.Taken',
    'InContext.Elsewhere',
    'InContext.NotComputed',
    'Explode.Motion',
    'Explode.Missing',
  ];

  it('have a text in both languages, and so have the states an assembly request can be refused in', () => {
    for (const locale of LOCALES) {
      for (const code of CODES) {
        expect([locale, code, Object.hasOwn(DICTIONARIES[locale], `error.${code}`)]).toEqual([locale, code, true]);
      }
      for (const state of ['AssemblyOpen', 'InContextOpen', 'InContextClosed', 'PartOpen']) {
        expect([locale, state, Object.hasOwn(DICTIONARIES[locale], `wrongState.${state}`)]).toEqual([
          locale,
          state,
          true,
        ]);
      }
    }
  });

  it('say where a wrapped error arose, then word the error itself', () => {
    const inner = DICTIONARIES.en['error.Parameter.LengthNotPositive'].replace('{n0}', '-2');
    const pattern = { code: 'Pattern.Parameter.LengthNotPositive', objects: [7], numbers: [-2], position: null };
    expect(messageText(errorMessage('en', pattern, nameOf))).toBe(`#7: ${inner}`);
    const lost = DICTIONARIES.en['error.Reference.Lost'];
    const plane = { code: 'Mirror.PlaneLost.Reference.Lost', objects: [8, 1], numbers: [], position: null };
    expect(messageText(errorMessage('en', plane, nameOf))).toBe(
      DICTIONARIES.en['error.Mirror.PlaneLost'].replace('{o0}', '#8').replace('{error}', lost),
    );
    const context = { code: 'InContext.Lost.Reference.Lost', objects: [5, 2], numbers: [], position: null };
    expect(messageText(errorMessage('en', context, nameOf))).toBe(
      DICTIONARIES.en['error.InContext.Lost'].replace('{o0}', '#5').replace('{error}', lost),
    );
    // What a component does not offer is said with the component, also inside what an update could not bring along.
    const taken = {
      code: 'InContext.Lost.InContext.Taken.Reference.Lost',
      objects: [5, 6, 2],
      numbers: [],
      position: null,
    };
    expect(messageText(errorMessage('en', taken, nameOf))).toBe(
      DICTIONARIES.en['error.InContext.Lost']
        .replace('{o0}', '#5')
        .replace('{error}', DICTIONARIES.en['error.InContext.Taken'].replace('{o0}', '#6').replace('{error}', lost)),
    );
    const mate = { code: 'Mate.Reference.Reference.Lost', objects: [9, 3], numbers: [], position: null };
    expect(messageText(errorMessage('en', mate, nameOf))).toBe(
      DICTIONARIES.en['error.Mate.Reference'].replace('{o0}', '#9').replace('{error}', lost),
    );
  });
});

describe('preferredLocale', () => {
  it('takes the first language of ours the browser prefers', () => {
    expect(preferredLocale(['fr-FR', 'en-GB', 'de'])).toBe('en');
    expect(preferredLocale(['fr', 'de-AT', 'en'])).toBe('de');
  });

  it('falls back to the default language when the browser prefers none of ours', () => {
    expect(preferredLocale(['fr'])).toBe(DEFAULT_LOCALE);
    expect(preferredLocale([])).toBe('en');
  });
});

/** Names as their number. */
function nameOf(name: number): string {
  return `#${name}`;
}

describe('warningMessage', () => {
  it('takes the text of a code from the dictionary and names its objects', () => {
    const warning = { code: 'Sweep.SelfIntersecting', objects: [4], numbers: [], position: null };
    expect(messageText(warningMessage('en', warning, nameOf))).toContain('#4');
  });

  it('says of a face that came off its body which edge its net misses, by how much and what is allowed', () => {
    const warning = { code: 'Freeform.TakenOff', objects: [4, 9], numbers: [0.25, 0.001], position: null };
    const english = messageText(warningMessage('en', warning, nameOf));
    expect(english).toContain('#4 came off its body');
    expect(english).toMatch(/does not reach #9\. A gap of up to 0\.25 mm .* at most 0\.001 mm/);
    const german = messageText(warningMessage('de', warning, nameOf));
    expect(german).toMatch(/^#4 .* erreicht #9 nicht\. .* 0,25 mm, .* 0,001 mm/);
  });

  it('shows the code of a warning without a text', () => {
    const warning = { code: 'Sweep.Future', objects: [], numbers: [], position: null };
    expect(messageText(warningMessage('en', warning, nameOf))).toContain('Sweep.Future');
  });
});

/** The notice of a batch refused for `objects` that contradict each other, of which it would have made the object 7. */
function contradiction(objects: readonly number[]) {
  const error = { code: 'Sketch.Overconstrained', objects, numbers: [], position: null };
  return { kind: 'requestFailed', error: { type: 'sketch', error }, unmade: [7] } as const;
}

/** The message of a change that contradicts `count` objects. */
function against(locale: Locale, count: number): string {
  const objects = Array.from({ length: count }, (_, i) => i + 1);
  return messageText(errorMessage(locale, { code: 'Sketch.Against', objects, numbers: [], position: null }, nameOf));
}

describe('the texts of errors', () => {
  it('say the kind of an object only by its label, which begins with it', () => {
    const twice = {
      en: /\b(?:edge|face|vertex) \{o\d\}/i,
      de: /\b(?:Kante|Fläche|Eckpunkt) \{o\d\}/,
    };
    for (const locale of LOCALES) {
      const found = Object.entries(DICTIONARIES[locale]).filter(([, text]) => twice[locale].test(text));
      expect(found).toEqual([]);
    }
  });

  it('are there for all that measuring and an appearance are refused for', () => {
    const codes = ['Area', 'MassProperties', 'Length', 'Crossings', 'Curvature'].map((code) => `Measure.${code}`);
    codes.push(...['Material', 'Color', 'Roughness', 'Layer', 'ToolDiameter', 'Scale'].map((code) => `Look.${code}`));
    expect(codes.filter((code) => !isMessageKey(`error.${code}`))).toEqual([]);
  });
});

describe('errorMessage', () => {
  it('says in which instance and seed feature an error of a copy arose, then words the error itself', () => {
    const error = {
      code: 'Instance.Sketch.NotOnEntity',
      objects: [9, 3, 4],
      numbers: [2, 1],
      position: null,
    };
    const inner = DICTIONARIES.en['error.Sketch.NotOnEntity'].replace('{o0}', '#3').replace('{o1}', '#4');
    expect(messageText(errorMessage('en', error, nameOf))).toBe(`Instance (2, 1), #9: ${inner}`);
    const image = { ...error, code: 'Image.Sketch.NotOnEntity', numbers: [] };
    expect(messageText(errorMessage('en', image, nameOf))).toBe(`Mirror image, #9: ${inner}`);
  });

  it('fills the objects and numbers of an error', () => {
    const error = { code: 'Sketch.NotOnEntity', objects: [3, 4], numbers: [], position: null };
    expect(messageText(errorMessage('en', error, nameOf))).toBe(
      DICTIONARIES.en['error.Sketch.NotOnEntity'].replace('{o0}', '#3').replace('{o1}', '#4'),
    );
  });

  it('has every object it names as a piece of its own, by the name the caller calls it', () => {
    const error = { code: 'Operation.Blend.Unclosed', objects: [7], numbers: [], position: null };
    const [before, after] = DICTIONARIES.en['error.Operation.Blend.Unclosed'].split('{o0}');
    expect(errorMessage('en', error, nameOf)).toEqual([
      { kind: 'text', text: before },
      object(7),
      { kind: 'text', text: after },
    ]);
  });

  it('explains an open blend boundary even when the kernel could not name a face', () => {
    const error = { code: 'Operation.Blend.Unclosed', objects: [], numbers: [], position: null };
    for (const locale of LOCALES) {
      const text = messageText(errorMessage(locale, error, nameOf));
      expect(text).toBe(DICTIONARIES[locale]['error.Operation.Blend.Unclosed.noFace']);
      expect(text).not.toContain('{o0}');
    }
  });

  it('lists the objects after the first as pieces too', () => {
    const error = { code: 'Operation.Loft.GuideMissesSection', objects: [3, 4, 5], numbers: [0, 1], position: null };
    const objects = errorMessage('en', error, nameOf).filter((part) => part.kind === 'object');
    // The text names the rest before the first object.
    expect(objects).toEqual([object(4), object(5), object(3)]);
  });

  it('tells objects of one label apart by numbers, each a piece of its own', () => {
    const error = { code: 'Parameter.NoOverlap', objects: [3, 4, 5, 6], numbers: [], position: null };
    const message = errorMessage('en', error, (name) => (name === 5 ? 'Top face of Box 1' : 'Blend face of Fillet 1'));
    expect(messageText(message)).toBe(
      'Blend face of Fillet 1 (1), (2), (3), and Top face of Box 1 have no volume in common.',
    );
    expect(message.flatMap((part) => (part.kind === 'object' ? [part.name] : []))).toEqual([3, 4, 6, 5]);
  });

  it('keeps the objects of the error inside the text of an internal error', () => {
    const error = { code: 'Operation.Blend.Unclosed', objects: [7], numbers: [], position: null };
    const message = requestErrorMessage('en', { type: 'internal', error }, nameOf);
    expect(message.filter((part) => part.kind === 'object')).toEqual([object(7)]);
    // Once, and not within another text that says the same.
    expect(message).toEqual(errorMessage('en', error, nameOf));
  });

  it('says a refused angle in degrees, as it is entered', () => {
    const angle = { code: 'Parameter.AngleOutOfRange', objects: [], numbers: [(200 * Math.PI) / 180], position: null };
    for (const locale of LOCALES) {
      expect(messageText(errorMessage(locale, angle, nameOf))).toContain('200°).');
    }
  });

  it('names the objects after the first as the rest', () => {
    const error = { code: 'Operation.Loft.GuideMissesSection', objects: [3, 4, 5], numbers: [0, 1], position: null };
    const text = messageText(errorMessage('en', error, nameOf));
    expect(text).toContain('#3');
    expect(text).toContain(listText('en', ['#4', '#5']));
  });

  it('names the gap a fill closed itself, its length and the two pieces, then why the fill fails', () => {
    const error = { code: 'Operation.Meow.OverGap.Operation.Meow.OffEdges', objects: [3, 4], numbers: [0.005] };
    const text = messageText(errorMessage('en', { ...error, position: null }, nameOf));
    expect(text).toContain('0.005 mm, from an end of #3 to an end of #4');
    expect(text).toContain(DICTIONARIES.en['error.Operation.Meow.OffEdges']);
  });

  it('shows a code without a text', () => {
    const error = { code: 'Operation.Future.Thing', objects: [], numbers: [], position: null };
    expect(messageText(errorMessage('en', error, nameOf))).toContain('Operation.Future.Thing');
  });

  it('words the error of the expression of a row of variables as the error itself, after the row', () => {
    const error = { code: 'Variable.Expression.NoValue.Divide', objects: [], numbers: [2, 4], position: null };
    expect(messageText(errorMessage('en', error, nameOf))).toBe(DICTIONARIES.en['error.Expression.NoValue.Divide']);
    // Only errors of expressions are wrapped: the other errors of a row have texts of their own.
    const named = { code: 'Variable.Duplicate', objects: [], numbers: [2], position: null };
    expect(messageText(errorMessage('en', named, nameOf))).toBe(DICTIONARIES.en['error.Variable.Duplicate']);
  });

  it('names a name that is no variable as it was entered, counted in characters, and else says so in general', () => {
    const error = { code: 'Expression.UnknownName', objects: [], numbers: [2, 3], position: null };
    expect(messageText(errorMessage('en', error, nameOf, '𝑥+abc'))).toBe(
      translate('en', 'expression.unknownName', { name: 'abc' }),
    );
    expect(messageText(errorMessage('en', error, nameOf))).toBe(DICTIONARIES.en['error.Expression.UnknownName']);
    const row = { ...error, code: 'Variable.Expression.UnknownName', numbers: [0, 2, 3] };
    expect(messageText(errorMessage('en', row, nameOf, '𝑥+abc'))).toBe(
      translate('en', 'expression.unknownName', { name: 'abc' }),
    );
  });

  it('words the refusal of an expression of a number as the error of the expression', () => {
    const error = { code: 'Expression.WrongQuantity.Angle', objects: [], numbers: [], position: null };
    const refused = { type: 'expression' as const, number: { type: 'extent' as const }, error };
    expect(messageText(requestErrorMessage('en', refused, nameOf))).toBe(
      DICTIONARIES.en['error.Expression.WrongQuantity.Angle'],
    );
  });

  it('writes the refused requests', () => {
    expect(messageText(requestErrorMessage('en', { type: 'unsupported', code: 'Evaluate.View' }, nameOf))).toBe(
      DICTIONARIES.en['requestError.unsupported'].replace('{code}', 'Evaluate.View'),
    );
    expect(messageText(requestErrorMessage('de', { type: 'wrongState', code: 'ViewHeld' }, nameOf))).toBe(
      DICTIONARIES.de['requestError.wrongState'].replace('{code}', 'ViewHeld'),
    );
    expect(messageText(requestErrorMessage('de', { type: 'sessionLost' }, nameOf))).toBe(
      DICTIONARIES.de['requestError.sessionLost'],
    );
  });

  it('names a constraint the refused batch would have made as the new one, alone or against others', () => {
    expect(messageText(noticeMessage('en', contradiction([7]), nameOf))).toBe(
      'The sketch is over constrained: the new constraint contradicts what already holds.',
    );
    expect(messageText(noticeMessage('en', contradiction([3, 7]), nameOf))).toBe(
      `The sketch is over constrained: ${nameOf(3)} and the new constraint contradict each other.`,
    );
    expect(messageText(noticeMessage('de', contradiction([7]), nameOf))).toContain('der neue Constraint widerspricht');
  });

  it('lists six objects at most, the last place for the number of the others', () => {
    expect(against('en', 6)).toContain('#1, #2, #3, #4, #5, and #6.');
    expect(against('en', 7)).toContain('#1, #2, #3, #4, #5, and 2 more.');
    expect(against('de', 12)).toContain('#1, #2, #3, #4, #5 und 7 weitere');
  });

  it('writes the notices', () => {
    expect(messageText(noticeMessage('de', { kind: 'autosaveUnopened' }, nameOf))).toBe(
      DICTIONARIES.de['notice.autosaveUnopened'],
    );
    expect(messageText(noticeMessage('en', { kind: 'sessionLost', cause: 'crashed' }, nameOf))).toBe(
      DICTIONARIES.en['notice.crashed'],
    );
    expect(messageText(noticeMessage('en', { kind: 'opened' }, nameOf))).toBe(DICTIONARIES.en['notice.opened']);
  });

  it('writes a refused change of the model by the text of its error, with its objects', () => {
    const error = { code: 'Reorder.DependsOn', objects: [5], numbers: [], position: null };
    expect(messageText(requestErrorMessage('en', { type: 'refused', error }, nameOf))).toBe(
      DICTIONARIES.en['error.Reorder.DependsOn'].replace('{o0}', '#5'),
    );
  });

  it('writes a state the request needs by its own text', () => {
    expect(messageText(requestErrorMessage('de', { type: 'wrongState', code: 'SketchPlaced' }, nameOf))).toBe(
      DICTIONARIES.de['wrongState.SketchPlaced'],
    );
    // The states a user can meet are told without the name of their code.
    for (const code of ['InputComputed', 'SketchOpen', 'SketchClosed', 'SurfaceSketchOpen', 'CanUndo', 'CanRedo']) {
      expect(messageText(requestErrorMessage('en', { type: 'wrongState', code }, nameOf))).not.toContain(code);
    }
  });

  it('writes a handshake of another protocol version with both versions', () => {
    expect(
      messageText(requestErrorMessage('de', { type: 'protocolVersion', kernel: PROTOCOL_VERSION + 1 }, nameOf)),
    ).toBe(
      DICTIONARIES.de['connection.incompatible']
        .replace('{kernel}', String(PROTOCOL_VERSION + 1))
        .replace('{ui}', String(PROTOCOL_VERSION)),
    );
  });
});

describe('nameVocabulary', () => {
  it('translates tokens and shows unknown ones as they are', () => {
    const words = nameVocabulary('de');
    expect(words.token('Extrude')).toBe(DICTIONARIES.de['token.Extrude']);
    expect(words.token('Hyperloft')).toBe('Hyperloft');
    expect(words.number(1000)).toBe('1000');
  });

  it('calls the components of an assembly as its tree does, by their path, and by a name alone only if it is one', () => {
    const words = nameVocabulary('en', VIEW);
    expect([[11], [14, 15], [15]].map((path) => words.component(path))).toEqual(['Bracket<1>', 'Pin<1>', null]);
    expect([11, 15, 99].map((name) => words.componentNamed(name))).toEqual(['Bracket<1>', 'Pin<1>', null]);
    // Inside the nested assembly a component has the name of one of the root: assemblies number their own.
    const occurrences = VIEW.occurrences.map((occurrence) =>
      occurrence.path[1] === 15 ? { ...occurrence, path: [14, 11] } : occurrence,
    );
    const alike = nameVocabulary('en', { ...VIEW, occurrences });
    expect([[11], [14, 11]].map((path) => alike.component(path))).toEqual(['Bracket<1>', 'Pin<1>']);
    expect(alike.componentNamed(11)).toBeNull();
    expect([nameVocabulary('en').component([11]), nameVocabulary('en').componentNamed(11)]).toEqual([null, null]);
  });
});

describe('listText', () => {
  it('writes a list as the language does', () => {
    expect(listText('de', ['A', 'B', 'C'])).toBe('A, B und C');
    expect(listText('en', ['A', 'B'])).toBe('A and B');
    expect(listText('en', ['A'])).toBe('A');
    expect(listText('en', [])).toBe('');
  });
});

describe('pluralKey', () => {
  it('takes the form for one where the language says one, and the other form for every other count', () => {
    for (const locale of LOCALES) {
      expect(pluralKey(locale, 'sketch.flat.faces', 1)).toBe('sketch.flat.faces.one');
      for (const count of [0, 2, 21, 1.5]) {
        expect(pluralKey(locale, 'sketch.flat.faces', count)).toBe('sketch.flat.faces.other');
      }
    }
  });

  it('has both forms in every language', () => {
    for (const locale of LOCALES) {
      expect(DICTIONARIES[locale]['sketch.flat.faces.one']).toContain('{count}');
      expect(DICTIONARIES[locale]['sketch.flat.faces.other']).toContain('{count}');
    }
  });
});

describe('subdErrorMessage', () => {
  const edge = { kind: 'edge' as const, number: 7, image: 0 };
  const image = { kind: 'face' as const, number: 12, image: 2 };

  it('words an operation that failed with its elements, in both languages', () => {
    const error = { code: 'Cage.NotBoundary', elements: [edge], names: [], numbers: [] };
    expect(messageText(subdErrorMessage('en', error, nameOf))).toBe('The edge 7 is not on the boundary of the cage.');
    expect(messageText(subdErrorMessage('de', error, nameOf))).toBe('Die Kante 7 liegt nicht am Rand des Käfigs.');
  });

  it('names the objects of the model a tool cannot take, so that the page lights them up', () => {
    const error = { code: 'Cage.RimsFold', elements: [], names: [7], numbers: [1] };
    for (const locale of LOCALES) {
      expect(subdErrorMessage(locale, error, nameOf)).toContainEqual({ kind: 'object', name: 7, text: nameOf(7) });
    }
    const section = { code: 'Cage.SectionMismatch', elements: [], names: [7], numbers: [2] };
    expect(messageText(subdErrorMessage('en', section, nameOf))).toContain(`The section 2 (${nameOf(7)}) does not`);
  });

  it('names the image of an element that is not the first', () => {
    const named = { code: 'Cage.RingCrossesItself', elements: [image], names: [], numbers: [] };
    expect(messageText(subdErrorMessage('en', named, nameOf))).toBe(
      'The ring through the face 12, image 2 crosses itself.',
    );
    // A text that does not say the kind gets it with the element.
    const any = { ...named, code: 'Cage.UnknownElement' };
    expect(messageText(subdErrorMessage('en', any, nameOf))).toBe('The cage has no element face 12, image 2.');
  });

  it('says which parameter an operation is about by the third segment of the code', () => {
    const error = { code: 'Cage.SizeNotPositive.Length', elements: [], names: [], numbers: [] };
    expect(messageText(subdErrorMessage('en', error, nameOf))).toBe('The length must be a positive number.');
    expect(messageText(subdErrorMessage('de', error, nameOf))).toBe('Länge muss eine positive Zahl sein.');
  });

  it('lists the faces a surface cannot be made over', () => {
    const error = { code: 'Surface.Degenerate', elements: [image, { ...image, number: 13 }], names: [], numbers: [] };
    expect(messageText(subdErrorMessage('en', error, nameOf))).toContain('face 12, image 2, face 13, image 2');
  });

  it('words a mesh file and the cage error inside it', () => {
    expect(
      messageText(
        subdErrorMessage('en', { code: 'Obj.IndexOutOfRange', elements: [], names: [], numbers: [3, 9] }, nameOf),
      ),
    ).toBe('Line 3 names the vertex 9, which the file does not have.');
    const invalid = { code: 'Obj.Invalid.SizeNotPositive.Width', elements: [], names: [], numbers: [] };
    expect(messageText(subdErrorMessage('en', invalid, nameOf))).toBe(
      'The faces of the file make no valid cage: The width must be a positive number.',
    );
  });

  it('words a request that names what the cage does not have, and a field of it', () => {
    const wrong = {
      code: 'Request.WrongKind.Edge',
      elements: [{ ...edge, kind: 'vertex' as const }],
      names: [],
      numbers: [],
    };
    expect(messageText(subdErrorMessage('en', wrong, nameOf))).toContain('is no edge');
    const nan = { code: 'Request.NotFinite.offset', elements: [], names: [], numbers: [] };
    expect(messageText(subdErrorMessage('en', nan, nameOf))).toBe('The number offset is not finite.');
  });

  it('shows a general text with the code for a code without a text, and a request error carries it', () => {
    const unknown = { code: 'Cage.FromTheFuture', elements: [], names: [], numbers: [] };
    expect(messageText(subdErrorMessage('en', unknown, nameOf))).toBe('The cage reports Cage.FromTheFuture.');
    const request = {
      type: 'subd' as const,
      error: { code: 'Request.UnknownElement', elements: [edge], names: [], numbers: [] },
    };
    expect(messageText(requestErrorMessage('en', request, nameOf))).toBe('The cage has no element edge 7.');
  });
});

describe('the codes of the open cage', () => {
  it('has a text for every code the kernel can send in a view or a refusal, and both languages hold the same keys', () => {
    expect(Object.keys(DICTIONARIES.de).toSorted()).toEqual(ENGLISH);
    const missing = SUBD_ERROR_CODES.filter((code) => {
      const [family = '', variant = ''] = code.split('.');
      return !isMessageKey(`subd.error.${family}.${variant}`);
    });
    expect(missing).toEqual([]);
  });

  it('names every parameter an error of the cage can be about, and every kind of element', () => {
    const missing = SUBD_PARAMETERS.filter((parameter) => !isMessageKey(`subd.parameter.${parameter}`));
    expect(missing).toEqual([]);
    for (const kind of ['Vertex', 'Edge', 'Face']) {
      expect(isMessageKey(`subd.kind.${kind}`)).toBe(true);
    }
  });

  it('has a text for every failure of a feature of the cage', () => {
    const missing = SUBD_FEATURE_CODES.filter((code) => {
      // A stored match that fails on the cage is worded by the text of the failure and the text of the error of the cage.
      const key = code.startsWith('Subd.Match.') ? 'error.Subd.Match' : `error.${code}`;
      return !isMessageKey(key);
    });
    expect(missing).toEqual([]);
    const failed = { code: 'Subd.Match.NotBoundary', objects: [], numbers: [2], position: null };
    for (const locale of LOCALES) {
      expect(messageText(errorMessage(locale, failed, nameOf))).toContain('2');
    }
  });
});

describe('the texts of the errors of the open cage', () => {
  /** The codes the kernel gives: the variants of its errors of the cage, of the conversion and of an OBJ file, and the mismatches of a request. */
  const CODES = [
    'Cage.CurveNotMeasurable',
    'Cage.CurveTooShort',
    'Cage.SectionMismatch',
    'Cage.SectionsTouch',
    'Cage.CrossesAxis',
    'Cage.PathUnsupported',
    'Cage.SweepFolds',
    'Cage.RailDegenerate',
    'Cage.ZeroVolume',
    'Cage.FaceNotClosed',
    'Cage.SideCollapses',
    'Cage.CornersInLine',
    'Cage.RimsFold',
    'Cage.NotARow',
    'Cage.TargetEmpty',
    'Cage.NoTangentPlane',
    'Cage.TargetMismatch',
    'Cage.ShapeOutsideModel',
    'Cage.FaceTooFewCorners',
    'Cage.FaceTooManyCorners',
    'Cage.FaceRepeatsVertex',
    'Cage.FaceVertexMissing',
    'Cage.FaceSideWithoutEdge',
    'Cage.EdgeEndsEqual',
    'Cage.EdgeVertexMissing',
    'Cage.DuplicateEdge',
    'Cage.EdgeWithoutFaces',
    'Cage.EdgeTooManyFaces',
    'Cage.VertexIsolated',
    'Cage.VertexNotAFan',
    'Cage.EdgeNotOriented',
    'Cage.ValenceTooHigh',
    'Cage.PositionNotFinite',
    'Cage.PositionOutsideModel',
    'Cage.SharpnessOutOfRange',
    'Cage.Frozen',
    'Cage.SizeNotPositive',
    'Cage.CountOutOfRange',
    'Cage.ValueOutOfRange',
    'Cage.TooFewElements',
    'Cage.NotManifold',
    'Cage.StitchCounts',
    'Cage.RepeatedVertex',
    'Cage.NotAChain',
    'Cage.NotBoundary',
    'Cage.NotInner',
    'Cage.NotSeparated',
    'Cage.WouldPinch',
    'Cage.NoCrossingEdge',
    'Cage.VertexNotOnEdge',
    'Cage.DegenerateFit',
    'Cage.UnknownElement',
    'Cage.EmptySelection',
    'Cage.NotFinite',
    'Cage.RatioOutOfRange',
    'Cage.ZeroDirection',
    'Cage.NoNormal',
    'Cage.FaceWithoutNormal',
    'Cage.Orientation',
    'Cage.NoBoundary',
    'Cage.InsetTooLarge',
    'Cage.NoRing',
    'Cage.RingCrossesItself',
    'Cage.NoFaceBeside',
    'Cage.OffsetFace',
    'Cage.OffsetTooLarge',
    'Cage.NoCommonFace',
    'Cage.SameEdge',
    'Cage.RepeatedPoint',
    'Cage.ExactNeedsComponent',
    'Cage.BevelTooLarge',
    'Cage.BevelBoundary',
    'Cage.BridgeCounts',
    'Cage.BridgeKinds',
    'Cage.NotALoop',
    'Cage.GridCount',
    'Cage.NoSurface',
    'Cage.Unreachable',
    'Cage.PullDiverged',
    'Cage.NoTarget',
    'Cage.SymmetryAnchorMissing',
    'Cage.SymmetryOverlap',
    'Cage.SymmetryVertexOutside',
    'Cage.SymmetryVertexOffPlane',
    'Cage.SymmetryFaceInPlane',
    'Cage.SymmetryBroken',
    'Cage.SymmetryNotExpandable',
    'Cage.PlanesNotPerpendicular',
    'Cage.SymmetryConflict',
    'Cage.NothingKept',
    'Cage.NoSymmetry',
    'Cage.NoSuchImage',
    'Cage.NotMappable',
    'Cage.SymmetricComponent',
    'Surface.Fold',
    'Surface.Degenerate',
    'Surface.ZeroVolume',
    'Surface.Empty',
    'Surface.FanUnsupported',
    'Obj.BadVertex',
    'Obj.BadFace',
    'Obj.FaceTooSmall',
    'Obj.FaceTooLarge',
    'Obj.FaceRepeatsVertex',
    'Obj.IndexOutOfRange',
    'Obj.NotManifold',
    'Obj.NotOrientable',
    'Obj.Invalid',
    'Request.UnknownElement',
    'Request.WrongKind.Vertex',
    'Request.NotFinite.distance',
    'Request.BadFrame.frame',
    'Request.ZeroDirection.direction',
  ];

  it('has a text in both languages for every code, and none falls back to the general one', () => {
    for (const locale of ['en', 'de'] as const) {
      const unknown = messageText(
        subdErrorMessage(locale, { code: 'Unknown.Code', elements: [], names: [], numbers: [] }, nameOf),
      );
      for (const code of CODES) {
        const text = messageText(subdErrorMessage(locale, { code, elements: [], names: [], numbers: [] }, nameOf));
        expect(text, `${locale} ${code}`).not.toBe(unknown);
      }
    }
  });
});
