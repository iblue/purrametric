import { PROTOCOL_VERSION } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { errorText, noticeText, requestErrorText, warningText } from './errors';
import {
  DICTIONARIES,
  formatNumber,
  formatMeasures,
  formatTime,
  isMessageKey,
  listText,
  LOCALES,
  parametersOf,
  preferredLocale,
  translate,
} from './i18n';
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

  it('have no empty text', () => {
    for (const locale of LOCALES) {
      for (const text of Object.values(DICTIONARIES[locale])) {
        expect(text.trim()).not.toBe('');
      }
    }
  });

  it('have a text for every token of the names the first features create', () => {
    const tokens = ['Sketch', 'Extrude', 'Fillet', 'Point', 'Line', 'Circle', 'Arc', 'Region', 'Side', 'Start', 'End'];
    for (const token of [...tokens, 'StartEdge', 'EndEdge', 'SideEdge', 'Body', 'SketchPoint', 'Constraint']) {
      expect(Object.hasOwn(DICTIONARIES.en, `token.${token}`)).toBe(true);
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
      'Parameter.ChamferAngleMissesSupport',
      'Parameter.ChamferOpeningVaries',
      'Operation.Blend.TooBig',
      'Operation.Blend.CannotRunOut',
      'Operation.Blend.Overflow',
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
      'Operation.Loft.GuideCorner',
      'Parameter.GuidesBranch',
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
      'Parameter.HoleAngleNotBelowHalfTurn.TipAngle',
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
    expect(errorText('en', error, nameOf)).toBe(
      translate('en', 'error.Parameter.HeadNotWiderThanBore', { n0: 4, n1: 5 }),
    );
    expect(errorText('en', error, nameOf)).toContain('4 mm');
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
    expect(formatNumber('de', 1.234)).toBe('1,23');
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

describe('preferredLocale', () => {
  it('takes the first language of ours the browser prefers', () => {
    expect(preferredLocale(['fr-FR', 'en-GB', 'de'])).toBe('en');
    expect(preferredLocale(['fr'])).toBe('de');
  });
});

/** Names as their number. */
function nameOf(name: number): string {
  return `#${name}`;
}

describe('warningText', () => {
  it('takes the text of a code from the dictionary and names its objects', () => {
    const warning = { code: 'Sweep.SelfIntersecting', objects: [4], numbers: [], position: null };
    expect(warningText('en', warning, nameOf)).toContain('#4');
  });

  it('shows the code of a warning without a text', () => {
    const warning = { code: 'Sweep.Future', objects: [], numbers: [], position: null };
    expect(warningText('en', warning, nameOf)).toContain('Sweep.Future');
  });
});

describe('errorText', () => {
  it('fills the objects and numbers of an error', () => {
    const error = { code: 'Sketch.NotOnEntity', objects: [3, 4], numbers: [], position: null };
    expect(errorText('en', error, nameOf)).toBe(
      DICTIONARIES.en['error.Sketch.NotOnEntity'].replace('{o0}', '#3').replace('{o1}', '#4'),
    );
  });

  it('names the objects after the first as the rest', () => {
    const error = { code: 'Operation.Loft.GuideMissesSection', objects: [3, 4, 5], numbers: [0, 1], position: null };
    const text = errorText('en', error, nameOf);
    expect(text).toContain('#3');
    expect(text).toContain(listText('en', ['#4', '#5']));
  });

  it('shows a code without a text', () => {
    const error = { code: 'Operation.Future.Thing', objects: [], numbers: [], position: null };
    expect(errorText('en', error, nameOf)).toContain('Operation.Future.Thing');
  });

  it('writes the refused requests', () => {
    expect(requestErrorText('en', { type: 'unsupported', code: 'Sketch.Constraint' }, nameOf)).toBe(
      DICTIONARIES.en['unsupported.Sketch.Constraint'],
    );
    expect(requestErrorText('de', { type: 'wrongState', code: 'SketchOpen' }, nameOf)).toBe(
      DICTIONARIES.de['requestError.wrongState'].replace('{code}', 'SketchOpen'),
    );
    expect(requestErrorText('de', { type: 'sessionLost' }, nameOf)).toBe(DICTIONARIES.de['requestError.sessionLost']);
  });

  it('writes the notices', () => {
    expect(noticeText('de', { kind: 'autosaveUnopened' }, nameOf)).toBe(DICTIONARIES.de['notice.autosaveUnopened']);
    expect(noticeText('en', { kind: 'sessionLost', cause: 'crashed' }, nameOf)).toBe(DICTIONARIES.en['notice.crashed']);
    expect(noticeText('en', { kind: 'opened' }, nameOf)).toBe(DICTIONARIES.en['notice.opened']);
  });

  it('writes a refused change of the model by the text of its error, with its objects', () => {
    const error = { code: 'Reorder.DependsOn', objects: [5], numbers: [], position: null };
    expect(requestErrorText('en', { type: 'refused', error }, nameOf)).toBe(
      DICTIONARIES.en['error.Reorder.DependsOn'].replace('{o0}', '#5'),
    );
  });

  it('writes a state the request needs by its own text', () => {
    expect(requestErrorText('de', { type: 'wrongState', code: 'SketchPlaced' }, nameOf)).toBe(
      DICTIONARIES.de['wrongState.SketchPlaced'],
    );
  });

  it('writes a handshake of another protocol version with both versions', () => {
    expect(requestErrorText('de', { type: 'protocolVersion', kernel: PROTOCOL_VERSION + 1 }, nameOf)).toBe(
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
});

describe('listText', () => {
  it('writes a list as the language does', () => {
    expect(listText('de', ['A', 'B', 'C'])).toBe('A, B und C');
    expect(listText('en', ['A', 'B'])).toBe('A and B');
    expect(listText('en', ['A'])).toBe('A');
    expect(listText('en', [])).toBe('');
  });
});
