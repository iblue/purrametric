// @vitest-environment jsdom
import type { SketchEntityView, SketchView } from '@purrametric/protocol';
import { act, cleanup, screen } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { translate } from '../../i18n/i18n';
import { openSketchShell, pointOn, withSketch } from './sketch-shell.fixture';

afterEach(cleanup);

/** The name of the text of the test, and those of its two points. */
const TEXT = 900;
const ORIGIN = 901;
const TOP = 902;

/** The sketch with a text in it, whose font lacks the characters `missing`, if any. */
function withText(missing?: string): (opened: SketchView) => SketchView {
  const text: SketchEntityView = {
    name: TEXT,
    geometry: { type: 'text', origin: ORIGIN, top: TOP, text: '日 A', font: 'Sample.ttf' },
    construction: false,
    defined: false,
    polylines: [],
    derivation: null,
    copy: null,
    instance: null,
    ...(missing === undefined ? {} : { missingCharacters: missing }),
  };
  return (opened) => ({
    ...opened,
    points: [...opened.points, pointOn(ORIGIN, [0, 0]), pointOn(TOP, [0, 10])],
    entities: [...opened.entities, text],
  });
}

/** What the page says of characters the font lacks, listed as `characters`. */
function told(characters: string): string {
  return translate('en', 'sketch.textMissing', { characters });
}

describe('the page of a selected text', () => {
  it('names the characters its font lacks, and one that shows nothing by its code', async () => {
    const { app } = await openSketchShell(withSketch(withText('日\t')));
    act(() => app.actions.select([TEXT]));
    expect(await screen.findByText(told('日 U+0009'))).toBeDefined();
  });

  it('says nothing for a text whose font has all characters', async () => {
    const { app } = await openSketchShell(withSketch(withText()));
    act(() => app.actions.select([TEXT]));
    expect(await screen.findByLabelText(translate('en', 'sketch.textString'))).toHaveProperty('value', '日 A');
    expect(screen.queryByText(/has no character/)).toBeNull();
  });
});
