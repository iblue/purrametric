// @vitest-environment jsdom
// The status bar in the shell: what it says of an open sketch, and of the flat of an open Surface Sketch.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { Request, SurfaceSketchView } from '@purrametric/protocol';
import { cleanup, fireEvent, screen } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { type MessageKey, translate } from '../i18n/i18n';
import { answer, renderShell } from './shell.fixture';

afterEach(cleanup);

/** A text in the language these tests render in. */
function t(key: MessageKey): string {
  return translate('en', key);
}

/** The flat of a Surface Sketch on two Faces that form a band, every length true. */
const BAND: SurfaceSketchView = {
  laid: null,
  turns: [],
  cut: null,
  faceCount: 2,
  largestStrain: null,
  largestAngleChange: null,
  goesAround: true,
};

/** The kernel's answers, with the sketch the test part opens lying on Faces with the flat `surface`. */
function onFaces(surface: SurfaceSketchView): (request: Request) => ScriptedAnswer {
  return (request) => {
    const answered = answer(request);
    return request.body.type === 'openSketch' && answered.kind === 'ok' && answered.body.type === 'sketch'
      ? { ...answered, body: { ...answered.body, sketch: { ...answered.body.sketch, surface } } }
      : answered;
  };
}

/** Opens the first sketch of the test part with the kernel's answers `answering`, once its status shows. */
async function openSketch(answering: (request: Request) => ScriptedAnswer = answer) {
  const rendered = renderShell({ languages: ['en'], answer: answering });
  const name = await screen.findByText(`${t('token.Sketch')} 1`);
  const row = name.closest('.tree-row');
  if (!(row instanceof HTMLElement)) {
    throw new Error('the sketch has a row in the tree');
  }
  fireEvent.doubleClick(row);
  await screen.findByText(t('sketch.status.full'), { selector: '.st-sketch' });
  return rendered;
}

describe('the status bar', () => {
  it('says nothing of a flat for a sketch in a plane', async () => {
    const { container } = await openSketch();
    expect(container.querySelector('.st-flat')).toBeNull();
  });

  it('says what the flat of an open Surface Sketch is: its Faces, its lengths and that it goes around', async () => {
    const { container } = await openSketch(onFaces(BAND));
    expect(container.querySelector('.st-flat')?.textContent).toBe('2 faces · lengths true · goes around');
  });

  it('says by how much the lengths change where the flat strains them', async () => {
    const { container } = await openSketch(
      onFaces({ ...BAND, faceCount: 1, largestStrain: 0.024, largestAngleChange: 0, goesAround: false }),
    );
    expect(container.querySelector('.st-flat')?.textContent).toBe('1 face · lengths change by up to 2.4 % in the flat');
  });

  it('adds by how much the angles change where the flat changes them', async () => {
    const strained = { ...BAND, faceCount: 3, largestStrain: 0.024, largestAngleChange: 0.0227, goesAround: false };
    const { container } = await openSketch(onFaces(strained));
    expect(container.querySelector('.st-flat')?.textContent).toBe(
      '3 faces · lengths change by up to 2.4 %, angles by up to 1.3° in the flat',
    );
  });
});
