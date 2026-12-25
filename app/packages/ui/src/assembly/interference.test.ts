import type { OccurrencePairView, Revived } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { translate, type Translate } from '../i18n/i18n';
import { assemblyDocument, BRACKET_BODY, INTERFERENCE, PIN_BODY, startedAssembly, VIEW } from './assembly.fixture';
import {
  calculateInterference,
  CHECKED_FIELD,
  checkedScope,
  currentCheck,
  focusedOccurrences,
  type InterferencePage,
  NEW_INTERFERENCE_OPTIONS,
  newInterferencePage,
  solidText,
} from './interference';
import { firstField, memberInto, pageComplete, pageComponents, pageFocus, pageRequest, pickableOn } from './pages';
import { shownAssembly } from './shown';

/** The English texts. */
const t: Translate = (key, params) => translate('en', key, params);

/** A body's name as the tests show it. */
const nameOf = (name: number) => `body ${name}`;

/** The first pair of the fixture's answer: the two brackets, sharing volume. */
function brackets(): Revived<OccurrencePairView> {
  const [pair] = INTERFERENCE.pairs;
  if (pair === undefined) {
    throw new Error('the answer has a pair');
  }
  return pair;
}

/** The page with the fixture's answer as the check of the fixture's view, and `chosen` chosen. */
function answered(chosen: Revived<OccurrencePairView> | null): InterferencePage {
  const check = { of: VIEW, options: NEW_INTERFERENCE_OPTIONS, pending: false, answer: INTERFERENCE };
  return { ...newInterferencePage([]), check, chosen };
}

describe('the page Interference Detection', () => {
  it('opens on the members selected, or on every occurrence where none is', () => {
    expect(newInterferencePage([])).toMatchObject({ scope: 'all', components: [], check: null, chosen: null });
    expect(newInterferencePage([11, 14])).toMatchObject({ scope: 'selected', components: [11, 14] });
    expect(firstField(newInterferencePage([11]))).toBe(CHECKED_FIELD);
    expect(firstField(newInterferencePage([]))).toBeNull();
  });

  it('checks every occurrence, or the components it holds, and nothing while it is to check none', () => {
    const all = newInterferencePage([]);
    expect(checkedScope(all)).toEqual([]);
    expect(checkedScope(newInterferencePage([11, 14]))).toEqual([[11], [14]]);
    expect(checkedScope({ ...all, scope: 'selected' })).toBeNull();
  });

  it('takes a member clicked into its components, or out of them, only while it checks those it holds', () => {
    const selected = newInterferencePage([11]);
    expect(pickableOn(selected, CHECKED_FIELD)).toEqual(['placement']);
    expect(memberInto(selected, CHECKED_FIELD, 14, VIEW)).toMatchObject({ components: [11, 14] });
    expect(memberInto(selected, CHECKED_FIELD, 11, VIEW)).toMatchObject({ components: [] });
    const all = newInterferencePage([]);
    expect(pickableOn(all, null)).toEqual([]);
    expect(memberInto(all, null, 14, VIEW)).toBeNull();
  });

  it('changes nothing of the assembly: OK closes it without a request', () => {
    expect(pageRequest(newInterferencePage([]))).toBeNull();
    expect(pageComplete(newInterferencePage([]))).toBe(true);
  });

  it('shows the components it checks as selected, and a chosen pair of the current check as it is, the rest faded', () => {
    expect(pageComponents(newInterferencePage([11, 14]))).toEqual([11, 14]);
    expect(pageComponents(newInterferencePage([]))).toEqual([]);
    const page = answered(brackets());
    expect(focusedOccurrences(page, VIEW)).toEqual([[11], [12]]);
    expect(pageFocus(page, VIEW)).toEqual([[11], [12]]);
    expect(focusedOccurrences(answered(null), VIEW)).toBeNull();
    // A check of another assembly is stale: nothing of it is shown.
    const other = { ...VIEW };
    expect(currentCheck(page, other)).toBeNull();
    expect(focusedOccurrences(page, other)).toBeNull();
    expect(pageFocus({ kind: 'move', component: null }, VIEW)).toBeNull();
    const shown = shownAssembly(assemblyDocument(), { selected: [], hover: 16, focus: [[11], [12]] }, null);
    // The drawn occurrences: 11, 12, the pin in 14, the instance 16 (hovered) and the image 17.
    expect(shown.placements.map((placement) => placement.emphasis)).toEqual([null, null, 'faded', 'hover', 'faded']);
  });

  it('names a solid by its occurrence, and by its body too where several solids of one occurrence were checked', () => {
    // The pin of the fixture as a part of two bodies, the second named one after the first.
    const second = PIN_BODY + 1;
    const solids = [
      { path: [11], body: BRACKET_BODY },
      { path: [14, 15], body: PIN_BODY },
      { path: [14, 15], body: second },
    ];
    expect(solidText({ path: [11], body: BRACKET_BODY }, solids, VIEW, t, nameOf)).toBe('Bracket<1>');
    expect(solidText({ path: [14, 15], body: second }, solids, VIEW, t, nameOf)).toBe(`Pin<1>, body ${second}`);
  });

  it('shows its check pending, then the answer, and drops a pair chosen before', async () => {
    const { app, transport } = await startedAssembly();
    const page: InterferencePage = { ...newInterferencePage([]), chosen: brackets() };
    app.actions.openAssemblyPage(page);
    const done = calculateInterference(app, page);
    const pending = app.store.getState().mode;
    expect(pending.kind === 'assembly' && pending.page).toMatchObject({ check: { pending: true }, chosen: null });
    await done;
    const mode = app.store.getState().mode;
    const check = mode.kind === 'assembly' && mode.page.kind === 'interference' ? mode.page.check : null;
    expect(check).toMatchObject({ pending: false, answer: INTERFERENCE });
    expect(check?.of).toBe(app.store.getState().assembly?.view);
    const asked = transport.requestsOf('assembly').map((body) => body.request);
    expect(asked.at(-1)).toEqual({ type: 'interference', scope: [], options: NEW_INTERFERENCE_OPTIONS });
  });

  it('leaves a page that closed while its check was awaited closed', async () => {
    const { app } = await startedAssembly();
    const page = newInterferencePage([]);
    app.actions.openAssemblyPage(page);
    const done = calculateInterference(app, page);
    app.actions.closeAssemblyPage();
    await done;
    expect(app.store.getState().mode.kind).toBe('model');
  });
});
