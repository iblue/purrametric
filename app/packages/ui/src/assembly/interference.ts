// Interference Detection of an assembly as its page works with it: the page as it opens, the occurrences its check
// takes, the check sent on Calculate with its answer put into the page, the text of a solid of an occurrence in the
// list, and the occurrences the 3D view shows as they are while a pair is chosen. The kernel classifies and measures;
// the page only chooses and lists.
import type {
  AssemblyView,
  InterferenceOptionsView,
  NameId,
  OccurrenceSolidView,
  Revived,
} from '@purrametric/protocol';
import { type App, type AssemblyPage, type InterferenceCheck, occurrenceAt, samePath } from '@purrametric/store';

import type { Translate } from '../i18n/i18n';
import { occurrenceText } from './labels';

/** The page Interference Detection. */
export type InterferencePage = AssemblyPage & { readonly kind: 'interference' };

/** The field of the components a check takes. */
export const CHECKED_FIELD = 'checked';

/**
 * The options a check starts with: what overlaps, among the solids of every occurrence shown, each part's bodies taken
 * as one component.
 */
export const NEW_INTERFERENCE_OPTIONS: InterferenceOptionsView = {
  contacts: false,
  subAssemblies: false,
  multiBody: false,
  hidden: false,
};

/**
 * The page Interference Detection as it opens: the members selected as its components, or every occurrence where none
 * is selected.
 *
 * # Preconditions
 * None.
 */
export function newInterferencePage(selected: readonly NameId[]): InterferencePage {
  return {
    kind: 'interference',
    scope: selected.length === 0 ? 'all' : 'selected',
    components: selected,
    options: NEW_INTERFERENCE_OPTIONS,
    check: null,
    chosen: null,
  };
}

/**
 * The occurrences the check of the page takes, as paths from the root: none for every occurrence, else the components
 * it holds; null while it is to check the components it holds and holds none.
 *
 * # Preconditions
 * None.
 */
export function checkedScope(page: InterferencePage): readonly (readonly NameId[])[] | null {
  if (page.scope === 'all') {
    return [];
  }
  return page.components.length === 0 ? null : page.components.map((component) => [component]);
}

/**
 * The check of the page if it is of the assembly `view`; none if none was asked or the assembly changed since.
 *
 * # Preconditions
 * None.
 */
export function currentCheck(page: InterferencePage, view: Revived<AssemblyView> | null): InterferenceCheck | null {
  return page.check !== null && page.check.of === view ? page.check : null;
}

/**
 * Checks the solids the page takes, as it sets them: the page shows the check pending at once, and its answer when it
 * comes, unless the page closed or asked again meanwhile. The pair chosen before is let go.
 *
 * # Preconditions
 * The page is the open page of the assembly, and `checkedScope` of it is not null.
 */
export async function calculateInterference(app: App, page: InterferencePage): Promise<void> {
  const view = app.store.getState().assembly?.view;
  const scope = checkedScope(page);
  if (view === undefined || scope === null) {
    throw new Error('a check is asked of an assembly, with the occurrences it takes');
  }
  const asked: InterferenceCheck = { of: view, options: page.options, pending: true, answer: null };
  app.actions.setAssemblyPage({ ...page, check: asked, chosen: null });
  const answer = await app.actions.assemblyInterference(scope, page.options);
  const { mode } = app.store.getState();
  if (mode.kind === 'assembly' && mode.page.kind === 'interference' && mode.page.check === asked) {
    app.actions.setAssemblyPage({ ...mode.page, check: { ...asked, pending: false, answer } });
  }
}

/**
 * The text of a solid of an occurrence in the list of a check: the occurrence's, with the body's name where the
 * check took several solids of that occurrence (the bodies of a multi-body part).
 *
 * # Preconditions
 * `solid.path` names an occurrence of `view`: the check is of `view` (see `currentCheck`).
 */
export function solidText(
  solid: Revived<OccurrenceSolidView>,
  solids: readonly Revived<OccurrenceSolidView>[],
  view: Revived<AssemblyView>,
  t: Translate,
  nameOf: (name: NameId) => string,
): string {
  const occurrence = occurrenceAt(view, solid.path);
  if (occurrence === null) {
    throw new Error('a solid of a check names an occurrence of the assembly checked');
  }
  const text = occurrenceText(view, occurrence, t);
  const several = solids.filter((other) => samePath(other.path, solid.path)).length > 1;
  return several ? t('interf.solid', { occurrence: text, body: nameOf(solid.body) }) : text;
}

/**
 * The occurrences the 3D view shows as they are while the page shows the region of a pair, every other faded: the two
 * of the pair chosen in the current check; none while no pair is chosen.
 *
 * # Preconditions
 * None.
 */
export function focusedOccurrences(
  page: InterferencePage,
  view: Revived<AssemblyView> | null,
): readonly (readonly NameId[])[] | null {
  return page.chosen === null || currentCheck(page, view) === null ? null : [page.chosen.a.path, page.chosen.b.path];
}
