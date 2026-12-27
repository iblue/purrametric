// The search of commands at the right end of the bar of the command toolbar: a button that opens a field, in which the
// user types what a command is called, here or elsewhere, or does, and a list of the matching commands of every tab. One
// found by what it is called elsewhere shows that name beside its own. Enter or a click runs the one in focus; a command
// that is not enabled shows greyed, with its tab, and does not run.
import { useState } from 'react';

import { shortcutText } from '../commands/command';
import { commandById, tabCommands } from '../commands/registry';
import { foundAs, furtherNamesKey, searchCommands } from '../commands/search';
import { useUi } from '../context';
import { Icon } from '../icons';
import type { CommandTab } from '../ui-store';
import { CommandButton } from './CommandButton';
import { useCommandContext } from './use-commands';

/** Properties of the search. */
export interface CommandSearchProps {
  /** The tabs the search looks through, in order. */
  readonly tabs: readonly CommandTab[];
}

/** The id of the list of matches, which the field names as what it controls. */
const RESULTS_ID = 'cm-search-results';

/** The id of the match at a place in the list. */
function optionId(at: number): string {
  return `cm-search-option-${at}`;
}

/**
 * The open field with the list of matches. It renders again on every change of the state while it is open, so that
 * what is enabled stays current.
 */
function SearchField({ tabs }: CommandSearchProps) {
  const context = useCommandContext();
  const { ui, t, uiState } = context;
  const [query, setQuery] = useState('');
  /** The match the user chose by the arrow keys or the pointer, or none: the first match that can run. */
  const [moved, setMoved] = useState<number | null>(null);
  const entries = tabCommands(tabs, uiState.commandTab).map(({ id, tab }) => {
    const command = commandById(id);
    const called = furtherNamesKey(id);
    return {
      id,
      tab,
      command,
      name: t(command.searchLabel ?? command.label),
      alsoCalled: called === null ? '' : t(called),
      tip: t(command.tip),
      enabled: command.enabled(context),
    };
  });
  const matches = searchCommands(query, entries);
  const chosen =
    moved ??
    Math.max(
      0,
      matches.findIndex((match) => match.enabled),
    );
  const close = () => ui.setState({ commandSearch: false });
  const run = (at: number) => {
    const match = matches[at];
    if (match?.enabled === true) {
      close();
      match.command.run(context);
    }
  };
  return (
    <div className="cm-search">
      <input
        className="cm-search-input"
        type="text"
        role="combobox"
        aria-expanded={query.trim() !== ''}
        aria-controls={RESULTS_ID}
        aria-activedescendant={matches.length > 0 ? optionId(chosen) : undefined}
        aria-autocomplete="list"
        aria-label={t('command.searchCommands')}
        placeholder={t('command.searchCommands')}
        // oxlint-disable-next-line jsx-a11y/no-autofocus
        autoFocus
        value={query}
        onChange={(event) => {
          setQuery(event.target.value);
          setMoved(null);
        }}
        onBlur={close}
        onKeyDown={(event) => {
          if (event.key === 'Escape') {
            event.preventDefault();
            close();
          } else if (event.key === 'Enter') {
            event.preventDefault();
            run(chosen);
          } else if ((event.key === 'ArrowDown' || event.key === 'ArrowUp') && matches.length > 0) {
            event.preventDefault();
            setMoved((chosen + (event.key === 'ArrowDown' ? 1 : matches.length - 1)) % matches.length);
          }
        }}
      />
      {query.trim() !== '' && (
        // A press on the list keeps the focus in the field, which would close the search as it leaves.
        <div className="cm-search-list" onMouseDown={(event) => event.preventDefault()}>
          {matches.length === 0 ? (
            <div className="cm-search-none" role="status">
              {t('search.none', { query: query.trim() })}
            </div>
          ) : (
            <div id={RESULTS_ID} role="listbox" aria-label={t('search.results')}>
              {matches.map((match, at) => {
                const called = foundAs(query, match);
                return (
                  <div
                    key={match.id}
                    id={optionId(at)}
                    role="option"
                    aria-selected={at === chosen}
                    aria-disabled={!match.enabled}
                    className={`cm-hit${at === chosen ? ' chosen' : ''}${match.enabled ? '' : ' disabled'}`}
                    onMouseEnter={() => setMoved(at)}
                    onClick={() => run(at)}
                  >
                    <span className="ctx-icon">
                      <Icon name={match.command.icon} />
                    </span>
                    <span className="cm-hit-name">
                      {match.name}
                      {called !== null && <span className="cm-hit-called">{called}</span>}
                    </span>
                    <span className="cm-hit-tab">{t(`tab.${match.tab}`)}</span>
                    {match.command.shortcut && (
                      <span className="ctx-short" aria-hidden="true">
                        {shortcutText(match.command.shortcut, t)}
                      </span>
                    )}
                  </div>
                );
              })}
            </div>
          )}
        </div>
      )}
    </div>
  );
}

/** The search: its button while it is closed, its field while it is open. */
export function CommandSearch({ tabs }: CommandSearchProps) {
  const open = useUi((state) => state.commandSearch);
  return open ? (
    <SearchField tabs={tabs} />
  ) : (
    <div className="cm-search">
      <CommandButton id="searchCommands" look="search" />
    </div>
  );
}
