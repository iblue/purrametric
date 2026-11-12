// The title bar: the brand, the file and history commands, the name of the part, the language and the request log.
import { SEPARATOR } from '../commands/command';
import { TITLE_COMMANDS } from '../commands/registry';
import { useUiContext } from '../context';
import catUrl from '../assets/cat.svg';
import wordmarkUrl from '../assets/wordmark.svg';
import { LOCALE_KEY, type Preferences } from '../ui-store';
import { LOCALES } from '../i18n/i18n';
import { CommandButton } from './CommandButton';
import { PartTitle } from './PartTitle';
import { useCommandContext } from './use-commands';

/** Properties of the title bar. */
export interface TitleBarProps {
  /** Where the chosen language is kept, or none. */
  readonly preferences: Preferences | null;
}

/** The title bar. */
export function TitleBar({ preferences }: TitleBarProps) {
  const context = useCommandContext();
  const { ui } = useUiContext();
  const { t, uiState } = context;
  return (
    <header className="titlebar">
      <div className="brand" title={t('app.name')}>
        <img className="brand-cat" src={catUrl} alt="" />
        <img className="brand-word" src={wordmarkUrl} alt={t('app.name')} />
      </div>
      <div className="tb-group">
        {TITLE_COMMANDS.map((id, i) =>
          id === SEPARATOR ? (
            // oxlint-disable-next-line react/no-array-index-key
            <div key={`separator-${i}`} className="tb-sep" />
          ) : (
            <CommandButton key={id} id={id} context={context} look="title" />
          ),
        )}
      </div>
      <div className="tb-spacer" />
      <PartTitle context={context} />
      <div className="tb-spacer" />
      <select
        className="lang"
        title={t('title.language')}
        aria-label={t('title.language')}
        value={uiState.locale}
        onChange={(event) => {
          const locale = LOCALES.find((candidate) => candidate === event.target.value);
          if (locale) {
            ui.setState({ locale });
            // A storage that refuses it keeps the language for this page only.
            preferences?.write(LOCALE_KEY, locale);
          }
        }}
      >
        {LOCALES.map((locale) => (
          <option key={locale} value={locale}>
            {t(`language.${locale}`)}
          </option>
        ))}
      </select>
      <CommandButton id="requestLog" context={context} look="title" />
    </header>
  );
}
