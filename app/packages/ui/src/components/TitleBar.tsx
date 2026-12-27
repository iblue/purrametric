// The title bar: the brand, the menus of the file and of what the application is, the history commands, the name of
// the part, the theme, the language, the request log and the bug report.
import { TITLE_COMMANDS, TITLE_END_COMMANDS, TITLE_MENUS } from '../commands/registry';
import { useTranslate, useUi, useUiContext } from '../context';
import catUrl from '../assets/cat.svg';
import wordmarkUrl from '../assets/wordmark.svg';
import { THEME_CHOICES, THEME_KEY } from '../theme';
import { LOCALE_KEY, type Preferences } from '../ui-store';
import { LOCALES } from '../i18n/i18n';
import { CommandButton } from './CommandButton';
import { MenuButton } from './MenuButton';
import { PartTitle } from './PartTitle';

/** Properties of the title bar. */
export interface TitleBarProps {
  /** Where the chosen language and theme are kept, or none. */
  readonly preferences: Preferences | null;
}

/** The title bar. */
export function TitleBar({ preferences }: TitleBarProps) {
  const { ui } = useUiContext();
  const t = useTranslate();
  const chosen = useUi((state) => state.locale);
  const chosenTheme = useUi((state) => state.themeChoice);
  return (
    <header className="titlebar">
      <div className="brand" title={t('app.name')}>
        <img className="brand-cat" src={catUrl} alt="" />
        <img className="brand-word" src={wordmarkUrl} alt={t('app.name')} />
      </div>
      <div className="tb-group">
        {TITLE_MENUS.map((menu) => (
          <MenuButton key={menu.id} className="tb-menu" label={t(menu.label)} sections={menu.sections} layout="list" />
        ))}
      </div>
      <div className="tb-sep" />
      <div className="tb-group">
        {TITLE_COMMANDS.map((id) => (
          <CommandButton key={id} id={id} look="title" />
        ))}
      </div>
      <div className="tb-spacer" />
      <PartTitle />
      <div className="tb-spacer" />
      <select
        className="tb-select"
        title={t('title.theme')}
        aria-label={t('title.theme')}
        value={chosenTheme}
        onChange={(event) => {
          const themeChoice = THEME_CHOICES.find((candidate) => candidate === event.target.value);
          if (themeChoice) {
            ui.setState({ themeChoice });
            // A storage that refuses it keeps the theme for this page only.
            preferences?.write(THEME_KEY, themeChoice);
          }
        }}
      >
        {THEME_CHOICES.map((choice) => (
          <option key={choice} value={choice}>
            {t(`theme.${choice}`)}
          </option>
        ))}
      </select>
      <select
        className="tb-select"
        title={t('title.language')}
        aria-label={t('title.language')}
        value={chosen}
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
      <div className="tb-group">
        {TITLE_END_COMMANDS.map((id) => (
          <CommandButton key={id} id={id} look="title" />
        ))}
      </div>
    </header>
  );
}
