// The source below the 3D view while the Debug tab is open: the file of the chosen frame (or one opened by its path),
// its lines with the line of the frame marked, and a gutter in which a click sets or removes a breakpoint. The text is
// the kernel's source as the development server serves it.
import { type FormEvent, useEffect, useRef, useState } from 'react';

import { useDebugState, useTranslate, useUiContext } from '../context';
import { shownPath } from './DebugPanel';

/** The lines of a text, without the empty line after a final line break. */
export function sourceLines(text: string): readonly string[] {
  const lines = text.split('\n');
  return lines.at(-1) === '' ? lines.slice(0, -1) : lines;
}

/**
 * The field to open a file by its path, relative to the kernel's directory; it starts with the file shown (the panel
 * mounts it anew for every file).
 */
function OpenFile({ shown }: { readonly shown: string }) {
  const debug = useUiContext().debugger;
  const t = useTranslate();
  const [path, setPath] = useState(shown);
  const submit = (event: FormEvent) => {
    event.preventDefault();
    if (path.trim() !== '') {
      void debug?.actions.showSource(path.trim());
    }
  };
  return (
    <form className="source-open" onSubmit={submit}>
      <input
        className="source-path"
        value={path}
        placeholder={t('debug.sourcePlaceholder')}
        aria-label={t('debug.source')}
        spellCheck={false}
        onChange={(event) => setPath(event.target.value)}
      />
    </form>
  );
}

/** Brings its line into view when it mounts: when the line becomes the current one, or its file is shown. */
function ScrollTarget() {
  const target = useRef<HTMLSpanElement | null>(null);
  useEffect(() => {
    target.current?.scrollIntoView({ block: 'center' });
  }, []);
  return <span ref={target} />;
}

/** The source panel. */
export function SourcePanel() {
  const t = useTranslate();
  const debug = useUiContext().debugger;
  const state = useDebugState();
  if (state === null || debug === null) {
    return null;
  }
  const { source } = state;
  const shown = source === null ? '' : shownPath(source.path, state.kernel);
  const breakpoints = source === null ? [] : (state.breakpoints.get(source.path) ?? []);
  return (
    <section className="source-panel" aria-label={t('debug.source')}>
      <OpenFile key={shown} shown={shown} />
      {source === null && <div className="source-note">{t('debug.noSource')}</div>}
      {source !== null && source.text === null && <div className="source-note">{t('debug.sourceMissing')}</div>}
      {source !== null && source.text !== null && (
        // Each file gets new lines, so that its current line scrolls into view.
        <div key={source.path} className="source-lines" role="list">
          {sourceLines(source.text).map((text, i) => {
            const number = i + 1;
            const marked = number === source.line;
            const hasBreakpoint = breakpoints.includes(number);
            return (
              <div key={number} role="listitem" className={`source-line${marked ? ' current' : ''}`}>
                <button
                  className={`source-gutter${hasBreakpoint ? ' breakpoint' : ''}`}
                  title={t('debug.breakpoint', { line: number })}
                  aria-label={t('debug.breakpoint', { line: number })}
                  aria-pressed={hasBreakpoint}
                  onClick={() => void debug.actions.toggleBreakpoint(source.path, number)}
                >
                  {number}
                </button>
                <code className="source-text">{text}</code>
                {marked && <ScrollTarget />}
              </div>
            );
          })}
        </div>
      )}
    </section>
  );
}
