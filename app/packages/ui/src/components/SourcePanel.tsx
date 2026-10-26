// The source below the 3D view while the Debug tab is open: the file of the chosen frame (or one opened by its path),
// its lines highlighted as Rust with the line of the frame marked, and a gutter in which a click sets or removes a
// breakpoint. The text is the kernel's source as the development server serves it. While the kernel is stopped in the
// file shown, resting the pointer on a variable shows what the debugger knows of it in the chosen frame: its type,
// value and members, and where it is declared.
import type { DebuggerState, ShownSource } from '@purrametric/store';
import { type FormEvent, type MouseEvent, useEffect, useMemo, useRef, useState } from 'react';

import { useDebugState, useTranslate, useUi, useUiContext } from '../context';
import { shownPath, VariableNode } from './DebugPanel';
import { panelStyle } from './panel-style';
import { highlightedLines, hoverTarget, parseRust } from './rust-source';

/**
 * How long the pointer rests on a name before the debugger is asked, in milliseconds: long enough that passing over
 * names asks nothing, short enough to feel immediate.
 */
export const HOVER_DELAY_MS = 300;

/** How long the inspection stays after the pointer left its name, in milliseconds: time to move onto the card. */
export const HIDE_DELAY_MS = 250;

/** The distance between a name and its card, in CSS pixels. */
const CARD_GAP = 4;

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

/** The name the pointer rests on: its expression, and where its card shows, in CSS pixels of the window. */
interface Anchor {
  readonly expression: string;
  readonly left: number;
  readonly top: number;
  readonly bottom: number;
}

/** A line brought into view by a click on a declaration; the count mounts its scroll target anew for every click. */
interface Revealed {
  readonly line: number;
  readonly count: number;
}

/**
 * The card of an inspected variable at its name: the type in full, the variable with its members, and where it is
 * declared (a click shows that line). It shows below the name, or above it in the lower half of the window.
 */
function InspectionCard({
  anchor,
  state,
  onEnter,
  onLeave,
  onReveal,
}: {
  readonly anchor: Anchor;
  readonly state: DebuggerState;
  readonly onEnter: () => void;
  readonly onLeave: () => void;
  readonly onReveal: (path: string, line: number) => void;
}) {
  const t = useTranslate();
  const { inspection } = state;
  if (inspection === null || inspection.expression !== anchor.expression) {
    return null;
  }
  const below = anchor.bottom < window.innerHeight / 2;
  const place = below
    ? { left: anchor.left, top: anchor.bottom + CARD_GAP }
    : { left: anchor.left, bottom: window.innerHeight - anchor.top + CARD_GAP };
  const { declaration } = inspection;
  return (
    <div className="source-inspection" role="tooltip" style={place} onMouseEnter={onEnter} onMouseLeave={onLeave}>
      {inspection.type !== null && <div className="source-inspection-type">{inspection.type}</div>}
      <ul className="debug-variables">
        <VariableNode
          label={inspection.expression}
          value={inspection.value}
          type={inspection.type}
          expression={inspection.expression}
          reference={inspection.reference}
          scope={false}
          path={{ root: 'inspection', names: [inspection.expression] }}
          openByDefault={false}
          state={state}
        />
      </ul>
      {declaration !== null && (
        <button className="source-declaration" onClick={() => onReveal(declaration.path, declaration.line)}>
          {t('debug.declaredAt', { place: `${shownPath(declaration.path, state.kernel)}:${declaration.line}` })}
        </button>
      )}
    </div>
  );
}

/** The highlighted lines of a file, with the gutter, and the inspection of the variables in it. */
function SourceText({
  source,
  text,
  state,
}: {
  readonly source: ShownSource;
  readonly text: string;
  readonly state: DebuggerState;
}) {
  const t = useTranslate();
  const debug = useUiContext().debugger;
  const parsed = useMemo(() => {
    const tree = parseRust(text);
    return { tree, lines: highlightedLines(text, tree) };
  }, [text]);
  const [anchor, setAnchor] = useState<Anchor | null>(null);
  const [revealed, setRevealed] = useState<Revealed | null>(null);
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  /** The expression the pointer rests on while its delay runs, so that moving within the name does not restart it. */
  const pending = useRef<string | null>(null);
  useEffect(
    () => () => {
      if (timer.current !== null) {
        clearTimeout(timer.current);
      }
    },
    [],
  );
  // The debugger knows the variables of the chosen frame only, and the frame's line is set only in its own file.
  const inspectable = state.status === 'stopped' && source.line !== null;
  const breakpoints = state.breakpoints.get(source.path) ?? [];

  const later = (run: () => void, delay: number) => {
    if (timer.current !== null) {
      clearTimeout(timer.current);
    }
    timer.current = setTimeout(run, delay);
  };
  const hide = () => {
    pending.current = null;
    later(() => {
      setAnchor(null);
      debug?.actions.endInspection();
    }, HIDE_DELAY_MS);
  };
  const keep = () => {
    if (timer.current !== null) {
      clearTimeout(timer.current);
      timer.current = null;
    }
  };
  const point = (event: MouseEvent<HTMLDivElement>) => {
    if (!inspectable || !(event.target instanceof HTMLElement)) {
      return;
    }
    const piece = event.target.closest<HTMLElement>('[data-from]');
    const target = piece === null ? null : hoverTarget(parsed.tree, text, Number(piece.dataset['from']));
    if (piece === null || target === null) {
      if (anchor !== null || pending.current !== null) {
        hide();
      }
      return;
    }
    if (target.expression === anchor?.expression) {
      keep();
      return;
    }
    if (target.expression === pending.current) {
      return;
    }
    pending.current = target.expression;
    const rect = piece.getBoundingClientRect();
    later(() => {
      pending.current = null;
      setAnchor({ expression: target.expression, left: rect.left, top: rect.top, bottom: rect.bottom });
      void debug?.actions.inspect(target.expression, target.name);
    }, HOVER_DELAY_MS);
  };
  const reveal = (path: string, line: number) => {
    if (path === source.path) {
      setRevealed({ line, count: (revealed?.count ?? 0) + 1 });
    } else {
      void debug?.actions.showSource(path);
    }
  };

  return (
    <>
      <div className="source-lines" role="list" onMouseMove={point} onMouseLeave={hide}>
        {parsed.lines.map((segments, i) => {
          const number = i + 1;
          const marked = number === source.line;
          const hasBreakpoint = breakpoints.includes(number);
          const shown = revealed?.line === number;
          return (
            <div
              key={number}
              role="listitem"
              className={`source-line${marked ? ' current' : ''}${shown ? ' revealed' : ''}`}
            >
              <button
                className={`source-gutter${hasBreakpoint ? ' breakpoint' : ''}`}
                title={t('debug.breakpoint', { line: number })}
                aria-label={t('debug.breakpoint', { line: number })}
                aria-pressed={hasBreakpoint}
                onClick={() => void debug?.actions.toggleBreakpoint(source.path, number)}
              >
                {number}
              </button>
              <code className="source-text">
                {segments.map((segment) => (
                  <span key={segment.from} className={segment.classes || undefined} data-from={segment.from}>
                    {segment.text}
                  </span>
                ))}
              </code>
              {marked && <ScrollTarget />}
              {shown && <ScrollTarget key={revealed.count} />}
            </div>
          );
        })}
      </div>
      {anchor !== null && (
        <InspectionCard anchor={anchor} state={state} onEnter={keep} onLeave={hide} onReveal={reveal} />
      )}
    </>
  );
}

/** The source panel. */
export function SourcePanel() {
  const t = useTranslate();
  const debug = useUiContext().debugger;
  const state = useDebugState();
  const height = useUi((ui) => ui.panels.sourceHeight);
  if (state === null || debug === null) {
    return null;
  }
  const { source } = state;
  const shown = source === null ? '' : shownPath(source.path, state.kernel);
  const style = panelStyle('--source-height', height);
  return (
    <section className="source-panel" aria-label={t('debug.source')} style={style}>
      <OpenFile key={shown} shown={shown} />
      {source === null && <div className="source-note">{t('debug.noSource')}</div>}
      {source !== null && source.text === null && <div className="source-note">{t('debug.sourceMissing')}</div>}
      {source !== null && source.text !== null && (
        // Each file gets new lines, so that its current line scrolls into view.
        <SourceText key={source.path} source={source} text={source.text} state={state} />
      )}
    </section>
  );
}
