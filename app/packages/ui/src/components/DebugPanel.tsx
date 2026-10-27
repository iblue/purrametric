// The left column while the Debug tab is open: where the kernel stands under the debugger, its call stack, the
// variables of the chosen frame with their types (sequences of bytes also as text), and the variables drawn in the 3D
// view. While the kernel runs, the stop before stays, dimmed and inert, until the next one replaces it, so that the
// column keeps its place through a step. Names, values, types and paths come from gdb and are shown as they are: debug
// tools are for developers and show what the kernel or the debugger delivers raw; only their frame (titles, buttons,
// tooltips) comes from the i18n.
import {
  type DebugProtocol,
  type DebuggerState,
  type DrawFailure,
  drawingKey,
  holdsBytes,
  isOpen,
  memberExpression,
  memberPath,
  opensAtStop,
  type VariablePath,
} from '@purrametric/store';
import { debugCssColor } from '@purrametric/viewer/api';

import { useDebugState, useTranslate, useUiContext } from '../context';
import type { Translate } from '../i18n/i18n';
import { Icon } from '../icons';
import { Inspector } from './Inspector';
import { nameKeys } from './name-keys';

/** A path as shown: relative to the kernel's directory where it lies inside, else as gdb names it. */
export function shownPath(path: string, kernel: string | null): string {
  return kernel !== null && path.startsWith(`${kernel}/`) ? path.slice(kernel.length + 1) : path;
}

/** The line of status: where the kernel stands, and the last refusal of gdb. */
function Status({ state }: { readonly state: DebuggerState }) {
  const t = useTranslate();
  const text = {
    connecting: t('debug.connecting'),
    unavailable: t('debug.unavailable'),
    running: t('debug.running'),
    stopped: t('debug.stopped'),
    exited: t('debug.exited'),
  }[state.status];
  return (
    <div className="debug-status">
      <div className={`debug-state debug-${state.status}`}>{text}</div>
      {state.error !== null && <div className="debug-error">{state.error}</div>}
    </div>
  );
}

/** The call stack, innermost first; a click chooses a frame. */
function Stack({ state }: { readonly state: DebuggerState }) {
  const t = useTranslate();
  const debug = useUiContext().debugger;
  return (
    <section className="debug-section">
      <h3 className="debug-heading">{t('debug.stack')}</h3>
      <ol className="debug-frames">
        {state.frames.map((frame) => (
          <li key={frame.id}>
            <button
              className={`debug-frame${frame.id === state.frame ? ' active' : ''}`}
              onClick={() => void debug?.actions.selectFrame(frame.id)}
            >
              <span className="debug-frame-name">{frame.name}</span>
              {frame.source?.path !== undefined && (
                <span className="debug-frame-place">
                  {shownPath(frame.source.path, state.kernel)}:{frame.line}
                </span>
              )}
            </button>
          </li>
        ))}
      </ol>
    </section>
  );
}

/** The button that draws a variable in the 3D view, or stops drawing it. */
function DrawToggle({
  expression,
  type,
  state,
}: {
  readonly expression: string;
  readonly type: string;
  readonly state: DebuggerState;
}) {
  const t = useTranslate();
  const debug = useUiContext().debugger;
  const drawn = state.drawn.some((d) => d.expression === expression);
  const label = t(drawn ? 'debug.undraw' : 'debug.draw');
  return (
    <button
      className={`debug-draw${drawn ? ' active' : ''}`}
      aria-pressed={drawn}
      aria-label={label}
      title={label}
      onClick={() => void debug?.actions.toggleDrawing(expression, type)}
    >
      <Icon name="show" />
    </button>
  );
}

/** The button that shows a variable holding bytes as text, or stops showing it so. */
function TextToggle({ expression, state }: { readonly expression: string; readonly state: DebuggerState }) {
  const t = useTranslate();
  const debug = useUiContext().debugger;
  const shown = state.texts.has(expression);
  const label = t(shown ? 'debug.hideText' : 'debug.showText');
  return (
    <button
      className={`debug-draw${shown ? ' active' : ''}`}
      aria-pressed={shown}
      aria-label={label}
      title={label}
      onClick={() => void debug?.actions.toggleText(expression)}
    >
      <Icon name="text" />
    </button>
  );
}

/** A variable's bytes as text, below its row, or why they could not be read. */
function TextOfBytes({ expression, state }: { readonly expression: string; readonly state: DebuggerState }) {
  const t = useTranslate();
  const view = state.texts.get(expression);
  if (view === undefined) {
    return null;
  }
  if (view.error !== null) {
    return <div className="debug-error debug-text">{view.error}</div>;
  }
  return (
    <pre className="debug-text">
      {view.text === null ? t('debug.reading') : view.text.text}
      {view.text?.truncated === true && <span className="debug-text-cut">{t('debug.truncated')}</span>}
    </pre>
  );
}

/**
 * A scope or a variable with its members, opened on demand and open as long as its path leads to it (see
 * `DebuggerActions.toggleOpen`). `expression` names a variable in the chosen frame (its name for a variable of a
 * scope, the path of fields for a member, see `memberExpression`); a variable the debug server draws (see
 * `drawingKey`: one with an expression and a drawable type, or an ID, also without) gets the button that draws it.
 */
export function VariableNode({
  label,
  value,
  type,
  expression,
  reference,
  scope,
  path,
  openByDefault,
  state,
}: {
  readonly label: string;
  readonly value: string | null;
  readonly type: string | null;
  readonly expression: string | null;
  readonly reference: number;
  /** Whether the node is a scope, whose members are the variables of the frame. */
  readonly scope: boolean;
  readonly path: VariablePath;
  /** Whether it is open unless the user toggled it. */
  readonly openByDefault: boolean;
  readonly state: DebuggerState;
}) {
  const t = useTranslate();
  const debug = useUiContext().debugger;
  const open = isOpen(state.toggled, path, openByDefault);
  const children = state.children.get(reference);
  const childExpression = (child: DebugProtocol.Variable): string | null => {
    if (scope) {
      return child.name;
    }
    return expression === null || type === null ? null : memberExpression(expression, type, child.name);
  };
  const toggle = () => void debug?.actions.toggleOpen(path, reference, openByDefault);
  const keys = nameKeys(children?.map((c) => c.name) ?? []);
  const drawn = type === null ? null : drawingKey(type, expression, value);
  return (
    <li className="debug-variable">
      <div className="debug-variable-row" title={type === null ? undefined : `${type}\n${value ?? ''}`}>
        {reference > 0 ? (
          <button
            className={`debug-toggle${open ? ' open' : ''}`}
            aria-expanded={open}
            aria-label={t(open ? 'debug.collapse' : 'debug.expand')}
            onClick={toggle}
          >
            <Icon name="chevron" />
          </button>
        ) : (
          <span className="debug-toggle-space" />
        )}
        <span className="debug-variable-name">{label}</span>
        {type !== null && <span className="debug-variable-type">{type}</span>}
        {value !== null && <span className="debug-variable-value">{value}</span>}
        {expression !== null && type !== null && holdsBytes(type) && (
          <TextToggle expression={expression} state={state} />
        )}
        {drawn !== null && type !== null && <DrawToggle expression={drawn} type={type} state={state} />}
      </div>
      {expression !== null && <TextOfBytes expression={expression} state={state} />}
      {open && children !== undefined && (
        <ul className="debug-variables">
          {children.map((child: DebugProtocol.Variable, index) => (
            <VariableNode
              key={keys[index]}
              label={child.name}
              value={child.value}
              type={child.type ?? null}
              expression={childExpression(child)}
              reference={child.variablesReference}
              scope={false}
              path={memberPath(path, child.name)}
              openByDefault={false}
              state={state}
            />
          ))}
        </ul>
      )}
    </li>
  );
}

/** The variables of the chosen frame, by scope; the scopes loaded at the stop open. */
function Variables({ state }: { readonly state: DebuggerState }) {
  const t = useTranslate();
  const keys = nameKeys(state.scopes.map((s) => s.name));
  return (
    <section className="debug-section">
      <h3 className="debug-heading">{t('debug.variables')}</h3>
      {state.scopes.length === 0 ? (
        <div className="debug-empty">{t('debug.noVariables')}</div>
      ) : (
        <ul className="debug-variables">
          {state.scopes.map((scope, index) => (
            <VariableNode
              key={keys[index]}
              label={scope.name}
              value={null}
              type={null}
              expression={null}
              reference={scope.variablesReference}
              scope
              path={{ root: 'frame', names: [scope.name] }}
              openByDefault={opensAtStop(scope)}
              state={state}
            />
          ))}
        </ul>
      )}
    </section>
  );
}

/** Why a variable was not drawn: the frame's text from the i18n, or the debugger's own text raw. */
function drawFailureText(t: Translate, failure: DrawFailure): string {
  switch (failure.kind) {
    case 'noWorld':
      return t('debug.drawFailure.noWorld');
    case 'noDrawingFunction':
      return t('debug.drawFailure.noDrawingFunction', { type: failure.type });
    case 'unreadableMemory':
      return t('debug.drawFailure.unreadableMemory', { address: failure.address });
    case 'debugger':
      return failure.detail;
  }
}

/** The variables drawn in the 3D view, each with its colour there and what was drawn or why not. */
function Drawn({ state }: { readonly state: DebuggerState }) {
  const t = useTranslate();
  if (state.drawn.length === 0) {
    return null;
  }
  return (
    <section className="debug-section">
      <h3 className="debug-heading">{t('debug.drawn')}</h3>
      <ul className="debug-drawn">
        {state.drawn.map((d, index) => (
          <li key={d.expression} className="debug-drawn-row">
            <span className="debug-swatch" style={{ background: debugCssColor(index) }} />
            <span className="debug-variable-name">{d.expression}</span>
            <span className={d.failure === null ? 'debug-drawn-text' : 'debug-error'}>
              {d.failure === null ? d.value?.description : drawFailureText(t, d.failure)}
            </span>
            <DrawToggle expression={d.expression} type={d.type} state={state} />
          </li>
        ))}
      </ul>
    </section>
  );
}

/** The left column of the Debug tab. */
export function DebugPanel() {
  const state = useDebugState();
  if (state === null) {
    return null;
  }
  return (
    <div className="debug-panel">
      <div className="debug-title">
        <Icon name="debug" />
        <Status state={state} />
      </div>
      {state.frames.length > 0 && (
        <div
          className={state.status === 'stopped' ? 'debug-stop' : 'debug-stop debug-stale'}
          inert={state.status !== 'stopped'}
        >
          <Stack state={state} />
          <Variables state={state} />
          <Drawn state={state} />
        </div>
      )}
      <Inspector title="debug.inspector" hint="debug.inspectHint" />
    </div>
  );
}
