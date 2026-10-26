// The left column while the Debug tab is open: where the kernel stands under the debugger, its call stack and the
// variables of the chosen frame. Names, values, types and paths come from gdb and are shown as they are; they are for
// developers (see the rules of the debug tools).
import { type DebugProtocol, type DebuggerState, opensAtStop } from '@purrametric/store';
import { useState } from 'react';

import { useDebugState, useTranslate, useUiContext } from '../context';
import { Icon } from '../icons';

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

/** A scope or a variable with its members, opened on demand. */
function VariableNode({
  label,
  value,
  type,
  reference,
  open: initiallyOpen,
  state,
}: {
  readonly label: string;
  readonly value: string | null;
  readonly type: string | null;
  readonly reference: number;
  readonly open: boolean;
  readonly state: DebuggerState;
}) {
  const t = useTranslate();
  const debug = useUiContext().debugger;
  const [open, setOpen] = useState(initiallyOpen);
  const children = state.children.get(reference);
  const toggle = () => {
    if (!open) {
      void debug?.actions.loadChildren(reference);
    }
    setOpen(!open);
  };
  return (
    <li className="debug-variable">
      <div className="debug-variable-row" title={type ?? undefined}>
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
        {value !== null && <span className="debug-variable-value">{value}</span>}
      </div>
      {open && children !== undefined && (
        <ul className="debug-variables">
          {children.map((child: DebugProtocol.Variable) => (
            <VariableNode
              key={`${child.name}:${child.variablesReference}`}
              label={child.name}
              value={child.value}
              type={child.type ?? null}
              reference={child.variablesReference}
              open={false}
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
  return (
    <section className="debug-section">
      <h3 className="debug-heading">{t('debug.variables')}</h3>
      {state.scopes.length === 0 ? (
        <div className="debug-empty">{t('debug.noVariables')}</div>
      ) : (
        <ul className="debug-variables">
          {state.scopes.map((scope) => (
            <VariableNode
              // A new frame brings new scopes with new references, and the tree of the frame before goes.
              key={`${state.frame ?? 0}:${scope.variablesReference}`}
              label={scope.name}
              value={null}
              type={null}
              reference={scope.variablesReference}
              open={opensAtStop(scope)}
              state={state}
            />
          ))}
        </ul>
      )}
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
      {state.status === 'stopped' && (
        <>
          <Stack state={state} />
          <Variables state={state} />
        </>
      )}
    </div>
  );
}
