// @vitest-environment jsdom
// The values components take of the commands' context: a component renders again only when what it takes changes,
// and a command runs on the state of the moment it runs.
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { act, cleanup, render } from '@testing-library/react';
import type { ReactNode } from 'react';
import { afterEach, describe, expect, it } from 'vitest';
import { shallow } from 'zustand/vanilla/shallow';

import type { CommandContext } from '../commands/command';
import { UiProvider } from '../context';
import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { createUiStore } from '../ui-store';
import { answer, EnvironmentDouble } from './shell.fixture';
import { useCommandContext, useCommandValue, useCurrentCommandContext } from './use-commands';

afterEach(cleanup);

/** The application and the UI's state of a page, without a kernel answering yet. */
function page() {
  const app = createApp({
    transport: new ScriptedTransport(answer),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  const ui = createUiStore('en');
  const wrap = (children: ReactNode) => (
    <UiProvider
      app={app}
      ui={ui}
      createViewer={null}
      environment={new EnvironmentDouble()}
      debugger={null}
      partTests={null}
      bugReporter={null}
    >
      {children}
    </UiProvider>
  );
  return { app, ui, wrap };
}

/** A component that shows a value of the context and records every render with the value it rendered. */
function Probe<T>({
  derive,
  equal,
  renders,
}: {
  readonly derive: (context: CommandContext) => T;
  readonly equal: (a: T, b: T) => boolean;
  readonly renders: T[];
}) {
  renders.push(useCommandValue(derive, equal));
  return null;
}

/** A component that records every render, as one that takes the whole context does. */
function WholeContext({ renders }: { readonly renders: unknown[] }) {
  renders.push(useCommandContext().state);
  return null;
}

describe('useCommandValue', () => {
  it('renders again with the new value when a change of the state changes it', () => {
    const { ui, wrap } = page();
    const renders: boolean[] = [];
    render(wrap(<Probe derive={(context) => context.uiState.commandSearch} equal={Object.is} renders={renders} />));
    expect(renders).toEqual([false]);
    act(() => ui.setState({ commandSearch: true }));
    expect(renders).toEqual([false, true]);
  });

  it('renders nothing for a change of the state that leaves the value equal, where the whole context renders', () => {
    const { app, ui, wrap } = page();
    const values: boolean[] = [];
    const wholes: unknown[] = [];
    render(
      wrap(
        <>
          <Probe derive={(context) => context.uiState.commandSearch} equal={Object.is} renders={values} />
          <WholeContext renders={wholes} />
        </>,
      ),
    );
    act(() => ui.setState({ sketchTool: 'line' }));
    act(() => app.store.setState({ hover: 7 }));
    expect(values).toEqual([false]);
    expect(wholes).toHaveLength(3);
  });

  it('compares by the equality it is given, so that a new but equal value renders nothing', () => {
    const { app, wrap } = page();
    const renders: (readonly string[])[] = [];
    render(wrap(<Probe derive={(context) => [context.uiState.commandTab]} equal={shallow} renders={renders} />));
    act(() => app.store.setState({ hover: 7 }));
    expect(renders).toEqual([['features']]);
  });
});

describe('useCurrentCommandContext', () => {
  it('makes the context of the state at the call, by the same function across renders', () => {
    const { app, ui, wrap } = page();
    const made: (() => CommandContext)[] = [];
    function Maker() {
      made.push(useCurrentCommandContext());
      useCommandContext();
      return null;
    }
    render(wrap(<Maker />));
    act(() => app.store.setState({ hover: 7 }));
    act(() => ui.setState({ commandTab: 'sketch' }));
    expect(made.length).toBeGreaterThan(1);
    expect(new Set(made).size).toBe(1);
    const context = made[0]?.();
    expect(context?.state.hover).toBe(7);
    expect(context?.uiState.commandTab).toBe('sketch');
  });
});
