// The state of the debugger of the native kernel and its flows: whether gdb runs the kernel and where it stopped, the
// stack of the stopped thread, the variables of the chosen frame (loaded as they are opened), the breakpoints, the
// source file shown, the variable inspected in the source, the variables shown as text, and the variables drawn in the
// 3D view. Every request to gdb goes through an action here; the
// debug tools of the UI only read the state.
import {
  type BytesText,
  bytesTextIn,
  type DapClient,
  DapError,
  type Declaration,
  DECLARATION_COMMAND,
  declarationIn,
  type DebugProtocol,
  SESSION_REQUEST,
  type SourceBreakpoints,
  TEXT_COMMAND,
} from '@purrametric/kernel-client';
import type { DebugValue, Revived } from '@purrametric/protocol';
import { createStore, type StoreApi } from 'zustand/vanilla';

import { addressIn, decodeDrawing, drawingCall } from './debug-drawing';

/**
 * Where the debugger stands: `connecting` until the bridge answered, `unavailable` without gdb (the development server
 * runs without `--debug`, or a production build), `running`, `stopped` in a thread, `exited` when the kernel ended.
 */
export type DebugStatus = 'connecting' | 'unavailable' | 'running' | 'stopped' | 'exited';

/** The source file shown, with the line to mark, if any. */
export interface ShownSource {
  /** The file, as gdb names it. */
  readonly path: string;
  /** Its content, or none while it loads or if the bridge does not serve it. */
  readonly text: string | null;
  /** The line of the chosen frame in this file, starting at 1, or none. */
  readonly line: number | null;
}

/** A variable drawn in the 3D view, drawn anew at every stop and for every frame chosen. */
export interface DrawnVariable {
  /** The expression that names it in the chosen frame, e.g. `curve`. */
  readonly expression: string;
  /** Its type, as the debugger names it. */
  readonly type: string;
  /** What the kernel drew for it in the chosen frame, or none if it could not be drawn there. */
  readonly value: Revived<DebugValue> | null;
  /** Why it could not be drawn in the chosen frame, for developers, or none. */
  readonly error: string | null;
}

/** A variable of the chosen frame under the pointer in the source, as the debugger evaluated it. */
export interface Inspection {
  /** The expression that names it in the chosen frame, e.g. `body` or `self.curve`. */
  readonly expression: string;
  /** Its value, as the debugger writes it. */
  readonly value: string;
  /** Its type, as the debugger names it, or none if it names none. */
  readonly type: string | null;
  /** The variables reference of its members, 0 if it has none. */
  readonly reference: number;
  /** Where it is declared, or none for a member or where the debugger knows no declaration. */
  readonly declaration: Declaration | null;
}

/**
 * A variable shown as text, read anew at every stop and for every frame chosen. Invariant: exactly one of `text` and
 * `error` is set once read; both are none while it is read.
 */
export interface TextView {
  /** The bytes as text, or none. */
  readonly text: BytesText | null;
  /** Why it could not be read in the chosen frame, for developers, or none. */
  readonly error: string | null;
}

/** The state of the debugger. */
export interface DebuggerState {
  readonly status: DebugStatus;
  /** The kernel's directory, absolute, once the bridge answered: relative paths of sources are relative to it. */
  readonly kernel: string | null;
  /** The thread that stopped, while stopped. */
  readonly thread: number | null;
  /** The stack of the stopped thread, innermost first. */
  readonly frames: readonly DebugProtocol.StackFrame[];
  /** The chosen frame, while stopped. */
  readonly frame: number | null;
  /** The scopes of the chosen frame (arguments, locals, registers). */
  readonly scopes: readonly DebugProtocol.Scope[];
  /** The children of the variables and scopes loaded so far, by their variables reference. */
  readonly children: ReadonlyMap<number, readonly DebugProtocol.Variable[]>;
  /** The lines with a breakpoint, by source path. */
  readonly breakpoints: ReadonlyMap<string, readonly number[]>;
  readonly source: ShownSource | null;
  /** The last refusal of gdb, for developers, or none. */
  readonly error: string | null;
  /** The variables drawn in the 3D view, in the order they were chosen. */
  readonly drawn: readonly DrawnVariable[];
  /** The variable inspected in the source, while stopped, or none. */
  readonly inspection: Inspection | null;
  /** The variables shown as text, by their expression in the chosen frame. */
  readonly texts: ReadonlyMap<string, TextView>;
}

/** The flows of the debugger. Each request that gdb refuses leaves its message in `error`. */
export interface DebuggerActions {
  /** Asks the bridge whether gdb runs and where it stopped, and follows its events from then on. */
  start(): Promise<void>;
  continue(): Promise<void>;
  pause(): Promise<void>;
  /** Runs the stopped thread to the next line of the chosen frame. */
  stepOver(): Promise<void>;
  /** Runs the stopped thread into the function called on its line. */
  stepInto(): Promise<void>;
  /** Runs the stopped thread until the chosen frame returns. */
  stepOut(): Promise<void>;
  /** Chooses a frame of the stack: shows its source and loads its scopes. */
  selectFrame(frame: number): Promise<void>;
  /** Loads the children of a variable or scope, unless loaded. */
  loadChildren(reference: number): Promise<void>;
  /** Sets a breakpoint on a line of a source, or removes the one there. */
  toggleBreakpoint(path: string, line: number): Promise<void>;
  /** Shows a source file, e.g. to set breakpoints before the kernel stops; a relative path is relative to the kernel. */
  showSource(path: string): Promise<void>;
  /**
   * Draws a variable of the chosen frame in the 3D view, or stops drawing it if it is drawn. Only a variable whose type
   * a function of the debug server draws (see `drawingCall`) can be drawn.
   */
  toggleDrawing(expression: string, type: string): Promise<void>;
  /**
   * Inspects a variable of the chosen frame: its value, type and members, and, given its `name` (a variable, not a
   * member), where it is declared. An expression the debugger cannot evaluate leaves no inspection; the debugger calls
   * no function of the kernel for it. A later inspection or [`endInspection`] replaces one still loading.
   */
  inspect(expression: string, name: string | null): Promise<void>;
  /** Ends the inspection. */
  endInspection(): void;
  /**
   * Shows a variable of the chosen frame that holds bytes (see `holdsBytes`) as text, or stops showing it if it is
   * shown.
   */
  toggleText(expression: string): Promise<void>;
}

/** The debugger. */
export interface Debugger {
  readonly store: StoreApi<DebuggerState>;
  readonly actions: DebuggerActions;
}

/** What the debugger needs from its environment. */
export interface DebuggerDependencies {
  readonly client: DapClient;
  /** Loads a source file of the kernel by the path gdb names it with. */
  readonly loadSource: (path: string) => Promise<string>;
}

/**
 * Whether a scope opens, with its variables loaded, when the kernel stops: the cheap ones except the registers, which
 * gdb reports as cheap but which bury the variables of the code under dozens of numbers.
 */
export function opensAtStop(scope: DebugProtocol.Scope): boolean {
  return !scope.expensive && scope.presentationHint !== 'registers';
}

/**
 * The thread a pause names: gdb numbers the threads of the program from 1, the main thread first. In all-stop mode a
 * pause stops every thread whichever it names, and gdb refuses to list the threads while the program runs, so the
 * pause cannot ask which ones there are.
 */
export const MAIN_THREAD = 1;

/** How many frames of the stack are loaded: deeper than the kernel's call chains, from the server's loop down. */
export const STACK_DEPTH = 64;

const INITIAL_STATE: DebuggerState = {
  status: 'connecting',
  kernel: null,
  thread: null,
  frames: [],
  frame: null,
  scopes: [],
  children: new Map(),
  breakpoints: new Map(),
  source: null,
  error: null,
  drawn: [],
  inspection: null,
  texts: new Map(),
};

/** The state while the kernel runs: nothing of a stop. */
const RUNNING: Pick<DebuggerState, 'thread' | 'frames' | 'frame' | 'scopes' | 'children' | 'inspection'> = {
  thread: null,
  frames: [],
  frame: null,
  scopes: [],
  children: new Map(),
  inspection: null,
};

/**
 * Creates the debugger on a client of the bridge.
 *
 * # Preconditions
 * The client is used by nothing else.
 */
export function createDebugger(dependencies: DebuggerDependencies): Debugger {
  const { client, loadSource } = dependencies;
  const store = createStore<DebuggerState>()(() => INITIAL_STATE);
  /** Counts the stops, so that answers about an earlier stop do not land in the state of a later one. */
  let stop = 0;
  /** The running or finished start, so that starting twice (e.g. by a component mounted twice) follows events once. */
  let starting: Promise<void> | null = null;
  /** Counts the inspections, so that the answer to an earlier one does not replace a later one, or its end. */
  let inspections = 0;

  /** Runs a request; a refusal of gdb goes into `error` instead of the caller. */
  const guarded = async (run: () => Promise<void>): Promise<void> => {
    try {
      await run();
    } catch (error) {
      if (!(error instanceof DapError)) {
        throw error;
      }
      store.setState({ error: error.detail });
    }
  };

  const showSource = async (path: string, line: number | null): Promise<void> => {
    const shown = store.getState().source;
    if (shown?.path === path && shown.text !== null) {
      store.setState({ source: { ...shown, line } });
      return;
    }
    store.setState({ source: { path, text: null, line } });
    let text: string | null;
    try {
      text = await loadSource(path);
    } catch {
      text = null;
    }
    const current = store.getState().source;
    if (current?.path === path) {
      store.setState({ source: { ...current, text } });
    }
  };

  const loadChildren = (reference: number): Promise<void> =>
    guarded(async () => {
      if (store.getState().children.has(reference)) {
        return;
      }
      const at = stop;
      const { variables } = await client.request('variables', { variablesReference: reference });
      if (at !== stop) {
        return;
      }
      const children = new Map(store.getState().children);
      children.set(reference, variables);
      store.setState({ children });
    });

  /**
   * Draws a variable in a frame: the debugger evaluates the drawing call, which returns the address of the envelope,
   * then the length, and reads the envelope from memory. A refusal or a failed read becomes the entry's error.
   */
  const draw = async (variable: DrawnVariable, frame: number): Promise<DrawnVariable> => {
    const call = drawingCall(variable.type, variable.expression);
    if (call === null) {
      return { ...variable, value: null, error: `no function draws ${variable.type}` };
    }
    try {
      const drawn = await client.request('evaluate', { expression: call.draw, frameId: frame, context: 'watch' });
      const address = drawn.memoryReference ?? addressIn(drawn.result);
      if (address === null) {
        return { ...variable, value: null, error: drawn.result };
      }
      const length = await client.request('evaluate', { expression: call.length, frameId: frame, context: 'watch' });
      const memory = await client.request('readMemory', { memoryReference: address, count: Number(length.result) });
      if (memory?.data === undefined) {
        return { ...variable, value: null, error: `the memory at ${address} cannot be read` };
      }
      const [value] = decodeDrawing(memory.data).values;
      return { ...variable, value: value ?? null, error: null };
    } catch (error) {
      if (!(error instanceof DapError)) {
        throw error;
      }
      return { ...variable, value: null, error: error.detail };
    }
  };

  /** Reads a variable as text in a frame; a refusal becomes the view's error. */
  const readText = async (expression: string, frame: number): Promise<TextView> => {
    try {
      const { result } = await client.request('evaluate', {
        expression: `${TEXT_COMMAND} ${expression}`,
        frameId: frame,
        context: 'repl',
      });
      const text = bytesTextIn(result);
      return text === null ? { text: null, error: result } : { text, error: null };
    } catch (error) {
      if (!(error instanceof DapError)) {
        throw error;
      }
      return { text: null, error: error.detail };
    }
  };

  /** Reads every variable shown as text anew in a frame. */
  const reread = async (frame: number): Promise<void> => {
    const at = stop;
    const expressions = [...store.getState().texts.keys()];
    const views = await Promise.all(expressions.map(async (e) => [e, await readText(e, frame)] as const));
    if (at === stop && store.getState().frame === frame) {
      store.setState({ texts: new Map(views) });
    }
  };

  /** Draws every drawn variable anew in a frame, in order. */
  const redraw = async (frame: number): Promise<void> => {
    const at = stop;
    const drawn: DrawnVariable[] = [];
    for (const variable of store.getState().drawn) {
      // One after the other: every call of the debug server replaces the envelope of the call before.
      // oxlint-disable-next-line eslint/no-await-in-loop
      drawn.push(await draw(variable, frame));
    }
    if (at === stop && store.getState().frame === frame) {
      store.setState({ drawn });
    }
  };

  const selectFrame = (frame: number): Promise<void> =>
    guarded(async () => {
      const chosen = store.getState().frames.find((f) => f.id === frame);
      if (chosen === undefined) {
        return;
      }
      const at = stop;
      store.setState({ frame, scopes: [], children: new Map(), inspection: null });
      const path = chosen.source?.path;
      const source = path === undefined ? Promise.resolve() : showSource(path, chosen.line);
      const { scopes } = await client.request('scopes', { frameId: frame });
      if (at !== stop) {
        return;
      }
      store.setState({ scopes });
      await Promise.all([source, ...scopes.filter(opensAtStop).map((s) => loadChildren(s.variablesReference))]);
      await Promise.all([redraw(frame), reread(frame)]);
    });

  const stopped = (thread: number): Promise<void> =>
    guarded(async () => {
      stop += 1;
      const at = stop;
      store.setState({ status: 'stopped', ...RUNNING, thread, error: null });
      const { stackFrames } = await client.request('stackTrace', { threadId: thread, levels: STACK_DEPTH });
      if (at !== stop) {
        return;
      }
      store.setState({ frames: stackFrames });
      const first = stackFrames.find((f) => f.source?.path !== undefined) ?? stackFrames[0];
      if (first !== undefined) {
        await selectFrame(first.id);
      }
    });

  const running = (): void => {
    stop += 1;
    store.setState({ status: 'running', ...RUNNING });
  };

  const onEvent = (event: DebugProtocol.Event): void => {
    switch (event.event) {
      case 'stopped': {
        // The body of a stopped event, as the protocol defines it.
        const body: DebugProtocol.StoppedEvent['body'] = event.body;
        if (body.threadId !== undefined) {
          void stopped(body.threadId);
        }
        break;
      }
      case 'continued':
        running();
        break;
      case 'exited':
      case 'terminated':
        stop += 1;
        store.setState({ status: 'exited', ...RUNNING });
        break;
      default:
        break;
    }
  };

  /**
   * Lets the stopped thread run with a request (continue or a step); while running it does nothing. The kernel counts as
   * running from the request on: gdb sends no `continued` event for a request that lets it run, as the protocol says.
   * A refusal leaves the thread stopped where it was, so its stop is loaded again.
   */
  const resume = (run: (thread: number) => Promise<unknown>): Promise<void> => {
    const { thread } = store.getState();
    if (thread === null) {
      return Promise.resolve();
    }
    running();
    return run(thread).then(
      () => undefined,
      (error: unknown) => {
        if (!(error instanceof DapError)) {
          throw error;
        }
        return stopped(thread).then(() => store.setState({ error: error.detail }));
      },
    );
  };

  const actions: DebuggerActions = {
    start() {
      starting ??= (async () => {
        client.onEvent(onEvent);
        await guarded(async () => {
          const session = await client.request(SESSION_REQUEST, {});
          store.setState({ breakpoints: breakpointMap(session.breakpoints), kernel: session.kernel });
          if (!session.available) {
            store.setState({ status: 'unavailable' });
          } else if (session.exited) {
            store.setState({ status: 'exited' });
          } else if (session.stoppedThread === null) {
            store.setState({ status: 'running' });
          } else {
            await stopped(session.stoppedThread);
          }
        });
      })();
      return starting;
    },
    continue: () => resume((threadId) => client.request('continue', { threadId })),
    pause: () =>
      guarded(async () => {
        if (store.getState().status === 'running') {
          await client.request('pause', { threadId: MAIN_THREAD });
        }
      }),
    stepOver: () => resume((threadId) => client.request('next', { threadId })),
    stepInto: () => resume((threadId) => client.request('stepIn', { threadId })),
    stepOut: () => resume((threadId) => client.request('stepOut', { threadId })),
    selectFrame,
    loadChildren,
    toggleBreakpoint: (path, line) =>
      guarded(async () => {
        const lines = store.getState().breakpoints.get(path) ?? [];
        const wanted = lines.includes(line) ? lines.filter((l) => l !== line) : [...lines, line];
        const { breakpoints } = await client.request('setBreakpoints', {
          source: { path },
          breakpoints: wanted.map((l) => ({ line: l })),
        });
        const set = breakpoints.map((b) => b.line).filter((l): l is number => l !== undefined);
        const next = new Map(store.getState().breakpoints);
        if (set.length === 0) {
          next.delete(path);
        } else {
          next.set(
            path,
            set.toSorted((a, b) => a - b),
          );
        }
        store.setState({ breakpoints: next });
      }),
    toggleDrawing: async (expression, type) => {
      const { drawn, frame } = store.getState();
      if (drawn.some((d) => d.expression === expression)) {
        store.setState({ drawn: drawn.filter((d) => d.expression !== expression) });
        return;
      }
      const added: DrawnVariable = { expression, type, value: null, error: null };
      const at = stop;
      const entry = frame === null ? added : await draw(added, frame);
      if (at === stop) {
        store.setState({ drawn: [...store.getState().drawn, entry] });
      }
    },
    inspect: (expression, name) =>
      guarded(async () => {
        inspections += 1;
        const inspection = inspections;
        const { frame } = store.getState();
        if (frame === null) {
          return;
        }
        const at = stop;
        const current = () => at === stop && inspection === inspections && store.getState().frame === frame;
        let evaluated: DebugProtocol.EvaluateResponse['body'];
        try {
          evaluated = await client.request('evaluate', { expression, frameId: frame, context: 'hover' });
        } catch (error) {
          if (!(error instanceof DapError)) {
            throw error;
          }
          // An expression the frame does not know, e.g. a name of another function in the same file.
          if (current()) {
            store.setState({ inspection: null });
          }
          return;
        }
        const declaration =
          name === null
            ? null
            : declarationIn(
                (
                  await client.request('evaluate', {
                    expression: `${DECLARATION_COMMAND} ${name}`,
                    frameId: frame,
                    context: 'repl',
                  })
                ).result,
              );
        if (current()) {
          store.setState({
            inspection: {
              expression,
              value: evaluated.result,
              type: evaluated.type ?? null,
              reference: evaluated.variablesReference,
              declaration,
            },
          });
        }
      }),
    endInspection: () => {
      inspections += 1;
      store.setState({ inspection: null });
    },
    toggleText: async (expression) => {
      const { texts, frame } = store.getState();
      const next = new Map(texts);
      if (texts.has(expression)) {
        next.delete(expression);
        store.setState({ texts: next });
        return;
      }
      next.set(expression, { text: null, error: null });
      store.setState({ texts: next });
      if (frame === null) {
        return;
      }
      const at = stop;
      const view = await readText(expression, frame);
      const shown = store.getState().texts;
      if (at === stop && shown.has(expression)) {
        store.setState({ texts: new Map(shown).set(expression, view) });
      }
    },
    showSource: (given) => {
      const { source, frames, frame, kernel } = store.getState();
      const path = given.startsWith('/') || kernel === null ? given : `${kernel}/${given}`;
      const framePath = frames.find((f) => f.id === frame);
      const line = framePath?.source?.path === path ? framePath.line : null;
      return source?.path === path ? Promise.resolve() : showSource(path, line);
    },
  };
  return { store, actions };
}

/**
 * What the 3D view shows of the drawn variables: one value per variable, in their order, so that the colour the view
 * gives a value by its index is the colour of the variable; a variable not drawn in the chosen frame is a value without
 * shapes that says why.
 */
export function drawnValues(drawn: readonly DrawnVariable[]): readonly Revived<DebugValue>[] {
  return drawn.map((d) => d.value ?? { description: d.error ?? d.expression, shapes: [] });
}

/** The breakpoints of the bridge by path. */
function breakpointMap(sources: readonly SourceBreakpoints[]): ReadonlyMap<string, readonly number[]> {
  return new Map(sources.map((s) => [s.path, s.lines]));
}
