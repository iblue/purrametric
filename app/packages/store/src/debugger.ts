// The state of the debugger of the native kernel and its flows: whether gdb runs the kernel and where it stopped, the
// stack of the stopped thread, the variables of the chosen frame (loaded as they are opened, and opened again at the
// next stop), the breakpoints, the source file shown, the variable inspected in the source, the variables shown as
// text, and the variables drawn in the 3D view. Every request to gdb goes through an action here; the debug tools of
// the UI only read the state.
//
// A stop replaces the one before only once it is loaded (its stack, its scopes and the variables open in them), and
// the stop before stays in the state while the kernel runs, so that the tools keep their content (and their place in
// it) through a step instead of emptying and filling again.
import {
  type BytesText,
  bytesTextIn,
  type DapClient,
  DapError,
  type Declaration,
  DECLARATION_COMMAND,
  declarationIn,
  type DebugProtocol,
  DebugServerError,
  isRecord,
  SESSION_REQUEST,
  type SourceBreakpoints,
  TEXT_COMMAND,
} from '@purrametric/kernel-client';
import type { DebugValue, Revived } from '@purrametric/protocol';
import { createStore, type StoreApi } from 'zustand/vanilla';

import { addressIn, decodeDrawing, drawingCall, isIdType, type NamedVariable, worldAmong } from './debug-drawing';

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

/**
 * A variable drawn in the 3D view, drawn anew at every stop and for every frame chosen; an ID in the world among the
 * variables of the chosen frame (see `worldAmong`).
 */
export interface DrawnVariable {
  /** The expression that names it in the chosen frame, e.g. `curve`; for an ID the ID, e.g. `EdgeId(16)`. */
  readonly expression: string;
  /** Its type, as the debugger names it. */
  readonly type: string;
  /** What the kernel drew for it in the chosen frame, or none if it could not be drawn there. */
  readonly value: Revived<DebugValue> | null;
  /** Why it could not be drawn in the chosen frame, or none. */
  readonly failure: DrawFailure | null;
}

/** Why a variable could not be drawn in a frame. */
export type DrawFailure =
  /**
   * The variable is an ID, which is drawn with the World it indexes, and the frame has no World among its variables.
   */
  | { readonly kind: 'noWorld' }
  /** No drawing function of the kernel takes the variable's type. */
  | { readonly kind: 'noDrawingFunction'; readonly type: string }
  /** The debugger could not read the drawn envelope at the address the drawing call returned. */
  | { readonly kind: 'unreadableMemory'; readonly address: string }
  /** The debugger refused a request or answered with something else than an address; its own text, shown raw. */
  | { readonly kind: 'debugger'; readonly detail: string };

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

/**
 * A variable or scope by the names that lead to it, which stay the same from one stop to the next while its variables
 * reference does not: in the tree of the chosen frame from its scope (`frame`), or in the tree of the inspection from
 * its expression (`inspection`). Shadowed variables of the same name share a path.
 */
export interface VariablePath {
  readonly root: 'frame' | 'inspection';
  readonly names: readonly string[];
}

/** The path of a member of the variable or scope at `path`. */
export function memberPath(path: VariablePath, name: string): VariablePath {
  return { root: path.root, names: [...path.names, name] };
}

/** The key of a path in `DebuggerState.toggled`. */
function pathKey(path: VariablePath): string {
  return JSON.stringify([path.root, ...path.names]);
}

/**
 * Whether the variable or scope at `path` is open: `byDefault` (see `opensAtStop` for a scope, closed for a variable),
 * unless the user toggled it.
 */
export function isOpen(toggled: ReadonlySet<string>, path: VariablePath, byDefault: boolean): boolean {
  return byDefault !== toggled.has(pathKey(path));
}

/**
 * The state of the debugger.
 *
 * Invariant: `thread` is set exactly while stopped; `frames`, `frame`, `scopes` and `children` are those of the stop
 * shown, the current one while stopped and the last one while the kernel runs, and empty before the first stop and
 * after the kernel exited. Established by the flows of `createDebugger`.
 */
export interface DebuggerState {
  readonly status: DebugStatus;
  /** The kernel's directory, absolute, once the bridge answered: relative paths of sources are relative to it. */
  readonly kernel: string | null;
  /** The thread that stopped, while stopped. */
  readonly thread: number | null;
  /** The stack of the thread of the stop shown, innermost first. */
  readonly frames: readonly DebugProtocol.StackFrame[];
  /** The chosen frame of the stop shown. */
  readonly frame: number | null;
  /** The scopes of the chosen frame (arguments, locals, registers). */
  readonly scopes: readonly DebugProtocol.Scope[];
  /** The children of the variables and scopes loaded so far, by their variables reference. */
  readonly children: ReadonlyMap<number, readonly DebugProtocol.Variable[]>;
  /** The keys of the paths of the variables and scopes the user opened or closed, against their default. */
  readonly toggled: ReadonlySet<string>;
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
  /**
   * Opens or closes the variable or scope at `path` with the variables reference `reference` (see `isOpen` for
   * `byDefault`), and loads its children when it opens. It stays so at the next stops, as long as the names lead to it.
   */
  toggleOpen(path: VariablePath, reference: number, byDefault: boolean): Promise<void>;
  /** Sets a breakpoint on a line of a source, or removes the one there. */
  toggleBreakpoint(path: string, line: number): Promise<void>;
  /**
   * Shows a source file, e.g. to set breakpoints before the kernel stops; a relative path is relative to the kernel.
   */
  showSource(path: string): Promise<void>;
  /**
   * Draws a variable of the chosen frame in the 3D view, or stops drawing it if it is drawn. Only a variable whose type
   * a function of the debug server draws (see `drawingCall`) can be drawn; `expression` is its key (see
   * `drawingKey`), for an ID the ID.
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
  /**
   * Loads a source file of the kernel by the path gdb names it with (the development server's
   * `DebugServerClient.source`).
   *
   * # Errors
   * Rejects with a `DebugServerError` when the development server does not serve the file.
   */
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
  toggled: new Set(),
  breakpoints: new Map(),
  source: null,
  error: null,
  drawn: [],
  inspection: null,
  texts: new Map(),
};

/** The state without a stop to show: before the first stop and after the kernel exited. */
const NO_STOP: Pick<DebuggerState, 'thread' | 'frames' | 'frame' | 'scopes' | 'children' | 'inspection'> = {
  thread: null,
  frames: [],
  frame: null,
  scopes: [],
  children: new Map(),
  inspection: null,
};

/** A frame as the tools show it: its scopes and the children of the variables and scopes open in them. */
interface FrameView {
  readonly scopes: readonly DebugProtocol.Scope[];
  readonly children: ReadonlyMap<number, readonly DebugProtocol.Variable[]>;
}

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
    } catch (error) {
      // Only a file the server does not serve is shown as missing; anything else is a bug and goes on.
      if (!(error instanceof DebugServerError)) {
        throw error;
      }
      text = null;
    }
    const current = store.getState().source;
    if (current?.path === path) {
      store.setState({ source: { ...current, text } });
    }
  };

  /**
   * Loads a frame as the tools show it: its scopes, and the children of every scope and variable open in it, level by
   * level, so that the tree comes out whole.
   *
   * # Errors
   * Throws `DapError` when gdb refuses a request.
   */
  const loadFrame = async (frame: number): Promise<FrameView> => {
    const { toggled } = store.getState();
    const { scopes } = await client.request('scopes', { frameId: frame });
    const children = new Map<number, readonly DebugProtocol.Variable[]>();
    const open = async (reference: number, path: VariablePath): Promise<void> => {
      const { variables } = await client.request('variables', { variablesReference: reference });
      children.set(reference, variables);
      await Promise.all(
        variables
          .filter((v) => v.variablesReference > 0 && isOpen(toggled, memberPath(path, v.name), false))
          .map((v) => open(v.variablesReference, memberPath(path, v.name))),
      );
    };
    await Promise.all(
      scopes
        .map((scope) => ({ scope, path: { root: 'frame', names: [scope.name] } satisfies VariablePath }))
        .filter(({ scope, path }) => isOpen(toggled, path, opensAtStop(scope)))
        .map(({ scope, path }) => open(scope.variablesReference, path)),
    );
    return { scopes, children };
  };

  const loadChildren = (reference: number): Promise<void> =>
    guarded(async () => {
      const { children: loaded, thread } = store.getState();
      if (thread === null || loaded.has(reference)) {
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

  /** The first world among the variables of the scopes of the chosen frame, in which IDs are drawn, or none. */
  const frameWorld = (): NamedVariable | null => {
    const { scopes, children } = store.getState();
    const variables = scopes
      .flatMap((s) => children.get(s.variablesReference) ?? [])
      .flatMap((v) => (v.type === undefined ? [] : [{ expression: v.name, type: v.type }]));
    return worldAmong(variables);
  };

  /**
   * Draws a variable in a frame: the debugger evaluates the drawing call, which returns the address of the envelope,
   * then the length, and reads the envelope from memory. A refusal or a failed read becomes the entry's error.
   */
  const draw = async (variable: DrawnVariable, frame: number): Promise<DrawnVariable> => {
    const world = isIdType(variable.type) ? frameWorld() : null;
    if (isIdType(variable.type) && world === null) {
      return { ...variable, value: null, failure: { kind: 'noWorld' } };
    }
    const call = drawingCall(variable.type, variable.expression, world);
    if (call === null) {
      return { ...variable, value: null, failure: { kind: 'noDrawingFunction', type: variable.type } };
    }
    try {
      const drawn = await client.request('evaluate', { expression: call.draw, frameId: frame, context: 'watch' });
      const address = drawn.memoryReference ?? addressIn(drawn.result);
      if (address === null) {
        return { ...variable, value: null, failure: { kind: 'debugger', detail: drawn.result } };
      }
      const length = await client.request('evaluate', { expression: call.length, frameId: frame, context: 'watch' });
      const memory = await client.request('readMemory', { memoryReference: address, count: Number(length.result) });
      if (memory?.data === undefined) {
        return { ...variable, value: null, failure: { kind: 'unreadableMemory', address } };
      }
      const [value] = decodeDrawing(memory.data).values;
      return { ...variable, value: value ?? null, failure: null };
    } catch (error) {
      if (!(error instanceof DapError)) {
        throw error;
      }
      return { ...variable, value: null, failure: { kind: 'debugger', detail: error.detail } };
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

  /** Shows the source of a frame, and draws and reads the variables anew in it. */
  const followFrame = async (chosen: DebugProtocol.StackFrame): Promise<void> => {
    const path = chosen.source?.path;
    await (path === undefined ? Promise.resolve() : showSource(path, chosen.line));
    await Promise.all([redraw(chosen.id), reread(chosen.id)]);
  };

  const selectFrame = (frame: number): Promise<void> =>
    guarded(async () => {
      const chosen = store.getState().frames.find((f) => f.id === frame);
      if (chosen === undefined || store.getState().thread === null) {
        return;
      }
      const at = stop;
      const view = await loadFrame(frame);
      if (at !== stop) {
        return;
      }
      store.setState({ frame, ...view, inspection: null });
      await followFrame(chosen);
    });

  /**
   * Loads the stop of a thread and shows it in place of the stop before, all at once; a refusal of gdb shows the stop
   * without its stack, with the refusal.
   */
  const stopped = async (thread: number): Promise<void> => {
    stop += 1;
    const at = stop;
    try {
      const { stackFrames } = await client.request('stackTrace', { threadId: thread, levels: STACK_DEPTH });
      const first = stackFrames.find((f) => f.source?.path !== undefined) ?? stackFrames[0];
      const view: FrameView = first === undefined ? { scopes: [], children: new Map() } : await loadFrame(first.id);
      if (at !== stop) {
        return;
      }
      store.setState({
        status: 'stopped',
        thread,
        error: null,
        frames: stackFrames,
        frame: first?.id ?? null,
        ...view,
        inspection: null,
      });
      if (first !== undefined) {
        await guarded(() => followFrame(first));
      }
    } catch (error) {
      if (!(error instanceof DapError)) {
        throw error;
      }
      if (at === stop) {
        store.setState({ status: 'stopped', ...NO_STOP, thread, error: error.detail });
      }
    }
  };

  /** The kernel runs: the stop shown stays until the next one is loaded, without a thread to ask about it. */
  const running = (): void => {
    stop += 1;
    store.setState({ status: 'running', thread: null, inspection: null });
  };

  const onEvent = (event: DebugProtocol.Event): void => {
    switch (event.event) {
      case 'stopped': {
        // The body of an event is untyped in the protocol's types; the thread is read with a guard.
        const body: unknown = event.body;
        if (isRecord(body) && typeof body['threadId'] === 'number') {
          void stopped(body['threadId']);
        }
        break;
      }
      case 'continued':
        running();
        break;
      case 'exited':
      case 'terminated':
        stop += 1;
        store.setState({ status: 'exited', ...NO_STOP });
        break;
      default:
        break;
    }
  };

  /**
   * Lets the stopped thread run with a request (continue or a step); while running it does nothing. The kernel counts
   * as running from the request on: gdb sends no `continued` event for a request that lets it run, as the protocol
   * says. A refusal leaves the thread stopped where it was, so its stop is loaded again.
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
    toggleOpen: (path, reference, byDefault) => {
      const key = pathKey(path);
      const toggled = new Set(store.getState().toggled);
      if (!toggled.delete(key)) {
        toggled.add(key);
      }
      store.setState({ toggled });
      return isOpen(toggled, path, byDefault) ? loadChildren(reference) : Promise.resolve();
    },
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
      const { drawn, frame, thread } = store.getState();
      if (drawn.some((d) => d.expression === expression)) {
        store.setState({ drawn: drawn.filter((d) => d.expression !== expression) });
        return;
      }
      const added: DrawnVariable = { expression, type, value: null, failure: null };
      const at = stop;
      const entry = frame === null || thread === null ? added : await draw(added, frame);
      if (at === stop) {
        store.setState({ drawn: [...store.getState().drawn, entry] });
      }
    },
    inspect: (expression, name) =>
      guarded(async () => {
        inspections += 1;
        const inspection = inspections;
        const { frame, thread } = store.getState();
        if (frame === null || thread === null) {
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
      const { texts, frame, thread } = store.getState();
      const next = new Map(texts);
      if (texts.has(expression)) {
        next.delete(expression);
        store.setState({ texts: next });
        return;
      }
      next.set(expression, { text: null, error: null });
      store.setState({ texts: next });
      if (frame === null || thread === null) {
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
 * shapes, described by its expression (the Debug tab tells why it was not drawn).
 *
 * # Preconditions
 * None.
 */
export function drawnValues(drawn: readonly DrawnVariable[]): readonly Revived<DebugValue>[] {
  return drawn.map((d) => d.value ?? { description: d.expression, shapes: [], names: [] });
}

/** The breakpoints of the bridge by path. */
function breakpointMap(sources: readonly SourceBreakpoints[]): ReadonlyMap<string, readonly number[]> {
  return new Map(sources.map((s) => [s.path, s.lines]));
}
