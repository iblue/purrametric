import { DapClient, DebugServerError, isRecord } from '@purrametric/kernel-client';
import {
  base64,
  type DebugHandler,
  Refusal,
  ScriptedDebugBridge as FakeBridge,
} from '@purrametric/kernel-client/testing';
import { encodeEnvelope } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { createDebugger, type Debugger, drawnValues, isOpen, memberPath, opensAtStop, STACK_DEPTH } from './debugger';

/** The lines of the breakpoints of a setBreakpoints request. */
function lines(breakpoints: unknown): number[] {
  return Array.isArray(breakpoints)
    ? breakpoints.map((b: unknown) => (isRecord(b) && typeof b['line'] === 'number' ? b['line'] : 0))
    : [];
}

/**
 * Lets every queued answer arrive: the bridge answers in microtasks, and the queue of microtasks, also those queued
 * meanwhile, runs empty before the next task.
 */
async function settle(): Promise<void> {
  await new Promise((resolve) => setTimeout(resolve, 0));
}

const SOURCE = '/kernel/crates/api/src/session.rs';

/** gdb stopped in a two-frame stack with an argument scope and an expensive register scope. */
function stoppedHandlers(session: Record<string, unknown>): Record<string, DebugHandler | string> {
  return {
    pmSession: () => session,
    stackTrace: () => ({
      stackFrames: [
        { id: 10, name: 'pm_api::session::Session::handle', line: 187, column: 0, source: { path: SOURCE } },
        { id: 11, name: 'pm_server::respond', line: 125, column: 0, source: { path: '/kernel/main.rs' } },
      ],
    }),
    scopes: (args) => ({
      scopes: [
        { name: 'Arguments', variablesReference: args['frameId'] === 10 ? 1 : 5, expensive: false },
        { name: 'Registers', variablesReference: 2, expensive: true },
        // gdb reports its registers as cheap; they stay closed all the same.
        { name: 'Registers', variablesReference: 3, expensive: false, presentationHint: 'registers' },
      ],
    }),
    variables: (args) => ({
      variables: [{ name: `v${String(args['variablesReference'])}`, value: '1', variablesReference: 0 }],
    }),
    next: () => ({}),
    threads: () => ({ threads: [{ id: 1, name: 'pm-server' }] }),
    pause: () => ({}),
  };
}

/** A debugger on `bridge` whose server serves every source, or fails on each with `failure`; it records the paths. */
function debuggerOn(bridge: FakeBridge, sources: string[] = [], failure: Error | null = null): Debugger {
  return createDebugger({
    client: new DapClient(bridge),
    loadSource: (path) => {
      sources.push(path);
      return failure === null ? Promise.resolve(`// ${path}`) : Promise.reject(failure);
    },
  });
}

/** A bridge stopped in `handle` whose gdb evaluates `body` (and its member `len`) and runs the commands of the tools. */
function inspectingBridge(): FakeBridge {
  return new FakeBridge({
    ...stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
    evaluate: (args) => {
      const expression = String(args['expression']);
      if (args['context'] === 'repl') {
        if (expression === 'pm-declaration body') {
          return { result: `{"path": "${SOURCE}", "line": 121}\n`, variablesReference: 0 };
        }
        if (expression === 'pm-text body') {
          return { result: '{"text": "hallo", "truncated": false}\n', variablesReference: 0 };
        }
        return new Refusal(`${expression} holds no bytes`);
      }
      if (expression === 'body') {
        return { result: 'Vec(size=5)', type: 'alloc::vec::Vec<u8, alloc::alloc::Global>', variablesReference: 4 };
      }
      if (expression === 'body.len') {
        return { result: '5', type: 'usize', variablesReference: 0 };
      }
      return new Refusal(`No symbol '${expression}' in current context`);
    },
  });
}

describe('createDebugger', () => {
  it('reports a kernel that ended before the page opened', async () => {
    const debug = debuggerOn(
      new FakeBridge({
        pmSession: () => ({ available: true, stoppedThread: null, exited: true, breakpoints: [], kernel: '/kernel' }),
      }),
    );
    await debug.actions.start();
    expect(debug.store.getState().status).toBe('exited');
  });

  it('reports no debugger when the bridge has none', async () => {
    const debug = debuggerOn(
      new FakeBridge({
        pmSession: () => ({ available: false, stoppedThread: null, exited: false, breakpoints: [], kernel: '/kernel' }),
      }),
    );
    await debug.actions.start();
    expect(debug.store.getState().status).toBe('unavailable');
  });

  it('on a stop loads the stack, chooses the innermost frame with a source, shows it and loads its cheap scopes', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({ available: true, stoppedThread: null, exited: false, breakpoints: [], kernel: '/kernel' }),
    );
    const sources: string[] = [];
    const debug = debuggerOn(bridge, sources);
    await debug.actions.start();
    expect(debug.store.getState().status).toBe('running');
    bridge.emit('stopped', { reason: 'breakpoint', threadId: 1 });
    await settle();
    const state = debug.store.getState();
    expect(state.status).toBe('stopped');
    expect(state.thread).toBe(1);
    expect(state.frames.map((f) => f.id)).toEqual([10, 11]);
    expect(state.frame).toBe(10);
    expect(state.source).toEqual({ path: SOURCE, text: `// ${SOURCE}`, line: 187 });
    expect(state.scopes.map((s) => s.name)).toEqual(['Arguments', 'Registers', 'Registers']);
    expect([...state.children.keys()]).toEqual([1]);
    expect(bridge.requests.find((r) => r.command === 'stackTrace')?.arguments).toEqual({
      threadId: 1,
      levels: STACK_DEPTH,
    });
    expect(sources).toEqual([SOURCE]);
  });

  it('starts stopped when a page opens on a stopped kernel, and takes over the breakpoints of the bridge', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({
        available: true,
        stoppedThread: 1,
        exited: false,
        breakpoints: [{ path: SOURCE, lines: [187] }],
        kernel: '/kernel',
      }),
    );
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    expect(debug.store.getState().status).toBe('stopped');
    expect(debug.store.getState().breakpoints.get(SOURCE)).toEqual([187]);
  });

  it('chooses another frame: its source line and its scopes', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
    );
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.selectFrame(11);
    const state = debug.store.getState();
    expect(state.frame).toBe(11);
    expect(state.source?.line).toBe(125);
    expect([...state.children.keys()]).toEqual([5]);
  });

  it('shows a source by a path relative to the kernel, and starts once though asked twice', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({ available: true, stoppedThread: null, exited: false, breakpoints: [], kernel: '/kernel' }),
    );
    const sources: string[] = [];
    const debug = debuggerOn(bridge, sources);
    await Promise.all([debug.actions.start(), debug.actions.start()]);
    expect(bridge.commands()).toEqual(['pmSession']);
    await debug.actions.showSource('crates/api/src/session.rs');
    expect(debug.store.getState().source).toEqual({ path: SOURCE, text: `// ${SOURCE}`, line: null });
    expect(sources).toEqual([SOURCE]);
  });

  it('shows a source the server does not serve as missing, and lets any other failure of the loader go on', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
    );
    const missing = debuggerOn(bridge, [], new DebugServerError('HTTP 404: not found'));
    await missing.actions.showSource('/kernel/missing.rs');
    expect(missing.store.getState().source).toEqual({ path: '/kernel/missing.rs', text: null, line: null });
    const bug = new Error('a bug of the loader');
    const failing = debuggerOn(bridge, [], bug);
    await expect(failing.actions.showSource('/kernel/other.rs')).rejects.toBe(bug);
  });

  it('loads the children of a variable once', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
    );
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.loadChildren(2);
    await debug.actions.loadChildren(2);
    expect(debug.store.getState().children.get(2)?.[0]?.name).toBe('v2');
    expect(bridge.commands().filter((c) => c === 'variables')).toHaveLength(2);
  });

  it('steps the stopped thread, keeps its stop shown but not askable while it runs, and does not step then', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
    );
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.stepOver();
    expect(bridge.requests.at(-1)).toMatchObject({ command: 'next', arguments: { threadId: 1 } });
    // gdb sends no continued event for a step: the request itself lets the kernel run.
    const state = debug.store.getState();
    expect(state).toMatchObject({ status: 'running', thread: null, frame: 10 });
    expect(state.frames.map((f) => f.id)).toEqual([10, 11]);
    expect([...state.children.keys()]).toEqual([1]);
    const before = bridge.requests.length;
    await debug.actions.stepOver();
    await debug.actions.loadChildren(2);
    await debug.actions.selectFrame(11);
    expect(bridge.requests).toHaveLength(before);
  });

  it('replaces the stop shown only once the next stop is loaded, all at once', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
    );
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.stepOver();
    const shown: string[] = [];
    debug.store.subscribe((state) => {
      shown.push(
        `${state.status} ${String(state.frames.length)} ${String(state.scopes.length)} ${String(state.children.size)}`,
      );
    });
    bridge.emit('stopped', { reason: 'step', threadId: 1 });
    await settle();
    // Never a state with the stack but without its scopes, or with the scopes but without their variables.
    expect(shown.every((s) => s === 'running 2 3 1' || s === 'stopped 2 3 1')).toBe(true);
    expect(debug.store.getState().status).toBe('stopped');
  });

  it('keeps the variables the user opened, and the scopes they closed, at the next stop by their names', async () => {
    let stops = 0;
    // The references change from stop to stop, the names stay.
    const reference = (n: number) => n + 100 * stops;
    const bridge = new FakeBridge({
      ...stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
      stackTrace: () => {
        stops += 1;
        return { stackFrames: [{ id: 10, name: 'extrude', line: 168, column: 0, source: { path: SOURCE } }] };
      },
      scopes: () => ({
        scopes: [
          { name: 'Locals', variablesReference: reference(1), expensive: false },
          { name: 'Arguments', variablesReference: reference(2), expensive: false },
        ],
      }),
      variables: (args) => {
        const asked = Number(args['variablesReference']) % 100;
        const variables: Record<number, unknown[]> = {
          1: [{ name: 'p', value: 'Profile', variablesReference: reference(3) }],
          2: [{ name: 'world', value: 'World', variablesReference: reference(4) }],
          3: [{ name: 'edges', value: 'Vec(size=1)', variablesReference: reference(5) }],
          5: [{ name: '[0]', value: '7', variablesReference: 0 }],
        };
        return { variables: variables[asked] ?? [] };
      },
    });
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    const locals = { root: 'frame', names: ['Locals'] } as const;
    const p = memberPath(locals, 'p');
    const edges = memberPath(p, 'edges');
    const args = { root: 'frame', names: ['Arguments'] } as const;
    await debug.actions.toggleOpen(p, 103, false);
    await debug.actions.toggleOpen(edges, 105, false);
    await debug.actions.toggleOpen(args, 102, true);
    expect(isOpen(debug.store.getState().toggled, args, true)).toBe(false);
    bridge.emit('stopped', { reason: 'step', threadId: 1 });
    await settle();
    const state = debug.store.getState();
    expect([...state.children.keys()].toSorted((a, b) => a - b)).toEqual([201, 203, 205]);
    expect(isOpen(state.toggled, p, false)).toBe(true);
    expect(isOpen(state.toggled, memberPath(locals, 'q'), false)).toBe(false);
    // Closing again forgets the toggle.
    await debug.actions.toggleOpen(p, 203, false);
    expect(isOpen(debug.store.getState().toggled, p, false)).toBe(false);
  });

  it('pauses a running kernel in its main thread, without asking for the threads gdb does not list while it runs', async () => {
    const bridge = new FakeBridge(
      stoppedHandlers({ available: true, stoppedThread: null, exited: false, breakpoints: [], kernel: '/kernel' }),
    );
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await debug.actions.pause();
    expect(bridge.commands()).toEqual(['pmSession', 'pause']);
    expect(bridge.requests.at(-1)).toMatchObject({ command: 'pause', arguments: { threadId: 1 } });
  });

  it('sets and removes breakpoints on the lines gdb chose', async () => {
    const bridge = new FakeBridge({
      ...stoppedHandlers({ available: true, stoppedThread: null, exited: false, breakpoints: [], kernel: '/kernel' }),
      // gdb moves a breakpoint on a line without code to the next line with code.
      setBreakpoints: (args) => ({
        breakpoints: lines(args['breakpoints']).map((line) => ({ verified: true, line: line === 186 ? 187 : line })),
      }),
    });
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await debug.actions.toggleBreakpoint(SOURCE, 186);
    await debug.actions.toggleBreakpoint(SOURCE, 200);
    expect(debug.store.getState().breakpoints.get(SOURCE)).toEqual([187, 200]);
    await debug.actions.toggleBreakpoint(SOURCE, 187);
    await debug.actions.toggleBreakpoint(SOURCE, 200);
    expect(debug.store.getState().breakpoints.has(SOURCE)).toBe(false);
  });

  it('draws a variable by the call the debugger evaluates, and draws it anew at every stop', async () => {
    let drawings = 0;
    const evaluated: string[] = [];
    const bridge = new FakeBridge({
      ...stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
      evaluate: (args) => {
        const expression = String(args['expression']);
        evaluated.push(expression);
        if (expression.endsWith('pm_debug_len()')) {
          return { result: '64', variablesReference: 0 };
        }
        drawings += 1;
        return { result: '(*mut u8) 0x7ffff0001190', variablesReference: 0 };
      },
      readMemory: (args) => {
        expect(args).toEqual({ memoryReference: '0x7ffff0001190', count: 64 });
        const envelope = encodeEnvelope({ values: [{ description: `curve ${drawings}`, shapes: [], names: [] }] });
        return { address: '0x7ffff0001190', data: base64(envelope) };
      },
    });
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.toggleDrawing('curve', 'pm_geometry::curve::Curve');
    expect(evaluated).toEqual(['pm_server::debug::pm_debug_curve(&curve)', 'pm_server::debug::pm_debug_len()']);
    expect(debug.store.getState().drawn.map((d) => d.value?.description)).toEqual(['curve 1']);
    bridge.emit('stopped', { reason: 'step', threadId: 1 });
    await settle();
    expect(debug.store.getState().drawn.map((d) => d.value?.description)).toEqual(['curve 2']);
    await debug.actions.toggleDrawing('curve', 'pm_geometry::curve::Curve');
    expect(debug.store.getState().drawn).toEqual([]);
  });

  it('draws an ID in the world among the variables of the frame, and says when there is none', async () => {
    const evaluated: string[] = [];
    const withWorld = (world: boolean) =>
      new FakeBridge({
        ...stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
        variables: () => ({
          variables: [
            {
              name: 'sides',
              value: 'BTreeMap(size=1)',
              type: 'alloc::collections::btree::map::BTreeMap',
              variablesReference: 0,
            },
            ...(world
              ? [{ name: 'world', value: '…', type: '&mut pm_topology::world::World', variablesReference: 0 }]
              : []),
          ],
        }),
        evaluate: (args) => {
          const expression = String(args['expression']);
          evaluated.push(expression);
          return expression.endsWith('pm_debug_len()')
            ? { result: '64', variablesReference: 0 }
            : { result: '(*mut u8) 0x1000', variablesReference: 0 };
        },
        readMemory: () => {
          const envelope = encodeEnvelope({
            values: [{ description: 'EdgeId(16) Extrude 1 · Side', shapes: [], names: [] }],
          });
          return { address: '0x1000', data: base64(envelope) };
        },
      });
    const debug = debuggerOn(withWorld(true));
    await debug.actions.start();
    await settle();
    await debug.actions.toggleDrawing('EdgeId(16)', 'pm_topology::ids::EdgeId');
    expect(evaluated[0]).toBe('pm_server::debug::pm_debug_edge_id(16, world)');
    expect(debug.store.getState().drawn[0]?.value?.description).toBe('EdgeId(16) Extrude 1 · Side');
    const without = debuggerOn(withWorld(false));
    await without.actions.start();
    await settle();
    await without.actions.toggleDrawing('EdgeId(16)', 'pm_topology::ids::EdgeId');
    expect(without.store.getState().drawn[0]?.failure).toEqual({ kind: 'noWorld' });
  });

  it('keeps a variable it cannot draw in a frame with the reason', async () => {
    const bridge = new FakeBridge({
      ...stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
      evaluate: 'No symbol "curve" in current context.',
    });
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.toggleDrawing('curve', '&pm_geometry::curve::Curve');
    expect(debug.store.getState().drawn).toEqual([
      {
        expression: 'curve',
        type: '&pm_geometry::curve::Curve',
        value: null,
        failure: { kind: 'debugger', detail: 'No symbol "curve" in current context.' },
      },
    ]);
  });

  it('says which type no function draws, and which memory it cannot read', async () => {
    const bridge = new FakeBridge({
      ...stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
      evaluate: (args) =>
        String(args['expression']).endsWith('pm_debug_len()')
          ? { result: '64', variablesReference: 0 }
          : { result: '(*mut u8) 0x2000', variablesReference: 0 },
      readMemory: () => ({ address: '0x2000' }),
    });
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.toggleDrawing('count', 'usize');
    await debug.actions.toggleDrawing('curve', 'pm_geometry::curve::Curve');
    expect(debug.store.getState().drawn.map((d) => d.failure)).toEqual([
      { kind: 'noDrawingFunction', type: 'usize' },
      { kind: 'unreadableMemory', address: '0x2000' },
    ]);
  });

  it('inspects a variable of the chosen frame without calling the kernel, with where it is declared', async () => {
    const bridge = inspectingBridge();
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.inspect('body', 'body');
    expect(debug.store.getState().inspection).toEqual({
      expression: 'body',
      value: 'Vec(size=5)',
      type: 'alloc::vec::Vec<u8, alloc::alloc::Global>',
      reference: 4,
      declaration: { path: SOURCE, line: 121 },
    });
    const evaluations = bridge.requests.filter((r) => r.command === 'evaluate').map((r) => r.arguments);
    expect(evaluations).toEqual([
      { expression: 'body', frameId: 10, context: 'hover' },
      { expression: 'pm-declaration body', frameId: 10, context: 'repl' },
    ]);
  });

  it('inspects a member without asking for a declaration, and nothing the frame does not know', async () => {
    const bridge = inspectingBridge();
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.inspect('body.len', null);
    expect(debug.store.getState().inspection).toMatchObject({ expression: 'body.len', declaration: null });
    expect(bridge.requests.filter((r) => r.command === 'evaluate')).toHaveLength(1);
    await debug.actions.inspect('other', 'other');
    expect(debug.store.getState().inspection).toBeNull();
    // A name the frame does not know is no refusal worth showing.
    expect(debug.store.getState().error).toBeNull();
  });

  it('drops an inspection that ended or was replaced before the debugger answered, and ends it at the next run', async () => {
    const bridge = inspectingBridge();
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    const ended = debug.actions.inspect('body', 'body');
    debug.actions.endInspection();
    await ended;
    expect(debug.store.getState().inspection).toBeNull();
    const replaced = debug.actions.inspect('body', 'body');
    const later = debug.actions.inspect('body.len', null);
    await Promise.all([replaced, later]);
    expect(debug.store.getState().inspection?.expression).toBe('body.len');
    bridge.emit('continued', { threadId: 1 });
    expect(debug.store.getState().inspection).toBeNull();
  });

  it('shows bytes as text, reads them anew at every stop, and keeps why a variable holds no text', async () => {
    const bridge = inspectingBridge();
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    const shown = debug.actions.toggleText('body');
    expect(debug.store.getState().texts.get('body')).toEqual({ text: null, error: null });
    await shown;
    expect(debug.store.getState().texts.get('body')).toEqual({
      text: { text: 'hallo', truncated: false },
      error: null,
    });
    await debug.actions.toggleText('count');
    expect(debug.store.getState().texts.get('count')).toEqual({ text: null, error: 'pm-text count holds no bytes' });
    bridge.emit('stopped', { reason: 'step', threadId: 1 });
    await settle();
    const texts = bridge.requests.filter((r) => r.command === 'evaluate').map((r) => r.arguments);
    expect(texts.filter((a) => isRecord(a) && a['expression'] === 'pm-text body')).toHaveLength(2);
    expect([...debug.store.getState().texts.keys()]).toEqual(['body', 'count']);
    await debug.actions.toggleText('body');
    expect([...debug.store.getState().texts.keys()]).toEqual(['count']);
  });

  it('keeps the message of a refusal and ends the stop when the kernel exits', async () => {
    const bridge = new FakeBridge({
      ...stoppedHandlers({ available: true, stoppedThread: 1, exited: false, breakpoints: [], kernel: '/kernel' }),
      next: 'the program is not being run',
    });
    const debug = debuggerOn(bridge);
    await debug.actions.start();
    await settle();
    await debug.actions.stepOver();
    expect(debug.store.getState().error).toBe('the program is not being run');
    // A refused step leaves the kernel stopped where it was.
    expect(debug.store.getState()).toMatchObject({ status: 'stopped', thread: 1, frame: 10 });
    bridge.emit('exited', { exitCode: 0 });
    expect(debug.store.getState()).toMatchObject({ status: 'exited', frames: [] });
  });
});

describe('drawnValues', () => {
  const value = { description: 'curve 1', shapes: [], names: [] };

  it('gives one value per variable, in their order, and a variable not drawn as a value without shapes', () => {
    expect(
      drawnValues([
        { expression: 'curve', type: 'Curve', value, failure: null },
        { expression: 'count', type: 'usize', value: null, failure: { kind: 'noDrawingFunction', type: 'usize' } },
      ]),
    ).toEqual([value, { description: 'count', shapes: [], names: [] }]);
  });
});

describe('opensAtStop', () => {
  it('opens the cheap scopes except the registers', () => {
    const scope = { name: 'Locals', variablesReference: 1, expensive: false };
    expect(opensAtStop(scope)).toBe(true);
    expect(opensAtStop({ ...scope, expensive: true })).toBe(false);
    expect(opensAtStop({ ...scope, presentationHint: 'registers' })).toBe(false);
  });
});
