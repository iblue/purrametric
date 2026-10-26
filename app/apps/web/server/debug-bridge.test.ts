import { mkdtemp, readFile, symlink, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

import {
  DECLARATION_COMMAND,
  type DebugProtocol,
  isEvent,
  isRequest,
  isResponse,
  TEXT_COMMAND,
} from '@purrametric/kernel-client';
import { describe, expect, it } from 'vitest';

import type { SourceBreakpoints } from '@purrametric/kernel-client/debug-bridge';

import {
  type BridgeOutputs,
  DapBridge,
  DapReader,
  frame,
  saveBreakpoints,
  savedBreakpoints,
  servedSource,
} from './debug-bridge';

/** Records what the bridge sends. */
class Recorder implements BridgeOutputs {
  readonly debugger: DebugProtocol.ProtocolMessage[] = [];
  readonly pages: [string, DebugProtocol.ProtocolMessage][] = [];
  readonly everyone: DebugProtocol.ProtocolMessage[] = [];
  readonly output: string[] = [];
  readonly exits: (number | null)[] = [];
  readonly saved: (readonly SourceBreakpoints[])[] = [];

  toDebugger(message: DebugProtocol.ProtocolMessage): void {
    this.debugger.push(message);
  }

  toPage(page: string, message: DebugProtocol.ProtocolMessage): void {
    this.pages.push([page, message]);
  }

  toPages(message: DebugProtocol.ProtocolMessage): void {
    this.everyone.push(message);
  }

  programOutput(text: string): void {
    this.output.push(text);
  }

  programExited(code: number | null): void {
    this.exits.push(code);
  }

  breakpointsChanged(breakpoints: readonly SourceBreakpoints[]): void {
    this.saved.push(breakpoints);
  }
}

function request(seq: number, command: string, args: unknown = {}): DebugProtocol.Request {
  return { seq, type: 'request', command, arguments: args };
}

function response(requestSeq: number, command: string, body: unknown = {}): DebugProtocol.Response {
  return { seq: 0, type: 'response', request_seq: requestSeq, command, success: true, body };
}

/** The commands of the requests among messages. */
function commands(messages: readonly DebugProtocol.ProtocolMessage[]): string[] {
  return messages.filter(isRequest).map((m) => m.command);
}

/** The responses among the messages sent to pages, with the page. */
function responses(pages: readonly [string, DebugProtocol.ProtocolMessage][]): [string, DebugProtocol.Response][] {
  return pages.flatMap(([page, m]): [string, DebugProtocol.Response][] => (isResponse(m) ? [[page, m]] : []));
}

function event(name: string, body: unknown = {}): DebugProtocol.Event {
  return { seq: 0, type: 'event', event: name, body };
}

describe('DapReader', () => {
  it('splits a stream into messages, across chunks and several in one chunk', () => {
    const a = request(1, 'threads');
    const b = response(1, 'threads', { threads: [] });
    const bytes = Buffer.concat([frame(a), frame(b)]);
    const reader = new DapReader();
    expect(reader.push(bytes.subarray(0, 10))).toEqual([]);
    expect(reader.push(bytes.subarray(10, frame(a).length + 3))).toEqual([a]);
    expect(reader.push(bytes.subarray(frame(a).length + 3))).toEqual([b]);
  });

  it('counts the length in bytes, not characters', () => {
    const message = event('output', { output: 'Größe ±1' });
    expect(new DapReader().push(frame(message))).toEqual([message]);
  });
});

/** The kernel's directory the bridges of the tests serve. */
const KERNEL = '/k';

describe('DapBridge', () => {
  const program = { program: '/bin/pm-server', args: ['--port', '7001'], cwd: '/kernel' };

  it('launches the program and lets it run once gdb is initialized', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    bridge.start(program);
    expect(commands(out.debugger)).toEqual(['initialize', 'launch']);
    expect(out.debugger[1]).toMatchObject({ arguments: { program: '/bin/pm-server', args: ['--port', '7001'] } });
    bridge.fromDebugger(event('initialized'));
    expect(commands(out.debugger)[2]).toBe('configurationDone');
    // The bridge's own responses go to no page.
    bridge.fromDebugger(response(1, 'initialize'));
    expect(out.pages).toEqual([]);
  });

  it('gives requests of pages its own numbers towards gdb and theirs back', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    bridge.fromPage('a', request(7, 'threads'));
    bridge.fromPage('b', request(7, 'stackTrace', { threadId: 1 }));
    expect(out.debugger.map((m) => m.seq)).toEqual([1, 2]);
    bridge.fromDebugger(response(2, 'stackTrace', { stackFrames: [] }));
    bridge.fromDebugger(response(1, 'threads', { threads: [] }));
    expect(out.pages).toEqual([
      ['b', response(7, 'stackTrace', { stackFrames: [] })],
      ['a', response(7, 'threads', { threads: [] })],
    ]);
  });

  it('passes events to every page and tells a page where the program stopped', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    bridge.fromDebugger(event('stopped', { reason: 'breakpoint', threadId: 4 }));
    expect(out.everyone).toHaveLength(1);
    bridge.fromPage('a', request(1, 'pmSession'));
    bridge.fromDebugger(event('continued', { threadId: 4 }));
    bridge.fromPage('a', request(2, 'pmSession'));
    bridge.fromDebugger(event('stopped', { reason: 'breakpoint', threadId: 4 }));
    // gdb sends no continued event for a step; the request itself lets the program run.
    bridge.fromPage('a', request(3, 'next', { threadId: 4 }));
    bridge.fromPage('a', request(4, 'pmSession'));
    expect(responses(out.pages).map(([, m]) => m.body)).toEqual([
      { available: true, stoppedThread: 4, exited: false, breakpoints: [], kernel: KERNEL },
      { available: true, stoppedThread: null, exited: false, breakpoints: [], kernel: KERNEL },
      { available: true, stoppedThread: null, exited: false, breakpoints: [], kernel: KERNEL },
    ]);
    expect(commands(out.debugger)).toEqual(['next']);
  });

  it('keeps the lines gdb set per source and tells a page that opens later', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    const set = (seq: number, lines: number[]) =>
      bridge.fromPage(
        'a',
        request(seq, 'setBreakpoints', { source: { path: '/k/a.rs' }, breakpoints: lines.map((line) => ({ line })) }),
      );
    set(1, [30, 12]);
    bridge.fromDebugger(
      response(1, 'setBreakpoints', {
        breakpoints: [
          { verified: true, line: 30 },
          { verified: true, line: 13 },
        ],
      }),
    );
    bridge.fromPage('b', request(1, 'pmSession'));
    set(2, []);
    bridge.fromDebugger(response(2, 'setBreakpoints', { breakpoints: [], kernel: KERNEL }));
    bridge.fromPage('b', request(2, 'pmSession'));
    const sessions = responses(out.pages)
      .filter(([page]) => page === 'b')
      .map(([, m]) => m.body);
    expect(sessions).toEqual([
      {
        available: true,
        stoppedThread: null,
        exited: false,
        breakpoints: [{ path: '/k/a.rs', lines: [13, 30] }],
        kernel: KERNEL,
      },
      { available: true, stoppedThread: null, exited: false, breakpoints: [], kernel: KERNEL },
    ]);
  });

  it('sets the saved breakpoints before the program runs, and saves what gdb set', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL, [
      { path: '/k/a.rs', lines: [12] },
      { path: '/k/b.rs', lines: [] },
    ]);
    bridge.fromPage('a', request(1, 'pmSession'));
    expect(responses(out.pages)[0]?.[1].body).toMatchObject({ breakpoints: [{ path: '/k/a.rs', lines: [12] }] });
    bridge.start(program);
    bridge.fromDebugger(event('initialized'));
    expect(commands(out.debugger)).toEqual(['initialize', 'launch', 'setBreakpoints', 'configurationDone']);
    const set = out.debugger[2];
    expect(set).toMatchObject({ arguments: { source: { path: '/k/a.rs' }, breakpoints: [{ line: 12 }] } });
    // gdb moves the breakpoint to the next line with code, which the bridge keeps and saves.
    bridge.fromDebugger(response(set?.seq ?? 0, 'setBreakpoints', { breakpoints: [{ verified: true, line: 13 }] }));
    expect(out.saved).toEqual([[{ path: '/k/a.rs', lines: [13] }]]);
    expect(out.pages).toHaveLength(1);
  });

  it('saves the breakpoints a page sets', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    bridge.fromPage('a', request(1, 'setBreakpoints', { source: { path: '/k/a.rs' }, breakpoints: [{ line: 4 }] }));
    bridge.fromDebugger(response(1, 'setBreakpoints', { breakpoints: [{ verified: true, line: 4 }] }));
    expect(out.saved).toEqual([[{ path: '/k/a.rs', lines: [4] }]]);
  });

  it('keeps the run and stop of a function a pretty printer calls while listing variables from the pages', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    bridge.fromDebugger(event('stopped', { reason: 'breakpoint', threadId: 1 }));
    bridge.fromPage('a', request(1, 'variables', { variablesReference: 3 }));
    bridge.fromDebugger(event('continued', { threadId: 1, allThreadsContinued: true }));
    bridge.fromDebugger(event('stopped', { reason: 'function call', threadId: 1 }));
    bridge.fromDebugger(response(1, 'variables', { variables: [] }));
    expect(out.everyone.map((e) => (isEvent(e) ? e.event : ''))).toEqual(['stopped']);
  });

  it('keeps the run and stop of a function an evaluation calls from the pages, and no other events', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    bridge.fromDebugger(event('stopped', { reason: 'breakpoint', threadId: 1 }));
    bridge.fromPage('a', request(1, 'evaluate', { expression: 'pm_server::debug::pm_debug_len()' }));
    bridge.fromDebugger(event('continued', { threadId: 1, allThreadsContinued: true }));
    bridge.fromDebugger(event('stopped', { reason: 'function call', threadId: 1 }));
    bridge.fromDebugger(event('output', { output: 'printed during the call' }));
    bridge.fromDebugger(response(1, 'evaluate', { result: '164', variablesReference: 0 }));
    bridge.fromDebugger(event('continued', { threadId: 1 }));
    expect(out.everyone.map((e) => (isEvent(e) ? e.event : ''))).toEqual(['stopped', 'output', 'continued']);
    bridge.fromPage('a', request(2, 'pmSession'));
    expect(responses(out.pages).at(-1)?.[1].body).toMatchObject({ stoppedThread: null });
  });

  it('writes the output of the program to the terminal, not that of gdb, and reports its end with its exit code', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    bridge.fromDebugger(event('output', { category: 'console', output: 'Reading symbols\n' }));
    bridge.fromDebugger(event('output', { category: 'stdout', output: 'cannot listen on 127.0.0.1:7001\n' }));
    bridge.fromDebugger(event('exited', { exitCode: 1 }));
    expect(out.output).toEqual(['cannot listen on 127.0.0.1:7001\n']);
    expect(out.exits).toEqual([1]);
    expect(out.everyone).toHaveLength(3);
  });

  it('tells a page that opens later that the program ended', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, true, KERNEL);
    bridge.fromDebugger(event('exited', { exitCode: 1 }));
    bridge.fromPage('a', request(1, 'pmSession'));
    expect(responses(out.pages)[0]?.[1].body).toMatchObject({ exited: true, stoppedThread: null });
  });

  it('answers without a debugger that none runs, and refuses every other request', () => {
    const out = new Recorder();
    const bridge = new DapBridge(out, false, KERNEL);
    bridge.fromPage('a', request(1, 'pmSession'));
    bridge.fromPage('a', request(2, 'threads'));
    const [session, threads] = responses(out.pages).map(([, m]) => m);
    expect(session?.body).toEqual({
      available: false,
      stoppedThread: null,
      exited: false,
      breakpoints: [],
      kernel: KERNEL,
    });
    expect(threads).toMatchObject({ request_seq: 2, success: false });
    expect(out.debugger).toEqual([]);
  });
});

describe('the saved breakpoints', () => {
  it('come back as they were saved, in a directory created for them', async () => {
    const file = join(await mkdtemp(join(tmpdir(), 'pm-breakpoints-')), 'state', 'breakpoints.json');
    const breakpoints = [{ path: '/k/a.rs', lines: [3, 9] }];
    await saveBreakpoints(file, breakpoints);
    expect(await savedBreakpoints(file)).toEqual(breakpoints);
  });

  it('are none without a file, and none of a file that holds no breakpoints', async () => {
    const directory = await mkdtemp(join(tmpdir(), 'pm-breakpoints-'));
    expect(await savedBreakpoints(join(directory, 'none.json'))).toEqual([]);
    const broken = join(directory, 'broken.json');
    await writeFile(broken, '{"path": "/k/a.rs"');
    expect(await savedBreakpoints(broken)).toEqual([]);
    await writeFile(broken, '[{"path": "/k/a.rs", "lines": [1]}, {"path": 3}, {"path": "/k/b.rs", "lines": ["x"]}]');
    expect(await savedBreakpoints(broken)).toEqual([{ path: '/k/a.rs', lines: [1] }]);
  });
});

describe('servedSource', () => {
  it('serves the Rust files inside the kernel and nothing else', async () => {
    const root = await mkdtemp(join(tmpdir(), 'pm-bridge-'));
    const outside = await mkdtemp(join(tmpdir(), 'pm-outside-'));
    await writeFile(join(root, 'lib.rs'), 'fn main() {}');
    await writeFile(join(root, 'Cargo.toml'), '');
    await writeFile(join(outside, 'secret.rs'), '');
    await symlink(join(outside, 'secret.rs'), join(root, 'link.rs'));
    expect(await servedSource(root, 'lib.rs')).toBe(join(root, 'lib.rs'));
    expect(await servedSource(root, join(root, 'lib.rs'))).toBe(join(root, 'lib.rs'));
    expect(await servedSource(root, 'Cargo.toml')).toBeNull();
    expect(await servedSource(root, join(outside, 'secret.rs'))).toBeNull();
    expect(await servedSource(root, 'link.rs')).toBeNull();
    await expect(servedSource(root, 'missing.rs')).rejects.toThrow(/ENOENT/);
  });
});

describe('the gdb commands of the debug tools', () => {
  it('are defined under the names the pages run them by', async () => {
    const module = await readFile(join(import.meta.dirname, 'gdb-commands.py'), 'utf8');
    for (const name of [DECLARATION_COMMAND, TEXT_COMMAND]) {
      expect(module).toContain(`super().__init__("${name}", gdb.COMMAND_DATA)`);
    }
  });
});
