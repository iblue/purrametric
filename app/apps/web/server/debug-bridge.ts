// The debug bridge of the development server: it runs the native kernel's debug server under gdb's Debug Adapter
// Protocol (DAP) and carries DAP messages between gdb and every open page over Vite's WebSocket, and it serves the
// kernel's source files to the debug tools.
//
// gdb runs for as long as the development server does, also while no page is open; a page that opens asks the bridge
// whether a debugger runs and where the kernel stopped (`pmSession`). Requests of the pages get the bridge's own
// sequence numbers towards gdb and their own back; events go to every page.
//
// As without a debugger, the kernel's output goes to the terminal of the development server (gdb reports it as
// `output` events), and when the kernel ends, the development server ends with its exit code: a kernel that could not
// start (e.g. on a taken port) would otherwise leave pages that cannot reach it, and nothing in the terminal saying
// why.
//
// The breakpoints outlive a reload of a page (the bridge keeps them and tells every page that opens) and a restart of
// the development server (the bridge saves them to a file and sets them again before the kernel starts).
//
// gdb loads the kernel's own pretty printers with the program (the debug server embeds them; see its crate), which
// call the kernel to show a value, e.g. the text of a name. Such a call, as every function an evaluation calls, ends
// on a signal or after a time instead of leaving the program stopped inside it, so that a value read from memory not
// yet written cannot break the session.
//
// Rejected: a WebSocket server of its own next to Vite's, which needs a port and a dependency; a debug adapter in the
// browser, which cannot start gdb.
import { type ChildProcess, spawn } from 'node:child_process';
import { mkdir, readFile, realpath, writeFile } from 'node:fs/promises';
import { dirname, join, relative, resolve, sep } from 'node:path';

import {
  DAP_EVENT,
  isEvent,
  isProtocolMessage,
  isRequest,
  isResponse,
  SESSION_REQUEST,
  type SessionBody,
  type SourceBreakpoints,
  SOURCE_PARAMETER,
  SOURCE_PATH,
} from '@purrametric/kernel-client/debug-bridge';
import type { DebugProtocol } from '@purrametric/kernel-client';
import type { Plugin, ViteDevServer } from 'vite';

/** The extension of the files the bridge serves: the kernel's Rust sources, nothing else of the machine. */
const SOURCE_EXTENSION = '.rs';

/** The header that precedes every DAP message, with the length of its body in bytes. */
const LENGTH_HEADER = 'Content-Length: ';

/** The end of the header of a DAP message. */
const HEADER_END = '\r\n\r\n';

/**
 * The requests that let a stopped program run. gdb sends no `continued` event for them, as the protocol says, so the
 * bridge counts the program as running from the request on.
 */
const RESUMING = new Set(['continue', 'next', 'stepIn', 'stepOut']);

/**
 * The gdb commands of the debug tools, for what DAP does not report (where a variable is declared, bytes as text); see
 * `DECLARATION_COMMAND` and `TEXT_COMMAND` of the bridge's protocol.
 */
const GDB_COMMANDS = join(import.meta.dirname, 'gdb-commands.py');

/**
 * The requests in which gdb may call a function of the program: an evaluation (e.g. the drawing of a value), and the
 * variables, whose pretty printers call the kernel (e.g. for the text of a name).
 */
const CALLING = new Set(['evaluate', 'variables']);

/**
 * How long gdb lets a function it calls in the program run, in seconds, before it ends the call: the kernel's
 * functions for the debugger take microseconds, so this ends only a call that never ends, e.g. the text of a name read
 * from memory not yet written; long enough for drawing a large world.
 */
const CALL_TIMEOUT_SECONDS = 10;

/** The indentation of the file of saved breakpoints, in spaces: so that a developer can read and compare it. */
const SAVED_INDENT = 2;

/** HTTP status of a source the bridge does not serve. */
const STATUS_NOT_FOUND = 404;

/** Writes a DAP message with its header. */
export function frame(message: DebugProtocol.ProtocolMessage): Buffer {
  const body = Buffer.from(JSON.stringify(message), 'utf8');
  return Buffer.concat([Buffer.from(`${LENGTH_HEADER}${body.length}${HEADER_END}`, 'ascii'), body]);
}

/**
 * Splits the byte stream of a debug adapter into DAP messages. Invariant: `buffer` holds the bytes received after the
 * last complete message.
 */
export class DapReader {
  private buffer = Buffer.alloc(0);

  /**
   * Appends bytes and returns the messages they complete, in order.
   *
   * # Errors
   * Throws when a header has no length or a body is no DAP message: the adapter does not speak DAP.
   */
  push(chunk: Buffer): DebugProtocol.ProtocolMessage[] {
    this.buffer = Buffer.concat([this.buffer, chunk]);
    const messages: DebugProtocol.ProtocolMessage[] = [];
    for (;;) {
      const end = this.buffer.indexOf(HEADER_END);
      if (end < 0) {
        return messages;
      }
      const header = this.buffer.subarray(0, end).toString('ascii');
      const line = header.split('\r\n').find((l) => l.startsWith(LENGTH_HEADER));
      if (line === undefined) {
        throw new Error(`a DAP header without a length: ${header}`);
      }
      const length = Number(line.slice(LENGTH_HEADER.length));
      const start = end + HEADER_END.length;
      if (this.buffer.length < start + length) {
        return messages;
      }
      const parsed: unknown = JSON.parse(this.buffer.subarray(start, start + length).toString('utf8'));
      if (!isProtocolMessage(parsed)) {
        throw new Error('a DAP body that is no DAP message');
      }
      messages.push(parsed);
      this.buffer = this.buffer.subarray(start + length);
    }
  }
}

/** The reason gdb gives for the stop that ends a function the debugger called in the stopped program. */
const FUNCTION_CALL_REASON = 'function call';

/**
 * Where a request of a page came from, for a `setBreakpoints` the source it sets them in, and whether gdb may call a
 * function of the program in it (see [`CALLING`]).
 */
interface Origin {
  readonly page: string;
  readonly seq: number;
  readonly breakpointsOf: string | null;
  readonly calls: boolean;
}

/** The categories of `output` events that are the program's own output, not gdb's. */
const PROGRAM_OUTPUT = new Set(['stdout', 'stderr']);

/** What the bridge sends: to gdb, to one page, to every page, and to the terminal of the development server. */
export interface BridgeOutputs {
  toDebugger(message: DebugProtocol.ProtocolMessage): void;
  toPage(page: string, message: DebugProtocol.ProtocolMessage): void;
  toPages(message: DebugProtocol.ProtocolMessage): void;
  /** Text the program wrote. */
  programOutput(text: string): void;
  /** The program ended with this exit code (none if gdb gives none). */
  programExited(code: number | null): void;
  /** The breakpoints changed to these, to be saved for the next start. */
  breakpointsChanged(breakpoints: readonly SourceBreakpoints[]): void;
}

/** What gdb runs: the program with its arguments in a directory. */
export interface DebugProgram {
  readonly program: string;
  readonly args: readonly string[];
  readonly cwd: string;
}

/**
 * The routing of DAP messages between gdb and the pages, without processes or sockets.
 *
 * Invariants: `routes` holds every request of a page sent to gdb and not yet answered, under the bridge's sequence
 * number; `stoppedThread` is the thread of the last `stopped` event unless a `continued`, `exited` or `terminated`
 * event or a request of [`RESUMING`] came after it; `exited` is set by an `exited` or `terminated` event; `breakpoints`
 * holds per source the lines of the last successful `setBreakpoints` (the saved ones until gdb set them), sources
 * without lines left out; `calling` counts the requests of [`CALLING`] sent and not answered.
 *
 * A request that calls a function of the program (as the drawing of a value, or a pretty printer, does) lets the
 * program run for the call: gdb reports `continued`, then `stopped` with the reason [`FUNCTION_CALL_REASON`]. The
 * program is back where it stood, so the bridge passes neither on while such a request runs; a page would take them
 * for a new stop.
 */
export class DapBridge {
  private seq = 0;
  private readonly routes = new Map<number, Origin>();
  private readonly own = new Map<number, (response: DebugProtocol.Response) => void>();
  private stoppedThread: number | null = null;
  private exited = false;
  private readonly breakpoints = new Map<string, readonly number[]>();
  private calling = 0;
  private readonly outputs: BridgeOutputs;
  private readonly available: boolean;
  private readonly kernel: string;

  /**
   * Creates the bridge; `available` says whether gdb runs at all, `kernel` is the kernel's directory, `saved` the
   * breakpoints saved at the last start, which the bridge sets before the program runs.
   *
   * # Preconditions
   * `kernel` is absolute.
   */
  constructor(outputs: BridgeOutputs, available: boolean, kernel: string, saved: readonly SourceBreakpoints[] = []) {
    this.outputs = outputs;
    this.available = available;
    this.kernel = kernel;
    for (const { path, lines } of saved) {
      if (lines.length > 0) {
        this.breakpoints.set(path, lines);
      }
    }
  }

  /**
   * Starts the program under gdb: initialize, launch, and once gdb reports `initialized`, the saved breakpoints and
   * configurationDone, so that the program runs, already with the breakpoints. Further ones come from the pages.
   */
  start(program: DebugProgram): void {
    // Types and memory references of variables: the debug tools draw a variable by its type at its address.
    this.ownRequest('initialize', {
      adapterID: 'gdb',
      clientID: 'purrametric',
      linesStartAt1: true,
      columnsStartAt1: true,
      supportsVariableType: true,
      supportsMemoryReferences: true,
    });
    this.ownRequest('launch', { program: program.program, args: program.args, cwd: program.cwd });
  }

  /** Handles a message of a page: the bridge's own request it answers, any other request it passes to gdb. */
  fromPage(page: string, message: DebugProtocol.ProtocolMessage): void {
    if (!isRequest(message)) {
      return;
    }
    const request = message;
    if (request.command === SESSION_REQUEST) {
      const body: SessionBody = {
        available: this.available,
        stoppedThread: this.stoppedThread,
        exited: this.exited,
        breakpoints: this.breakpointList(),
        kernel: this.kernel,
      };
      this.outputs.toPage(page, response(request.seq, request.command, true, body));
      return;
    }
    if (!this.available) {
      this.outputs.toPage(page, response(request.seq, request.command, false, undefined, 'no debugger runs'));
      return;
    }
    if (RESUMING.has(request.command)) {
      this.stoppedThread = null;
    }
    this.seq += 1;
    const calls = CALLING.has(request.command);
    if (calls) {
      this.calling += 1;
    }
    this.routes.set(this.seq, { page, seq: request.seq, breakpointsOf: breakpointSource(request), calls });
    this.outputs.toDebugger({ ...request, seq: this.seq });
  }

  /** Handles a message of gdb: a response goes to the page that asked, an event to every page. */
  fromDebugger(message: DebugProtocol.ProtocolMessage): void {
    if (isResponse(message)) {
      const answer = message;
      const callback = this.own.get(answer.request_seq);
      if (callback !== undefined) {
        this.own.delete(answer.request_seq);
        callback(answer);
        return;
      }
      const origin = this.routes.get(answer.request_seq);
      if (origin !== undefined) {
        this.routes.delete(answer.request_seq);
        if (origin.calls) {
          this.calling -= 1;
        }
        if (origin.breakpointsOf !== null && answer.success) {
          this.recordBreakpoints(origin.breakpointsOf, answer);
        }
        const forPage: DebugProtocol.Response = { ...answer, request_seq: origin.seq };
        this.outputs.toPage(origin.page, forPage);
      }
    } else if (isEvent(message) && !this.ofFunctionCall(message)) {
      this.track(message);
      this.outputs.toPages(message);
    }
  }

  /** Whether an event belongs to a function a request calls: see the class. */
  private ofFunctionCall(event: DebugProtocol.Event): boolean {
    if (this.calling === 0) {
      return false;
    }
    if (event.event === 'continued') {
      return true;
    }
    // The body of a stopped event, as the protocol defines it.
    const body: DebugProtocol.StoppedEvent['body'] | undefined = event.event === 'stopped' ? event.body : undefined;
    return body?.reason === FUNCTION_CALL_REASON;
  }

  /** The breakpoints as the bridge reports and saves them. */
  private breakpointList(): SourceBreakpoints[] {
    return [...this.breakpoints].map(([path, lines]) => ({ path, lines }));
  }

  /** Keeps the lines gdb set in a source, and has them saved. */
  private recordBreakpoints(source: string, answer: DebugProtocol.Response): void {
    // The body of a successful response to setBreakpoints, as the protocol defines it.
    const body: DebugProtocol.SetBreakpointsResponse['body'] = answer.body;
    const lines = body.breakpoints
      .map((b) => b.line)
      .filter((line): line is number => line !== undefined)
      .toSorted((a, b) => a - b);
    if (lines.length === 0) {
      this.breakpoints.delete(source);
    } else {
      this.breakpoints.set(source, lines);
    }
    this.outputs.breakpointsChanged(this.breakpointList());
  }

  /** Follows whether the program is stopped, and finishes the start once gdb is initialized. */
  private track(event: DebugProtocol.Event): void {
    switch (event.event) {
      case 'initialized':
        for (const { path, lines } of this.breakpointList()) {
          this.ownRequest('setBreakpoints', { source: { path }, breakpoints: lines.map((line) => ({ line })) }, (a) =>
            this.recordBreakpoints(path, a),
          );
        }
        this.ownRequest('configurationDone', {});
        break;
      case 'stopped': {
        // The body of a stopped event, as the protocol defines it.
        const body: DebugProtocol.StoppedEvent['body'] = event.body;
        this.stoppedThread = body.threadId ?? null;
        break;
      }
      case 'continued':
        this.stoppedThread = null;
        break;
      case 'output': {
        // The body of an output event, as the protocol defines it.
        const body: DebugProtocol.OutputEvent['body'] = event.body;
        if (PROGRAM_OUTPUT.has(body.category ?? '')) {
          this.outputs.programOutput(body.output);
        }
        break;
      }
      case 'exited': {
        // The body of an exited event, as the protocol defines it.
        const body: DebugProtocol.ExitedEvent['body'] = event.body;
        this.stoppedThread = null;
        this.exited = true;
        this.outputs.programExited(body.exitCode);
        break;
      }
      case 'terminated':
        this.stoppedThread = null;
        this.exited = true;
        break;
      default:
        break;
    }
  }

  /**
   * Sends a request of the bridge itself, and hands a successful answer to `done`; a refusal is logged, as there is
   * no page to tell.
   */
  private ownRequest(command: string, args: unknown, done?: (answer: DebugProtocol.Response) => void): void {
    this.seq += 1;
    this.own.set(this.seq, (answer) => {
      if (!answer.success) {
        console.error(`debug bridge: ${command} failed: ${answer.message ?? ''}`);
        return;
      }
      done?.(answer);
    });
    const request: DebugProtocol.Request = { seq: this.seq, type: 'request', command, arguments: args };
    this.outputs.toDebugger(request);
  }
}

/** The source of a `setBreakpoints` request, or none for another request. */
function breakpointSource(request: DebugProtocol.Request): string | null {
  if (request.command !== 'setBreakpoints') {
    return null;
  }
  // The arguments of setBreakpoints, as the protocol defines them.
  const args: DebugProtocol.SetBreakpointsArguments = request.arguments;
  return args.source.path ?? null;
}

/** A response of the bridge. */
function response(
  requestSeq: number,
  command: string,
  success: boolean,
  body?: unknown,
  message?: string,
): DebugProtocol.Response {
  return {
    seq: 0,
    type: 'response',
    request_seq: requestSeq,
    command,
    success,
    ...(body === undefined ? {} : { body }),
    ...(message === undefined ? {} : { message }),
  };
}

/**
 * The file a source request names, if the bridge serves it: a Rust file inside `root`, after resolving links, so that
 * no path leads out of the kernel.
 *
 * # Errors
 * Rejects when the file does not exist.
 */
export async function servedSource(root: string, path: string): Promise<string | null> {
  const real = await realpath(resolve(root, path));
  const inside = relative(await realpath(root), real);
  if (inside.startsWith('..') || inside.startsWith(sep) || !real.endsWith(SOURCE_EXTENSION)) {
    return null;
  }
  return real;
}

/** What the plugin needs: the program gdb runs, or none, and where the kernel's sources lie. */
export interface DebugBridgeOptions {
  /** The program under gdb, or none when the development server runs without a debugger. */
  readonly program: DebugProgram | null;
  /** The directory of the kernel, the root of the sources the bridge serves. */
  readonly kernel: string;
  /** The directory of gdb's Rust pretty printers (`lib/rustlib/etc` of the toolchain), or none. */
  readonly prettyPrinters: string | null;
  /** The file the breakpoints are saved in, for the next start. */
  readonly breakpoints: string;
}

/**
 * The breakpoints saved in a file, none if there is no file or it holds no breakpoints (e.g. written by another
 * version), so that a broken file costs the breakpoints, not the start.
 */
export async function savedBreakpoints(file: string): Promise<SourceBreakpoints[]> {
  let content: unknown;
  try {
    content = JSON.parse(await readFile(file, 'utf8'));
  } catch {
    return [];
  }
  if (!Array.isArray(content)) {
    return [];
  }
  return content.filter(
    (entry: unknown): entry is SourceBreakpoints =>
      typeof entry === 'object' &&
      entry !== null &&
      'path' in entry &&
      typeof entry.path === 'string' &&
      'lines' in entry &&
      Array.isArray(entry.lines) &&
      entry.lines.every((line: unknown) => typeof line === 'number'),
  );
}

/** Saves the breakpoints to a file, creating its directory. */
export async function saveBreakpoints(file: string, breakpoints: readonly SourceBreakpoints[]): Promise<void> {
  await mkdir(dirname(file), { recursive: true });
  await writeFile(file, `${JSON.stringify(breakpoints, null, SAVED_INDENT)}\n`);
}

/**
 * Starts gdb as a debug adapter for `program`, with the commands of the debug tools, the standard library's pretty
 * printers and the kernel's own, which the program embeds.
 */
function startGdb(program: string, prettyPrinters: string | null): ChildProcess {
  const loadPrinters =
    prettyPrinters === null
      ? []
      : ['-iex', `add-auto-load-safe-path ${prettyPrinters}`, '-iex', `dir ${prettyPrinters}`];
  const kernelPrinters = ['-iex', `add-auto-load-safe-path ${program}`];
  const always = [
    // Breakpoints set while the kernel runs take effect at once, not only after its next stop.
    '-iex',
    'set breakpoint always-inserted on',
    // A function gdb calls in the program ends on a signal or after the timeout, back where the program stood.
    '-iex',
    'set unwind-on-signal on',
    '-iex',
    'set unwind-on-timeout on',
    '-iex',
    `set direct-call-timeout ${CALL_TIMEOUT_SECONDS}`,
  ];
  const commands = ['-iex', `source ${GDB_COMMANDS}`];
  return spawn('gdb', ['-q', '-i=dap', ...always, ...loadPrinters, ...kernelPrinters, ...commands], {
    stdio: ['pipe', 'pipe', 'inherit'],
  });
}

/**
 * The plugin of the development server. Without a program it still answers the pages, that no debugger runs, and serves
 * no process.
 *
 * # Preconditions
 * Used only by the development server (`apply: 'serve'`).
 */
export function debugBridge(options: DebugBridgeOptions): Plugin {
  return {
    name: 'purrametric-debug-bridge',
    apply: 'serve',
    async configureServer(server: ViteDevServer) {
      const gdb = options.program === null ? null : startGdb(options.program.program, options.prettyPrinters);
      const saved = await savedBreakpoints(options.breakpoints);
      // One save after the other, so that the file ends with the last breakpoints, not with a save that took longer.
      let saving = Promise.resolve();
      const pages = new Map<string, { send(event: string, payload: unknown): void }>();
      let nextPage = 0;
      const bridge = new DapBridge(
        {
          toDebugger: (message) => gdb?.stdin?.write(frame(message)),
          toPage: (page, message) => pages.get(page)?.send(DAP_EVENT, message),
          toPages: (message) => server.ws.send(DAP_EVENT, message),
          programOutput: (text) => process.stderr.write(text),
          programExited: (code) => {
            server.config.logger.error(
              `The kernel under gdb ended with exit code ${code ?? 'unknown'}; its output above says why. ` +
                'Ending the development server.',
            );
            void server.close().then(() => process.exit(code === null || code === 0 ? 1 : code));
          },
          breakpointsChanged: (breakpoints) => {
            saving = saving
              .then(() => saveBreakpoints(options.breakpoints, breakpoints))
              .catch((error: unknown) =>
                server.config.logger.error(
                  `The breakpoints cannot be saved to ${options.breakpoints}: ${String(error)}`,
                ),
              );
          },
        },
        gdb !== null,
        options.kernel,
        saved,
      );
      if (gdb !== null && options.program !== null) {
        const reader = new DapReader();
        gdb.stdout?.on('data', (chunk: Buffer) => {
          for (const message of reader.push(chunk)) {
            bridge.fromDebugger(message);
          }
        });
        bridge.start(options.program);
        // gdb takes a polite signal for an interruption of its program and goes on, and a gdb that outlives the
        // development server keeps the kernel's port; killing it ends the kernel too, which it traces.
        const end = () => gdb.kill('SIGKILL');
        server.httpServer?.on('close', end);
        process.once('exit', end);
      }
      server.ws.on(DAP_EVENT, (data: DebugProtocol.ProtocolMessage, client) => {
        let page = [...pages].find(([, known]) => known === client)?.[0];
        if (page === undefined) {
          nextPage += 1;
          page = String(nextPage);
          pages.set(page, client);
        }
        bridge.fromPage(page, data);
      });
      server.middlewares.use(SOURCE_PATH, (request, reply) => {
        const path = new URL(request.url ?? '', 'http://localhost').searchParams.get(SOURCE_PARAMETER) ?? '';
        servedSource(options.kernel, path)
          .then(async (file) => {
            if (file === null) {
              throw new Error(`not a source of the kernel: ${path}`);
            }
            reply.setHeader('Content-Type', 'text/plain; charset=utf-8');
            reply.end(await readFile(file, 'utf8'));
          })
          .catch(() => {
            reply.statusCode = STATUS_NOT_FOUND;
            reply.end();
          });
      });
    },
  };
}
