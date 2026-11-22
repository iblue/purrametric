// Starts the native kernel's debug server (pm-server) and the web app's development server together, for debugging
// the UI against the native kernel: the pages of the address Vite prints talk to it (`VITE_KERNEL=http`; with
// `?kernel=worker` a page takes the kernel as WebAssembly instead). The kernel runs in the dev profile, so a debugger
// can attach to it. Ctrl+C ends both; if one of them ends, the other is ended too.
//
//   node scripts/dev-native.mjs [--kernel-port <port>] [--web-port <port>] [--fonts <directory>] [--debug]
//
// Without options both use their default ports (the kernel's 7001, which the web app's proxy expects by default, and
// Vite's own). The end-to-end tests pass other ports, so that they run next to a developer's servers.
//
// With `--fonts` the kernel takes the fonts of texts from that directory (TrueType files by their names); without it
// a text is refused, as its font is missing.
//
// With `--debug` the kernel is built without optimization (profile `debugging`) and the development server runs it
// under gdb, so that the Debug tab of the UI can stop and step it; gdb loads the Rust pretty printers of the toolchain.
import { execFileSync, spawn } from 'node:child_process';
import { join } from 'node:path';
import { parseArgs } from 'node:util';

const app = join(import.meta.dirname, '..');
const manifest = join(app, '..', 'kernel', 'Cargo.toml');
const kernel = join(app, '..', 'kernel');
const { values } = parseArgs({
  options: {
    'kernel-port': { type: 'string' },
    'web-port': { type: 'string' },
    fonts: { type: 'string' },
    debug: { type: 'boolean' },
  },
});

/** The cargo profile of the kernel under gdb, and the directory of its binaries under `target`. */
const DEBUG_PROFILE = 'debugging';

// Built first, so that the web app does not start against a kernel that is still compiling.
const profile = values.debug ? ['--profile', DEBUG_PROFILE] : [];
execFileSync('cargo', ['build', '--manifest-path', manifest, '-p', 'pm-server', ...profile], { stdio: 'inherit' });

const kernelArgs = [
  ...(values['kernel-port'] === undefined ? [] : ['--port', values['kernel-port']]),
  ...(values.fonts === undefined ? [] : ['--fonts', values.fonts]),
];
const webArgs = values['web-port'] === undefined ? [] : ['--', '--port', values['web-port'], '--strictPort'];
// The pages talk to the native kernel this script starts, unless their address asks for another.
const env = { ...process.env, VITE_KERNEL: 'http' };
if (values['kernel-port'] !== undefined) {
  env.PM_KERNEL_PORT = values['kernel-port'];
}
if (values.debug) {
  // The toolchain of the kernel (rust-toolchain.toml) ships the pretty printers matching its standard library.
  const sysroot = execFileSync('rustc', ['--print', 'sysroot'], { cwd: kernel, encoding: 'utf8' }).trim();
  env.PM_DEBUG_PROGRAM = join(kernel, 'target', DEBUG_PROFILE, 'pm-server');
  env.PM_RUST_PRINTERS = join(sysroot, 'lib', 'rustlib', 'etc');
}

const web = spawn('npm', ['run', 'dev', '--workspace', '@purrametric/web', ...webArgs], {
  stdio: 'inherit',
  cwd: app,
  env,
});
// Under --debug the development server runs the kernel under gdb itself.
const children = values.debug
  ? [web]
  : [
      spawn('cargo', ['run', '--manifest-path', manifest, '-p', 'pm-server', '--', ...kernelArgs], {
        stdio: 'inherit',
      }),
      web,
    ];

let ending = false;
/** Ends every child that still runs, then this process with `code`. */
function end(code) {
  if (ending) {
    return;
  }
  ending = true;
  for (const child of children) {
    if (child.exitCode === null) {
      child.kill('SIGTERM');
    }
  }
  process.exitCode = code;
}

for (const child of children) {
  child.on('exit', (code) => end(code ?? 1));
}
for (const signal of ['SIGINT', 'SIGTERM']) {
  process.on(signal, () => end(0));
}
