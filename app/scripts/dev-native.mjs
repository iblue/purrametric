// Starts the native kernel's debug server (pm-server) and the web app's development server together, for debugging
// the UI against the native kernel: the pages of the address Vite prints talk to it (`VITE_KERNEL=http`; with
// `?kernel=worker` a page takes the kernel as WebAssembly instead). The kernel runs in the dev profile, so a debugger
// can attach to it. Ctrl+C ends both; if one of them ends, the other is ended too.
//
//   node scripts/dev-native.mjs [--kernel-port <port>] [--web-port <port>] [--host <address>] [--debug | --built]
//
// Without options both use their default ports (the kernel's 7001, which the web app's proxy expects by default, and
// Vite's own). The end-to-end tests pass other ports, so that they run next to a developer's servers.
//
// Without `--host` the web app listens only on localhost. With `--host <address>` it listens on that address
// (`0.0.0.0` for every interface), so that other machines can open it; that exposes everything the development server
// offers, the debug bridge to the kernel included. The kernel stays on localhost either way: the pages reach it only
// through the web app's proxy.
//
// With `--debug` the kernel is built without optimization (profile `debugging`) and the development server runs it
// under gdb, so that the Debug tab of the UI can stop and step it; gdb loads the Rust pretty printers of the toolchain.
//
// With `--built` the web app is built for the end-to-end tests (mode `e2e`: optimized as for production, with the app on
// the window) and Vite's preview server serves the build, with the same proxy to the kernel, instead of the development
// server serving every module on its own; React runs its production build. The build takes less than a second.
//
// With the environment variable `PM_SERVER_PROGRAM` the kernel is the debug server at this path, as it is: nothing of the
// kernel is built. The gate names the one that its build of the kernel's tests made.
import { execFileSync, spawn } from 'node:child_process';
import { join } from 'node:path';
import { parseArgs } from 'node:util';

import { E2E_MODE } from '../apps/web/src/debug-handle.ts';

const app = join(import.meta.dirname, '..');
const kernel = join(app, '..', 'kernel');
const { values } = parseArgs({
  options: {
    'kernel-port': { type: 'string' },
    'web-port': { type: 'string' },
    host: { type: 'string' },
    debug: { type: 'boolean' },
    built: { type: 'boolean' },
  },
});
if (values.debug && values.built) {
  throw new Error('--debug runs the kernel under the development server, which --built replaces: give one of them');
}

/** The debug server to run instead of building one, or undefined to build it. */
const serverProgram = process.env.PM_SERVER_PROGRAM;
if (values.debug && serverProgram !== undefined) {
  throw new Error('--debug needs the kernel in its own profile, PM_SERVER_PROGRAM names a built one: give one of them');
}

/** The cargo profile of the kernel under gdb, and the directory of its binaries under `target`. */
const DEBUG_PROFILE = 'debugging';

/** Where the build for the end-to-end tests goes, apart from the production build in `dist`, relative to the web app. */
const E2E_OUT = 'dist-e2e';

// Built first, so that the web app does not start against a kernel that is still compiling. Cargo runs in the kernel's
// directory, where it reads the kernel's configuration (kernel/.cargo/config.toml) as every other build of the kernel
// does: a build with another configuration would overwrite theirs and be overwritten by them.
const profile = values.debug ? ['--profile', DEBUG_PROFILE] : [];
if (serverProgram === undefined) {
  execFileSync('cargo', ['build', '-p', 'pm-server', ...profile], { cwd: kernel, stdio: 'inherit' });
}

const kernelArgs = values['kernel-port'] === undefined ? [] : ['--port', values['kernel-port']];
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

const builtArgs = values.built ? ['--mode', E2E_MODE, '--outDir', E2E_OUT] : [];
if (values.built) {
  execFileSync('npm', ['run', 'build', '--workspace', '@purrametric/web', '--', ...builtArgs], {
    stdio: 'inherit',
    cwd: app,
    env,
  });
}
const portArgs = values['web-port'] === undefined ? [] : ['--port', values['web-port'], '--strictPort'];
const hostArgs = values.host === undefined ? [] : ['--host', values.host];
const script = values.built ? 'preview' : 'dev';
const web = spawn(
  'npm',
  ['run', script, '--workspace', '@purrametric/web', '--', ...builtArgs, ...portArgs, ...hostArgs],
  {
    stdio: 'inherit',
    cwd: app,
    env,
  },
);
const [program, programArgs] =
  serverProgram === undefined
    ? ['cargo', ['run', '-p', 'pm-server', '--', ...kernelArgs]]
    : [serverProgram, kernelArgs];
// Under --debug the development server runs the kernel under gdb itself.
const children = values.debug
  ? [web]
  : [
      spawn(program, programArgs, {
        cwd: kernel,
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
