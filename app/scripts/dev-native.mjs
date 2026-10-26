// Starts the native kernel's debug server (pm-server) and the web app's development server together, for debugging
// the UI against the native kernel: open the address Vite prints with `?kernel=http`. The kernel runs in the dev
// profile, so a debugger can attach to it. Ctrl+C ends both; if one of them ends, the other is ended too.
//
//   node scripts/dev-native.mjs [--kernel-port <port>] [--web-port <port>]
//
// Without options both use their default ports (the kernel's 7001, which the web app's proxy expects by default, and
// Vite's own). The end-to-end tests pass other ports, so that they run next to a developer's servers.
import { execFileSync, spawn } from 'node:child_process';
import { join } from 'node:path';
import { parseArgs } from 'node:util';

const app = join(import.meta.dirname, '..');
const manifest = join(app, '..', 'kernel', 'Cargo.toml');
const { values } = parseArgs({
  options: { 'kernel-port': { type: 'string' }, 'web-port': { type: 'string' } },
});

// Built first, so that the web app does not start against a kernel that is still compiling.
execFileSync('cargo', ['build', '--manifest-path', manifest, '-p', 'pm-server'], { stdio: 'inherit' });

const kernelArgs = values['kernel-port'] === undefined ? [] : ['--port', values['kernel-port']];
const webArgs = values['web-port'] === undefined ? [] : ['--', '--port', values['web-port'], '--strictPort'];
const env =
  values['kernel-port'] === undefined ? process.env : { ...process.env, PM_KERNEL_PORT: values['kernel-port'] };

const children = [
  spawn('cargo', ['run', '--manifest-path', manifest, '-p', 'pm-server', '--', ...kernelArgs], { stdio: 'inherit' }),
  spawn('npm', ['run', 'dev', '--workspace', '@purrametric/web', ...webArgs], { stdio: 'inherit', cwd: app, env }),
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
