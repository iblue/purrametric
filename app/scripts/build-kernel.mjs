// Builds the kernel as a WebAssembly module (crate pm-wasm, profile `web`) and puts it where the web app serves it:
// apps/web/public/kernel/pm_wasm.wasm, the address the worker transport loads (/kernel/pm_wasm.wasm). The target
// directory is asked from cargo, so a CARGO_TARGET_DIR of the developer is respected. Cargo runs in the kernel's
// directory, where it reads the kernel's configuration (kernel/.cargo/config.toml) as every other build of the kernel
// does: a build with another configuration would overwrite theirs and be overwritten by them.
import { execFileSync } from 'node:child_process';
import { copyFileSync, mkdirSync } from 'node:fs';
import { join } from 'node:path';

const app = join(import.meta.dirname, '..');
const kernel = join(app, '..', 'kernel');
const target = 'wasm32-unknown-unknown';
const profile = 'web';
const destination = join(app, 'apps', 'web', 'public', 'kernel');

execFileSync('cargo', ['build', '-p', 'pm-wasm', '--target', target, '--profile', profile], {
  cwd: kernel,
  stdio: 'inherit',
});
const metadata = JSON.parse(
  execFileSync('cargo', ['metadata', '--format-version', '1', '--no-deps'], { cwd: kernel, encoding: 'utf8' }),
);
mkdirSync(destination, { recursive: true });
copyFileSync(join(metadata.target_directory, target, profile, 'pm_wasm.wasm'), join(destination, 'pm_wasm.wasm'));
console.log(`kernel copied to ${join(destination, 'pm_wasm.wasm')}`);
