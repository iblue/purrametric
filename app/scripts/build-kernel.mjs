// Builds the kernel as a WebAssembly module (crate pm-wasm, profile `web`) and puts it where the web app serves it:
// apps/web/public/kernel/pm_wasm.wasm, the address the worker transport loads (/kernel/pm_wasm.wasm). The target
// directory is asked from cargo, so a CARGO_TARGET_DIR of the developer is respected.
import { execFileSync } from 'node:child_process';
import { copyFileSync, mkdirSync } from 'node:fs';
import { join } from 'node:path';

const app = join(import.meta.dirname, '..');
const manifest = join(app, '..', 'kernel', 'Cargo.toml');
const target = 'wasm32-unknown-unknown';
const profile = 'web';
const destination = join(app, 'apps', 'web', 'public', 'kernel');

execFileSync(
  'cargo',
  ['build', '--manifest-path', manifest, '-p', 'pm-wasm', '--target', target, '--profile', profile],
  {
    stdio: 'inherit',
  },
);
const metadata = JSON.parse(
  execFileSync('cargo', ['metadata', '--manifest-path', manifest, '--format-version', '1', '--no-deps'], {
    encoding: 'utf8',
  }),
);
mkdirSync(destination, { recursive: true });
copyFileSync(join(metadata.target_directory, target, profile, 'pm_wasm.wasm'), join(destination, 'pm_wasm.wasm'));
console.log(`kernel copied to ${join(destination, 'pm_wasm.wasm')}`);
