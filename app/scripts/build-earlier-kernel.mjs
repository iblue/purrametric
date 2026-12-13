// Builds the kernel of the earlier application as a WebAssembly module (its crate fw-wasm, profile `web`) from a
// checkout of the earlier repository and puts it where every app serves it: public/earlier/kernel.wasm, in the public
// directory the apps share, the address the page loads when a file of the earlier application is opened
// (/earlier/kernel.wasm). The module is checked in: the earlier kernel is frozen, and a build of this application needs
// no checkout of the earlier one.
// Beside the module the script writes SOURCE.md with the commit it was built from and the command that built it.
//
// Usage: node scripts/build-earlier-kernel.mjs <path of the earlier repository>
//
// The checkout must be clean, so that the commit names what was built.
import { execFileSync } from 'node:child_process';
import { copyFileSync, mkdirSync, statSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';

const app = join(import.meta.dirname, '..');
const target = 'wasm32-unknown-unknown';
const profile = 'web';
const crate = 'fw-wasm';
const destination = join(app, 'public', 'earlier');

const given = process.argv.slice(2);
if (given.length !== 1) {
  console.error('usage: node scripts/build-earlier-kernel.mjs <path of the earlier repository>');
  process.exit(2);
}
const repository = given[0];
const kernel = join(resolve(repository), 'kernel');
const git = (...args) => execFileSync('git', args, { cwd: resolve(repository), encoding: 'utf8' }).trim();
if (git('status', '--porcelain') !== '') {
  console.error('the checkout of the earlier repository has changes: commit them, so that the commit names the build');
  process.exit(1);
}
const commit = git('rev-parse', 'HEAD');
const command = ['cargo', 'build', '--profile', profile, '--target', target, '-p', crate];
execFileSync(command[0], command.slice(1), { cwd: kernel, stdio: 'inherit' });
const metadata = JSON.parse(
  execFileSync('cargo', ['metadata', '--format-version', '1', '--no-deps'], { cwd: kernel, encoding: 'utf8' }),
);
const built = join(metadata.target_directory, target, profile, 'fw_wasm.wasm');
mkdirSync(destination, { recursive: true });
copyFileSync(built, join(destination, 'kernel.wasm'));
const bytes = statSync(join(destination, 'kernel.wasm')).size;
writeFileSync(
  join(destination, 'SOURCE.md'),
  [
    '# The kernel of the earlier application',
    '',
    '`kernel.wasm` is the kernel of the earlier application as a WebAssembly module. The page loads it when a file of ' +
      'that application is opened, to locate the file: it regenerates the part once and adds where its references ' +
      'resolve to, in space.',
    '',
    `- Commit of the earlier repository: \`${commit}\``,
    `- Built in its directory \`kernel/\` with: \`${command.join(' ')}\``,
    `- Size: ${bytes} bytes`,
    '',
    'Written by `app/scripts/build-earlier-kernel.mjs`, which builds the module again from a checkout of the earlier ' +
      'repository.',
    '',
  ].join('\n'),
);
console.log(`the earlier kernel of ${commit} copied to ${join(destination, 'kernel.wasm')} (${bytes} bytes)`);
