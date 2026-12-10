// Runs the checks a change has to pass, one after another, and says which
// passed.
//
//   node scripts/gates.mjs            every check
//   node scripts/gates.mjs rust web   only the named groups
//
// Groups: rust, embedded, emulated, c, docs, validate, python, web.
// `emulated` and `c` need qemu-system-arm, `c` also arm-none-eabi-gcc;
// `python` needs maturin and pytest. A check that can not start counts as
// failed. Long runs are meant for an idle machine: the validation report
// times its stages.
import { spawnSync } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const at = (dir) => path.join(root, dir);
const bare = ['--no-default-features', '--target', 'thumbv7em-none-eabihf'];

const groups = {
  rust: [
    ['formatting', 'cargo', ['fmt', '--all', '--', '--check']],
    ['lints', 'cargo', ['clippy', '--workspace', '--all-targets', '--', '-D', 'warnings']],
    ['tests', 'cargo', ['test', '--workspace', '--release']],
    ['core without an allocator', 'cargo', ['build', '--release', '-p', 'asterope-core', ...bare]],
    ['C library without an allocator', 'cargo', ['build', '--release', '-p', 'asterope-ffi', ...bare, '--features', 'bare-metal,panic-halt']],
    ['C header is current', 'cbindgen', ['--config', 'cbindgen.toml', '--crate', 'asterope-ffi', '--verify', '--output', 'include/asterope.h'], at('crates/asterope-ffi')],
  ],
  embedded: [
    ['bare-metal image links', 'cargo', ['build', '--release'], at('examples/embedded')],
    ['its size', 'node', ['size.mjs', 'target/thumbv7em-none-eabihf/release/asterope-embedded'], at('examples/embedded')],
  ],
  emulated: [
    ['emulated Cortex-M7, on the heap', 'node', ['run.mjs'], at('examples/emulated')],
    ['emulated Cortex-M7, no allocator', 'node', ['run.mjs', '--lent'], at('examples/emulated')],
  ],
  c: [['C firmware on the emulated Cortex-M7', 'node', ['run.mjs'], at('examples/bare-metal-c')]],
  docs: [
    ['command line builds', 'cargo', ['build', '--release', '-p', 'asterope-cli']],
    ['documented commands run', 'node', ['scripts/check-doc-commands.mjs']],
  ],
  validate: [['lost-in-space report', 'cargo', ['run', '--release', '-p', 'asterope-cli', '--', 'validate', '--trials', '1000', '--seed', '1']]],
  python: [
    ['Python package builds', 'maturin', ['build', '--release', '-m', 'crates/asterope-py/Cargo.toml']],
    ['Python tests', 'pytest', ['crates/asterope-py/tests', '-q']],
  ],
  web: [
    ['WebAssembly build', 'npm', ['run', 'wasm'], at('web')],
    ['types', 'npm', ['run', 'typecheck'], at('web')],
    ['lints', 'npm', ['run', 'lint'], at('web')],
    ['unit tests and parity', 'npm', ['test'], at('web')],
    ['build', 'npm', ['run', 'build'], at('web')],
    ['end-to-end tests', 'npm', ['run', 'e2e'], at('web')],
  ],
};

const wanted = process.argv.slice(2);
const unknown = wanted.filter((name) => !(name in groups));
if (unknown.length > 0) {
  console.error(`no such group: ${unknown.join(', ')}; there are ${Object.keys(groups).join(', ')}`);
  process.exit(2);
}
const results = [];
for (const [group, checks] of Object.entries(groups)) {
  if (wanted.length > 0 && !wanted.includes(group)) continue;
  for (const [name, command, args, cwd = root] of checks) {
    console.log(`\n== ${group}: ${name}`);
    const run = spawnSync(command, args, { cwd, stdio: 'inherit', shell: process.platform === 'win32' });
    results.push([`${group}: ${name}`, run.status === 0]);
  }
}
console.log('');
for (const [name, passed] of results) {
  console.log(`${passed ? 'pass' : 'FAIL'}  ${name}`);
}
process.exit(results.every(([, passed]) => passed) ? 0 : 1);
