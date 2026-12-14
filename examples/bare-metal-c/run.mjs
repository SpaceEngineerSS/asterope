// Builds the C firmware and runs it under QEMU.
//
//   node run.mjs
//
// Needs the thumbv7em-none-eabihf Rust target, arm-none-eabi-gcc with
// newlib's headers (ARM_GCC names another compiler) and qemu-system-arm
// (QEMU names another). The frames and the quaternions to compare with are
// those `examples/emulated` renders on the build machine.
import { execFileSync, spawnSync } from 'node:child_process';
import { existsSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const root = path.resolve(here, '../..');
const gcc = process.env.ARM_GCC ?? 'arm-none-eabi-gcc';
const qemu = process.env.QEMU ?? 'qemu-system-arm';
const target = 'thumbv7em-none-eabihf';
const slashes = (file) => file.split(path.sep).join('/');

// The frames and what the build machine found in them.
const emulated = path.join(root, 'examples/emulated');
execFileSync('cargo', ['build', '--release'], { cwd: emulated, stdio: 'inherit' });
const builds = path.join(emulated, 'target', target, 'release/build');
// Cargo keeps a build script's output in build/<name>-<hash>/out, and from
// 1.9x in build/<name>/<hash>/out.
const rendered = readdirSync(builds)
  .flatMap((name) => {
    const dir = path.join(builds, name);
    const below = statSync(dir).isDirectory() ? readdirSync(dir).map((hash) => path.join(dir, hash, 'out')) : [];
    return [path.join(dir, 'out'), ...below];
  })
  .filter((out) => existsSync(path.join(out, 'expected.rs')))
  .sort((a, b) => statSync(path.join(b, 'expected.rs')).mtimeMs - statSync(path.join(a, 'expected.rs')).mtimeMs)[0];
if (!rendered) {
  console.error('examples/emulated rendered no frames');
  process.exit(2);
}
const expected = readFileSync(path.join(rendered, 'expected.rs'), 'utf8');
const frames = Number(/FRAMES: usize = (\d+)/.exec(expected)[1]);
const period = /FRAME_PERIOD: f64 = ([\d.]+)/.exec(expected)[1];
const rows = [...expected.matchAll(/\[(0x[0-9a-f]+), (0x[0-9a-f]+), (0x[0-9a-f]+), (0x[0-9a-f]+)\]/g)];
writeFileSync(
  path.join(here, 'expected.h'),
  `/* Written by run.mjs from what examples/emulated computed on the build machine. */
#define FRAMES ${frames}
#define FRAME_PERIOD ${period}
static const uint64_t EXPECTED[FRAMES][4] = {
${rows.map((row) => `    {${row.slice(1).map((bits) => `${bits}ull`).join(', ')}},`).join('\n')}
};
`,
);

// The library: no_std, no allocator, with a panic handler that halts.
execFileSync(
  'cargo',
  ['build', '--release', '-p', 'asterope-ffi', '--no-default-features', '--features', 'bare-metal,panic-halt', '--target', target, '--target-dir', path.join(here, 'target')],
  { cwd: root, stdio: 'inherit', env: { ...process.env, CARGO_TARGET_THUMBV7EM_NONE_EABIHF_RUSTFLAGS: '-C target-cpu=cortex-m7' } },
);
const library = path.join(here, 'target', target, 'release/libasterope_ffi.a');

const image = path.join(here, 'target/firmware.elf');
const file = (name, source) => `-D${name}="${slashes(source)}"`;
execFileSync(
  gcc,
  [
    '-mcpu=cortex-m7', '-mthumb', '-mfloat-abi=hard', '-mfpu=fpv5-d16',
    '-O2', '-Wall', '-Wextra', '-ffreestanding', '-nostdlib',
    `-I${slashes(path.join(root, 'crates/asterope-ffi/include'))}`,
    file('CATALOG_FILE', path.join(root, 'data/flight-14deg.astc')),
    file('INDEX_FILE', path.join(root, 'data/flight-14deg.asti')),
    file('FRAME0_FILE', path.join(rendered, 'frame0.bin')),
    file('FRAME1_FILE', path.join(rendered, 'frame1.bin')),
    'main.c', 'startup.c', 'tables.S', slashes(library),
    '-T', 'link.ld', '-Wl,--gc-sections', '-Wl,-z,noexecstack', '-o', slashes(image),
  ],
  { cwd: here, stdio: 'inherit' },
);

const run = spawnSync(
  qemu,
  ['-M', 'mps2-an500', '-nographic', '-semihosting-config', 'enable=on,target=native', '-kernel', image],
  { encoding: 'utf8', timeout: 600_000 },
);
if (run.error) {
  console.error(`could not run ${qemu}: ${run.error.message}`);
  process.exit(2);
}
process.stdout.write(run.stdout);
process.stderr.write(run.stderr);
// The firmware writes through SYS_WRITE0, the debug console, which QEMU
// puts on standard error on some hosts and on standard output on others.
const equal = [...`${run.stdout}${run.stderr}`.matchAll(/bits equal: true/g)].length;
if (run.status !== 0 || equal !== frames) {
  console.error(`emulator status ${run.status}, signal ${run.signal}; ${equal} of ${frames} frames with equal bits`);
  process.exit(1);
}

