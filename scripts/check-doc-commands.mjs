// Runs every `asterope` command line that the documentation shows, and
// fails when one of them does not run.
//
//   cargo build --release -p asterope-cli
//   node scripts/check-doc-commands.mjs
//
// The commands of each file are run in order in a directory of their own,
// which is first given the files a reader is assumed to have: a frame, a
// photograph, a folder of frames. Files a command writes stay for the
// commands after it. `asterope validate`, which takes minutes, is only
// checked to start.
import { execFileSync } from 'node:child_process';
import { cpSync, existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const binary = path.join(root, 'target/release', process.platform === 'win32' ? 'asterope.exe' : 'asterope');
if (!existsSync(binary)) {
  console.error(`${binary} is missing; build it with: cargo build --release -p asterope-cli`);
  process.exit(2);
}

const sources = [
  'README.md',
  'docs/integration.md',
  'docs/index-format.md',
  'docs/pattern-format.md',
  'docs/catalog-format.md',
  'docs/python.md',
  'data/PROVENANCE.md',
  'crates/asterope-cli/README.md',
  'hardware/open-tracker-kit/optical-budget.md',
  'web/src/views/Manual.tsx',
];

/** The `asterope ...` lines of a text, with continuation lines joined. */
function commands(text) {
  const found = [];
  const lines = text.split(/\r?\n/);
  for (let i = 0; i < lines.length; i += 1) {
    let line = lines[i].trim();
    if (!line.startsWith('asterope ')) continue;
    while (line.endsWith('\\') && i + 1 < lines.length) {
      i += 1;
      line = `${line.slice(0, -1).trim()} ${lines[i].trim()}`;
    }
    found.push(line.replace(/\s+#.*$/, '').replace(/[`}<].*$/, '').trim());
  }
  return found;
}

function run(args, cwd) {
  return execFileSync(binary, args, { cwd, encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe'], timeout: 600_000 });
}

function option(args, name, fallback) {
  const at = args.indexOf(`--${name}`);
  return at >= 0 && at + 1 < args.length ? args[at + 1] : fallback;
}

/** Gives a command the files it reads and a reader would already have. */
function prepare(args, cwd) {
  const [command] = args;
  // The deep catalog is in the repository; a reader has it where it is.
  const deep = 'data/hip80.astc';
  if (args.includes(deep) && !existsSync(path.join(cwd, deep))) {
    cpSync(path.join(root, deep), path.join(cwd, deep));
  }
  const inputs = args.slice(1).filter((arg, i, rest) => !arg.startsWith('--') && !(rest[i - 1] ?? '').startsWith('--'));
  for (const input of inputs) {
    const target = path.join(cwd, input);
    if (existsSync(target)) continue;
    if (command === 'solve' && /\.(jpg|jpeg|png)$/i.test(input)) {
      cpSync(path.join(root, 'web/public/samples/orion-winter-triangle.jpg'), target);
    } else if (command === 'solve') {
      run(['simulate', '--out', input, '--fov', option(args, 'fov', '14')], cwd);
    } else if (command === 'calibrate' || command === 'replay') {
      // A folder of frames of a slowly turning camera with the field of
      // view the command names; a replay takes it from the camera file.
      const fov = option(args, 'fov', '40');
      mkdirSync(target, { recursive: true });
      run(['simulate', '--out', path.join(input, 'frame.fits'), '--fov', fov, '--frames', '4', '--rate', '0.3,0.5,0', '--k1', '-0.02'], cwd);
    }
  }
}

let failures = 0;
let ran = 0;
for (const source of sources) {
  const file = path.join(root, source);
  if (!existsSync(file)) continue;
  const lines = commands(readFileSync(file, 'utf8'));
  if (lines.length === 0) continue;
  const cwd = mkdtempSync(path.join(tmpdir(), 'asterope-docs-'));
  mkdirSync(path.join(cwd, 'data'));
  for (const line of lines) {
    let args = line.split(/\s+/).slice(1);
    if (args[0] === 'validate') args = ['validate', '--trials', '4', '--out', 'report'];
    try {
      prepare(args, cwd);
      run(args, cwd);
      ran += 1;
      console.log(`ok    ${source}: ${line}`);
    } catch (error) {
      failures += 1;
      console.log(`FAIL  ${source}: ${line}`);
      console.log(String(error.stderr ?? error.message).trim().split('\n').slice(0, 4).join('\n'));
    }
  }
  // The onboard files the provenance note builds must be the ones shipped.
  for (const name of ['flight-14deg.asti', 'flight-14deg.astc']) {
    const built = path.join(cwd, 'data', name);
    if (existsSync(built) && !readFileSync(built).equals(readFileSync(path.join(root, 'data', name)))) {
      failures += 1;
      console.log(`FAIL  ${source}: data/${name} as built differs from the file in the repository`);
    }
  }
  rmSync(cwd, { recursive: true, force: true });
}
console.log(`${ran} commands ran, ${failures} failed`);
process.exit(failures === 0 ? 0 : 1);
