// Fetches the SGP4 verification set published with Vallado, Crawford,
// Hujsak & Kelso, "Revisiting Spacetrack Report #3" (AIAA 2006-6753), from
// CelesTrak into data/raw/sgp4, which is not kept in the repository.
//
//   node scripts/fetch-sgp4-verification.mjs
//
// Needs `unzip` or `tar` on the path. The archive is checked against the
// SHA-256 it had when the comparison in docs/validation.md was made.
import { createHash } from 'node:crypto';
import { execFileSync } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const url = 'https://celestrak.org/publications/AIAA/2006-6753/AIAA-2006-6753.zip';
const sha256 = '3642043b706c76be87cf012db3f22e04da6b80498d00f515e51879e0ffadc115';
const wanted = ['sgp4/cpp/testsgp4/SGP4-VER.TLE', 'sgp4/for/tforverf.out'];

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const folder = path.join(root, 'data/raw/sgp4');
const archive = path.join(folder, 'AIAA-2006-6753.zip');
mkdirSync(folder, { recursive: true });

if (!existsSync(archive)) {
  const response = await fetch(url);
  if (!response.ok) {
    console.error(`${url}: ${response.status}`);
    process.exit(1);
  }
  writeFileSync(archive, Buffer.from(await response.arrayBuffer()));
}
const found = createHash('sha256').update(readFileSync(archive)).digest('hex');
if (found !== sha256) {
  console.error(`the archive has changed: SHA-256 ${found}, expected ${sha256}`);
  process.exit(1);
}
try {
  execFileSync('unzip', ['-o', '-q', archive, ...wanted], { cwd: folder, stdio: 'inherit' });
} catch {
  execFileSync('tar', ['-xf', archive, ...wanted], { cwd: folder, stdio: 'inherit' });
}
for (const file of wanted) {
  if (!existsSync(path.join(folder, file))) {
    console.error(`${file} was not unpacked`);
    process.exit(1);
  }
}
console.log(`verification set in ${path.relative(root, folder)}`);
