// Writes web/src/data/sky-layers.ts: the stick figures of the constellations
// and the Messier objects that the workbench can draw over a solved frame.
//
//   node scripts/build-sky-layers.mjs
//
// Three sources, none of them under a copyleft or share-alike licence
// (data/PROVENANCE.md):
//
// - which stars a figure joins: Marc van der Sluys, ConstellationLines,
//   CC BY 4.0, doi:10.5281/zenodo.10397192. It names the stars by their
//   numbers in the Bright Star Catalogue;
// - where those stars are: the Bright Star Catalogue, 5th revised edition
//   (Hoffleit and Warren 1991), as the HEASARC serves it;
// - the Messier objects: the HEASARC table of them, a work of the United
//   States Government. It leaves M 102 out as spurious.
//
// The file it writes is kept in the repository, so a build needs no network.
import { writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const LINES = 'https://raw.githubusercontent.com/MarcvdSluys/ConstellationLines/master/ConstellationLines.dat';
const TAP = 'https://heasarc.gsfc.nasa.gov/xamin/vo/tap/sync?REQUEST=doQuery&LANG=ADQL&FORMAT=text&QUERY=';
const STARS = `${TAP}SELECT+name,ra,dec+FROM+bsc5p`;
const MESSIER = `${TAP}SELECT+name,ra,dec,vmag,object_type+FROM+messier`;

async function text(url) {
  for (let attempt = 1; ; attempt += 1) {
    try {
      const response = await fetch(url, { signal: AbortSignal.timeout(120_000) });
      if (!response.ok) throw new Error(`HTTP ${response.status}`);
      return await response.text();
    } catch (error) {
      if (attempt === 4) throw new Error(`${url}: ${error.message}`);
    }
  }
}

/** Rows of a table the service prints with bars between the columns. */
function rows(table) {
  return table
    .split(/\r?\n/)
    .slice(1)
    .filter((line) => line.includes('|'))
    .map((line) => line.split('|').map((cell) => cell.trim()));
}

const round = (value, digits) => Number(value.toFixed(digits));

const stars = new Map();
for (const [name, ra, dec] of rows(await text(STARS))) {
  const number = /^HR (\d+)$/.exec(name);
  if (number && ra !== '' && dec !== '') stars.set(Number(number[1]), [Number(ra), Number(dec)]);
}

const segments = [];
const seen = new Set();
const figures = new Set();
for (const line of (await text(LINES)).split(/\r?\n/)) {
  if (line.startsWith('#') || line.trim() === '') continue;
  const [abbreviation, count, ...numbers] = line.trim().split(/\s+/);
  if (numbers.length !== Number(count)) throw new Error(`${abbreviation}: ${count} stars announced, ${numbers.length} listed`);
  figures.add(abbreviation);
  for (let i = 1; i < numbers.length; i += 1) {
    const [a, b] = [Number(numbers[i - 1]), Number(numbers[i])];
    // A figure retraces a line to get back; it is drawn once.
    const key = a < b ? `${a}-${b}` : `${b}-${a}`;
    if (a === b || seen.has(key)) continue;
    seen.add(key);
    const [from, to] = [stars.get(a), stars.get(b)];
    if (!from || !to) throw new Error(`${abbreviation}: HR ${a} or HR ${b} has no position`);
    segments.push([round(from[0], 3), round(from[1], 3), round(to[0], 3), round(to[1], 3)]);
  }
}
if (figures.size !== 88) throw new Error(`${figures.size} constellations, not 88`);

const KINDS = { OC: 'open cluster', GB: 'globular cluster', DI: 'diffuse nebula', PL: 'planetary nebula' };
const messier = rows(await text(MESSIER))
  .map(([name, ra, dec, vmag, type]) => {
    const number = Number(/^M (\d+)$/.exec(name)?.[1]);
    if (!Number.isInteger(number)) throw new Error(`unexpected name ${name}`);
    return { number, ra: round(Number(ra), 3), dec: round(Number(dec), 3), mag: vmag === '' ? null : Number(vmag), type };
  })
  .sort((a, b) => a.number - b.number);
if (messier.length !== 109) throw new Error(`${messier.length} Messier objects, not 109`);

// S, E and IR are spiral, elliptical and irregular galaxies; a few rows have no type.
const kind = (type) => KINDS[type] ?? (/^(S|E|IR)/.test(type) ? 'galaxy' : 'object');
const out = `// Written by scripts/build-sky-layers.mjs; do not edit. Sources and licences: data/PROVENANCE.md.
//
// Constellation figures: Marc van der Sluys, ConstellationLines, CC BY 4.0
// (doi:10.5281/zenodo.10397192), with star positions from the Bright Star
// Catalogue, 5th revised edition. Messier objects: NASA HEASARC.

/** One line of a constellation figure: right ascension and declination of its two ends, degrees, J2000. */
export type FigureLine = readonly [number, number, number, number];

export interface MessierObject {
  name: string;
  raDeg: number;
  decDeg: number;
  /** Visual magnitude, where the table has one. */
  mag: number | null;
  kind: string;
}

/** ${segments.length} lines of the ${figures.size} constellations. */
export const CONSTELLATION_LINES: readonly FigureLine[] = [
${segments.map((s) => `  [${s.join(', ')}],`).join('\n')}
];

/** The Messier objects but M 102, which the table leaves out as spurious. */
export const MESSIER: readonly MessierObject[] = [
${messier.map((m) => `  { name: 'M${m.number}', raDeg: ${m.ra}, decDeg: ${m.dec}, mag: ${m.mag}, kind: '${kind(m.type)}' },`).join('\n')}
];
`;
writeFileSync(path.join(root, 'web/src/data/sky-layers.ts'), out);
console.log(`${segments.length} lines of ${figures.size} constellations, ${messier.length} Messier objects`);
