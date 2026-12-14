// Fetches the real camera frames the solver is checked against into
// data/raw/real, which is not kept in the repository.
//
//   node scripts/fetch-real-frames.mjs            fetch and check
//   node scripts/fetch-real-frames.mjs --record   also write the SHA-256 list
//
// Two sets:
//
// - Global Meteor Network, Zenodo record 7904716 (CC BY 4.0): one
//   four-frame FITS file from each of the 23 cameras that recorded the
//   re-entry of 27 April 2023, and the network's own measurement file for
//   that frame where the record has one. For each camera the earliest frame
//   with a measurement file is taken, or the earliest frame.
// - ESA / Gustav Pettersson (CC BY-SA 3.0 IGO): the star tracker test
//   frames of 29 July 2019 that ship with tetra3.
//
// Every file is checked against the SHA-256 recorded in
// crates/asterope-cli/tests/reference/real_frames.sha256 when the values of
// reference/real_frames.csv were measured. A file that differs stops the
// script: the values on record are then of other data.
import { createHash } from 'node:crypto';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const folder = path.join(root, 'data/raw/real');
const listPath = path.join(root, 'crates/asterope-cli/tests/reference/real_frames.sha256');
const record = process.argv.includes('--record');
const headers = { 'User-Agent': 'asterope-fetch' };

async function json(url) {
  const response = await fetch(url, { headers });
  if (!response.ok) throw new Error(`${url}: ${response.status}`);
  return response.json();
}

async function download(url, target) {
  if (existsSync(target)) return;
  // A connection that times out is tried again; a refusal is not.
  for (let attempt = 1; ; attempt += 1) {
    try {
      const response = await fetch(url, { headers });
      if (!response.ok) throw new Error(`${url}: ${response.status}`);
      mkdirSync(path.dirname(target), { recursive: true });
      writeFileSync(target, Buffer.from(await response.arrayBuffer()));
      return;
    } catch (error) {
      if (attempt === 4 || !(error instanceof TypeError)) throw error;
    }
  }
}

const wanted = [];

// Meteor cameras: FF_<camera>_<date>_<hhmmss>_... and <date>T<hh>_<mm>_<ss>_RMS_<camera>.ecsv
const zenodo = await json('https://zenodo.org/api/records/7904716');
const names = zenodo.files.map((file) => file.key);
const link = Object.fromEntries(zenodo.files.map((file) => [file.key, file.links.self]));
const frames = names.filter((name) => /^FF_\w+_20230427_\d{6}_.*\.fits$/.test(name)).sort();
const cameras = [...new Set(frames.map((name) => name.split('_')[1]))].sort();
for (const camera of cameras) {
  const own = frames.filter((name) => name.split('_')[1] === camera);
  const measured = (name) => {
    const time = name.split('_')[3];
    const stamp = `2023-04-27T${time.slice(0, 2)}_${time.slice(2, 4)}_${time.slice(4, 6)}_RMS_${camera}.ecsv`;
    return names.includes(stamp) ? stamp : null;
  };
  const frame = own.find((name) => measured(name)) ?? own[0];
  wanted.push({ file: `gmn/${frame}`, url: link[frame] });
  const ecsv = measured(frame);
  if (ecsv) wanted.push({ file: `gmn/${ecsv}`, url: link[ecsv] });
}

// Star tracker test frames.
const esa = await json('https://api.github.com/repos/esa/tetra3/contents/examples/data');
for (const entry of esa.filter((item) => item.name.endsWith('.tiff')).sort((a, b) => a.name.localeCompare(b.name))) {
  wanted.push({ file: `esa/${entry.name}`, url: entry.download_url });
}

// The command-line tool reads no TIFF. These are uncompressed 16-bit
// grayscale in one strip, which is rewritten as a 16-bit FITS image with
// the same pixel values.
function tiffToFits(bytes) {
  const little = bytes.toString('latin1', 0, 2) === 'II';
  const u16 = (at) => (little ? bytes.readUInt16LE(at) : bytes.readUInt16BE(at));
  const u32 = (at) => (little ? bytes.readUInt32LE(at) : bytes.readUInt32BE(at));
  const directory = u32(4);
  const tags = {};
  for (let entry = 0; entry < u16(directory); entry += 1) {
    const at = directory + 2 + 12 * entry;
    tags[u16(at)] = u16(at + 2) === 3 ? u16(at + 8) : u32(at + 8);
  }
  const [width, height, bits, compression, offset, samples] = [256, 257, 258, 259, 273, 277].map((tag) => tags[tag]);
  const wide = bits === 16;
  const size = (wide ? 2 : 1) * width * height;
  if ((bits !== 8 && !wide) || compression !== 1 || (samples ?? 1) !== 1 || offset + size > bytes.length) {
    throw new Error('not an uncompressed grayscale TIFF in one strip');
  }
  const pixel = (index) => (!wide ? bytes[offset + index] : little ? bytes.readUInt16LE(offset + 2 * index) : bytes.readUInt16BE(offset + 2 * index));
  const cards = [
    'SIMPLE  =                    T',
    'BITPIX  =                   16',
    'NAXIS   =                    2',
    `NAXIS1  = ${String(width).padStart(20)}`,
    `NAXIS2  = ${String(height).padStart(20)}`,
    'BZERO   =                32768',
    'BSCALE  =                    1',
    'END',
  ];
  const header = Buffer.alloc(2880, ' ');
  cards.forEach((card, index) => header.write(card, 80 * index, 'latin1'));
  const data = Buffer.alloc(Math.ceil((2 * width * height) / 2880) * 2880);
  // FITS rows run from the bottom of the image up.
  for (let row = 0; row < height; row += 1) {
    for (let column = 0; column < width; column += 1) {
      data.writeInt16BE(pixel((height - 1 - row) * width + column) - 32768, 2 * (row * width + column));
    }
  }
  return Buffer.concat([header, data]);
}

const sums = [];
for (const { file, url } of wanted) {
  const target = path.join(folder, file);
  await download(url, target);
  sums.push(`${createHash('sha256').update(readFileSync(target)).digest('hex')}  ${file}`);
  if (file.endsWith('.tiff')) {
    writeFileSync(target.replace(/\.tiff$/, '.fits'), tiffToFits(readFileSync(target)));
  }
}
const list = `${sums.join('\n')}\n`;
if (record) {
  writeFileSync(listPath, list);
  console.log(`${wanted.length} files in data/raw/real; SHA-256 list written`);
} else if (!existsSync(listPath) || readFileSync(listPath, 'utf8').replace(/\r/g, '') !== list) {
  console.error('the files are not the ones the reference values were measured on:');
  console.error(`compare the SHA-256 of data/raw/real with ${path.relative(root, listPath)}`);
  process.exit(1);
} else {
  console.log(`${wanted.length} files in data/raw/real, as recorded`);
}
