// Checks that every colour the console writes text in stands at least 4.5 to
// 1 against every ground it is written on (WCAG 2.1, level AA, body text).
//
//   node scripts/check-contrast.mjs
//
// The colours are read from the custom properties of src/styles/console.css,
// so a changed token is checked without touching this file.
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

const css = readFileSync(fileURLToPath(new URL('../src/styles/console.css', import.meta.url)), 'utf8');
const root = /:root\s*{([^}]*)}/.exec(css)?.[1] ?? '';
const tokens = new Map([...root.matchAll(/--([a-z-]+):\s*(#[0-9a-f]{6})\s*;/gi)].map((m) => [m[1], m[2]]));

const TEXT = ['text', 'text-dim', 'text-faint', 'lock', 'warn', 'fault', 'object'];
const GROUNDS = ['ground', 'panel', 'raised'];
const LIMIT = 4.5;

function luminance(hex) {
  const channel = (at) => {
    const c = parseInt(hex.slice(at, at + 2), 16) / 255;
    return c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4;
  };
  return 0.2126 * channel(1) + 0.7152 * channel(3) + 0.0722 * channel(5);
}

export function contrast(a, b) {
  const [light, dark] = [luminance(a), luminance(b)].sort((x, y) => y - x);
  return (light + 0.05) / (dark + 0.05);
}

let failed = 0;
console.log(`| Text | ${GROUNDS.map((g) => `on --${g} ${tokens.get(g)}`).join(' | ')} |`);
console.log(`|---|${GROUNDS.map(() => '---').join('|')}|`);
for (const name of TEXT) {
  const colour = tokens.get(name);
  if (!colour) {
    console.error(`--${name} is not a colour in :root`);
    failed += 1;
    continue;
  }
  const cells = GROUNDS.map((ground) => {
    const ratio = contrast(colour, tokens.get(ground));
    if (ratio < LIMIT) failed += 1;
    return `${ratio.toFixed(2)}${ratio < LIMIT ? ' (below 4.5)' : ''}`;
  });
  console.log(`| --${name} ${colour} | ${cells.join(' | ')} |`);
}
if (failed > 0) {
  console.error(`${failed} below ${LIMIT} to 1`);
  process.exit(1);
}
