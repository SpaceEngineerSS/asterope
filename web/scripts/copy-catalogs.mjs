// Puts the catalog the workbench can fetch where the site serves it:
// data/hip80.astc, which is in the repository, to public/catalogs/. It runs
// before `npm run dev` and `npm run build`, here and in the Pages workflow,
// and fails the build when the file is missing: a site without it would
// answer the "load V 8" control with a 404.
import { copyFileSync, mkdirSync, statSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const web = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const from = path.join(web, '..', 'data', 'hip80.astc');
const to = path.join(web, 'public', 'catalogs', 'hip80.astc');
mkdirSync(path.dirname(to), { recursive: true });
copyFileSync(from, to);
console.log(`catalogs/hip80.astc: ${statSync(to).size} bytes`);
