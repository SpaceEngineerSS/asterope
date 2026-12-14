// Takes the picture that link previews show: the workbench itself, as built,
// with Orion locked on the Synthetic bench, 1200 by 630 pixels.
//
//   npm run build && npx vite preview --port 4173 &
//   node scripts/og-image.mjs [http://localhost:4173/]
//
// It writes public/og.png, which is kept in the repository.
import { chromium } from '@playwright/test';
import { fileURLToPath } from 'node:url';

const url = process.argv[2] ?? 'http://localhost:4173/';
const out = fileURLToPath(new URL('../public/og.png', import.meta.url));
const browser = await chromium.launch(process.env.PW_CHANNEL ? { channel: process.env.PW_CHANNEL } : {});
const page = await browser.newPage({ viewport: { width: 1200, height: 630 }, deviceScaleFactor: 1 });
await page.goto(url);
await page.locator('.status strong', { hasText: 'LOCK' }).waitFor({ timeout: 60_000 });
await page.locator('.toggle', { hasText: 'Constellations' }).click();
await page.locator('.status__busy').waitFor({ state: 'detached' });
await page.waitForTimeout(300);
await page.screenshot({ path: out });
await browser.close();
console.log(out);
