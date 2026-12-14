import { expect, test } from '@playwright/test';
import type { Locator, Page } from '@playwright/test';

const status = (page: Page): Locator => page.locator('.status strong');

function field(page: Page, label: string): Locator {
  return page.locator('.field', { has: page.locator('label', { hasText: new RegExp(`^${label}$`) }) }).locator('input[type=text]');
}

async function setField(page: Page, label: string, value: string): Promise<void> {
  const input = field(page, label);
  await input.fill(value);
  await input.press('Enter');
}

async function idle(page: Page): Promise<void> {
  await expect(page.locator('.status__busy')).toHaveCount(0, { timeout: 120_000 });
}

test.beforeEach(async ({ page }) => {
  const problems: string[] = [];
  page.on('pageerror', (error) => problems.push(error.message));
  await page.goto('./');
  await expect(status(page)).not.toHaveText('STANDBY', { timeout: 60_000 });
  expect(problems).toEqual([]);
});

test('synthetic bench locks on Orion and follows a slew', async ({ page }) => {
  await expect(status(page)).toHaveText('LOCK');
  await expect(page.locator('.data--stars')).toContainText('Rigel');
  await expect(page.locator('.data--quat tbody tr').first()).toContainText(/[+−]0\.\d{3} \d{3} \d{2}/);

  const before = await field(page, 'RA').inputValue();
  const canvas = page.locator('.sensor__canvas');
  const box = await canvas.boundingBox();
  if (!box) throw new Error('canvas has no layout box');
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  await page.mouse.down();
  await page.mouse.move(box.x + box.width / 2 + 120, box.y + box.height / 2 + 40, { steps: 6 });
  await page.mouse.up();
  await idle(page);
  expect(await field(page, 'RA').inputValue()).not.toBe(before);
  await expect(status(page)).toHaveText('LOCK');
});

test('a starved exposure loses the lock and a pipeline stage can be isolated', async ({ page }) => {
  // Orion survives 200 e- of read noise alone; a 5 ms exposure on top buries even Rigel.
  await setField(page, 'Read noise', '200');
  await setField(page, 'Exposure', '0.005');
  await idle(page);
  await expect(status(page)).toHaveText('NO LOCK');

  await setField(page, 'Read noise', '5');
  await setField(page, 'Exposure', '0.1');
  await idle(page);
  await expect(status(page)).toHaveText('LOCK');
  const centroids = page.locator('.strip__cell--button', { hasText: 'Centroids' });
  await centroids.click();
  await expect(centroids).toHaveAttribute('aria-pressed', 'true');
  await centroids.click();
  await expect(centroids).toHaveAttribute('aria-pressed', 'false');
});

test('a sequence acquires once and then tracks', async ({ page }) => {
  await setField(page, 'Across x', '0.5');
  await idle(page);
  await page.getByRole('button', { name: 'Run', exact: true }).click();
  await expect(status(page)).toHaveText('TRACK', { timeout: 30_000 });
  await expect(page.locator('.hint')).toContainText('First fix after 1 frame');
  await page.getByRole('button', { name: 'Stop', exact: true }).click();
});

test('image bench solves the bundled frames, with and without a field of view', async ({ page }) => {
  await page.getByRole('button', { name: 'Image', exact: true }).click();

  await page.getByRole('button', { name: 'Synthetic tracker frame, Cygnus' }).click();
  await expect(status(page)).toHaveText('LOCK', { timeout: 60_000 });
  await idle(page);
  await expect(page.locator('.data--stars')).toContainText('Deneb');
  const fitted = page.locator('tr', { hasText: 'FOV fitted' }).locator('td');
  expect(Math.abs(Number.parseFloat(await fitted.innerText()) - 16)).toBeLessThan(0.1);

  await page.getByRole('button', { name: 'Orion and the Winter Triangle' }).click();
  await expect(page.locator('.data--stars')).toContainText('Sirius', { timeout: 60_000 });
  await idle(page);
  await expect(status(page)).toHaveText('LOCK');

  // A real frame from a wide meteor camera, solved with its equidistant lens.
  await page.getByRole('button', { name: 'Meteor camera, Arizona, 27 April 2023' }).click();
  await expect(page.locator('.data--stars')).toContainText('Arcturus', { timeout: 60_000 });
  await idle(page);
  await expect(status(page)).toHaveText('LOCK');
  const matched = await page.locator('tr', { hasText: 'Matched' }).locator('td').innerText();
  expect(Number.parseInt(matched, 10)).toBeGreaterThan(50);

  await page.getByRole('button', { name: 'Orion and the Winter Triangle' }).click();
  await expect(page.locator('.data--stars')).toContainText('Sirius', { timeout: 60_000 });
  await idle(page);

  // Forget the field of view: the ladder has to find 52 degrees from a 20 degree guess.
  await setField(page, 'Field of view', '20');
  await idle(page);
  await expect(status(page)).toHaveText('NO LOCK');
  await page.locator('.toggle', { hasText: 'Field of view unknown' }).click();
  await expect(page.locator('.search__text')).toBeVisible({ timeout: 30_000 });
  await idle(page);
  await expect(status(page)).toHaveText('LOCK');
  await expect(page.locator('.data--stars')).toContainText('Betelgeuse');
});

test('validation suites pass in the browser', async ({ page }) => {
  await page.getByRole('button', { name: 'Validation', exact: true }).click();
  const suites = page.locator('.suite');

  const wahba = suites.nth(1);
  await wahba.getByRole('button', { name: 'Run' }).click();
  await expect(wahba.locator('.verdict--pass')).toHaveCount(2, { timeout: 120_000 });

  const lis = suites.nth(2);
  await lis.locator('select').selectOption('100');
  await lis.getByRole('button', { name: 'Run' }).click();
  await expect(lis.locator('.progress__text')).toContainText('100 / 100 trials', { timeout: 170_000 });
  await expect(lis.locator('.verdict--pass')).toHaveCount(2);
  await expect(lis.locator('.verdict--fail')).toHaveCount(0);
  await expect(lis.locator('.caveat')).toContainText('upper bound');
});

test('a recorded sequence is tracked on the video bench and exported', async ({ page }) => {
  // Safari records MP4 and some WebKit builds record nothing; the bench then says so.
  test.skip(!(await page.evaluate(() => typeof MediaRecorder !== 'undefined' && MediaRecorder.isTypeSupported('video/webm'))), 'this browser cannot record WebM');
  await setField(page, 'Across x', '0.4');
  await idle(page);
  await page.getByRole('button', { name: 'Record video' }).click();
  await expect(page.getByRole('button', { name: /Recording · (1[2-9]|[2-9]\d)/ })).toBeVisible({ timeout: 90_000 });
  await page.getByRole('button', { name: 'Stop', exact: true }).click();
  await page.getByRole('button', { name: 'Open on Video bench' }).click();

  const state = page.locator('.timeline__state');
  await expect(state).toHaveText('TRACK', { timeout: 120_000 });
  await idle(page);
  const counts = /^(\d+) \/ (\d+)\s/.exec(await page.locator('tr', { hasText: 'Frames solved' }).locator('td').innerText());
  const solved = Number(counts?.[1]);
  const total = Number(counts?.[2]);
  expect(total).toBeGreaterThanOrEqual(20);
  expect(solved / total).toBeGreaterThan(0.85);
  await expect(page.locator('tr', { hasText: 'FOV fitted' }).locator('td')).toContainText('14.0');

  const download = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Attitude log CSV' }).click();
  const path = await (await download).path();
  const rows = (await (await import('node:fs/promises')).readFile(path, 'utf8')).trim().split('\n');
  expect(rows[0]).toContain('time_s,state,q1,q2,q3,q4,ra_deg');
  expect(rows).toHaveLength(total + 1);
  expect(rows.filter((row) => row.includes(',tracked,')).length).toBeGreaterThan(0.7 * total);

  // Clicking the timeline re-solves the frame behind that moment.
  const box = await page.locator('.timeline canvas').boundingBox();
  if (!box) throw new Error('timeline has no layout box');
  await page.mouse.click(box.x + box.width * 0.5, box.y + box.height * 0.5);
  await expect(page.locator('.data--stars tbody tr').first()).toBeVisible();
  await expect(status(page)).toHaveText(/ACQUIRE|TRACK/);
});
test('design bench predicts the reference camera and the simulator agrees', async ({ page }) => {
  await page.getByRole('button', { name: 'Design', exact: true }).click();
  await expect(page.locator('.question')).toContainText('lens and detector');
  const prediction = page.locator('.panel--right .group').nth(0);
  const verification = page.locator('.panel--right .group').nth(1);
  const predicted = (label: string) => prediction.locator('tr', { hasText: label }).locator('td');
  await expect(predicted('Stars per field')).toHaveText(/^4\d\.\d$/);
  await expect(predicted('Streak limit')).toContainText('1.3');
  await expect(predicted('Sky with 5 or more')).toHaveText('100.0 %');

  await verification.locator('select').selectOption('50');
  await verification.getByRole('button', { name: 'Simulate and solve' }).click();
  await expect(verification.getByRole('button', { name: 'Simulate and solve' })).toBeVisible({ timeout: 120_000 });
  const cells = async (label: string) =>
    (await verification.locator('tr', { hasText: label }).locator('td').allInnerTexts()).map((text) => Number.parseFloat(text));
  const [, locks] = await cells('Locks');
  expect(locks).toBeGreaterThanOrEqual(96);
  const [predictedStars, measuredStars] = await cells('Stars detected');
  expect(Math.abs((measuredStars ?? 0) / (predictedStars ?? 1) - 1)).toBeLessThan(0.3);
  const [predictedCross, measuredCross] = await cells('Cross median');
  expect((measuredCross ?? 0) / (predictedCross ?? 1)).toBeGreaterThan(0.5);
  expect((measuredCross ?? 0) / (predictedCross ?? 1)).toBeLessThan(2);
  await expect(verification.locator('tr', { hasText: 'False locks' }).locator('td').nth(1)).toHaveText('0 / 50');

  // A long lens sees too little sky for the catalog.
  await setField(page, 'Focal length', '200');
  await expect(predicted('Sky with 5 or more')).toHaveText(/^\d\.\d %$/);
});

test('mission bench shows what blinds a camera along an orbit', async ({ page }) => {
  await page.getByRole('button', { name: 'Mission', exact: true }).click();
  await expect(page.locator('.question')).toContainText('how much of the time can the camera see stars');
  const span = page.locator('.panel--right .group').nth(0);
  const share = (label: string) => span.locator('tr', { hasText: label }).locator('td');
  // Looking away from the Earth, the Earth is never in the way.
  await expect(share('Blinded by the Earth')).toHaveText('0.0 %');
  await expect(share('Clear')).toHaveText(/^\d\d\.\d %$/);
  await expect(page.locator('.strip__cell', { hasText: 'Period' }).locator('.strip__value')).toHaveText(/^95.[67] min$/);

  // Along the orbit normal the limb is 23 degrees away, inside the 25 allowed.
  await setField(page, 'Tilt', '90');
  await expect(share('Blinded by the Earth')).toHaveText('100.0 %');
  await expect(span.locator('.notice')).toContainText('never has a clear view');
  await setField(page, 'Tilt', '60');
  await expect(share('Blinded by the Earth')).toHaveText('0.0 %');

  // A moment picked on the chart opens that sky on the Synthetic bench.
  await page.locator('.mission-chart__angles').click({ position: { x: 300, y: 100 } });
  const moment = page.locator('.panel--right .group').nth(1);
  await expect(moment.locator('tr', { hasText: 'Blinded by' }).locator('td')).toHaveText(/nothing|the Sun|the Moon/);
  await moment.getByRole('button', { name: 'Open this sky on Synthetic bench' }).click();
  await expect(page.locator('.question')).toContainText('find its attitude from one frame');
});

test('the manual states the purpose and lists every bench', async ({ page }) => {
  await page.getByRole('button', { name: 'Manual', exact: true }).click();
  await expect(page.locator('.manual__lede')).toContainText('which way a camera is pointing');
  await expect(page.locator('.manual__pipeline li')).toHaveCount(6);
  await expect(page.locator('.manual__table tbody tr')).toHaveCount(6);
  await expect(page.locator('.question')).toHaveCount(0);
  await page.getByRole('button', { name: 'Synthetic', exact: true }).click();
  await expect(page.locator('.question')).toContainText('find its attitude from one frame');
});
test('a mirrored image does not lock until it is flipped back', async ({ page }) => {
  await page.getByRole('button', { name: 'Image', exact: true }).click();
  await page.getByRole('button', { name: 'Synthetic tracker frame, Cygnus' }).click();
  await expect(status(page)).toHaveText('LOCK', { timeout: 60_000 });
  await idle(page);
  const mirrored = page.locator('.toggle', { hasText: 'Mirrored image' });
  await mirrored.click();
  await expect(status(page)).toHaveText('NO LOCK', { timeout: 60_000 });
  await idle(page);
  await mirrored.click();
  await expect(status(page)).toHaveText('LOCK', { timeout: 60_000 });
  await expect(page.locator('.data--stars')).toContainText('Deneb');
});

test('every bench fits a phone screen without sideways scrolling', async ({ page }) => {
  await page.setViewportSize({ width: 390, height: 844 });
  await expect(status(page)).toHaveText('LOCK');
  for (const tab of ['Synthetic', 'Image', 'Video', 'Design', 'Mission', 'Validation', 'Manual']) {
    await page.getByRole('button', { name: tab, exact: true }).click();
    await expect(page.getByRole('button', { name: tab, exact: true })).toHaveAttribute('aria-current', 'page');
    const width = await page.evaluate(() => document.documentElement.scrollWidth);
    expect(width, `${tab} is ${width} px wide`).toBeLessThanOrEqual(390);
  }
});

async function saved(page: Page, click: () => Promise<void>): Promise<Buffer> {
  const download = page.waitForEvent('download');
  await click();
  const { readFile } = await import('node:fs/promises');
  return readFile(await (await download).path());
}

/** Width and height in the header of a PNG. */
function pngSize(bytes: Buffer): [number, number] {
  expect(bytes.subarray(1, 4).toString('latin1')).toBe('PNG');
  return [bytes.readUInt32BE(16), bytes.readUInt32BE(20)];
}

test('the deeper catalog is fetched on request, and its absence is said', async ({ page }) => {
  const catalog = page.getByTestId('catalog');
  await expect(catalog).toContainText('V ≤ 6.5');
  await expect(catalog).toContainText('8 870');

  // The site without the file: the built-in catalog stays and the masthead says why.
  await page.route('**/catalogs/hip80.astc', (route) => route.fulfill({ status: 404, body: 'not here' }));
  await page.getByRole('button', { name: 'load V 8' }).click();
  await expect(page.locator('.notice--bar')).toContainText('could not be loaded (HTTP 404)');
  await expect(page.locator('.notice--bar')).toContainText('built-in V 6.5 catalog stays in use');
  await expect(catalog).toContainText('V ≤ 6.5');
  await expect(status(page)).toHaveText('LOCK');

  // A file that is not a catalog changes nothing either.
  await page.unroute('**/catalogs/hip80.astc');
  await page.route('**/catalogs/hip80.astc', (route) => route.fulfill({ status: 200, body: 'not a catalog' }));
  await page.getByRole('button', { name: 'load V 8' }).click();
  await expect(page.locator('.notice--bar')).toContainText('could not be loaded');
  await expect(catalog).toContainText('8 870');

  // And the site as it is built.
  await page.unroute('**/catalogs/hip80.astc');
  await page.getByRole('button', { name: 'load V 8' }).click();
  await expect(catalog).toContainText('V ≤ 8.0', { timeout: 60_000 });
  await expect(catalog).toContainText('41 394');
  await expect(page.locator('.notice--bar')).toHaveCount(0);
  await idle(page);
  await expect(status(page)).toHaveText('LOCK');
  await expect(page.locator('.data--stars')).toContainText('Rigel');
  await page.getByRole('button', { name: 'use V 6.5' }).click();
  await expect(catalog).toContainText('V ≤ 6.5', { timeout: 60_000 });
  await idle(page);
  await expect(status(page)).toHaveText('LOCK');
});

test('a streak in a real frame is reported and written as a tracking message', async ({ page }) => {
  await page.getByRole('button', { name: 'Image', exact: true }).click();
  await page.getByRole('button', { name: 'Meteor camera, Arizona, 27 April 2023' }).click();
  await expect(page.locator('.data--stars')).toContainText('Arcturus', { timeout: 60_000 });
  await idle(page);
  await expect(page.locator('.rso')).toHaveCount(0);

  await page.locator('.toggle', { hasText: 'Measure what crossed the field' }).click();
  const panel = page.locator('.rso');
  await expect(panel).toContainText('moved against the stars', { timeout: 60_000 });
  await idle(page);
  // The frame holds a meteor: at least one streak that no star accounts for.
  expect(await panel.locator('.data--rso tbody tr').count()).toBeGreaterThanOrEqual(1);
  await expect(page.locator('.sensor__canvas')).toHaveAttribute('aria-label', /streaks? moved against the stars/);
  const tdm = panel.getByRole('button', { name: 'TDM' });
  await expect(tdm).toBeDisabled();

  // Not a time: said, and no file.
  await setField(page, 'Time \\(UTC\\)', 'yesterday');
  await expect(page.locator('.hint', { hasText: 'Not a time' })).toBeVisible();
  await expect(tdm).toBeDisabled();

  await setField(page, 'Time \\(UTC\\)', '2023-04-27T08:50:28');
  await idle(page);
  await expect(tdm).toBeEnabled({ timeout: 60_000 });
  const message = (await saved(page, () => tdm.click())).toString('utf8');
  expect(message).toContain('CCSDS_TDM_VERS = 2.0');
  expect(message).toContain('ANGLE_TYPE = RADEC');
  expect(message).toMatch(/ANGLE_1 = 2023-04-27T08:50:28\.000000 \d+\.\d+/);
  const lines = (await saved(page, () => panel.getByRole('button', { name: 'IOD' }).click())).toString('utf8').trim().split('\n');
  expect(lines.length).toBeGreaterThanOrEqual(1);
  expect(lines[0]).toMatch(/^00000 {11}0000 G 20230427085028000 /);

  // The world coordinates of the same frame carry the wide lens.
  const wcs = (await saved(page, () => page.getByRole('button', { name: 'WCS', exact: true }).click())).toString('utf8');
  expect(wcs).toContain("'RA---ARC-SIP'");
  expect(wcs).toMatch(/^A_ORDER *=/m);
});

test('the frame is saved as a picture with its layers and telemetry', async ({ page }) => {
  await expect(status(page)).toHaveText('LOCK');
  const png = page.getByRole('button', { name: 'PNG', exact: true });
  const plain = await saved(page, () => png.click());
  // The frame, and a strip of 44 pixels under it.
  expect(pngSize(plain)).toEqual([1024, 1068]);

  await page.locator('.toggle', { hasText: 'Constellations' }).click();
  await page.locator('.toggle', { hasText: 'Messier' }).click();
  const layered = await saved(page, () => png.click());
  expect(pngSize(layered)).toEqual([1024, 1068]);
  expect(layered.equals(plain)).toBe(false);

  // Read back in the page: the strip is the ground colour with text on it, and the layers changed the image.
  const read = async (bytes: Buffer) =>
    page.evaluate(async (base64) => {
      const blob = await (await fetch(`data:image/png;base64,${base64}`)).blob();
      const bitmap = await createImageBitmap(blob);
      const canvas = document.createElement('canvas');
      canvas.width = bitmap.width;
      canvas.height = bitmap.height;
      const context = canvas.getContext('2d');
      if (!context) throw new Error('no canvas');
      context.drawImage(bitmap, 0, 0);
      const strip = context.getImageData(0, 1024, 1024, 44).data;
      let ground = 0;
      let ink = 0;
      for (let i = 0; i < strip.length; i += 4) {
        const [r, g, b] = [strip[i] ?? 0, strip[i + 1] ?? 0, strip[i + 2] ?? 0];
        if (Math.abs(r - 11) <= 2 && Math.abs(g - 12) <= 2 && Math.abs(b - 12) <= 2) ground += 1;
        if (g > 150) ink += 1;
      }
      const image = context.getImageData(0, 0, 1024, 1024).data;
      let sum = 0;
      for (let i = 0; i < image.length; i += 4) sum += (image[i] ?? 0) + (image[i + 1] ?? 0) + (image[i + 2] ?? 0);
      return { ground: ground / (1024 * 44), ink, sum };
    }, bytes.toString('base64'));
  const [before, after] = [await read(plain), await read(layered)];
  expect(before.ground).toBeGreaterThan(0.8);
  expect(before.ink).toBeGreaterThan(200);
  expect(after.sum).toBeGreaterThan(before.sum);
});

test('a sweep fills the summary, goes on beside the mission bench, and says what stopped it', async ({ page }) => {
  await page.getByRole('button', { name: 'Validation', exact: true }).click();
  const summary = page.locator('.strip--summary');
  const cell = (label: string) =>
    summary.locator('.strip__cell', { has: page.locator('.strip__label', { hasText: new RegExp(`^${label}$`) }) });
  await expect(cell('Sweep: Read noise').locator('.strip__value')).toHaveText('—');
  await expect(cell('Lock').locator('.strip__detail')).toHaveText('not run');

  const stress = page.locator('.suite').nth(3);
  await stress.locator('select').nth(1).selectOption('50');
  await stress.getByRole('button', { name: 'Run' }).click();
  const bar = stress.getByRole('progressbar');
  await expect(bar).toHaveAttribute('aria-valuenow', /^[1-9]/, { timeout: 120_000 });
  await expect(cell('Sweep: Read noise').locator('.strip__value')).not.toHaveText('—');
  await expect(cell('Sweep false locks').locator('.strip__value')).toHaveText('0');
  // The suites that did not run stay empty.
  await expect(cell('Centroid').locator('.strip__value')).toHaveText('—');

  // The mission bench works on an engine of its own: the sweep goes on.
  const reached = Number(await bar.getAttribute('aria-valuenow'));
  await page.getByRole('button', { name: 'Mission', exact: true }).click();
  await expect(page.locator('.strip__cell', { hasText: 'Period' }).locator('.strip__value')).toHaveText(/^95.[67] min$/);
  await setField(page, 'Tilt', '60');
  await page.getByRole('button', { name: 'Validation', exact: true }).click();
  await expect(stress.getByRole('button', { name: 'Stop' })).toBeVisible();
  await expect(stress.locator('.notice')).toHaveCount(0);
  await expect
    .poll(async () => Number(await bar.getAttribute('aria-valuenow')), { timeout: 120_000 })
    .toBeGreaterThan(reached);

  // A new frame on the synthetic bench needs the engine: the sweep stops and says who took it.
  await page.getByRole('button', { name: 'Synthetic', exact: true }).click();
  await setField(page, 'Seed', '7');
  await idle(page);
  await page.getByRole('button', { name: 'Validation', exact: true }).click();
  await expect(stress.locator('.notice')).toContainText('the Synthetic bench took the engine');
  await expect(stress.getByRole('button', { name: 'Run' })).toBeVisible();
});

test('the mission bench follows an element set and several heads', async ({ page }) => {
  await page.getByRole('button', { name: 'Mission', exact: true }).click();
  const period = page.locator('.strip__cell', { hasText: 'Period' });
  await expect(period.locator('.strip__value')).toHaveText(/^95.[67] min$/);

  await setField(page, 'Year', '2008');
  await setField(page, 'Month', '9');
  await setField(page, 'Day', '20');
  const elements = page.getByLabel('Two-line element set');
  await elements.fill('not an element set');
  await expect(page.locator('.hint', { hasText: 'not the two lines' })).toBeVisible();
  await expect(period.locator('.strip__detail')).toHaveText('550 km');

  await elements.fill(
    [
      'ISS (ZARYA)',
      '1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927',
      '2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537',
    ].join('\n'),
  );
  await expect(period.locator('.strip__value')).toHaveText(/^91.[56] min$/);
  await expect(period.locator('.strip__detail')).toHaveText('element set');
  const span = page.locator('.panel--right .group').nth(0);
  const share = (label: string) =>
    span.locator('tr', { has: page.locator('th', { hasText: new RegExp(`^${label}$`) }) }).locator('td');
  await expect(share('Blinded by the Earth')).toHaveText('0.0 %');

  // A set with a changed digit fails its check and is said to.
  await elements.fill(
    [
      '1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927',
      '2 25544  51.6417 247.4627 0006703 130.5360 325.0288 15.72125391563537',
    ].join('\n'),
  );
  await expect(page.locator('.fault')).toBeVisible();
  await elements.fill('');
  await expect(page.locator('.fault')).toHaveCount(0);
  await expect(period.locator('.strip__value')).toHaveText(/^95.[67] min$/);

  // A second head looking down sees the Earth all the way round.
  await expect(share('No head clear')).toHaveCount(0);
  await page.getByRole('button', { name: 'Add a head' }).click();
  await setField(page, 'Head 2 tilt', '180');
  await expect(share('No head clear')).toHaveText(/^\d+\.\d %$/);
  const firstBlind = 100 - Number.parseFloat(await share('Clear').innerText());
  expect(Math.abs(Number.parseFloat(await share('No head clear').innerText()) - firstBlind)).toBeLessThan(0.2);
  // One across the track is clear when the first is not, some of the time.
  await setField(page, 'Head 2 tilt', '90');
  await setField(page, 'Head 2 toward', '0');
  await expect
    .poll(async () => Number.parseFloat(await share('No head clear').innerText()))
    .toBeLessThan(firstBlind);
  await page.getByRole('button', { name: 'Remove' }).click();
  await expect(share('No head clear')).toHaveCount(0);
});
