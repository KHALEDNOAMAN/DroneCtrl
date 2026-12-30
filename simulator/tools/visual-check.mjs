/**
 * Visual and performance check for the simulator.
 *
 *   npm run build && node tools/visual-check.mjs [--baseline]
 *
 * Serves dist/ with vite preview, opens Chromium with software WebGL, and for a
 * desktop and a phone (portrait and landscape):
 *   - fails on any page error
 *   - goes from the start screen into autopilot flight
 *   - checks the HUD and the touch sticks sit inside the viewport and do not
 *     overlap, at Pixel 7 and 390x844 / 844x390, and that a flight key on an
 *     Arabic layout takes control
 *   - saves screenshots to tools/out/
 * Then flies 10 s of autopilot on the phone profile and records the median
 * frame time. With --baseline it writes tools/out/baseline.json (run that on
 * main); without it, it fails if the phone median is more than 10% slower.
 *
 * Needs Playwright with Chromium (npx playwright install chromium). It is not a
 * project dependency because CI has no GPU and Vercel does not need it.
 */
import { spawn } from 'node:child_process';
import { mkdirSync, readFileSync, writeFileSync, existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { createRequire } from 'node:module';

let chromium, devices;
try {
  // createRequire so a globally installed playwright (NODE_PATH) is found too.
  ({ chromium, devices } = createRequire(import.meta.url)('playwright'));
} catch {
  console.error('playwright is not installed: npm i -g playwright && npx playwright install chromium');
  process.exit(2);
}

const out = fileURLToPath(new URL('./out/', import.meta.url));
mkdirSync(out, { recursive: true });
const BASELINE = `${out}baseline.json`;
const PORT = 4181;
const URL_ = `http://localhost:${PORT}/`;
const baselineRun = process.argv.includes('--baseline');

// Own process group, so killing it also stops vite and not just the npx wrapper;
// a leftover server would make the next run test the previous build.
const server = spawn('npx', ['vite', 'preview', '--port', String(PORT), '--strictPort'], { stdio: 'ignore', detached: true });
let serverExited = false;
server.on('exit', () => (serverExited = true));
await new Promise((r) => setTimeout(r, 3000));
if (serverExited) {
  console.error(`vite preview did not start: is port ${PORT} already in use?`);
  process.exit(2);
}
const stopServer = () => {
  try {
    process.kill(-server.pid);
  } catch {}
};

const failures = [];
const browser = await chromium.launch({
  args: ['--use-gl=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'],
});

const profiles = [
  ['desktop', { viewport: { width: 1280, height: 800 } }],
  ['desktop-narrow', { viewport: { width: 372, height: 627 } }],
  ['phone-portrait', { ...devices['Pixel 7'] }],
  ['phone-landscape', { ...devices['Pixel 7 landscape'] }],
  ['phone-390x844', { viewport: { width: 390, height: 844 }, hasTouch: true, isMobile: true, deviceScaleFactor: 3 }],
  ['phone-844x390', { viewport: { width: 844, height: 390 }, hasTouch: true, isMobile: true, deviceScaleFactor: 3 }],
];

/** HUD pieces that must not sit on top of each other. */
const HUD = ['.mode-badge', '.assist-btn', '.score-display', '.attitude-indicator', '.hud-readout', '.details-btn', '.touch-stick'];

function overlap(a, b) {
  return a && b && a.x < b.x + b.width && b.x < a.x + a.width && a.y < b.y + b.height && b.y < a.y + a.height;
}

async function enterAutopilot(page) {
  const watch = page.getByRole('button', { name: 'Watch autopilot' });
  if (await watch.count()) await watch.click(); // main has no start screen
}

function inside(box, vp) {
  return box && box.x >= 0 && box.y >= 0 && box.x + box.width <= vp.width + 0.5 && box.y + box.height <= vp.height + 0.5;
}

for (const [name, options] of profiles) {
  const ctx = await browser.newContext(options);
  const page = await ctx.newPage();
  const errors = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await page.goto(URL_, { waitUntil: 'load' });
  await page.waitForTimeout(3000);
  await page.screenshot({ path: `${out}${name}-start.png` });
  await enterAutopilot(page);
  await page.waitForTimeout(5000);
  await page.screenshot({ path: `${out}${name}-flying.png` });

  const vp = page.viewportSize();
  const boxes = [];
  for (const sel of HUD) {
    const all = page.locator(sel);
    for (let i = 0, n = await all.count(); i < n; i++) {
      const box = await all.nth(i).boundingBox();
      if (!inside(box, vp)) failures.push(`${name}: ${sel} #${i} is outside the viewport`);
      if (box && box.width > 0) boxes.push([`${sel} #${i}`, box]);
    }
  }
  for (let i = 0; i < boxes.length; i++) {
    for (let j = i + 1; j < boxes.length; j++) {
      if (overlap(boxes[i][1], boxes[j][1])) failures.push(`${name}: ${boxes[i][0]} overlaps ${boxes[j][0]}`);
    }
  }

  // A flight key on a non-English layout (Arabic "ش" is the A key) must still
  // take control, the way it does on a US layout.
  if (name === 'desktop' && !baselineRun) {
    await page.evaluate(() => window.dispatchEvent(new KeyboardEvent('keydown', { key: 'ش', code: 'KeyA' })));
    await page.waitForTimeout(300);
    await page.evaluate(() => window.dispatchEvent(new KeyboardEvent('keyup', { key: 'ش', code: 'KeyA' })));
    const badge = await page.locator('.mode-badge').innerText();
    if (!/MANUAL/i.test(badge)) failures.push(`desktop: Arabic-layout A key did not take control (badge: ${badge.trim()})`);
  }
  if (name.startsWith('phone') && (await page.locator('.touch-stick').count()) !== 2) {
    failures.push(`${name}: expected 2 touch sticks`);
  }
  if (errors.length) failures.push(`${name}: page errors: ${errors.join(' | ')}`);
  await ctx.close();
}

// Frame time on the phone profile, 10 s of autopilot.
const ctx = await browser.newContext({ ...devices['Pixel 7'] });
const page = await ctx.newPage();
await page.goto(URL_, { waitUntil: 'load' });
await page.waitForTimeout(3000);
await enterAutopilot(page);
await page.waitForTimeout(3000);
const frames = await page.evaluate(
  () =>
    new Promise((resolve) => {
      const d = [];
      let last = performance.now();
      const end = last + 10000;
      const tick = (now) => {
        d.push(now - last);
        last = now;
        if (now < end) requestAnimationFrame(tick);
        else resolve(d);
      };
      requestAnimationFrame(tick);
    }),
);
await ctx.close();
await browser.close();
stopServer();

const sorted = [...frames].sort((a, b) => a - b);
const median = sorted[Math.floor(sorted.length / 2)];
console.log(`phone median frame time  ${median.toFixed(1)} ms over ${frames.length} frames`);

if (baselineRun) {
  writeFileSync(BASELINE, JSON.stringify({ median }, null, 2));
  console.log(`baseline written to ${BASELINE}`);
} else if (existsSync(BASELINE)) {
  const base = JSON.parse(readFileSync(BASELINE, 'utf8')).median;
  console.log(`baseline (main)          ${base.toFixed(1)} ms`);
  // 10% allowance: software WebGL on a shared machine is noisy run to run.
  if (median > base * 1.1) failures.push(`phone frames slower than main: ${median.toFixed(1)} ms vs ${base.toFixed(1)} ms`);
} else {
  failures.push('no baseline: run with --baseline on main first');
}

if (failures.length) {
  console.error('\nFAIL');
  failures.forEach((f) => console.error('  - ' + f));
  process.exit(1);
}
console.log('\nPASS');
