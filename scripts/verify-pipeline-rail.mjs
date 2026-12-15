// Browser verification of the pipeline rail (P0-1/P0-2) — the ui-development
// skill's end-to-end check, kept reproducible. Requires: a scratch server on
// PORT 18079 with a replayed session named ui-test-walk (see
// .ui_dev_design.md), plus playwright + system chrome:
//   mkdir -p /tmp/pw-check && cd /tmp/pw-check && npm i playwright@1.66
//   DATA_DIR=/tmp/pipeline-ui-test PORT=18079 npx tsx src/server.ts &
//   npx tsx scripts/replay-raw-capture.ts --session-id vlp16-batterywalk3-2026-12-13 \
//     --replay-session-id ui-test-walk --speed 4 --skip-seconds 180 --max-seconds 20 \
//     --server-url ws://127.0.0.1:18079/ws/ingest
//   node scripts/verify-pipeline-rail.mjs   # run from a dir where 'playwright' resolves
// The empty-state checks require a FRESH session (no prior clean run): delete
// /tmp/pipeline-ui-test between runs.
// Browser verification of the pipeline rail (P0-1/P0-2), per .ui_dev_design.md:
// open session → rail cards render with honest status → run CLEAN from the UI
// → card flips to done with bars → layer toggle enables → toggle applies the
// filter. Runs headless against the scratch server with real walk data.
import { chromium } from 'playwright';

const BASE = process.env.PCV_RAIL_URL ?? 'http://127.0.0.1:18079';
const results = [];
const check = (name, ok, detail = '') => {
  results.push(`${ok ? 'PASS' : 'FAIL'} — ${name}${detail ? ` (${detail})` : ''}`);
  if (!ok) process.exitCode = 1;
};

const browser = await chromium.launch({ channel: 'chrome', headless: true });
const page = await browser.newPage();
const errors = [];
page.on('pageerror', (error) => errors.push(String(error)));
page.on('response', (r) => { if (r.status() === 404) errors.push('404:' + r.url()); });
page.on('console', (msg) => {
  if (msg.type() === 'error' && !msg.text().includes('404')) errors.push(msg.text());
});

await page.goto(BASE, { waitUntil: 'networkidle' });

// 1. open the session via the sidebar (the sanctioned path)
await page.click('#sidebar-toggle'); // sidebar is open by default; toggle may close it — ensure open
const sidebarOpen = await page.evaluate(() => document.getElementById('sidebar').classList.contains('open'));
if (!sidebarOpen) await page.click('#sidebar-toggle');
await page.waitForSelector('.session-item');
const walkItem = page.locator('.session-item', { hasText: 'ui-test-walk' });
check('session appears in sidebar', await walkItem.count() === 1);
await walkItem.click();
await page.waitForFunction(() => document.getElementById('s-session').textContent === 'ui-test-walk');
check('session connects', true);

// 2. open the pipeline rail
await page.click('#pipeline-toggle');
await page.waitForSelector('#card-trim', { timeout: 5000 });
check('rail renders TRIM card', true);
const hasAlign = await page.locator('#card-align').count();
check('rail renders ALIGN card', hasAlign === 1);
await page.waitForSelector('#card-clean', { timeout: 5000 });
check('rail renders CLEAN card', true);

// 3. honest empty state: layer toggle disabled without a mask
const layerDisabled = await page.locator('#clean-layer').isDisabled();
check('layer toggle disabled without a mask (no silent no-op)', layerDisabled);
const emptyText = await page.locator('#card-clean').textContent();
check('empty state visible', emptyText.includes('never run'));

// 4. run clean from the UI with tuned params
await page.fill('#clean-param-min_hits', '3');
await page.fill('#clean-param-max_pass_ratio', '1.5');
await page.click('#clean-run');
// card flips to running immediately
await page.waitForSelector('#card-clean .ribbon.running', { timeout: 5000 });
check('card flips to running immediately', true);

// 5. poll until done (real python job on 76 spins)
await page.waitForSelector('#card-clean .ribbon.done', { timeout: 120_000 });
check('run completes, ribbon done', true);
const bars = await page.locator('#card-clean .bars').count();
check('kept/removed bars render', bars === 1);
const removedLine = await page.locator('#card-clean').textContent();
check('removed-% summary inline', /removed [\d.]+% of/.test(removedLine));

// 6. layer toggle now enabled; toggling it flips the button and the filter flag
await page.waitForSelector('#clean-layer:not([disabled])', { timeout: 5000 });
const enabled = await page.locator('#clean-layer').isEnabled();
check('layer toggle enabled after a mask exists', enabled);
await page.click('#clean-layer');
await page.waitForSelector('#clean-layer.on', { timeout: 5000 });
check('layer toggle flips on', true);

// 7. run history lists the done run
const history = await page.locator('#card-clean .run-item').count();
check('run history lists the run', history >= 1);

// 8. the run record is visible over HTTP with the UI's params
const runsResponse = await page.evaluate(async () => {
  const r = await fetch('/sessions/ui-test-walk/runs');
  return r.json();
});
const cleanRun = runsResponse.runs.find((r) => r.stage === 'clean' && r.status === 'done');
check('run record params match the UI inputs', cleanRun && cleanRun.params.min_hits === 3 && cleanRun.params.max_pass_ratio === 1.5,
  JSON.stringify(cleanRun?.params));

// 9. no page errors
check('no page errors', errors.length === 0, errors.slice(0, 3).join(' | '));

await browser.close();
console.log(results.join('\n'));
