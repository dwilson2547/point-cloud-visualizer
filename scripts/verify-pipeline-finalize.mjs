// Browser verification of P1-6 (finalize on a live session row). Requires the
// scratch server (18079) plus a LIVE session: hold one open with a tiny WS
// client (create_session, keep the socket open) before running. The row check
// looks for the .live tag element — never match the id text, which may itself
// contain "live" (the bug this script's first version had).
import { chromium } from 'playwright';
const results = [];
const check = (name, ok, detail = '') => results.push(`${ok ? 'PASS' : 'FAIL'} — ${name}${detail ? ` (${detail})` : ''}`);
const browser = await chromium.launch({ channel: 'chrome', headless: true });
const page = await browser.newPage();
const errors = [];
page.on('pageerror', (e) => errors.push(String(e)));
await page.goto('http://127.0.0.1:18079', { waitUntil: 'networkidle' });
await page.waitForSelector('.session-item');
const liveRow = page.locator('.session-item', { hasText: 'live-check' });
check('live session row appears', await liveRow.count() === 1);
const finalizeBtn = liveRow.locator('.finalize');
check('finalize button on the live row', await finalizeBtn.count() === 1);
page.once('dialog', (d) => d.accept());
await finalizeBtn.click();
await page.waitForFunction(() => {
  const row = [...document.querySelectorAll('.session-item')].find((el) => el.textContent.includes('live-check'));
  return row && row.querySelector('.live') === null; // the live TAG, not the id text
}, null, { timeout: 10_000 });
check('finalize marks the session closed (live tag gone)', true);
const res = await page.evaluate(async () => {
  const r = await fetch('/sessions');
  const d = await r.json();
  return d.find((s) => s.sessionId === 'live-check');
});
check('session closed server-side', res && res.closed === true);
check('no page errors', errors.length === 0, errors.join(' | '));
await browser.close();
console.log(results.join('\n'));
