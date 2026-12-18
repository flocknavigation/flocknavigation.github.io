// Screenshots of the page in headless Chrome. Usage: node tools/shot.mjs <url> <outdir> <width> <height> <name:scrollY|#id[:js]> ...
import { createRequire } from 'node:module';
const puppeteer = createRequire(new URL('../../video/package.json', import.meta.url))('puppeteer-core');
const [url, out, w, h, ...shots] = process.argv.slice(2);
const b = await puppeteer.launch({ executablePath: '/usr/bin/google-chrome', headless: true, args: ['--use-angle=gl-egl', '--ignore-gpu-blocklist', '--hide-scrollbars'] });
const p = await b.newPage(); await p.setViewport({ width: +w, height: +h, deviceScaleFactor: 1, isMobile: +w < 700, hasTouch: +w < 700 });
p.on('console', (m) => { if (['error', 'warn'].includes(m.type())) console.log(m.type(), m.text().slice(0, 600)); }); p.on('pageerror', (e) => console.log('pageerror', e.message)); p.on('requestfailed', (r) => console.log('failed', r.url().slice(0, 120), r.failure()?.errorText));
await p.goto(url, { waitUntil: 'load' }); await new Promise((r) => setTimeout(r, 3500));
for (const s of shots) {
  const [name, at, js] = s.split('::');
  await p.evaluate((a) => { document.documentElement.style.scrollBehavior = 'auto'; scrollTo(0, a.startsWith('#') || a.startsWith('.') ? document.querySelector(a).getBoundingClientRect().top + scrollY - 60 : a.endsWith('%') ? parseFloat(a) / 100 * (document.querySelector('.hero').offsetHeight - innerHeight) : +a); }, at);
  if (js) await p.evaluate(js);
  await new Promise((r) => setTimeout(r, 1600)); await p.screenshot({ path: `${out}/${name}.png` });
}
console.log('overflow', await p.evaluate(() => document.documentElement.scrollWidth - innerWidth), 'height', await p.evaluate(() => document.documentElement.scrollHeight));
await b.close();
