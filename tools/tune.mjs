// Tunes the demo's free settings against tools/bench.mjs: keep the best quarter, move towards it, repeat.
// Usage: node tools/tune.mjs <minutes> <log.tsv> ['<starting settings as JSON>']
import { spawn } from 'node:child_process';
import { appendFileSync } from 'node:fs';
import { cpus } from 'node:os';
const [minutes, log, start = '{}'] = process.argv.slice(2), here = new URL('..', import.meta.url).pathname, JOBS = Math.max(2, cpus().length - 2);
// Flock speeds (m/s) and what each counts. 1.5 m/s is where the page starts.
const SPEEDS = { 1: 1, 1.5: 2, 2: 1, 2.5: 1 }, total = Object.values(SPEEDS).reduce((a, b) => a + b);
// name: [start, low, high, log scale]. Only settings the paper does not give. grow.x is the exponent of x over the flock's speed.
const S = { dSep: [1.41, 1.3, 1.6], rs: [0.75, 0.66, 0.85], Rv: [0.0085, 0.002, 0.05, 1], Rw: [0.0125, 0.003, 0.08, 1], up: [0.32, 0.15, 0.6], down: [0.33, 0.2, 0.8], dw: [1.5, 0.7, 4],
  'lead.Rv': [0.006, 0.001, 0.05, 1], 'lead.Rw': [0.0005, 0.0001, 0.02, 1], 'lead.acc': [0.6, 0.3, 1.5],
  'grow.vMax': [1, 0.8, 1.4], 'grow.Rv': [0, -2, 1], 'grow.Rw': [1, 0, 2.5], 'grow.rs': [0, 0, 0.4], 'grow.dSep': [0, 0, 0.4], 'grow.dw': [0, -1, 1], 'grow.lead.Rv': [0, -2, 1], 'grow.lead.Rw': [0, 0, 2.5], 'grow.pw': [0, -2, 0.5] };
const names = Object.keys(S), base = JSON.parse(start), to = (n, v) => { const [, a, b, l] = S[n]; return l ? Math.log(v / a) / Math.log(b / a) : (v - a) / (b - a); }, from = (n, x) => { const [, a, b, l] = S[n]; x = Math.max(0, Math.min(1, x)); return +(l ? a * (b / a) ** x : a + (b - a) * x).toPrecision(4); };
const get = (o, n) => n.split('.').reduce((q, k) => q?.[k], o), set = (o, n, v) => { const k = n.split('.'), last = k.pop(); k.reduce((q, key) => (q[key] ??= {}), o)[last] = v; };
const build = (x) => { const o = structuredClone(base); names.forEach((n, i) => set(o, n, from(n, x[i]))); return o; };
const one = (o, seed, seeds, v) => new Promise((ok) => { let out = ''; const p = spawn('node', [here + 'tools/bench.mjs', JSON.stringify(o), seed, seeds], { env: { ...process.env, SHORT: '1', SPEEDS: v } }); p.stdout.on('data', (d) => (out += d)); p.on('close', () => { try { ok(JSON.parse(out).score); } catch { ok(1e3); } }); });
const pool = async (list, f) => { const out = []; let i = 0; await Promise.all(Array.from({ length: JOBS }, async () => { while (i < list.length) { const k = i++; out[k] = await f(list[k]); } })); return out; };
/** Scores of many settings at once: one process per setting and speed. Returns the weighted mean over the speeds for each. */
const scores = async (list, seed, seeds) => { const jobs = list.flatMap((o, i) => Object.keys(SPEEDS).map((v) => [i, o, v])), r = await pool(jobs, ([, o, v]) => one(o, seed, seeds, v)); return list.map((_, i) => jobs.reduce((s, [k, , v], q) => s + (k === i ? r[q] * SPEEDS[v] / total : 0), 0)); };
const gauss = () => Math.sqrt(-2 * Math.log(1 - Math.random())) * Math.cos(6.283 * Math.random());
let mean = names.map((n) => to(n, get(base, n) ?? S[n][0])), sd = names.map(() => 0.16), best = null; const t0 = Date.now();
for (let gen = 1; (Date.now() - t0) / 6e4 < +minutes; gen++) {
  const seed = 1 + 4 * gen, xs = [mean, ...Array.from({ length: 2 * JOBS - 1 }, () => mean.map((m, i) => Math.max(0, Math.min(1, m + sd[i] * gauss()))))], rs = await scores(xs.map(build), seed, 1);   // new players every round, the same for everyone in it
  const order = xs.map((x, i) => [rs[i], x]).sort((a, b) => a[0] - b[0]), top = order.slice(0, Math.ceil(xs.length / 4));
  mean = mean.map((m, i) => 0.3 * m + 0.7 * top.reduce((s, t) => s + t[1][i], 0) / top.length); sd = sd.map((s, i) => Math.max(0.03, 0.4 * s + 0.6 * Math.sqrt(top.reduce((q, t) => q + (t[1][i] - mean[i]) ** 2, 0) / top.length)));
  // judge the centre on fixed players that the search never sees, so a lucky round cannot win
  const o = build(mean), held = (await Promise.all([500, 504, 508].map((q) => scores([o], q, 2)))).flat(), s = held.reduce((q, r) => q + r, 0) / held.length;
  if (!best || s < best.s) best = { s, o };
  const line = `round ${gen}\tcentre this round ${rs[0].toFixed(1)}, best ${order[0][0].toFixed(1)}\tunseen ${s.toFixed(2)}${best.s === s ? ' kept' : ''}\t${JSON.stringify(o)}`; console.log(line); appendFileSync(log, line + '\n');
}
console.log('BEST', best.s.toFixed(2), JSON.stringify(best.o));
