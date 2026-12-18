// Runs the demo controller over the paper's route, checks it, and bakes the run that the opening replays (data/run.json).
// Usage: node tools/check.mjs
import assert from 'node:assert';
import { readFileSync, writeFileSync } from 'node:fs';
import { Flock, Route, START as ALL, drive, follow, linked, setSpeed, P, obstaclesFrom, distTo, wrap } from '../js/nmpc.js';
const START = ALL.slice(0, 3);                                             // the paper's three robots
const here = new URL('..', import.meta.url);
const map = JSON.parse(readFileSync(new URL('data/map.json', here)));
const obs = obstaclesFrom(map), flock = new Flock(START, obs), route = new Route(map.ref_path, 0.8);
let clear = 9, sep = 9, dev = 0, ms = 0, n = 0, kept = 0, keptMax = 0, hitsMax = 0, far = 0, flips = 0; const turn = [0, 0, 0]; const log = [];
for (let i = 0; i < 900 && !(route.done && i > 60); i++) {
  flock.step(route.control(flock.r[0]));
  const R = flock.r; R.forEach((a, j) => { const b = log.at(-1)?.[j], w = b ? wrap(a.th - b[2]) / P.dt : 0; if (j && w * turn[j] < 0 && Math.abs(w - turn[j]) > 0.4) flips++; turn[j] = w; });
  const c = { x: (R[0].x + R[1].x + R[2].x) / 3, y: (R[0].y + R[1].y + R[2].y) / 3 };
  R.forEach((a, j) => {
    for (const o of obs) { const d = distTo(a.x, a.y, o); if (j && d < clear) clear = d; }
    if (j) { ms += a.ms; n++; kept += a.kept.length; keptMax = Math.max(keptMax, a.kept.length); hitsMax = Math.max(hitsMax, a.hits.length); }
    for (const b of R) if (b !== a) sep = Math.min(sep, Math.hypot(a.x - b.x, a.y - b.y));
  });
  const d = R.reduce((s, a) => s + Math.hypot(a.x - c.x, a.y - c.y), 0) / 3; dev += d; far = Math.max(far, d);
  log.push(R.map((a) => [+a.x.toFixed(3), +a.y.toFixed(3), +a.th.toFixed(3)]));
}
console.log({ steps: log.length, flips, clear: +clear.toFixed(2), sep: +sep.toFixed(2), meanDev: +(dev / log.length).toFixed(2), maxDev: +far.toFixed(2), msMean: +(ms / n).toFixed(2), keptMean: +(kept / n).toFixed(1), keptMax, hitsMax });
assert(route.done, 'leader finishes the route');
assert(clear > 0.65, 'followers stay clear of every obstacle');
assert(flips < 60, 'followers do not shake: few quick reversals of the turn rate');
assert(sep > 0.9, 'robots stay apart');
assert(far < 2.6, 'the flock stays together');
assert(keptMax <= P.rays / P.fs, 'down-sampling bounds the constraint count');
{ // a chain: each follower has only the robot before it as a neighbour
  const f = new Flock(START, obs, true), r = new Route(map.ref_path, 0.8); let near = 9, gap = 0;
  while (!r.done) { f.step(r.control(f.r[0])); for (const j of [1, 2]) { gap = Math.max(gap, Math.hypot(f.r[j].x - f.r[j - 1].x, f.r[j].y - f.r[j - 1].y)); for (const o of obs) near = Math.min(near, distTo(f.r[j].x, f.r[j].y, o)); } }
  console.log({ chain: { clear: +near.toFixed(2), maxGap: +gap.toFixed(2) } });
  assert(near > 0.65 && gap < 2.5, 'a chain stays clear of obstacles and unbroken');
}
for (const barrel of [null, { kind: 'barrel', h: 1, x: -4.4, y: 3.4, r: 0.3 }]) { // the page's leader finishes a lap, also with a barrel in its way
  const all = barrel ? [...obs, barrel] : obs, f = new Flock(START, all), r = new Route(map.ref_path, 0.8), end = r.at(r.length); if (barrel) assert(r.detour(barrel, all), 'there is room beside the barrel');
  let i = 0, near = 9; while (i++ < 900 && !(r.done && Math.hypot(f.r[0].x - end[0], f.r[0].y - end[1]) < 0.35)) { f.step(follow(f, r)); for (const o of all) near = Math.min(near, distTo(f.r[0].x, f.r[0].y, o)); }
  console.log({ lap: { barrel: !!barrel, seconds: i / 10, leaderClear: +near.toFixed(2) } });
  assert(i < 900 && near > 0.45, 'the leader finishes the lap without touching anything');
}
{ // somebody pushing the leader at random places, walls or not: it keeps moving and its body touches nothing
  const f = new Flock(START, obs), outline = [-1, -0.5, 0, 0.5, 1].flatMap((t) => [[0.495 * t, 0.335], [0.495 * t, -0.335], [0.495, 0.335 * t], [-0.495, 0.335 * t]]); let seed = 11, to = [0, 0], near = 9, moved = 0; const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
  for (let i = 0; i < 2400; i++) {
    const a = f.r[0], x = a.x, y = a.y; if (i % 45 === 0) to = [-9 + 18 * rnd(), -8.7 + 17.4 * rnd()];
    const d = Math.hypot(to[0] - x, to[1] - y) + 1e-9; f.step(drive(f, d < 0.5 ? [0, 0] : [(to[0] - x) / d, (to[1] - y) / d])); moved += Math.hypot(a.x - x, a.y - y);
    for (const [u, v] of outline) for (const o of obs) near = Math.min(near, distTo(a.x + u * Math.cos(a.th) - v * Math.sin(a.th), a.y + u * Math.sin(a.th) + v * Math.cos(a.th), o));
  }
  console.log({ drive: { metres: Math.round(moved), smallestGap: +near.toFixed(2) } });
  assert(near > 0.01 && moved > 80, 'the leader can be driven freely without touching anything');
}
writeFileSync(new URL('data/run.json', here), JSON.stringify({ dt: P.dt, poses: log }));
for (const v of [1, 1.5, 2, 2.5]) for (const chain of [false, true]) { // every speed the page offers: the lap ends, nobody touches anything, no follower drops out of LiDAR range
  setSpeed(v); const f = new Flock(START, obs, chain), r = new Route(map.ref_path, v), end = r.at(r.length), cap = 1.5 * r.length / v / P.dt + 100; let i = 0, near = 9, sep = 9, gap = 0;
  while (i++ < cap && !(r.done && Math.hypot(f.r[0].x - end[0], f.r[0].y - end[1]) < 0.35)) {
    f.step(follow(f, r)); const R = f.r;
    for (const j of [1, 2]) { const o = R[chain ? j - 1 : 0]; gap = Math.max(gap, Math.hypot(R[j].x - o.x, R[j].y - o.y)); for (const q of obs) near = Math.min(near, distTo(R[j].x, R[j].y, q)); }
    for (let a = 0; a < 3; a++) for (let b = a + 1; b < 3; b++) sep = Math.min(sep, Math.hypot(R[a].x - R[b].x, R[a].y - R[b].y));
  }
  console.log({ speed: v, chain, seconds: i / 10, followerClear: +near.toFixed(2), apart: +sep.toFixed(2), maxGap: +gap.toFixed(2) });
  assert(i < cap && near > 0.6 && sep > 0.9 && gap < P.range, `a lap at ${v} m/s ends with the flock together and clear of everything`);
}
for (const n of [4, 5]) for (const chain of [false, true]) { // three and four followers at the page's starting speed
  setSpeed(1.5); const f = new Flock(ALL.slice(0, n), obs, chain), r = new Route(map.ref_path, 1.5), end = r.at(r.length), cap = 1.5 * r.length / 1.5 / P.dt + 100; let i = 0, near = 9, sep = 9, gap = 0, ms = 0, cut = 0;
  while (i++ < cap && !(r.done && Math.hypot(f.r[0].x - end[0], f.r[0].y - end[1]) < 0.35)) {
    f.step(follow(f, r)); const R = f.r; ms += R.reduce((t, a) => t + a.ms, 0); if (linked(R, chain).includes(false)) cut++;
    for (let j = 1; j < n; j++) { const o = R[chain ? j - 1 : 0]; gap = Math.max(gap, Math.hypot(R[j].x - o.x, R[j].y - o.y)); for (const q of obs) near = Math.min(near, distTo(R[j].x, R[j].y, q)); }
    for (let a = 0; a < n; a++) for (let b = a + 1; b < n; b++) sep = Math.min(sep, Math.hypot(R[a].x - R[b].x, R[a].y - R[b].y));
  }
  console.log({ followers: n - 1, chain, seconds: i / 10, followerClear: +near.toFixed(2), apart: +sep.toFixed(2), maxGap: +gap.toFixed(2), cutOffSeconds: cut / 10, msPerStep: +(ms / i).toFixed(1) });
  assert(i < cap && near > 0.6 && sep > 0.9 && cut < 30, `a lap with ${n - 1} followers ends clear of everything, with nobody cut off for long`);
}
