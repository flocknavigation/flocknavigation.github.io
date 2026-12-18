// Scores how the demo feels to drive, with simulated players. Lower is better.
// Usage: node tools/bench.mjs ['{"dSep":1.2}'] [first seed] [seeds]     env NMPC=<other controller file>, BARRELS=<n extra barrels>,
//        SPEEDS=<flock speeds in m/s, e.g. 0.7,1,2>, COUNT=<followers, 2 to 4>. Each speed gets the players, and laps of the paper's route.
import { readFileSync } from 'node:fs';
import { pathToFileURL } from 'node:url';
const here = new URL('..', import.meta.url), map = JSON.parse(readFileSync(new URL('data/map.json', here)));
const N = await import(process.env.NMPC ? pathToFileURL(process.env.NMPC) : new URL('js/nmpc.js', here));
const { P, Flock, Route, drive, follow, linked, setSpeed, distTo, bodyOf, wrap } = N, F = +(process.env.COUNT || 2), START = N.START.slice(0, 1 + F);   // F followers
const DT = P.dt, STEPS = 600;                                             // one minute per run

// A coarse map for players that steer around things: shortest paths on a 0.4 m grid with 0.8 m clearance.
const G = 0.4, M = 49, at = (i) => -9.6 + i * G;
const grid = (obs) => Array.from({ length: M * M }, (_, q) => { const x = at(q % M), y = at(Math.floor(q / M)); return Math.max(Math.abs(x), Math.abs(y)) < 9.2 && obs.every((o) => distTo(x, y, o) > 0.8); });
const cell = (x, y, ok) => { let b = -1, d = 1e9; for (let q = 0; q < ok.length; q++) if (ok[q]) { const e = (at(q % M) - x) ** 2 + (at(Math.floor(q / M)) - y) ** 2; if (e < d) { d = e; b = q; } } return b; };
function plan(ok, from, to) {
  const s = cell(...from, ok), g = cell(...to, ok), D = new Float64Array(M * M).fill(1e9), back = new Int32Array(M * M).fill(-1), open = [g]; D[g] = 0;   // from the goal, so back[] leads there
  while (open.length) { let k = 0; for (let i = 1; i < open.length; i++) if (D[open[i]] < D[open[k]]) k = i; const q = open.splice(k, 1)[0]; if (q === s) break;
    for (let dx = -1; dx <= 1; dx++) for (let dy = -1; dy <= 1; dy++) { const i = q % M + dx, j = Math.floor(q / M) + dy, r = j * M + i; if (i < 0 || j < 0 || i >= M || j >= M || !ok[r]) continue; const d = D[q] + Math.hypot(dx, dy); if (d < D[r] - 1e-9) { if (D[r] > 1e8) open.push(r); D[r] = d; back[r] = q; } } }
  const out = []; for (let q = s; q >= 0 && out.length < 400; q = back[q]) out.push([at(q % M), at(Math.floor(q / M))]); return out;
}

const PLAYERS = ['keys', 'stick', 'sloppy', 'uturn', 'stopgo', 'tight'];
/** Returns a function (leader, step) -> stick direction for one kind of player. */
function player(kind, rnd, obs, ok) {
  let path = [], goal = null, dir = [0, 0], t0 = 0, held = [0, 0]; const queue = [];
  const spots = []; for (let q = 0; q < ok.length; q++) if (ok[q]) { const x = at(q % M), y = at(Math.floor(q / M)); if (kind !== 'tight' || obs.some((o) => Math.abs(x) < 8.5 && Math.abs(y) < 8.5 && distTo(x, y, o) < 1.1)) spots.push([x, y]); }
  const pick = () => spots[Math.floor(rnd() * spots.length)], eight = ([x, y]) => { if (!x && !y) return [0, 0]; const a = Math.round(Math.atan2(y, x) / (Math.PI / 4)) * Math.PI / 4; return [Math.cos(a), Math.sin(a)]; };
  return (a, i) => {
    let want = dir;
    if (kind === 'sloppy') { if (i % 45 === 0) goal = [-9 + 18 * rnd(), -8.7 + 17.4 * rnd()]; const d = Math.hypot(goal[0] - a.x, goal[1] - a.y); want = d < 0.5 ? [0, 0] : [(goal[0] - a.x) / d, (goal[1] - a.y) / d]; }
    else if (kind === 'uturn') { if (i === 0) { const b = rnd() * 6.28; want = [Math.cos(b), Math.sin(b)]; } else if (i - t0 >= 35 + 20 * rnd()) { t0 = i; const b = Math.atan2(dir[1], dir[0]) + Math.PI + (rnd() - 0.5) * 1.2; want = eight([Math.cos(b), Math.sin(b)]); } }
    else if (kind === 'stopgo') { if (i % 25 === 0) { const b = rnd() * 6.28; want = eight([Math.cos(b), Math.sin(b)]); } else if (i % 25 === 16) want = [0, 0]; }
    else {
      if (!goal || Math.hypot(goal[0] - a.x, goal[1] - a.y) < 0.8 || i % 150 === 0) { goal = pick(); path = plan(ok, [a.x, a.y], goal); }
      let b = 0, d = 1e9; path.forEach(([x, y], k) => { const e = Math.hypot(x - a.x, y - a.y); if (e < d) { d = e; b = k; } });
      const p = path[Math.min(path.length - 1, b + 3)] ?? goal, e = Math.hypot(p[0] - a.x, p[1] - a.y) + 1e-9; want = [(p[0] - a.x) / e, (p[1] - a.y) / e];
      if (kind !== 'stick') { const k = eight(want); if (i - t0 >= 3 || (!held[0] && !held[1])) { if (k[0] !== held[0] || k[1] !== held[1]) t0 = i; held = k; } want = held; }
    }
    dir = want; queue.push(want); return queue.length > 2 ? queue.shift() : [0, 0];      // 0.2 s reaction time
  };
}

// Heading swings of one robot. Returns a function (heading change this step in rad, step) -> 1 when the robot has just turned
// 3 degrees or more one way and then 3 degrees or more back, each within 1 s, else 0.
const swings = () => { let dir = 0, from = 0, t0 = 0, last = 0, th = 0; return (d, i) => {
  let hit = 0; if (Math.abs(d) > 1e-4 && Math.sign(d) !== dir) { const swing = Math.abs(th - from) * 57.3, quick = i - t0 <= 10; if (quick && swing >= 3 && last >= 3) hit = 1; last = quick ? swing : 0; dir = Math.sign(d); from = th; t0 = i; }
  th += d; return hit; }; };
{ // self-check: 5 degrees left and right, four times over, counts 6; a steady turn and a 1 degree wobble count 0
  const count = (ds) => { const f = swings(); return ds.reduce((n, d, i) => n + f(d, i), 0); }, deg = (x) => x / 57.3;
  console.assert(count([...Array(40)].map((_, i) => deg(i % 10 < 5 ? 1 : -1))) === 6 && count(Array(40).fill(deg(2))) === 0 && count([...Array(40)].map((_, i) => deg(i % 2 ? 0.5 : -0.5))) === 0, 'swings() miscounts');
}
const EDGE = []; for (let i = 0; i <= 6; i++) { const t = -1 + i / 3; EDGE.push([0.495 * t, 0.335], [0.495 * t, -0.335], [0.495, 0.335 * t], [-0.495, 0.335 * t]); }
const outline = (a) => { const c = Math.cos(a.th), s = Math.sin(a.th); return EDGE.map(([u, v]) => [a.x + u * c - v * s, a.y + u * s + v * c]); };

export function episode(kind, seed, chain, extra = 0) {
  let s = seed * 7919 + 17; const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647); for (let i = 0; i < 5; i++) rnd();
  const obs = N.obstaclesFrom(map); for (let k = 0; k < extra; k++) { const o = { kind: 'barrel', h: 1, x: -7.5 + 15 * rnd(), y: -7.5 + 15 * rnd(), r: 0.3 }; if (START.every((p) => Math.hypot(p.x - o.x, p.y - o.y) > 1.3)) obs.push(o); }
  const f = new Flock(START, obs, chain), go = player(kind, rnd, obs, grid(obs));
  const V = P.lead.speed, m = { held: 0, asked: 0, lag: 0, lags: 0, lost: 0, strand: 0, twitch: 0, shake: 0, jerk: 0, surge: 0, wall: 0, bump: 0, close: 0, path: 0, cmd: 0, spread: 0 }; const w1 = START.map(() => 0), v1 = START.map(() => 0), quick = START.map(() => []), sw = START.map(() => swings()); let vLead = 0, cmd = [0, 0], since = 0, waiting = false;
  for (let i = 0; i < STEPS; i++) {
    const R = f.r, a = R[0], d = go(a, i), x = a.x, y = a.y, th = R.map((r) => r.th), was = R.map((r) => [r.x, r.y]), on = Math.hypot(...d) > 0.12;
    if (on && (Math.hypot(...cmd) < 0.12 || Math.cos(Math.atan2(d[1], d[0]) - Math.atan2(cmd[1], cmd[0])) < 0.72)) { since = i; waiting = obs.every((o) => [0.4, 0.8, 1.2].every((q) => distTo(a.x + q * d[0], a.y + q * d[1], o) > 0.75)); } cmd = d; if (!on) waiting = false;
    const u = drive(f, d); f.step(u);
    const v = Math.hypot(a.x - x, a.y - y) / DT, along = on ? ((a.x - x) * d[0] + (a.y - y) * d[1]) / DT / Math.hypot(...d) : 0;
    m.path += v * DT; if (Math.abs(u[0] - vLead) > 0.44 * V) m.jerk++; vLead = u[0];
    if (on) { m.cmd += V * DT; if (waiting && (along > 0.6 * V || i - since > 20)) { m.lag += (i - since + 1) * DT; m.lags++; waiting = false; } if (i - since > 8) { m.asked++; if (v < 0.19 * V) m.held++; } }
    const ok = linked(R, chain);                                          // strand: no neighbours in range lead to the leader
    for (let j = 1; j <= F; j++) {
      const q = R[chain ? j - 1 : 0], far = Math.hypot(R[j].x - q.x, R[j].y - q.y); if (far > 3) m.lost++; if (!ok[j]) m.strand++; m.spread += Math.max(0, far - 1.5);
      const vj = Math.hypot(R[j].x - was[j][0], R[j].y - was[j][1]) / DT; if (Math.abs(vj - v1[j]) > 0.44 * V) m.surge++; v1[j] = vj;
      const w = wrap(R[j].th - th[j]) / DT; m.twitch += sw[j](w * DT, i); if (w * w1[j] < 0 && Math.abs(w - w1[j]) > 0.4) { quick[j].push(i); if (quick[j].filter((t) => t > i - 6).length === 3) m.shake++; } w1[j] = w;
    }
    let gw = 9, gr = 9; R.forEach((r, j) => { for (const p of outline(r)) { for (const o of obs) gw = Math.min(gw, distTo(...p, o)); for (let k = j + 1; k <= F; k++) gr = Math.min(gr, distTo(...p, bodyOf(R[k]))); } });
    if (gw < 0.005) m.wall++; if (gr < 0.005) m.bump++; if (Math.min(gw, gr) < 0.04) m.close++;
  }
  const k = 1 / STEPS; return { held: m.held / Math.max(1, m.asked), lag: m.lags ? m.lag / m.lags : 0, lost: m.lost * k / F, strand: m.strand * k / F, twitch: m.twitch / 6 / F, shake: m.shake / F, jerk: m.jerk / 6, surge: m.surge / 6 / F, wall: m.wall * k, bump: m.bump * k, close: m.close * k, pace: 1 - Math.min(1, m.path / Math.max(1, m.cmd)), spread: m.spread * k / F };
}
/** One lap of the paper's route at the flock's speed, as the page drives it. Two seeds in three drop a barrel on the route. */
export function lap(seed, chain) {
  let s = seed * 7919 + 17; const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647); for (let i = 0; i < 5; i++) rnd();
  const obs = N.obstaclesFrom(map), V = P.lead.speed, r = new Route(map.ref_path, V), end = r.at(r.length);
  for (let k = 0; seed % 3 && k < 30; k++) { const p = r.at(4 + rnd() * (r.length - 8)), o = { kind: 'barrel', h: 1, x: p[0] + 0.6 * (rnd() - 0.5), y: p[1] + 0.6 * (rnd() - 0.5), r: 0.3 }; if (obs.every((q) => distTo(o.x, o.y, q) > 0.9) && r.detour(o, [...obs, o])) { obs.push(o); break; } }
  const f = new Flock(START, obs, chain), ideal = r.length / V / DT, m = { held: 0, lost: 0, strand: 0, twitch: 0, shake: 0, jerk: 0, surge: 0, wall: 0, bump: 0, close: 0, spread: 0 }; const w1 = START.map(() => 0), v1 = START.map(() => 0), quick = START.map(() => []), sw = START.map(() => swings()); let vLead = 0, n = 0;
  while (n < 1.6 * ideal + 100 && !(r.done && Math.hypot(f.r[0].x - end[0], f.r[0].y - end[1]) < 0.35)) {
    const R = f.r, a = R[0], th = R.map((q) => q.th), was = R.map((q) => [q.x, q.y]), u = follow(f, r); f.step(u); n++;
    if (Math.hypot(a.x - was[0][0], a.y - was[0][1]) / DT < 0.19 * V) m.held++; if (n > 1 && Math.abs(u[0] - vLead) > 0.44 * V) m.jerk++; vLead = u[0];
    const ok = linked(R, chain);                                          // strand: no neighbours in range lead to the leader
    for (let j = 1; j <= F; j++) {
      const q = R[chain ? j - 1 : 0], far = Math.hypot(R[j].x - q.x, R[j].y - q.y); if (far > 3) m.lost++; if (!ok[j]) m.strand++; m.spread += Math.max(0, far - 1.5);
      const vj = Math.hypot(R[j].x - was[j][0], R[j].y - was[j][1]) / DT; if (Math.abs(vj - v1[j]) > 0.44 * V) m.surge++; v1[j] = vj;
      const w = wrap(R[j].th - th[j]) / DT; m.twitch += sw[j](w * DT, n); if (w * w1[j] < 0 && Math.abs(w - w1[j]) > 0.4) { quick[j].push(n); if (quick[j].filter((t) => t > n - 6).length === 3) m.shake++; } w1[j] = w;
    }
    let gw = 9, gr = 9; R.forEach((q, j) => { for (const p of outline(q)) { for (const o of obs) gw = Math.min(gw, distTo(...p, o)); for (let k = j + 1; k <= F; k++) gr = Math.min(gr, distTo(...p, bodyOf(R[k]))); } });
    if (gw < 0.005) m.wall++; if (gr < 0.005) m.bump++; if (Math.min(gw, gr) < 0.04) m.close++;
  }
  const k = 1 / n, ten = n / 100;   // pace: how late the lap ends, as a share of the time it should take
  return { held: m.held * k, lag: 0, lost: m.lost * k / F, strand: m.strand * k / F, twitch: m.twitch / ten / F, shake: m.shake / (ten / 6) / F, jerk: m.jerk / ten, surge: m.surge / ten / F, wall: m.wall * k, bump: m.bump * k, close: m.close * k, pace: Math.min(1, Math.max(0, n / ideal - 1)), spread: m.spread * k / F };
}
// What a point costs: the leader not moving when asked, slow answers, followers left behind, heading swings of 3 degrees
// or more there and back per 10 s, shakes (three quick reversals in 0.6 s) per robot and minute, jerks of the leader and of a follower
// (a speed step of more than 0.44 of the flock's speed) per 10 s, contact.
export const score = (m) => 100 * m.held + 30 * m.lag + 60 * m.lost + 120 * m.strand + 6 * m.twitch + 6 * m.shake + 4 * m.jerk + 4 * m.surge + 40 * m.pace + 1500 * m.wall + 1500 * m.bump + 20 * m.close;
const merge = (to, o) => { for (const k in o) if (o[k] && typeof o[k] === 'object') merge((to[k] ??= {}), o[k]); else to[k] = o[k]; };
/** Mean metrics and score over the speeds: the players count two thirds, the laps one third. */
export function bench(over = {}, seed0 = 1, seeds = 2, extra = 0, speeds = [P.lead.speed]) {
  merge(P, over); const by = {}, drive = [], laps = []; let worst = 0;
  const add = (list, key, m) => { m.score = score(m); list.push(m); worst = Math.max(worst, m.score); (by[key] ??= []).push(m); };
  for (const v of speeds) {
    setSpeed(v);
    for (const kind of PLAYERS) for (const chain of [false, true]) for (let k = 0; k < seeds; k++) add(drive, `${v} ${kind} ${chain ? 'chain' : 'all'}`, episode(kind, seed0 + k, chain, extra));
    for (const chain of [false, true]) for (let k = 0; k <= seeds; k++) add(laps, `${v} route ${chain ? 'chain' : 'all'}`, lap(seed0 * 3 + k, chain));
  }
  const mean = (l) => Object.fromEntries(Object.keys(l[0]).map((q) => [q, +(l.reduce((t, m) => t + m[q], 0) / l.length).toFixed(4)]));
  const d = mean(drive), l = mean(laps), all = Object.fromEntries(Object.keys(d).map((q) => [q, +((2 * d[q] + l[q]) / 3).toFixed(4)]));
  const per = Object.fromEntries(speeds.map((v) => { const pick = (list) => mean(Object.entries(by).filter(([q]) => q.startsWith(`${v} `) && list === q.includes(' route ')).flatMap(([, x]) => x)).score; return [v, +((2 * pick(false) + pick(true)) / 3).toFixed(1)]; }));
  return { ...all, worst: +worst.toFixed(1), drive: d.score, laps: l.score, per, by: Object.fromEntries(Object.entries(by).map(([q, x]) => [q, mean(x)])) };
}
if (process.argv[1]?.endsWith('bench.mjs')) {
  const r = bench(JSON.parse(process.argv[2] || '{}'), +(process.argv[3] || 1), +(process.argv[4] || 2), +(process.env.BARRELS || 0), process.env.SPEEDS?.split(',').map(Number));
  if (process.env.SHORT) console.log(JSON.stringify({ ...r, by: undefined })); else { console.table(r.by); console.log({ ...r, by: undefined }); }
}
