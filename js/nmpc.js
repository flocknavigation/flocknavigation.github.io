// Decentralized NMPC flock controller for the page demo, after Gerdpratoom and Yamamoto (2025).
// Frame: map metres, x right, y up, heading th in rad. Equation numbers are the paper's.
// Differences from the paper: projected gradient replaces PANOC, and a kinematic unicycle replaces Gazebo.

export const P = {
  // values given in the paper
  T: 10, Tsep: 5, dt: 0.1, rays: 720, range: 5, fs: 4, gamma: 0.8, beta: 0.5, qst: 0.5, c: 10, rhoSep: 20, levelMax: 3,
  vMin: -0.1, vMax: 1, wMax: 8, box: 10,
  // not given in the paper, set for this page with tools/tune.mjs
  dSep: 1.425, rs: 0.72, rb: 0.63, near: 1, Rv: 0.0092, Rw: 0.0154,
  // the solver: gradient steps per penalty level, and how much longer a step is for the turn rate than for the speed
  iters: 40, pw: 12,
  // the followers' acceleration: how much the speed may rise and fall per step (m/s), and the turn rate change (rad/s)
  up: 0.275, down: 0.318, dw: 2.72,
  // the leader when somebody drives it: its own weights, top speed (m/s), the push angle that makes it turn on the spot (rad)
  // and how fast (rad/s), how much its speed may rise and fall per step, and how fast its target on the route picks up speed (m/s2)
  lead: { rs: 0.635, Rv: 0.0058, Rw: 0.00024, speed: 0.8, turn: 1.8, spin: 6.3, up: 0.32, down: 0.33, acc: 0.58 },
  // how the settings above change with the flock's speed v: the value at 0.8 m/s times (v / 0.8) ** exponent
  grow: { vMax: 1.06, Rv: 0.19, Rw: 1.13, rs: 0.064, dSep: 0.027, up: 1, down: 1, dw: 0.17, pw: -0.064, lead: { Rv: -0.17, Rw: 0.13, up: 1, down: 1 } },
};
let base;
/** Set the flock's speed v in m/s: the leader's top speed, and every setting in P.grow. Example: setSpeed(1.6) doubles vMax. */
export function setSpeed(v) {
  base ??= structuredClone(P); const s = v / base.lead.speed;
  const put = (to, from, g) => { for (const k in g) if (typeof g[k] === 'object') put(to[k], from[k], g[k]); else to[k] = from[k] * s ** g[k]; };
  put(P, base, P.grow); P.vMax = Math.max(base.vMax, P.vMax); P.lead.speed = v;       // the followers never get slower than in the paper
}
const TAU = 2 * Math.PI;
export const wrap = (a) => a - TAU * Math.round(a / TAU);

/** Turn map.json into collision shapes. Traced outlines include shadows, so true body sizes are set here. */
export function obstaclesFrom(map) {
  const rect = (r, hw, kind, h) => ({ rect: true, kind, h, x: r.cx, y: r.cy, hl: r.len / 2, hw, yaw: r.yaw, c: Math.cos(r.yaw), s: Math.sin(r.yaw) });
  const disc = (o, r, kind, h) => ({ kind, h, x: o.x, y: o.y, r });
  return [
    ...map.barriers.map((r) => rect(r, 0.27, 'barrier', 1.14)),
    ...map.dumpsters.map((r) => rect(r, r.wid / 2, 'dumpster', 1.3)),
    ...map.barrels.map((o) => disc(o, 0.3, 'barrel', 1)),
    ...map.hydrants.map((o) => disc(o, 0.17, 'hydrant', 0.75)),
    ...map.cones.map((o) => disc(o, 0.2, 'cone', 0.7)),
  ];
}
export const bodyOf = (p) => ({ rect: true, x: p.x, y: p.y, hl: 0.495, hw: 0.335, c: Math.cos(p.th), s: Math.sin(p.th) });

const rayRect = (ox, oy, dx, dy, r) => {
  const ex = ox - r.x, ey = oy - r.y;
  const px = ex * r.c + ey * r.s, py = -ex * r.s + ey * r.c, vx = dx * r.c + dy * r.s, vy = -dx * r.s + dy * r.c;
  let t0 = -Infinity, t1 = Infinity;
  for (const [p, v, h] of [[px, vx, r.hl], [py, vy, r.hw]]) {
    if (Math.abs(v) < 1e-9) { if (Math.abs(p) > h) return Infinity; continue; }
    const a = (-h - p) / v, b = (h - p) / v;
    t0 = Math.max(t0, Math.min(a, b)); t1 = Math.min(t1, Math.max(a, b));
  }
  return t0 > 0 && t0 <= t1 ? t0 : Infinity;
};
const rayDisc = (ox, oy, dx, dy, c) => {
  const fx = ox - c.x, fy = oy - c.y, b = fx * dx + fy * dy, q = b * b - (fx * fx + fy * fy - c.r * c.r);
  if (q < 0) return Infinity;
  const t = -b - Math.sqrt(q);
  return t > 0 ? t : Infinity;
};
/** Distance in metres from a point to an obstacle's surface (negative inside a disc, 0 inside a rectangle). */
export const distTo = (x, y, o) => {
  if (!o.rect) return Math.hypot(x - o.x, y - o.y) - o.r;
  const ex = x - o.x, ey = y - o.y;
  return Math.hypot(Math.max(0, Math.abs(ex * o.c + ey * o.s) - o.hl), Math.max(0, Math.abs(-ex * o.s + ey * o.c) - o.hw));
};

/** Simulated 2D LiDAR: 720 rays over 360 degrees from the heading, counterclockwise. Returns hits {x, y, r} within range. */
export function scan(me, obstacles, others) {
  const near = [...obstacles.filter((o) => distTo(me.x, me.y, o) < P.range), ...others.map(bodyOf)], hits = [];
  for (let k = 0; k < P.rays; k++) {
    const a = me.th + k * TAU / P.rays, dx = Math.cos(a), dy = Math.sin(a);
    let best = P.range, hit = false;
    for (const o of near) {
      const t = o.rect ? rayRect(me.x, me.y, dx, dy, o) : rayDisc(me.x, me.y, dx, dy, o);
      if (t < best) { best = t; hit = true; }
    }
    if (hit) hits.push({ x: me.x + dx * best, y: me.y + dy * best, r: best });
  }
  return hits;
}

/** Point cloud processing (Eqs. 13 to 18). Marks each hit with .front, .close and .keep, and returns the kept ones.
 *  Added here: points within P.near count even behind the reference plane. A follower driving beside the leader has its
 *  average position to the side, and the filter alone would drop the wall on its other side. */
export function reduce(hits, me, bar, others) {
  const nx = bar.x - me.x, ny = bar.y - me.y;
  for (const h of hits) { h.front = nx * (h.x - me.x) + ny * (h.y - me.y) >= 0; h.close = h.keep = false; }
  const used = hits.filter((h) => h.front || h.r < P.near);
  for (let i = 0; i < used.length; i += P.fs) used.slice(i, i + P.fs).reduce((a, b) => (b.r < a.r ? b : a)).close = true;
  for (const h of hits) h.keep = h.close && others.every((o) => Math.hypot(h.x - o.x, h.y - o.y) > P.rb);
  return hits.filter((h) => h.keep);
}

/** Unicycle prediction from one constant input, as the leader shares it. Returns T+1 states {x, y, th, vx, vy}. */
export function rollout(p, u) {
  const out = [{ ...p, vx: u[0] * Math.cos(p.th), vy: u[0] * Math.sin(p.th) }];
  for (let k = 0; k < P.T; k++) {
    const a = out[k], vx = u[0] * Math.cos(a.th), vy = u[0] * Math.sin(a.th);
    out.push({ x: a.x + P.dt * vx, y: a.y + P.dt * vy, th: a.th + P.dt * u[1], vx, vy });
  }
  return out;
}

/** One follower's NMPC problem (Eqs. 21 and 22). ref: T+1 targets {x, y, vx, vy}; near: neighbour predictions; pts: kept points.
 *  was: the input [v, w] applied last step. With it, the first input stays within the robot's acceleration (P.up, P.down, P.dw). */
export function solve(me, ref, near, pts, warm, { rs, Rv, Rw } = P, iters = P.iters, was) {
  const { T, dt, Tsep } = P, n = 2 * T;
  const X = new Float64Array(T + 1), Y = new Float64Array(T + 1), H = new Float64Array(T + 1);
  const q = P.qst / (1 + P.c * ((ref[0].x - me.x) ** 2 + (ref[0].y - me.y) ** 2)), qp = 1 - q;                // Eq. 12
  const reach = P.vMax * T * dt + rs, obs = pts.filter((h) => h.r < reach), rs2 = rs ** 2, ds2 = P.dSep ** 2;
  const gx = new Float64Array(T + 1), gy = new Float64Array(T + 1);

  // Cost and, when g is given, its gradient by the adjoint of the unicycle model.
  const cost = (u, mu, g) => {
    X[0] = me.x; Y[0] = me.y; H[0] = me.th;
    let J = 0, disc = 1;
    for (let k = 0; k < T; k++) {
      X[k + 1] = X[k] + dt * u[2 * k] * Math.cos(H[k]); Y[k + 1] = Y[k] + dt * u[2 * k] * Math.sin(H[k]); H[k + 1] = H[k] + dt * u[2 * k + 1];
    }
    for (let k = 0; k < T; k++) {
      const v = u[2 * k], w = u[2 * k + 1], c = Math.cos(H[k]), s = Math.sin(H[k]), r = ref[k + 1];
      const ex = X[k + 1] - r.x, ey = Y[k + 1] - r.y, fx = v * c - r.vx, fy = v * s - r.vy;
      J += Rv * v * v + Rw * w * w + disc * (qp * (ex * ex + ey * ey) + q * (fx * fx + fy * fy));          // Eq. 2
      let ax = 2 * disc * qp * ex, ay = 2 * disc * qp * ey;
      for (const h of obs) {                                                                                    // Eq. 20, penalty
        const dx = X[k + 1] - h.x, dy = Y[k + 1] - h.y, e = rs2 - dx * dx - dy * dy;
        if (e > 0) { J += mu * e * e; ax -= 4 * mu * e * dx; ay -= 4 * mu * e * dy; }
      }
      for (const nb of near) {
        const dx = X[k + 1] - nb[k + 1].x, dy = Y[k + 1] - nb[k + 1].y, d2 = dx * dx + dy * dy;
        if (k < Tsep) { const e = ds2 - d2; if (e > 0) { J += mu * e * e; ax -= 4 * mu * e * dx; ay -= 4 * mu * e * dy; } }  // Eq. 5
        else { const d = Math.sqrt(d2) + 1e-9, e = P.dSep - d; if (e > 0) { J += P.rhoSep * disc * e * e; ax -= 2 * P.rhoSep * disc * e * dx / d; ay -= 2 * P.rhoSep * disc * e * dy / d; } }  // Eqs. 6, 7
      }
      for (const [z, sgn] of [[X[k + 1], 1], [Y[k + 1], 0]]) { const e = Math.abs(z) - P.box; if (e > 0) { J += mu * e * e; if (sgn) ax += 2 * mu * e * Math.sign(z); else ay += 2 * mu * e * Math.sign(z); } }
      gx[k + 1] = ax; gy[k + 1] = ay; disc *= P.gamma;
    }
    if (g) {
      let lx = 0, ly = 0, lh = 0;
      for (let k = T - 1; k >= 0; k--) {
        const v = u[2 * k], c = Math.cos(H[k]), s = Math.sin(H[k]), d = P.gamma ** k, r = ref[k + 1];
        const fx = 2 * d * q * (v * c - r.vx), fy = 2 * d * q * (v * s - r.vy);
        lx += gx[k + 1]; ly += gy[k + 1];
        g[2 * k] = 2 * Rv * v + fx * c + fy * s + dt * (lx * c + ly * s);
        g[2 * k + 1] = 2 * Rw * u[2 * k + 1] + dt * lh;
        lh += v * (fy * c - fx * s) + dt * v * (ly * c - lx * s);
      }
    }
    return J;
  };

  const hi = [P.vMax, P.wMax], lo = [P.vMin, -P.wMax];
  if (was) { hi[0] = Math.min(hi[0], Math.max(lo[0], was[0]) + P.up); lo[0] = Math.min(hi[0], Math.max(lo[0], was[0] - P.down)); hi[1] = Math.min(hi[1], was[1] + P.dw); lo[1] = Math.max(lo[1], was[1] - P.dw); }
  const clip = (i, z) => (i < 2 ? Math.max(lo[i], Math.min(hi[i], z)) : i % 2 ? Math.max(-P.wMax, Math.min(P.wMax, z)) : Math.max(P.vMin, Math.min(P.vMax, z)));
  // Two starting points: the last plan shifted by one step, and "turn to the target, then drive". The second one
  // gets a robot out when its target is right behind it, where the first is stuck backing up.
  const e = wrap(Math.atan2(ref[T].y - me.y, ref[T].x - me.x) - me.th);
  const starts = [(i) => (warm ? warm[Math.min(i + 2, n - 2 + (i % 2))] : 0), (i) => (i % 2 ? (i < 10 ? e / (5 * dt) : 0) : i < 8 ? 0 : 0.8 * P.vMax)];
  const g = new Float64Array(n), z = new Float64Array(n);
  let bestJ = Infinity, best = null;
  for (const start of starts) {
    const u = Float64Array.from({ length: n }, (_, i) => clip(i, start(i)));
    let t = 0.05, J = 0;
    for (const mu of [20, 100]) {
      J = cost(u, mu, g);
      for (let it = 0; it < iters; it++) {
        let ok = false, moved = 0;
        for (let bt = 0; bt < 12; bt++, t *= 0.5) {
          let dec = 0; moved = 0;
          for (let i = 0; i < n; i++) { const s = i % 2 ? P.pw : 1; z[i] = clip(i, u[i] - t * s * g[i]); const d = z[i] - u[i]; dec += d * d / (t * s); moved += d * d; }
          if (cost(z, mu) <= J - 0.1 * dec) { ok = true; break; }
        }
        if (!ok || moved < 1e-9) break;
        u.set(z); t *= 1.8; J = cost(u, mu, g);
      }
      t = Math.max(t, 1e-3);
    }
    // Compare the two by where they lead. Counting the turning effort too made a robot prefer creeping backwards at
    // 0.1 m/s over turning round, and it got left behind.
    for (let k = 0; k < T; k++) J -= Rw * u[2 * k + 1] ** 2;
    if (J < bestJ) { bestJ = J; best = u; }
  }
  const u = best;
  cost(u, 100);
  return { u, path: Array.from(X, (x, k) => ({ x, y: Y[k], th: H[k], vx: k ? (x - X[k - 1]) / dt : u[0] * Math.cos(me.th), vy: k ? (Y[k] - Y[k - 1]) / dt : u[0] * Math.sin(me.th) })) };
}

/** Flock of one leader (index 0) and its followers. step(u) advances everybody by dt; u = [v, w] drives the leader.
 *  chain = false: every robot in range is a neighbour, as in the paper. chain = true: each follower has one neighbour,
 *  the robot before it, and every other robot is only LiDAR points to it, so an obstacle. */
export class Flock {
  constructor(poses, obstacles, chain = false) {
    this.obstacles = obstacles; this.chain = chain;
    this.r = poses.map((p, i) => ({ ...p, level: i ? P.levelMax : 0, path: rollout(p, [0, 0]), u: null, hits: [], kept: [], bar: null, ms: 0 }));
  }
  step(uLead) {
    const R = this.r, snap = R.map((a) => ({ x: a.x, y: a.y, th: a.th, level: a.level, path: a.path }));
    // Robots plan in turn, each with the newest plans of the others. Planning all at once made both followers correct
    // the same gap in the same step, overshoot, and shake.
    const plan = (a, i) => {
      if (!i) { const p = rollout(a, uLead); snap[0].path = a.wish ?? p; a.wish = null; return p; }
      const t0 = performance.now(), me = snap[i];
      const near = snap.filter((o, j) => (this.chain ? j === i - 1 : j !== i) && Math.hypot(o.x - me.x, o.y - me.y) <= P.range);
      a.level = Math.min(P.levelMax, 1 + Math.min(P.levelMax, ...near.map((o) => o.level)));                   // Eq. 8
      a.hits = scan(a, this.obstacles, snap.filter((_, j) => j !== i));
      const all = [{ ...me, level: a.level }, ...near];
      const v0 = me.path[0], ref = [];
      const wp = all.map((o) => 2 ** -o.level), wv = all.map((o) => (v0.vx * (o.x - me.x) + v0.vy * (o.y - me.y) >= 0 ? 1 : P.beta));  // Eqs. 9, 10
      const sp = wp.reduce((x, y) => x + y), sv = wv.reduce((x, y) => x + y);
      for (let k = 0; k <= P.T; k++) {
        const r = { x: 0, y: 0, vx: 0, vy: 0 };
        all.forEach((o, j) => { const s = o.path[k]; r.x += wp[j] / sp * s.x; r.y += wp[j] / sp * s.y; r.vx += wv[j] / sv * s.vx; r.vy += wv[j] / sv * s.vy; });
        ref.push(r);
      }
      a.bar = ref[0];
      a.kept = reduce(a.hits, a, a.bar, near);
      const sol = solve(a, ref, near.map((o) => o.path), a.kept, a.u, P, P.iters, a.u ? [a.u[0], a.u[1]] : [0, 0]);
      a.u = sol.u; a.ms = performance.now() - t0;
      return sol.path;
    };
    const next = R.map((a, i) => { const p = plan(a, i); if (i) snap[i].path = p; return p; });
    // Everyone moves one step. The shared prediction is what is left of the plan, with its last step held.
    R.forEach((a, i) => {
      const p = next[i], e = p[P.T];
      a.x = p[1].x; a.y = p[1].y; a.th = p[1].th;
      a.path = [...p.slice(1), { ...e, x: e.x + P.dt * e.vx, y: e.y + P.dt * e.vy }];
    });
  }
}

/** Leader route tracker (Eq. 26) along a polyline, with the target a short way ahead. */
export class Route {
  constructor(pts, speed = 0.9) {
    this.pts = pts; this.speed = speed; this.s = 0; this.cum = [0];
    for (let i = 1; i < pts.length; i++) this.cum.push(this.cum[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]));
    this.length = this.cum.at(-1);
  }
  at(s) {
    s = Math.max(0, Math.min(this.length - 1e-6, s));
    let a = 0, b = this.cum.length - 1;
    while (b - a > 1) { const m = (a + b) >> 1; if (this.cum[m] <= s) a = m; else b = m; }
    const f = (s - this.cum[a]) / (this.cum[b] - this.cum[a]), p = this.pts[a], q = this.pts[b];
    return [p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])];
  }
  /** Bend the route around a disc o put on it, on the side with more room. Returns false where neither side has any. */
  detour(o, obstacles) {
    const R = o.r + 0.72, L = 2, rest = obstacles.filter((q) => q !== o);       // keep R from its centre, spread the bend over L either way
    let at = 0, best = Infinity; for (let s = 0; s < this.length; s += 0.05) { const q = this.at(s), d = Math.hypot(q[0] - o.x, q[1] - o.y); if (d < best) { best = d; at = s; } }
    if (best >= R) return true;
    const a = this.at(at - 0.2), b = this.at(at + 0.2), n = Math.hypot(b[0] - a[0], b[1] - a[1]), tx = (b[0] - a[0]) / n, ty = (b[1] - a[1]) / n;
    const bent = [1, -1].map((side) => {
      const pts = []; let room = 9;
      for (let s = 0; s <= this.length; s += 0.1) {
        const p = this.at(s), along = (p[0] - o.x) * tx + (p[1] - o.y) * ty, across = side * ((p[1] - o.y) * tx - (p[0] - o.x) * ty);
        if (Math.abs(s - at) < L + 0.5 && Math.abs(along) < L) {
          const push = Math.max(0, R * Math.cos(along / L * Math.PI / 2) ** 0.7 - across); p[0] -= side * push * ty; p[1] += side * push * tx;
          if (push > 0.02) room = Math.min(room, ...rest.map((q) => distTo(p[0], p[1], q)));
        }
        pts.push(p);
      }
      return { pts, room };
    }).sort((p, q) => q.room - p.room)[0];
    if (bent.room < 0.5) return false;
    const s = this.s / this.length; Object.assign(this, new Route(bent.pts, this.speed)); this.s = s * this.length; return true;
  }
  /** Join the route at the nearest point that can be reached in a straight line, or the nearest one if there is none. */
  join(p, obstacles) {
    let best = Infinity, at = 0;
    for (let s = 0; s < this.length; s += 0.2) {
      const q = this.at(s), d = Math.hypot(q[0] - p.x, q[1] - p.y), m = Math.ceil(d / 0.2);
      let open = true; for (let i = 1; open && i < m; i++) { const x = p.x + (q[0] - p.x) * i / m, y = p.y + (q[1] - p.y) * i / m; open = obstacles.every((o) => distTo(x, y, o) > 0.5); }
      const cost = d + (open ? 0 : 100); if (cost < best) { best = cost; at = s; }
    }
    this.s = at; this.v = 0;
  }
  get done() { return this.s >= this.length; }
  control(p) {
    const ahead = this.at(this.s + 0.7), end = this.at(this.length), dx = ahead[0] - p.x, dy = ahead[1] - p.y;
    if (Math.hypot(end[0] - p.x, end[1] - p.y) < 0.15) { this.s = this.length; return [0, 0]; }
    this.s = Math.min(this.length, this.s + this.speed * P.dt);
    const e = wrap(Math.atan2(dy, dx) - p.th);
    return [Math.min(this.speed, 1.3 * Math.hypot(dx, dy)) * Math.max(0, Math.cos(e)), Math.max(-2.5, Math.min(2.5, 3 * e))];
  }
}

// The leader's own problem: a follower's, with a moving target at(k) = [x, y, vx, vy] and no neighbours. Other robots are
// LiDAR points to it like everything else, so it slides past them. rs: distance kept from its centre to any point.
const steer = (flock, at, rs) => {
  const a = flock.r[0], ref = Array.from({ length: P.T + 1 }, (_, k) => { const [x, y, vx, vy] = at(k); return { x, y, vx, vy }; });
  a.u = solve(a, ref, [], reduce(scan(a, flock.obstacles, flock.r.slice(1)), a, ref[P.T], []), a.u, { ...P.lead, rs }).u;
  return [a.u[0], a.u[1]];
};
/** Leader input that follows a route and gets around things put on it since. Moves route.s on. */
export function follow(flock, route) {
  const RS = 0.5, a = flock.r[0], { dt } = P, t = route.at(route.s);                       // the paper's route passes 0.5 m from the dumpster
  const v = (route.v = Math.min(route.speed, (route.v ?? 0) + P.lead.acc * dt));           // the target picks up speed gently: a follower facing the other way has to turn round first
  if (Math.hypot(t[0] - a.x, t[1] - a.y) < 1) route.s = Math.min(route.length, route.s + v * dt);   // wait for the leader
  while (route.s < route.length && flock.obstacles.some((o) => distTo(...route.at(route.s), o) < RS - 0.03)) route.s = Math.min(route.length, route.s + 0.05);   // skip what is covered
  return steer(flock, (k) => { const s = route.s + v * k * dt, p = route.at(s), q = route.at(s + 0.05); return [...p, (q[0] - p[0]) / 0.05 * v, (q[1] - p[1]) / 0.05 * v]; }, RS);
}
/** Leader input for a direction [x, y] of length 0 to 1, as from a stick. */
export function drive(flock, [x, y]) {
  const a = flock.r[0], L = P.lead, n = Math.hypot(x, y), v = L.speed * Math.min(1, n), was = a.v ?? 0;
  const out = (q, w) => { a.v = q > was ? Math.min(q, was + L.up) : Math.max(q, was - L.down); return [a.v, w]; };
  a.wish = null;
  if (n < 0.12) { a.u = null; return out(0, 0); }
  const vx = v * x / n, vy = v * y / n, e = wrap(Math.atan2(y, x) - a.th);
  // With followers in the way, share where the push leads instead of the leader's own short plan, so that they make room.
  if (flock.r.slice(1).some((o) => Math.hypot(o.x - a.x, o.y - a.y) < 2 && (o.x - a.x) * vx + (o.y - a.y) * vy > 0)) a.wish = Array.from({ length: P.T + 1 }, (_, k) => ({ x: a.x + vx * k * P.dt, y: a.y + vy * k * P.dt, th: a.th, vx, vy }));
  // Pushed backwards: turn on the spot first. Within its one-second plan, backing up looks cheaper than turning round.
  if (Math.abs(e) > L.turn) { a.u = null; return out(0, Math.sign(e) * L.spin); }
  return out(...steer(flock, (k) => [a.x + vx * k * P.dt, a.y + vy * k * P.dt, vx, vy], L.rs));
}
/** Which robots can reach the leader through neighbours within LiDAR range, as [true, false, ...]. In a chain only the robot before counts. */
export const linked = (R, chain) => {
  const ok = R.map((_, i) => !i);
  for (let again = true; again;) { again = false; R.forEach((a, j) => { if (!ok[j] && R.some((o, k) => ok[k] && (!chain || k === j - 1) && Math.hypot(a.x - o.x, a.y - o.y) <= P.range)) ok[j] = again = true; }); }
  return ok;
};
// Where the leader and up to four followers start. The first three are the paper's; take START.slice(0, 3) for those.
export const START = [{ x: 5.46, y: -5.63, th: Math.PI }, { x: 6.45, y: -6.75, th: 1.5 }, { x: 7.47, y: -7.85, th: 0 }, { x: 8.2, y: -6.6, th: 2.4 }, { x: 6, y: -8.2, th: 2.8 }];
