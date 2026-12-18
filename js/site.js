import { P, Flock, Route, START, drive, follow, linked, obstaclesFrom, reduce, scan, setSpeed, wrap } from './nmpc.js';

const $ = (s, el = document) => el.querySelector(s), $$ = (s, el = document) => [...el.querySelectorAll(s)];
const clamp = (x, a = 0, b = 1) => Math.max(a, Math.min(b, x)), mix = (a, b, t) => a + (b - a) * t;
const ease = (x) => { x = clamp(x); return x * x * (3 - 2 * x); };
const Q = new URLSearchParams(location.search);   // ?t= and ?n= freeze the opening and the figures at one instant, for checks
const calm = matchMedia('(prefers-reduced-motion: reduce)');
const pressed = (btns, on) => btns.forEach((b) => b.setAttribute('aria-pressed', b === on));

// ---------- language: Japanese sits next to the English in data-ja; text made here goes through tx ----------
let JA = false; const onLang = [], tx = (en, ja) => (JA ? ja : en), TITLE = document.title;
function setLang(lang) {
  JA = lang === 'ja'; document.documentElement.lang = lang; document.title = tx(TITLE, '分散型NMPCによる群れの誘導制御');
  for (const e of $$('[data-ja]')) { e.en ??= e.innerHTML; e.innerHTML = JA ? e.dataset.ja : e.en; }
  for (const a of ['aria-label', 'alt']) for (const e of $$(`[data-ja-${a}]`)) { const k = `en-${a}`; e[k] ??= e.getAttribute(a); e.setAttribute(a, JA ? e.getAttribute(`data-ja-${a}`) : e[k]); }
  $$('[data-lang]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.lang === lang));
  onLang.forEach((f) => f());
}
{
  let saved = null; try { saved = localStorage.getItem('lang'); } catch { /* storage blocked: follow the browser */ }
  setLang(location.hash === '#ja' ? 'ja' : saved ?? (navigator.language.startsWith('ja') ? 'ja' : 'en'));
  $$('[data-lang]').forEach((b) => (b.onclick = () => { try { localStorage.setItem('lang', b.dataset.lang); } catch { /* the choice lasts until reload */ } setLang(b.dataset.lang); }));
}

// ---------- views: each draws only while it is on screen ----------
const views = [];
const onScreen = new IntersectionObserver((es) => es.forEach((e) => { const v = views.find((w) => w.el === e.target); if (v) v.on = e.isIntersecting; }), { rootMargin: '80px' });
const view = (el, draw) => { const v = { el, draw, on: false }; views.push(v); onScreen.observe(el); };
let last = 0;
requestAnimationFrame(function loop(t) {
  const dt = Math.min(0.05, (t - last) / 1000); last = t;
  for (const v of views) if (v.on && !document.hidden) v.draw(dt, t / 1000);
  requestAnimationFrame(loop);
});

/** Put a camera on a sphere around (x, y, z). az, el in rad, d in metres; up shifts the picture up by a share of the height. */
const orbit = (w, x, y, z, az, el, d, up = 0) => {
  w.camera.position.set(x + d * Math.cos(el) * Math.cos(az), y + d * Math.cos(el) * Math.sin(az), z + d * Math.sin(el));
  w.camera.lookAt(x, y, z);
  const W = w.canvas.clientWidth, H = w.canvas.clientHeight;
  if (up) w.camera.setViewOffset(W, H, 0, up * H, W, H); else w.camera.clearViewOffset();
};
/** The flock as it was at step n of the baked run, with its LiDAR, plans and neighbours' predictions settled. */
const flockAt = (map, run, n) => {
  const at = (i) => run.poses[i].map(([x, y, th]) => ({ x, y, th })), f = new Flock(at(n - 14), obstaclesFrom(map));
  const { near } = P, v = P.lead.speed; P.near = 0; setSpeed(0.8);              // the figures show the paper's three steps, without the demo's extra rule, at the baked run's speed
  for (let i = n - 14; i < n; i++) {
    const a = at(i)[0], b = at(i + 1)[0];
    f.step([Math.hypot(b.x - a.x, b.y - a.y) / P.dt, wrap(b.th - a.th) / P.dt]);
  }
  P.near = near; setSpeed(v);
  return f;
};

// ---------- opening: the baked run plays, the scroll moves the camera ----------
function opening(World, as) {
  const track = $('.hero'), stage = $('.stage'), w = new World($('#hero'), as, { shadows: true }), { poses, dt: DT } = as.run, N = poses.length, play = $('#heroPlay');
  const still = calm.matches; if (!still) track.classList.add('long');
  const mid = poses.map((p) => [(p[0][0] + p[1][0] + p[2][0]) / 3, (p[0][1] + p[1][1] + p[2][1]) / 3]);
  const head = poses.map((_, i) => { const a = mid[Math.max(0, i - 28)], b = mid[Math.min(N - 1, i + 28)]; return Math.atan2(b[1] - a[1], b[0] - a[0]); });
  const obs = w.obstacles, big = $('h1 .l'), rest = $('.rest'); let t = +Q.get('t') || 1, run = !still && !Q.has('t'), p = still ? 1 : 0, scanAt = -1;
  const setPlay = () => { play.classList.toggle('off', !run); play.setAttribute('aria-label', run ? tx('Pause the robots', 'ロボットを止める') : tx('Play the robots', 'ロボットを動かす')); };
  play.onclick = () => { run = !run; setPlay(); }; setPlay(); onLang.push(setPlay);
  const layout = () => {
    stage.style.setProperty('--drop', '0px');
    const b = big.getBoundingClientRect(), s = stage.getBoundingClientRect(), room = s.bottom - b.bottom - 74;
    stage.dataset.drop = Math.max(0, room); w.h = 0;
  };
  layout(); onLang.push(layout); addEventListener('resize', layout); document.fonts?.ready.then(layout);
  view(stage, (dt) => {
      const r = track.getBoundingClientRect(), goal = still ? 1 : clamp(-r.top / (r.height - innerHeight));
      p = still ? 1 : p + (goal - p) * (1 - Math.exp(-dt * 9));
      if (run) t += dt;
      const T = (N - 1) * DT; if (t > T) t -= T;
      w.canvas.style.opacity = Math.min(1, t / 0.5, (T - t) / 0.5);
      const f = t / DT, i = Math.min(N - 2, Math.floor(f)), u = f - i, A = poses[i], B = poses[i + 1];
      A.forEach((a, j) => w.place(j, mix(a[0], B[j][0], u), mix(a[1], B[j][1], u), a[2] + wrap(B[j][2] - a[2]) * u));
      const cx = mix(mid[i][0], mid[i + 1][0], u), cy = mix(mid[i][1], mid[i + 1][1], u), hd = head[i] + wrap(head[i + 1] - head[i]) * u;
      if (scanAt !== i) {                                                        // both followers' LiDAR, at 10 Hz
        scanAt = i; const R = A.map(([x, y, th]) => ({ x, y, th }));
        w.setPoints([1, 2].map((j) => {
          const nb = R.filter((_, k) => k !== j), hits = scan(R[j], obs, nb), bar = { x: (4 * R[0].x + 2 * R[3 - j].x + 2 * R[j].x) / 8, y: (4 * R[0].y + 2 * R[3 - j].y + 2 * R[j].y) / 8 };
          reduce(hits, R[j], bar, nb); hits.forEach((h) => (h.on = h.keep)); return { hits: hits.filter((h) => h.keep), from: R[j] };
        }));
      }
      // Low beside the flock, up and behind it, then the whole course.
      const a = ease(p / 0.5), b = ease((p - 0.42) / 0.5), tall = innerHeight > innerWidth;
      const near = Math.exp(mix(Math.log(tall ? 9 : 6.6), Math.log(13), a)), d = Math.exp(mix(Math.log(near), Math.log(tall ? 92 : 84), b));
      const inner = Math.atan2(-cy, -cx), az0 = hd + wrap(inner - hd) * 0.62, az1 = az0 + mix(0, wrap(hd + Math.PI - az0) * 0.75, a), az = az1 + wrap(-1.95 - az1) * b;
      orbit(w, mix(cx, 0, b), mix(cy, 0, b), mix(0.3, 0, b), az, mix(mix(0.31, 0.66, a), 0.66, b), d, mix(mix(0.04, 0, a), tall ? 0.22 : 0.278, b));
      w.camera.fov = mix(30, 26, b); w.scene.fog.near = mix(9, 90, b); w.scene.fog.far = mix(30, 150, b);
      const dis = ease((p - 0.2) / 0.36); w.reveal(cx, cy, mix(26, -3, dis));
      w.floor.material.color.setScalar(mix(0.0095, 0.0035, dis)); w.grid.material.opacity = mix(0.2, 0.1, b); w.rays.material.opacity = mix(0.1, 0.22, dis) * mix(1, 0.8, b);
      w.raw.material.uniforms.uO.value = mix(0.75, 1, dis); w.ring.material.opacity = mix(0.25, 0.8, dis);
      w.lightAt(cx, cy); w.key.intensity = mix(900, 260, b); w.render();
      const end = ease((p - 0.72) / 0.22);
      stage.style.setProperty('--p', p); stage.style.setProperty('--end', end); stage.style.setProperty('--drop', `${stage.dataset.drop * (1 - ease((p - 0.6) / 0.34))}px`);
      rest.inert = end < 0.5;
  });
}

// ---------- demo ----------
function demo(World, as) {
  const sim = $('#sim'), w = new World($('#demoView'), as, { shadows: true, robots: START.length }), cv = w.canvas, tip = $('#tip'), out = $$('.read dd', sim), tags = $$('.tag', sim);
  const modes = $$('[data-mode]'), stick = $('#stick'), knob = $('span', stick), keys = new Set(), map = as.map;
  w.raw.material.depthTest = w.rays.material.depthTest = false;                    // the near walls would hide the points on their inner face
  const links = $$('[data-links]'), touch = matchMedia('(pointer: coarse)').matches; let chain = false;
  let flock, route, prev, acc = 0, mode = 'route', dir = [0, 0], cam = null, lidar = false, rev = 26;
  let msg = ['', ''], stay = Infinity; const say = (en = '', ja = '', secs = Infinity) => { msg = [en, ja]; stay = secs; tip.textContent = tx(en, ja); }; onLang.push(() => say(...msg, stay));   // secs: how long the message stays up
  const speed = $('#speed');                                                      // the leader's speed, m/s: along the route, and its top speed when somebody drives
  const pick = $('#followers'); let size = 3;                                         // robots in the flock, the leader included
  const reset = () => { flock = new Flock(START.slice(0, size), w.obstacles, chain); route = new Route(map.ref_path, +speed.value); for (const [o] of w.added ?? []) route.detour(o, w.obstacles); prev = null; acc = 0; };
  (pick.onchange = (e) => {
    size = 1 + +pick.value; w.show(size); tags.forEach((t, i) => (t.hidden = i >= size)); out.forEach((o, i) => (o.parentElement.hidden = i >= size - 1)); reset(); cam = null;
    sim.toggleAttribute('data-many', size > 3);                                    // a phone has no room for more than two readouts
    if (e && !pick.matches(':focus-visible')) cv.focus({ preventScroll: true });   // after a click, the arrow keys go back to the leader. Not on load: the keys scroll the page until the demo is used
  })();
  (speed.oninput = () => { setSpeed((route.speed = +speed.value)); $('#speedOut').textContent = `${(+speed.value).toFixed(1)} m/s`; })();
  speed.addEventListener('pointerup', () => cv.focus({ preventScroll: true }));    // or the arrow keys would move the slider, not the leader
  const setMode = (m) => {
    mode = m; pressed(modes, modes.find((b) => b.dataset.mode === m));
    if (m === 'you') say(touch ? 'Push the stick where you want the leader to go.' : 'Use the arrow keys, or hold the mouse button where you want the leader to go.', touch ? '進みたい方向にスティックを倒してください。' : '矢印キーで動かすか、行きたい場所でマウスのボタンを押し続けてください。', 12); else say();
    if (m === 'route') route.join(flock.r[0], w.obstacles);
  };
  modes.forEach((b) => (b.onclick = () => { setMode(b.dataset.mode); if (b.dataset.mode === 'you') cv.focus({ preventScroll: true }); }));
  links.forEach((b) => (b.onclick = () => {
    flock.chain = chain = b.dataset.links === 'chain'; pressed(links, b);
    if (chain) say('Follower 1 follows the leader, and follower 2 follows follower 1.', 'フォロワー1はリーダーを、フォロワー2はフォロワー1を追います。', 7);
    else say('Every robot is a neighbor of the others.', 'すべてのロボットが互いに近傍です。', 7);
  }));
  const KEY = { ArrowUp: [0, 1], KeyW: [0, 1], ArrowDown: [0, -1], KeyS: [0, -1], ArrowLeft: [-1, 0], KeyA: [-1, 0], ArrowRight: [1, 0], KeyD: [1, 0] };
  let seen = false; new IntersectionObserver(([e]) => { seen = e.isIntersecting; if (!seen) keys.clear(); }, { threshold: 0.4 }).observe(sim);
  addEventListener('keydown', (e) => {
    // Keys drive while the demo has the focus, or while the player is driving and nothing else has it. Otherwise they scroll the page.
    const here = sim.contains(document.activeElement) || (mode === 'you' && seen && document.activeElement === document.body);
    if (!KEY[e.code] || !here || e.target === speed || e.target === pick || e.ctrlKey || e.metaKey || e.altKey) return;
    e.preventDefault(); keys.add(e.code); if (mode !== 'you') setMode('you');
  });
  addEventListener('keyup', (e) => keys.delete(e.code)); addEventListener('blur', () => keys.clear());
  // Mouse: hold the button on the floor and the leader comes. On a touch screen the canvas scrolls the page, and the stick drives.
  let aim = null; const point = (e) => { const r = cv.getBoundingClientRect(); aim = [(e.clientX - r.left) / r.width, (e.clientY - r.top) / r.height]; };
  cv.addEventListener('pointerdown', (e) => { if (e.pointerType !== 'mouse' || e.button || sim.classList.contains('place')) return; cv.setPointerCapture(e.pointerId); if (mode !== 'you') setMode('you'); point(e); });
  cv.addEventListener('pointermove', (e) => { if (aim) point(e); }); for (const k of ['pointerup', 'pointercancel']) cv.addEventListener(k, () => (aim = null));
  const drag = (e) => { const r = stick.getBoundingClientRect(), R = r.width / 2, x = (e.clientX - r.left - R) / R, y = (e.clientY - r.top - R) / R, n = Math.max(1, Math.hypot(x, y)); dir = [x / n, -y / n]; knob.style.transform = `translate(${dir[0] * 36}px,${-dir[1] * 36}px)`; };
  stick.onpointerdown = (e) => { stick.setPointerCapture(e.pointerId); if (mode !== 'you') setMode('you'); drag(e); stick.onpointermove = drag; };
  stick.onpointerup = stick.onpointercancel = () => { stick.onpointermove = null; dir = [0, 0]; knob.style.transform = ''; };
  $('#lidar').onclick = (e) => { lidar = !lidar; e.currentTarget.setAttribute('aria-pressed', lidar); };
  let graph = true; $('#graph').onclick = (e) => { graph = !graph; e.currentTarget.setAttribute('aria-pressed', graph); };   // the arrows between neighbours
  const barrel = $('#barrel'), placing = (on) => { barrel.setAttribute('aria-pressed', on); sim.classList.toggle('place', on); if (on) say('Click the floor to drop a barrel.', '床をクリックすると障害物を置けます。'); else say(); };
  barrel.onclick = () => placing(!sim.classList.contains('place'));
  let drops = 0;
  $('#reset').onclick = () => { w.clearBarrels(); drops = 0; reset(); cam = null; placing(false); if (mode === 'you') setMode('you'); };
  cv.addEventListener('click', (e) => {
    if (!sim.classList.contains('place')) return;
    const r = cv.getBoundingClientRect(), q = w.floorAt((e.clientX - r.left) / r.width, (e.clientY - r.top) / r.height);
    if (!q || Math.max(Math.abs(q.x), Math.abs(q.y)) > 9.4) say('That spot is outside the course.', 'そこはコースの外です。', 5);
    else if (flock.r.some((a) => Math.hypot(a.x - q.x, a.y - q.y) < 1.3)) say('Too close to a robot. Pick another spot.', 'ロボットに近すぎます。別の場所を選んでください。');
    else if (drops >= 15) say('The course already holds 15 extra barrels.', '置ける障害物は15個までです。');
    else { route.detour(w.addBarrel(q.x, q.y), w.obstacles); drops++; placing(false); }
  });
  const lead = () => {
    if (mode === 'route') return follow(flock, route);
    let [x, y] = dir; for (const k of keys) { x += KEY[k][0]; y += KEY[k][1]; }
    const q = aim && w.floorAt(...aim); if (q) { const a = flock.r[0], d = Math.hypot(q.x - a.x, q.y - a.y), n = d < 0.35 ? 0 : Math.min(1, d / 1.2) / d; x = (q.x - a.x) * n; y = (q.y - a.y) * n; }
    return drive(flock, [x, y]);
  };
  // End of the route: fade out, start the lap again. Standing still for 5 s on the route means something blocks it.
  let fade = 1, still = 0; const away = START.map(() => 0); let astray = 0;
  const v = { x: 0, y: 0 };
  view(sim, (dt) => {
    for (acc += dt; acc >= P.dt; acc -= P.dt) {
      prev = flock.r.map((a) => [a.x, a.y, a.th]); flock.step(lead());
      if (mode === 'route') {
        const a = flock.r[0], end = route.at(route.length); still = Math.hypot(a.x - prev[0][0], a.y - prev[0][1]) < 0.01 ? still + 1 : 0;
        if (route.done && Math.hypot(a.x - end[0], a.y - end[1]) < 0.35) { if (fade >= 1) fade = -1; }
        else if (still === 50) say('Something blocks the route. Drive the leader yourself, or press Reset.', '軌道がふさがれています。自分で操縦するか、「最初から」を押してください。');
      } else {
        still = 0; let lost = 0; const ok = linked(flock.r, chain);
        for (let j = 1; j < size; j++) { away[j] = ok[j] ? 0 : away[j] + 1; if (away[j] > 15) lost = j; }
        if (lost && !astray) say(`Follower ${lost} is out of range. Drive back to pick it up.`, `フォロワー${lost}が計測範囲の外にいます。迎えに戻ってください。`); else if (!lost && astray) say();
        astray = lost;
      }
      const R = flock.r;
      R.forEach((a, j) => { if (!j) return; a.hits.forEach((h) => (h.on = h.keep)); out[j - 1].textContent = tx(`${a.kept.length} of ${a.hits.length} points kept, ${a.ms.toFixed(1)} ms`, `${a.hits.length}点中${a.kept.length}点を使用、${a.ms.toFixed(1)} ms`); });
      w.setPoints(R.slice(1).map((a) => ({ hits: a.hits, from: a }))); w.setPaths([R[0].path], R.slice(1).map((a) => a.path));
    }
    if ((stay -= dt) < 0) say();
    if (fade < 1) { fade += dt * 2; cv.style.opacity = Math.abs(clamp(fade, -1, 1)); if (fade >= 0 && route.done) { reset(); cam = null; } }
    const u = acc / P.dt, R = flock.r; let cx = 0, cy = 0;
    const pos = R.map((a, i) => { const q = prev ? prev[i] : [a.x, a.y, a.th], x = mix(q[0], a.x, u), y = mix(q[1], a.y, u); w.place(i, x, y, q[2] + wrap(a.th - q[2]) * u); cx += x / size; cy += y / size; return [x, y]; });
    const e = R[0].path[P.T], far = Math.max(...pos.map((p) => Math.hypot(p[0] - cx, p[1] - cy)));
    if (mode === 'you') { cx = mix(cx, pos[0][0], 0.5) + 0.9 * (e.x - R[0].x); cy = mix(cy, pos[0][1], 0.5) + 0.9 * (e.y - R[0].y); }
    cam ??= { x: cx, y: cy, d: 0 }; const k = 1 - Math.exp(-dt * 2.2); cam.x += (cx - cam.x) * k; cam.y += (cy - cam.y) * k; cam.d += (Math.min(7, Math.max(0, far - 1.4) * 2.2) - cam.d) * (1 - Math.exp(-dt * 1.2));
    rev += ((lidar ? -3 : 26) - rev) * (1 - Math.exp(-dt * 3)); w.reveal(cam.x, cam.y, rev); w.setLinks(graph ? pos.flatMap((p, i) => pos.flatMap((q, j) => ((chain ? j === i + 1 : j && j !== i) ? [[p, q]] : []))) : []);   // from each robot to those that use its prediction
    const tall = cv.clientHeight > cv.clientWidth;
    orbit(w, cam.x, cam.y, 0, -Math.PI / 2, 0.86, (tall ? 19 : 14.5) + cam.d); w.scene.fog.near = 16 + cam.d; w.scene.fog.far = 34 + cam.d; w.lightAt(cam.x, cam.y); w.render();
    pos.forEach(([x, y], i) => { const s = w.toScreen(x, y, 0.75, v); tags[i].style.transform = `translate(${s.x}px,${s.y}px) translate(-50%,-135%)`; });
  });
}

// ---------- the Raspberry Pi: the scroll turns it, fills the page with it, and goes into its processor ----------
function raspberry(Board, SOC) {
  const track = $('#piTrack'), stage = $('.pi-stage'), result = $('#piResult'), says = $$('.pi-say'), b = new Board($('#pi')); let p = -1;
  track.classList.add('on');
  // The result sits inside the last frame where it fits, and scrolls in over it where it does not (phones).
  const fit = () => { track.after(result); const ok = result.offsetHeight < innerHeight - 84 && innerWidth > 960; if (ok) stage.append(result); p = -1; };
  fit(); addEventListener('resize', fit); onLang.push(fit);
  view(stage, (dt) => {
    const r = track.getBoundingClientRect(), goal = clamp((innerHeight * 0.55 - r.top) / (r.height - innerHeight * 0.45));
    const next = p < 0 ? goal : p + (goal - p) * (1 - Math.exp(-dt * 9));
    if (Math.abs(next - p) < 2e-5 && b.w === b.canvas.clientWidth && b.h === b.canvas.clientHeight) return;
    p = next;
    const ar = stage.clientWidth / stage.clientHeight, t = Math.tan(b.camera.fov * Math.PI / 360);
    const a = ease(p / 0.4), c = ease((p - 0.44) / 0.27), full = Math.max(11.2 / (2 * t * ar), 9 / (2 * t)), lid = SOC.size * 0.86 / (2 * t * Math.max(1, ar));
    const d = Math.exp(mix(Math.log(full * mix(2.6, 1, a)), Math.log(lid), c)), az = mix(mix(-4.6, -1.15, a), -Math.PI / 2, ease(c * 1.4)), el = mix(mix(0.16, 0.8, a), 1.55, ease(c * 1.25)), near = ease(c * 1.6);
    const dark = ease((p - 0.7) / 0.07);
    b.draw(SOC.x * near, SOC.y * near, SOC.z * near, az, el, d, mix(0.15, 1, ease(p / 0.16)) * mix(1, 0.62, ease(c * 1.1)) * (1 - 0.6 * dark));
    const on = (from, to) => ease((p - from) / 0.04) * (1 - ease((p - to) / 0.04));
    says[0].style.opacity = on(0.26, 0.46); says[1].style.opacity = on(0.5, 0.66);
    stage.style.setProperty('--dark', dark); stage.style.setProperty('--show', ease((p - 0.74) / 0.07)); stage.style.setProperty('--trace', clamp((p - 0.78) / 0.15));
  });
}

// ---------- point cloud, step by step ----------
function pointCloud(World, as, flock) {
  const w = new World($('#scan'), as, { solids: false }), me = flock.r[2], btns = $$('[data-stage]'), text = $$('[data-stage-text]'), count = $('#count'), of = $('#countOf');
  const pass = [() => true, (h) => h.front, (h) => h.close, (h) => h.keep];
  flock.r.forEach((a, i) => w.place(i, a.x, a.y, a.th)); w.env.material.uniforms.uO.value = 0.3; w.scene.fog.near = 26; w.scene.fog.far = 44; w.lightAt(me.x, me.y); w.key.intensity = 330; w.ring.visible = false; w.floor.material.color.setScalar(0.004);
  const plane = w.addPlane(), tags = $$('.sees .tag'), v = {};
  let s = 0, az = Math.atan2(me.y - me.bar.y, me.x - me.bar.x) + 1.05, el = 0.62, dirty = true, fade = 0, warm = 40;
  const show = (i) => {
    s = i; pressed(btns, btns[i]); text.forEach((p, j) => (p.hidden = j !== i));
    me.hits.forEach((h) => (h.on = pass[i](h))); w.setPoints([{ hits: me.hits, from: me }]);
    const n = me.hits.filter((h) => h.on).length; count.textContent = n; of.textContent = i ? tx(`of ${me.hits.length} points left`, `点が残る（${me.hits.length}点中）`) : tx('points returned', '点を計測'); dirty = true;
  };
  btns.forEach((b, i) => (b.onclick = () => show(i))); show(0); onLang.push(() => show(s));
  const turn = (dx, dy) => { az -= dx; el = clamp(el + dy, 0.12, 1.5); dirty = true; };
  w.canvas.onpointerdown = (e) => { w.canvas.setPointerCapture(e.pointerId); w.canvas.onpointermove = (m) => turn(m.movementX * 0.007, m.movementY * 0.005); };
  w.canvas.onpointerup = w.canvas.onpointercancel = () => (w.canvas.onpointermove = null);
  w.canvas.onkeydown = (e) => { const k = { ArrowLeft: [0.12, 0], ArrowRight: [-0.12, 0], ArrowUp: [0, 0.08], ArrowDown: [0, -0.08] }[e.key]; if (k) { e.preventDefault(); turn(...k); } };
  addEventListener('resize', () => (dirty = true));
  view(w.canvas, (dt) => {
    const goal = s === 1 ? 1 : 0; if (Math.abs(goal - fade) > 0.005) { fade += (goal - fade) * (1 - Math.exp(-dt * 8)); dirty = true; }
    if (!dirty && --warm < 0) return; dirty = false;                             // the first frames draw anyway: one render alone left meshes out
    plane.visible = fade > 0.01; plane.position.set(me.x, me.y, 0); plane.rotation.z = Math.atan2(me.bar.y - me.y, me.bar.x - me.x); plane.children.forEach((c) => (c.material.opacity = c.userData.o * fade));
    orbit(w, me.x, me.y, 0.2, az, el, w.canvas.clientWidth < 600 ? 17 : 13.5); w.render();
    tags.forEach((t, i) => { w.toScreen(flock.r[i].x, flock.r[i].y, i === 1 ? 0 : 0.75, v); t.style.transform = `translate(${v.x}px,${v.y}px) translate(-50%,${i === 1 ? 130 : -135}%)`; });
  });
}

// ---------- the problem, drawn on the course ----------
const NS = 'http://www.w3.org/2000/svg';
const el = (parent, tag, at, text) => { const n = document.createElementNS(NS, tag); for (const k in at) n.setAttribute(k, at[k]); if (text != null) n.textContent = text; parent.append(n); return n; };
function problem(map, flock) {
  const svg = $('#plan'); svg.replaceChildren();
  const me = flock.r[2], R = flock.r, K = 98, tone = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const C = { ink: tone('--ink'), ink2: tone('--ink-2'), muted: tone('--muted'), rule: tone('--rule'), lime: tone('--lime'), steel: tone('--steel') };
  // Turned so that follower 2 looks up the page.
  const up = Math.atan2(me.bar.y - me.y, me.bar.x - me.x), c = Math.cos(Math.PI / 2 - up), s = Math.sin(Math.PI / 2 - up);
  const X = (p) => { const dx = p.x - me.x, dy = p.y - me.y; return [300 + K * (c * dx - s * dy), 370 - K * (s * dx + c * dy)]; };
  const defs = el(svg, 'defs', {}), clip = el(defs, 'clipPath', { id: 'planclip' }); el(clip, 'rect', { width: 640, height: 560 });
  const root = el(svg, 'g', { 'clip-path': 'url(#planclip)' }), under = el(root, 'g', {}), base = el(root, 'g', {}), over = el(root, 'g', {});
  for (const h of me.hits) { const [x, y] = X(h); el(base, 'circle', { cx: x, cy: y, r: h.keep ? 3.4 : 1.8, fill: h.keep ? C.ink : C.muted, opacity: h.keep ? 1 : 0.6 }); }
  const tri = (a, i) => { const [x, y] = X(a), deg = -(a.th + Math.PI / 2 - up) * 180 / Math.PI; const g = el(base, 'g', { transform: `translate(${x} ${y}) rotate(${deg})` }); el(g, 'rect', { x: -0.495 * K, y: -0.335 * K, width: 0.99 * K, height: 0.67 * K, rx: 8, fill: i ? 'none' : C.ink, stroke: C.ink, 'stroke-width': 1.6 }); el(g, 'path', { d: 'M-8 -11L14 0L-8 11', fill: 'none', stroke: i ? C.ink : tone('--paper'), 'stroke-width': 2, 'stroke-linejoin': 'round', 'stroke-linecap': 'round' }); };
  R.forEach(tri);
  const label = (g, p, t, dx = 0, dy = 0, fill = C.ink2, anchor = 'start') => { const [x, y] = X(p); return el(g, 'text', { x: x + dx, y: y + dy, fill, 'text-anchor': anchor }, t); };
  label(base, R[0], tx('Leader', 'リーダー'), 0, -0.62 * K, C.ink2, 'middle'); label(base, R[1], tx('Follower 1', 'フォロワー1'), 0.6 * K, 5); label(base, me, tx('Follower 2', 'フォロワー2'), 0, 0.82 * K, C.ink2, 'middle');
  const path = me.path.map(X), dots = (g, pts, col, r) => pts.forEach(([x, y]) => el(g, 'circle', { cx: x, cy: y, r, fill: col }));
  const line = (g, pts, at) => el(g, 'polyline', { points: pts.map((p) => p.map((v) => v.toFixed(1)).join()).join(' '), fill: 'none', ...at });
  const draw = {
    objective() {
      const [x, y] = X(me.bar), [a, b] = X(me);
      el(over, 'line', { x1: a, y1: b, x2: x, y2: y, stroke: C.lime, 'stroke-width': 1.5, 'stroke-dasharray': '5 5' }); el(over, 'circle', { cx: x, cy: y, r: 8, fill: C.lime });
      label(over, me.bar, tx('Weighted average', '重み付き平均位置'), 16, 5, C.lime);
    },
    model() { line(over, path, { stroke: C.lime, 'stroke-width': 2 }); dots(over, path.slice(1), C.lime, 5); label(over, me.path[P.T], tx('Predicted trajectory', '予測軌道'), 14, 4, C.lime); },
    limits() {
      const a = []; for (let i = 0; i <= 64; i++) { const t = i / 32 * Math.PI; a.push(X({ x: me.x + P.vMax * P.T * P.dt * Math.cos(t), y: me.y + P.vMax * P.T * P.dt * Math.sin(t) })); }
      line(under, a, { stroke: C.lime, 'stroke-width': 1.5 }); dots(over, path.slice(1), C.lime, 4); el(over, 'text', { x: 300 + K + 14, y: 394, fill: C.lime }, tx('Farthest reach in 1 s', '1秒で届く範囲'));
    },
    obstacle() {
      const kept = me.kept.filter((h) => { const [x, y] = X(h); return x > -80 && x < 720 && y > -80 && y < 640; });
      const m = el(defs, 'mask', { id: 'union', maskUnits: 'userSpaceOnUse', x: 0, y: 0, width: 640, height: 560 }); el(m, 'rect', { width: 640, height: 560, fill: 'white' });
      for (const h of kept) { const [x, y] = X(h); el(m, 'circle', { cx: x, cy: y, r: P.rs * K - 0.8, fill: 'black' }); }
      const f = el(under, 'g', { opacity: 0.13 }), g = el(under, 'g', { mask: 'url(#union)' });
      for (const h of kept) { const [x, y] = X(h); el(f, 'circle', { cx: x, cy: y, r: P.rs * K, fill: C.lime }); el(g, 'circle', { cx: x, cy: y, r: P.rs * K, fill: 'none', stroke: C.lime, 'stroke-width': 2 }); dots(over, [[x, y]], C.lime, 4); }
      line(over, path, { stroke: C.ink, 'stroke-width': 1.5, opacity: 0.6 }); dots(over, path.slice(1), C.ink, 4);
    },
    separation() {
      for (const a of [R[0], R[1]]) { const [x, y] = X(a); el(under, 'circle', { cx: x, cy: y, r: P.dSep * K, fill: C.lime, opacity: 0.06 }); el(under, 'circle', { cx: x, cy: y, r: P.dSep * K, fill: 'none', stroke: C.lime, 'stroke-width': 1.5 }); }
      dots(over, path.slice(1, 1 + P.Tsep), C.lime, 5); dots(over, path.slice(1 + P.Tsep), C.muted, 4);
      label(over, me.path[P.Tsep], tx('First 5 steps', '最初の5ステップ'), 16, 12, C.lime);
    },
  };
  const btns = $$('[data-row]'), show = (b) => { under.replaceChildren(); over.replaceChildren(); $('#union')?.remove(); pressed(btns, b); draw[b.dataset.row](); };
  btns.forEach((b) => (b.onclick = () => show(b))); show(btns.find((b) => b.getAttribute('aria-pressed') === 'true'));
}

// ---------- charts ----------
/** SVG line or range chart. series: {name, color, t, y} or {name, color, t, lo, hi}; cut: a dashed limit; labels: text at the line ends. */
function chart(box, o) {
  const draw = () => { box.replaceChildren(); plot(box, o()); }; onLang.push(draw); let w = 0;
  new ResizeObserver(() => { if (box.clientWidth !== w) { w = box.clientWidth; draw(); } }).observe(box);
}
function plot(box, { series, ymax, yticks, xmax, cut, h = 300, unit, digits, name }) {
  const W = Math.max(260, box.clientWidth), L = 34, B = 26, X = (t) => L + (W - L - 4) * t / xmax, Y = (v) => 6 + (h - B - 6) * (1 - v / ymax);
  const svg = document.createElementNS(NS, 'svg'); svg.setAttribute('viewBox', `0 0 ${W} ${h}`); svg.setAttribute('role', 'img'); svg.setAttribute('aria-label', name); box.append(svg);
  for (const v of yticks) { el(svg, 'line', { class: 'grid', x1: L, x2: W - 4, y1: Y(v), y2: Y(v) }); el(svg, 'text', { x: L - 8, y: Y(v) + 4, 'text-anchor': 'end' }, v); }
  for (let t = 0; t <= xmax; t += W < 480 ? 20 : 10) el(svg, 'text', { x: X(t), y: h - 4, 'text-anchor': t === xmax ? 'end' : 'middle' }, t === xmax ? `${t} s` : t);
  for (const s of series) {
    if (s.lo) el(svg, 'path', { d: s.t.map((t, i) => `M${X(t).toFixed(1)} ${Y(s.lo[i]).toFixed(1)}V${(Y(Math.min(s.hi[i], 100)) - 0.6).toFixed(1)}`).join(''), stroke: s.color, 'stroke-width': 1.15, fill: 'none' });
    else el(svg, 'path', { d: 'M' + s.t.map((t, i) => `${X(t).toFixed(1)} ${Y(s.y[i]).toFixed(1)}`).join('L'), stroke: s.color, 'stroke-width': 2, fill: 'none', 'stroke-linejoin': 'round' });
  }
  if (cut) el(svg, 'line', { class: 'cutline', x1: L, x2: W - 4, y1: Y(cut), y2: Y(cut) });
  const cross = el(svg, 'line', { class: 'cross', y1: 6, y2: h - B, visibility: 'hidden' }), tip = document.createElement('div'); tip.className = 'tipbox'; tip.hidden = true; box.append(tip);
  box.onpointermove = (e) => {
    const r = svg.getBoundingClientRect(), t = clamp(((e.clientX - r.left) / r.width * W - L) / (W - L - 4)) * xmax;
    cross.setAttribute('x1', X(t)); cross.setAttribute('x2', X(t)); cross.setAttribute('visibility', 'visible'); tip.hidden = false;
    tip.replaceChildren(...[`${t.toFixed(1)} s`, ...series.map((s) => { let i = s.t.findIndex((q) => q >= t); if (i < 0) return tx(`${s.name}: run finished`, `${s.name}：走行終了`); return `${s.name}: ${s.lo ? `${s.lo[i].toFixed(digits)}${tx(' to ', '～')}${Math.min(100, s.hi[i]).toFixed(digits)}` : s.y[i].toFixed(digits)} ${unit}`; })].map((q) => Object.assign(document.createElement('div'), { textContent: q })));
    const x = (X(t) / W) * r.width; tip.style.transform = `translate(${clamp(x + 14, 0, r.width - tip.offsetWidth)}px, 4px)`;
  };
  box.onpointerleave = () => { tip.hidden = true; cross.setAttribute('visibility', 'hidden'); };
}
async function charts() {
  const d = await data('plots.json');
  chart($('#fig9'), () => ({ name: tx('Average deviation from the centroid over 60 s. The proposed NMPC stays near 1.3 m. VFH rises to 2.4 m.', '60秒間の平均偏差。提案手法は約1.3 mを保ち、VFHは2.4 mまで増える。'), ymax: 2.6, yticks: [0, 1, 2], xmax: 60, h: 340, unit: 'm', digits: 2, series: [{ name: 'VFH', color: 'var(--steel)', t: d.fig9.vfh.t, y: d.fig9.vfh.avg }, { name: 'NMPC', color: 'var(--lime)', t: d.fig9.ours.t, y: d.fig9.ours.avg }] }));
  const s = (k) => ({ name: tx('Range', '範囲'), color: 'var(--steel)', t: d.fig13[k].t, lo: d.fig13[k].lo, hi: d.fig13[k].hi }), o = { ymax: 105, yticks: [0, 50, 100], xmax: 60, cut: 95, h: 170, unit: 'ms', digits: 0 };
  chart($('#fig13a'), () => ({ ...o, name: tx('Solving time of follower 1 over 60 s, mostly below 25 ms with a few peaks at the 95 ms cut-off.', 'フォロワー1の60秒間の計算時間。ほとんどが25 ms未満で、数回95 msの打ち切りに達する。'), series: [s('agent1')] }));
  chart($('#fig13b'), () => ({ ...o, name: tx('Solving time of follower 2 over 60 s, with frequent peaks at the 95 ms cut-off.', 'フォロワー2の60秒間の計算時間。95 msの打ち切りにたびたび達する。'), series: [s('agent2')] }));
}

// ---------- page ----------
const bar = $('.bar'), hero = $('.hero');
const barState = () => bar.classList.toggle('solid', scrollY > hero.offsetHeight - 90); addEventListener('scroll', barState, { passive: true }); barState();
{
  const clips = $$('.clip video'), reel = $('#reel'), pause = $('#clipPause'); let run = !calm.matches;
  const io = new IntersectionObserver((es) => es.forEach(({ target: v, isIntersecting }) => { v.dataset.in = isIntersecting ? 1 : ''; if (isIntersecting && run) v.play().catch(() => {}); else v.pause(); }), { threshold: 0.35 });
  clips.forEach((v) => io.observe(v));
  const label = () => { pause.classList.toggle('off', !run); pause.setAttribute('aria-label', run ? tx('Pause the clips', '映像を止める') : tx('Play the clips', '映像を再生する')); }; label(); onLang.push(label);
  pause.onclick = () => { run = !run; label(); clips.forEach((v) => (run && v.dataset.in ? v.play().catch(() => {}) : v.pause())); };
  const items = $$('.clip'), step = (d) => { const at = items.reduce((b, c, i) => (Math.abs(c.getBoundingClientRect().left - 60) < Math.abs(items[b].getBoundingClientRect().left - 60) ? i : b), 0); items[clamp(at + d, 0, items.length - 1)].scrollIntoView({ behavior: calm.matches ? 'auto' : 'smooth', block: 'nearest', inline: 'start' }); };
  $$('[data-clip]').forEach((b) => (b.onclick = () => step(+b.dataset.clip)));
  reel.onkeydown = (e) => { if (e.target === reel && (e.key === 'ArrowRight' || e.key === 'ArrowLeft')) { e.preventDefault(); step(e.key === 'ArrowRight' ? 1 : -1); } };
  let film = $('#filmv'), seen = false; const langs = $$('[data-film]');   // data-film holds the YouTube video id
  addEventListener('blur', () => { seen ||= document.activeElement === film; });   // a click inside the player moves focus into its frame
  const narrate = (b) => { if (b.getAttribute('aria-pressed') === 'true') return; pressed(langs, b); const f = film.cloneNode(); f.src = `https://www.youtube-nocookie.com/embed/${b.dataset.film}?rel=0`; film.replaceWith(f); film = f; };   // a new frame, so the Back button does not step through the player
  langs.forEach((b) => (b.onclick = () => narrate(b)));
  const match = () => { if (!seen) narrate(langs[JA ? 1 : 0]); }; match(); onLang.push(match);   // an unwatched film follows the page's language
  $('#copy').onclick = async (e) => { const b = e.currentTarget; try { await navigator.clipboard.writeText($('#bib').textContent); b.textContent = tx('Copied', 'コピーしました'); } catch { getSelection().selectAllChildren($('#bib')); b.textContent = tx('Selected, press Ctrl+C', '選択しました（Ctrl+Cでコピー）'); } setTimeout(() => (b.textContent = tx('Copy BibTeX', 'BibTeXをコピー')), 2200); };
}
const data = (f) => fetch(new URL(`../data/${f}`, import.meta.url)).then((r) => r.json());
charts().catch((e) => console.error(e));
try {
  const [map, run] = await Promise.all([data('map.json'), data('run.json')]), frozen = flockAt(map, run, +Q.get('n') || 188);
  problem(map, frozen); onLang.push(() => problem(map, frozen));
  const { World, load } = await import('./world.js'), as = await load();
  opening(World, as); demo(World, as); pointCloud(World, as, frozen);
  if (!calm.matches) try { await document.fonts.load('600 20px Geologica'); const { Board, SOC } = await import('./pi.js'); raspberry(Board, SOC); } catch (e) { console.error(e); }   // without the board, the result simply follows the diagram
} catch (e) {
  // No WebGL or no network for three.js: the page keeps its text, figures and videos.
  console.error(e); document.documentElement.classList.add('no3d'); const t = $('#tip'), f = () => (t.textContent = tx('The live demo needs WebGL, which this browser did not provide.', 'デモの表示にはWebGLが必要ですが、このブラウザでは使えません。')); f(); onLang.push(f);
}
