// The test course in 3D: obstacles, Husky robots, LiDAR points and predicted paths. Map metres, z up.
import * as THREE from 'three';
import { P, obstaclesFrom } from './nmpc.js';

const LIME = 0xc6f24e, STEEL = 0x8fa9b8, INK = 0xe9eef1, PAPER = 0x05080a;
const PATHS = [0x3d8bff, 0x2fcf7a];   // predicted paths: leader, followers. The same as --path-lead and --path-follow in site.css
const json = (f) => fetch(new URL(`../data/${f}`, import.meta.url)).then((r) => { if (!r.ok) throw new Error(f); return r.json(); });
let assets;
/** Load map, baked run and robot mesh once; every view shares them. */
export const load = () => (assets ??= Promise.all([json('map.json'), json('run.json'), json('husky.json')]).then(([map, run, mesh]) => {
  const raw = new Int16Array(Uint8Array.from(atob(mesh.data), (c) => c.charCodeAt(0)).buffer), parts = {};
  for (const [name, [at, n]] of Object.entries(mesh.parts)) {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(Float32Array.from(raw.subarray(at * 3, (at + n) * 3), (v) => v / mesh.scale), 3));
    g.computeVertexNormals();
    parts[name] = g;
  }
  return { map, run, parts };
}));

// Solids break up into nothing beyond uR metres from uC, with a noisy edge; the point layer fills in there.
const dissolving = (m, u) => {
  m.onBeforeCompile = (s) => {
    Object.assign(s.uniforms, u);
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vW;').replace('#include <project_vertex>', '#include <project_vertex>\nvW = (modelMatrix * vec4(transformed, 1.0)).xyz;');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec3 vW; uniform vec2 uC; uniform float uR;')
      .replace('void main() {', 'void main() {\n float n = fract(sin(dot(floor(vW * 14.0), vec3(12.9, 78.2, 37.7))) * 43758.5);\n if (distance(vW.xy, uC) + n * 2.2 > uR) discard;');
  };
  return m;
};

const DOTS_V = `attribute float aK; uniform float uSize, uScale; varying float vK; varying vec3 vW;
void main(){ vK = aK; vW = position; vec4 m = modelViewMatrix * vec4(position, 1.0); gl_Position = projectionMatrix * m; gl_PointSize = clamp(uSize * (0.5 + 0.5 * aK) * uScale / -m.z, 1.5, 14.0); }`;
const DOTS_F = `uniform vec3 uA, uB; uniform float uO; uniform vec2 uC; uniform float uR; varying float vK; varying vec3 vW;
void main(){ float d = length(gl_PointCoord - 0.5); if (d > 0.5 || distance(vW.xy, uC) < uR - 1.6) discard; gl_FragColor = vec4(mix(uA, uB, vK), uO * smoothstep(0.5, 0.36, d)); 
#include <colorspace_fragment>
}`;

/** Softboxes around a dark room, as an environment map for reflections. walls: brightness of the room, for scenes full of metal. */
export function studio(gl, walls = 0) {
  const box = new THREE.Scene(), panel = (c, i, w, h, x, y, z) => {
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ color: new THREE.Color(c).multiplyScalar(i), side: THREE.DoubleSide }));
    m.position.set(x, y, z); m.lookAt(0, 0, 0); box.add(m);
  };
  panel(0xffffff, 9, 5, 1.4, 0, 2, 5); panel(0xe2ecf1, 4, 1.2, 5, -6, -2, 2); panel(0xfff3e4, 4, 1, 4, 6, 3, 2); panel(0x1c2225, 1, 30, 30, 0, 0, -6);
  if (walls) for (const [x, y] of [[9, 0], [-9, 0], [0, 9], [0, -9]]) panel(0xaab4ba, walls, 20, 9, x, y, 1);
  return new THREE.PMREMGenerator(gl).fromScene(box, 0.03).texture;
}

export class World {
  /** opts: shadows (bool), solids (bool, draw the obstacles as objects). */
  constructor(canvas, { map, parts }, opts = {}) {
    this.canvas = canvas;
    const r = (this.gl = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' }));
    r.toneMapping = THREE.ACESFilmicToneMapping; r.toneMappingExposure = 1.15;
    r.shadowMap.enabled = !!opts.shadows; r.shadowMap.type = THREE.PCFSoftShadowMap;
    r.setClearColor(PAPER);
    const s = (this.scene = new THREE.Scene());
    this.camera = new THREE.PerspectiveCamera(30, 1, 0.1, 120); this.camera.up.set(0, 0, 1);
    s.fog = new THREE.Fog(PAPER, 14, 40);
    this.cut = { uC: { value: new THREE.Vector2() }, uR: { value: opts.solids === false ? 0 : 99 } };
    this.dots = [];
    this.#lights(opts); this.#floor(); this.parts = parts;
    this.solid = new THREE.Group(); s.add(this.solid);
    this.obstacles = obstaclesFrom(map);
    if (opts.solids !== false) this.obstacles.forEach((o) => this.#mesh(o));
    this.env = this.#dots(0.05, 0x35505e, 0x9fc0d0, 0.95); this.#sampleEnv();
    const n = opts.robots ?? 3;                                                   // the leader and its followers
    this.raw = this.#dots(0.075, STEEL, LIME, 1, P.rays * (n - 1)); this.path = PATHS.map((c, i) => this.#dots(0.09, c, c, 0.95, (P.T + 1) * (i ? n - 1 : 1)));
    for (const d of [this.raw, ...this.path]) d.material.uniforms.uR = { value: -9 };
    this.rays = new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(P.rays * 6 * (n - 1)), 3)), new THREE.LineBasicMaterial({ color: LIME, transparent: true, opacity: 0.16, depthWrite: false }));
    this.rays.frustumCulled = false; s.add(this.rays);
    this.robots = Array.from({ length: n }, (_, i) => this.#husky(i));
  }
  /** Show the first n robots only. */
  show(n) { this.robots.forEach((g, i) => (g.visible = i < n)); }

  #lights({ shadows }) {
    const s = this.scene;
    s.environment = studio(this.gl); s.environmentIntensity = 0.42;
    const key = (this.key = new THREE.SpotLight(0xfffbf4, 900, 60, 0.62, 0.85, 2));
    key.position.set(6, -4, 13); s.add(key, key.target);
    if (shadows) { key.castShadow = true; key.shadow.mapSize.set(2048, 2048); key.shadow.bias = -0.0004; key.shadow.normalBias = 0.02; key.shadow.camera.near = 4; key.shadow.camera.far = 40; key.shadow.radius = 5; }
    const rim = (this.rim = new THREE.DirectionalLight(0xd5e6ef, 0.7)); rim.position.set(-8, 10, 6); s.add(rim, rim.target);
  }
  /** Keep the key light over a point, so the robots never drive out of it. */
  lightAt(x, y) { this.key.position.set(x + 5, y - 5, 12); this.key.target.position.set(x, y, 0); this.rim.position.set(x - 8, y + 10, 6); this.rim.target.position.set(x, y, 0); }

  #floor() {
    const f = new THREE.Mesh(new THREE.PlaneGeometry(120, 120), new THREE.MeshStandardMaterial({ color: 0x181d20, roughness: 0.86, metalness: 0 }));
    f.receiveShadow = true; this.floor = f; this.scene.add(f);
    const v = []; for (let i = -30; i <= 30; i += 2) v.push(i, -30, 0, i, 30, 0, -30, i, 0, 30, i, 0);
    const g = new THREE.LineSegments(new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(v, 3)), new THREE.LineBasicMaterial({ color: 0x5d7079, transparent: true, opacity: 0.2 }));
    g.position.z = 0.004; this.grid = g; this.scene.add(g);
  }

  #mat(color, o = {}) { return dissolving(new THREE.MeshStandardMaterial({ color, roughness: 0.78, metalness: 0, ...o }), this.cut); }
  #add(g, m, o, yaw = 0) { const k = new THREE.Mesh(g, m); k.position.set(o.x, o.y, 0); k.rotation.z = yaw; k.castShadow = k.receiveShadow = true; this.solid.add(k); return k; }
  // profile: [radius, height, colour index] rings, revolved about z
  #lathe(rings, colors) {
    const pos = [], idx = [], col = [], N = 36, c = colors.map((x) => new THREE.Color(x));
    for (let i = 0; i + 1 < rings.length; i++) {
      const [r0, z0, k] = rings[i], [r1, z1] = rings[i + 1], b = pos.length / 3;
      for (let j = 0; j <= N; j++) { const a = j / N * 2 * Math.PI, x = Math.cos(a), y = Math.sin(a); pos.push(r0 * x, r0 * y, z0, r1 * x, r1 * y, z1); col.push(...c[k].toArray(), ...c[k].toArray()); }
      for (let j = 0; j < N; j++) { const a = b + 2 * j; idx.push(a, a + 2, a + 1, a + 2, a + 3, a + 1); }
    }
    const g = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)).setAttribute('color', new THREE.Float32BufferAttribute(col, 3));
    g.setIndex(idx); g.computeVertexNormals(); return g;
  }
  #mesh(o) {
    const extrude = (pts, len) => { const s = new THREE.Shape(pts.map(([x, y]) => new THREE.Vector2(x, y))); return new THREE.ExtrudeGeometry(s, { depth: len, bevelEnabled: true, bevelSize: 0.015, bevelThickness: 0.015, bevelSegments: 2 }).translate(0, 0, -len / 2).rotateX(Math.PI / 2).rotateZ(Math.PI / 2); };
    const M = (this.mats ??= {}), G = (this.geos ??= {});
    if (o.kind === 'barrier') this.#add(extrude([[-0.36, 0], [0.36, 0], [0.36, 0.09], [0.15, 0.38], [0.09, 1.14], [-0.09, 1.14], [-0.15, 0.38], [-0.36, 0.09]], o.hl * 2), (M.concrete ??= this.#mat(0x9fa3a2, { roughness: 0.92 })), o, o.yaw);
    else if (o.kind === 'dumpster') {
      this.#add(extrude([[-o.hw, 0.1], [o.hw, 0.1], [o.hw, 0.95], [-o.hw, 1.22]], o.hl * 2), (M.green ??= this.#mat(0x1f3d2f, { roughness: 0.5, metalness: 0.35 })), o, o.yaw);
      this.#add(extrude([[-o.hw - 0.04, 1.23], [o.hw + 0.05, 0.96], [o.hw + 0.05, 1.01], [-o.hw - 0.04, 1.28]], o.hl * 2 + 0.06), (M.lid ??= this.#mat(0x14181a, { roughness: 0.6 })), o, o.yaw);
    } else {
      const spec = {
        barrel: [[[0, 0, 2], [0.4, 0, 2], [0.4, 0.07, 2], [0.31, 0.08, 0], [0.3, 0.26, 1], [0.285, 0.4, 0], [0.275, 0.55, 1], [0.26, 0.69, 0], [0.245, 0.9, 0], [0.2, 0.96, 0], [0.08, 0.97, 0], [0.08, 1.02, 0], [0, 1.02, 0]], [0xf0631a, 0xe8e6e0, 0x101314]],
        cone: [[[0, 0, 0], [0.2, 0, 0], [0.2, 0.04, 0], [0.14, 0.05, 0], [0.1, 0.28, 1], [0.065, 0.46, 0], [0.025, 0.7, 0], [0, 0.7, 0]], [0xf0521a, 0xe8e6e0]],
        hydrant: [[[0, 0, 0], [0.17, 0, 0], [0.17, 0.05, 0], [0.11, 0.06, 0], [0.11, 0.46, 0], [0.15, 0.47, 0], [0.15, 0.52, 0], [0.12, 0.6, 0], [0.05, 0.69, 0], [0.04, 0.75, 0], [0, 0.75, 0]], [0xb3201b]],
      }[o.kind];
      this.#add((G[o.kind] ??= this.#lathe(...spec)), (M[o.kind] ??= this.#mat(0xffffff, { vertexColors: true, roughness: 0.55 })), o);
    }
  }
  /** Drop a new barrel on the course. */
  addBarrel(x, y) { const o = { kind: 'barrel', h: 1, x, y, r: 0.3 }; this.obstacles.push(o); this.#mesh(o); (this.added ??= []).push([o, this.solid.children.at(-1)]); this.#sampleEnv(); return o; }
  clearBarrels() { for (const [o, m] of this.added ?? []) { this.obstacles.splice(this.obstacles.indexOf(o), 1); this.solid.remove(m); } this.added = []; this.#sampleEnv(); }

  #husky(i) {
    const g = new THREE.Group(), std = (c, r, m) => new THREE.MeshStandardMaterial({ color: c, roughness: r, metalness: m });
    const m = { body: std(0x2c3236, 0.42, 0.45), plate: std(0xf2b705, 0.42, 0.1), rail: std(0x4a5258, 0.35, 0.75), tire: std(0x1b1e20, 0.82, 0) };
    const put = (geo, mat, x, y, z, yaw = 0) => { const k = new THREE.Mesh(geo, mat); k.position.set(x, y, z); k.rotation.z = yaw; k.castShadow = k.receiveShadow = true; g.add(k); return k; };
    const z = 0.14493, a = this.parts;
    put(a.base_link, m.body, 0, 0, z); put(a.top_plate, m.plate, 0, 0, z); put(a.user_rail, m.rail, 0.272, 0, z + 0.245);
    put(a.bumper, m.rail, 0.48, 0, z + 0.091); put(a.bumper, m.rail, -0.48, 0, z + 0.091, Math.PI);
    g.wheels = [[0.256, 0.2854], [0.256, -0.2854], [-0.256, 0.2854], [-0.256, -0.2854]].map(([x, y]) => put(a.wheel, m.tire, x, y, z + 0.03282));
    // 2D LiDAR on a plate bolted across the two top rails (rail tops at z + 0.246)
    put(new THREE.BoxGeometry(0.17, 0.42, 0.01), m.rail, 0.06, 0, z + 0.251);
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) put(new THREE.CylinderGeometry(0.009, 0.009, 0.008, 12).rotateX(Math.PI / 2), std(0xaeb6ba, 0.3, 0.9), 0.06 + sx * 0.06, sy * 0.195, z + 0.259);
    const unit = std(0x0b0d0e, 0.3, 0.3);
    put(new THREE.BoxGeometry(0.085, 0.085, 0.035), unit, 0.06, 0, z + 0.2735); put(new THREE.CylinderGeometry(0.038, 0.038, 0.042, 32).rotateX(Math.PI / 2), std(0x1a0f12, 0.12, 0.2), 0.06, 0, z + 0.312); put(new THREE.CylinderGeometry(0.04, 0.04, 0.012, 32).rotateX(Math.PI / 2), unit, 0.06, 0, z + 0.339);
    if (!i) {
      const ring = new THREE.Mesh(new THREE.RingGeometry(0.59, 0.612, 72), new THREE.MeshBasicMaterial({ color: INK, transparent: true, opacity: 0.85 }));
      ring.position.z = 0.012; g.add(ring); this.ring = ring;
    }
    this.scene.add(g); return g;
  }
  /** Place robot i; the wheels roll by the distance moved. */
  place(i, x, y, th) {
    const g = this.robots[i], d = (x - g.position.x) * Math.cos(th) + (y - g.position.y) * Math.sin(th);
    g.position.set(x, y, 0); g.rotation.z = th;
    if (Math.abs(d) < 1) g.wheels.forEach((w) => (w.rotation.y += d / 0.1775));
  }

  #dots(size, a, b, o, n = 0) {
    const g = new THREE.BufferGeometry();
    if (n) { g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(n * 3), 3)); g.setAttribute('aK', new THREE.BufferAttribute(new Float32Array(n), 1)); g.setDrawRange(0, 0); }
    const m = new THREE.ShaderMaterial({ vertexShader: DOTS_V, fragmentShader: DOTS_F, transparent: true, depthWrite: false, uniforms: { uSize: { value: size }, uScale: { value: 1 }, uA: { value: new THREE.Color(a) }, uB: { value: new THREE.Color(b) }, uO: { value: o }, uC: this.cut.uC, uR: this.cut.uR } });
    const p = new THREE.Points(g, m); p.frustumCulled = false; this.scene.add(p); this.dots.push(p); return p;
  }
  // Points sampled on the obstacle surfaces: a picture of the course, not sensor data.
  #sampleEnv() {
    const pos = [], k = []; let seed = 7; const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
    const put = (x, y, z, h) => { pos.push(x, y, z); k.push(z / h * 0.75 + 0.25 * rnd()); };
    for (const o of this.obstacles) {
      const layers = 9, per = o.rect ? 4 * (o.hl + o.hw) : 2 * Math.PI * o.r, n = Math.max(12, Math.round(per / 0.075));
      for (let l = 0; l < layers; l++) for (let i = 0; i < n; i++) {
        const z = o.h * l / (layers - 1), f = z / o.h;
        if (o.rect) {
          const hw = o.kind === 'barrier' ? 0.34 - 0.25 * Math.min(1, f * 2.4) : o.hw; let s = (i + rnd() * 0.6) / n * 4 * (o.hl + hw), u, v;
          if (s < 2 * o.hl) { u = s - o.hl; v = -hw; } else if ((s -= 2 * o.hl) < 2 * hw) { u = o.hl; v = s - hw; } else if ((s -= 2 * hw) < 2 * o.hl) { u = o.hl - s; v = hw; } else { u = -o.hl; v = hw - (s - 2 * o.hl); }
          put(o.x + u * o.c - v * o.s, o.y + u * o.s + v * o.c, z, 1.3);
        } else { const a = (i + rnd()) / n * 2 * Math.PI, r = o.r * (o.kind === 'cone' ? 1 - 0.85 * f : 1 - 0.2 * f); put(o.x + r * Math.cos(a), o.y + r * Math.sin(a), z, 1.3); }
      }
    }
    this.env.geometry.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); this.env.geometry.setAttribute('aK', new THREE.Float32BufferAttribute(k, 1));
  }

  /** Show LiDAR points. list: {x, y, on} (on = kept, lime); from: {x, y} draws a ray to each kept point. */
  setPoints(groups) {
    const p = this.raw.geometry.attributes, r = this.rays.geometry.attributes.position; let n = 0, m = 0;
    for (const { hits, from } of groups) for (const h of hits) {
      p.position.setXYZ(n, h.x, h.y, 0.43); p.aK.setX(n++, h.on ? 1 : 0);
      if (from && h.on) { r.setXYZ(m++, from.x, from.y, 0.43); r.setXYZ(m++, h.x, h.y, 0.43); }
    }
    p.position.needsUpdate = p.aK.needsUpdate = r.needsUpdate = true;
    this.raw.geometry.setDrawRange(0, n); this.rays.geometry.setDrawRange(0, m);
  }
  /** Who is whose neighbour: a line on the floor from each robot to the one that uses its prediction, with an arrowhead. */
  setLinks(pairs) {
    const L = (this.links ??= (() => {
      const g = new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array((this.robots.length - 1) ** 2 * 27), 3)), m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: INK, transparent: true, opacity: 0.8, side: THREE.DoubleSide, depthWrite: false }));
      m.frustumCulled = false; m.position.z = 0.016; this.scene.add(m); return m;
    })()), at = L.geometry.attributes.position; let n = 0;
    for (const [a, b] of pairs) {
      const dx = b[0] - a[0], dy = b[1] - a[1], d = Math.hypot(dx, dy), c = dx / d, s = dy / d, put = (u, v) => at.setXYZ(n++, a[0] + u * c - v * s, a[1] + u * s + v * c, 0);
      const from = 0.1, tip = d / 2 + 0.1, neck = tip - 0.11, t = 0.012;                // the arrowhead sits halfway, where no robot covers it
      put(from, -t); put(neck, -t); put(neck, t); put(from, -t); put(neck, t); put(from, t); put(neck, -0.048); put(tip, 0); put(neck, 0.048);
    }
    at.needsUpdate = true; L.geometry.setDrawRange(0, n);
  }
  /** Predicted paths as dots on the floor, one per step. lead: at most one path [{x, y}]; followers: one each. */
  setPaths(lead, followers) {
    [lead, followers].forEach((paths, c) => {
      const g = this.path[c].geometry, a = g.attributes.position; let n = 0;
      for (const p of paths) for (const q of p) a.setXYZ(n++, q.x, q.y, 0.03);
      a.needsUpdate = true; g.setDrawRange(0, n);
    });
  }
  /** Solids are visible within R metres of (x, y), points beyond. */
  reveal(x, y, R) { this.cut.uC.value.set(x, y); this.cut.uR.value = R; this.solid.visible = R > 0; }

  /** Floor point under a canvas position (0 to 1 from the top left), or null above the horizon. */
  floorAt(u, v) {
    const o = this.camera.position, d = new THREE.Vector3(2 * u - 1, 1 - 2 * v, 0.5).unproject(this.camera).sub(o);
    return d.z < 0 ? { x: o.x - d.x * o.z / d.z, y: o.y - d.y * o.z / d.z } : null;
  }
  toScreen(x, y, z, out) { const q = (this.q ??= new THREE.Vector3()).set(x, y, z).project(this.camera); out.x = (q.x + 1) / 2 * this.canvas.clientWidth; out.y = (1 - q.y) / 2 * this.canvas.clientHeight; return out; }
  /** The reference plane of the directional filter: a sheet through the robot, normal along +x of the group. */
  addPlane() {
    const g = new THREE.Group(), geo = new THREE.PlaneGeometry(10, 1.1).rotateX(Math.PI / 2).rotateZ(Math.PI / 2).translate(0, 0, 0.55);
    const sheet = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color: LIME, transparent: true, side: THREE.DoubleSide, depthWrite: false })), edge = new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: LIME, transparent: true }));
    sheet.userData.o = 0.12; edge.userData.o = 0.8; g.add(sheet, edge); this.scene.add(g); return g;
  }

  render() {
    const c = this.canvas, w = c.clientWidth, h = c.clientHeight, dpr = Math.min(devicePixelRatio, 2);
    if (!w || !h) return;
    if (this.w !== w || this.h !== h || this.dpr !== dpr) { this.gl.setPixelRatio(dpr); this.gl.setSize(w, h, false); Object.assign(this, { w, h, dpr }); }
    this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
    for (const d of this.dots) d.material.uniforms.uScale.value = h * dpr / (2 * Math.tan(this.camera.fov * Math.PI / 360));
    this.gl.render(this.scene, this.camera);
  }
}
