// A Raspberry Pi 4 Model B, modelled from the board's published dimensions. Centimetres, z up, origin at the board centre.
// Board coordinates below are in millimetres from the corner next to the USB-C port, as in the mechanical drawing.
import * as THREE from 'three';
import { studio } from './world.js';

const W = 85, D = 56, T = 1.4, U = 0.1;
export const SOC = { x: (29.25 - W / 2) * U, y: (32.5 - D / 2) * U, z: (T + 2.4) * U, size: 1.5 };

const canvas = (w, h, draw) => { const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d')); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t; };
const random = (seed) => () => ((seed = (seed * 16807) % 2147483647) / 2147483647);

// Large parts as [x, y, width, depth] footprints: keeps traces and small parts off them.
const PARTS = [[29.25, 32.5, 17, 17], [43.6, 32.5, 11, 16], [11.5, 43, 13, 11], [11.2, 4, 11, 9], [26, 4, 9, 9], [39.5, 4, 9, 9], [54, 7, 9, 15], [46.5, 11.5, 5, 24], [4, 28, 6, 24], [32.5, 52.5, 53, 7], [76, 45.75, 24, 18], [77, 27, 20, 17], [77, 9, 20, 17], [60, 29, 9, 9], [58.5, 41.5, 8, 8], [3.5, 3.5, 7, 7], [61.5, 3.5, 7, 7], [3.5, 52.5, 7, 7], [61.5, 52.5, 7, 7],
  [33.5, 46.4, 33, 6.4], [26, 10, 8, 2.4], [39.6, 10, 8, 2.4], [11, 10, 10, 2.4], [52, 20.5, 8, 2.4], [11.5, 18, 8, 2.4]];
const free = (x, y, m = 0.6) => x > 1.5 && y > 1.5 && x < W - 1.5 && y < D - 1.5 && PARTS.every(([px, py, w, d]) => Math.abs(x - px) > w / 2 + m || Math.abs(y - py) > d / 2 + m);

const boardTexture = () => canvas(2048, Math.round(2048 * D / W), (g) => {
  const K = 2048 / W, rnd = random(11), X = (x) => x * K, Y = (y) => (D - y) * K;
  g.fillStyle = '#0c5a37'; g.fillRect(0, 0, 2048, 2048);
  g.lineCap = g.lineJoin = 'round';
  for (let i = 0; i < 520; i++) {                                            // copper under the solder mask: runs with 45 degree bends
    let x = rnd() * W, y = rnd() * D, a = Math.floor(rnd() * 4) * Math.PI / 2; const n = 2 + Math.floor(rnd() * 3), lanes = 1 + Math.floor(rnd() * 5);
    g.strokeStyle = `rgba(${rnd() < 0.5 ? '24,112,68' : '6,66,40'},${0.35 + 0.4 * rnd()})`; g.lineWidth = K * (0.12 + 0.12 * rnd());
    const pts = [[x, y]]; for (let j = 0; j < n; j++) { const l = 2 + rnd() * 9; x += l * Math.cos(a); y += l * Math.sin(a); pts.push([x, y]); a += (rnd() < 0.5 ? 1 : -1) * Math.PI / 4; }
    for (let l = 0; l < lanes; l++) { g.beginPath(); pts.forEach(([px, py], j) => g[j ? 'lineTo' : 'moveTo'](X(px + l * 0.36), Y(py + l * 0.36))); g.stroke(); }
  }
  for (let i = 0; i < 900; i++) { const x = rnd() * W, y = rnd() * D; g.fillStyle = 'rgba(150,170,110,.55)'; g.beginPath(); g.arc(X(x), Y(y), K * 0.16, 0, 7); g.fill(); g.fillStyle = 'rgba(5,40,25,.9)'; g.beginPath(); g.arc(X(x), Y(y), K * 0.08, 0, 7); g.fill(); }
  g.strokeStyle = g.fillStyle = 'rgba(236,240,236,.92)'; g.lineWidth = K * 0.16;
  for (const [x, y, w, d] of PARTS.slice(0, 3).concat(PARTS.slice(13, 15))) g.strokeRect(X(x - w / 2), Y(y + d / 2), w * K, d * K);
  g.font = `600 ${K * 2.5}px Geologica, sans-serif`; g.fillText('Raspberry Pi 4 Model B', X(19.5), Y(46.2)); g.font = `400 ${K * 1.35}px Geologica, sans-serif`;
  for (const [t, x, y] of [['© Raspberry Pi 2018', 33.5, 43.9], ['GPIO', 19, 48.6], ['J2', 50, 43.6], ['HDMI0', 22.8, 9.6], ['HDMI1', 36.4, 9.6], ['POWER IN', 6.6, 9.6], ['A/V', 52.2, 15.6], ['CAMERA', 48.2, 20], ['DISPLAY', 7.6, 17.6], ['U3', 66, 33.5]]) g.fillText(t, X(x), Y(y));
});
const socTexture = () => canvas(1024, 1024, (g) => {
  const rnd = random(5); g.fillStyle = '#b9bdbf'; g.fillRect(0, 0, 1024, 1024);
  for (let i = 0; i < 2600; i++) { const k = rnd() < 0.5 ? 255 : 66; g.fillStyle = `rgba(${k},${k},${k},${0.03 * rnd()})`; g.fillRect(0, rnd() * 1024, 1024, 1 + rnd() * 2); }
  g.fillStyle = 'rgba(52,56,58,.82)'; g.textAlign = 'center'; g.font = '600 120px Geologica, sans-serif'; g.fillText('BROADCOM', 512, 390); g.font = '400 92px Geologica, sans-serif'; g.fillText('BCM2711', 512, 545); g.font = '400 58px Geologica, sans-serif'; g.fillText('4 × Cortex-A72', 512, 660);
  g.beginPath(); g.arc(120, 904, 22, 0, 7); g.fill();
});

export class Board {
  constructor(el) {
    this.canvas = el;
    const r = (this.gl = new THREE.WebGLRenderer({ canvas: el, antialias: true, alpha: true, powerPreference: 'high-performance' }));
    r.toneMapping = THREE.ACESFilmicToneMapping; r.shadowMap.enabled = true; r.shadowMap.type = THREE.PCFSoftShadowMap;
    const s = (this.scene = new THREE.Scene()); s.environment = studio(r, 0.75); s.environmentIntensity = 0.75;
    this.camera = new THREE.PerspectiveCamera(28, 1, 0.1, 200); this.camera.up.set(0, 0, 1);
    const key = (this.key = new THREE.DirectionalLight(0xfffaf0, 2.6)); key.position.set(-7, -5, 13); key.castShadow = true; key.shadow.mapSize.set(2048, 2048); key.shadow.bias = -0.0006; key.shadow.normalBias = 0.01; key.shadow.radius = 4;
    Object.assign(key.shadow.camera, { left: -6, right: 6, top: 6, bottom: -6, near: 2, far: 30 }); s.add(key);
    const rim = (this.rim = new THREE.DirectionalLight(0xcfe4ff, 1.2)); rim.position.set(9, 8, 4); s.add(rim);
    this.#build();
  }
  #build() {
    const g = new THREE.Group(); this.scene.add(g);
    const M = (color, roughness, metalness, o = {}) => new THREE.MeshStandardMaterial({ color, roughness, metalness, ...o });
    const steel = M(0xc3c8ca, 0.28, 1), steel2 = M(0x9da3a6, 0.42, 1), black = M(0x101214, 0.5, 0.05), chip = M(0x17191b, 0.42, 0.1), gold = M(0xd9a93b, 0.28, 1), white = M(0xe9e6dc, 0.6, 0), blue = M(0x1b5fc4, 0.45, 0), dark = M(0x050607, 0.8, 0);
    const add = (geo, mat, x, y, z) => { const m = new THREE.Mesh(geo, mat); m.position.set((x - W / 2) * U, (y - D / 2) * U, z * U); m.castShadow = m.receiveShadow = true; g.add(m); return m; };
    // a box standing on the board; lift raises it
    const box = (mat, x, y, w, d, h, lift = 0) => add(new THREE.BoxGeometry(w * U, d * U, h * U), mat, x, y, T + lift + h / 2);

    const rr = (w, d, c) => { const q = new THREE.Shape(), a = w / 2, b = d / 2; q.moveTo(-a + c, -b); q.lineTo(a - c, -b); q.absarc(a - c, -b + c, c, -Math.PI / 2, 0); q.lineTo(a, b - c); q.absarc(a - c, b - c, c, 0, Math.PI / 2); q.lineTo(-a + c, b); q.absarc(-a + c, b - c, c, Math.PI / 2, Math.PI); q.lineTo(-a, -b + c); q.absarc(-a + c, -b + c, c, Math.PI, 1.5 * Math.PI); return q; };
    const holes = [[3.5, 3.5], [61.5, 3.5], [3.5, 52.5], [61.5, 52.5]], pcb = rr(W, D, 3);
    for (const [x, y] of holes) { const h = new THREE.Path(); h.absarc(x - W / 2, y - D / 2, 1.35, 0, 2 * Math.PI, true); pcb.holes.push(h); }
    const slab = new THREE.ExtrudeGeometry(pcb, { depth: T, bevelEnabled: false, curveSegments: 20 }), uv = slab.attributes.uv, ps = slab.attributes.position;
    for (let i = 0; i < uv.count; i++) uv.setXY(i, ps.getX(i) / W + 0.5, ps.getY(i) / D + 0.5);
    const board = new THREE.Mesh(slab.scale(U, U, U), [M(0xffffff, 0.42, 0.05, { map: boardTexture() }), M(0x8a9a5b, 0.7, 0)]); board.receiveShadow = board.castShadow = true; g.add(board);
    for (const [x, y] of holes) add(new THREE.RingGeometry(0.14, 0.3, 40), gold, x, y, T + 0.02);

    // processor under its heat spreader, memory, wireless module, controllers
    box(M(0x0b3a26, 0.5, 0), 29.25, 32.5, 16.6, 16.6, 0.7);
    add(new THREE.ExtrudeGeometry(rr(1.5, 1.5, 0.08), { depth: 0.14, bevelEnabled: true, bevelSize: 0.02, bevelThickness: 0.02, bevelSegments: 3 }), M(0xb9bdbf, 0.36, 1), 29.25, 32.5, T + 0.78);
    this.lid = add(new THREE.PlaneGeometry(1.46, 1.46), M(0xffffff, 0.38, 0.9, { map: socTexture() }), 29.25, 32.5, T + 2.405); this.lid.castShadow = false;
    box(chip, 43.6, 32.5, 10, 15, 1.1); box(chip, 60, 29, 8, 8, 0.9); box(chip, 58.5, 41.5, 7, 7, 0.9); box(chip, 16, 20, 5, 5, 0.9); box(chip, 24, 17, 4, 4, 0.8);
    box(steel, 11.5, 43, 12, 10, 1.5); box(steel2, 11.5, 43, 9.6, 7.6, 1.56);
    for (const [x, y] of [[10.6, 14.5], [15.2, 13.4], [20.4, 13.2], [33.6, 13.8]]) { box(M(0x3c4145, 0.6, 0.3), x, y, 3.2, 3.2, 2); }

    // left to right along the front edge: USB-C, two micro HDMI, audio
    const port = (x, w, h, depth) => { box(steel, x, depth / 2 - 1.3, w, depth, h); box(dark, x, -1.28, w - 1.2, 0.1, h - 1.1, 0.55); };
    port(11.2, 9, 3.2, 7.4); port(26, 7.2, 3, 7.8); port(39.5, 7.2, 3, 7.8);
    box(black, 54, 5.6, 7, 12.2, 6); { const j = add(new THREE.CylinderGeometry(0.3, 0.3, 0.26, 36), black, 54, -1.4, T + 3); const k = add(new THREE.CylinderGeometry(0.18, 0.18, 0.02, 28), dark, 54, -2.72, T + 3); j.castShadow = k.castShadow = true; }
    // ribbon connectors
    for (const [x, y] of [[46.5, 11.5], [4, 28]]) { box(black, x, y, 2.6, 22, 4.4); box(white, x + 0.3, y, 1.5, 21, 5.5); }
    // Ethernet, USB 3, USB 2: steel cages with openings on the right edge
    const cage = (y, w, h, depth) => box(steel, W + 2.8 - depth / 2, y, depth, w, h);
    cage(45.75, 16, 13.5, 21.3); box(dark, W + 2.82, 45.75, 0.1, 12, 8.6, 1.6); box(M(0x3bd16f, 0.4, 0, { emissive: 0x0a3a1c }), W + 2.86, 51, 0.1, 2.4, 1.6, 11); box(M(0xf2a93b, 0.4, 0, { emissive: 0x3a2205 }), W + 2.86, 40.5, 0.1, 2.4, 1.6, 11);
    for (const [y, tongue] of [[27, blue], [9, black]]) { cage(y, 14.6, 15.6, 17.4); for (const z of [1.5, 8.8]) { box(dark, W + 2.82, y, 0.1, 12.6, 5.4, z); box(tongue, W + 2.2, y, 1.5, 11, 1.8, z + 2.6); } }
    // GPIO: 2 x 20 pins; PoE: 2 x 2
    const pins = []; for (let i = 0; i < 20; i++) for (const j of [0, 1]) pins.push([8.37 + i * 2.54, 51.23 + j * 2.54]);
    for (const i of [0, 1]) for (const j of [0, 1]) pins.push([60.2 + i * 2.54, 45.2 + j * 2.54]);
    box(black, 32.5, 52.5, 50.8, 5.08, 2.5); box(black, 61.47, 46.47, 5.08, 5.08, 2.5);
    const many = (geo, mat, list, set) => { const m = new THREE.InstancedMesh(geo, mat, list.length), o = new THREE.Object3D(); list.forEach((p, i) => { set(o, p); o.updateMatrix(); m.setMatrixAt(i, o.matrix); }); m.castShadow = m.receiveShadow = true; g.add(m); };
    many(new THREE.BoxGeometry(0.064, 0.064, 0.85), gold, pins, (o, [x, y]) => o.position.set((x - W / 2) * U, (y - D / 2) * U, (T + 4.3) * U));
    // resistors and capacitors: a body between two tinned ends
    const rnd = random(23), small = []; for (let i = 0; i < 4000 && small.length < 330; i++) { const x = Math.round(rnd() * W / 0.8) * 0.8, y = Math.round(rnd() * D / 0.8) * 0.8; if (free(x, y) && small.every((q) => Math.abs(q[0] - x) > 1.5 || Math.abs(q[1] - y) > 1.5)) small.push([x, y, rnd() < 0.5 ? 0 : Math.PI / 2, rnd()]); }
    const at = (o, [x, y, a, k], z) => { o.position.set((x - W / 2) * U, (y - D / 2) * U, (T + z) * U); o.rotation.set(0, 0, a); o.scale.setScalar(0.8 + 0.5 * k); };
    many(new THREE.BoxGeometry(0.1, 0.052, 0.04), M(0xb9bec0, 0.35, 0.9), small, (o, p) => at(o, p, 0.2));
    many(new THREE.BoxGeometry(0.062, 0.054, 0.044), M(0x9a7d57, 0.6, 0), small.filter((q) => q[3] < 0.6), (o, p) => at(o, p, 0.22));
    many(new THREE.BoxGeometry(0.062, 0.054, 0.044), chip, small.filter((q) => q[3] >= 0.6), (o, p) => at(o, p, 0.22));
    box(steel2, 2, 28, 13, 12, 1.4, -T - 1.4);                              // microSD slot on the underside
  }
  /** Camera on a sphere of radius d around (x, y, z). light: 0 to 1. */
  draw(x, y, z, az, el, d, light) {
    const c = this.canvas, w = c.clientWidth, h = c.clientHeight, dpr = Math.min(devicePixelRatio, 2);
    if (!w || !h) return;
    if (this.w !== w || this.h !== h || this.dpr !== dpr) { this.gl.setPixelRatio(dpr); this.gl.setSize(w, h, false); Object.assign(this, { w, h, dpr }); }
    this.key.intensity = 2.6 * light; this.rim.intensity = 1.2 * light; this.scene.environmentIntensity = 0.75 * light;
    const k = this.camera; k.aspect = w / h; k.near = Math.max(0.05, d * 0.1);
    k.position.set(x + d * Math.cos(el) * Math.cos(az), y + d * Math.cos(el) * Math.sin(az), z + d * Math.sin(el)); k.lookAt(x, y, z); k.updateProjectionMatrix();
    this.gl.render(this.scene, k);
  }
}
