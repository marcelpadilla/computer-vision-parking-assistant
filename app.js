// ===== Parking simulation (three.js). Planner, scenarios, instructions: parkcore.js =====
//
// The browser half of the demo: it renders the street, cars and driver's seat with three.js,
// hands sensor frames to perceive.js, and draws the instructions parkcore.js returns.
// Sections, roughly in order:
//   1. renderer, scene, procedural textures, cars and cabin
//   2. cameras, sensor frames (colour, depth, range) and view copying
//   3. simulation state, perception, world model, planning bridge
//   4. instruction overlay, dashboard, HUD and cards
//   5. demo and workbench layouts, controls, keyboard
//   6. the render loop, boot sequence and the window.__sim test hooks

// A classic script, not a module: local modules do not load from file://, so three.js
// (from the CDN, resolved by the import map in index.html) comes in by dynamic import.
(async () => {
const THREE = await import('three');
const { OrbitControls } = await import('three/addons/controls/OrbitControls.js');
const { Sky } = await import('three/addons/objects/Sky.js');
const { mergeGeometries, mergeVertices } = await import('three/addons/utils/BufferGeometryUtils.js');
const { RoundedBoxGeometry } = await import('three/addons/geometries/RoundedBoxGeometry.js');
const bootStage = i => { if (window.bootStage) window.bootStage(i); };   // the loading screen's wheel (index.html)
// lets the loading screen show its new stage before the next long piece of work
const painted = () => new Promise(res => { requestAnimationFrame(() => setTimeout(res, 0)); setTimeout(res, 120); });
bootStage(1);
await painted();

const PC = window.ParkCore;
const $ = id => document.getElementById(id);
// Two layouts of one simulation: the workbench ("lab", default) and the demo (?demo): a
// driver's-seat view of the car with the parking screen on the dashboard. ?thumb renders
// the landing-page card.
const DEMO = document.body.classList.contains('demo');
// ?explore: the second demo, a free 3D view of the scene with the sensor's view of it.
const EXPLORE = document.body.classList.contains('explore');
if (DEMO) { $('simroot').appendChild($('demo')); $('demo').appendChild($('screen')); }
const GREY = '#94a3b8';
const DEG = Math.PI / 180;

// ----------------------------------------------------------------------------------
// Coordinates: planner (x, y, th) on the ground -> three.js X = x, Z = -y, rotation.y = th.
// ----------------------------------------------------------------------------------
const v3 = (x, y, h = 0) => new THREE.Vector3(x, h, -y);

// ----------------------------------------------------------------------------------
// Renderer: one offscreen WebGL context renders all three views into the lower-left
// corner, and each view is copied to its own 2D canvas.
// ----------------------------------------------------------------------------------
const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
// Shader compile errors are not read back unless ?debug: the check is a synchronous call per
// program and costs about 0.3 s of main-thread time at load.
renderer.debug.checkShaderErrors = /[?&]debug/.test(location.search);
renderer.localClippingEnabled = true;
renderer.setPixelRatio(1);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 0.85;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.shadowMap.autoUpdate = false;
let rW = 0, rH = 0;

const scene = new THREE.Scene();
const world = new THREE.Group();      // static scenario content, rebuilt per scenario
const overlay = new THREE.Group();    // instruction bands and labels
const overlayStatic = new THREE.Group();
const contactShadows = new THREE.Group();   // under the parked cars, rebuilt per scenario (the ego car carries its own)
scene.add(world, overlay, overlayStatic, contactShadows);

// Sky and image-based lighting
const sky = new Sky();
sky.scale.setScalar(4000);
const sun = new THREE.Vector3().setFromSphericalCoords(1, (90 - 34) * DEG, 215 * DEG);
Object.assign(sky.material.uniforms.turbidity, { value: 6 });
sky.material.uniforms.rayleigh.value = 1.4;
sky.material.uniforms.mieCoefficient.value = 0.004;
sky.material.uniforms.mieDirectionalG.value = 0.8;
sky.material.uniforms.sunPosition.value.copy(sun);
scene.add(sky);
{
  const pm = new THREE.PMREMGenerator(renderer);
  const skyScene = new THREE.Scene();
  const sky2 = new Sky(); sky2.scale.setScalar(4000);
  for (const k of ['turbidity', 'rayleigh', 'mieCoefficient', 'mieDirectionalG']) sky2.material.uniforms[k].value = sky.material.uniforms[k].value;
  sky2.material.uniforms.sunPosition.value.copy(sun);
  skyScene.add(sky2);
  scene.environment = pm.fromScene(skyScene).texture;
}
const hemi = new THREE.HemisphereLight(0xcfe0ff, 0x5b554c, 0.35);
scene.add(hemi);
const dirLight = new THREE.DirectionalLight(0xfff1dc, 2.6);
dirLight.castShadow = true;
dirLight.shadow.mapSize.set(2048, 2048);
dirLight.shadow.bias = -0.0004;
dirLight.shadow.normalBias = 0.02;
scene.add(dirLight, dirLight.target);

// ----------------------------------------------------------------------------------
// Procedural textures
// ----------------------------------------------------------------------------------
function canvasTex(size, draw, repeat) {
  const c = document.createElement('canvas'); c.width = c.height = size;
  draw(c.getContext('2d'), size);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.anisotropy = 8;
  if (repeat) t.repeat.set(repeat[0], repeat[1]);
  return t;
}
// An alpha map from f(u, v) in 0..1, u and v from -1 to 1 across it (no random numbers: the
// textures after it in TEX stay as they were).
function alphaTex(n, f) {
  const t = canvasTex(n, g => pixelFill(g, n, (x, y) => { const a = 255 * f((x + 0.5) / n * 2 - 1, (y + 0.5) / n * 2 - 1); return [a, a, a]; }));
  t.colorSpace = THREE.NoColorSpace; t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping;
  return t;
}
// The contact shadow's box: drawn for a car of L x W m, stretched to each car; pad m beyond it.
const CONTACT = { L: 4.4, W: 1.8, pad: 0.4 };
const texRng = PC.mulberry32(42);
// Tileable value noise on an n x n canvas: cells of about cell px, smooth in between.
function valueNoise(n, cell, rng) {
  const m = Math.max(1, Math.round(n / cell)), v = Array.from({ length: m * m }, rng);
  return (x, y) => {
    const fx = x / n * m, fy = y / n * m, ix = Math.floor(fx), iy = Math.floor(fy), tx = fx - ix, ty = fy - iy;
    const sx = tx * tx * (3 - 2 * tx), sy = ty * ty * (3 - 2 * ty), at = (a, b) => v[((b % m) + m) % m * m + ((a % m) + m) % m];
    return (at(ix, iy) * (1 - sx) + at(ix + 1, iy) * sx) * (1 - sy) + (at(ix, iy + 1) * (1 - sx) + at(ix + 1, iy + 1) * sx) * sy;
  };
}
// Every pixel from f(x, y) = [r, g, b].
function pixelFill(g, n, f) {
  const img = g.createImageData(n, n), d = img.data;
  for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) { const c = f(x, y), i = 4 * (y * n + x); d[i] = c[0]; d[i + 1] = c[1]; d[i + 2] = c[2]; d[i + 3] = 255; }
  g.putImageData(img, 0, 0);
}
const TEX = {
  // Asphalt, 1 px about 1 cm: fine grain with light and dark stones, a soft mottling (no
  // round blotches), a few patched repairs and sealed cracks. The mean brightness is kept low
  // so the paint stands out to the camera detector.
  asphalt: canvasTex(1024, (g, n) => {
    const big = valueNoise(n, 128, texRng), mid = valueNoise(n, 24, texRng);
    pixelFill(g, n, (x, y) => {
      const r = texRng();
      let v = 70 + 12 * (big(x, y) - 0.5) + 7 * (mid(x, y) - 0.5) + (texRng() - 0.5) * 18;
      if (r < 0.035) v += 26 + 20 * texRng(); else if (r < 0.07) v -= 18;
      return [v, v + 1.5, v + 3.5];
    });
    {                                   // one patched repair: a little darker, a sealed edge
      const w = 140 + texRng() * 160, h = 90 + texRng() * 110, x = texRng() * (n - w), y = texRng() * (n - h);
      g.fillStyle = 'rgba(0,0,0,.05)'; g.fillRect(x, y, w, h);
      g.strokeStyle = 'rgba(15,15,17,.2)'; g.lineWidth = 2; g.strokeRect(x, y, w, h);
    }
    g.lineCap = 'round'; g.lineJoin = 'round';
    for (let i = 0; i < 4; i++) {      // cracks sealed with tar: a soft band and a thin dark line
      let x = texRng() * n, y = texRng() * n, a = texRng() * Math.PI * 2;
      const pts = [[x, y]];
      for (let k = 0; k < 18 + texRng() * 30; k++) { a += (texRng() - 0.5) * 0.9; x += Math.cos(a) * 9; y += Math.sin(a) * 9; pts.push([x, y]); }
      for (const [wd, col] of [[6, 'rgba(18,18,20,.1)'], [1.4, 'rgba(14,14,16,.32)']]) {
        g.strokeStyle = col; g.lineWidth = wd; g.beginPath(); pts.forEach((p, k) => k ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1])); g.stroke();
      }
    }
  }),
  // Grass: short blades in several greens over a mottled ground.
  grass: canvasTex(512, (g, n) => {
    const big = valueNoise(n, 96, texRng);
    pixelFill(g, n, (x, y) => { const b = big(x, y), v = (texRng() - 0.5) * 22; return [62 + 26 * b + v, 92 + 22 * b + v, 44 + 8 * b + v * 0.6]; });
    for (let i = 0; i < 9000; i++) {
      const x = texRng() * n, y = texRng() * n, l = 3 + texRng() * 6, a = -Math.PI / 2 + (texRng() - 0.5) * 1.2, t = texRng();
      g.strokeStyle = 'rgba(' + (40 + t * 70 | 0) + ',' + (80 + t * 70 | 0) + ',' + (28 + t * 30 | 0) + ',.55)'; g.lineWidth = 1.2;
      g.beginPath(); g.moveTo(x, y); g.lineTo(x + Math.cos(a) * l, y + Math.sin(a) * l); g.stroke();
    }
  }),
  // Paving slabs, two by two per tile: each slab its own tone, fine speckle, dark joints.
  concrete: canvasTex(256, (g, n) => {
    const tone = [0, 1, 2, 3].map(() => (texRng() - 0.5) * 14);
    pixelFill(g, n, (x, y) => { const t = tone[(x < n / 2 ? 0 : 1) + (y < n / 2 ? 0 : 2)], v = 152 + t + (texRng() - 0.5) * 20; return [v + 2, v, v - 4]; });
    g.strokeStyle = 'rgba(55,52,48,.55)'; g.lineWidth = 2.5;
    for (let i = 0; i <= n; i += n / 2) { g.beginPath(); g.moveTo(i, 0); g.lineTo(i, n); g.stroke(); g.beginPath(); g.moveTo(0, i); g.lineTo(n, i); g.stroke(); }
  }),
  // Granite kerb stone: light grey with black and white grains.
  granite: canvasTex(256, (g, n) => pixelFill(g, n, () => { const r = texRng(), v = r < 0.12 ? 150 : r < 0.2 ? 252 : 232 + (texRng() - 0.5) * 16; return [v, v - 1, v - 3]; })),
  // Leaves: a dense speckle of small light and dark leaves (times the crown's colour).
  leaves: canvasTex(256, (g, n) => {
    pixelFill(g, n, () => { const v = 222 + (texRng() - 0.5) * 30; return [v, v, v]; });
    for (let i = 0; i < 2600; i++) {
      const x = texRng() * n, y = texRng() * n, v = (texRng() < 0.5 ? 165 + texRng() * 35 : 242 + texRng() * 13) | 0;
      g.fillStyle = 'rgb(' + v + ',' + v + ',' + v + ')'; g.beginPath(); g.ellipse(x, y, 2.5 + texRng() * 2.5, 1.4 + texRng(), texRng() * Math.PI, 0, Math.PI * 2); g.fill();
    }
  }),
  // Bark: vertical streaks.
  bark: canvasTex(128, (g, n) => {
    const col = Array.from({ length: n }, () => 205 + (texRng() - 0.5) * 60);
    pixelFill(g, n, (x) => { const v = col[x] + (texRng() - 0.5) * 30; return [v, v, v]; });
  }),
  // 32 made-up number plates (4 x 8): white, a thin border, black letters and digits
  plates: (() => {
    const c = document.createElement('canvas'); c.width = 1024; c.height = 512;
    const g = c.getContext('2d'), L = 'ABCDEFGHJKLMNPRSTUVWXYZ', rr = PC.mulberry32(5);
    g.fillStyle = '#d9dbd6'; g.fillRect(0, 0, 1024, 512);
    for (let i = 0; i < 32; i++) {
      const x = (i % 4) * 256, y = (i >> 2) * 64;
      g.fillStyle = '#f4f4ef'; g.fillRect(x + 6, y + 6, 244, 52);
      g.strokeStyle = '#1b1c1e'; g.lineWidth = 3; g.strokeRect(x + 9, y + 9, 238, 46);
      const t = L[Math.floor(rr() * L.length)] + L[Math.floor(rr() * L.length)] + ' ' + String(1000 + Math.floor(rr() * 8999));
      g.fillStyle = '#16171a'; g.font = 'bold 38px "DIN Alternate","Arial Narrow",Arial,sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
      g.fillText(t, x + 128, y + 33);
    }
    const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t;
  })(),
  // grille mesh: dark honeycomb
  grille: canvasTex(128, (g, n) => {
    g.fillStyle = '#050506'; g.fillRect(0, 0, n, n);
    g.strokeStyle = '#2a2c30'; g.lineWidth = 3;
    const r = n / 8;
    for (let row = -1; row < 9; row++) for (let col = -1; col < 6; col++) {
      const cx = col * r * 3 + (row % 2 ? r * 1.5 : 0), cy = row * r * 0.866;
      g.beginPath(); for (let k = 0; k <= 6; k++) { const a = k * Math.PI / 3; g.lineTo(cx + r * Math.cos(a) * 0.9, cy + r * Math.sin(a) * 0.9); } g.stroke();
    }
  }),
  // Facade, one window bay per tile (3 m x 3.2 m): plaster, a reveal, a light frame with a
  // mullion, glass with a sky reflection, a sill and its shadow.
  facade: canvasTex(256, (g, n) => {
    pixelFill(g, n, () => { const v = 238 + (texRng() - 0.5) * 12; return [v, v, v]; });
    const x0 = n * 0.24, w = n * 0.52, y0 = n * 0.18, h = n * 0.54;
    g.fillStyle = '#9d9a94'; g.fillRect(x0 - 5, y0 - 5, w + 10, h + 10);
    g.fillStyle = '#f3f2ee'; g.fillRect(x0, y0, w, h);
    const gr = g.createLinearGradient(0, y0, 0, y0 + h); gr.addColorStop(0, '#7f97ad'); gr.addColorStop(0.45, '#3c4c5c'); gr.addColorStop(1, '#1f2a35');
    g.fillStyle = gr; g.fillRect(x0 + 7, y0 + 7, w / 2 - 10, h - 14); g.fillRect(x0 + w / 2 + 3, y0 + 7, w / 2 - 10, h - 14);
    g.fillStyle = 'rgba(255,255,255,.18)'; g.beginPath(); g.moveTo(x0 + 7, y0 + h * 0.55); g.lineTo(x0 + w * 0.3, y0 + 7); g.lineTo(x0 + w * 0.42, y0 + 7); g.lineTo(x0 + 7, y0 + h * 0.75); g.fill();
    g.fillStyle = '#d8d5ce'; g.fillRect(x0 - 10, y0 + h + 5, w + 20, 9);
    g.fillStyle = 'rgba(0,0,0,.16)'; g.fillRect(x0 - 10, y0 + h + 14, w + 20, 7);
  }),
  // Ground floor, one bay per tile (3 m x 4 m): a shop window under a dark fascia.
  shopfront: canvasTex(256, (g, n) => {
    pixelFill(g, n, () => { const v = 222 + (texRng() - 0.5) * 14; return [v, v - 2, v - 6]; });
    g.fillStyle = '#3a3d42'; g.fillRect(0, n * 0.08, n, n * 0.1);
    g.fillStyle = '#5b6168'; g.fillRect(n * 0.1, n * 0.24, n * 0.8, n * 0.72);
    const gr = g.createLinearGradient(0, n * 0.26, 0, n); gr.addColorStop(0, '#8aa0b4'); gr.addColorStop(0.5, '#34414f'); gr.addColorStop(1, '#1b232c');
    g.fillStyle = gr; g.fillRect(n * 0.13, n * 0.27, n * 0.74, n * 0.69);
    g.fillStyle = '#5b6168'; g.fillRect(n * 0.49, n * 0.27, n * 0.02, n * 0.69);
    g.fillStyle = 'rgba(0,0,0,.25)'; g.fillRect(0, n * 0.96, n, n * 0.04);
  }),
  // Soft dark blot (oil stains, tyre tracks): white in the middle, fading out; an alpha map.
  blot: canvasTex(128, (g, n) => {
    const big = valueNoise(n, 24, texRng);
    pixelFill(g, n, (x, y) => { const d = Math.hypot(x - n / 2, y - n / 2) / (n / 2), v = Math.max(0, 1 - d * d) * (0.55 + 0.45 * big(x, y)) * 255; return [v, v, v]; });
  }),
  // Contact shadows (contactGeoms): a soft box whose middle is a car's footprint, darker toward
  // its centre, fading out over CONTACT.pad beyond it; and a round spot for each tyre.
  contact: alphaTex(128, (u, v) => {
    const { L, W, pad } = CONTACT, x = Math.abs(u) * (L / 2 + pad), z = Math.abs(v) * (W / 2 + pad);
    const out = Math.min(1, Math.hypot(Math.max(0, x - L / 2), Math.max(0, z - W / 2)) / pad);
    return out > 0 ? 0.75 * (1 - out) ** 2 : 0.75 + 0.25 * Math.min(1, Math.min(L / 2 - x, W / 2 - z) / 0.5);
  }),
  spot: alphaTex(64, (u, v) => Math.max(0, 1 - u * u - v * v) ** 2),
};

// ----------------------------------------------------------------------------------
// Materials
// ----------------------------------------------------------------------------------
const MAT = {
  // Car paint: clearcoat over either a metallic flake base or a solid base; colour per vertex.
  // Moderate metalness and sky reflection, so a colour stays that colour (a strong mirror of
  // the bright sky turned every car light grey).
  paintMetal: new THREE.MeshPhysicalMaterial({ color: 0xffffff, vertexColors: true, metalness: 0.38, roughness: 0.36, clearcoat: 0.8, clearcoatRoughness: 0.09, envMapIntensity: 0.7 }),
  paintSolid: new THREE.MeshPhysicalMaterial({ color: 0xffffff, vertexColors: true, metalness: 0.02, roughness: 0.45, clearcoat: 0.8, clearcoatRoughness: 0.1, envMapIntensity: 0.65 }),
  // Tinted glass, see-through: the seats and dashboard show behind it.
  glass: new THREE.MeshPhysicalMaterial({ color: 0x1d272e, metalness: 0.0, roughness: 0.05, transparent: true, opacity: 0.5, depthWrite: false, envMapIntensity: 1.8, specularIntensity: 1, clearcoat: 1, clearcoatRoughness: 0.03 }),
  interior: new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, roughness: 0.88, envMapIntensity: 0.25 }),
  liner: new THREE.MeshStandardMaterial({ color: 0x0b0b0c, roughness: 0.95, side: THREE.DoubleSide }),
  lampF: new THREE.MeshPhysicalMaterial({ color: 0x2b3238, metalness: 0.6, roughness: 0.12, clearcoat: 1, clearcoatRoughness: 0.02, envMapIntensity: 1.1 }),
  drl: new THREE.MeshStandardMaterial({ color: 0xf2f5f8, roughness: 0.2, metalness: 0.0, emissive: 0x30353a }),
  lampRev: new THREE.MeshPhysicalMaterial({ color: 0xd9dcdf, roughness: 0.1, metalness: 0.2, clearcoat: 1 }),
  grille: new THREE.MeshStandardMaterial({ map: TEX.grille, roughness: 0.5, metalness: 0.3 }),
  seam: new THREE.MeshStandardMaterial({ color: 0x07080a, roughness: 1, polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -1 }),
  trim: new THREE.MeshStandardMaterial({ color: 0x141618, roughness: 0.7, metalness: 0.0 }),
  gloss: new THREE.MeshPhysicalMaterial({ color: 0x0b0c0d, roughness: 0.15, metalness: 0.2, clearcoat: 1, envMapIntensity: 1.2 }),
  chrome: new THREE.MeshStandardMaterial({ color: 0xd8dde3, roughness: 0.12, metalness: 1.0, envMapIntensity: 1.4 }),
  // side-mirror glass on the parked cars: a mirror, toned down (chrome showed as a white blob)
  mirror: new THREE.MeshStandardMaterial({ color: 0x5f6873, roughness: 0.08, metalness: 1.0, envMapIntensity: 1.0 }),
  tire: new THREE.MeshStandardMaterial({ color: 0x151515, roughness: 0.9 }),
  rim: new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, roughness: 0.26, metalness: 0.9, envMapIntensity: 1.1 }),
  disc: new THREE.MeshStandardMaterial({ color: 0x5a5d61, roughness: 0.5, metalness: 0.8 }),
  light: new THREE.MeshPhysicalMaterial({ color: 0xffffff, vertexColors: true, roughness: 0.3, metalness: 0.0, clearcoat: 0.35, clearcoatRoughness: 0.15, specularIntensity: 0.4, envMapIntensity: 0.5, emissive: 0x120000 }),
  plate: new THREE.MeshStandardMaterial({ map: TEX.plates, roughness: 0.45 }),
  plateBlank: new THREE.MeshStandardMaterial({ color: 0xf2f2ee, roughness: 0.5 }),
  line: new THREE.MeshStandardMaterial({ color: 0xe9e8e2, roughness: 0.75, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  lineDim: new THREE.MeshStandardMaterial({ color: 0xbdbcb4, roughness: 0.8, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  asphalt: new THREE.MeshStandardMaterial({ map: TEX.asphalt, vertexColors: true, roughness: 0.93, metalness: 0 }),
  grass: new THREE.MeshStandardMaterial({ map: TEX.grass, roughness: 1 }),
  concrete: new THREE.MeshStandardMaterial({ map: TEX.concrete, roughness: 0.9 }),
  kerb: new THREE.MeshStandardMaterial({ color: 0xb2afa8, vertexColors: true, map: TEX.granite, roughness: 0.8 }),
  trunk: new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, map: TEX.bark, roughness: 0.95 }),
  leaves: new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, map: TEX.leaves, roughness: 0.85, envMapIntensity: 0.4 }),
  pole: new THREE.MeshStandardMaterial({ color: 0x3e444b, roughness: 0.45, metalness: 0.6 }),
  lampGlow: new THREE.MeshStandardMaterial({ color: 0xf4f1e8, emissive: 0x2a2822, roughness: 0.3 }),
  blot: new THREE.MeshBasicMaterial({ color: 0x000000, alphaMap: TEX.blot, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -3, polygonOffsetUnits: -3 }),
  contact: new THREE.MeshBasicMaterial({ color: 0x000000, alphaMap: TEX.contact, opacity: 0.6, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 }),
  contactSpot: new THREE.MeshBasicMaterial({ color: 0x000000, alphaMap: TEX.spot, opacity: 0.5, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 }),
};

// Glass is see-through when looked at square on and turns into a mirror of the sky toward
// grazing angles (Fresnel), as a windscreen does; the opacity follows the view angle.
MAT.glass.onBeforeCompile = sh => {
  sh.fragmentShader = sh.fragmentShader.replace('#include <opaque_fragment>', `#include <opaque_fragment>
    float fres = pow(1.0 - clamp(abs(dot(normal, normalize(vViewPosition))), 0.0, 1.0), 2.0);
    gl_FragColor.a = mix(gl_FragColor.a, 0.97, fres);`);
};

// ----------------------------------------------------------------------------------
// Procedural car at the real dimensions of a catalogue model (parkcore CAR_MODELS).
// Local frame: origin at the rear-axle centre on the ground, +X forward, +Y up,
// Z lateral (+Z = right side). Returns parts {geom, mat, color?, wheel?} so parked
// cars can be merged into a few draw calls. paint = {c, metal} from ParkCore.pickPaint;
// v (0..1) picks this car's trim (rims, black roof, interior, plate), stable per car.
//
// The body is lofted: stations along the car, each a rounded section across it (bottom,
// side drawn in toward the shoulder, crowned top), its height from the side profile and its
// width rounded off at both ends in plan view. The greenhouse is a second loft on top, cut
// into glass, pillars and roof by position. Lamps, grille, plates and seams are thin patches
// laid on the body surface, so they follow its curves. Glass is see-through, with seats and
// a dashboard behind it.
// ----------------------------------------------------------------------------------
// Per model: grille, daytime light, tail lamps, rim designs; black roof as a probability.
const CAR_STYLE = {
  'VW Polo (2018)': { grille: 'bar', drl: 'strip', tail: 'split', rims: ['spoke5', 'multi'], lampH: 0.075 },
  'VW Golf 8': { grille: 'bar', drl: 'bar', tail: 'split', rims: ['multi', 'turbine'], lampH: 0.065 },
  'Renault Clio V': { grille: 'big', drl: 'cshape', tail: 'cshape', rims: ['turbine', 'spoke5'], lampH: 0.085 },
  'Toyota Corolla hatch (2019)': { grille: 'big', drl: 'strip', tail: 'bar', rims: ['spoke5', 'turbine'], lampH: 0.065, blackRoof: 0.45 },
  'Skoda Octavia IV': { grille: 'big', drl: 'strip', tail: 'split', rims: ['turbine', 'multi'], lampH: 0.075 },
  'Tesla Model 3': { grille: 'none', drl: 'strip', tail: 'split', rims: ['turbine', 'spoke5'], lampH: 0.06, blackRoof: 1 },
  'BMW 3 Series (G20)': { grille: 'kidney', drl: 'strip', tail: 'split', rims: ['multi', 'spoke5'], lampH: 0.07 },
  'VW Tiguan II': { grille: 'bar', drl: 'strip', tail: 'bar', rims: ['spoke5', 'multi'], lampH: 0.08, clad: true, rails: true },
  default: { grille: 'bar', drl: 'strip', tail: 'split', rims: ['spoke5'], lampH: 0.07 },
};
// Rims stay bright and spoked: the spokes against the black tyre are much of what the rear
// camera's two-frame test sees of a parked car (dark or closed aero rims cost detections).
const RIM_COLORS = ['#c9ced4', '#c9ced4', '#d6d9dd', '#9da3aa'];
const INTERIORS = ['#26272a', '#26272a', '#26272a', '#4d4f53', '#4d4f53', '#a89a80'];

// Lower and upper y of a closed outline cut at x.
function envelopeOf(pts) {
  return x => {
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i < pts.length; i++) {
      const a = pts[i], b = pts[(i + 1) % pts.length];
      if (x < Math.min(a.x, b.x) - 1e-9 || x > Math.max(a.x, b.x) + 1e-9) continue;
      if (Math.abs(b.x - a.x) < 1e-9) { lo = Math.min(lo, a.y, b.y); hi = Math.max(hi, a.y, b.y); continue; }
      const y = a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x);
      lo = Math.min(lo, y); hi = Math.max(hi, y);
    }
    return [lo, hi];
  };
}
// A tube through rings of points (one ring per station, each closed): faces sorted into
// material buckets by classify(i, k) for the face between station i and i+1, ring point k and k+1.
function loftParts(rings, classify, closed) {
  const n = rings[0].length, pos = [];
  for (const ring of rings) for (const p of ring) pos.push(p[0], p[1], p[2]);
  const buckets = {};
  for (let i = 0; i < rings.length - 1; i++) for (let k = 0; k < (closed ? n : n - 1); k++) {
    const key = classify(i, k);
    if (!key) continue;
    const a = i * n + k, b = i * n + (k + 1) % n, c2 = a + n, d = b + n;
    (buckets[key] = buckets[key] || []).push(a, c2, b, b, c2, d);
  }
  // shared positions and normals, so the surface stays smooth across material borders
  const all = new THREE.BufferGeometry();
  all.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  all.setIndex(Object.values(buckets).flat());
  all.computeVertexNormals();
  const out = {};
  for (const [key, idx] of Object.entries(buckets)) {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', all.attributes.position); g.setAttribute('normal', all.attributes.normal);
    g.setIndex(idx); out[key] = g;
  }
  return out;
}

function carParts(c, paint, v) {
  const parts = [];
  const col = new THREE.Color(paint.c);
  const paintMat = paint.metal > 0.3 ? 'paintMetal' : 'paintSolid';
  const rng = PC.mulberry32(Math.floor((v === undefined ? 0.37 : v) * 1e6) + 11);
  const P = (geom, extra) => parts.push(Object.assign({ geom, mat: paintMat, color: col }, extra || {}));
  const A = (geom, mat, extra) => parts.push(Object.assign({ geom, mat }, extra || {}));
  const xr = -c.rearOverhang, xf = c.wheelbase + c.frontOverhang, H = c.height, W = c.width;
  const r = c.wheelRadius, ra = r + 0.06, yb = 0.2 + (c.shape === 'suv' ? 0.06 : 0);
  const shape = c.shape, st = CAR_STYLE[c.name] || CAR_STYLE.default;
  const rimStyle = st.rims[Math.floor(rng() * st.rims.length)], rimCol = new THREE.Color(RIM_COLORS[Math.floor(rng() * RIM_COLORS.length)]);
  const blackRoof = rng() < (st.blackRoof || 0) && !['#121315', '#1c1d1f'].includes(paint.c);
  const inCol = new THREE.Color(INTERIORS[Math.floor(rng() * INTERIORS.length)]), plate = Math.floor(rng() * 32);
  const caliper = new THREE.Color(rng() < 0.25 ? '#b3151b' : '#3a3d42'), handle = rng() < 0.5 ? 'chrome' : 'gloss';
  if (shape === 'van') vanBody(c, parts, col, paintMat);
  else carBody();

  function carBody() {
  const belt = H * (shape === 'suv' ? 0.6 : 0.655);
  const nose = belt - 0.2;
  const wsBase = c.wheelbase - (shape === 'sedan' ? 0.12 : 0.25);
  // Side profile of the lower body, with the wheel arches cut out.
  const s = new THREE.Shape();
  s.moveTo(xr + 0.14, yb);
  s.lineTo(-ra, yb); s.lineTo(-ra, r); s.absarc(0, r, ra, Math.PI, 0, true); s.lineTo(ra, yb);
  s.lineTo(c.wheelbase - ra, yb); s.lineTo(c.wheelbase - ra, r); s.absarc(c.wheelbase, r, ra, Math.PI, 0, true); s.lineTo(c.wheelbase + ra, yb);
  s.lineTo(xf - 0.16, yb);
  s.quadraticCurveTo(xf, yb, xf, yb + 0.2);
  s.lineTo(xf, nose - 0.1);
  s.quadraticCurveTo(xf - 0.01, nose, xf - 0.22, nose + 0.04);
  s.quadraticCurveTo((xf + wsBase) / 2, belt - 0.02, wsBase, belt);
  if (shape === 'sedan') {
    s.lineTo(xr + 0.25, belt + 0.03);
    s.quadraticCurveTo(xr, belt + 0.03, xr, belt - 0.16);
  } else {
    s.lineTo(xr + 0.12, belt);
    s.quadraticCurveTo(xr - 0.005, belt - 0.01, xr, belt - 0.15);
  }
  s.lineTo(xr, yb + 0.16);
  s.quadraticCurveTo(xr, yb, xr + 0.14, yb);
  const env = envelopeOf(s.getPoints(12));
  // Plan view: the corners rounded off as quarter ellipses, down to g of the full width at the ends.
  const Rf = Math.min(0.5, c.frontOverhang * 0.58), Rr = Math.min(0.4, c.rearOverhang * 0.5), gF = 0.84, gR = 0.86;
  const gOf = x => x > xf - Rf ? gF + (1 - gF) * Math.sqrt(Math.max(0, 1 - ((x - xf + Rf) / Rf) ** 2))
    : x < xr + Rr ? gR + (1 - gR) * Math.sqrt(Math.max(0, 1 - ((xr + Rr - x) / Rr) ** 2)) : 1;
  const hw0 = W / 2 - 0.005, crown = 0.022;
  const sec = x => {
    const [ylo, yhi] = env(x), h = Math.max(0.002, yhi - ylo), hw = hw0 * gOf(x);
    return { ylo, yhi, hw, rB: Math.min(0.06, h * 0.3), rT: Math.min(0.075, h * 0.4), top: hw - 0.04 };
  };
  // the side surface: z at height y, on the section at x (the same curve as halfPts)
  const zAt = (x, y) => {
    const q = sec(x); y = clamp(y, q.ylo, q.yhi);
    if (y < q.ylo + q.rB) { const d = q.ylo + q.rB - y; return q.hw - q.rB + Math.sqrt(Math.max(0, q.rB * q.rB - d * d)); }
    if (y > q.yhi - q.rT) { const d = y - (q.yhi - q.rT); return q.top - q.rT + Math.sqrt(Math.max(0, q.rT * q.rT - d * d)); }
    const t = (y - q.ylo - q.rB) / Math.max(1e-6, q.yhi - q.rT - q.ylo - q.rB);
    return q.hw + (q.top - q.hw) * t * t;
  };
  const NB = 2, NBC = 3, NS = 4, NTC = 4, NT = 3;
  const halfPts = q => {
    const o = [];
    for (let i = 0; i < NB; i++) o.push([(q.hw - q.rB) * i / NB, q.ylo]);
    for (let i = 0; i < NBC; i++) { const a = -Math.PI / 2 + Math.PI / 2 * i / NBC; o.push([q.hw - q.rB + q.rB * Math.cos(a), q.ylo + q.rB + q.rB * Math.sin(a)]); }
    for (let i = 0; i < NS; i++) { const t = i / NS; o.push([q.hw + (q.top - q.hw) * t * t, q.ylo + q.rB + (q.yhi - q.rT - q.ylo - q.rB) * t]); }
    for (let i = 0; i < NTC; i++) { const a = Math.PI / 2 * i / NTC; o.push([q.top - q.rT + q.rT * Math.cos(a), q.yhi - q.rT + q.rT * Math.sin(a)]); }
    for (let i = 0; i <= NT; i++) { const z = (q.top - q.rT) * (1 - i / NT); o.push([z, q.yhi + crown * (1 - (z / Math.max(0.01, q.top - q.rT)) ** 2)]); }
    return o;
  };
  const HALF = NB + NBC + NS + NTC + NT + 1;
  const ringAt = x => {
    const h = halfPts(sec(x)), ring = h.map(p => [x, p[1], p[0]]);
    for (let i = HALF - 2; i >= 1; i--) ring.push([x, h[i][1], -h[i][0]]);
    return ring;
  };
  // face between ring points k and k+1 -> which part of the section (mirrored for the left half)
  const RING = 2 * HALF - 2, half = k => { k %= RING; return k < HALF ? k : RING - k; };
  const partOf = k => { const j = Math.min(half(k), half(k + 1));
    return j < NB ? 'bottom' : j < NB + NBC ? 'bcorner' : j < NB + NBC + NS ? 'side' : j < NB + NBC + NS + NTC ? 'shoulder' : 'top'; };
  // stations: by angle round the rounded ends, every 7 cm between, dense over the arches
  const xs = [];
  for (let i = 0; i <= 8; i++) xs.push(xr + Rr * (1 - Math.cos(Math.PI / 2 * i / 8)));
  for (let i = 0; i <= 10; i++) xs.push(xf - Rf * (1 - Math.cos(Math.PI / 2 * i / 10)));
  for (let x = xr + Rr; x < xf - Rf; x += 0.1) xs.push(x);
  for (const ax of [0, c.wheelbase]) { for (let a = -ra; a <= ra + 1e-6; a += ra / 5) xs.push(ax + a); xs.push(ax - ra + 0.003, ax + ra - 0.003); }
  xs.sort((a, b) => a - b);
  const X = xs.filter((x, i) => i === 0 || x - xs[i - 1] > 0.004);
  // the greenhouse footprint, for the dark deck seen through the glass
  let rb, rt;   // rear-window base and top x
  if (shape === 'sedan') { rb = xr + 0.95; rt = xr + 1.45; }
  else if (shape === 'suv') { rb = xr + 0.1; rt = xr + 0.22; }
  else { rb = xr + 0.12; rt = xr + 0.42; }
  const wsTop = c.wheelbase - (shape === 'sedan' ? 0.95 : 1.02);
  const body = loftParts(X.map(ringAt), (i, k) => {
    const pt = partOf(k), xm = (X[i] + X[i + 1]) / 2;
    // the underside is dark; where it curves up into the bumpers it is painted (the lower
    // bumper is also what the camera sees of a parked car's front when it looks into the bay)
    if (pt === 'bottom') return xm > xf - 0.17 || xm < xr + 0.15 ? 'paint' : 'under';
    if (pt === 'top' && xm > rb + 0.02 && xm < wsBase - 0.03) return 'deck';
    return 'paint';
  }, true);
  for (const [k, g] of Object.entries(body)) {
    if (k === 'paint') P(g); else if (k === 'deck') A(g, 'interior', { color: inCol, inside: true }); else A(g, 'trim');
  }
  // end caps: flat faces closing the loft at both ends
  for (const [x, sgn] of [[X[0], -1], [X[X.length - 1], 1]]) {
    const ring = ringAt(x), q = sec(x), cy = (q.ylo + q.yhi) / 2, pos = [x, cy, 0], idx = [];
    for (const p of ring) pos.push(p[0], p[1], p[2]);
    for (let k = 0; k < ring.length; k++) sgn > 0 ? idx.push(0, 1 + (k + 1) % ring.length, 1 + k) : idx.push(0, 1 + k, 1 + (k + 1) % ring.length);
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx); g.computeVertexNormals();
    P(g);
  }

  // Decals. On a side: x from x0 to x1 (the body stations between them, so a patch wraps
  // round a rounded corner smoothly), y from y0 to y1 (each a number or a function of x);
  // on an end face: z from z0 to z1. off = how far it stands proud of the paint.
  const sideDecal = (side, x0, x1, y0, y1, off, ny, uvFn) => {
    const xsD = [x0].concat(X.filter(x => x > x0 + 0.002 && x < x1 - 0.002), [x1]);
    const xx = [];
    for (let i = 0; i < xsD.length; i++) { if (i) { const gap = xsD[i] - xsD[i - 1], m = Math.ceil(gap / 0.04); for (let j = 1; j < m; j++) xx.push(xsD[i - 1] + gap * j / m); } xx.push(xsD[i]); }
    ny = ny || 3;
    const pos = [], uv = [];
    for (const x of xx) {
      const q = sec(x), a = typeof y0 === 'function' ? y0(x) : y0, b = typeof y1 === 'function' ? y1(x) : y1;
      for (let j = 0; j <= ny; j++) {
        const y = clamp(a + (b - a) * j / ny, q.ylo, q.yhi);
        pos.push(x, y, side * zAt(x, y)); uv.push((x - x0) / Math.max(1e-6, x1 - x0), j / ny);
      }
    }
    return grid(pos, uv, xx.length, ny + 1, side < 0, off, uvFn);
  };
  const endDecal = (end, z0, z1, y0, y1, off, nz, uvFn) => {
    const x = end > 0 ? X[X.length - 1] : X[0], q = sec(x);
    nz = nz || 4;
    const ny = 3, pos = [], uv = [];
    for (let i = 0; i <= nz; i++) for (let j = 0; j <= ny; j++) {
      const y = clamp(y0 + (y1 - y0) * j / ny, q.ylo, q.yhi), zl = zAt(x, y);
      pos.push(x, y, clamp(z0 + (z1 - z0) * i / nz, -zl, zl)); uv.push(i / nz, j / ny);
    }
    return grid(pos, uv, nz + 1, ny + 1, end > 0, off, uvFn);
  };
  // a grid of na x nb points (b fastest) as triangles, pushed out along its normals by off
  function grid(pos, uv, na, nb, flip, off, uvFn) {
    const idx = [];
    for (let i = 0; i < na - 1; i++) for (let j = 0; j < nb - 1; j++) {
      const a = i * nb + j, b = a + nb, c2 = a + 1, d = b + 1;
      if (flip) idx.push(a, c2, b, b, c2, d); else idx.push(a, b, c2, b, d, c2);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx); g.computeVertexNormals();
    const p = g.attributes.position, n = g.attributes.normal;
    for (let i = 0; i < p.count; i++) p.setXYZ(i, p.getX(i) + n.getX(i) * off, p.getY(i) + n.getY(i) * off, p.getZ(i) + n.getZ(i) * off);
    if (uvFn) for (let i = 0; i < uv.length; i += 2) { const t = uvFn(uv[i], uv[i + 1]); uv[i] = t[0]; uv[i + 1] = t[1]; }
    g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
    return g;
  }
  const qF = sec(X[X.length - 1]), qR = sec(X[0]);
  const capZ = (q, y) => zAt(q === qF ? X[X.length - 1] : X[0], y);
  // Front: headlamps wrapping round the corners, a daytime light along them, grille, intake.
  const lh = st.lampH, ly1 = Math.min(qF.yhi - 0.015, nose - 0.11), ly0 = ly1 - lh;
  const czF = capZ(qF, (ly0 + ly1) / 2), lampIn = czF * 0.42;
  for (const side of [-1, 1]) {
    A(sideDecal(side, xf - Rf * 0.84, xf, ly0 - 0.012, ly1 + 0.01, 0.003), 'gloss');
    A(endDecal(1, side > 0 ? lampIn - 0.012 : -czF, side > 0 ? czF : -lampIn + 0.012, ly0 - 0.012, ly1 + 0.01, 0.003), 'gloss');
    A(sideDecal(side, xf - Rf * 0.8, xf, ly0, ly1, 0.005), 'lampF');
    A(endDecal(1, side > 0 ? lampIn : -czF, side > 0 ? czF : -lampIn, ly0, ly1, 0.005), 'lampF');
    A(endDecal(1, side > 0 ? czF * 0.72 : -czF * 0.9, side > 0 ? czF * 0.9 : -czF * 0.72, ly0 + 0.012, ly1 - 0.022, 0.0075, 2), 'drl', { drl: true });
    A(sideDecal(side, xf - Rf * 0.78, xf, ly1 - 0.014, ly1 - 0.002, 0.007), 'drl', { drl: true });
    A(endDecal(1, side > 0 ? lampIn + 0.01 : -czF, side > 0 ? czF : -lampIn - 0.01, ly1 - 0.014, ly1 - 0.002, 0.007), 'drl', { drl: true });
    if (st.drl === 'cshape') A(endDecal(1, side > 0 ? lampIn : -lampIn - 0.014, side > 0 ? lampIn + 0.014 : -lampIn, ly0 - 0.09, ly1, 0.007, 1), 'drl', { drl: true });
  }
  if (st.drl === 'bar') A(endDecal(1, -lampIn, lampIn, ly1 - 0.012, ly1 - 0.003, 0.007), 'drl', { drl: true });
  const gw = qF.hw * 0.4;
  if (st.grille === 'big') {
    A(endDecal(1, -gw - 0.02, gw + 0.02, yb + 0.21, ly1 - 0.005, 0.004), 'chrome');
    A(endDecal(1, -gw, gw, yb + 0.23, ly1 - 0.02, 0.007, 4, (u, w) => [u * gw * 8, w * 3]), 'grille');
  } else if (st.grille === 'bar') {
    A(endDecal(1, -lampIn + 0.01, lampIn - 0.01, ly0 + 0.005, ly1 - 0.02, 0.005, 4, (u, w) => [u * 6, w]), 'grille');
    A(endDecal(1, -lampIn + 0.01, lampIn - 0.01, ly1 - 0.03, ly1 - 0.022, 0.007), 'chrome');
  } else if (st.grille === 'kidney') {
    for (const sd of [-1, 1]) {
      A(endDecal(1, sd > 0 ? 0.025 : -0.2, sd > 0 ? 0.2 : -0.025, ly0 - 0.06, ly1 - 0.005, 0.004), 'chrome');
      A(endDecal(1, sd > 0 ? 0.04 : -0.185, sd > 0 ? 0.185 : -0.04, ly0 - 0.045, ly1 - 0.02, 0.007, 3, (u, w) => [u * 2, w * 2]), 'grille');
    }
  }
  // lower air intake across the bumper, low down where the bumper curves under (it is also
  // part of what the rear camera's bay test sees of a parked car's front)
  A(new RoundedBoxGeometry(0.09, 0.12, qF.hw * 1.24, 2, 0.03).translate(xf - 0.05, yb + 0.115, 0), 'grille');
  A(endDecal(1, -0.26, 0.26, yb + 0.245, yb + 0.355, 0.009, 1, (u, w) => plateUV(plate, 1 - u, w)), 'plate');
  // Rear: tail lamps (and a bar between them), reverse lamps, plate, diffuser.
  const ty1 = Math.min(qR.yhi - 0.02, belt - (shape === 'sedan' ? 0.02 : 0.06)), ty0 = ty1 - 0.1;
  const czR = capZ(qR, (ty0 + ty1) / 2), tailIn = czR * (st.tail === 'cshape' ? 0.5 : 0.42);
  for (const side of [-1, 1]) {
    const lamp = side < 0 ? 'tailL' : 'tailR';
    A(sideDecal(side, xr, xr + Rr * 0.89, ty0 - 0.01, ty1 + 0.01, 0.003), 'gloss');
    A(endDecal(-1, side > 0 ? tailIn - 0.01 : -czR, side > 0 ? czR : -tailIn + 0.01, ty0 - 0.01, ty1 + 0.01, 0.003), 'gloss');
    A(sideDecal(side, xr, xr + Rr * 0.85, ty0, ty1, 0.005), 'light', { color: new THREE.Color('#6d070b'), lamp });
    A(endDecal(-1, side > 0 ? tailIn : -czR, side > 0 ? czR : -tailIn, ty0, ty1, 0.005), 'light', { color: new THREE.Color('#6d070b'), lamp });
    A(endDecal(-1, side > 0 ? tailIn + 0.02 : -tailIn - 0.09, side > 0 ? tailIn + 0.09 : -tailIn - 0.02, ty0 + 0.012, ty0 + 0.045, 0.007), 'lampRev', { rev: true });
    if (st.tail === 'cshape') A(endDecal(-1, side > 0 ? tailIn : -tailIn - 0.016, side > 0 ? tailIn + 0.016 : -tailIn, ty0 - 0.08, ty1, 0.007, 1), 'light', { color: new THREE.Color('#6d070b'), lamp });
    A(sideDecal(side, xr, xr + Rr * 0.6, x => sec(x).ylo, yb + 0.12, 0.003), 'trim');
  }
  if (st.tail === 'bar') A(endDecal(-1, -tailIn, tailIn, ty1 - 0.035, ty1 - 0.01, 0.005), 'light', { color: new THREE.Color('#6d070b'), lamp: 'tailC' });
  A(endDecal(-1, -qR.hw * 0.7, qR.hw * 0.7, Math.max(qR.ylo, yb), yb + 0.14, 0.003, 6), 'trim');
  const py1 = Math.min(ty0 - 0.04, belt - 0.36);
  A(endDecal(-1, -0.26, 0.26, py1 - 0.11, py1, 0.006, 1, (u, w) => plateUV(plate + 7, u, w)), 'plate');
  // Sides: door seams, handles, sill; SUVs have black cladding over the arches and sills.
  const bx = (rt + wsTop) / 2 + 0.05;
  const doorFront = wsBase - 0.08, doorRear = Math.max(ra + 0.05, rb + (shape === 'sedan' ? -0.35 : 0.25));
  for (const side of [-1, 1]) {
    for (const x of [doorFront, bx, doorRear]) A(sideDecal(side, x - 0.003, x + 0.003, x2 => sec(x2).ylo + 0.07, belt - 0.015, 0.0015, 2), 'seam');
    for (const hx of [bx - 0.28, Math.max(doorRear + 0.22, bx - 0.95)]) A(sideDecal(side, hx - 0.07, hx + 0.07, belt - 0.125, belt - 0.098, 0.008, 1), handle);
    // black plastic sill between the wheels (SUVs: cladding round the arches as well); its edge
    // is also what the camera's two-frame test sees on a parked car's flank
    if (st.clad) A(sideDecal(side, xr + 0.15, xf - 0.15, x => sec(x).ylo, x => sec(x).ylo + 0.075, 0.004, 1), 'trim');
    A(sideDecal(side, ra + 0.02, c.wheelbase - ra - 0.02, x => sec(x).ylo, yb + 0.085, 0.005, 2), 'trim');
    // Mirror on a black arm at the front corner of the door, where the driver sees it through the
    // side window clear of the A-pillar: a mirror's shape, wider than tall (about 22 x 14 cm),
    // the outer edge taller than the inner, the corners rounded; a rounded shell behind it.
    const mx = wsBase - 0.36, mz = side * (zAt(mx, belt) + 0.15), my = belt + 0.19, gx = mx - 0.07;
    A(mirrorOutline(mz, my, side, 0, 0.035, 'shape', gx + 0.002), 'trim');                 // black rim
    P(mirrorOutline(mz, my, side, 0.012, 0.045, 'shell', gx + 0.006), { noClip: true });   // (outside the cabin: not cut by the driver's view, buildEgo)
    A(new THREE.BoxGeometry(0.08, 0.045, 0.14).translate(gx + 0.08, my - 0.045, mz - side * 0.14), 'trim');
    const glassG = mirrorOutline(mz, my, side, -0.01, 0.028, 'shape', gx);
    glassG.computeBoundingBox();
    const gb = glassG.boundingBox;
    A(glassG, 'mirror', { sideMirror: side, mw: gb.max.z - gb.min.z, mh: gb.max.y - gb.min.y });   // the glass (the own car's: a live picture, buildEgo)
  }
  // wheel-arch liners (dark, the inside of the arch)
  for (const ax of [0, c.wheelbase]) for (const side of [-1, 1])
    A(new THREE.CylinderGeometry(ra - 0.004, ra - 0.004, 0.34, 18, 1, true, Math.PI / 2, Math.PI).rotateX(Math.PI / 2).translate(ax, r, side * (W / 2 - 0.18)), 'liner');

  // Greenhouse: a second loft from the rear-window base to the windscreen base, drawn in
  // toward the roof, cut into glass, seal, frame, pillars and roof.
  const g = new THREE.Shape();
  g.moveTo(rb, belt - 0.02);
  g.lineTo(wsBase - 0.02, belt - 0.02);
  g.lineTo(wsTop, H - 0.03);
  g.quadraticCurveTo(wsTop - 0.08, H, wsTop - 0.25, H);
  g.lineTo(rt + 0.18, H);
  g.quadraticCurveTo(rt, H, rt, H - 0.05);
  g.lineTo(rb, belt - 0.02);
  const genv = envelopeOf(g.getPoints(10)), tumble = shape === 'suv' ? 0.12 : 0.16;
  const SIDE_T = shape === 'suv' ? [0, 0.08, 0.45, 0.78] : [0, 0.08, 0.5, 0.88], NC = 4, NR = 4, GH = SIDE_T.length + NC + NR + 1;
  const ghHalf = x => {
    const q = sec(x), lo = belt - 0.02, hi = Math.max(lo + 0.001, genv(x)[1]), h = hi - lo;
    const hwB = q.top - 0.045, tan = tumble / (H - belt), rc = Math.min(0.07, h * 0.4);
    const zs = y => hwB - (y - lo) * tan, o = [];
    for (const t of SIDE_T) { const y = lo + (h - rc) * t; o.push([zs(y), y]); }
    const zc = zs(hi - rc) - rc;
    for (let i = 0; i < NC; i++) { const a = Math.PI / 2 * i / NC; o.push([zc + rc * Math.cos(a), hi - rc + rc * Math.sin(a)]); }
    for (let i = 0; i <= NR; i++) { const z = zc * (1 - i / NR); o.push([z, hi + 0.02 * (1 - (z / Math.max(0.01, zc)) ** 2)]); }
    return o;
  };
  const ghRing = x => { const h = ghHalf(x), ring = h.map(p => [x, p[1], p[0]]); for (let i = GH - 2; i >= 0; i--) ring.push([x, h[i][1], -h[i][0]]); return ring; };
  const cP = shape === 'sedan' ? rt : rt + 0.3;   // where the rear side window ends
  const gx = [rb, rt, wsTop, wsBase - 0.02, bx - 0.05, bx + 0.05, cP];
  for (let x = rb; x < wsBase - 0.02; x += 0.085) gx.push(x);
  gx.sort((a, b) => a - b);
  const GX = gx.filter((x, i) => (i === 0 || x - gx[i - 1] > 0.004) && x >= rb && x <= wsBase - 0.02);
  const roofMat = blackRoof ? 'gloss' : 'paint';
  const gh = loftParts(GX.map(ghRing), (i, k) => {
    const m = q => q < GH ? q : 2 * GH - 2 - q, j = Math.min(m(k), m(k + 1)), xm = (GX[i] + GX[i + 1]) / 2;
    const zone = xm > wsTop ? 'ws' : xm < rt ? 'rear' : 'mid';
    if (j >= SIDE_T.length + NC) return zone === 'mid' ? roofMat : 'glass';                   // roof, windscreen, rear window
    if (j >= SIDE_T.length) return zone === 'rear' ? 'paint' : roofMat;                        // roof edge, A and C pillars
    if (zone === 'rear' || xm < cP) return 'paint';
    if (Math.abs(xm - bx) < 0.05) return 'gloss';
    return j === 0 ? 'trim' : j === SIDE_T.length - 1 ? (shape === 'suv' && !blackRoof ? 'paint' : 'gloss') : 'glass';
  }, false);
  for (const [k, gg] of Object.entries(gh)) { if (k === 'paint') P(gg, { cab: true }); else A(gg, k, { cab: true }); }
  if (st.rails) for (const side of [-1, 1]) {
    const zr = ghHalf((rt + wsTop) / 2)[SIDE_T.length + NC][0] - 0.08;
    A(new RoundedBoxGeometry(wsTop - rt - 0.25, 0.04, 0.04, 2, 0.015).translate((wsTop + rt) / 2, H + 0.035, side * zr), 'trim', { cab: true });
  }
  // A simple interior behind the glass (dashboard, wheel, seats), in the trim colour.
  const I = (geom, cc) => A(geom, 'interior', { color: cc || inCol, inside: true });
  const hwB = sec(bx).top - 0.12, hr = H - belt, dash = new THREE.Color('#1e1f22');
  // the dashboard stays behind the raked windscreen (its top edge where the glass is that high; set
  // further forward it poked through the glass as a dark slab on the bonnet)
  const wsRun = (wsBase - 0.02 - wsTop) / (H - 0.03 - (belt - 0.02)), dashTop = belt + 0.13;
  const dashFront = wsBase - 0.02 - (dashTop - (belt - 0.02)) * wsRun - 0.03;
  I(new THREE.BoxGeometry(0.42, 0.16, 2 * hwB).translate(dashFront - 0.21, dashTop - 0.08, 0), dash);
  I(new THREE.TorusGeometry(0.17, 0.02, 6, 20).rotateY(Math.PI / 2).rotateZ(-0.45).translate(wsBase - 0.62, belt + 0.14, -hwB * 0.48), dash);
  for (const zc of [-hwB * 0.48, hwB * 0.48]) {
    I(new THREE.BoxGeometry(0.11, 0.6, 0.46).rotateZ(0.26).translate(bx - 0.3, belt + 0.08, zc));
    I(new RoundedBoxGeometry(0.09, 0.17, 0.25, 2, 0.03).translate(bx - 0.37, belt + hr * 0.74, zc));
  }
  const rearX = Math.max(rt + 0.3, bx - 1.0);
  if (rearX < bx - 0.5) {
    I(new THREE.BoxGeometry(0.1, 0.42, 2 * hwB - 0.06).rotateZ(0.3).translate(rearX, belt + 0.02, 0));
    for (const zc of [-hwB * 0.55, 0, hwB * 0.55]) I(new RoundedBoxGeometry(0.08, 0.13, 0.22, 2, 0.03).translate(rearX - 0.08, belt + hr * 0.52, zc));
  }
  }

  // Wheels: rounded tyre, rim of the car's design and colour, brake disc and calliper.
  // Pivots at axle centres; the rim face only on the outer side.
  const tw = Math.min(0.235, 0.185 + (W - 1.75) * 0.5), rimR = r * 0.68;
  const tyre = (() => {
    const pr = [], sh = 0.035, n = 4;
    pr.push(new THREE.Vector2(rimR + 0.012, -tw / 2 + 0.01));
    for (let i = 0; i <= n; i++) { const a = -Math.PI / 2 + Math.PI / 2 * i / n; pr.push(new THREE.Vector2(r - sh + sh * Math.cos(a), -tw / 2 + sh + sh * Math.sin(a))); }
    for (let i = 0; i <= n; i++) { const a = Math.PI / 2 * i / n; pr.push(new THREE.Vector2(r - sh + sh * Math.cos(a), tw / 2 - sh + sh * Math.sin(a))); }
    pr.push(new THREE.Vector2(rimR + 0.012, tw / 2 - 0.01));
    return pr;
  })();
  const wheelGeoms = zf => {
    const out = [], zF = zf * (tw / 2 - 0.028);
    const R = (geom, color) => out.push({ geom, mat: 'rim', color: color || rimCol });
    out.push({ geom: new THREE.LatheGeometry(tyre, 22).rotateX(Math.PI / 2), mat: 'tire' });
    out.push({ geom: new THREE.CylinderGeometry(rimR, rimR, tw * 0.85, 24, 1, true).rotateX(Math.PI / 2), mat: 'disc' });
    out.push({ geom: new THREE.CylinderGeometry(rimR * 0.8, rimR * 0.8, 0.022, 22).rotateX(Math.PI / 2).translate(0, 0, zf * (tw / 2 - 0.085)), mat: 'disc' });
    R(new THREE.BoxGeometry(0.075, 0.11, 0.045).translate(-rimR * 0.62, rimR * 0.3, zf * (tw / 2 - 0.07)), caliper);
    R(new THREE.TorusGeometry(rimR - 0.006, 0.011, 6, 30).translate(0, 0, zf * (tw / 2 - 0.012)));
    R(new THREE.CylinderGeometry(0.055, 0.062, 0.03, 14).rotateX(Math.PI / 2).translate(0, 0, zF + zf * 0.008));
    const spoke = (w, a, twist) => { const L = rimR - 0.06, b = new THREE.BoxGeometry(L, w, 0.018); if (twist) b.rotateX(twist); R(b.translate(L / 2 + 0.05, 0, zF).rotateZ(a)); };
    if (rimStyle === 'spoke5') for (let i = 0; i < 5; i++) { spoke(0.026, i * 2 * Math.PI / 5 + 0.13); spoke(0.026, i * 2 * Math.PI / 5 - 0.13); }
    else if (rimStyle === 'multi') for (let i = 0; i < 10; i++) spoke(0.022, i * 2 * Math.PI / 10);
    else if (rimStyle === 'turbine') for (let i = 0; i < 14; i++) spoke(0.03, i * 2 * Math.PI / 14, 0.7);
    else {
      R(new THREE.CylinderGeometry(rimR - 0.012, rimR - 0.012, 0.012, 28).rotateX(Math.PI / 2).translate(0, 0, zF));
      for (let i = 0; i < 5; i++) out.push({ geom: new THREE.BoxGeometry(0.075, 0.032, 0.004).translate(rimR * 0.62, 0, zF + zf * 0.008).rotateZ(i * 2 * Math.PI / 5), mat: 'tire' });
    }
    return out;
  };
  for (const [name, x, z] of [['rl', 0, c.track / 2], ['rr', 0, -c.track / 2], ['fl', c.wheelbase, -c.track / 2], ['fr', c.wheelbase, c.track / 2]]) {
    for (const wp of wheelGeoms(Math.sign(z))) parts.push(Object.assign(wp, { wheel: name, wx: x, wz: z, wy: r }));
  }
  return parts;
}
// Number plates: one atlas of 32 made-up plates (white, black letters), uv into cell i.
const plateUV = (i, u, w) => { i = ((i % 32) + 32) % 32; return [((i % 4) + 0.03 + 0.94 * u) / 4, 1 - ((i >> 2) + 0.06 + 0.88 * (1 - w)) / 8]; };

// Camper van (low-profile, on a van chassis): painted cab and lower body, white
// habitation box over it, cab glass, habitation windows, tall tail lamps.
function vanBody(c, parts, col, paintMat) {
  const P = (geom, color, mat) => parts.push({ geom, mat: mat || paintMat, color: color || col });
  const A = (geom, mat, extra) => parts.push(Object.assign({ geom, mat }, extra || {}));
  const box = (lx, ly, lz, x, y, z) => new THREE.BoxGeometry(lx, ly, lz).translate(x, y, z);
  const xr = -c.rearOverhang, xf = c.wheelbase + c.frontOverhang, H = c.height, W = c.width;
  const r = c.wheelRadius, ra = r + 0.07, yb = 0.3, belt = 1.12;
  const wsB = xf - 0.62, wsT = wsB - 0.6, cabRoof = 2.0, bP = wsT - 0.85;
  const white = new THREE.Color('#eeeeea');
  // Lower body to the belt, wheel arches, short bonnet.
  const s = new THREE.Shape();
  s.moveTo(xr + 0.12, yb);
  s.lineTo(-ra, yb); s.lineTo(-ra, r); s.absarc(0, r, ra, Math.PI, 0, true); s.lineTo(ra, yb);
  s.lineTo(c.wheelbase - ra, yb); s.lineTo(c.wheelbase - ra, r); s.absarc(c.wheelbase, r, ra, Math.PI, 0, true); s.lineTo(c.wheelbase + ra, yb);
  s.lineTo(xf - 0.15, yb); s.quadraticCurveTo(xf, yb, xf, yb + 0.2);
  s.lineTo(xf, 0.82); s.quadraticCurveTo(xf - 0.04, belt - 0.04, wsB, belt);
  s.lineTo(xr + 0.1, belt); s.quadraticCurveTo(xr, belt, xr, belt - 0.12);
  s.lineTo(xr, yb + 0.12); s.quadraticCurveTo(xr, yb, xr + 0.12, yb);
  const d1 = W - 0.12;
  const lower = new THREE.ExtrudeGeometry(s, { depth: d1, bevelEnabled: true, bevelThickness: 0.06, bevelSize: 0.05, bevelOffset: -0.05, bevelSegments: 3, curveSegments: 14 });
  lower.translate(0, 0, -d1 / 2); P(lower, white, 'paintSolid');
  // Habitation box: rear wall to the B-pillar at full height, sloping down to the cab roof.
  const h = new THREE.Shape();
  h.moveTo(xr, belt - 0.03); h.lineTo(bP, belt - 0.03); h.lineTo(bP, cabRoof);
  h.lineTo(wsT, cabRoof); h.quadraticCurveTo(wsT - 0.05, H - 0.15, wsT - 0.75, H);
  h.lineTo(xr + 0.12, H); h.quadraticCurveTo(xr, H, xr, H - 0.12); h.lineTo(xr, belt - 0.03);
  const hab = new THREE.ExtrudeGeometry(h, { depth: d1, bevelEnabled: true, bevelThickness: 0.06, bevelSize: 0.05, bevelOffset: -0.05, bevelSegments: 3, curveSegments: 10 });
  hab.translate(0, 0, -d1 / 2); P(hab, white, 'paintSolid');
  // Cab: windscreen and side windows as one glass prism; painted cab doors below.
  const g = new THREE.Shape();
  g.moveTo(bP, belt - 0.02); g.lineTo(wsB - 0.02, belt - 0.02); g.lineTo(wsT, cabRoof - 0.02); g.lineTo(bP, cabRoof - 0.02); g.lineTo(bP, belt - 0.02);
  const gl = new THREE.ExtrudeGeometry(g, { depth: W - 0.2, bevelEnabled: false });
  gl.translate(0, 0, -(W - 0.2) / 2); A(gl, 'glass');
  // Colour: the cab front and a side stripe carry the paint.
  P(box(0.04, belt - yb - 0.25, W - 0.3, xf + 0.005, (belt + yb) / 2 + 0.05, 0));
  for (const side of [-1, 1]) {
    const z = side * (W / 2 + 0.002);
    P(box(c.wheelbase + c.rearOverhang - 0.3, 0.12, 0.012, (xr + wsB) / 2 - 0.2, belt + 0.12, z));
    P(box(bP - xr - 0.2, 0.05, 0.012, (xr + bP) / 2, belt + 0.3, z));
    P(box(wsB - bP - 0.1, belt - yb - 0.2, 0.012, (wsB + bP) / 2 - 0.05, (belt + yb) / 2 + 0.05, z));
    // habitation windows and the side door
    A(box(0.95, 0.5, 0.012, xr + 0.95, 1.62, z + side * 0.004), 'gloss');
    A(box(0.7, 0.45, 0.012, xr + 2.45, 1.64, z + side * 0.004), 'gloss');
    if (side > 0) A(box(0.6, 1.62, 0.008, xr + 3.25, belt / 2 + 0.75, z + 0.006), 'trim');
    A(box(0.4, 0.4, 0.012, bP - 0.55, 2.2, z + side * 0.004), 'gloss');
    // big mirrors on arms
    A(box(0.08, 0.32, 0.18, wsB - 0.05, belt + 0.28, side * (W / 2 + 0.17)), 'trim');
    A(box(0.02, 0.28, 0.14, wsB - 0.1, belt + 0.28, side * (W / 2 + 0.17)), 'mirror', { sideMirror: side, mw: 0.14, mh: 0.28 });
    // skirt between the wheels
    A(box(c.wheelbase - 2 * ra - 0.1, 0.08, 0.02, c.wheelbase / 2, yb + 0.04, side * (W / 2 - 0.02)), 'trim');
    // tall tail lamps, headlights
    A(box(0.05, 0.42, 0.14, xr + 0.005, 0.86, side * (W / 2 - 0.12)), 'light', { color: new THREE.Color('#8f0d12'), lamp: side < 0 ? 'tailL' : 'tailR' });
    A(box(0.06, 0.14, 0.34, xf - 0.04, 0.86, side * (W / 2 - 0.3)), 'light', { color: new THREE.Color('#e9eef4') });
  }
  // rear window, bumpers, grille, plates, roof hatch
  A(box(0.012, 0.42, 0.95, xr - 0.004, 1.85, 0), 'gloss');
  A(box(0.12, 0.2, W - 0.06, xr + 0.03, yb + 0.1, 0), 'trim');
  A(box(0.12, 0.22, W - 0.1, xf - 0.03, yb + 0.12, 0), 'trim');
  A(box(0.03, 0.26, W * 0.5, xf + 0.005, 0.6, 0), 'gloss');
  A(box(0.02, 0.11, 0.52, xr - 0.01, 0.52, 0), 'plateBlank');
  A(box(0.02, 0.11, 0.52, xf + 0.012, yb + 0.32, 0), 'plateBlank');
  // seen through the cab glass: dashboard and seat backs
  A(box(0.5, 0.18, W - 0.3, wsB - 0.3, belt + 0.07, 0), 'interior', { color: new THREE.Color('#2a2b2e'), inside: true });
  for (const zc of [-0.45, 0.45]) A(box(0.12, 0.75, 0.5, bP + 0.2, belt + 0.25, zc), 'interior', { color: new THREE.Color('#2a2b2e'), inside: true });
  A(box(0.7, 0.1, 0.7, xr + 1.6, H + 0.05, 0), 'trim');
  A(box(0.45, 0.08, 0.45, xr + 3.0, H + 0.04, 0), 'trim');
}

// Merge many parked cars into one mesh per material.
// Parked cars are built from a cache: carParts is slow (lofted bodies, about 40 ms a car), too slow to
// repeat for every car on each switch between bays and kerbside.
// The cache holds each model's parts in the car's own frame, per variant (rims, interior, plate,
// roof; 6 per model, picked by the car's position) and per paint finish; the paint colour is
// applied per car as vertex colour.
const PARTS_CACHE = new Map(), PART_VARIANTS = 4;
function parkedParts(car, paint, v) {
  const vb = Math.min(PART_VARIANTS - 1, Math.floor(v * PART_VARIANTS));
  // The paint's finish only picks the material, so it is not part of the key; the paint parts are
  // kept under 'paint'. (The van's white habitation box is paint too: vans are keyed by colour.)
  const key = car.name + '|' + vb + (car.shape === 'van' ? '|' + paint.c : '');
  let byMat = PARTS_CACHE.get(key);
  if (byMat) return byMat;
  // per material, flat arrays: positions, normals, uvs (textured materials), and per vertex
  // either a fixed colour or the paint flag (alpha 1 = take the car's paint)
  const hex = new THREE.Color(paint.c).getHex(), lists = {};
  for (const p of carParts(car, paint, (vb + 0.5) / PART_VARIANTS)) {
    const gg = p.geom.index ? p.geom.toNonIndexed() : p.geom;
    if (p.wheel) gg.translate(p.wx, p.wy, p.wz);
    const isPaint = car.shape !== 'van' && p.mat.startsWith('paint') && !!p.color && p.color.getHex() === hex;
    const mk = isPaint ? 'paint' : p.mat;
    (lists[mk] = lists[mk] || []).push({ gg, color: p.color, isPaint });
  }
  byMat = {};
  for (const [mat, list] of Object.entries(lists)) {
    const M = MAT[mat === 'paint' ? 'paintSolid' : mat];
    const n = list.reduce((a, q) => a + q.gg.attributes.position.count, 0), tex = !!M.map, vc = !!M.vertexColors;
    const o = { n, pos: new Float32Array(3 * n), nrm: new Float32Array(3 * n), uv: tex ? new Float32Array(2 * n) : null, col: vc ? new Float32Array(4 * n) : null };
    let i = 0;
    for (const { gg, color, isPaint } of list) {
      const c = gg.attributes.position.count, A = gg.attributes;
      o.pos.set(A.position.array, 3 * i); o.nrm.set(A.normal.array, 3 * i);
      if (tex) o.uv.set(A.uv ? A.uv.array : new Float32Array(2 * c), 2 * i);
      if (vc) { const cc = color || new THREE.Color(1, 1, 1); for (let k = i; k < i + c; k++) o.col.set([cc.r, cc.g, cc.b, isPaint ? 1 : 0], 4 * k); }
      i += c; gg.dispose();
    }
    byMat[mat] = o;
  }
  PARTS_CACHE.set(key, byMat);
  return byMat;
}
// Contact shadows: where a car stands, the ground sees less of the sky (ambient occlusion), the
// darkest under the body and right at the tyres; the sun's shadow alone left the cars looking
// as if they floated. Two patches per car in its frame (origin at the rear-axle centre on the
// ground), or placed in the scene at `pose`; a list of poses and cars gives two meshes in all.
// Pictures only: the sensor frames are rendered without them (withSensorScene), so the
// perception sees the scene without them.
function contactMeshes(list) {
  const body = [], spots = [], y = 0.007;
  const quad = (w, d, x, z, pose) => {
    const g = new THREE.PlaneGeometry(w, d).rotateX(-Math.PI / 2).translate(x, y, z);
    return pose ? g.rotateY(pose.th).translate(pose.x, 0, -pose.y) : g;
  };
  for (const { car, pose } of list) {
    body.push(quad(car.length + 2 * CONTACT.pad, car.width + 2 * CONTACT.pad, car.c0, 0, pose));
    for (const x of [0, car.wheelbase]) for (const s of [-1, 1]) spots.push(quad(0.8, 0.55, x, s * car.track / 2, pose));
  }
  const g = new THREE.Group();
  for (const [geos, mat] of [[body, MAT.contact], [spots, MAT.contactSpot]]) {
    if (!geos.length) continue;
    const m = new THREE.Mesh(mergeGeometries(geos, false), mat);
    for (const q of geos) q.dispose();
    m.renderOrder = 1; m.userData.keep = true; g.add(m);
  }
  return g;
}
function buildParkedMeshes(parked) {
  const m = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0), one = new THREE.Vector3(1, 1, 1);
  const cars = parked.map(pc => ({ pc, parts: parkedParts(pc.car, pc.color, ((Math.sin(pc.pose.x * 12.9898 + pc.pose.y * 78.233) * 43758.5453) % 1 + 1) % 1) }));
  const matOf = (k, pc) => k === 'paint' ? (pc.color.metal > 0.3 ? 'paintMetal' : 'paintSolid') : k;
  const total = {};
  for (const c of cars) for (const [k, o] of Object.entries(c.parts)) { const mk = matOf(k, c.pc); total[mk] = (total[mk] || 0) + o.n; }
  const out = {};
  for (const [k, n] of Object.entries(total)) out[k] = { i: 0, pos: new Float32Array(3 * n), nrm: new Float32Array(3 * n), uv: MAT[k].map ? new Float32Array(2 * n) : null, col: MAT[k].vertexColors ? new Float32Array(3 * n) : null };
  for (const { pc, parts } of cars) {
    m.compose(v3(pc.pose.x, pc.pose.y), q.setFromAxisAngle(up, pc.pose.th), one);
    const e = m.elements, paintCol = new THREE.Color(pc.color.c);
    for (const [k, o] of Object.entries(parts)) {
      const d = out[matOf(k, pc)], P = o.pos, N = o.nrm, DP = d.pos, DN = d.nrm, b = d.i;
      for (let j = 0; j < o.n; j++) {
        const x = P[3 * j], y = P[3 * j + 1], z = P[3 * j + 2], t = 3 * (b + j);
        DP[t] = e[0] * x + e[4] * y + e[8] * z + e[12]; DP[t + 1] = e[1] * x + e[5] * y + e[9] * z + e[13]; DP[t + 2] = e[2] * x + e[6] * y + e[10] * z + e[14];
        const nx = N[3 * j], ny = N[3 * j + 1], nz = N[3 * j + 2];
        DN[t] = e[0] * nx + e[4] * ny + e[8] * nz; DN[t + 1] = e[1] * nx + e[5] * ny + e[9] * nz; DN[t + 2] = e[2] * nx + e[6] * ny + e[10] * nz;
      }
      if (d.uv) d.uv.set(o.uv, 2 * b);
      if (d.col) for (let j = 0; j < o.n; j++) {
        const s = 4 * j, t = 3 * (b + j);
        if (o.col[s + 3]) { d.col[t] = paintCol.r; d.col[t + 1] = paintCol.g; d.col[t + 2] = paintCol.b; }
        else { d.col[t] = o.col[s]; d.col[t + 1] = o.col[s + 1]; d.col[t + 2] = o.col[s + 2]; }
      }
      d.i += o.n;
    }
  }
  const group = new THREE.Group();
  for (const [k, d] of Object.entries(out)) {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(d.pos, 3)); g.setAttribute('normal', new THREE.BufferAttribute(d.nrm, 3));
    if (d.uv) g.setAttribute('uv', new THREE.BufferAttribute(d.uv, 2));
    if (d.col) g.setAttribute('color', new THREE.BufferAttribute(d.col, 3));
    g.computeBoundingSphere();
    const mesh = new THREE.Mesh(g, MAT[k]);
    mesh.castShadow = true; mesh.receiveShadow = true;
    group.add(mesh);
  }
  return group;
}

// Merge the meshes under `root` that share a material (and attributes, shadow flags and
// userData.cab) into one mesh each, in root's frame. Meshes under a group in `skip`, and meshes
// marked userData.keep, stay as they are. Each mesh is a draw call, and draw calls, not
// triangles, are what make the ego car expensive.
function mergeStatic(root, skip) {
  root.updateMatrixWorld(true);
  const inv = new THREE.Matrix4().copy(root.matrixWorld).invert(), groups = new Map();
  const skipped = o => { for (let q = o.parent; q && q !== root; q = q.parent) if (skip && skip.includes(q)) return true; return false; };
  root.traverse(o => {
    if (!o.isMesh || o.userData.keep || skipped(o) || Array.isArray(o.material) || !o.visible) return;
    const g = o.geometry, key = [o.material.uuid, Object.keys(g.attributes).sort().join(','), g.index ? 1 : 0, o.castShadow, o.receiveShadow, o.renderOrder, !!o.userData.cab].join('|');
    (groups.get(key) || groups.set(key, []).get(key)).push(o);
  });
  for (const list of groups.values()) {
    if (list.length < 2) continue;
    const geos = list.map(o => o.geometry.clone().applyMatrix4(new THREE.Matrix4().multiplyMatrices(inv, o.matrixWorld)));
    const merged = mergeGeometries(geos, false);
    if (!merged) continue;
    for (const g of geos) g.dispose();
    const m0 = list[0], mesh = new THREE.Mesh(merged, m0.material);
    mesh.castShadow = m0.castShadow; mesh.receiveShadow = m0.receiveShadow; mesh.renderOrder = m0.renderOrder; mesh.userData.cab = m0.userData.cab;
    for (const o of list) { o.parent.remove(o); o.geometry.dispose(); }
    root.add(mesh);
  }
}

// A side mirror's outline in the car's (z, y), centred at (z0, y0) on side `side`: about 22 x 14 cm
// grown by `grow`, the inner edge lower than the outer, the corners rounded by r. 'shape': a flat
// face facing back at x (its uv the outline's box, left and right swapped: a mirror image);
// 'shell': the housing, a rounded shell from x forward.
function mirrorOutline(z0, y0, side, grow, r, kind, x) {
  const w = 0.22 + 2 * grow, zi = z0 - side * w / 2, zo = z0 + side * w / 2, yb = y0 - 0.065 - grow;
  const P = [[zi, yb], [zo, yb + 0.005], [zo, y0 + 0.075 + grow], [zi, y0 + 0.04 + grow]];
  const sh = new THREE.Shape();
  P.forEach((c, i) => {
    const a = P[(i + 3) % 4], b = P[(i + 1) % 4];
    const u = (q, s) => { const dx = q[0] - c[0], dy = q[1] - c[1], l = Math.hypot(dx, dy); return [c[0] + dx / l * s, c[1] + dy / l * s]; };
    const p0 = u(a, r), p1 = u(b, r);
    if (i === 0) sh.moveTo(p0[0], p0[1]); else sh.lineTo(p0[0], p0[1]);
    sh.quadraticCurveTo(c[0], c[1], p1[0], p1[1]);
  });
  sh.closePath();
  if (kind === 'shape') {
    const g = new THREE.ShapeGeometry(sh, 10);
    g.computeBoundingBox();
    const bb = g.boundingBox, pos = g.attributes.position, uv = g.attributes.uv;
    for (let i = 0; i < pos.count; i++) uv.setXY(i, 1 - (pos.getX(i) - bb.min.x) / (bb.max.x - bb.min.x), (pos.getY(i) - bb.min.y) / (bb.max.y - bb.min.y));
    return g.rotateY(-Math.PI / 2).translate(x, 0, 0);          // shape x -> car z, facing back (-x)
  }
  const depth = 0.07, bt = 0.035;
  const g = new THREE.ExtrudeGeometry(sh, { depth, bevelEnabled: true, bevelThickness: bt, bevelSize: 0.012, bevelSegments: 4, curveSegments: 10 });
  return g.rotateY(-Math.PI / 2).translate(x + depth + bt, 0, 0);   // from x forward
}
// The ego car: separate meshes, steerable and rolling wheels, working lamps.
function buildEgo(c, paint) {
  const root = new THREE.Group();
  const bodyG = new THREE.Group(); root.add(bodyG);
  const wheels = {};
  const lamps = {};
  const own = {};
  const glass = [];
  // The driver's-seat demo has a full cabin: the simple interior and the dark deck under the
  // glass are left out. Daytime lights are on; the reverse lamps light when reversing.
  const hasCabin = DEMO && !EXPLORE;
  const revMat = new THREE.MeshPhysicalMaterial({ color: 0xd9dcdf, emissive: 0x000000, roughness: 0.1, clearcoat: 1 });
  const drlMat = new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0xeef4ff, emissiveIntensity: 1.1, roughness: 0.3 });
  const sideMirrors = [];
  for (const p of carParts(c, paint, ((c.name.length * 0.137 + paint.c.charCodeAt(2) * 0.071) % 1))) {
    if (p.inside && hasCabin) continue;
    // From the driver's seat the side mirrors are working mirrors: the glass is a live picture
    // (renderMirror), as the rear-view mirror's
    if (p.sideMirror && hasCabin && MIRROR) {
      p.geom.computeBoundingBox();
      const at = p.geom.boundingBox.getCenter(new THREE.Vector3()), geo = p.geom.clone().translate(-at.x, -at.y, -at.z);   // (its uv: mirror image, mirrorOutline)
      const rt = makeRT(), spec = MIRROR_SPEC[p.sideMirror > 0 ? 'right' : 'left'];
      const face = new THREE.Mesh(geo, curvedMirrorMat(rt, spec, p.mw / 2));
      face.position.copy(at).add(new THREE.Vector3(-0.0005, 0, 0)); face.userData.keep = true; root.add(face);
      sideMirrors.push({ face, rt, w: p.mw, h: p.mh, side: p.sideMirror, at: 0, spec });
      continue;
    }
    let mat = p.rev ? revMat : p.drl ? drlMat : MAT[p.mat];
    if (mat.vertexColors) {
      const key = p.mat + (p.lamp ? p.lamp : '') + (p.color ? p.color.getHexString() : '') + (p.noClip ? 'nc' : '');
      if (!own[key]) { own[key] = mat.clone(); own[key].vertexColors = false; if (p.color) own[key].color.copy(p.color); own[key].userData.paint = p.mat.startsWith('paint') && !p.noClip; }
      mat = own[key];
    }
    const mesh = new THREE.Mesh(p.geom, mat);
    mesh.castShadow = true; mesh.receiveShadow = true;
    if (p.mat === 'glass' || p.cab) mesh.userData.cab = true;
    if (p.lamp) { lamps[p.lamp] = mesh; mesh.userData.keep = true; }
    if (p.wheel) {
      if (!wheels[p.wheel]) {
        const pivot = new THREE.Group(); pivot.position.set(p.wx, p.wy, p.wz);
        const spin = new THREE.Group(); pivot.add(spin);
        root.add(pivot); wheels[p.wheel] = { pivot, spin };
      }
      wheels[p.wheel].spin.add(mesh);
    } else bodyG.add(mesh);
  }
  // The van's reverse lamps (the cars carry theirs in the tail lamps), and the camera module.
  if (c.shape === 'van') for (const side of [-1, 1]) {
    const rv = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.12), revMat);
    rv.position.set(-c.rearOverhang - 0.01, 0.62, side * (c.width / 2 - 0.12));
    bodyG.add(rv);
  }
  const camMod = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.08), MAT.trim);
  camMod.position.set(-c.rearOverhang - 0.02, c.camHeight + 0.03, 0);
  bodyG.add(camMod);
  const cabin = DEMO && !EXPLORE ? buildCabin(c) : null;
  if (cabin) root.add(cabin.group);
  const contact = contactMeshes([{ car: c }]);
  root.add(contact);
  // fewer draw calls: the body, each wheel and the cabin merged per material (the steering wheel
  // turns, so it is merged on its own)
  mergeStatic(bodyG);
  for (const w of Object.values(wheels)) mergeStatic(w.spin);
  if (cabin) { mergeStatic(cabin.group, [cabin.spin]); mergeStatic(cabin.spin); }
  bodyG.traverse(o => { if (o.isMesh && o.userData.cab) glass.push(o); });
  // Seen from inside, the body (a solid) shows its top surface at the belt line over the
  // cabin floor, seats and console: the driver's view cuts the cabin box out of the paint
  // (five planes, clipped where all agree; switched off for every other view, setCabinClip).
  let clip = null;
  if (cabin) {
    clip = { box: cabin.clipBox, planes: [0, 1, 2, 3, 4].map(() => new THREE.Plane()) };
    for (const m of Object.values(own)) if (m.userData.paint) { m.clippingPlanes = clip.planes; m.clipIntersection = true; }
  }
  return { root, wheels, lamps, revMat, glass, cabin, clip, contact, sideMirrors };
}

// The cabin as seen from the driver's seat (demo only): floor, door panels, dashboard with a
// trim strip, centre console, both front seats, headliner, mirror, a steering wheel that
// turns with the wheel angle, and the centre display the parking screen is drawn on, low on
// the dashboard in front of the console, as in a Tesla, only larger. The body is a solid
// whose faces point outward, so from inside it is invisible: the cabin brings its own walls.
// The glass and roof are hidden in the driver's view. Same frame as carParts (+X forward,
// +Y up, +Z right; driver on the left). The view sits a little behind the driver's head
// and toward the middle of the car, wide enough for the wheel, the display and the passenger
// window; nothing below the display is in the picture.
// Cabin surfaces (made once): leather grain and fabric as bump maps, a light ash veneer for the
// trim strip, quilted seat inserts with perforation, a stitch line.
let CAB_TEX = null;
function cabTex() {
  if (CAB_TEX) return CAB_TEX;
  const rr = PC.mulberry32(9), data = t => { t.colorSpace = THREE.NoColorSpace; return t; };
  const grain = data(canvasTex(256, (g, n) => { const a = valueNoise(n, 5, rr), b = valueNoise(n, 18, rr);
    pixelFill(g, n, (x, y) => { const v = 128 + 80 * (a(x, y) - 0.5) + 40 * (b(x, y) - 0.5); return [v, v, v]; }); }));
  const fabric = data(canvasTex(128, (g, n) => pixelFill(g, n, (x, y) => { const v = 128 + ((x + y) % 4 < 2 ? 18 : -18) + (rr() - 0.5) * 50; return [v, v, v]; })));
  const wood = canvasTex(512, (g, n) => {
    const w = valueNoise(n, 64, rr);
    pixelFill(g, n, (x, y) => { const k = Math.sin((y + 22 * w(x, y)) * 0.55) * 0.5 + 0.5, v = (rr() - 0.5) * 8;
      return [196 - 26 * k + v, 180 - 26 * k + v, 152 - 22 * k + v]; });
  });
  const quilt = canvasTex(256, (g, n) => {
    pixelFill(g, n, () => { const v = 236 + (rr() - 0.5) * 10; return [v, v - 2, v - 6]; });
    for (let y = 0; y < n; y += n / 4) {
      const gr = g.createLinearGradient(0, y - 6, 0, y + 6); gr.addColorStop(0, 'rgba(0,0,0,0)'); gr.addColorStop(0.5, 'rgba(60,50,40,.28)'); gr.addColorStop(1, 'rgba(0,0,0,0)');
      g.fillStyle = gr; g.fillRect(0, y - 6, n, 12);
      g.fillStyle = 'rgba(255,255,255,.55)'; for (let x = 0; x < n; x += 8) g.fillRect(x, y + 5, 4, 1.5);
    }
    g.fillStyle = 'rgba(80,70,60,.28)';
    for (let y = 10; y < n; y += 9) for (let x = (y % 18) / 2; x < n; x += 9) { if (y % (n / 4) < 9) continue; g.fillRect(x, y, 2, 2); }
  });
  quilt.repeat.set(1, 0.6);
  return CAB_TEX = { grain, fabric, wood, quilt };
}

function buildCabin(c) {
  const g = new THREE.Group(), T = cabTex();
  // Tesla-like: a grey dashboard and console (the display's black surround stands out on it),
  // light seats and headliner, a pale trim strip.
  // Matte, with little sky reflection (the cabin is in the roof's shade).
  const mk = (color, rough, metal, env, extra) => new THREE.MeshStandardMaterial(Object.assign({ color, roughness: rough, metalness: metal || 0, envMapIntensity: env === undefined ? 0.35 : env }, extra || {}));
  const bump = (map, sc) => ({ bumpMap: map, bumpScale: sc });
  const dark = mk(0x151618, 0.9, 0, 0.12, bump(T.fabric, 0.5)), mid = mk(0x222427, 0.72, 0, 0.2, bump(T.grain, 0.9)), soft = mk(0x1d1e21, 0.8, 0, 0.15, bump(T.grain, 0.9));
  const leather = mk(0x1d1e20, 0.5, 0, 0.35, bump(T.grain, 1.2));
  const seatM = mk(0x5a5856, 0.55, 0, 0.4, bump(T.grain, 0.9)), insertM = mk(0xffffff, 0.7, 0, 0.45, { map: T.quilt }), trimM = mk(0xffffff, 0.42, 0, 0.6, { map: T.wood });
  const headM = mk(0x4b4945, 0.98, 0, 0.25, bump(T.fabric, 0.6)), glossM = mk(0x0b0c0e, 0.3, 0.2, 0.3);
  const dashM = mk(0x6e7075, 0.72, 0, 0.2, bump(T.grain, 0.9)), dashTopM = mk(0x64666b, 0.8, 0, 0.15, bump(T.grain, 0.9));
  const lowM = mk(0x55575b, 0.9, 0, 0.12, bump(T.fabric, 0.5)), bezelM = mk(0x0c0d0f, 0.6, 0, 0.2);
  const doorM = mk(0xdcd7ce, 0.66, 0, 0.5, bump(T.grain, 0.6)), satinM = mk(0x8d939a, 0.35, 1, 0.6);
  const van = c.shape === 'van', H = c.height, W = c.width, xf = c.wheelbase + c.frontOverhang;
  const belt = van ? 1.12 : H * (c.shape === 'suv' ? 0.6 : 0.655);
  const wsX = van ? xf - 0.62 : c.wheelbase - (c.shape === 'sedan' ? 0.12 : 0.25);
  const wsTopX = van ? wsX - 0.6 : c.wheelbase - (c.shape === 'sedan' ? 0.95 : 1.02);
  const roofY = van ? 2.0 : H;
  const eye = new THREE.Vector3(wsX - (van ? 1.05 : 1.12), belt + (van ? 0.5 : 0.31), -(W / 2 - 0.52));
  const inW = W - 0.16, floorY = van ? 0.55 : 0.3, back = eye.x - 1.5;
  const sized = (geo, lx, ly, lz) => { setUVRepeat(geo, Math.max(lx, lz) * 4, Math.max(ly, lz) * 4); return geo; };
  const box = (lx, ly, lz, x, y, z, m, parent) => { const o = new THREE.Mesh(sized(new THREE.BoxGeometry(lx, ly, lz), lx, ly, lz), m); o.position.set(x, y, z); o.receiveShadow = true; (parent || g).add(o); return o; };
  const rbox = (lx, ly, lz, r, x, y, z, m, parent) => { const o = new THREE.Mesh(sized(new RoundedBoxGeometry(lx, ly, lz, 3, r), lx, ly, lz), m); o.position.set(x, y, z); o.receiveShadow = true; (parent || g).add(o); return o; };
  const beam = (a, b, t, m) => {
    const d = b.clone().sub(a), o = new THREE.Mesh(new THREE.CapsuleGeometry(t / 2, Math.max(0.01, d.length() - t), 4, 14), m);
    o.position.copy(a).addScaledVector(d, 0.5); o.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize()); g.add(o);
  };
  const dashBack = eye.x + 0.7, dashTop = belt + 0.07;
  // Floor, then the doors: a front and a rear door with the
  // shut line between them, the B pillar above it with the seat belt hanging down it. Each door:
  // the light upper panel under the window, an armrest with a pull cup, the window switches on
  // the armrest's front end (four on the driver's door, one elsewhere), the inside handle in a
  // chrome-rimmed bowl above the armrest's front end, a lock button, a map pocket and a speaker.
  box(wsX - back, 0.03, inW, (wsX + back) / 2, floorY, 0, dark);
  const xB = eye.x - 0.42, drvSide = Math.sign(eye.z) || -1;
  const switchM = mk(0x3a3c40, 0.45, 0, 0.3), spkM = mk(0x101113, 0.9, 0, 0.1, bump(T.fabric, 1.5)), pocketM = mk(0x0b0c0d, 0.4, 0, 0.2);
  // a pill-shaped plate (rounded ends) facing the cabin, d thick, standing at z
  const pillAt = (L, h, d, m, x, y, z) => {
    const sh = new THREE.Shape(), r = h / 2, a = L / 2 - r;
    sh.moveTo(-a, -r); sh.lineTo(a, -r); sh.absarc(a, 0, r, -Math.PI / 2, Math.PI / 2); sh.lineTo(-a, r); sh.absarc(-a, 0, r, Math.PI / 2, Math.PI * 1.5);
    const o = new THREE.Mesh(new THREE.ExtrudeGeometry(sh, { depth: d, bevelEnabled: false, curveSegments: 10 }).translate(0, 0, -d / 2), m);
    o.position.set(x, y, z); g.add(o); return o;
  };
  for (const side of [-1, 1]) {
    const z = side * (inW / 2 - 0.03), zf = d => z - side * (0.03 + d / 2);      // standing d proud of the door face
    box(wsX - back, belt - 0.12 - floorY, 0.06, (wsX + back) / 2, (belt - 0.12 + floorY) / 2, z, mid);
    box(wsX - back, 0.15, 0.06, (wsX + back) / 2, belt - 0.045, z, doorM);
    box(wsX - back - 0.3, 0.03, 0.08, (wsX + back) / 2 - 0.1, belt + 0.035, z - side * 0.01, trimM);
    box(0.008, belt + 0.03 - floorY, 0.004, xB, (belt + 0.03 + floorY) / 2, zf(0.004), glossM);          // shut line
    box(0.11, roofY - 0.05 - belt, 0.07, xB - 0.05, (roofY - 0.05 + belt) / 2, z - side * 0.02, headM);  // B pillar
    const beltTop = roofY - 0.16, beltLow = belt - 0.05;
    box(0.046, beltTop - beltLow, 0.005, xB - 0.03, (beltTop + beltLow) / 2, z - side * 0.058, mk(0x2b2d31, 0.8, 0, 0.15, bump(T.fabric, 0.8)));
    rbox(0.05, 0.07, 0.012, 0.006, xB - 0.03, beltLow - 0.02, z - side * 0.062, satinM);                 // the belt's tongue
    for (const [front, ax, aL] of [[true, eye.x - 0.1, 0.5], [false, xB - 0.42, 0.4]]) {
      rbox(aL, 0.06, 0.12, 0.025, ax, belt - 0.2, z - side * 0.07, soft);                                // armrest
      rbox(0.13, 0.03, 0.05, 0.012, ax - 0.06, belt - 0.172, z - side * 0.09, glossM);                  // pull cup
      const px = ax + aL / 2 - 0.09, n = front && side === drvSide ? 4 : 1;
      rbox(n > 1 ? 0.15 : 0.07, 0.014, 0.07, 0.006, px, belt - 0.163, z - side * 0.08, glossM);         // switch plate
      for (let i = 0; i < n; i++) {
        const sx = px + (n > 1 ? (i % 2 ? 0.035 : -0.035) : 0), sz = z - side * (0.08 + (n > 1 ? (i < 2 ? -0.016 : 0.016) : 0));
        const sw = rbox(0.03, 0.014, 0.022, 0.005, sx, belt - 0.152, sz, switchM); sw.rotation.z = -0.25;
      }
      // the inside handle, as in most current cars: a satin lever lying in a dark, chrome-rimmed
      // bowl just above the armrest's front end, over the window switches, where the hand rests
      const hx = ax + aL / 2 - 0.03, hy = belt - 0.128;
      pillAt(0.165, 0.062, 0.004, satinM, hx, hy, zf(0.004));
      pillAt(0.15, 0.048, 0.004, pocketM, hx, hy, zf(0.007));
      const lev = rbox(0.12, 0.02, 0.016, 0.007, hx + 0.005, hy + 0.008, zf(0.014), satinM);
      lev.rotation.y = -side * 0.12;                                                                  // its rear end lifts off the bowl
      // a lock button just behind the bowl
      const lock = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.01, 0.008, 18).rotateX(Math.PI / 2), switchM);
      lock.position.set(hx - 0.105, hy, zf(0.006)); g.add(lock);
      // map pocket (its lip) and speaker
      rbox(front ? 0.42 : 0.3, 0.1, 0.025, 0.012, front ? eye.x - 0.02 : xB - 0.55, floorY + 0.19, zf(0.06), soft);
      const spk = new THREE.Mesh(new THREE.CircleGeometry(front ? 0.08 : 0.06, 28), spkM);
      spk.position.set(front ? eye.x + 0.4 : xB - 0.2, floorY + (front ? 0.2 : 0.22), z - side * 0.031); spk.rotation.y = side > 0 ? Math.PI : 0; g.add(spk);
    }
  }
  // glass roof (Model 3 style): a frame along the header and the sides, tinted glass between
  const roofIn = roofY - 0.05;
  box(0.1, 0.03, inW, wsTopX - 0.04, roofIn, 0, headM);
  box(0.12, 0.03, inW, eye.x - 0.55, roofIn, 0, headM);
  for (const side of [-1, 1]) box(wsTopX - back, 0.03, 0.12, (wsTopX + back) / 2, roofIn, side * (inW / 2 - 0.06), headM);
  const roofGlass = new THREE.Mesh(new THREE.PlaneGeometry(wsTopX - back, inW).rotateX(Math.PI / 2),
    new THREE.MeshBasicMaterial({ color: 0x05080c, transparent: true, opacity: 0.62, depthWrite: false, side: THREE.DoubleSide, forceSinglePass: true }));
  roofGlass.position.set((wsTopX + back) / 2, roofIn + 0.01, 0); g.add(roofGlass);
  // dashboard: upper body, a light trim strip across, the lower part set back for the knees
  box(wsX - dashBack, dashTop - (dashTop - 0.2), inW, (wsX + dashBack) / 2, dashTop - 0.1, 0, dashM);
  const lip = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, inW, 16).rotateX(Math.PI / 2), dashM);
  lip.position.set(dashBack, dashTop - 0.045, 0); g.add(lip);
  box(wsX - dashBack, 0.012, inW - 0.02, (wsX + dashBack) / 2, dashTop + 0.004, 0, dashTopM);
  box(0.02, 0.035, inW - 0.04, dashBack - 0.012, dashTop - 0.13, 0, trimM);
  box(0.012, 0.016, inW - 0.12, dashBack - 0.004, dashTop - 0.158, 0, glossM);                     // the air vent, one slot across
  box(0.003, 0.002, inW - 0.06, dashBack - 0.049, dashTop - 0.03, 0, mk(0x8d877c, 0.8));           // stitched seam along the lip
  box(wsX - dashBack - 0.15, dashTop - 0.2 - floorY, inW, (wsX + dashBack + 0.15) / 2, (dashTop - 0.2 + floorY) / 2, 0, lowM);
  // centre console between the seats, running into the dashboard
  const conTop = eye.y - 0.6;
  box(dashBack + 0.15 - (eye.x - 0.55), conTop - floorY, 0.26, (dashBack + 0.15 + eye.x - 0.55) / 2, (conTop + floorY) / 2, 0.02, lowM);
  box(0.55, 0.012, 0.22, eye.x + 0.1, conTop + 0.006, 0.02, glossM);
  for (const cx of [eye.x - 0.02, eye.x + 0.075]) {                                                 // cupholders
    const cup = new THREE.Mesh(new THREE.CircleGeometry(0.037, 24).rotateX(-Math.PI / 2), mk(0x050506, 0.7, 0, 0.05)); cup.position.set(cx, conTop + 0.0135, 0.02); g.add(cup);
    const rim = new THREE.Mesh(new THREE.TorusGeometry(0.037, 0.004, 6, 24).rotateX(Math.PI / 2), satinM); rim.position.set(cx, conTop + 0.013, 0.02); g.add(rim);
  }
  rbox(0.34, 0.09, 0.25, 0.035, eye.x - 0.36, conTop + 0.06, 0.02, soft);                            // armrest lid between the seats
  // Front seats (both empty). Each piece is an outline seen from the front, corners [u, v, r]
  // (u sideways, v up), extruded forward with a soft bevel: x forward from the back face at 0,
  // y up, z sideways. uv = [scale u, scale v, offset u, offset v] for the texture.
  const outline = pts => {
    const s = new THREE.Shape(), n = pts.length, P = pts.map(p => new THREE.Vector2(p[0], p[1]));
    for (let i = 0; i < n; i++) {
      const c = P[i], r = pts[i][2];
      const a = P[(i + n - 1) % n].clone().sub(c).setLength(r).add(c), b = P[(i + 1) % n].clone().sub(c).setLength(r).add(c);
      if (i) s.lineTo(a.x, a.y); else s.moveTo(a.x, a.y);
      s.quadraticCurveTo(c.x, c.y, b.x, b.y);
    }
    s.closePath(); return s;
  };
  const pad = (pts, depth, bev, m, parent, x, y, uv) => {
    const geo = new THREE.ExtrudeGeometry(outline(pts), { depth, bevelEnabled: true, bevelThickness: bev, bevelSize: bev, bevelSegments: 4, curveSegments: 6 });
    geo.translate(0, 0, bev).rotateY(Math.PI / 2);
    const t = uv || [4, 4, 0, 0], a = geo.attributes.uv;
    for (let i = 0; i < a.count; i++) a.setXY(i, (a.getX(i) + t[2]) * t[0], (a.getY(i) + t[3]) * t[1]);
    const o = new THREE.Mesh(geo, m); o.position.set(x, y, 0); o.receiveShadow = true; parent.add(o); return o;
  };
  // the cushion with raised sides, the backrest with shoulders, side bolsters that run out into
  // the shoulders, a quilted centre panel, a headrest on two posts
  const seat = zc => {
    const hip = new THREE.Vector2(eye.x - 0.06, eye.y - 0.69), rec = 20 * DEG;
    const cu = new THREE.Group(); cu.position.set(hip.x - 0.06, hip.y - 0.12, zc); cu.rotation.z = 6 * DEG; g.add(cu);
    pad([[-0.22, 0.03, 0.02], [0.22, 0.03, 0.02], [0.22, 0.1, 0.03], [0.17, 0.12, 0.04], [0.12, 0.085, 0.03],
      [-0.12, 0.085, 0.03], [-0.17, 0.12, 0.04], [-0.22, 0.1, 0.03]], 0.4, 0.03, seatM, cu, 0, 0);
    box(0.4, hip.y - 0.11 - floorY, 0.4, hip.x + 0.12, (hip.y - 0.11 + floorY) / 2, zc, dark);
    const bk = new THREE.Group(); bk.position.set(hip.x - 0.05, hip.y, zc); bk.rotation.z = rec; g.add(bk);
    pad([[-0.22, 0.03, 0.03], [0.22, 0.03, 0.03], [0.22, 0.4, 0.12], [0.18, 0.61, 0.08], [-0.18, 0.61, 0.08], [-0.22, 0.4, 0.12]], 0.07, 0.03, seatM, bk, -0.105, 0);
    for (const s of [-1, 1]) {
      const b = pad([[0.15 * s, 0.06, 0.02], [0.22 * s, 0.06, 0.02], [0.22 * s, 0.37, 0.06], [0.175 * s, 0.5, 0.04], [0.15 * s, 0.43, 0.03]], 0.03, 0.025, seatM, bk, -0.01, 0.0);
      b.rotation.z = 6 * DEG;
    }
    pad([[-0.12, 0.07, 0.03], [0.12, 0.07, 0.03], [0.12, 0.55, 0.05], [-0.12, 0.55, 0.05]], 0.004, 0.008, insertM, bk, 0.015, 0, [1 / 0.26, 1 / 0.5, 0.13, -0.06]);
    for (const s of [-1, 1]) box(0.016, 0.12, 0.016, -0.04, 0.68, s * 0.07, glossM, bk);
    pad([[-0.11, 0.03, 0.07], [0.11, 0.03, 0.07], [0.125, 0.17, 0.08], [-0.125, 0.17, 0.08]], 0.04, 0.03, seatM, bk, -0.09, 0.72);
  };
  seat(eye.z); seat(-eye.z);
  // the rear bench, seen in the mirror: cushion, backrest with two quilted panels, three headrests
  {
    const hw = inW / 2 - 0.1, rx = eye.x - 1.0, ry = eye.y - 0.69;
    const cu = new THREE.Group(); cu.position.set(rx - 0.06, ry - 0.12, 0); cu.rotation.z = 8 * DEG; g.add(cu);
    pad([[-hw, 0.03, 0.03], [hw, 0.03, 0.03], [hw, 0.11, 0.05], [-hw, 0.11, 0.05]], 0.42, 0.03, seatM, cu, 0, 0);
    box(0.42, ry - 0.11 - floorY, 2 * hw, rx + 0.14, (ry - 0.11 + floorY) / 2, 0, dark);
    const bk = new THREE.Group(); bk.position.set(rx - 0.06, ry, 0); bk.rotation.z = 24 * DEG; g.add(bk);
    pad([[-hw, 0.03, 0.04], [hw, 0.03, 0.04], [hw, 0.55, 0.1], [-hw, 0.55, 0.1]], 0.09, 0.03, seatM, bk, -0.13, 0);
    for (const c of [-0.6 * hw, 0.6 * hw]) pad([[c - 0.16, 0.08, 0.03], [c + 0.16, 0.08, 0.03], [c + 0.16, 0.49, 0.04], [c - 0.16, 0.49, 0.04]], 0.004, 0.008, insertM, bk, -0.002, 0, [1 / 0.34, 1 / 0.45, 0.17 - c, -0.06]);
    for (const c of [-0.6 * hw, 0, 0.6 * hw]) pad([[c - 0.1, 0.03, 0.06], [c + 0.1, 0.03, 0.06], [c + 0.11, 0.14, 0.07], [c - 0.11, 0.14, 0.07]], 0.035, 0.025, seatM, bk, -0.11, 0.6);
  }
  for (const side of [-1, 1]) beam(new THREE.Vector3(wsX, belt + 0.04, side * (W / 2 - 0.08)), new THREE.Vector3(wsTopX, roofY - 0.03, side * (W / 2 - 0.14)), 0.095, headM);
  rbox(0.08, 0.035, inW, 0.015, wsTopX - 0.03, roofY - 0.03, 0, headM);                             // windscreen header
  for (const side of [-1, 1]) rbox(0.2, 0.022, 0.36, 0.01, wsTopX - 0.15, roofIn - 0.026, side * (inW / 2 - 0.25), headM);   // sun visors, up
  // Steering wheel, its face turned to the eye. Positive wheel angle = left = anticlockwise.
  const wc = new THREE.Vector3(eye.x + 0.56, eye.y - 0.28, eye.z + 0.02);
  const outer = new THREE.Group(); outer.position.copy(wc); outer.rotation.z = -Math.atan2(eye.y - wc.y, wc.x - eye.x);
  const inner = new THREE.Group(); inner.rotation.y = -Math.PI / 2; outer.add(inner);
  const spin = new THREE.Group(); inner.add(spin);
  const add = (geo, m, x, y, z) => { const o = new THREE.Mesh(geo, m); o.position.set(x || 0, y || 0, z || 0); spin.add(o); return o; };
  // the rim in the heart's red leather (the grain and sheen of the rest of the cabin's leather)
  // Its inner side, the half of the tube facing the hub, stays black (per-vertex colour: the
  // vertices nearer the axis than the ring's centre line).
  const rimLeather = leather.clone(); Object.assign(rimLeather, { roughness: 0.38, metalness: 0.1, envMapIntensity: 0.45, vertexColors: true }); rimLeather.color.set(0xffffff);
  {
    const R = 0.185, rimGeo = new THREE.TorusGeometry(R, 0.026, 18, 80), pos = rimGeo.attributes.position;
    const red = new THREE.Color(0x7a1f2b), black = new THREE.Color(0x1d1e20), cols = new Float32Array(pos.count * 3);
    for (let i = 0; i < pos.count; i++) (Math.hypot(pos.getX(i), pos.getY(i)) < R - 1e-4 ? black : red).toArray(cols, i * 3);
    rimGeo.setAttribute('color', new THREE.BufferAttribute(cols, 3));
    add(rimGeo, rimLeather);
  }
  add(new THREE.TorusGeometry(0.185, 0.0285, 12, 10, 0.15).rotateZ(Math.PI / 2 - 0.075), mk(0xe8890c, 0.55, 0, 0.3));   // the top mark
  const trim = mk(0x2a2c30, 0.35, 0.3, 0.5);
  // the spokes and the hub are centred on the axis the wheel turns about (the hub sat 1 cm low
  // and wobbled as the wheel turned)
  add(new RoundedBoxGeometry(0.33, 0.046, 0.03, 2, 0.012), trim, 0, 0, 0);
  add(new RoundedBoxGeometry(0.05, 0.13, 0.03, 2, 0.012), trim, 0, -0.1, 0);
  // the hub: a flat pad (the airbag cover), a rounded rectangle a little wider than tall, with a
  // heart pressed into its face
  {
    const pw = 0.15, ph = 0.112, pr = 0.032, sh = new THREE.Shape();
    sh.moveTo(-pw / 2 + pr, -ph / 2); sh.lineTo(pw / 2 - pr, -ph / 2); sh.quadraticCurveTo(pw / 2, -ph / 2, pw / 2, -ph / 2 + pr);
    sh.lineTo(pw / 2, ph / 2 - pr); sh.quadraticCurveTo(pw / 2, ph / 2, pw / 2 - pr, ph / 2); sh.lineTo(-pw / 2 + pr, ph / 2);
    sh.quadraticCurveTo(-pw / 2, ph / 2, -pw / 2, ph / 2 - pr); sh.lineTo(-pw / 2, -ph / 2 + pr); sh.quadraticCurveTo(-pw / 2, -ph / 2, -pw / 2 + pr, -ph / 2);
    const pad = new THREE.ExtrudeGeometry(sh, { depth: 0.022, bevelEnabled: true, bevelThickness: 0.009, bevelSize: 0.008, bevelSegments: 4, curveSegments: 8 });
    const uv = pad.attributes.uv; for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * 6, uv.getY(i) * 6);
    add(pad, leather, 0, 0, 0.011);
    const hs = 0.062, ht = new THREE.Shape();                       // the heart, hs wide, its tip down
    ht.moveTo(0, 0.2 * hs);
    ht.bezierCurveTo(-0.04 * hs, 0.48 * hs, -0.5 * hs, 0.52 * hs, -0.5 * hs, 0.12 * hs);
    ht.bezierCurveTo(-0.5 * hs, -0.14 * hs, -0.12 * hs, -0.3 * hs, 0, -0.46 * hs);
    ht.bezierCurveTo(0.12 * hs, -0.3 * hs, 0.5 * hs, -0.14 * hs, 0.5 * hs, 0.12 * hs);
    ht.bezierCurveTo(0.5 * hs, 0.52 * hs, 0.04 * hs, 0.48 * hs, 0, 0.2 * hs);
    add(new THREE.ExtrudeGeometry(ht, { depth: 0.001, bevelEnabled: true, bevelThickness: 0.0015, bevelSize: 0.0022, bevelSegments: 3, curveSegments: 16 }),
      mk(0x7a1f2b, 0.38, 0.1, 0.45), 0, 0.004, 0.0415);
  }
  // Fixed column shroud runs from behind the rotating hub into the lower dashboard.
  const columnM = mk(0x3e4043, 0.75, 0, 0.2, bump(T.grain, 0.7));
  rbox(0.17, 0.2, 0.32, 0.045, 0, -0.055, -0.19, columnM, inner);
  g.add(outer);
  // The view: behind the driver's head, toward the middle (CAB tunes it, see CAB_VIEW).
  const V = CAB_VIEW;
  const view = eye.clone().add(new THREE.Vector3(V.dx, V.dy, V.dz));
  // Centre display: set into the dashboard face and parallel to it, square to the car (not
  // turned to the driver), leaning back with the face. It runs from the middle of the car
  // across to the passenger side, its top edge under the dashboard top, its lower part in a
  // fascia where the climate and radio controls would be. About three times a real one
  // (Tesla Model 3: 15 in, 33 cm wide), so it reads in the demo.
  // The holder's passenger end stops just short of the door panel (its face is 6 cm in from the
  // side). Where the car is too narrow the display moves up to 2 cm toward the driver, then gets
  // narrower. The bezel is the same on all four sides (fb).
  const fz = 0.2, fb = 0.03;
  const zMax = inW / 2 - 0.06 - 0.008 - fb;
  const z0 = Math.max(V.z0 - 0.02, Math.min(V.z0, zMax - V.sw));
  const sw = Math.min(V.sw, zMax - z0), sh = sw * SCREEN_PX.h / SCREEN_PX.w, lean = V.lean * DEG;
  const up = new THREE.Vector3(Math.sin(lean), Math.cos(lean), 0), nrm = new THREE.Vector3(-Math.cos(lean), Math.sin(lean), 0);
  const topC = new THREE.Vector3(dashBack - 0.055, dashTop + V.sy, z0 + sw / 2);
  const scr = new THREE.Group(); scr.position.copy(topC).addScaledVector(up, -sh / 2);
  scr.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, 0, 1), up, nrm));
  // the fascia: a slab in the dashboard's grey around the display, flush with the dashboard face,
  // deep enough to meet the set-back lower dashboard; on its face the black bezel (fb wide all
  // round) and a thin gloss rim at the glass edge
  rbox(sw + 2 * fb + 0.02, sh + 2 * fb + 0.02, fz, 0.02, 0, 0, -fz / 2 - 0.002, dashM, scr);
  rbox(sw + 2 * fb, sh + 2 * fb, 0.012, 0.012, 0, 0, -0.002, bezelM, scr);
  box(sw + 0.012, sh + 0.012, 0.006, 0, 0, 0.004, glossM, scr);
  const face = new THREE.Mesh(new THREE.PlaneGeometry(sw, sh), new THREE.MeshBasicMaterial({ color: 0x05070a })); face.position.z = 0.0078; scr.add(face);
  g.add(scr);
  // Where the view looks: turned part of the way from the road ahead to the display. The pitch
  // follows the window's shape (updateDemoCams): the display's lower edge (`low`, relative to
  // the view) sits at the bottom of the picture.
  // Rear-view mirror on a short stem from the windscreen header. Its glass is a live picture
  // (renderMirror), turned so that from the view it shows straight back through the car.
  const mPos = new THREE.Vector3(wsTopX + 0.06, roofY - 0.13, 0), mw = 0.25, mh = 0.068;
  const mN = view.clone().sub(mPos).normalize().add(new THREE.Vector3(-1, -0.045, 0).normalize()).normalize();   // aimed a little down, at the road behind
  const mir = new THREE.Group(); mir.position.copy(mPos); mir.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), mN); g.add(mir);
  rbox(mw + 0.024, mh + 0.024, 0.035, 0.017, 0, 0, -0.018, glossM, mir);
  beam(mPos.clone().add(new THREE.Vector3(0.03, 0.03, 0)), new THREE.Vector3(wsTopX - 0.02, roofY - 0.035, 0), 0.024, glossM);
  let mirror = null;
  if (MIRROR) {
    const geo = new THREE.PlaneGeometry(mw, mh), uv = geo.attributes.uv;
    for (let i = 0; i < uv.count; i++) uv.setX(i, 1 - uv.getX(i));                    // a mirror: left and right swapped
    const rt = makeRT(), face = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ map: rt.texture, color: 0xd4d8db }));
    face.position.z = 0.0015; face.userData.keep = true; mir.add(face);
    mirror = { face, rt, w: mw, h: mh };
  } else rbox(mw, mh, 0.004, 0.012, 0, 0, 0.001, mk(0x9aa3ab, 0.08, 1, 1.2), mir);
  const toS = scr.position.clone().sub(view), yaw = V.yaw * Math.atan2(toS.z, toS.x);
  scr.updateMatrix();
  const low = [-1, 1].map(u => new THREE.Vector3(u * sw / 2, -sh / 2 - V.below, 0).applyMatrix4(scr.matrix).sub(view));
  return { group: g, spin, eye: view, yaw, low, screen: scr, mirror, sw, sh, fov: V.fov, clipBox: { x0: back, x1: wsX, hz: inW / 2, y0: floorY + 0.02 } };
}
// The cabin view and the display, in the cabin frame relative to the driver's eye (fov is the
// vertical field in degrees at 16:9; below, in m, is how much of the fascia under the display
// stays in the picture). ?cab=k:v,... overrides any of them (tuning).
const CAB_VIEW = { dx: -0.3, dy: 0.03, dz: 0.25, fov: 60, yaw: 0.75, below: 0.03, sw: 0.95, sy: -0.03, z0: -0.1, lean: 22 };
// The display's CSS size (app.css #demo .screen): wide, as the dashboard display is.
const SCREEN_PX = { w: 800, h: 330 };
{
  const m = /[?&]cab=([^&]+)/.exec(location.search);
  if (m) for (const kv of decodeURIComponent(m[1]).split(',')) { const [k, v] = kv.split(':'); if (k in CAB_VIEW) CAB_VIEW[k] = +v; }
}

// ----------------------------------------------------------------------------------
// Scene content per scenario
// ----------------------------------------------------------------------------------
function clearGroup(g) {
  for (const ch of [...g.children]) {
    g.remove(ch);
    ch.traverse(o => {
      if (o.geometry && !o.geometry.userData.keep) o.geometry.dispose();
      if (o.material && o.material.map && o.material.userData.ownMap) o.material.map.dispose();
      if (o.material && o.material.userData.own) o.material.dispose();
    });
  }
}

function setUVRepeat(geo, sx, sy) {
  const uv = geo.attributes.uv;
  for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * sx, uv.getY(i) * sy);
  uv.needsUpdate = true;
}

// Trees, merged into two meshes (trunks and branches; crowns). Three kinds, by position: a
// round broadleaf (lime, maple), a narrow upright one (hornbeam), a birch with a white trunk
// and a light, open crown. A crown is a cluster of leafy lumps (subdivided spheres pushed in
// and out by noise), darker underneath and inside, lighter on top, with a leaf texture.
const TREE_CACHE = new Map(), TREE_VARIANTS = 4;
function buildTrees(trees) {
  const noise = (x, y, z) => Math.sin(2.1 * x + 1.3 * Math.sin(1.7 * y)) * Math.sin(1.9 * y + 0.7) * Math.sin(2.3 * z + 1.1 * Math.sin(1.3 * x))
    + 0.5 * Math.sin(5.3 * x + 3.1) * Math.sin(4.7 * y + 0.4) * Math.sin(5.9 * z + 2.2);
  const paint = (g, f) => {
    const p = g.attributes.position, col = new Float32Array(p.count * 3);
    for (let i = 0; i < p.count; i++) { const c = f(p.getX(i), p.getY(i), p.getZ(i), i); col[3 * i] = c[0] ** 2.2; col[3 * i + 1] = c[1] ** 2.2; col[3 * i + 2] = c[2] ** 2.2; }   // sRGB to linear
    g.setAttribute('color', new THREE.BufferAttribute(col, 3));
  };
  // Each tree is one of a few prototypes per kind, made once at unit size and then scaled, turned
  // and placed (making every tree afresh took about 0.5 s per scene switch).
  const proto = (kind, variant) => {
    const key = kind + variant;
    if (TREE_CACHE.has(key)) return TREE_CACHE.get(key);
    const wood = [], leaf = [];
    const rng = PC.mulberry32(97 * variant + kind.length * 13 + 3), s = 1, X = 0, Z = 0, trunkH = (kind === 'birch' ? 3.2 : 2.6) * s, r0 = (kind === 'birch' ? 0.11 : 0.16) * s;
    const barkCol = kind === 'birch' ? null : [0.42 + rng() * 0.06, 0.35 + rng() * 0.04, 0.28];
    // trunk, slightly leaning, and three to five branches up into the crown
    const lean = [(rng() - 0.5) * 0.25, (rng() - 0.5) * 0.25];
    const trunk = new THREE.CylinderGeometry(r0 * 0.65, r0, trunkH + 0.6 * s, 10, 4).translate(0, (trunkH + 0.6 * s) / 2, 0);
    { const p = trunk.attributes.position; for (let i = 0; i < p.count; i++) { const y = p.getY(i) / trunkH; p.setXYZ(i, p.getX(i) + lean[0] * y * y, p.getY(i), p.getZ(i) + lean[1] * y * y); } }
    const birch = (x, y, z) => { const m = Math.sin(y * 9.0 + Math.sin(Math.atan2(z, x) * 3) * 2) > 0.82 ? 0.25 : 0.92 - 0.06 * Math.sin(y * 31); return [m, m, m * 0.97]; };
    const tw = [trunk];
    const nb = 3 + Math.floor(rng() * 3);
    for (let i = 0; i < nb; i++) {
      const a = i / nb * Math.PI * 2 + rng(), len = (1.3 + rng() * 0.8) * s * (kind === 'upright' ? 0.7 : 1);
      const up = kind === 'upright' ? 1.2 : 0.75, dir = new THREE.Vector3(Math.cos(a), up, Math.sin(a)).normalize();
      const b = new THREE.CylinderGeometry(r0 * 0.25, r0 * 0.45, len, 6).translate(0, len / 2, 0);
      b.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir)).translate(lean[0] * 0.8, trunkH * (0.75 + rng() * 0.2), lean[1] * 0.8);
      tw.push(b);
    }
    for (const g0 of tw) {
      const g = g0.toNonIndexed(); g.deleteAttribute('uv');
      const uv = new Float32Array(g.attributes.position.count * 2);
      for (let i = 0; i < uv.length / 2; i++) { const x = g.attributes.position.getX(i), z = g.attributes.position.getZ(i); uv[2 * i] = (Math.atan2(z, x) / Math.PI + 1) * 1.5; uv[2 * i + 1] = g.attributes.position.getY(i) * 0.6; }
      g.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
      paint(g, (x, y, z) => kind === 'birch' ? birch(x, y, z) : barkCol);
      g.translate(X, 0, Z); wood.push(g);
    }
    // crown: lumps around an ellipsoid
    const cH = (kind === 'upright' ? 3.6 : kind === 'birch' ? 2.6 : 3.0) * s, cR = (kind === 'upright' ? 1.15 : kind === 'birch' ? 1.2 : 1.75) * s;
    const cy = trunkH + cH * 0.5, cx = lean[0], cz = lean[1];
    const base = kind === 'birch' ? [0.5, 0.64, 0.3] : kind === 'upright' ? [0.3, 0.46, 0.21] : [0.34, 0.5, 0.22];
    const hue = 0.9 + rng() * 0.2, n = kind === 'birch' ? 9 : 11;
    for (let i = 0; i < n; i++) {
      const u = rng() * Math.PI * 2, v = Math.acos(1 - 2 * (0.15 + rng() * 0.75)), rr = 0.55 + rng() * 0.3;
      const px = cx + Math.sin(v) * Math.cos(u) * cR * rr, py = cy + Math.cos(v) * cH * 0.42 * rr, pz = cz + Math.sin(v) * Math.sin(u) * cR * rr;
      const br = (kind === 'birch' ? 0.55 : 0.75) * cR * (0.75 + rng() * 0.4);
      const g0 = new THREE.IcosahedronGeometry(br, 2); g0.deleteAttribute('uv'); g0.deleteAttribute('normal');
      const g = mergeVertices(g0), p = g.attributes.position, o = rng() * 10, uvs = new Float32Array(p.count * 2);
      for (let k = 0; k < p.count; k++) {
        const x = p.getX(k), y = p.getY(k), z = p.getZ(k), l = Math.hypot(x, y, z);
        const d = 1 + 0.22 * noise(x / br * 1.6 + o, y / br * 1.6, z / br * 1.6 - o) + 0.07 * noise(x / br * 5 - o, y / br * 5 + o, z / br * 5);
        p.setXYZ(k, x / l * br * d, y / l * br * d * (kind === 'upright' ? 1.15 : 0.9), z / l * br * d);
        uvs[2 * k] = (Math.atan2(z, x) / Math.PI + 1) * 2.5; uvs[2 * k + 1] = Math.acos(clamp(y / l, -1, 1)) / Math.PI * 2.5;
      }
      g.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
      g.computeVertexNormals();
      g.translate(px, py, pz);
      paint(g, (x, y, z) => {
        const up = (y - (cy - cH * 0.5)) / cH, out = Math.hypot(x - cx, z - cz) / cR;
        const f = (0.55 + 0.5 * clamp(up, 0, 1)) * (0.8 + 0.25 * clamp(out, 0, 1.2));
        return [base[0] * f * hue, base[1] * f, base[2] * f * (2 - hue)];
      });
      g.translate(X, 0, Z); leaf.push(g);
    }
    const out = { wood: mergeGeometries(wood, false), leaf: mergeGeometries(leaf.map(g => g.index ? g.toNonIndexed() : g), false) };
    TREE_CACHE.set(key, out);
    return out;
  };
  const wood = [], leaf = [], m = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0);
  for (const t of trees) {
    const h = Math.abs(((t.x * 12.9898 + t.y * 78.233) * 43758.5453) % 1), seed = Math.floor(h * 1e6);
    const kind = h < 0.55 ? 'round' : h < 0.8 ? 'upright' : 'birch';
    const P = proto(kind, seed % TREE_VARIANTS);
    m.compose(new THREE.Vector3(t.x, 0, -t.y), q.setFromAxisAngle(up, (seed % 360) * DEG), new THREE.Vector3(t.s, t.s, t.s));
    wood.push(P.wood.clone().applyMatrix4(m)); leaf.push(P.leaf.clone().applyMatrix4(m));
  }
  const grp = new THREE.Group();
  if (!wood.length) return grp;
  const w = new THREE.Mesh(mergeGeometries(wood, false), MAT.trunk), l = new THREE.Mesh(mergeGeometries(leaf, false), MAT.leaves);
  for (const g of wood.concat(leaf)) g.dispose();
  w.castShadow = true; l.castShadow = true; l.receiveShadow = true;
  grp.add(w, l);
  return grp;
}

function buildWorld(sc) {
  clearGroup(world); clearGroup(contactShadows);
  const G = sc.ground;
  // Ground (asphalt), UVs scaled so one texture tile is 6 m.
  const gw = G.xmax - G.xmin, gd = G.ymax - G.ymin;
  const ground = new THREE.PlaneGeometry(gw, gd, Math.ceil(gw / 1.2), Math.ceil(gd / 1.2)).rotateX(-Math.PI / 2);
  setUVRepeat(ground, gw / 9.7, gd / 9.7);
  {
    const uv = ground.attributes.uv;
    for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) + 0.37, uv.getY(i) + 0.61);
    const nrng = PC.mulberry32(1234);
    const grid = (cell) => {
      const nx = Math.ceil(gw / cell) + 2, ny = Math.ceil(gd / cell) + 2, v = [];
      for (let i = 0; i < nx * ny; i++) v.push(nrng());
      return (x, y) => {
        const fx = x / cell, fy = y / cell, ix = Math.floor(fx), iy = Math.floor(fy);
        const tx = fx - ix, ty = fy - iy, sx = tx * tx * (3 - 2 * tx), sy = ty * ty * (3 - 2 * ty);
        const at = (a, b) => v[Math.min(ny - 1, b) * nx + Math.min(nx - 1, a)];
        return (at(ix, iy) * (1 - sx) + at(ix + 1, iy) * sx) * (1 - sy) + (at(ix, iy + 1) * (1 - sx) + at(ix + 1, iy + 1) * sx) * sy;
      };
    };
    const big = grid(7.3), small = grid(2.1);
    const pos = ground.attributes.position, col = new Float32Array(pos.count * 3);
    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i) + gw / 2, y = pos.getZ(i) + gd / 2;
      const b = 0.84 + 0.2 * big(x, y) + 0.08 * small(x, y);
      col[3 * i] = b; col[3 * i + 1] = b; col[3 * i + 2] = b * 1.01;
    }
    ground.setAttribute('color', new THREE.BufferAttribute(col, 3));
  }
  const gm = new THREE.Mesh(ground, MAT.asphalt);
  gm.position.copy(v3((G.xmin + G.xmax) / 2, (G.ymin + G.ymax) / 2));
  gm.receiveShadow = true; world.add(gm);

  // Painted lines.
  for (const L of sc.lines) {
    const len = Math.hypot(L.x2 - L.x1, L.y2 - L.y1);
    const geo = new THREE.PlaneGeometry(len, L.w).rotateX(-Math.PI / 2);
    const m = new THREE.Mesh(geo, L.dim ? MAT.lineDim : MAT.line);
    m.position.copy(v3((L.x1 + L.x2) / 2, (L.y1 + L.y2) / 2, 0.004));
    m.rotation.y = Math.atan2(L.y2 - L.y1, L.x2 - L.x1);
    m.receiveShadow = true; world.add(m);
  }
  // Oil traces where cars stand, and the darker tyre tracks along the lane: soft dark blots.
  {
    const srng = PC.mulberry32(77 + sc.seed), blots = [], tracks = [];
    const blot = (list, x, y, th, l, w) => list.push(new THREE.PlaneGeometry(l, w).rotateX(-Math.PI / 2).rotateY(th).translate(x, 0.006, -y));
    for (const pc of sc.parked.concat([{ pose: sc.goal, car: sc.car }])) {
      if (srng() < 0.3) continue;
      const f = pc.car.wheelbase * (0.55 + srng() * 0.4), c = Math.cos(pc.pose.th), sn = Math.sin(pc.pose.th);
      blot(blots, pc.pose.x + f * c, pc.pose.y + f * sn, pc.pose.th + (srng() - 0.5), 0.5 + srng() * 0.7, 0.35 + srng() * 0.45);
    }
    const lanes = sc.id === 'parallel' ? [sc.lane.y, sc.road - sc.lane.y] : [sc.lane.y];
    const G2 = sc.ground;
    for (const ly of lanes) for (const o of [-0.78, 0.78]) blot(tracks, (G2.xmin + G2.xmax) / 2, ly + o, 0, G2.xmax - G2.xmin, 0.55);
    if (blots.length) { const m = new THREE.Mesh(mergeGeometries(blots, false), MAT.blot.clone()); m.material.opacity = 0.32; m.material.userData.own = true; m.renderOrder = 1; world.add(m); }
    const mt = new THREE.Mesh(mergeGeometries(tracks, false), MAT.blot.clone()); mt.material.opacity = 0.13; mt.material.userData.own = true; mt.renderOrder = 1; world.add(mt);
  }
  contactShadows.add(contactMeshes(sc.parked));
  // Kerbs: granite stones about a metre long, each a slightly different grey, small joints.
  // (Kerbside, the kerb's top is the brightness step the camera finds.)
  {
    const stones = [], krng = PC.mulberry32(31);
    for (const c of sc.curbs) {
      const d = sc.id === 'parallel' ? 0.25 : c.hy * 2;
      const cy = sc.id === 'parallel' ? (c.cy > 0 ? c.cy - c.hy + 0.125 : c.cy + c.hy - 0.125) : c.cy;
      const n = Math.max(1, Math.round(c.hx * 2 / 1.0)), L = c.hx * 2 / n;
      for (let i = 0; i < n; i++) {
        const g0 = new RoundedBoxGeometry(L - 0.012, c.h, d, 1, 0.012), gg = g0.index ? g0.toNonIndexed() : g0;
        gg.translate(c.cx - c.hx + (i + 0.5) * L, c.h / 2, -cy);
        const t = 0.94 + krng() * 0.1, col = new Float32Array(gg.attributes.position.count * 3).fill(t);
        gg.setAttribute('color', new THREE.BufferAttribute(col, 3));
        setUVRepeat(gg, L, 0.3); stones.push(gg);
      }
    }
    const m = new THREE.Mesh(mergeGeometries(stones, false), MAT.kerb); m.castShadow = m.receiveShadow = true; world.add(m);
  }
  for (const gr of (sc.decor.grass || [])) {
    const geo = new THREE.BoxGeometry(gr.w, 0.12, gr.d); setUVRepeat(geo, gr.w / 5, gr.d / 5);
    const m = new THREE.Mesh(geo, MAT.grass); m.position.copy(v3(gr.cx, gr.cy, 0.06)); m.receiveShadow = true; world.add(m);
  }
  for (const sw of (sc.decor.sidewalks || [])) {
    const inner = sw.cy > 0 ? sw.cy - sw.d / 2 + 0.25 : sw.cy + sw.d / 2 - 0.25;
    const d = sw.d - 0.25, cy = sw.cy > 0 ? inner + d / 2 : inner - d / 2;
    const geo = new THREE.BoxGeometry(sw.w, 0.13, d); setUVRepeat(geo, sw.w / 1.5, d / 1.5);
    const m = new THREE.Mesh(geo, MAT.concrete); m.position.copy(v3(sw.cx, cy, 0.065)); m.receiveShadow = true; world.add(m);
  }
  // Trees (buildTrees) and street lamps with an arm out over the lane.
  world.add(buildTrees(sc.decor.trees));
  {
    const parts = [], glow = [];
    const roadY = sc.id === 'parallel' ? sc.road / 2 : sc.aisle / 2;
    for (const p of sc.decor.poles) {
      const dir = Math.sign(roadY - p.y) || 1, top = new THREE.Vector3(p.x, 6.2, -p.y);
      parts.push(new THREE.CylinderGeometry(0.17, 0.2, 0.5, 14).translate(p.x, 0.25, -p.y));
      parts.push(new THREE.CylinderGeometry(0.06, 0.1, 6.2, 14).translate(p.x, 3.1, -p.y));
      const curve = new THREE.QuadraticBezierCurve3(top, new THREE.Vector3(p.x, 6.75, -(p.y + dir * 0.25)), new THREE.Vector3(p.x, 6.65, -(p.y + dir * 1.5)));
      parts.push(new THREE.TubeGeometry(curve, 14, 0.045, 8, false));
      const head = new RoundedBoxGeometry(0.34, 0.1, 0.72, 2, 0.04).translate(p.x, 6.6, -(p.y + dir * 1.75));
      parts.push(head);
      glow.push(new THREE.PlaneGeometry(0.26, 0.58).rotateX(Math.PI / 2).translate(p.x, 6.548, -(p.y + dir * 1.75)));
    }
    if (parts.length) {
      const m = new THREE.Mesh(mergeGeometries(parts.map(g => g.index ? g.toNonIndexed() : g).map(g => { for (const k of Object.keys(g.attributes)) if (k !== 'position' && k !== 'normal') g.deleteAttribute(k); return g; }), false), MAT.pole);
      m.castShadow = true; world.add(m);
      world.add(new THREE.Mesh(mergeGeometries(glow, false), MAT.lampGlow));
    }
  }
  // Buildings: a ground floor of shop windows under the storeys of window bays (about 3 m
  // per window), a cornice on top, in a few light facade colours.
  const FACADES = ['#e7dcc8', '#d9cdb8', '#cfd3d1', '#e4d2bf', '#c9d0c3', '#ddd6cb', '#d3c2ad', '#e8e2d6'];
  for (const b of sc.decor.buildings) {
    const tint = FACADES[Math.abs(Math.round(b.cx * 7.3 + b.cy * 3.1)) % FACADES.length], gf = 4.0;
    const mk = (tex, rx, ry) => {
      const mat = new THREE.MeshStandardMaterial({ color: tint, map: tex.clone(), roughness: 0.88 });
      mat.map.needsUpdate = true; mat.map.repeat.set(rx, ry); mat.userData.own = true; mat.userData.ownMap = true;
      return mat;
    };
    const cols = Math.max(1, Math.round(b.w / 3));
    const up = new THREE.Mesh(new THREE.BoxGeometry(b.w, b.h - gf, b.d), mk(TEX.facade, cols, Math.max(1, Math.round((b.h - gf) / 3.2))));
    up.position.copy(v3(b.cx, b.cy, gf + (b.h - gf) / 2));
    const low = new THREE.Mesh(new THREE.BoxGeometry(b.w, gf, b.d), mk(TEX.shopfront, cols, 1));
    low.position.copy(v3(b.cx, b.cy, gf / 2));
    const cor = new THREE.Mesh(new THREE.BoxGeometry(b.w + 0.3, 0.35, b.d + 0.3), mk(TEX.granite, cols, 1));
    cor.position.copy(v3(b.cx, b.cy, b.h + 0.1));
    for (const m of [up, low, cor]) { m.castShadow = true; m.receiveShadow = true; world.add(m); }
  }
  // Parked cars: merged into a handful of draw calls.
  world.add(buildParkedMeshes(sc.parked));

  // Shadow camera covering the area of interest.
  const T = sc.topView;
  const cx = (T.xmin + T.xmax) / 2, cy = (T.ymin + T.ymax) / 2;
  const half = Math.max(T.xmax - T.xmin, T.ymax - T.ymin) / 2 + 8;
  dirLight.position.copy(v3(cx, cy)).addScaledVector(sun, 60);
  dirLight.target.position.copy(v3(cx, cy));
  Object.assign(dirLight.shadow.camera, { left: -half, right: half, top: half, bottom: -half, near: 1, far: 160 });
  dirLight.shadow.camera.updateProjectionMatrix();

  clearGroup(overlayStatic);      // the target outline: buildTarget, once there is a world model
  mergeStatic(world);             // the painted lines and the rest of the street: one draw call per material
}

// ----------------------------------------------------------------------------------
// Instruction overlay: bands traced by the leading bumper, colour by step order.
// ----------------------------------------------------------------------------------
function rectOutline(cx, cy, th, hx, hy, w, color, opacity) {
  const g = new THREE.Group();
  const mat = new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false });
  mat.userData.own = true;
  const c = Math.cos(th), s = Math.sin(th);
  const P = (u, v) => ({ x: cx + u * c - v * s, y: cy + u * s + v * c });
  const corners = [P(-hx, -hy), P(hx, -hy), P(hx, hy), P(-hx, hy)];
  for (let i = 0; i < 4; i++) {
    const a = corners[i], b = corners[(i + 1) % 4];
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    // dashed edge
    const n = Math.floor(len / 0.5);
    for (let k = 0; k < n; k += 1) {
      if (k % 2) continue;
      const t0 = k / n, t1 = Math.min(1, (k + 1) / n);
      const p0 = { x: a.x + (b.x - a.x) * t0, y: a.y + (b.y - a.y) * t0 }, p1 = { x: a.x + (b.x - a.x) * t1, y: a.y + (b.y - a.y) * t1 };
      const geo = new THREE.PlaneGeometry(Math.hypot(p1.x - p0.x, p1.y - p0.y), w).rotateX(-Math.PI / 2);
      const m = new THREE.Mesh(geo, mat);
      m.position.copy(v3((p0.x + p1.x) / 2, (p0.y + p1.y) / 2, 0.018)); m.rotation.y = Math.atan2(b.y - a.y, b.x - a.x);
      m.renderOrder = 5; g.add(m);
    }
  }
  return g;
}

const labelCache = new Map();
// Step labels are two sprites at one spot: a dark disc with the ring, tinted by its material
// so it can follow the step chain, and the white number on top, untinted so it stays legible.
function ringTex(flip) {
  const key = 'ring' + (flip ? 'm' : '');
  let tex = labelCache.get(key);
  if (!tex) {
    const c = document.createElement('canvas'); c.width = c.height = 128;
    const g = c.getContext('2d');
    if (flip) { g.translate(128, 0); g.scale(-1, 1); }   // pre-flipped for the mirrored camera
    g.beginPath(); g.arc(64, 64, 54, 0, Math.PI * 2); g.fillStyle = 'rgba(0,0,0,.85)'; g.fill();
    g.lineWidth = 10; g.strokeStyle = '#fff'; g.stroke();
    tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace;
    labelCache.set(key, tex);
  }
  return tex;
}
function numTex(text, flip) {
  const key = 'num' + text + (flip ? 'm' : '');
  let tex = labelCache.get(key);
  if (!tex) {
    const c = document.createElement('canvas'); c.width = c.height = 128;
    const g = c.getContext('2d');
    if (flip) { g.translate(128, 0); g.scale(-1, 1); }
    g.fillStyle = '#fff'; g.font = 'bold 50px Segoe UI, Arial'; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText(text, 64, 68);
    tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace;
    labelCache.set(key, tex);
  }
  return tex;
}
function labelSprites(text, color) {
  const ring = new THREE.SpriteMaterial({ map: ringTex(false), color, depthTest: false, transparent: true });
  ring.userData.own = true; ring.userData.col = color;
  ring.userData.tex = ring.map; ring.userData.texMirror = ringTex(true);
  const num = new THREE.SpriteMaterial({ map: numTex(text, false), depthTest: false, transparent: true });
  num.userData.own = true; num.userData.fixed = true;
  num.userData.tex = num.map; num.userData.texMirror = numTex(text, true);
  const mk = mat => {
    const sp = new THREE.Sprite(mat);
    sp.scale.set(0.5, 0.5, 1); sp.userData.base = [0.5, 0.5];
    return sp;
  };
  const disc = mk(ring), digit = mk(num);
  disc.renderOrder = 50; digit.renderOrder = 51;
  return [disc, digit];
}
// Pill-shaped text label (for the predicted manoeuvre start).
function textSprite(text, color) {
  const mk = flip => {
    const key = 'pill' + text + color + (flip ? 'm' : '');
    let tex = labelCache.get(key);
    if (!tex) {
      const c = document.createElement('canvas'); c.width = 320; c.height = 96;
      const g = c.getContext('2d');
      if (flip) { g.translate(320, 0); g.scale(-1, 1); }
      g.fillStyle = 'rgba(10,14,20,.85)'; g.strokeStyle = color; g.lineWidth = 8;
      g.beginPath(); g.roundRect(6, 6, 308, 84, 40); g.fill(); g.stroke();
      g.fillStyle = color; g.font = 'bold 44px Segoe UI, Arial'; g.textAlign = 'center'; g.textBaseline = 'middle';
      g.fillText(text, 160, 52);
      tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace;
      labelCache.set(key, tex);
    }
    return tex;
  };
  const mat = new THREE.SpriteMaterial({ map: mk(false), depthTest: false, transparent: true });
  mat.userData.own = true; mat.userData.tex = mat.map; mat.userData.texMirror = mk(true);
  const sp = new THREE.Sprite(mat); sp.scale.set(1.6, 0.48, 1); sp.renderOrder = 60;
  sp.userData.base = [1.6, 0.48];
  return sp;
}
// Labels in a car-camera pass: mirrored texture if that image is mirrored, smaller, and
// hidden when closer than 3 m to the lens (a sprite next to the lens would fill the frame).
function camLabels(on, cam, mirror) {
  for (const grp of [overlay, marker]) grp.traverse(o => {
    if (!o.isSprite) return;
    const b = o.userData.base || [0.5, 0.5];
    if (on) {
      o.material.map = mirror ? o.material.userData.texMirror : o.material.userData.tex;
      o.visible = o.position.distanceTo(cam.position) > 3.0;
      o.scale.set(b[0] * 0.7, b[1] * 0.7, 1);
    } else {
      o.material.map = o.material.userData.tex; o.visible = true; o.scale.set(b[0], b[1], 1);
    }
  });
}

function stripGeometry(left, right, y) {
  // Triangle strip between two polylines (arrays of {x,y}).
  const n = left.length, pos = new Float32Array(n * 2 * 3), idx = [];
  for (let i = 0; i < n; i++) {
    pos.set([left[i].x, y, -left[i].y], 6 * i);
    pos.set([right[i].x, y, -right[i].y], 6 * i + 3);
    if (i < n - 1) { const a = 2 * i; idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2); }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setIndex(idx);
  return geo;
}

// One material per band (its order) and opacity, so a colour blend can move one band
// through the chain without recolouring another. Rebuilding the overlay must not allocate
// new materials.
const bandMats = new Map();
function bandMat(order, opacity, color) {
  const key = order + '|' + opacity;
  let m = bandMats.get(key);
  if (!m) {
    m = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: opacity * (S.fade === undefined ? 1 : 1 - (1 - S.fade) ** 3), depthWrite: false, side: THREE.DoubleSide, forceSinglePass: true, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 });
    m.userData.base = opacity;
    m.userData.col = '';
    bandMats.set(key, m);
  }
  if (m.userData.col !== color) { m.color.set(color); m.userData.col = color; }
  return m;
}

// The chevrons' thin black outline: one material per band (its order), not recoloured with the
// band (userData.fixed), faded in with it (it sits in bandMats).
function outlineMat(order) {
  const key = 'outline|' + order;
  let m = bandMats.get(key);
  if (!m) {
    m = new THREE.MeshBasicMaterial({ color: 0x0b0d10, transparent: true, opacity: 0.8 * (S.fade === undefined ? 1 : 1 - (1 - S.fade) ** 3), depthWrite: false, side: THREE.DoubleSide, forceSinglePass: true, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 });
    m.userData.base = 0.8; m.userData.fixed = true;
    bandMats.set(key, m);
  }
  return m;
}

// Floor chevrons: one shared arrow (tip along +x, at the origin) and its thin black outline (each
// arm grown by E on every side, drawn just under the arm, so it shows as a dark rim), placed
// and turned per chevron.
const CHEV_GAP = 0.8, CHEV_SPEED = 0.3;   // m between chevrons; m/s they glide while the car moves that way
const CHEV = (() => {
  const tip = { x: 0.13, y: 0 }, a = { x: -0.11, y: 0.2 }, b = { x: -0.11, y: -0.2 }, T = 0.09, E = 0.022;
  const sh = (p, d) => ({ x: p.x + d, y: p.y });
  const rim = (p0, p1) => {
    const ux = p1.x - p0.x, uy = p1.y - p0.y, ul = Math.hypot(ux, uy) || 1, ex = ux / ul * E, ey = uy / ul * E;
    const q0 = { x: p0.x - ex - E, y: p0.y - ey }, q1 = { x: p1.x + ex - E, y: p1.y + ey };
    return stripGeometry([q0, q1], [sh(q0, T + 2 * E), sh(q1, T + 2 * E)], -0.0005);
  };
  const out = { fill: mergeGeometries([stripGeometry([a, tip], [sh(a, T), sh(tip, T)], 0), stripGeometry([tip, b], [sh(tip, T), sh(b, T)], 0)], false),
    rim: mergeGeometries([rim(a, tip), rim(tip, b)], false) };
  out.fill.userData.keep = out.rim.userData.keep = true;
  return out;
})();
function setChevron(m, bumper, d) {
  const p = bumper(d), q0 = bumper(Math.max(0, d - 0.05)), q1 = bumper(d + 0.05);
  m.position.x = p.x; m.position.z = -p.y;
  m.rotation.y = Math.atan2(q1.y - q0.y, q1.x - q0.x);
}
// The current step's chevrons at the glide phase S.chevPhase, hidden behind the bumper (from) and
// near the end of the step.
function placeChevrons(chev, from) {
  const ph = S.chevPhase || 0;
  chev.items.forEach((m, i) => {
    const d = 0.6 + i * CHEV_GAP + ph;
    m.visible = d >= from + 0.15 && d < chev.L - 0.25;
    if (m.visible) setChevron(m, chev.bumper, d);
  });
}
function animateChevrons(dt) {
  const g = overlay.children.find(c => c.userData.chev), cur = S.segs[S.stepIdx];
  if (!g || !cur) return;
  const moving = UI.manual ? Math.abs(S.v) > 0.05 && Math.sign(S.v) === Math.sign(cur.s) : S.phase === 'drive' && S.v > 0.05;
  if (!moving) return;
  S.chevPhase = ((S.chevPhase || 0) + CHEV_SPEED * dt) % CHEV_GAP;
  placeChevrons(g.userData.chev, clamp(S.done, 0, Math.abs(cur.s)));
}

function bandForStep(startPose, sg, fromDist, order, labelText, total) {
  const car = SC.car;
  const color = stepColor(order, total);
  const rod = Math.min(order, 8);       // draw order and stacking height stop at 8 steps
  const g = new THREE.Group();
  g.userData.col = { order, total };
  const L = Math.abs(sg.s), dir = Math.sign(sg.s);
  if (L - fromDist < 0.02) return g;
  const n = Math.max(2, Math.ceil((L - fromDist) / 0.08) + 1);
  // Leading bumper: rear bumper when reversing, front bumper when driving forward.
  const off = dir < 0 ? -car.rearOverhang : car.wheelbase + car.frontOverhang;
  const hw = car.width / 2;
  const bumper = d => {
    const p = PC.advance(startPose, sg.k, dir * d), c = Math.cos(p.th), s = Math.sin(p.th);
    return { x: p.x + off * c, y: p.y + off * s, th: p.th };
  };
  // The outline is centred on the paths of the two bumper corners (+-hw), the same lines
  // the dashed "wheel as it is" guide traces: with the right wheel they coincide.
  const OW = 0.05;   // half width of the outline
  const mid = [], left = [], right = [], outL = [], inL = [], outR = [], inR = [];
  const at = (b, w, nx, ny) => ({ x: b.x + w * nx, y: b.y + w * ny });
  for (let i = 0; i < n; i++) {
    const b = bumper(fromDist + (L - fromDist) * i / (n - 1));
    const nx = -Math.sin(b.th), ny = Math.cos(b.th);
    mid.push(b);
    left.push(at(b, hw, nx, ny)); right.push(at(b, -hw, nx, ny));
    outL.push(at(b, hw + OW, nx, ny)); inL.push(at(b, hw - OW, nx, ny));
    outR.push(at(b, -hw - OW, nx, ny)); inR.push(at(b, -hw + OW, nx, ny));
  }
  const y = 0.02 + 0.003 * (8 - rod);
  const mk = (geo, opacity) => {
    const m = new THREE.Mesh(geo, bandMat(order, opacity, color)); m.renderOrder = 30 - rod; return m;
  };
  g.add(mk(stripGeometry(left, right, y), order === 0 ? 0.24 : 0.16));
  g.add(mk(stripGeometry(outL, inL, y + 0.001), 0.95));
  g.add(mk(stripGeometry(inR, outR, y + 0.001), 0.95));
  // End bar (where to stop).
  const e = mid[n - 1], ec = Math.cos(e.th), es = Math.sin(e.th);
  const t = dir * 0.07;
  const barL = [{ x: e.x + hw * -es - t * ec, y: e.y + hw * ec - t * es }, { x: e.x + hw * -es + t * ec, y: e.y + hw * ec + t * es }];
  const barR = [{ x: e.x - hw * -es - t * ec, y: e.y - hw * ec - t * es }, { x: e.x - hw * -es + t * ec, y: e.y - hw * ec + t * es }];
  g.add(mk(stripGeometry(barL, barR, y + 0.002), 1.0));
  // Chevrons on the bumper-centre path, every CHEV_GAP of arc length measured from the step
  // start (not from where the car is now), so they stay fixed on the asphalt and the car drives
  // over them. Each points along that path's own tangent: the bumper is offset from the rear
  // axle, so on an arc its direction of travel is not the car heading. The current step's
  // chevrons glide slowly along the path (animateChevrons), only while the car is actually
  // moving the way the step goes; the later steps' stand still.
  const chev = order === 0 ? { items: [], bumper, L } : null;
  for (let d = 0.6; d < L - 0.25 + (chev ? CHEV_GAP : 0); d += CHEV_GAP) {
    if (!chev && d < fromDist + 0.15) continue;
    const cg = new THREE.Group(); cg.position.y = y + 0.002;
    const o = new THREE.Mesh(CHEV.rim, outlineMat(order)); o.renderOrder = 30 - rod + 0.3;
    const m = mk(CHEV.fill, 0.9); m.renderOrder = 30 - rod + 0.6;
    cg.add(o, m); g.add(cg);
    if (chev) chev.items.push(cg); else setChevron(cg, bumper, d);
  }
  if (chev) { g.userData.chev = chev; placeChevrons(chev, fromDist); }
  // No number label floats over the band: the card and the colours carry the order.
  return g;
}

// Dashed "if you keep the wheel as it is" projection, from the front and the rear bumper
// corners: where the car goes if you now drive forward or reverse with the wheel as it is.
// One persistent mesh whose vertex buffer is rewritten in place each frame.
const GUIDE_LEN = 4.0, GUIDE_DASH = 0.25, GUIDE_PERIOD = 0.55, GUIDE_HW = 0.025;
const guideMaxQuads = 4 * (Math.ceil(GUIDE_LEN / GUIDE_PERIOD) + 1) * 2;   // (+1: a flowing line has a dash entering at the bumper)
const guideGeo = new THREE.BufferGeometry();
guideGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(guideMaxQuads * 18), 3));
guideGeo.setAttribute('color', new THREE.BufferAttribute(new Float32Array(guideMaxQuads * 18), 3));
// Flat, transparent and double-sided: one pass (forceSinglePass). Otherwise three.js draws such a
// material twice, back then front, and flips its side with needsUpdate in between, so every
// frame its shader program is looked up again.
const guideMat = new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.7, depthWrite: false, side: THREE.DoubleSide, forceSinglePass: true });
const guideMesh = new THREE.Mesh(guideGeo, guideMat);
// Amber, the usual colour of rear-camera guide lines, so it does not read as the white or yellow
// paint on the road or as the green planned path (linear RGB: about #ffb020 on screen). Aligned:
// bright mint, lights up on the green outline.
const GUIDE_AMBER = [1.0, 0.45, 0.02], GUIDE_DIM = [0.42, 0.2, 0.02], GUIDE_OK = [0.86, 1.0, 0.9];
const GUIDE_FLOW = 0.9;           // m/s: how fast the dashes of the line in the wanted direction move
guideMesh.renderOrder = 40; guideMesh.frustumCulled = false; guideMesh.visible = false;
scene.add(guideMesh);
// okDir: the driving direction (+1 / -1) of a step whose wheel is matched, else 0. flowDir: the
// direction the car should move next (+1 forward / -1 back). The dashes move so that they read as
// a prediction of motion. Seen from outside (the overhead views), both lines move that way: with a
// forward move next, the front line's dashes run away from the bumper and the rear line's toward
// it; with a reverse, the other way round. away (the car's own cameras): the dashes of both lines
// run away from the car, out of the bumper the camera sits on. The line on the side the car will
// go is wider and brighter. shift: how far the dashes have moved (m, taken modulo the dash period).
function updateGuide(pose, k, okDir, flowDir, shift, away) {
  const car = SC.car, arr = guideGeo.attributes.position.array, col = guideGeo.attributes.color.array;
  let n = 0, hwNow = GUIDE_HW, rgb = GUIDE_AMBER;
  // one dash piece as two triangles (A B C, B D C), written straight into the buffers: this runs
  // every frame, so it allocates nothing
  const vert = (x, y) => { col[n] = rgb[0]; col[n + 1] = rgb[1]; col[n + 2] = rgb[2]; arr[n++] = x; arr[n++] = 0.045; arr[n++] = -y; };
  const quad = (p0, p1) => {
    const dx = p1.x - p0.x, dy = p1.y - p0.y, l = Math.hypot(dx, dy) || 1, nx = -dy / l * hwNow, ny = dx / l * hwNow;
    const ax = p0.x + nx, ay = p0.y + ny, bx = p0.x - nx, by = p0.y - ny, cx = p1.x + nx, cy = p1.y + ny, ex = p1.x - nx, ey = p1.y - ny;
    vert(ax, ay); vert(bx, by); vert(cx, cy); vert(bx, by); vert(ex, ey); vert(cx, cy);
  };
  for (const dir of [-1, 1]) {
    const want = dir === flowDir;
    rgb = okDir && dir === okDir ? GUIDE_OK : want ? GUIDE_AMBER : GUIDE_DIM;
    hwNow = want ? GUIDE_HW * 1.5 : GUIDE_HW;
    const sh = ((want || away ? shift : -shift) % GUIDE_PERIOD + GUIDE_PERIOD) % GUIDE_PERIOD;
    const d0 = 0.1 - GUIDE_PERIOD + sh;
    const off = dir < 0 ? -car.rearOverhang : car.wheelbase + car.frontOverhang;
    for (const side of [-1, 1]) {
      const at = d => {
        const p = PC.advance(pose, k, dir * d), c = Math.cos(p.th), s = Math.sin(p.th);
        return { x: p.x + off * c - side * car.width / 2 * s, y: p.y + off * s + side * car.width / 2 * c };
      };
      for (let ds = d0; ds < GUIDE_LEN; ds += GUIDE_PERIOD) {
        const d = Math.max(0.1, ds), d1 = Math.min(GUIDE_LEN, ds + GUIDE_DASH);
        if (d1 - d < 0.02) continue;              // a dash still entering at the bumper
        const dm = (d + d1) / 2;
        quad(at(d), at(dm)); quad(at(dm), at(d1));
      }
    }
  }
  guideGeo.setDrawRange(0, n / 3);
  guideGeo.attributes.position.needsUpdate = true;
  guideGeo.attributes.color.needsUpdate = true;
}

// ----------------------------------------------------------------------------------
// Cameras: rear (main), front, the surround cameras, fixed side, top, free 3D
// ----------------------------------------------------------------------------------
const rearCam = new THREE.PerspectiveCamera(78, 16 / 9, 0.05, 400);
const frontCam = new THREE.PerspectiveCamera(66, 16 / 9, 0.05, 400);
// the surround cameras of a 360-degree system: wide (110 deg vertical, 137 across) and looking
// down, as their fisheye cameras do (pinhole here); in the grille, above the number plate, under
// each mirror. The one under the right mirror finds the space (mirrorTracker).
const surroundCams = [0, 1, 2, 3].map(() => { const c = new THREE.PerspectiveCamera(110, 16 / 9, 0.05, 400); c.userData.k = 0; return c; });
// A mirror camera's mount in the car frame (side +1 left, -1 right): 0.75 m behind the front
// axle, 8 cm outside the body, at the belt line, looking out sideways and 50 deg down, 110 deg
// vertical field, no lens distortion (perceive.js's mirrorTracker takes the same numbers).
const mirrorMount = (car, side) => ({ x: car.wheelbase - 0.75, y: side * (car.width / 2 + 0.08), H: Math.max(0.9, 0.66 * car.height),
  pitch: 50 * DEG, vfov: 110 * DEG, k: 0, yaw: side * Math.PI / 2 });
const sideCam = new THREE.PerspectiveCamera(48, 16 / 10, 0.1, 600);
const topCam = new THREE.OrthographicCamera(-10, 10, 10, -10, 0.1, 200);
topCam.up.set(0, 0, -1);
const orbitCam = new THREE.PerspectiveCamera(42, 16 / 10, 0.1, 2000);
const driverCam = new THREE.PerspectiveCamera(43, 16 / 9, 0.03, 600);     // demo: the driver's eyes
const pipCam = new THREE.PerspectiveCamera(36, 16 / 10, 0.5, 6000);       // demo: fixed overhead view (pipFrame)
const controls = new OrbitControls(orbitCam, EXPLORE ? $('cvDrive') : $('cvOrbit'));
orbitCam.layers.enable(1);        // layer 1: what only the free 3D view shows (the sensor's points)
controls.enableDamping = true; controls.dampingFactor = 0.08;
controls.maxPolarAngle = 88 * DEG; controls.minDistance = 3; controls.maxDistance = 90;

// Car-camera post pass: lens barrel distortion, optional mirror, slight vignette.
const makeRT = () => new THREE.WebGLRenderTarget(16, 16, { type: THREE.HalfFloatType, samples: 4 });
const quadCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
const postVS = 'varying vec2 vUv; void main(){ vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }';
const postCommon = `
  uniform sampler2D tDiffuse; uniform float k; uniform float mirror; uniform float aspect; varying vec2 vUv;
  vec2 lens(vec2 uv){
    if (mirror > 0.5) uv.x = 1.0 - uv.x;
    vec2 d = uv - 0.5; d.x *= aspect;
    float r2 = dot(d, d), rmax2 = 0.25 * aspect * aspect + 0.25;
    d *= (1.0 + k * r2) / (1.0 + k * rmax2);
    d.x /= aspect; return d + 0.5;
  }
  float vign(vec2 uv){ vec2 d = uv - 0.5; return 1.0 - 0.55 * dot(d, d); }`;
const postUniforms = { tDiffuse: { value: null }, k: { value: 0.42 }, mirror: { value: 1 }, aspect: { value: 16 / 9 } };
const postMat = new THREE.ShaderMaterial({
  uniforms: postUniforms, vertexShader: postVS,
  fragmentShader: postCommon + `
  void main(){ vec4 c = texture2D(tDiffuse, lens(vUv)); gl_FragColor = vec4(c.rgb * vign(vUv), 1.0);
    #include <tonemapping_fragment>
    #include <colorspace_fragment>
  }`,
  depthTest: false, depthWrite: false,
});
const postDepthMat = new THREE.ShaderMaterial({
  uniforms: postUniforms, vertexShader: postVS,
  fragmentShader: postCommon + `void main(){ gl_FragColor = vec4(texture2D(tDiffuse, lens(vUv)).rgb, 1.0); }`,
  depthTest: false, depthWrite: false, toneMapped: false,
});
// the other views: the render target as it is, tone-mapped onto the canvas
const copyUniforms = { tDiffuse: { value: null } };
const copyMat = new THREE.ShaderMaterial({
  uniforms: copyUniforms, vertexShader: postVS,
  fragmentShader: `uniform sampler2D tDiffuse; varying vec2 vUv;
  void main(){ gl_FragColor = vec4(texture2D(tDiffuse, vUv).rgb, 1.0);
    #include <tonemapping_fragment>
    #include <colorspace_fragment>
  }`,
  depthTest: false, depthWrite: false,
});
const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), postMat);
// The shaders compiled ahead of use: the scene as drawn into a render target (every view is),
// and the post and copy passes onto the canvas.
async function compileScene(cam) {
  const prev = renderer.getRenderTarget();
  renderer.setRenderTarget(rtRear);
  const a = renderer.compileAsync(scene, cam);
  renderer.setRenderTarget(prev);
  const cs = new THREE.Scene(); cs.add(new THREE.Mesh(quad.geometry, copyMat)); if (DEMO) cs.add(new THREE.Mesh(quad.geometry, topCopyMat));
  // the top view's materials, with a car shown for the compile
  if (DEMO) TOP.template.visible = true;
  renderer.setRenderTarget(rtRear);
  const t = DEMO ? renderer.compileAsync(TOP.scene, TOP.cam) : null;
  renderer.setRenderTarget(prev);
  if (DEMO) TOP.template.visible = false;
  await Promise.all([a, t, renderer.compileAsync(quadScene, quadCam), renderer.compileAsync(cs, quadCam)]);
}
const quadScene = new THREE.Scene(); quadScene.add(quad);
// Every view is drawn into the lower-left corner of the one shared canvas, then copied out:
// the canvas only grows, to the largest view.
function fitRenderer(w, h) { if (rW < w || rH < h) { rW = Math.max(rW, w); rH = Math.max(rH, h); renderer.setSize(rW, rH, false); } }
// A full-frame pass (post or copy) into that corner.
function drawQuad(mat, w, h) {
  quad.material = mat;
  renderer.setViewport(0, 0, w, h); renderer.setScissor(0, 0, w, h); renderer.setScissorTest(true);
  renderer.render(quadScene, quadCam);
}

// the view-space position per fragment, for the depth view and the range sensor
const viewPosVS = 'varying vec3 vP; void main(){ vec4 mv = modelViewMatrix * vec4(position, 1.0); vP = mv.xyz; gl_Position = projectionMatrix * mv; }';
const depthMat = new THREE.ShaderMaterial({
  uniforms: { maxD: { value: 15 } },
  vertexShader: viewPosVS,
  fragmentShader: `varying vec3 vP; uniform float maxD;
    vec3 turbo(float x){
      const vec4 kR = vec4(0.13572138, 4.61539260, -42.66032258, 132.13108234);
      const vec4 kG = vec4(0.09140261, 2.19418839, 4.84296658, -14.18503333);
      const vec4 kB = vec4(0.10667330, 12.64194608, -60.58204836, 110.36276771);
      const vec2 kR2 = vec2(-152.94239396, 59.28637943);
      const vec2 kG2 = vec2(4.27729857, 2.82956604);
      const vec2 kB2 = vec2(-89.90310912, 27.34824973);
      x = clamp(x, 0.0, 1.0); vec4 v4 = vec4(1.0, x, x * x, x * x * x); vec2 v2 = v4.zw * v4.z;
      return vec3(dot(v4, kR) + dot(v2, kR2), dot(v4, kG) + dot(v2, kG2), dot(v4, kB) + dot(v2, kB2));
    }
    void main(){ gl_FragColor = vec4(turbo(1.0 - clamp(length(vP) / maxD, 0.0, 1.0)), 1.0); }`,  // per-fragment distance
});

// ----------------------------------------------------------------------------------
// Sensors: what the perception gets. The camera frame is the rear image as the camera
// delivers it (wide-angle, unmirrored, no overlays); the depth frame is a depth camera or
// scanning LiDAR at the same mount: metric range per pixel, packed into 24 bits.
// ----------------------------------------------------------------------------------
const SENSE = { w: 640, h: 360, dw: 320, dh: 180, dMax: 25 };
const rtSense = new THREE.WebGLRenderTarget(SENSE.w, SENSE.h, { type: THREE.HalfFloatType, samples: 4 });
// The sensor frame is read back from here, not from the canvas: the canvas is drawn into by
// every view between issuing the readback and collecting it, which makes the driver throw away
// its accelerated copy of the read (and log a performance warning on every sensor frame).
const rtSensePost = new THREE.WebGLRenderTarget(SENSE.w, SENSE.h, { type: THREE.UnsignedByteType });
rtSensePost.texture.colorSpace = THREE.SRGBColorSpace;
const rtDepth = new THREE.WebGLRenderTarget(SENSE.dw, SENSE.dh, { type: THREE.UnsignedByteType, minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter });
const rangeMat = new THREE.ShaderMaterial({
  uniforms: { dMax: { value: SENSE.dMax } },
  vertexShader: viewPosVS,
  fragmentShader: `varying vec3 vP; uniform float dMax;
    void main(){ float v = floor(clamp(length(vP) / dMax, 0.0, 1.0) * 16777215.0);
      float r = floor(v / 65536.0), g = floor((v - r * 65536.0) / 256.0), b = v - r * 65536.0 - g * 256.0;
      gl_FragColor = vec4(r / 255.0, g / 255.0, b / 255.0, 1.0); }`,
});
// Some objects hidden while fn runs (a render), each restored as it was.
function withHidden(objs, fn) {
  const was = objs.map(o => o.visible);
  for (const o of objs) o.visible = false;
  try { return fn(); } finally { objs.forEach((o, i) => { o.visible = was[i]; }); }
}
// What is drawn into the scene for the viewer (instruction bands, markers, guide, trail, the
// sensor's points), and what a sensor frame leaves out besides: the contact shadows.
const helpers = () => [overlay, overlayStatic, marker, guideMesh, trail, perceptGroup].filter(Boolean);
const notSensed = () => helpers().concat(contactShadows, EGO ? [EGO.contact] : []);
function withSensorScene(fn) {
  try { return withHidden(notSensed(), fn); } finally { renderer.setRenderTarget(null); }
}
// The camera frame in the canvas's corner (see senseCamera); `read` copies it out. front: the
// front camera's frame instead of the rear one's (its own lens, k 0.3), or any camera placed by
// the caller (experiments; its lens in userData.k).
function senseCamera(read, front, flip = false) {
  placeCarCams();
  const { w, h } = SENSE, cam = front && front.isCamera ? front : front ? frontCam : rearCam;
  const k = front && front.isCamera ? (front.userData.k === undefined ? 0.3 : front.userData.k) : front ? 0.3 : 0.42;
  fitRenderer(w, h);
  read = read || readNow;
  return withSensorScene(() => {
    cam.aspect = w / h; cam.updateProjectionMatrix();
    // Shadows are only redrawn when the views render, after the sensors: without this a
    // sensor frame would show the previous frame's shadows (after a new scenario: the old
    // scene's, and the car's own shadow left behind).
    renderer.shadowMap.needsUpdate = true;
    renderer.setRenderTarget(rtSense); renderer.setScissorTest(false);
    renderer.render(scene, cam);
    renderer.setRenderTarget(rtSensePost);
    postUniforms.tDiffuse.value = rtSense.texture; postUniforms.aspect.value = w / h; postUniforms.mirror.value = flip ? 1 : 0; postUniforms.k.value = k;
    drawQuad(postMat, w, h);
    const out = read(renderer.getContext(), w, h);
    renderer.setRenderTarget(null); renderer.setScissorTest(false);
    for (const v of views) v.dirty = true;
    return out;
  });
}
// Both readback paths copy into a separate top-down frame before returning.
// Trackers retain those frames, so only the bottom-up scratch buffer can be shared.
const cameraPixels = new Uint8Array(SENSE.w * SENSE.h * 4);
const flipRows = (raw, w, h) => {
  const data = new Uint8ClampedArray(w * h * 4);
  for (let y = 0; y < h; y++) data.set(raw.subarray((h - 1 - y) * w * 4, (h - y) * w * 4), y * w * 4);   // rows top-down
  return { w, h, data };
};
function readNow(gl, w, h) {
  const raw = cameraPixels;
  gl.readPixels(0, 0, w, h, gl.RGBA, gl.UNSIGNED_BYTE, raw);
  return flipRows(raw, w, h);
}
// While the page runs live, the camera frame is not waited for: the pixels go into a GPU
// buffer and are collected a frame or two later (senseCollect), with the pose they were taken
// at. A blocking readPixels waited about 10 ms for the GPU each time, every 25 cm of travel,
// and with the CV after it dropped about 4% of frames in a bays run.
const SENSE_ASYNC = { buf: null, pend: null };
function senseCameraLater(pose, cam, tracker = PER.tracker, left = false) {
  senseCamera((gl, w, h) => {
    // The caller only asks for a frame when none is pending; if one is (a new run, a changed
    // tracker), drop its fence instead of writing over its readback: the old WebGL sync object
    // would otherwise never be deleted.
    if (SENSE_ASYNC.pend) { gl.deleteSync(SENSE_ASYNC.pend.sync); SENSE_ASYNC.pend = null; }
    if (!SENSE_ASYNC.buf) { SENSE_ASYNC.buf = gl.createBuffer(); gl.bindBuffer(gl.PIXEL_PACK_BUFFER, SENSE_ASYNC.buf); gl.bufferData(gl.PIXEL_PACK_BUFFER, w * h * 4, gl.STREAM_READ); }
    else gl.bindBuffer(gl.PIXEL_PACK_BUFFER, SENSE_ASYNC.buf);
    gl.readPixels(0, 0, w, h, gl.RGBA, gl.UNSIGNED_BYTE, 0);
    gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
    const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0); gl.flush();
    SENSE_ASYNC.pend = { sync, pose, w, h, tracker, left };
  }, cam, left);
}
// The frame taken by senseCameraLater once the GPU has it, else null. A frame taken for a
// tracker that has since been replaced (new scenario, new sensor) is dropped.
function senseCollect() {
  const pd = SENSE_ASYNC.pend;
  if (!pd) return null;
  const gl = renderer.getContext();
  if (gl.clientWaitSync(pd.sync, 0, 0) === gl.TIMEOUT_EXPIRED) return null;
  gl.deleteSync(pd.sync); SENSE_ASYNC.pend = null;
  if (pd.tracker !== (pd.left ? PER.leftTracker : PER.tracker)) return null;
  const raw = cameraPixels;
  gl.bindBuffer(gl.PIXEL_PACK_BUFFER, SENSE_ASYNC.buf);
  gl.getBufferSubData(gl.PIXEL_PACK_BUFFER, 0, raw);
  gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
  return { frame: flipRows(raw, pd.w, pd.h), pose: pd.pose, left: pd.left, tracker: pd.tracker };
}
// Depth frame: pinhole with the camera's field of view; range in metres per pixel (0 = none).
function senseDepth() {
  placeCarCams();
  const { dw: w, dh: h, dMax } = SENSE;
  return withSensorScene(() => {
    rearCam.aspect = w / h; rearCam.updateProjectionMatrix();
    const bg = scene.background; scene.overrideMaterial = rangeMat;
    const skyVis = sky.visible; sky.visible = false;
    const cc = renderer.getClearColor(new THREE.Color()), ca = renderer.getClearAlpha();
    renderer.setRenderTarget(rtDepth); renderer.setClearColor(0xffffff, 1); renderer.clear();
    renderer.render(scene, rearCam);
    scene.overrideMaterial = null; sky.visible = skyVis; scene.background = bg; renderer.setClearColor(cc, ca);
    const raw = new Uint8Array(w * h * 4); renderer.readRenderTargetPixels(rtDepth, 0, 0, w, h, raw);
    const range = new Float32Array(w * h);
    for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) {
      const i = ((h - 1 - y) * w + x) * 4, v = raw[i] * 65536 + raw[i + 1] * 256 + raw[i + 2];
      range[y * w + x] = v >= 16777215 ? 0 : v / 16777215 * dMax;
    }
    for (const v of views) v.dirty = true;
    return { w, h, range, vfov: rearCam.fov * DEG, aspect: w / h };
  });
}

// ----------------------------------------------------------------------------------
// Simulation state
// ----------------------------------------------------------------------------------
let SC = null, EGO = null;
const S = {};
const UI = {
  scen: 'perpendicular', seed: 0, speed: 1, sigma: 0, mirror: true, depth: false, follow: false, manual: true, sense: 'camera',
  target: 5, bayW: 2.5, gap: undefined, gapX: 0, startRel: undefined, startLat: 0, startHead: 0,
  carChoice: 'random', car: null, paint: null,
  // Camera mount: the pitch the camera detector assumes is off by mountErr deg from the true
  // one (the scene is always rendered with the true mount): the sensitivity to calibration.
  mountErr: 0,
  // Pipeline modules. find: 'sensors' (the selected sensor finds the free space itself) or
  // 'reported' (another system, e.g. the car's own parking-space sensing or a parking app,
  // reports roughly where it is, within about half a metre; the sensors then measure it).
  // refine: the rear camera keeps measuring the bay while parking (see PV.cameraTracker lock).
  find: 'sensors', refine: true,
  // nose: drive into the space nose first instead of reversing in. known: the space is known
  // from the start (the driver's-seat demo), so the stop point is planned right away.
  nose: false, known: false, exSense: 'camera',
};
const VMAX = 1.0, ACC = 0.7;                 // auto driver: m/s, m/s^2 (walking-pace parking)
const VCRUISE = 2.2;                          // auto driver searching along the street, m/s
const WHEEL_RATE = 360;                       // auto driver steering-wheel rate, deg/s (top speed)
const WHEEL_ACC = 1100;                       // ... and how fast it gets there and slows down, deg/s^2
const TICK_MS = 650;                          // the tick at the bar's end of a task done right stays this long before the next task comes in
const CARD_FADE = 260;                        // then the card it was on fades out this long before the next task rises into it
const STEP_SHOW = 1.4 + (TICK_MS + CARD_FADE) / 1000, STEP_STOP = 0.8;   // auto driver: s from the end of a task until the
                                              // next one acts (the tick, then the new task 1.4 s); s the stop shows at the end of a step
const MAN = { vFwd: 1.6, vRev: 1.0, acc: 1.2, brake: 3.0 };   // you drive: m/s, m/s^2
const CAM_HOLD = 1.5;                         // you drive: s the display keeps its camera after you stop
const BUMPER_CLEAR = 0.10, BODY_CLEAR = 0.07; // you drive: m left between a bumper (the body) and what it runs into
let noiseRng = PC.mulberry32(7);
let trail = null;
const marker = new THREE.Group(); scene.add(marker);   // predicted manoeuvre start
const keys = new Set();
// A pedal and a keyboard key can be held together. Release only the input
// that ended, including when a pointer simply crosses a button.
const heldInputs = new Map();
function pressDrive(source, k) {
  if (heldInputs.has(source)) return;
  if (k === 's' || k === 'arrowdown') manualReverseKey();
  heldInputs.set(source, k);
  keys.add(k); syncPad();
}
function releaseDrive(source) {
  const k = heldInputs.get(source);
  if (!k) return;
  heldInputs.delete(source);
  for (const other of heldInputs.values()) if (other === k) return;
  keys.delete(k);
  if (!keys.has('s') && !keys.has('arrowdown')) S.blockReverse = false;
  syncPad();
}
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

// Step colours: the whole chain from green (the step now) through teal to blue (the last
// step); no warning colours, those are kept for warnings. ui: the darker tone for the light
// screen panel; otherwise the tone drawn on the asphalt.
// When the plan advances, every remaining step takes the colour of the step before it. The
// move is blended over COLOR_MS instead of snapping, so the bands on the asphalt and the
// rows on the screen travel through the chain together.
const COLOR_MS = 650;
let colorAnim = null;                 // { t0, from: hues by order at the moment of the switch }
let colorDirty = false;

function baseHue(order, total) {
  const f = total <= 1 ? 0 : clamp(order / (total - 1), 0, 1);
  return 145 + 70 * f;
}
function hueNow(order, total, now) {
  const target = baseHue(order, total);
  if (!colorAnim) return target;
  const u = clamp((now - colorAnim.t0) / COLOR_MS, 0, 1);
  if (u >= 1) { colorAnim = null; return target; }
  const from = colorAnim.from[Math.min(Math.max(0, order), colorAnim.from.length - 1)];
  const e = 1 - (1 - u) ** 3;
  return from + (target - from) * e;
}
// fixed: the element is the "now" status rather than a step in the chain; it stays green
// while the chain around it moves (the instruction card, the drive bar).
function stepColor(order, total, ui, fixed) {
  const hue = fixed ? baseHue(order, total) : hueNow(order, total, performance.now());
  return `hsl(${hue.toFixed(1)}, ${ui ? 60 : 68}%, ${ui ? 36 : 55}%)`;
}
// places: how many positions each step moved towards green (1 for a completed step, 0 for a
// longer or shorter plan); oldTotal: the chain length that was on screen until now.
function beginColorShift(places, oldTotal) {
  const now = performance.now();
  if (colorAnim && now - colorAnim.t0 >= COLOR_MS) colorAnim = null;
  const from = new Float32Array(16), n = places > 0 ? places : 0;
  for (let o = 0; o < from.length; o++) from[o] = hueNow(o + n, oldTotal || 0, now);
  colorAnim = { t0: now, from };
  colorDirty = true;
}

function pickCar(fresh) {
  if (fresh || !UI.car) {
    UI.car = UI.carChoice === 'random' ? PC.pickModel(Math.random) : PC.CAR_MODELS[+UI.carChoice];
    UI.paint = PC.pickPaint(Math.random);
    UI.gap = undefined;                  // default gap follows the car length
  }
}

function scenarioOpts() {
  const o = { startRel: UI.startRel, startLat: UI.startLat, startHead: UI.startHead, car: UI.car, nose: UI.nose };
  if (UI.scen === 'parallel') { o.gap = UI.gap; o.gapX = UI.gapX; } else { o.target = UI.target; o.bayW = UI.bayW; }
  return o;
}

function syncControls() {
  syncFast();
  const par = UI.scen === 'parallel';
  $('scen').value = UI.scen;
  $('grpPerp').style.display = par ? 'none' : 'contents';
  $('grpPar').style.display = par ? 'contents' : 'none';
  $('target').value = UI.target; $('targetV').textContent = (UI.target + 1) + ' of ' + (SC ? SC.nBays || 11 : 11);
  $('bayW').value = UI.bayW; $('bayWV').textContent = UI.bayW.toFixed(2) + ' m';
  if (UI.gap) { $('gap').value = UI.gap; $('gapV').textContent = (+UI.gap).toFixed(2) + ' m'; }
  $('gapX').value = UI.gapX; $('gapXV').textContent = (+UI.gapX).toFixed(1) + ' m';
  $('startRel').value = UI.startRel; $('startRelV').textContent = (UI.startRel >= 0 ? '+' : '') + (+UI.startRel).toFixed(1) + ' m';
  $('startLat').value = UI.startLat; $('startLatV').textContent = (+UI.startLat).toFixed(1) + ' m';
  $('startHead').value = UI.startHead || 0; $('startHeadV').textContent = ((UI.startHead || 0) > 0 ? '+' : '') + (+(UI.startHead || 0)).toFixed(0) + ' deg';
  $('carSel').value = UI.carChoice;
  $('mountErr').value = String(UI.mountErr);
  $('find').value = UI.find; $('refine').checked = UI.refine; $('nose').value = UI.nose ? '1' : '0';
  $('manual').classList.toggle('on', UI.manual);
  $('keyHint').style.display = UI.manual ? '' : 'none';
  if (UI.car) {
    $('carName').textContent = `${UI.car.name}, ${UI.paint.name}: ${UI.car.length.toFixed(2)} x ${UI.car.width.toFixed(2)} m, wheels ${(UI.car.wheelRadius * 200).toFixed(0)} cm`;
  }
}

function loadScenario(resetCamera) {
  pickCar(false);
  SC = PC.buildScenario(UI.scen, UI.seed, scenarioOpts());
  UI.startRel = SC.startRel; UI.startLat = SC.startLat; UI.startHead = SC.startHead;
  if (UI.scen === 'parallel') { UI.gap = SC.gap; UI.gapX = SC.gapX; }
  syncControls();
  buildWorld(SC);
  if (EGO) {
    // free the old car (the demo loops forever): its geometry and its own materials
    scene.remove(EGO.root);
    // Disposing the glass material does not release its multisampled render target.
    if (EGO.cabin && EGO.cabin.mirror) EGO.cabin.mirror.rt.dispose();
    for (const mirror of EGO.sideMirrors) mirror.rt.dispose();
    const shared = new Set(Object.values(MAT));
    EGO.root.traverse(o => { if (o.geometry) o.geometry.dispose(); if (o.material && !shared.has(o.material)) o.material.dispose(); });
  }
  EGO = buildEgo(SC.car, UI.paint);
  scene.add(EGO.root); sceneVer++;
  placeSideCam();
  if (resetCamera) {
    const tgt = v3(SC.orbit.target[0], SC.orbit.target[2], 0.4);
    controls.target.copy(tgt);
    orbitCam.position.copy(tgt).add(UI.scen === 'parallel' ? new THREE.Vector3(7, 8, -7) : new THREE.Vector3(7, 9, -9));
    controls.update();
  }
  unifyShadowFlags();
  resetRun();
  fillCarTable();
}
// A material shared by meshes that differ in receiveShadow makes three.js look its program up
// again at every switch, every frame: such meshes all receive shadows.
function unifyShadowFlags() {
  const by = new Map();
  scene.traverse(o => { if (o.isMesh && o.material && !Array.isArray(o.material)) (by.get(o.material) || by.set(o.material, []).get(o.material)).push(o); });
  for (const list of by.values()) if (list.some(o => o.receiveShadow) && list.some(o => !o.receiveShadow)) for (const o of list) o.receiveShadow = true;
}

// Fixed side camera: across the aisle or street, above the parked cars, looking at the slot.
function placeSideCam() {
  if (SC.id === 'parallel') {
    sideCam.position.copy(v3(SC.slotX + 4, SC.road + 1.5, 3.2));
    sideCam.lookAt(v3(SC.slotX - 0.5, 1.2, 0.3));
  } else {
    sideCam.position.copy(v3(SC.slotX + 5, SC.aisle + 2.6, 4.2));
    sideCam.lookAt(v3(SC.slotX + 0.5, -1.4, 0.2));
  }
}

// Keep the car where it is when the target slot moves (start is stored relative to the slot).
function slotXFor() { return UI.scen === 'parallel' ? UI.gapX + (UI.gap || SC.gap) / 2 : UI.bayW * (UI.target + 0.5); }
function keepStart(mutate) {
  const sx = SC.start.x;
  mutate();
  UI.startRel = sx - slotXFor();
  loadScenario(false);
}

function resetRun() {
  noiseRng = PC.mulberry32(7 + UI.seed);
  if (SC.alt && !!SC.nose !== !!UI.nose) otherWay();      // the last run took the other way in (replan)
  TOP.th = null;
  Object.assign(S, {
    pose: { ...SC.start }, k: 0, wheelDeg: 0, phase: UI.manual ? 'manual' : 'ready', playing: false,
    plan: null, segs: [], desc: [], stepIdx: 0, stepStart: { ...SC.start }, exec: null, approach: false,
    detected: false, detectT: 0, detectFlash: 0,
    done: 0, v: 0, wheelVel: 0, hold: 0, history: [], replans: 0, message: '', roll: 0, early: null, note: '',
    manMoved: 0, manStill: 0, manDist: 0, driven: false, contact: 0, autoWheel: null, view: null,
    holdT: 0, lockAt: null, blockReverse: false, wob: 0, modelChanged: false,
    found: false, stopAt: null, stopPlan: null, fade: 1, started: false, adjusts: 0, adaptAt: null, firstSteps: 0, contacts: 0, rating: null, adapted: false,
    colStep: undefined, colTotal: undefined,
  });
  colorAnim = null; colorDirty = false;
  hideRating();
  resetPerception();
  buildMarker();
  if (trail) { trail.geometry.dispose(); trail.geometry = emptyTrail(); }
  S.trailPts = [{ ...S.pose }];
  syncPlay();
  rebuildOverlay(); renderList(); placeEgo();
}

// ----------------------------------------------------------------------------------
// Perception (code/sim/perceive.js). The planner works on a world model: the slot, the
// goal pose and obstacle boxes. "exact" reads it from the simulator; "camera" (classic CV
// on the rear image) and "depth" (a depth camera at the same mount) build it from sensor
// frames taken every 25 cm of travel, until the plan is made. Collisions are always
// checked against the real scene.
// ----------------------------------------------------------------------------------
const PV = window.Perceive;
const PER = { tracker: null, us: null, W: null, last: null, lastUs: null, layout: null, usLayout: null, usRng: null, readings: null };
const hasCam = () => UI.sense === 'camera' || UI.sense === 'camultra', hasUs = () => UI.sense === 'ultra' || UI.sense === 'camultra' || UI.sense === 'surround';
// surround (the demo): the right mirror camera finds the space (classic CV, mirrorTracker), the
// side ultrasonic sensor measures a kerbside gap's ends
const hasMirror = () => UI.sense === 'surround';
const perceptGroup = new THREE.Group(); scene.add(perceptGroup);
// The perceived world model has the goal for the way in the scenario has now (SC.nose), and
// PER.Walt the other way's (Manual may take it, see replan).
// A perceived world keeps the scene's far edge (the planner stays on its own side, keepOk).
function keepSide(W) { if (W && W.goal) { W.goal.keepY = SC.goal.keepY; W.goal.comfortY = SC.goal.comfortY; } return W; }
function WM() { return UI.sense === 'exact' ? SC : PER.W; }
function perceivedWorld(det) {
  PER.W = keepSide(PV.worldModel(det, SC.car, { nose: !!SC.nose }));
  PER.Walt = SC.alt ? keepSide(PV.worldModel(det, SC.car, { nose: !SC.nose })) : null;
}
function spaceFound() { return UI.sense === 'exact' ? UI.known || slotVisible() : !!PER.W; }
// The depth camera's or LiDAR's latest points in the free 3D view (layer 1: no other view or
// sensor sees them): orange above the road (obstacles), blue-grey on it.
const cloudGeo = new THREE.BufferGeometry();
const cloudPts = new THREE.Points(cloudGeo, new THREE.PointsMaterial({ size: 0.11, vertexColors: true, transparent: true, opacity: 0.95, depthWrite: false }));
cloudPts.layers.set(1); cloudPts.frustumCulled = false; cloudPts.visible = false; scene.add(cloudPts);
function showCloud() {
  const c = PER.tracker && PER.tracker.cloud;
  cloudPts.visible = !!(c && c.length);
  if (!cloudPts.visible) return;
  const n = c.length / 3, pos = new Float32Array(3 * n), col = new Float32Array(3 * n);
  for (let i = 0; i < n; i++) {
    const x = c[3 * i], y = c[3 * i + 1], z = c[3 * i + 2], up = z > 0.08;
    pos[3 * i] = x; pos[3 * i + 1] = Math.max(0.03, z); pos[3 * i + 2] = -y;
    col.set(up ? [1.0, 0.5, 0.1] : [0.25, 0.85, 1.0], 3 * i);
  }
  cloudGeo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  cloudGeo.setAttribute('color', new THREE.BufferAttribute(col, 3));
}
function resetPerception() {
  cloudPts.visible = false;
  PER.tracker = hasMirror() ? PV.mirrorTracker(SC.id, SC.car, mirrorMount(SC.car, -1), { w: SENSE.w, h: SENSE.h })
    : hasCam() ? PV.cameraTracker(SC.id, Object.assign({}, SC.car, { camPitch: SC.car.camPitch + UI.mountErr * DEG }))
    : UI.sense === 'depth' || UI.sense === 'lidar' ? PV.depthTracker(SC.id, SC.car, { rng: PC.mulberry32(11 + UI.seed), lidar: UI.sense === 'lidar' }) : null;
  PER.us = hasUs() ? PV.ultrasonicTracker(SC.id, SC.car) : null;
  // Reflect the left camera into the right camera's coordinate system so both use the same
  // detector and display logic. Only the right tracker supplies the parking plan.
  PER.leftTracker = DEMO && !EXPLORE && hasMirror()
    ? PV.mirrorTracker(SC.id, SC.car, mirrorMount(SC.car, -1), { w: SENSE.w, h: SENSE.h }) : null;
  PER.leftUs = PER.leftTracker ? { samples: [], frames: 0 } : null;
  PER.leftLast = null;
  // A reported space: the slot's centre, off by up to 0.6 m along the row and 0.3 m across.
  PER.report = null;
  if (UI.find === 'reported') {
    const r = PC.mulberry32(31 + UI.seed), sl = SC.slot, e = (r() - 0.5) * 1.2, f = (r() - 0.5) * 0.6, c = Math.cos(SC.lane.th), sn = Math.sin(SC.lane.th);
    PER.report = { x: sl.cx + e * c - f * sn, y: sl.cy + e * sn + f * c };
    for (const t of [PER.tracker, PER.us]) if (t) t.target = PER.report;
  }
  PER.usLayout = PV.ultrasonicLayout(SC.car); PER.usRng = PC.mulberry32(23 + UI.seed); PER.readings = null;
  PER.W = null; PER.Walt = null; PER.last = null; PER.lastUs = null; PER.layout = null; PER.planGoal = null;
  clearGroup(perceptGroup);
  drawVision(); renderPerMeta();
}
// Sensor frames while searching: camera or depth every 25 cm of travel, ultrasonic every
// 8 cm (about 15 readings a second at walking pace). The ultrasonic sensors keep running
// afterwards for the distance display.
function perceiveStep(force, live) {
  const p = S.pose;
  let changed = false;
  if (hasUs() && (force || !PER.lastUs || Math.hypot(p.x - PER.lastUs.x, p.y - PER.lastUs.y) >= 0.08 || Math.abs(PC.wrap(p.th - PER.lastUs.th)) > 0.02)) {
    PER.lastUs = { x: p.x, y: p.y, th: p.th };
    PER.readings = PV.ultrasonicEcho(PER.usLayout, p, SC.obstacles, SC.parked.length, PER.usRng, 1);
    PER.rid = (PER.rid || 0) + 1;
    if (!S.detected) {
      PER.us.update(PER.readings, { ...p });
      if (PER.leftUs) {
        const q = PER.readings.find(r => r.id === 'sideL');
        if (q) PER.leftUs.samples.push(PV.reflectSideEcho(q));
        PER.leftUs.frames++;
      }
      changed = true;
    }
  }
  if (live && (hasCam() || hasMirror()) && PER.tracker) {
    // live: the camera frame asked for earlier, if the GPU has it, then perhaps ask for the next
    const got = senseCollect();
    if (got && (!S.detected || (!got.left && PER.tracker.lock))) {
      got.tracker.update(got.frame, got.left ? PV.reflectPose(got.pose) : got.pose);
      if (EXPLORE) showCloud();
      changed = true;
    }
    if (!SENSE_ASYNC.pend) {
      const distance = q => q ? Math.hypot(p.x - q.x, p.y - q.y) : Infinity;
      const right = (!S.detected || PER.tracker.lock) && (force || distance(PER.last) >= 0.25);
      const left = PER.leftTracker && !S.detected && (force || distance(PER.leftLast) >= 0.25);
      if (left && (!right || distance(PER.leftLast) > distance(PER.last))) {
        PER.leftLast = { ...p };
        senseCameraLater({ ...p }, surroundCams[2], PER.leftTracker, true);
      } else if (right) {
        PER.last = { ...p };
        senseCameraLater({ ...p }, hasMirror() ? surroundCams[3] : undefined);
      }
    }
  } else if (PER.tracker && (!S.detected || PER.tracker.lock) && (force || !PER.last || Math.hypot(p.x - PER.last.x, p.y - PER.last.y) >= 0.25)) {
    PER.last = { x: p.x, y: p.y, th: p.th };
    PER.tracker.update(hasMirror() ? senseCamera(null, surroundCams[3]) : hasCam() ? senseCamera() : senseDepth(), { ...p });
    if (PER.leftTracker && !S.detected) {
      PER.leftTracker.update(senseCamera(null, surroundCams[2], true), PV.reflectPose(p));
      PER.leftLast = { ...p };
    }
    if (EXPLORE) showCloud();
    changed = true;
  }
  if (!changed) return;
  if (S.detected) { applyRefinement(); drawVision(); renderPerMeta(); return; }
  const det = fuse();
  if (det) { perceivedWorld(det); buildPercept(); }
  drawVision(); renderPerMeta();
}
// Camera + ultrasonic: the camera gives the painted geometry and the kerb, the side
// sensor the true ends of a gap between cars (kerbside) and which bay is really free.
function fuse() {
  const c = PER.tracker && PER.tracker.result.ok ? PER.tracker.result : null;
  const u = PER.us && PER.us.result.ok ? PER.us.result : null;
  if (UI.sense !== 'camultra' && UI.sense !== 'surround') return c || u;
  // surround: kerbside the mirror camera decides that there is a gap and where, the echoes give
  // its ends; bays the side sensor says which bay is free (the cars' noses echo; a plain black
  // car can fool the camera's motion cue) and the camera gives that bay's painted geometry
  if (UI.sense === 'surround' && SC.id === 'perpendicular') {
    if (!u || u.kind !== 'perpendicular' || !PER.tracker.bayAt) return null;
    const m = PV.fromF(u.F, (u.s0 + u.s1) / 2, u.tFront - 1), b = PER.tracker.bayAt(m.x, m.y);
    return b ? Object.assign(b, { fused: true }, echoRows(u, b)) : null;
  }
  if (UI.sense === 'surround' && (!c || !u)) return c;
  if (UI.sense === 'camultra' && u && u.kind === 'perpendicular' && PER.tracker.bayAt) {
    // the echo found the free bay: take its painted lines from the camera
    const m = PV.fromF(u.F, (u.s0 + u.s1) / 2, u.tFront - 1), b = PER.tracker.bayAt(m.x, m.y);
    if (b) return Object.assign(b, { fused: true }, echoRows(u, b));
  }
  if (!c || !u) return c || u;
  const uMid = PV.fromF(u.F, (u.s0 + u.s1) / 2, u.tFront), cMid = PV.toF(c.F, uMid.x, uMid.y).s;
  if (Math.abs(cMid - (c.s0 + c.s1) / 2) > 1.5) return UI.sense === 'surround' ? c : u;   // they disagree on where: the camera (surround) or the echo
  if (c.kind === 'parallel') {
    // ends and the parked cars' side line from the echoes, kerb and lane from the camera
    const a = PV.fromF(u.F, u.s0, u.tFront), b = PV.fromF(u.F, u.s1, u.tFront);
    const tSide = Math.min(c.tFront, PV.toF(c.F, a.x, a.y).t + 0.05);
    // The camera's kerb (a brightness step) against the echoes' (the parked cars' side line
    // minus a typical width and kerb gap, good to about 15 cm): far apart means the camera
    // took another step for the kerb, and the echoes' estimate is used.
    const k = PV.fromF(u.F, (u.s0 + u.s1) / 2, u.tKerb), uKerb = PV.toF(c.F, k.x, k.y).t;
    const kerb = Math.abs(c.tKerb - uKerb) > 0.35 ? { tKerb: uKerb, tGoal: uKerb + 0.3 + SC.car.width / 2, kerbFrom: 'echoes' } : {};
    return Object.assign({}, c, { s0: PV.toF(c.F, a.x, a.y).s, s1: PV.toF(c.F, b.x, b.y).s, tFront: tSide, fused: true }, kerb);
  }
  return Object.assign({}, c, { fused: true }, c.kind === 'perpendicular' ? echoRows(u, c) : {});
}
// Bays: the side sensors trace the parked cars' noses (right) and the row across the aisle
// (left). The painted line ends only say where the bays begin; the cars stand 1 to 2 m
// further in, and a long vehicle needs that room to swing in. The neighbours' blocks end at
// the most protruding nose near the space (plus 15 cm), the far side at the nearest echo
// across the aisle, each only where it gives more room than the paint.
function echoRows(u, c) {
  const at = (t, s) => { const q = PV.fromF(u.F, s, t); return PV.toF(c.F, q.x, q.y).t; }, mid = (u.s0 + u.s1) / 2, o = {};
  if (u.rowT >= -1e9) { const t = at(u.rowT, mid) + 0.15; if (t < c.tFront) o.tRow = t; }
  if (u.oppSeen) { const t = at(u.tOpp, mid); if (t > c.tOpp) o.tOpp = t; }
  if (u.noses) o.noses = u.noses;          // world coordinates: the same for the camera's frame
  return o;
}
// Parking has begun (the plan is on the screen): the rear camera locks on the bay it found
// and keeps measuring it (UI.refine; bays only).
function lockPerception() {
  if (UI.refine && PER.W && PER.tracker && PER.tracker.lockOn) PER.tracker.lockOn(PER.W.det);
  buildTarget();
}
// The camera's latest measurement of the locked bay: the world model follows it, and the
// plan is checked against it when the current step ends (finishStep, onManualStop).
function applyRefinement() {
  const r = PER.tracker && PER.tracker.refined;
  if (!r || !PER.W || !PER.tracker.lock) return;
  const echoes = PER.W.obstacles.filter(o => o.echo);
  if (r.noses === undefined && PER.W.det && PER.W.det.noses) r.noses = PER.W.det.noses;   // the side sensor's noses (world coordinates)
  PER.W = keepSide(PV.worldModel(r, SC.car, { nose: !!SC.nose }));
  PER.W.obstacles.push(...echoes);
  const g = PER.planGoal, e = g ? PC.goalError(PER.W.goal, g) : null;
  if (e && (Math.hypot(e.lateral, e.along) > 0.04 || Math.abs(e.heading) > 1 * DEG)) {
    S.modelChanged = true;
    S.changeNote = `The camera measured the bay from closer: ${Math.round(100 * Math.hypot(e.lateral, e.along))} cm from where it was planned`;
    if (!UI.manual && S.phase === 'drive') refineStop();
  }
  buildPercept();
}
// Auto driver, mid-step: the bay moved in the model. Keep the wheel and move the stop point
// along the arc being driven so that the rest still ends in the bay (PC.adaptStep, a few ms;
// at most one step more than planned). Otherwise the step runs on and finishStep decides.
function refineStop() {
  const dir = Math.sign(S.exec.s), rem = Math.abs(S.exec.s) - S.done, after = S.segs.length - S.stepIdx - 1;
  const a = PC.adaptStep(S.pose, S.exec.k, dir, WM().goal, WM().obstacles, SC.car,
    { maxSteps: Math.min(3, after + 1), dPlanned: rem, dMin: Math.max(0.1, S.v * S.v / (2 * ACC) + 0.05), margin: 0.10 });
  if (!a.ok) return;
  const steer = S.desc[S.stepIdx].steer, L = S.done + a.d;
  S.exec = { k: S.exec.k, s: dir * L };
  S.segs = S.segs.slice(0, S.stepIdx).concat([{ k: S.exec.k, s: dir * L }], a.segs);
  S.desc = PC.describe(S.segs, SC.car); S.desc[S.stepIdx].steer = steer; S.desc[S.stepIdx].adjusted = true;
  S.modelChanged = false; PER.planGoal = { ...WM().goal };
  S.note = `${S.changeNote}: stop point moved ${Math.abs(a.d - rem).toFixed(2)} m ${a.d < rem ? 'earlier' : 'later'}.`;
  rebuildOverlay(); renderList();
}
// The world model changed while parking (a parking-sensor echo, or the camera refined the
// bay): the rest of the plan is kept if it is still clear and still ends well parked.
function restStillGood() {
  const rest = restSegs();
  let q = S.pose;
  for (const sg of rest) q = PC.advance(q, sg.k, sg.s);
  return PC.parkedWell(q, WM().goal) && (!rest.length || PC.pathFree(S.pose, rest, SC.car, WM().obstacles, S.plan && S.plan.relaxed ? 0.05 : 0.10, 0.05));
}
// What is left of the plan from where the car stands (you drive: stopped part-way into a step).
function restSegs() {
  const rest = S.segs.slice(S.stepIdx);
  if (UI.manual && rest.length && S.done > 0) {
    const c = rest[0], left = Math.abs(c.s) - S.done;
    if (left < 0.05) rest.shift(); else rest[0] = { k: c.k, s: Math.sign(c.s) * left };
  }
  return rest;
}
// A new plan for a changed world model. When there is none from here but the rest of the old
// plan is still clear, it is kept: the car still parks, as well as the old plan allows.
// Before that, the next step's wheel and direction are kept and only its length and the
// steps after it are re-solved (PC.adaptStep, which also accepts ending comfortably parked).
function replanOrKeep() {
  const keep = { plan: S.plan, segs: S.segs, desc: S.desc, stepIdx: S.stepIdx, approach: S.approach }, rest = restSegs();
  if (replan(false)) return true;
  const nx = rest[0];
  const a = nx ? PC.adaptStep(S.pose, nx.k, Math.sign(nx.s), WM().goal, WM().obstacles, SC.car, { maxSteps: Math.min(3, rest.length), dPlanned: Math.abs(nx.s), margin: 0.10 }) : null;
  const segs = a && a.ok ? [{ k: nx.k, s: Math.sign(nx.s) * a.d }].concat(a.segs)
    : rest.length && PC.pathFree(S.pose, rest, SC.car, WM().obstacles, 0.10, 0.05) ? rest : null;
  if (!segs) return false;
  Object.assign(S, keep, { stepStart: { ...S.pose }, modelChanged: false, done: 0 });
  S.segs = S.segs.slice(0, S.stepIdx).concat(segs); S.desc = PC.describe(S.segs, SC.car);
  PER.planGoal = { ...WM().goal };
  S.note = S.changeNote + (segs === rest ? ': no better plan from here, carrying on with this one.' : ': the next step adjusted.');
  buildMarker();
  return true;
}

// The front and rear parking sensors against the world model while parking (ultrasonic
// modes). The model is frozen when the plan is made; an echo under 0.6 m that is more than
// 15 cm closer than the model predicts means the model is wrong there. The echo goes into
// the model as an arc of small boxes across the beam (an echo gives the range, not the
// bearing), so the next plan keeps clear of it. (The side sensors are left out: they mostly
// see the kerb, whose echo-based estimate is rough, and only added moves.) Returns true
// when the model changed.
function echoCheck(dir) {
  if (!dir || !hasUs() || !PER.readings || !PER.W || PER.echoRid === PER.rid) return false;
  PER.echoRid = PER.rid;
  const W = PER.W, pred = PV.ultrasonicEcho(PER.usLayout, S.pose, W.obstacles, W.obstacles.length, null, 0);
  let changed = false;
  PER.readings.forEach((q, i) => {
    if (!(q.rear || q.front) || q.r === null || q.r > 0.6 || q.r > (pred[i].r === null ? Infinity : pred[i].r) - 0.15) return;
    const half = 0.8 * PER.usLayout[i].half;
    for (let a = -half; a <= half + 1e-9; a += half / 2) {
      const c = Math.cos(a), s = Math.sin(a), x = q.x + q.r * (q.ux * c - q.uy * s), y = q.y + q.r * (q.ux * s + q.uy * c);
      if (W.obstacles.some(o => o.echo && Math.hypot(o.cx - x, o.cy - y) < 0.1)) continue;
      W.obstacles.push({ cx: x, cy: y, th: 0, hx: 0.06, hy: 0.06, echo: true });
      changed = true;
    }
  });
  if (changed) { S.modelChanged = true; S.changeNote = 'The parking sensor found something closer than expected'; buildPercept(); }
  return changed;
}
// A kerbside world model with the car ahead's end buffered (see worldModel) can leave a tight
// gap without a plan: then plan on the measured ends, keeping the echoes found since.
// Returns true when the model changed.
function unbufferWM() {
  if (!PER.W || !PER.W.buffered) return false;
  const echoes = PER.W.obstacles.filter(o => o.echo);
  PER.W = keepSide(PV.worldModel(PER.W.det, SC.car, { noBuffer: true, nose: !!SC.nose }));
  if (PER.Walt) PER.Walt = keepSide(PV.worldModel(PER.Walt.det, SC.car, { noBuffer: true, nose: !SC.nose }));
  PER.W.obstacles.push(...echoes);
  buildPercept();
  return true;
}
// Perceived slot (cyan) and obstacle boxes (orange) in the outside views.
function buildPercept() {
  clearGroup(perceptGroup);
  const W = PER.W;
  if (!W) return;
  if (!DEMO || EXPLORE) for (const o of W.obstacles) perceptGroup.add(rectOutline(o.cx, o.cy, o.th, o.hx, o.hy, 0.1, 0xfb923c, 0.6));
  perceptGroup.add(rectOutline(W.slot.cx, W.slot.cy, W.slot.th, W.slot.hx, W.slot.hy, 0.16, 0x38bdf8, 0.95));
  buildTarget();
}
// Where the car will stand (the goal pose's outline): part of the rear camera's overlay, so
// it is the perceived goal, and it moves when the camera refines the bay.
function buildTarget() {
  clearGroup(overlayStatic);
  const W = WM();
  if (!W || !W.goal) return;
  const gb = PC.carBox(W.goal, SC.car);
  overlayStatic.add(rectOutline(gb.cx, gb.cy, gb.th, gb.hx + 0.05, gb.hy + 0.05, 0.06, 0xffffff, 0.75));
}
function renderPerMeta() {
  const el = $('perMeta');
  if (!el) return;
  if (UI.sense === 'exact') { el.textContent = 'Sensor: exact. The slot and the obstacles come from the simulator.'; return; }
  const name = { camera: 'Camera (classic CV)', camultra: 'Camera + ultrasonic', surround: 'Mirror camera + ultrasonic', ultra: 'Ultrasonic', depth: 'Depth camera', lidar: 'LiDAR' }[UI.sense];
  const tr = PER.tracker || PER.us, r = tr ? tr.result : null;
  const cal = calText() + (PER.report ? ' Space reported (pink in the tile).' : '');
  if (!PER.W) { el.textContent = `${name}: ${r && r.reason ? r.reason : 'waiting for the first frame'} (${tr ? tr.frames : 0} frames${r && r.ms ? ', ' + r.ms.toFixed(0) + ' ms per frame' : ''}).` + cal; return; }
  const e = PC.goalError(PER.W.goal, SC.goal), rf = PER.W.det.refined;
  el.textContent = `${name}: space found. Against the true slot (simulator check): ${Math.abs(e.lateral * 100).toFixed(0)} cm sideways, `
    + `${Math.abs(e.along * 100).toFixed(0)} cm in depth, ${Math.abs(e.heading / DEG).toFixed(1)} deg; ${(r.ms || 0).toFixed(0)} ms per frame.`
    + (rf ? ` Refined while parking: ${rf.used} of ${rf.frames} frames measured the bay's lines.` : '') + cal;
}
// The camera pitch the detector assumes, when it is not the true one.
function calText() {
  if (!hasCam() || !UI.mountErr) return '';
  const truth = SC.car.camPitch / DEG;
  return ` Camera pitch assumed ${(truth + UI.mountErr).toFixed(1)} deg (true ${truth.toFixed(1)}).`;
}
// The detector's view, drawn in the car frame as seen from above (car at the top,
// behind it downward): camera = the bird's-eye image, red where the ground-consistency
// test sees something raised, yellow paint; depth = obstacle cells (white) and seen
// ground (grey). Overlaid: the perceived space (cyan) and the true one (dashed).
const visEl = EXPLORE ? $('cvExScan') : DEMO ? $('cvScan') : $('cvVision'), visCtx = visEl.getContext('2d');
let visBuf = null;
function drawVision() {
  const on = UI.sense !== 'exact';
  $('vSide').classList.toggle('vis', on);
  $('sideLabel').textContent = !on ? 'Side (fixed)' : hasCam() ? "Camera bird's-eye: what the detector sees" + (hasUs() ? ', with echoes' : '')
    : UI.sense === 'ultra' ? 'Ultrasonic: echoes from above' : 'Depth camera: obstacles from above';
  if (!on || !SC || hasMirror()) return;          // (the mirror camera's findings are drawn in the top view)
  const cw = Math.max(16, visEl.clientWidth), ch = Math.max(16, visEl.clientHeight);
  if (visEl.width !== cw || visEl.height !== ch) { visEl.width = cw; visEl.height = ch; }
  const ctx = visCtx;
  ctx.fillStyle = '#05080d'; ctx.fillRect(0, 0, cw, ch);
  const tr = PER.tracker || PER.us;
  if (!tr || !tr.pose) { ctx.fillStyle = '#94a3b8'; ctx.font = '12px system-ui'; ctx.fillText('waiting for the first frame', 10, 20); return; }
  const g = tr.grid || PER.layout || (PER.layout = PV.ipmGrid(PV.cameraModel(SC.car)));
  if (!visBuf || visBuf.width !== g.ny || visBuf.height !== g.nx) {
    visBuf = document.createElement('canvas'); visBuf.width = g.ny; visBuf.height = g.nx;
    visBuf.img = visBuf.getContext('2d').createImageData(g.ny, g.nx);     // every pixel is rewritten each time
  }
  const bctx = visBuf.getContext('2d'), id = visBuf.img, d = id.data, P = tr.pose;
  const c = Math.cos(P.th), sn = Math.sin(P.th);
  const blank = !tr.ev && !tr.ip, cam = hasCam(), ip = tr.ip, cons = tr.cons, mask = tr.paint ? tr.paint.mask : null;
  for (let i = 0; i < g.nx; i++) for (let j = 0; j < g.ny; j++) {
    const k = i * g.ny + j, o = 4 * k;
    let r = 12, gg = 16, b = 22;
    if (blank) { /* ultrasonic only: dark background */ }
    else if (cam) {
      const L = ip.lum[k];
      if (L >= 0) {
        r = ip.rgb[3 * k]; gg = ip.rgb[3 * k + 1]; b = ip.rgb[3 * k + 2];
        const v = cons ? cons[k] : NaN;
        if (v > 16) { r = r * 0.35 + 230 * 0.65; gg *= 0.35; b *= 0.35; }
        if (mask && mask[k]) { r = 255; gg = 220; b = 60; }
      }
    } else {
      const q = g.at(i, j), e = tr.ev.idx(P.x + q.x * c - q.y * sn, P.y + q.x * sn + q.y * c);
      if (e >= 0 && tr.ev.obs[e] > 0) {
        const occ = tr.ev.hit[e] >= 2 && tr.ev.hit[e] >= 0.5 * tr.ev.obs[e];
        if (occ) { r = 235; gg = 238; b = 242; } else { r = 52; gg = 60; b = 70; }
      }
    }
    d[o] = r; d[o + 1] = gg; d[o + 2] = b; d[o + 3] = 255;
  }
  bctx.putImageData(id, 0, 0);
  // fit the grid (ny wide, nx tall) into the tile, keeping the aspect
  const sc = Math.min(cw / g.ny, ch / g.nx), ox = (cw - g.ny * sc) / 2, oy = (ch - g.nx * sc) / 2;
  ctx.imageSmoothingEnabled = true;
  ctx.drawImage(visBuf, ox, oy, g.ny * sc, g.nx * sc);
  const toPx = (wx, wy) => {
    const x = (wx - P.x) * c + (wy - P.y) * sn, y = -(wx - P.x) * sn + (wy - P.y) * c;
    return [ox + (g.y1 - y) / g.res * sc, oy + (g.x1 - x) / g.res * sc];
  };
  const poly = (b, stroke, w, dash) => {
    const bc = Math.cos(b.th), bs = Math.sin(b.th);
    ctx.beginPath();
    [[-1, -1], [1, -1], [1, 1], [-1, 1]].forEach(([u, v], n) => {
      const pt = toPx(b.cx + u * b.hx * bc - v * b.hy * bs, b.cy + u * b.hx * bs + v * b.hy * bc);
      if (n) ctx.lineTo(pt[0], pt[1]); else ctx.moveTo(pt[0], pt[1]);
    });
    ctx.closePath(); ctx.setLineDash(dash || []); ctx.lineWidth = w; ctx.strokeStyle = stroke; ctx.stroke(); ctx.setLineDash([]);
  };
  ctx.save();
  ctx.beginPath(); ctx.rect(ox, oy, g.ny * sc, g.nx * sc); ctx.clip();
  if (PER.W) {
    for (const o of PER.W.obstacles) poly(o, 'rgba(251,146,60,.7)', 1);
    poly(PER.W.slot, '#38bdf8', 2.5);
  }
  if (!DEMO) poly(SC.slot, 'rgba(255,255,255,.75)', 1.2, [4, 4]);
  if (PER.report) { const q = toPx(PER.report.x, PER.report.y); ctx.fillStyle = '#f472b6'; ctx.beginPath(); ctx.arc(q[0], q[1], 4, 0, 2 * Math.PI); ctx.fill(); }
  if (PER.us) {
    // echo points of the side sensors (on the beam axis), and the latest beams
    ctx.fillStyle = '#4ade80';
    for (const q of PER.us.samples) if (q.r !== null) { const pt = toPx(q.x + q.ux * q.r, q.y + q.uy * q.r); ctx.fillRect(pt[0] - 1, pt[1] - 1, 2.5, 2.5); }
    for (const q of PER.us.left) { const pt = toPx(q.x, q.y); ctx.fillRect(pt[0] - 1, pt[1] - 1, 2.5, 2.5); }
    if (PER.readings) for (const q of PER.readings) {
      const a = toPx(q.x, q.y), b = toPx(q.x + q.ux * (q.r || q.max), q.y + q.uy * (q.r || q.max));
      ctx.strokeStyle = q.r !== null ? 'rgba(74,222,128,.8)' : 'rgba(148,163,184,.35)'; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    }
  }
  ctx.restore();
  // the car's rear edge at the top
  ctx.fillStyle = 'rgba(255,255,255,.85)';
  const cp = toPx(P.x - (SC.car.rearOverhang) * c, P.y - SC.car.rearOverhang * sn);
  ctx.fillRect(cp[0] - SC.car.width / 2 / g.res * sc, oy - 3, SC.car.width / g.res * sc, 3);
  if (DEMO) return;      // the demo has its legend under the image
  // legend in the free space beside the image
  const lx = ox + g.ny * sc + 10, lines = PER.W ? ['found (cyan)', 'true slot (dashed)', 'obstacles (orange)'] : [tr.result.reason || ''];
  if (hasCam()) lines.push('red: raised', 'yellow: paint'); else if (UI.sense === 'depth') lines.push('white: obstacle', 'grey: ground');
  if (hasUs()) lines.push('green: echoes');
  ctx.font = '11px system-ui'; ctx.fillStyle = '#cbd5e1';
  lines.forEach((t, i) => ctx.fillText(t, lx < cw - 60 ? lx : 6, (lx < cw - 60 ? oy + 34 : ch - 8 - 14 * (lines.length - 1)) + 14 * i));
}

// ----------------------------------------------------------------------------------
// Detection: the rear camera "sees" the free space once the whole slot is inside its
// image (all four corners, within 14 m). In "exact" mode perception is assumed (ground
// truth); otherwise the perceived world model decides (see perceiveStep).
// ----------------------------------------------------------------------------------
function placeCarCams() {
  const p = S.pose, c = Math.cos(p.th), s = Math.sin(p.th), car = SC.car;
  const camH = car.camHeight, back = car.rearOverhang + 0.04, pitch = car.camPitch;
  rearCam.position.copy(v3(p.x - back * c, p.y - back * s, camH)); rearCam.up.set(0, 1, 0);
  rearCam.lookAt(v3(p.x - (back + Math.cos(pitch)) * c, p.y - (back + Math.cos(pitch)) * s, camH - Math.sin(pitch)));
  const fwd = car.wheelbase + car.frontOverhang + 0.04, fH = 0.62, fp = 14 * DEG;
  frontCam.position.copy(v3(p.x + fwd * c, p.y + fwd * s, fH)); frontCam.up.set(0, 1, 0);
  frontCam.lookAt(v3(p.x + (fwd + Math.cos(fp)) * c, p.y + (fwd + Math.cos(fp)) * s, fH - Math.sin(fp)));
  // the surround cameras: (x, y) in the car frame, height, the way they look (car frame), pitch
  // down; the mirror ones as mirrorMount
  const mL = mirrorMount(car, 1), mR = mirrorMount(car, -1);
  [[fwd, 0, fH, 0, 40], [-back, 0, camH, Math.PI, 40], [mL.x, mL.y, mL.H, mL.yaw, 50], [mR.x, mR.y, mR.H, mR.yaw, 50]].forEach(([x, y, z, yaw, pd], i) => {
    const cam = surroundCams[i], ox = p.x + x * c - y * s, oy = p.y + x * s + y * c, a = p.th + yaw, cp = Math.cos(pd * DEG);
    cam.position.copy(v3(ox, oy, z)); cam.up.set(0, 1, 0);
    cam.lookAt(v3(ox + Math.cos(a) * cp, oy + Math.sin(a) * cp, z - Math.sin(pd * DEG)));
  });
}

function slotVisible() {
  placeCarCams();
  rearCam.aspect = 16 / 9; rearCam.updateProjectionMatrix(); rearCam.updateMatrixWorld();
  const sl = SC.slot, c = Math.cos(sl.th), s = Math.sin(sl.th);
  const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([u, w]) => ({ x: sl.cx + u * sl.hx * c - w * sl.hy * s, y: sl.cy + u * sl.hx * s + w * sl.hy * c }));
  corners.sort((A, B) => Math.abs(A.y - SC.lane.y) - Math.abs(B.y - SC.lane.y));
  const pts = [corners[0], corners[1], { x: sl.cx, y: sl.cy }];
  let inside = 0;
  for (const q of pts) {
    const P = v3(q.x, q.y, 0.02);
    const cs = P.clone().applyMatrix4(rearCam.matrixWorldInverse);
    if (cs.z > -0.3) continue;
    const n = P.project(rearCam);
    if (Math.abs(n.x) < 0.97 && Math.abs(n.y) < 0.97) inside++;
  }
  const d = rearCam.position.distanceTo(v3(sl.cx, sl.cy, 0));
  return inside === pts.length && d < 14;
}

// Called when reverse is selected (auto driver: after stopping; you: pressing S while stopped).
function tryDetect() {
  if (!S.found && !spaceFound()) return false;
  S.detected = true; S.fade = 0; buildMarker();
  lockPerception();
  planAtStop();
  return true;
}

// The scenario's other way into the space (back in or nose in) becomes its goal, and back.
function otherWay() {
  const a = SC.alt;
  SC.alt = { nose: SC.nose, goal: SC.goal, approach: SC.approach };
  Object.assign(SC, a);
  if (PER.W && PER.Walt) [PER.W, PER.Walt] = [PER.Walt, PER.W];
}
// The other way wins when the car already stands parked that way, or it parks in fewer steps,
// or in as many steps on under three quarters of the way: a small saving does not change what
// was chosen.
const WAY_MS = 700;
const wayBetter = (q, p) => q.ok && (!q.segs.length || !p.ok || q.steps < p.steps || (q.steps === p.steps && q.length < 0.75 * p.length));

// Plan from the current pose. With approach search (first plan after detection, and every
// stop when you drive) the chain may begin with a straight move to the best start point.
function replan(initial) {
  S.modelChanged = false;
  const useAp = initial || (UI.manual && !S.started);
  // You drive: either way into the space will do, so the other way is planned too and taken
  // when it is clearly better (wayBetter). Driven past the space, that is often backing in.
  // Each way then gets a shorter budget, so the stop does not freeze the page for long.
  const both = UI.manual && SC.alt && (WM() === SC || !!PER.Walt);
  const o = both ? { timeBudgetMs: WAY_MS, approachBudgetMs: WAY_MS } : undefined;
  const run = () => useAp ? PC.planApproach(S.pose, WM().goal, WM().obstacles, SC.car, WM().approach, o)
    : PC.plan(S.pose, WM().goal, WM().obstacles, SC.car, o);
  let p = run();
  if (!p.ok && unbufferWM()) p = run();
  if (both && !(p.ok && !p.segs.length)) {
    otherWay();
    const q = run();
    if (wayBetter(q, p)) { p = q; buildTarget(); syncDemo(); } else otherWay();
  } else if (!UI.manual && p.ok && p.segs.length > 4 && SC.alt && (WM() === SC || !!PER.Walt)) {
    // the auto driver: more than four moves the chosen way (nose in, with the space found only
    // once the car was beside it, first backs up past it); a driver would back in instead, and so
    // does the auto driver when that saves two moves or more (the switch shows the way taken)
    otherWay();
    const q = useAp ? PC.planApproach(S.pose, WM().goal, WM().obstacles, SC.car, WM().approach, { timeBudgetMs: WAY_MS, approachBudgetMs: WAY_MS })
      : PC.plan(S.pose, WM().goal, WM().obstacles, SC.car, { timeBudgetMs: WAY_MS });
    if (q.ok && q.segs.length && q.segs.length <= p.segs.length - 2) { p = q; buildTarget(); syncDemo(); } else otherWay();
  } else if (!p.ok && SC.alt && (WM() === SC || !!PER.Walt)) {
    // the auto driver: no plan the chosen way (the cameras found a kerbside gap only once past
    // it, too late to drive in nose first): the other way, if it parks
    otherWay();
    const q = run();
    if (q.ok) { p = q; buildTarget(); syncDemo(); } else otherWay();
  }
  S.plan = p; PER.planGoal = { ...WM().goal };
  if (initial) S.firstSteps = p.ok ? p.segs.length : 0;
  S.stepIdx = 0; S.stepStart = { ...S.pose }; S.done = 0; S.adaptAt = null;
  if (!p.ok || !p.segs.length) { S.segs = []; S.desc = []; S.approach = false; buildMarker(); return p.ok; }
  S.segs = p.segs; S.desc = PC.describe(p.segs, SC.car, S.wheelDeg);
  S.approach = !!p.approachS && p.segs.length > 1;
  if (S.approach) S.desc[0].approach = true;
  if (!initial) S.replans++;
  buildMarker();
  return true;
}

// Space found while driving: the best place to stop, searched only ahead of the car (it is
// moving and cannot stop where it is). Shown as a stop line and car outline in the scene, and
// as "Keep driving forward X m" in the rear camera.
function planStopPoint(decel) {
  S.stopAt = null; S.stopPlan = null;
  if (!WM()) return;
  const c = Math.cos(S.pose.th);
  const need = S.v * S.v / (2 * decel) + 0.6;
  if (c > 0.9) {
    const xMin = Math.max(WM().approach.xMin, S.pose.x + need * c);
    if (xMin < WM().approach.xMax) {
      const p = PC.planApproach(S.pose, WM().goal, WM().obstacles, SC.car, { xMin, xMax: WM().approach.xMax }, { skipDirect: true });
      const undo = p.ok && p.segs[1] && Math.abs(p.segs[1].k) < 1e-6 && p.segs[1].s < 0;
      // The approach can merge with a straight first step of the plan: stop where that ends.
      const s0 = p.ok && Math.abs(p.segs[0].k) < 1e-6 && p.segs[0].s > 0 ? p.segs[0].s : p.approachS;
      if (p.ok && p.approachS > 0 && !undo) { S.stopAt = PC.advance(S.pose, 0, s0); S.stopPlan = Object.assign(p, { approachS: s0, goal: { ...WM().goal } }); }
    }
  }
  // what the driver watches for on the way there (the stop point's reference point)
  S.stopCue = S.stopPlan ? PC.cues(PC.describe(S.stopPlan.segs, SC.car, 0), S.stopPlan.segs, 0, S.pose, SC.car, cueScene())[0] : null;
  buildMarker();
}
// Stopped at (or near) the stop point shown when the space was found: use the chain that was
// planned for it then, re-solved from the exact stopping pose; elsewhere, plan afresh.
function planAtStop() {
  const at = S.stopAt;
  S.stopInfo = at ? { dist: Math.hypot(S.pose.x - at.x, S.pose.y - at.y), dth: PC.wrap(S.pose.th - at.th) / DEG, used: false } : null;
  // (the space measured again since, by the side sensor or the camera: plan afresh)
  const moved = S.stopPlan && S.stopPlan.goal && (e => Math.hypot(e.lateral, e.along) > 0.05)(PC.goalError(WM().goal, S.stopPlan.goal));
  if (S.stopPlan && at && !moved && Math.hypot(S.pose.x - at.x, S.pose.y - at.y) < 0.25 && Math.abs(PC.wrap(S.pose.th - at.th)) < 2 * DEG) {
    const tail = S.stopPlan.segs.slice(1).map(sg => ({ k: sg.k, s: sg.s }));
    S.plan = Object.assign({}, S.stopPlan, { segs: tail, steps: tail.length, approachS: 0 }); PER.planGoal = { ...WM().goal };
    S.firstSteps = tail.length;
    S.segs = tail; S.desc = PC.describe(tail, SC.car, S.wheelDeg);
    S.stepIdx = 0; S.stepStart = { ...S.pose }; S.done = 0; S.approach = false; S.adaptAt = null;
    if (tail.length) reanchorNext();
    // The chain must still be collision-free from where the car actually stands.
    if (PC.pathFree(S.pose, S.segs, SC.car, WM().obstacles, S.plan.relaxed ? 0.05 : 0.10, 0.05)) { S.stopInfo.used = true; buildMarker(); return true; }
    S.stopInfo.blocked = true;
  }
  return replan(true);
}
function stopRemaining() {
  if (!S.stopAt) return 0;
  return (S.stopAt.x - S.pose.x) * Math.cos(S.pose.th) + (S.stopAt.y - S.pose.y) * Math.sin(S.pose.th);
}
function buildMarker() {
  clearGroup(marker);
  if (S.found && !S.detected && S.stopAt) {
    const b = PC.carBox(S.stopAt, SC.car), c = Math.cos(b.th), sn = Math.sin(b.th);
    marker.add(rectOutline(b.cx, b.cy, b.th, b.hx, b.hy, 0.07, 0x4ade80, 0.9));
    // solid stop line across the lane at the front bumper
    const fx = b.cx + b.hx * c, fy = b.cy + b.hx * sn, w = SC.car.width + 0.8;
    const geo = new THREE.PlaneGeometry(0.22, w).rotateX(-Math.PI / 2);
    const mat = new THREE.MeshBasicMaterial({ color: 0x4ade80, transparent: true, opacity: 0.95, depthWrite: false });
    mat.userData.own = true;
    const bar = new THREE.Mesh(geo, mat); bar.position.copy(v3(fx + 0.11 * c, fy + 0.11 * sn, 0.03)); bar.rotation.y = b.th; bar.renderOrder = 6;
    marker.add(bar);
    const t = textSprite('Stop here', '#4ade80'); t.position.copy(v3(fx, fy, 1.6)); marker.add(t);
    return;
  }
  if (!S.approach || !S.segs.length) return;
  const sp = PC.advance(S.stepStart, S.segs[0].k, S.segs[0].s);
  const b = PC.carBox(sp, SC.car);
  marker.add(rectOutline(b.cx, b.cy, b.th, b.hx, b.hy, 0.08, 0xffffff, 0.95));
  const s = textSprite('Start here', '#ffffff');
  s.position.copy(v3(b.cx, b.cy, 1.7));
  marker.add(s);
}

function placeEgo() {
  const p = S.pose;
  EGO.root.position.copy(v3(p.x, p.y));
  EGO.root.rotation.y = p.th;
  // Ackermann front wheels from the current curvature.
  const L = SC.car.wheelbase, t = SC.car.track, k = S.k;
  EGO.wheels.fl.pivot.rotation.y = Math.atan(L * k / (1 - k * t / 2));
  EGO.wheels.fr.pivot.rotation.y = Math.atan(L * k / (1 + k * t / 2));
  for (const w of Object.values(EGO.wheels)) w.spin.rotation.z = -S.roll / SC.car.wheelRadius;
  const cur = S.segs[S.stepIdx];
  const reversing = UI.manual ? S.v < -0.01 || S.phase === 'detect'
    : ((S.phase === 'drive' && S.exec && S.exec.s < 0) || (S.phase === 'steer' && cur && cur.s < 0) || S.phase === 'detect');
  const braking = UI.manual ? Math.abs(S.v) < 0.05 || keys.has(' ') : (S.phase !== 'drive' && S.phase !== 'cruise') || S.v < 0.15;
  EGO.revMat.emissive.setHex(reversing ? 0xffffff : 0x000000);
  EGO.revMat.emissiveIntensity = 1.5;
  for (const l of [EGO.lamps.tailL, EGO.lamps.tailR, EGO.lamps.tailC]) if (l) { l.material.emissive.setHex(braking ? 0xff1010 : 0x4a0000); l.material.emissiveIntensity = braking ? 1.6 : 1; }
}

// ----------------------------------------------------------------------------------
// Auto driver: searches along the street, stops when the space is behind it, selects
// reverse (detection), then follows the instructions (with optional error), monitored.
// ----------------------------------------------------------------------------------
function startStep() {
  const sg = S.segs[S.stepIdx];
  S.exec = PC.perturb(sg, SC.car, UI.sigma, noiseRng);
  S.adapted = false; S.early = null;
  S.stepStart = { ...S.pose }; S.done = 0; S.v = 0;
  S.targetWheel = PC.wheelDegForK(S.exec.k, SC.car);
  // the new step is on the screen for a moment before the wheel moves, so it can be read
  S.phase = 'steer'; S.wait = STEP_SHOW; S.turned = false;
}

// Auto driver with error: the wheel is set, now accept it and move the stop point along the
// arc it gives (PC.adaptStep). Without an adjustment, fall back to the monitor and a replan.
function adaptAuto() {
  const sg = S.segs[S.stepIdx], dir = Math.sign(sg.s);
  if (UI.sigma > 0 && Math.abs(S.exec.k - sg.k) > 1e-9) {
    const a = adjust(S.pose, S.exec.k, dir, sg, Math.abs(sg.s), S.segs.length - S.stepIdx - 1);
    if (a.ok) {
      const stopErr = Math.abs(S.exec.s) - Math.abs(sg.s);
      const steer = S.desc[S.stepIdx].steer;
      S.segs = S.segs.slice(0, S.stepIdx).concat([{ k: S.exec.k, s: dir * a.d }], a.segs);
      S.desc = PC.describe(S.segs, SC.car);
      S.desc[S.stepIdx].steer = steer; S.desc[S.stepIdx].adjusted = true;
      S.exec = { k: S.exec.k, s: dir * Math.max(0.05, a.d + 0.5 * stopErr) };
      S.adapted = true; S.adjusts++;
      const dd = a.d - Math.abs(sg.s);
      S.note = `Wheel ${Math.abs(S.wheelDeg - PC.wheelDegForK(sg.k, SC.car)).toFixed(0)} deg off: stop point moved ${Math.abs(dd).toFixed(2)} m ${dd < 0 ? 'earlier' : 'later'} (adjusted in ${a.ms.toFixed(0)} ms).`;
      return;
    }
  }
  // A plan made with the reduced last-resort margin is monitored at a matching margin.
  const mon = PC.monitoredLength(S.pose, sg, S.exec, SC.car, WM().obstacles, { margin: S.plan && S.plan.relaxed ? 0.05 : 0.10 });
  S.early = mon.early;
  S.exec = { k: S.exec.k, s: Math.sign(S.exec.s) * mon.length };
}

// Adjustment policy (tested in code/sim/test_adapt.js as "adapt2"): first look for an
// adjustment with the same number of remaining steps; allow one more step only if carrying
// on with this wheel is predicted to drift off or get too close (the monitor). Otherwise
// carry on and re-solve at the stop.
function adjust(pose, kAct, dir, planned, remPlanned, after, extra) {
  const base = Object.assign({ dPlanned: Math.max(0, remPlanned) }, extra || {});
  const a = PC.adaptStep(pose, kAct, dir, WM().goal, WM().obstacles, SC.car, Object.assign({ maxSteps: Math.min(3, after) }, base));
  if (a.ok) return a;
  const L = Math.max(0, remPlanned);
  const mon = L < 0.05 ? { early: 'overshoot' } : PC.monitoredLength(pose, { k: planned.k, s: dir * L }, { k: kAct, s: dir * L },
    SC.car, WM().obstacles, { margin: S.plan && S.plan.relaxed ? 0.05 : 0.10 });
  if (!mon.early) return { ok: false, carryOn: true, ms: a.ms };
  const b = PC.adaptStep(pose, kAct, dir, WM().goal, WM().obstacles, SC.car, Object.assign({ maxSteps: Math.min(3, after + 1) }, base));
  b.ms += a.ms;
  return b;
}

// Comfortably in the space (25 cm sideways, 50 cm lengthwise, 5 deg) and clear: good enough.
// From here no new steps are started (they would only refine it); a plan already being driven
// is finished, then the screen says Parked.
const comfortablyParked = () => PC.parkedOk(S.pose, WM().goal) && PC.poseFree(S.pose, SC.car, WM().obstacles, 0.05);
// No plan from where the car stands: find one move first (wheel straight, then full lock, the
// shortest that works, at most 0.6 s of search) from which a full plan exists, so the screen
// gives a real next step instead of advice.
function rescuePlan() {
  const W = WM(), kM = 1 / SC.car.rMin, t0 = performance.now();
  for (const k of [0, kM, -kM]) for (const d of [0.6, 1, 1.5, 2, 3]) for (const sg of [1, -1]) {
    if (performance.now() - t0 > 600) return false;
    const first = { k, s: sg * d };
    if (!PC.pathFree(S.pose, [first], SC.car, W.obstacles, 0.10, 0.05)) continue;
    const p = PC.plan(PC.advance(S.pose, k, sg * d), W.goal, W.obstacles, SC.car);
    if (!p.ok) continue;
    const segs = [first].concat(p.segs.map(q => ({ k: q.k, s: q.s })));
    S.plan = Object.assign({}, p, { segs, steps: segs.length }); PER.planGoal = { ...W.goal };
    S.segs = segs; S.desc = PC.describe(segs, SC.car, S.wheelDeg); S.approach = false;
    S.stepIdx = 0; S.stepStart = { ...S.pose }; S.done = 0; S.adaptAt = null; S.replans++;
    buildMarker();
    return true;
  }
  return false;
}
// Kerbside the plan may end anywhere with room at both ends (PC.kerbSlack), which keeps the
// S-curve in one smooth reverse. A car that ended more than CENTRE_ALONG from the middle of the
// gap then pulls forward or backs up, wheel straight, to the middle.
const CENTRE_ALONG = 0.3;
function centringStep() {
  const g = WM().goal;
  if (g.slack === undefined) return false;
  const e = PC.goalError(S.pose, g);
  if (Math.abs(e.along) < CENTRE_ALONG || Math.abs(e.heading) > 5 * Math.PI / 180) return false;
  const sg = [{ k: 0, s: -e.along / Math.cos(e.heading) }];
  if (!PC.pathFree(S.pose, sg, SC.car, WM().obstacles, 0.10, 0.05)) return false;
  const kept = S.desc.slice(0, S.stepIdx);
  S.segs = S.segs.slice(0, S.stepIdx).concat(sg);
  S.desc = kept.concat(PC.describe(sg, SC.car, S.wheelDeg).map(d => Object.assign(d, { index: S.stepIdx + 1, centring: true })));
  S.note = '';
  rebuildOverlay(); renderList();
  return true;
}

function setDone() {
  S.segs = []; S.desc = []; S.approach = false; buildMarker();
  S.phase = 'done'; S.playing = false; syncPlay();
  showRating();
}

// The wheel turned by the simulation (the auto driver, the wheel letting go after a hand-over):
// it speeds up at WHEEL_ACC to at most `rate` and brakes at the same rate so that it stops on
// `target`, as a hand turns a wheel. True once it is there.
function easeWheel(target, dt, rate) {
  const diff = target - S.wheelDeg, v0 = S.wheelVel || 0;
  if (Math.abs(diff) < 0.3 && Math.abs(v0) < 40) { S.wheelDeg = target; S.wheelVel = 0; return true; }
  const want = Math.sign(diff) * Math.min(rate, Math.sqrt(2 * WHEEL_ACC * Math.abs(diff)));
  const v = v0 + clamp(want - v0, -WHEEL_ACC * dt, WHEEL_ACC * dt), step = v * dt;
  if (Math.sign(step) === Math.sign(diff) && Math.abs(step) >= Math.abs(diff)) { S.wheelDeg = target; S.wheelVel = 0; return true; }
  S.wheelDeg += step; S.wheelVel = v;
  return false;
}

function finishStep() {
  const d = S.desc[S.stepIdx];
  S.history.push({ ...d, actualS: S.exec.s, actualWheel: PC.wheelDegForK(S.exec.k, SC.car), early: S.early });
  S.stepIdx++;
  // Parked: when no steps are left and the car is comfortably in the space, or earlier when it
  // is already well centred (the rule of "You drive"; the steps left would only centre it).
  const inSlot = PC.parkedOk(S.pose, WM().goal) && PC.poseFree(S.pose, SC.car, WM().obstacles, 0.05);
  if (inSlot && (S.stepIdx >= S.segs.length || PC.parkedWell(S.pose, WM().goal))) {
    if (S.desc[S.stepIdx - 1] && S.desc[S.stepIdx - 1].centring || !centringStep()) { setDone(); return; }
    startStep(); return;
  }
  // An adjusted step needs no new plan: its tail was re-closed from the actual arc. A changed
  // world model needs one only when the rest of the plan no longer fits it.
  const changed = S.modelChanged && !restStillGood();
  if (!changed) S.modelChanged = false;
  const needReplan = S.early || changed || (UI.sigma > 0 && !S.adapted) || (UI.sigma > 0 && S.stepIdx >= S.segs.length);
  S.note = S.early ? { drift: 'Stopped early: off the planned track, replanned.', sensor: 'Stopped early: the parking sensor found something closer than expected, replanned.' }[S.early] || 'Stopped early: clearance getting tight, replanned.'
    : changed ? S.changeNote + ': replanned.' : (S.adapted ? S.note : '');
  // only the world model changed: a failed replan may keep the old plan
  const onlyModel = changed && !S.early && !(UI.sigma > 0);
  if (needReplan && inSlot) { setDone(); return; }
  if (needReplan && !(onlyModel ? replanOrKeep() : replan(false)) && !rescuePlan()) { S.phase = 'failed'; S.message = 'No plan from here (' + S.plan.reason + ')'; S.playing = false; syncPlay(); return; }
  if (S.stepIdx >= S.segs.length) setDone();
  else startStep();
}

function update(dt) {
  if (!S.playing) return;
  if (S.phase === 'ready') {
    if (S.detected) startStep();
    else if (spaceFound() && !UI.known) { S.found = true; S.phase = 'detect'; S.detectT = 1.0; }
    else { S.phase = 'cruise'; S.v = Math.max(S.v, 0); }
  }
  if (S.phase === 'cruise') {
    // Drive along the lane; once the whole free space is in the rear camera, drive on to
    // the planned stop point (or stop at once if there is none ahead).
    if (!S.found && spaceFound()) { S.found = true; if (!UI.known) popBanner('Parking space found', hasMirror() ? 'on your right' : 'behind you'); planStopPoint(1.4); }
    const rem = S.found ? stopRemaining() : Infinity;
    const target = !S.found ? VCRUISE : rem > 0.02 ? Math.min(VCRUISE, Math.sqrt(2 * 1.4 * rem)) : 0;
    S.v = S.v < target ? Math.min(target, S.v + 1.0 * dt) : Math.max(target, S.v - 1.8 * dt);
    if (S.v > 1e-4) {
      // Once a stop point is shown, the approach is planned as a straight move: the driver
      // centres the wheel and drives straight to the green line, so the plan made for that
      // stop point still fits when the car gets there.
      if (S.found && S.stopAt) { easeWheel(0, dt, WHEEL_RATE); S.k = PC.kForWheelDeg(S.wheelDeg, SC.car); }
      const kc = S.found && S.stopAt ? S.k : UI.wobble ? cruiseK(S.v * dt) : 0;
      const np = PC.advance(S.pose, kc, Math.min(S.v * dt, S.found && S.stopAt ? Math.max(0, rem) : Infinity));
      if (!PC.poseFree(np, SC.car, SC.obstacles, 0.05)) { S.phase = 'failed'; S.message = 'Blocked while searching'; S.playing = false; syncPlay(); return; }
      S.pose = np; S.roll += S.v * dt; pushTrail(np);
      if (S.pose.x > SC.slotX + 35) {
        S.phase = 'failed'; S.playing = false; syncPlay();
        S.message = PER.report ? 'The reported space was not measured'
          : hasCam() && SC.start.x > SC.slotX - 2 ? 'No free space seen: the camera judges a bay as it comes into view, start before it' : 'No free space seen along the street';
        return;
      }
    } else if (S.found && !(S.stopAt && rem > 0.02)) { S.v = 0; S.phase = 'detect'; S.detectT = 0.6; }   // (a zero time step does not count as stopped)
  } else if (S.phase === 'detect') {
    S.detectT -= dt;
    if (S.detectT <= 0) {
      if (UI.handover && tryDetect() && S.segs.length) { handOver(); return; }
      if (!S.detected && !tryDetect() || !S.segs.length) {
        if (S.plan && S.plan.ok && !S.segs.length) { setDone(); return; }
        else { S.phase = 'failed'; S.message = S.detected ? 'Space seen, but no plan from here' : hasMirror() ? 'No free space found' : 'No free space in the rear camera'; }
        S.playing = false; syncPlay(); return;
      }
      rebuildOverlay(); renderList();
      startStep();
    }
  } else if (S.phase === 'steer' && S.wait > 0) {
    S.wait -= dt;
  } else if (S.phase === 'steer') {
    if (Math.abs(S.targetWheel - S.wheelDeg) > ALIGN_DEG) S.turned = true;
    if (easeWheel(S.targetWheel, dt, WHEEL_RATE)) {
      S.k = S.exec.k;
      // after a turn of the wheel the drive instruction shows for the same pause as every new
      // step before the car moves (a wheel already in place needs no second pause)
      if (S.turned) { S.turned = false; S.wait = STEP_SHOW; }
      else { S.phase = 'drive'; adaptAuto(); rebuildOverlay(); renderList(); }
    }
    else S.k = PC.kForWheelDeg(S.wheelDeg, SC.car);
  } else if (S.phase === 'drive') {
    const L = Math.abs(S.exec.s), rem = L - S.done;
    S.v = Math.min(VMAX * (S.approach && S.stepIdx === 0 ? 2 : 1), S.v + ACC * dt, Math.sqrt(2 * ACC * Math.max(0, rem)) + 0.05);
    const ds = Math.min(rem, S.v * dt), dir = Math.sign(S.exec.s);
    const np = PC.advance(S.pose, S.exec.k, dir * ds);
    if (!PC.poseFree(np, SC.car, SC.obstacles, 0)) {
      S.phase = 'failed'; S.playing = false; S.message = 'Contact with an obstacle'; syncPlay(); return;
    }
    S.pose = np; S.done += ds; S.roll += dir * ds;
    pushTrail(np);
    if (S.done >= L - 1e-6) { S.phase = 'hold'; S.hold = STEP_STOP; S.v = 0; }
    else if (echoCheck(dir) && !PC.segFree(S.pose, { k: S.exec.k, s: dir * (L - S.done) }, SC.car, WM().obstacles, 0.10, 0.05)) {
      // the rest of this step runs into what the sensor just found: stop here and replan
      S.early = 'sensor'; S.exec = { k: S.exec.k, s: dir * S.done }; S.phase = 'hold'; S.hold = STEP_STOP; S.v = 0;
    }
  } else if (S.phase === 'hold') {
    S.hold -= dt;
    if (S.hold <= 0) { finishStep(); rebuildOverlay(); renderList(); }
  }
  if (S.detectFlash > 0) S.detectFlash -= dt;
}

// A human-looking drive along the lane: it wanders a little around the lane centre
// (two slow waves, about +-20 cm, calmer once a space is found) and corrects gently with the
// wheel, which the driver's view shows turning. The plan is made from wherever the car
// actually stops, so the wander needs no special handling.
function cruiseK(ds) {
  S.wob = (S.wob || 0) + ds;
  const t = S.wob + 7 * (UI.seed % 13), calm = S.found ? 0.4 : 1;
  const want = calm * (0.3 * Math.sin(0.25 * t) + 0.12 * Math.sin(0.7 * t + 1.3));
  const e = S.pose.y - SC.lane.y, he = PC.wrap(S.pose.th - SC.lane.th);
  const k = clamp(-0.05 * (e - want) - 0.35 * he, -0.015, 0.015);
  S.k = S.k + (k - S.k) * Math.min(1, ds * 1.5);
  S.wheelDeg = PC.wheelDegForK(S.k, SC.car);
  return S.k;
}

function pushTrail(np) {
  const lt = S.trailPts[S.trailPts.length - 1];
  if (Math.hypot(lt.x - np.x, lt.y - np.y) > 0.08) { S.trailPts.push({ ...np }); S.trailDirty = true; }
}

// ----------------------------------------------------------------------------------
// You drive: keyboard car. Reverse while stopped triggers detection; afterwards the
// instruction layer keeps the plan while you stay on track and replans when you leave it.
// ----------------------------------------------------------------------------------
// A collision (Manual only) shows on the dashboard display: a red edge pulses around it and it
// says "Collision"; the view gives a short shake when the car hits.
function renderContact() {
  const el = $('dContact'); if (!el) return;
  const on = UI.manual && S.contact > 0;
  if (on === el._on) return;
  el._on = on;
  el.classList.toggle('on', on);
  // the text goes in when it happens: the live region announces the change, and the page load
  // does not read out a collision that is not there (the element is otherwise empty)
  el.replaceChildren();
  if (on) { const b = document.createElement('b'); b.textContent = 'Collision'; el.appendChild(b); }
}
function shake() {
  if (STILL_MOTION.matches) return;
  // the view a little enlarged while it shakes, so its edges never show
  for (const e of [$('cvDrive'), $('screen')]) e.animate(
    [{ translate: '0 0', scale: 1 }, { translate: '-10px 4px', scale: 1.025 }, { translate: '8px -4px', scale: 1.025 }, { translate: '-6px 3px', scale: 1.02 },
      { translate: '4px -1px', scale: 1.01 }, { translate: '-2px 0', scale: 1.005 }, { translate: '0 0', scale: 1 }],
    { duration: 450, easing: 'ease-out' });
}
function updateManual(dt) {
  const full = SC.car.maxSteer / DEG * SC.car.steeringRatio;
  const cur = S.segs[S.stepIdx];
  let wd = 0;
  if (keys.has('a') || keys.has('arrowleft')) wd += 1;
  if (keys.has('d') || keys.has('arrowright')) wd -= 1;
  // Keyboard steering: the wheel stays where you leave it; calm at first (45 deg/s, ramping
  // to 240 deg/s while held, Shift doubles). While parking it also stops at the instructed
  // angle (release and press again to turn past it). Steering works while driving.
  const parking = S.detected && !!S.desc[S.stepIdx];
  if (wd) {
    S.autoWheel = null;
    S.holdT += dt;
    if (S.lockAt === null) {
      const base = Math.min(240, 45 + 160 * S.holdT);
      let nw = clamp(S.wheelDeg + wd * (keys.has('shift') ? 2 : 1) * base * dt, -full, full);
      const instr = S.desc[S.stepIdx];
      // Lock when this step crosses the instructed angle or lands within 0.5 deg of it.
      if (parking && Math.abs(S.wheelDeg - instr.wheelDeg) > 0.01 && ((S.wheelDeg - instr.wheelDeg) * (nw - instr.wheelDeg) <= 0 || Math.abs(nw - instr.wheelDeg) < 0.5)) {
        nw = instr.wheelDeg; S.lockAt = nw;
      }
      S.wheelDeg = nw;
    }
  } else {
    S.holdT = 0; S.lockAt = null;
    if (S.autoWheel !== null) {
      if (easeWheel(S.autoWheel, dt, WHEEL_RATE * 1.5)) S.autoWheel = null;
    }
  }
  S.k = PC.kForWheelDeg(S.wheelDeg, SC.car);

  if (S.phase === 'detect') {
    S.v = 0; S.detectT -= dt;
    if (S.detectT <= 0) {
      S.phase = 'manual';
      if (!tryDetect()) S.note = hasMirror() ? 'No free space found yet. Drive slowly past one: the cameras find it as you pass.'
        : 'No free space fully in the rear camera. Drive past a free space, stop, and select reverse again.';
      else S.note = '';
      rebuildOverlay(); renderList();
    }
    return;
  }

  let target = 0;
  if (keys.has('w') || keys.has('arrowup')) target = MAN.vFwd;
  if ((keys.has('s') || keys.has('arrowdown')) && !S.blockReverse) target = -MAN.vRev;
  if (keys.has(' ')) target = 0;
  const braking = target === 0 || (S.v !== 0 && Math.sign(target) !== Math.sign(S.v));
  const a = braking ? MAN.brake : MAN.acc;
  S.v = S.v < target ? Math.min(target, S.v + a * dt) : Math.max(target, S.v - a * dt);

  if (Math.abs(S.v) > 1e-4) {
    const ds = S.v * dt;
    const np = PC.advance(S.pose, S.k, ds);
    // the car stops BUMPER_CLEAR short of what is ahead in the direction it moves: the cameras
    // sit a few cm outside the bumpers, and at true contact they would pass into the other car
    // (and BODY_CLEAR away from them all round: the car bodies bulge past their boxes, mirrors and
    // wings; from a pose already closer than that, only touching stops it, so it can drive out)
    const probe = PC.advance(S.pose, S.k, ds + Math.sign(ds) * BUMPER_CLEAR);
    const m = PC.poseFree(S.pose, SC.car, SC.obstacles, BODY_CLEAR) ? BODY_CLEAR : 0;
    if (!PC.poseFree(probe, SC.car, SC.obstacles, m)) { if (S.contact <= 0) { S.contacts++; if (DEMO) shake(); } S.v = 0; S.contact = 1.5; }
    else {
      S.pose = np; S.roll += ds; S.manMoved += Math.abs(ds); S.manDist += ds; S.driven = true;
      S.done += cur ? ds * Math.sign(cur.s) : 0;
      pushTrail(np);
      if (S.phase === 'done') { S.phase = 'manual'; hideRating(); }
      // The sensors spot the free space while you drive past it.
      if (!S.detected && !S.found && spaceFound()) { S.found = true; S.foundT = performance.now(); popBanner('Parking space found', hasMirror() ? 'on your right' : 'behind you'); planStopPoint(MAN.brake * 0.6); rebuildOverlay(); }
      if (S.detected && S.segs.length) maybeAdapt();
    }
    S.manStill = 0;
    // Proximity warning: the next 0.6 m on this wheel would touch something the assistant
    // knows about (the perceived world model, or a parking-sensor echo under 30 cm in the
    // driving direction), not the simulator's own geometry.
    if (S.detected) echoCheck(Math.sign(S.v));
    const known = UI.sense === 'exact' ? SC.obstacles : PER.W ? PER.W.obstacles : null;
    const echo = PER.readings ? PER.readings.some(q => (S.v < 0 ? q.rear : q.front) && q.r !== null && q.r < 0.3) : false;
    S.warn = echo || (!!known && !PC.segFree(S.pose, { k: S.k, s: Math.sign(S.v) * 0.6 }, SC.car, known, 0.05, 0.1));
  } else {
    S.manStill += dt; S.warn = false;
    if (S.driven && !S.detected && !S.found && S.phase !== 'detect' && spaceFound()) { S.found = true; S.foundT = performance.now(); popBanner('Parking space found', hasMirror() ? 'on your right' : 'behind you'); buildMarker(); }
    if (S.manStill > 0.35 && (S.manMoved > 0.05 || (S.found && !S.detected))) onManualStop();
  }
  if (S.contact > 0) S.contact -= dt;
  if (S.detectFlash > 0) S.detectFlash -= dt;
}

function onManualStop() {
  // Only moves after the space was found count as parking moves.
  if (S.detected && Math.abs(S.manDist) > 0.05) S.history.push({
    steer: 'Wheel ' + fmtWheel(S.wheelDeg), gear: S.manDist < 0 ? 'R' : 'D', wheelDeg: S.wheelDeg, dist: Math.abs(S.manDist),
    move: (S.manDist < 0 ? 'Reversed ' : 'Drove forward ') + Math.abs(S.manDist).toFixed(2) + ' m',
  });
  S.manMoved = 0; S.manDist = 0;
  S.phase = 'manual'; S.note = '';
  S.adaptAt = null;
  if (!S.detected) {
    // Stopped after the space was found: plan now, the helpers appear.
    if (S.found) {
      S.detected = true; S.fade = 0; buildMarker();
      lockPerception();
      if (!planAtStop()) rescuePlan();
      else if (!S.segs.length) setDone();
    }
    rebuildOverlay(); renderList(); return;
  }
  const wasStarted = S.started; S.started = true;
  // Parked: stop here when no steps are left, or early when the car is already well centred
  // (12 cm, 25 cm, 2.5 deg); otherwise the remaining steps still centre it.
  if (PC.parkedOk(S.pose, WM().goal) && wasStarted) {
    const cur0 = S.segs[S.stepIdx];
    const lastLeft = !cur0 || (S.stepIdx === S.segs.length - 1 && Math.abs(cur0.s) - S.done < 0.2);
    if (lastLeft || PC.parkedWell(S.pose, WM().goal)) {
      const wasCentring = cur0 && S.desc[S.stepIdx] && S.desc[S.stepIdx].centring;
      S.stepIdx = Math.min(S.stepIdx + (cur0 ? 1 : 0), S.segs.length);
      if (wasCentring || !centringStep()) { setDone(); rebuildOverlay(); renderList(); return; }
      S.stepStart = { ...S.pose }; S.done = 0; return;
    }
  }
  // Stopped on the planned track? Then keep the plan: small errors are absorbed by the
  // later steps, and replanning from a pose a few cm off can turn a full-lock plan
  // infeasible. Only a real deviation triggers a new plan.
  const cur = S.segs[S.stepIdx];
  let onTrack = false;
  if (cur) {
    const done = clamp(S.done, 0, Math.abs(cur.s));
    const pp = PC.advance(S.stepStart, cur.k, Math.sign(cur.s) * done);
    onTrack = Math.hypot(pp.x - S.pose.x, pp.y - S.pose.y) < 0.25 && Math.abs(PC.wrap(pp.th - S.pose.th)) < 3 * DEG;
    if (onTrack && Math.abs(cur.s) - S.done < 0.2) {
      if (S.stepIdx < S.segs.length - 1) {
        S.stepStart = PC.advance(S.stepStart, cur.k, cur.s); S.stepIdx++; S.done = 0;
        reanchorNext();
        // Whatever the re-solve did, the rest must be clear from where the car really is.
        if (!PC.pathFree(S.pose, S.segs.slice(S.stepIdx), SC.car, WM().obstacles, 0.05, 0.05)) onTrack = false;
      } else onTrack = false;
    }
  }
  let onlyModel = false;
  if (S.modelChanged) {                      // a parking-sensor echo or the camera changed the world model
    if (restStillGood()) S.modelChanged = false;
    else { onlyModel = onTrack; onTrack = false; S.note = S.changeNote + ': new plan.'; }
  }
  if (!onTrack && wasStarted && comfortablyParked()) { setDone(); rebuildOverlay(); renderList(); return; }
  if (!onTrack && !(onlyModel ? replanOrKeep() : replan(false))) rescuePlan();
  else if (!onTrack && !S.segs.length) { setDone(); rebuildOverlay(); renderList(); return; }   // parked (the other way round)
  rebuildOverlay(); renderList();
}

// You drive, live: when your wheel is not where the instruction says, or the car drifts
// off the planned track, keep your wheel and move the stop point along the arc you are
// actually driving (PC.adaptStep: a few ms). Re-evaluated every 10 cm or 1.5 deg of wheel.
function maybeAdapt() {
  const cur = S.segs[S.stepIdx], instr = S.desc[S.stepIdx];
  if (!cur || Math.abs(S.v) < 0.05 || Math.sign(S.v) !== Math.sign(cur.s)) return;
  const L = Math.abs(cur.s);
  const pp = PC.advance(S.stepStart, cur.k, Math.sign(cur.s) * clamp(S.done, 0, L));
  const off = Math.hypot(pp.x - S.pose.x, pp.y - S.pose.y);
  const wheelOff = Math.abs(S.wheelDeg - instr.wheelDeg);
  // On the plan, or only a small stop error from the last step (the later steps absorb it).
  if (wheelOff < 2.5 && off < 0.15 && S.done - L < 0.15) return;
  const a0 = S.adaptAt;
  if (a0 && Math.abs(S.manMoved - a0.moved) < 0.1 && Math.abs(S.wheelDeg - a0.wheel) < 1.5) return;
  S.adaptAt = { moved: S.manMoved, wheel: S.wheelDeg };
  const dir = Math.sign(S.v), remBefore = L - S.done;
  const a = adjust(S.pose, S.k, dir, cur, remBefore, S.segs.length - S.stepIdx - 1,
    { dMin: Math.max(0.3, S.v * S.v / (2 * MAN.brake) + 0.05) });
  S.lastAdaptMs = a.ms;
  if (!a.ok) {
    S.note = a.carryOn ? 'Wheel a little off: carry on to the stop, the rest is re-solved there.'
      : 'Off the plan and no quick fix: stop, a new plan is made from where you stand.';
    return;
  }
  const segs = [{ k: S.k, s: dir * a.d }].concat(a.segs);
  S.segs = segs; S.desc = PC.describe(segs, SC.car); S.stepIdx = 0; S.stepStart = { ...S.pose }; S.done = 0;
  S.desc[0].steer = 'Keep the wheel where it is'; S.desc[0].adjusted = true;
  S.approach = false; buildMarker(); S.adjusts++;
  const dd = a.d - remBefore;
  S.note = a.segs.length ? `Adjusted to your wheel: stop ${Math.abs(dd).toFixed(2)} m ${dd < 0 ? 'earlier' : 'later'}, next steps updated.`
    : 'Adjusted: stop there and you are parked.';
  rebuildOverlay(); renderList();
}

// You stopped a little short or long: keep the next step's wheel and direction, but
// re-solve its length and the steps after it from where the car actually is.
function reanchorNext() {
  const nx = S.segs[S.stepIdx], after = S.segs.length - S.stepIdx - 1;
  let a = null;
  for (const maxSteps of [after, after + 1]) {      // keep the cheaper of the two
    // A small correction of an existing plan: checked at the 10 cm monitoring margin.
    const r = PC.adaptStep(S.pose, nx.k, Math.sign(nx.s), WM().goal, WM().obstacles, SC.car, { maxSteps, dPlanned: Math.abs(nx.s), dMin: 0.3, margin: S.plan && S.plan.relaxed ? 0.05 : 0.10 });
    if (r.ok && (!a || r.cost < a.cost)) a = r;
  }
  if (!a || !a.ok) return;      // keep the plan as it was
  // Progress rule: the re-solved rest may not be longer than what was left of the plan
  // (+30 cm). Without it two re-solves can undo each other (forward, back, forward...).
  const left = S.segs.slice(S.stepIdx).reduce((t, sg) => t + Math.abs(sg.s), 0);
  const nu = a.d + a.segs.reduce((t, sg) => t + Math.abs(sg.s), 0);
  if (nu > left + 0.3) return;
  const steer = S.desc[S.stepIdx].steer;
  S.segs = S.segs.slice(0, S.stepIdx).concat([{ k: nx.k, s: Math.sign(nx.s) * a.d }], a.segs);
  S.desc = PC.describe(S.segs, SC.car); S.desc[S.stepIdx].steer = steer;
  S.stepStart = { ...S.pose };
}

function manualReverseKey() {
  // First press of reverse while stopped and not yet detected: scan the rear camera.
  if (!UI.manual || S.detected || Math.abs(S.v) > 0.05 || S.phase === 'detect') return;
  S.phase = 'detect'; S.detectT = 0.8; S.blockReverse = true;
}

// keepPlan: the plan was just made from this pose (the demo's hand-over), or the run is
// about to be reset anyway; replanning would only cost a frame hitch (up to ~0.7 s kerbside).
function toggleManual(keepPlan) {
  UI.manual = !UI.manual;
  S.playing = false; syncPlay();
  S.v = 0; S.wheelVel = 0; S.autoWheel = null; S.history = [];
  S.phase = UI.manual ? 'manual' : 'ready';
  if (S.detected && keepPlan !== true) replan(true);
  syncControls(); rebuildOverlay(); renderList();
}

// ----------------------------------------------------------------------------------
// Overlay rebuild (bands for the whole remaining chain)
// ----------------------------------------------------------------------------------
// The reference-point cue of every step left ("until straight in the space", "until your rear
// bumper is level with the white car's"): PC.cues, worked out once per plan from where the
// current step starts. The cars' colours come from the scene, the goal from the world model.
const cueScene = () => Object.assign(Object.create(SC), { goal: WM() ? WM().goal : SC.goal, _marks: undefined });
function ensureCues() {
  const d = S.desc;
  if (!d || !d.length || d.length !== S.segs.length || S.stepIdx >= d.length || (d.cuesFrom !== undefined && d.cuesFrom <= S.stepIdx)) return;
  PC.cues(d, S.segs, S.stepIdx, S.stepStart, SC.car, cueScene());
  d.cuesFrom = S.stepIdx;
}
// The landmark of the current step marked on the ground: the parked car (outlined) or the painted
// line the driver lines up with.
function cueMark(cur, color) {
  const r = cur && cur.ref;
  if (!r) return null;
  if (r.car !== undefined && SC.parked[r.car]) {
    const b = SC.parked[r.car].box;
    return rectOutline(b.cx, b.cy, b.th, b.hx + 0.12, b.hy + 0.12, 0.08, color, 0.95);
  }
  if (r.line !== undefined && SC.bayW) {
    const mat = new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.85, depthWrite: false });
    mat.userData.own = true;
    const m = new THREE.Mesh(new THREE.PlaneGeometry(0.2, SC.bayD + 0.2).rotateX(-Math.PI / 2), mat);
    m.position.copy(v3(r.line * SC.bayW, -SC.bayD / 2, 0.021)); m.renderOrder = 6;
    return m;
  }
  return null;
}

function rebuildOverlay() {
  ensureCues();
  clearGroup(overlay);
  const total = Math.max(0, S.segs.length - S.stepIdx);
  // A completed step (or a replan that changes how many steps are left) moves the chain;
  // start the blend before the bands are built so they begin on the old colours.
  if (S.colStep !== undefined && S.colTotal !== undefined && S.colTotal > 0 && S.detected && S.segs.length
    && (S.stepIdx !== S.colStep || total !== S.colTotal)) {
    beginColorShift(Math.max(0, S.stepIdx - S.colStep), S.colTotal);
  }
  S.colStep = S.stepIdx; S.colTotal = total;
  S.builtDone = S.done; S.builtStep = S.stepIdx;
  overlayStatic.visible = S.detected;
  marker.visible = !!((S.found && !S.detected && S.stopAt) || (S.approach && S.stepIdx === 0 && S.phase !== 'done' && S.phase !== 'failed'));
  if (!S.segs.length || S.phase === 'done' || S.phase === 'failed') return;
  let start = { ...S.stepStart };
  for (let i = S.stepIdx; i < S.segs.length; i++) {
    const order = i - S.stepIdx;
    const sg = S.segs[i];
    const moving = S.phase === 'drive' || S.phase === 'hold' || S.phase === 'manual';   // (hold: the step just driven stays drawn up, not redrawn whole)
    const from = (i === S.stepIdx && moving) ? clamp(S.done, 0, Math.abs(sg.s)) : 0;
    overlay.add(bandForStep(start, sg, from, order, String(S.history.length + order + 1) + (sg.s < 0 ? 'R' : 'D'), total));
    start = PC.advance(start, sg.k, sg.s);
  }
}
// Wheel matched to the current instruction (within 2.5 deg of steering wheel)?
const ALIGN_DEG = 2.5;
function wheelAligned() {
  const cur = S.desc[S.stepIdx];
  if (!S.detected || !cur || S.phase === 'done' || S.phase === 'failed') return 0;
  const tgt = !UI.manual && (S.phase === 'steer' || S.phase === 'drive') ? S.targetWheel : cur.wheelDeg;
  return Math.abs(S.wheelDeg - tgt) < ALIGN_DEG ? Math.sign(cur.s) : 0;
}
// The dashed guide: where the bumper corners go, forward and backward, with the wheel as it
// is now. Amber; seen from outside, the dashes of both lines move the way the car should go next
// (forward or back), on the car's cameras away from the car (guideAway); the line on that side wider; mint in the driving direction once the wheel matches the
// instruction. Shown the whole
// time you drive (also while searching), until parked.
function updateLiveGuide() {
  guideMesh.visible = S.phase !== 'done' && S.phase !== 'failed';
  const ok = wheelAligned();
  guideMat.opacity = ok ? 0.97 : 0.85;
  if (!guideMesh.visible) return;
  // the wanted direction: the way the car moves; standing, the current step's; before a plan,
  // forward (the search drives along the street)
  const cur = S.detected ? S.desc[S.stepIdx] : null, seg = S.detected ? S.segs[S.stepIdx] : null;
  const flowDir = Math.abs(S.v) > 0.05 && UI.manual ? Math.sign(S.v)
    : seg ? Math.sign(seg.s) : cur ? (cur.gear === 'R' ? -1 : 1) : 1;
  // (also with reduced motion: the slow flow is what says which way the car will move, and
  // Windows reports reduced motion whenever its animation effects are off)
  const shift = performance.now() / 1000 * GUIDE_FLOW;
  GUIDE.args = [S.pose, S.k, ok, flowDir, shift];
  updateGuide(...GUIDE.args, false);
}
// The guide as the frame's views need it: the camera views draw it flowing away from the car
// (guideAway(true) before, guideAway(false) after; the buffer is rewritten, a few hundred vertices).
const GUIDE = { args: null };
function guideAway(on) { if (GUIDE.args && guideMesh.visible) updateGuide(...GUIDE.args, on); }
// The driven path (outside views only): a ribbon of chevron dashes that creep along it the way
// the car drove, so it reads as a track and its direction, not as paint on the road. s is the
// length along the path, w the side (-1 to 1) that bends each dash into a chevron.
const STILL_MOTION = matchMedia('(prefers-reduced-motion: reduce)');
const trailMat = new THREE.ShaderMaterial({
  uniforms: { t: { value: 0 }, color: { value: new THREE.Color(0xffa31a) } },
  vertexShader: 'attribute vec2 sw; varying vec2 vSw; void main() { vSw = sw; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
  // Soft dash edges, one pixel wide whatever the distance: hard edges crawled across the pixels
  // as the dashes moved and flickered in the small overhead view.
  fragmentShader: `uniform float t; uniform vec3 color; varying vec2 vSw;
void main() {
  float p = vSw.x / 0.8 - t * 0.55 + 0.35 * abs(vSw.y);
  float f = fract(p), w = max(fwidth(p), 1e-4), e = max(fwidth(vSw.y), 1e-4);
  float a = smoothstep(0.0, w, f) * (1.0 - smoothstep(0.42 - w, 0.42, f)) * (1.0 - smoothstep(1.0 - 1.5 * e, 1.0, abs(vSw.y)));
  a *= clamp(0.42 / (0.42 + w), 0.0, 1.0);          // far away, a faded line instead of a shimmer
  if (a < 0.01) discard;
  gl_FragColor = vec4(color, 0.95 * a);
  #include <colorspace_fragment>
}`,
  extensions: { derivatives: true },
  transparent: true, depthWrite: false,
  // drawn just above the road like the other ground overlays (no fighting with the asphalt)
  polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4,
});
const TRAIL_W = 0.11;
// made once (its shader compiles with the rest before the first frame); each run empties it
function emptyTrail() {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3)); g.setAttribute('sw', new THREE.BufferAttribute(new Float32Array(0), 2));
  return g;
}
trail = new THREE.Mesh(emptyTrail(), trailMat); trail.frustumCulled = false; trail.renderOrder = 4; scene.add(trail);
trail.visible = false;   // the driven path is not shown
function updateTrail() {
  if (!trail.visible) return;
  if (!STILL_MOTION.matches) trailMat.uniforms.t.value = performance.now() / 1000;   // with reduced motion the dashes stand still
  if (!S.trailDirty && trail) return;
  S.trailDirty = false;
  const P = S.trailPts;
  if (P.length < 2) return;
  // one quad per segment (a reversal is a cusp, so no shared corners)
  const n = P.length - 1, pos = new Float32Array(n * 18), sw = new Float32Array(n * 12);
  let s0 = 0;
  for (let i = 0; i < n; i++) {
    const a = P[i], b = P[i + 1], L = Math.hypot(b.x - a.x, b.y - a.y) || 1e-6, nx = -(b.y - a.y) / L * TRAIL_W, ny = (b.x - a.x) / L * TRAIL_W, s1 = s0 + L;
    const q = [[a.x + nx, a.y + ny, s0, 1], [a.x - nx, a.y - ny, s0, -1], [b.x + nx, b.y + ny, s1, 1], [b.x - nx, b.y - ny, s1, -1]];
    [0, 1, 2, 2, 1, 3].forEach((k, j) => { pos.set([q[k][0], 0.03, -q[k][1]], i * 18 + j * 3); sw.set([q[k][2], q[k][3]], i * 12 + j * 2); });
    s0 = s1;
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3)); g.setAttribute('sw', new THREE.BufferAttribute(sw, 2));
  trail.geometry.dispose(); trail.geometry = g;
}

// ----------------------------------------------------------------------------------
// HUD and instruction list
// ----------------------------------------------------------------------------------
function fmtWheel(deg) {
  if (Math.abs(deg) < 4) return 'centred';
  return (Math.abs(deg) / 360).toFixed(2) + ' turns ' + (deg > 0 ? 'left' : 'right');
}

function renderList() {
  ensureCues();
  const ol = $('stepList'); ol.innerHTML = '';
  const p = S.plan;
  const add = (cls, color, t1, t2, gear, order, total) => {
    const li = document.createElement('li'); li.className = cls;
    li.innerHTML = `<span class="c" style="background:${color}"></span><span class="t1">${t1}</span><span class="g">${gear}</span><span class="t2">${t2}</span>`;
    if (order !== undefined) { li.dataset.order = order; li.dataset.total = total; }
    ol.appendChild(li);
  };
  const hdr = t => { const h = document.createElement('li'); h.className = 'hdr'; h.textContent = t; ol.appendChild(h); };
  if (S.history.length) {
    hdr(UI.manual ? 'Driven' : 'Done');
    S.history.forEach((d, i) => add('done', GREY, (i + 1) + '. ' + d.steer,
      UI.manual ? d.move : d.move.replace(', then stop', '') + (UI.sigma > 0 || d.early ? ` (driven ${Math.abs(d.actualS).toFixed(2)} m${d.early ? ', stopped early' : ''})` : ''), d.gear));
  }
  if (S.desc.length && S.phase !== 'done') {
    hdr(S.history.length ? 'Remaining' : 'Plan');
    const total = S.desc.length - S.stepIdx;
    S.desc.forEach((d, i) => {
      if (i < S.stepIdx) return;
      const order = i - S.stepIdx;
      add(order === 0 ? 'cur' : '', stepColor(order, total), (S.history.length + order + 1) + '. ' + d.steer + (d.approach ? ' (to the start point)' : ''), d.move, d.gear, order, total);
    });
  }
  if (!S.detected) $('planMeta').textContent = S.found ? 'Space found: stop, and the plan appears.' : 'No space found yet: drive along the street; the rear sensor finds a free space as you pass it.';
  else if (p && p.ok) {
    const ap = S.approach && S.segs.length ? `; start point ${Math.abs(S.segs[0].s).toFixed(1)} m ${S.segs[0].s > 0 ? 'ahead' : 'behind'}` : '';
    $('planMeta').textContent = `${p.steps} steps, ${p.gearChanges} gear changes, ${p.length.toFixed(1)} m; clearance at least ${(p.clearance * 100).toFixed(0)} cm; planned in ${p.ms.toFixed(0)} ms${p.usedExit ? ' (exit-shuffle fallback)' : ''}${ap}` + (S.replans ? `; ${S.replans} replans` : '');
  } else $('planMeta').textContent = S.phase === 'done' ? 'Parked.' : 'No plan: ' + (p ? p.reason : '');
}

// While the chain blends, carry the floor bands and the instruction list with it. The
// dashboard rows are repainted every frame by renderQueue; these are the two surfaces that
// are not.
function updateBandColors() {
  for (const g of overlay.children) {
    const c = g.userData.col;
    if (!c) continue;
    const col = stepColor(c.order, c.total);
    g.traverse(o => {
      const m = o.material;
      if (!m || !m.color || m.userData.fixed || m.userData.col === col) return;
      m.color.set(col); m.userData.col = col;
    });
  }
}
function updateStepListColors() {
  const ol = $('stepList');
  if (!ol) return;
  for (const li of ol.children) {
    if (li.dataset.order === undefined) continue;
    const c = stepColor(+li.dataset.order, +li.dataset.total), sw = li.firstElementChild;
    if (sw && sw.dataset.c !== c) { sw.style.background = c; sw.dataset.c = c; }
  }
}
function updateStepColors() {
  // The clock can run out while nothing asks for a colour (for example after the last
  // step); end the blend here so the final colours are written and the state is clean.
  if (colorAnim && performance.now() - colorAnim.t0 >= COLOR_MS) { colorAnim = null; colorDirty = true; }
  if (!colorAnim && !colorDirty) return;
  updateBandColors(); updateStepListColors();
  colorDirty = false;
}

// Short pop-up message over the camera image (fades out by itself).
function popBanner(title, sub) {
  const b = $('banner');
  b.innerHTML = title + (sub ? '<small>' + sub + '</small>' : '');
  b.classList.remove('pop'); void b.offsetWidth; b.classList.add('pop');
}
// The helper bands fade in when a plan appears.
function fadeHelpers(dt) {
  if (S.fade >= 1) return;
  S.fade = Math.min(1, S.fade + dt * 1.6);
  const e = 1 - (1 - S.fade) ** 3;
  for (const m of bandMats.values()) m.opacity = m.userData.base * e;
}

// Rating after parking: accuracy in the slot, moves against the first plan, contacts.
function computeRating() {
  const e = PC.goalError(S.pose, SC.goal);
  const lat = Math.abs(e.lateral) * 100, head = Math.abs(e.heading) / DEG, along = Math.abs(e.along) * 100;
  const moves = S.history.length, plan = S.firstSteps || moves;
  let stars = 5;
  if (lat > 22) stars -= 2; else if (lat > 12) stars -= 1;
  if (head > 4) stars -= 2; else if (head > 2) stars -= 1;
  if (along > Math.max(30, 100 * (SC.goal.slack || 0) + 5)) stars -= 1;   // kerbside: anywhere with room at both ends (PC.kerbSlack)
  const extra = moves - plan;
  if (extra >= 6) stars -= 2; else if (extra >= 3) stars -= 1;
  stars -= Math.min(2, S.contacts);
  stars = clamp(stars, 1, 5);
  const word = ['', 'Parked, just', 'Okay', 'Good', 'Very good', 'Perfect parking'][stars];
  const detail = [
    `${lat.toFixed(0)} cm off centre, ${head.toFixed(1)} deg skew, ${along.toFixed(0)} cm too far ${e.along < 0 ? 'back' : 'forward'}`,
    `${moves} moves (plan ${plan})` + (S.adjusts ? `, ${S.adjusts} live adjustments` : '') + (S.contacts ? `, ${S.contacts} contact${S.contacts > 1 ? 's' : ''}` : ''),
  ];
  return { stars, word, detail };
}
function showRating() {
  const r = S.rating = computeRating();
  const el = $('rating');
  el.innerHTML = '<div class="stars">' + [1, 2, 3, 4, 5].map(i => `<span class="${i <= r.stars ? 'on' : ''}" style="animation-delay:${0.12 * i}s">&#9733;</span>`).join('') + '</div>'
    + `<div class="rw">${r.word}</div><div class="rd">${r.detail.join('<br>')}</div>`;
  el.classList.remove('show'); void el.offsetWidth; el.classList.add('show');
}
function hideRating() { const el = $('rating'); if (el) el.classList.remove('show'); S.rating = null; }

function writeText(el, text) { if (el.textContent !== text) el.textContent = text; }
function setText(id, text) { writeText($(id), text); }

// Steering-wheel gauge: inner ring = first turn, outer ring = second turn; solid = now,
// dashed green = instructed. Left turns sweep counter-clockwise, right turns clockwise.
function arcPath(r, deg) {
  const a = clamp(Math.abs(deg), 0, 359.5);
  if (a < 0.5) return '';
  const sgn = deg > 0 ? -1 : 1;              // left (positive) = counter-clockwise on screen
  const t = sgn * a * DEG;
  const x = r * Math.sin(t), y = -r * Math.cos(t);
  return `M0,${-r} A${r},${r} 0 ${a > 180 ? 1 : 0} ${sgn > 0 ? 1 : 0} ${x.toFixed(2)},${y.toFixed(2)}`;
}
function setWheelGauge(now, tgt) {
  $('wheelRot').setAttribute('transform', `rotate(${(-now).toFixed(1)})`);
  const split = d => [Math.sign(d) * Math.min(Math.abs(d), 360), Math.sign(d) * Math.max(Math.abs(d) - 360, 0)];
  const [n1, n2] = split(now), [t1, t2] = split(tgt);
  $('arcC1').setAttribute('d', arcPath(57, n1)); $('arcC2').setAttribute('d', arcPath(64, n2));
  $('arcT1').setAttribute('d', arcPath(57, t1)); $('arcT2').setAttribute('d', arcPath(64, t2));
  const turns = Math.abs(now) / 360;
  setText('wheelTurns', Math.abs(now) < 4 ? '0' : turns.toFixed(2) + (now > 0 ? ' L' : ' R'));
}

// Proximity round the car icon on the display, as a twelve-sensor park distance control shows it:
// eight zones (front, front right, right, rear right, rear, rear left, left, front left), each
// coloured by the distance from that part of the car to the nearest parked car or lamp post in
// its direction (within 60 degrees of the zone's outward normal): green under 1.5 m, amber under
// 0.9 m, red under 0.45 m. The kerb is left out (it would hold the kerb side red when parked).
// Distances from the scene: the simulated sensors cover the rear and the right side only.
const PROX = { sc: null, obs: [], key: '' };
function renderProx() {
  if (!DEMO || !SC) return;
  if (PROX.sc !== SC) { PROX.sc = SC; PROX.obs = SC.parked.map(pc => pc.box).concat(((SC.decor && SC.decor.poles) || []).map(p => ({ cx: p.x, cy: p.y, th: 0, hx: 0.2, hy: 0.2 }))); }
  const b = PC.carBox(S.pose, SC.car), c = Math.cos(b.th), s = Math.sin(b.th), hx = b.hx, hy = b.hy, R = Math.SQRT1_2;
  // per zone: outward normal (car frame, u forward, v left) and sample points along that part
  const Z = [[1, 0, [[hx, -0.5 * hy], [hx, 0], [hx, 0.5 * hy]]], [R, -R, [[hx, -hy], [hx - 0.35, -hy], [hx, -0.75 * hy]]],
    [0, -1, [[hx - 0.8, -hy], [0, -hy], [-hx + 0.8, -hy]]], [-R, -R, [[-hx, -hy], [-hx + 0.35, -hy], [-hx, -0.75 * hy]]],
    [-1, 0, [[-hx, -0.5 * hy], [-hx, 0], [-hx, 0.5 * hy]]], [-R, R, [[-hx, hy], [-hx + 0.35, hy], [-hx, 0.75 * hy]]],
    [0, 1, [[hx - 0.8, hy], [0, hy], [-hx + 0.8, hy]]], [R, R, [[hx, hy], [hx - 0.35, hy], [hx, 0.75 * hy]]]];
  const near = PROX.obs.filter(o => Math.hypot(o.cx - b.cx, o.cy - b.cy) < hx + Math.hypot(o.hx, o.hy) + 1.6);
  const cls = Z.map(([nu, nv, pts]) => {
    const nx = nu * c - nv * s, ny = nu * s + nv * c;
    let d = Infinity;
    for (const [u, v] of pts) {
      const qx = b.cx + u * c - v * s, qy = b.cy + u * s + v * c;
      for (const o of near) {
        const oc = Math.cos(o.th), os = Math.sin(o.th), rx = qx - o.cx, ry = qy - o.cy;
        const lu = clamp(rx * oc + ry * os, -o.hx, o.hx), lv = clamp(-rx * os + ry * oc, -o.hy, o.hy);
        const px = o.cx + lu * oc - lv * os - qx, py = o.cy + lu * os + lv * oc - qy, L = Math.hypot(px, py);
        if (L < d && (L < 1e-3 || (px * nx + py * ny) / L > 0.5)) d = L;
      }
    }
    return d < 0.45 ? 'pr' : d < 0.9 ? 'pa' : d < 1.5 ? 'pg' : '';
  });
  const key = cls.join();
  if (key === PROX.key) return;
  PROX.key = key;
  $('prox').querySelectorAll('path').forEach((el, i) => el.setAttribute('class', cls[i]));
}

function renderHud() {
  ensureCues();
  const cur = S.desc[S.stepIdx];
  const total = S.history.length + Math.max(0, S.desc.length - S.stepIdx);
  const n = S.history.length + 1;
  // Card: kicker, one main line, one quiet line; the phase line only for notes and alerts.
  // danger: a real warning (contact, obstacle, wrong way); stop alone is the normal end of a step.
  let kick = '', l1 = '', l2 = '', ph = '', stop = false, danger = false, okPill = false, accent = stepColor(0, 2, false, true);
  // Distance box: what to drive now (dist null = idle).
  // (the rear camera, the lab's sensor, looks for the space once you select reverse; the
  // demo's cameras find it while you drive past, so stopping there is only planning)
  const planOnly = UI.known || hasMirror();
  let dist = null, distOf = 0, gear = S.v < -0.01 || (S.phase === 'detect' && !planOnly) ? 'R' : S.v > 0.01 ? 'D' : 'P', distSub = '';
  if (S.phase === 'done') {
    kick = 'Parked'; l1 = 'Done in ' + S.history.length + ' moves'; accent = '#e5e7eb';
  } else if (S.phase === 'failed') {
    kick = 'Stopped'; l1 = S.message; accent = '#94a3b8';
  } else if (!S.detected) {
    accent = '#94a3b8';
    if (S.phase === 'detect') { kick = planOnly ? 'Stopped' : 'Reverse'; l1 = planOnly ? 'Planning the steps' : 'Looking behind the car'; }
    else if (S.found) {
      accent = stepColor(0, 2, false, true);
      const moving = Math.abs(S.v) > 0.05;
      const rem = stopRemaining();
      kick = UI.known ? 'Free space ahead' : 'Space found';
      if (S.stopAt && rem > 0.25) {
        l1 = DEMO ? 'Forward' : 'Drive to the stop point';   // (the driver's screen: the stop point is drawn in the top view)
        dist = rem; distOf = S.stopPlan ? S.stopPlan.approachS : rem; gear = 'D'; distSub = 'to the stop point';
      } else if (moving) { l1 = 'Stop here'; ph = 'Stop'; stop = true; dist = 0; gear = 'D'; distSub = 'to the stop point'; }
      else l1 = 'Planning the steps';
    } else {
      const along = SC.id === 'parallel' ? 'the street' : 'the aisle';
      kick = 'Searching'; l1 = DEMO ? (UI.manual ? 'Drive on' : 'Searching') : (UI.manual ? 'Drive along ' : 'Driving along ') + along;   // (the driver's screen: a title that fits)
    }
    if (S.note) ph = ph || S.note;
  } else if (cur) {
    kick = `Step ${n} of ${total}` + (cur.approach ? ', to the start point' : '');
    l1 = cur.steer; l2 = cur.move;
    const L = Math.abs(cur.s);
    const moved = UI.manual || S.phase === 'drive' || S.phase === 'hold' ? S.done : 0;
    dist = Math.max(0, L - moved); distOf = L; gear = UI.manual ? (S.v < -0.01 ? 'R' : S.v > 0.01 ? 'D' : cur.gear) : cur.gear;
    distSub = cur.gear === 'R' ? 'reverse' : 'forward';
    if (UI.manual) {
      const wheelOk = Math.abs(S.wheelDeg - cur.wheelDeg) < 12, aligned = !!wheelAligned();
      const moving = Math.abs(S.v) > 0.02;
      if (S.warn) { ph = 'Stop: obstacle close'; stop = danger = true; }
      else if (moving && Math.sign(S.v) !== Math.sign(cur.s)) { ph = 'Wrong direction: stop'; stop = danger = true; }
      else if (moving && dist <= 0.05) { ph = 'Stop'; stop = true; }
      else if (!moving && !wheelOk) ph = 'Turn the wheel to the mark';
      else if (!moving && aligned) { ph = 'Wheel set: ' + (cur.gear === 'R' ? 'reverse' : 'drive forward'); okPill = true; }
      else if (!moving && !aligned) ph = 'Almost: fine-tune the wheel';
      else if (moving && !wheelOk) ph = 'Wheel off the instruction';
      if (!stop && S.note) { ph = S.note; okPill = false; }
    } else {
      if (S.phase === 'steer') ph = 'Turning the wheel';
      else if (S.phase === 'hold') { ph = 'Stop'; stop = true; }
      else if (S.note) ph = S.note;
    }
  } else {
    kick = 'No path from here'; l1 = 'No path from here'; l2 = DEMO ? '' : S.plan ? S.plan.reason || '' : '';
    if (S.note) ph = S.note;
  }
  renderQueue({ kick, l1, l2, ph, stop, danger, okPill, accent, dist, distOf, distSub, gear });
  renderContact();
  const al = $('alert'), alOn = stop || (okPill && !DEMO);
  setText('alert', alOn ? (stop ? ph || 'Stop' : ph) : '');
  al.className = 'alert' + (alOn ? (danger ? ' on danger' : stop ? ' on stop' : ' on ok') : '');
  // wheel gauge: glows green while the wheel matches the instruction, pulses once on the match
  const okNow = !!wheelAligned(), wheelEl = document.querySelector('#simroot svg.wheel');
  if (okNow && !S.wasAligned) { wheelEl.classList.remove('pulse'); void wheelEl.getBoundingClientRect(); wheelEl.classList.add('pulse'); }
  wheelEl.classList.toggle('ok', okNow);
  S.wasAligned = okNow;
  const tgt = !UI.manual && (S.phase === 'steer' || S.phase === 'drive') ? S.targetWheel : (cur && S.detected ? cur.wheelDeg : 0);
  setWheelGauge(S.wheelDeg, tgt);
  // distance box
  const box = document.querySelector('#simroot .dist');
  box.classList.toggle('idle', dist === null);
  if (dist !== null) {
    setText('hudDist', dist.toFixed(2) + ' m');
    $('hudBar').style.width = (distOf > 0 ? clamp(100 * (1 - dist / distOf), 0, 100) : 100).toFixed(1) + '%';
    $('hudBar').style.background = danger ? '#e5484d' : stepColor(0, 2, false, true);
    setText('hudSub', distSub + ', ' + (Math.abs(S.v) * 3.6).toFixed(1) + ' km/h');
  } else {
    setText('hudDist', (Math.abs(S.v) * 3.6).toFixed(1) + ' km/h'); $('hudBar').style.width = '0%'; setText('hudSub', '');
  }
  setText('hudGear', gear);
}

// ----------------------------------------------------------------------------------
// The instruction queue beside the camera image: the step to do now, large, with its
// live state; the next steps below it in order, as symbols; the step just done, ticked.
// Before a plan exists it shows the search (and, in the demo, what the camera detector
// sees); after parking, the result.
// ----------------------------------------------------------------------------------
const fmtTurns = t => t < 0.005 ? '0.00' : t.toFixed(2);   // always two decimals, so a live count does not jump in width
// The card's text stays inside its box whatever it says: a title on one line, the line under it in
// at most two; when the text changes its font shrinks (to 60 % at most) until it fits.
// tall: also the height (the clamped lines); a one-line title only by its width (its glyphs stand
// a little above and below its line box, which is no overflow).
function fitText(el, tall) {
  if (!el) return;
  const key = el.textContent + '|' + el.clientWidth + '|' + el.clientHeight;
  if (el.dataset.fit === key) return;
  el.style.fontSize = '';
  const base = parseFloat(getComputedStyle(el).fontSize);
  if (!(base > 0) || !el.clientWidth) return;            // not laid out yet: fitted on a later frame
  const over = () => el.scrollWidth > el.clientWidth + 1 || (tall && el.scrollHeight > el.clientHeight + 1);
  for (let f = base; f >= 0.6 * base && over(); f -= 1) el.style.fontSize = f + 'px';
  el.dataset.fit = el.textContent + '|' + el.clientWidth + '|' + el.clientHeight;
}
// The card itself: when its content would not fit its height (a two-line cue under a large
// symbol on a short display), it goes compact, then more compact (smaller symbol and gaps, a
// smaller cue), so nothing ever runs over anything else.
function fitCard(q) {
  const key = q.className.replace(/ ?fit[12]/g, '') + '|' + q.dataset.act + '|' + $('qSub').textContent + '|' + $('qDistOf').textContent + '|' + q.clientHeight + '|' + q.clientWidth;
  if (q.dataset.fitKey === key) return;
  q.dataset.fitKey = key;
  q.classList.remove('fit1', 'fit2');
  if (q.scrollHeight > q.clientHeight + 1) q.classList.add('fit1');
  if (q.scrollHeight > q.clientHeight + 1) { q.classList.remove('fit1'); q.classList.add('fit2'); }
  $('qSub').dataset.fit = ''; fitText($('qSub'), true);
}
const setAttr = (el, k, v) => { if (el.getAttribute(k) !== v) el.setAttribute(k, v); };
const setStyle = (el, k, v) => { if (el.style.getPropertyValue(k) !== v) el.style.setProperty(k, v); };
// The screen's live steering wheel: the wheel glyph turns with the real wheel. How far the turn
// has come is the card's bar, as for a drive.
function setLiveWheel(now) {
  setStyle($('qwRot'), 'transform', `rotate(${(-now).toFixed(1)}deg)`);
}
// Symbols: a curved arrow for the wheel (anticlockwise = left, clockwise = right, a bar = keep
// it), a straight one for the drive (up = forward, down = reverse).
const TURN_ARC = { L: 'M3 12a9 9 0 1 0 9-9 9.75 9.75 0 0 0-6.74 2.74L3 8', R: 'M21 12a9 9 0 1 1-9-9c2.52 0 4.93 1 6.74 2.74L21 8', set: 'M5 12.5l4.5 4.5L19 7.5', keep: 'M5 12h14' };
const TURN_HEAD = { L: 'M3 3v5h5', R: 'M21 3v5h-5' };
const DRIVE_ARROW = { R: 'M12 4v15M6 13l6 6 6-6', D: 'M12 20V5M6 11l6-6 6 6' };
// The card's large symbol (viewBox 48): forward, reverse, stop, parked.
const BIG_ICON = { D: 'M24 40V9M11 21l13-13 13 13', R: 'M24 8v31M11 27l13 13 13-13', stop: 'M17.5 7h13l10.5 10.5v13L30.5 41h-13L7 30.5v-13zM16 24h16', done: 'M10 25l9 9 19-20' };
const turnOf = dW => Math.abs(dW) < 4 ? 'keep' : dW > 0 ? 'L' : 'R';
function updateChip(li, it) {
  const cls = 'qc' + (it.newStep ? ' ns' : '');
  if (li.className !== cls) li.className = cls;
  setStyle(li, '--c', it.color);
  const children = li.children, paths = children[0].children;
  const arc = paths[0], head = paths[1];
  let value, unit, title;
  if (it.kind === 't') {
    const t = it.dW > 0 ? 'L' : 'R';
    value = fmtTurns(Math.abs(it.dW) / 360);
    unit = t === 'L' ? 'left' : 'right';
    title = `Turn the wheel ${unit} ${value} turns`;
    setAttr(arc, 'd', TURN_ARC[t]); setAttr(head, 'd', TURN_HEAD[t]);
  } else {
    value = it.dist.toFixed(1);
    unit = 'm';
    title = `${it.gear === 'R' ? 'Reverse' : 'Drive forward'} ${value} m`;
    setAttr(arc, 'd', DRIVE_ARROW[it.gear]); setAttr(head, 'd', '');
  }
  writeText(children[1], value); writeText(children[2], unit);
  if (li.title !== title) li.title = title;
}
// The row of tasks to come: one tile per task, keyed by how many steps are left after it and
// its kind (t = turn, d = drive), so a tile keeps its element while the plan is adjusted and
// when the task before it is done. When the keys change, the tiles slide to their new places
// (measured before and after, FLIP), a tile that left (it became the task now) rises and
// fades, and new ones fade in from the right. Text-only updates read no layout.
function syncChips(row, items, cardKey) {
  const live = [...row.children].filter(li => !li.classList.contains('leave'));
  if (live.length === items.length && items.every((it, i) => it.key === live[i].dataset.key)) {
    items.forEach((it, i) => updateChip(live[i], it));
    return;
  }
  const anim = !STILL_MOTION.matches;
  const have = new Map(live.map(li => [li.dataset.key, li]));
  const before = anim ? new Map(live.map(li => [li, li.offsetLeft])) : null;
  const box = $('queue'), from = anim && TAKE.at > performance.now() - 50 ? new Map(live.map(li => [li, offsetIn(li, box)])) : null;   // (before the tiles move)
  let prev = null;
  const fresh = [];
  for (const it of items) {
    let li = have.get(it.key);
    if (li) have.delete(it.key);
    else {
      li = document.createElement('li'); li.dataset.key = it.key;
      li.innerHTML = '<svg viewBox="0 0 24 24" aria-hidden="true"><path/><path/></svg><b></b><i></i>';
      fresh.push(li);
    }
    updateChip(li, it);
    if ((prev ? prev.nextSibling : row.firstChild) !== li) row.insertBefore(li, prev ? prev.nextSibling : row.firstChild);
    prev = li;
  }
  const taking = !!from, delay = taking ? TAKE.delay : 0;
  for (const li of have.values()) {
    if (!anim) { li.remove(); continue; }
    const x = before.get(li);
    li.classList.add('leave'); li.style.left = x + 'px';
    li.animate([{ opacity: 1, transform: 'none' }, { opacity: 0, transform: 'translateY(-30px) scale(.85)', offset: 0.75 }, { opacity: 0, transform: 'translateY(-30px) scale(.85)' }],
      { duration: 300, delay, easing: 'ease-in', fill: 'forwards' }).onfinish = () => li.remove();
  }
  if (!anim) return;
  for (const [li, x] of before) {
    if (!li.isConnected || li.classList.contains('leave')) continue;
    const dx = x - li.offsetLeft;
    if (Math.abs(dx) > 0.5) li.animate([{ transform: `translateX(${dx}px)` }, { transform: 'none' }], { duration: 560, delay: delay + 60, easing: 'cubic-bezier(.3,.1,.2,1)', fill: 'backwards' });
  }
  fresh.forEach((li, i) => li.animate([{ opacity: 0, transform: 'translateX(26px)' }, { opacity: 1, transform: 'none' }],
    { duration: 380, delay: delay + 260 + 50 * i, easing: 'ease-out', fill: 'backwards' }));
}
// Where an element sits inside the queue panel, in layout pixels (the screen's 3D transform on
// the dashboard does not enter: offsets are measured before it).
function offsetIn(el, anc) { let x = 0, y = 0; for (let e = el; e && e !== anc; e = e.offsetParent) { x += e.offsetLeft; y += e.offsetTop; } return { x, y }; }
// One takeover in progress: when it began and when the new task starts to come in (after the
// tick and the old card's fade); syncChips reads it in the same frame.
const TAKE = { at: -Infinity, delay: 0, busy: -Infinity };
// The task now changed. Called before the card shows the new task: a copy of the card as it was
// covers it; if that task was done right its bar fills and a small tick appears at the bar's end.
// Then the copy fades out to the white card, the next tile rises out of the row at the bottom and
// fades (syncChips), and the new task's symbol and words come up from below, one after the other.
function cardTakeover(ok) {
  if (STILL_MOTION.matches) return;
  const now = performance.now();
  // a change while the last card is still fading out (nothing new on the card yet): the new
  // parts just come in again
  if (now < TAKE.busy) { TAKE.at = now; TAKE.delay = 0; cardIn(0, 14, 320); return; }
  const hold = ok ? TICK_MS : 0, next = hold + CARD_FADE;
  TAKE.at = now; TAKE.delay = hold; TAKE.busy = now + next;
  const g = cardGhost();
  const pr = $('qProgWrap');
  if (ok && pr.offsetWidth && getComputedStyle(pr).visibility !== 'hidden') {
    const fill = g.querySelector('.qprog i');
    if (fill) fill.style.width = '100%';
    const t = document.createElement('div');
    t.className = 'qdone'; t.innerHTML = '<svg viewBox="0 0 24 24"><path d="M6.5 12.5l3.6 3.6 7.4-8"/></svg>';
    Object.assign(t.style, { left: pr.offsetLeft + pr.offsetWidth - 13 + 'px', top: pr.offsetTop + pr.offsetHeight / 2 - 13 + 'px' });
    g.appendChild(t);
    t.animate([{ opacity: 0, transform: 'scale(.5)' }, { opacity: 1, transform: 'scale(1.12)', offset: 0.7 }, { opacity: 1, transform: 'scale(1)' }], { duration: 240, easing: 'ease-out', fill: 'backwards' });
  }
  // the old task's contents fade out to the white card (the card itself stays)
  [...g.children].forEach(k => k.animate([{ opacity: 0, transform: 'translateY(-10px)' }],
    { duration: CARD_FADE, delay: hold, easing: 'ease-in', fill: 'forwards' }));
  setTimeout(() => g.remove(), next + 40);
  // the new task's symbol and words, up from below
  cardIn(next, 22, 380);
}
// The same card, something on it changed in place (the drive ends: Stop; a warning; the turn's
// direction): the old contents fade out and the new fade in where they are, quickly.
function cardSwap() {
  if (STILL_MOTION.matches) return;
  const now = performance.now();
  if (now < TAKE.busy) { cardIn(0, 0, 220); return; }
  const g = cardGhost();
  [...g.children].forEach(k => k.animate([{ opacity: 0 }], { duration: 150, easing: 'ease-in', fill: 'forwards' }));
  setTimeout(() => g.remove(), 190);
  cardIn(60, 0, 200);
}
// A copy of the card as it is now, over it (taken before the card changes); a part still
// coming in is copied as far as it has come.
function cardGhost() {
  const box = $('queue'), card = $('qNow');
  const g = card.cloneNode(true), at = offsetIn(card, box);
  g.removeAttribute('id');
  for (const e of g.querySelectorAll('[id]')) {
    const o = document.getElementById(e.id);
    if (o && o.getAnimations().length) { const cs = getComputedStyle(o); e.style.opacity = cs.opacity; e.style.transform = cs.transform; }
    e.removeAttribute('id');
  }
  g.classList.add('qghost');
  Object.assign(g.style, { left: at.x + 'px', top: at.y + 'px', width: card.offsetWidth + 'px', height: card.offsetHeight + 'px' });
  box.appendChild(g);
  return g;
}
// The card's parts come in: from below by dy, one after the other. A part still coming in from
// the last change starts from where it is.
function cardIn(delay, dy, dur) {
  ['qIcon', 'qTitle', 'qAmt', 'qProgWrap', 'qSub'].map(id => $(id)).filter(Boolean).forEach((el, i) => {
    const run = el.getAnimations();
    const o0 = run.length ? +getComputedStyle(el).opacity : 0;
    run.forEach(a => a.cancel());
    el.animate([{ opacity: o0, transform: o0 > 0.05 ? 'none' : `translateY(${dy}px)` }, { opacity: 1, transform: 'none' }],
      { duration: dur, delay: delay + 50 * i, easing: 'cubic-bezier(.2,.7,.2,1)', fill: 'backwards' });
  });
}
// The panel beside the camera image: gear, progress dots and speed on top; the step to do now,
// large: the live wheel, what to do in two words, which way to turn and by how much, which way
// to drive and how far (driven / to drive); below it the next steps and the one just done.
// Before a plan exists it says what the car is doing; after parking, the result.
function renderQueue(st) {
  const parking = S.detected && S.phase !== 'done' && S.phase !== 'failed' && S.desc.length > S.stepIdx;
  const cur = parking ? S.desc[S.stepIdx] : null;
  const left = S.desc.length - S.stepIdx, n0 = S.history.length;
  for (const b of $('qGears').children) b.classList.toggle('on', b.dataset.g === st.gear);
  setText('qSpeed', (Math.abs(S.v) * 3.6).toFixed(0));
  // progress dots: done, now (a bar), to come
  const dk = parking ? n0 + ':' + left : '', dots = $('qDots');
  if (dots.dataset.v !== dk) {         // (kept in place: a dot grows into the bar, new ones fade in, app.css)
    dots.dataset.v = dk;
    const nn = parking ? n0 + left : 0;
    while (dots.children.length > nn) dots.lastChild.remove();
    while (dots.children.length < nn) dots.appendChild(document.createElement('i'));
    [...dots.children].forEach((e, i) => { const c = i < n0 ? 'd' : i === n0 ? 'n' : ''; if (e.className !== c) e.className = c; });
  }
  const tgt = !parking ? null : !UI.manual && (S.phase === 'steer' || S.phase === 'drive') ? S.targetWheel : cur.wheelDeg;
  setLiveWheel(S.wheelDeg);
  const dW = tgt === null ? 0 : tgt - S.wheelDeg;
  const tState = S.phase === 'done' ? 'set' : tgt === null ? 'off' : Math.abs(dW) < ALIGN_DEG ? 'set' : dW > 0 ? 'L' : 'R';
  const gearNow = parking ? cur.gear : S.found && !S.detected && st.dist !== null ? 'D' : null;
  // The card shows one task at a time: turn the wheel while stopped, then drive.
  const moving = Math.abs(S.v) > 0.05;
  const turning = parking && !st.stop && (tState === 'L' || tState === 'R') && !moving;
  let title = st.l1 || st.kick, sub = st.l2, color = '#8a8d91';
  let act = st.stop ? 'stop' : gearNow === 'D' ? 'D' : 'wheel';
  if (parking) {
    color = stepColor(0, left, true, true);
    act = st.stop ? 'stop' : turning ? 'turn' + tState : cur.gear;
    // the instruction only: which way to turn or drive (the amount is the bar and the number)
    title = st.stop ? st.ph || 'Stop' : turning ? (tState === 'L' ? 'Turn left' : 'Turn right') : cur.gear === 'R' ? 'Reverse' : 'Forward';
    sub = DEMO || st.stop ? '' : S.note || '';
  } else if (S.phase === 'done') {
    title = 'Parked'; sub = ''; act = 'done';        // a tick, no score (the workbench keeps its rating)
    color = stepColor(0, 1, true, true);
  } else {
    if (S.found && !S.detected) color = stepColor(0, 1, true, true);
    if (st.stop) title = st.ph || 'Stop';
    const sensor = { depth: 'The depth camera', lidar: 'The LiDAR', surround: 'The cameras' }[UI.sense] || 'The rear camera';
    if (!sub && !S.found && S.phase !== 'failed') sub = PER.report ? `${sensor} measures the reported space` : `${sensor} ${hasMirror() ? 'look' : 'looks'} for a free space`;
  }
  if (st.danger) act = 'stop';
  const q = $('qNow');
  // Which task is on the card: steps left and turn or drive. A change is a takeover; it was
  // done right when the wheel just got set (same step, now the drive) or the drive finished (the
  // next step, the step index one on, not a new plan). A turn is ticked once per step, however
  // often a hand on the wheel crosses the mark. (Before the card changes: the takeover copies it.)
  // Before a plan: searching, the space found (drive to the stop point, stop), planning. A stop
  // at the end of a drive, a warning, or the turn's direction changes the card in place (cardSwap).
  const idleKey = S.phase === 'failed' ? 'failed' : S.detected ? 'noplan' : S.phase === 'detect' ? 'plan'
    : !S.found ? 'search' : st.stop || (st.dist !== null && st.dist !== undefined) ? 'found' : 'plan';
  const cardKey = parking ? 'k' + left + (turning ? 't' : 'd') : S.phase === 'done' ? 'done' : idleKey;
  const pq = S.qCard, look = act + '|' + title + '|' + (st.danger ? 1 : 0);
  if (!pq || pq.key !== cardKey) {
    let ok = false;
    if (pq && parking && pq.parking) {
      if (pq.turning && !turning && left === pq.left && tState === 'set') ok = S.qOkLast !== pq.key;
      else if (left === pq.left - 1 && S.stepIdx === pq.stepIdx + 1) ok = true;
      if (ok) S.qOkLast = pq.key;
    } else if (pq && pq.parking && cardKey === 'done') ok = true;
    if (pq) cardTakeover(ok);
    S.qCard = { key: cardKey, parking, turning, left, stepIdx: S.stepIdx };
  } else if (S.qLook !== look) cardSwap();
  S.qLook = look;
  setStyle(q, '--c', color);
  if (q.dataset.act !== act) {
    q.dataset.act = act;
    setAttr($('qBigPath'), 'd', BIG_ICON[act] || '');
  }
  q.classList.toggle('done', S.phase === 'done');
  q.classList.toggle('stop', !!st.stop); q.classList.toggle('danger', !!st.danger);
  setText('qTitle', title); setText('qSub', sub || '');
  fitText($('qTitle'));
  // the amount: the turns to go, or the drive (driven / to drive) with its bar
  const show = turning || (st.dist !== null && st.dist !== undefined);
  q.classList.toggle('nodist', !show); q.classList.toggle('turning', turning);
  if (turning) {
    // the turn as a bar, like the drive: from where the wheel stood when this turn began to the
    // instructed angle (which may move a little as the plan adjusts); turned / to turn
    const key = S.stepIdx + ':' + tState;
    if (!S.turnRef || S.turnRef.key !== key) S.turnRef = { key, from: S.wheelDeg };
    const total = Math.abs(tgt - S.turnRef.from), done = total > 1 ? clamp(1 - Math.abs(dW) / total, 0, 1) : 1;
    setStyle($('qProg'), 'width', (100 * done).toFixed(1) + '%');
    setText('qDistNow', fmtTurns(done * total / 360)); setText('qDistOf', ' / ' + fmtTurns(total / 360) + (total > 360 ? ' turns' : ' turn'));
  } else S.turnRef = null;
  if (!turning && show) {
    const of = st.distOf > 0 ? st.distOf : st.dist;
    setStyle($('qProg'), 'width', (of > 0 ? clamp(100 * (1 - st.dist / of), 0, 100) : 100).toFixed(1) + '%');
    setText('qDistNow', Math.max(0, of - st.dist).toFixed(1)); setText('qDistOf', ' / ' + of.toFixed(1) + ' m');
  }
  q.classList.toggle('aligned', !!wheelAligned());
  // the tasks after this one: the drive of this step if the wheel is still to be turned, then
  // each later step as its turn (when the wheel moves) and its drive
  const items = [];
  if (parking) {
    if (turning) items.push({ key: 'k' + left + 'd', kind: 'd', gear: cur.gear, dist: cur.dist, tag: cur.tag, until: cur.until, color });
    for (let i = S.stepIdx + 1; i < S.desc.length; i++) {
      const d = S.desc[i], o = i - S.stepIdx, c = stepColor(o, left, true), k = 'k' + (S.desc.length - i), dWi = d.wheelDeg - S.desc[i - 1].wheelDeg;
      const hasTurn = turnOf(dWi) !== 'keep';
      if (hasTurn) items.push({ key: k + 't', kind: 't', dW: dWi, wheel: d.wheelDeg, fullLock: d.fullLock, color: c, newStep: true });
      items.push({ key: k + 'd', kind: 'd', gear: d.gear, dist: d.dist, tag: d.tag, until: d.until, color: c, newStep: !hasTurn });
    }
  }
  $('qNext').classList.toggle('empty', !items.length);
  fitCard(q);                      // (after every class and text of the card is set)
  syncChips($('qChips'), items, cardKey);
}

// ----------------------------------------------------------------------------------
// Rendering
// ----------------------------------------------------------------------------------
const rtRear = makeRT(), rtFront = makeRT();
// The screen shows the camera in the direction of travel: the rear camera when reversing or
// about to, the front camera when driving forward (to the stop point, nose in, the swing out
// before backing in). When the rear camera searches for the space (the lab), the rear camera
// throughout; in the demo the top view is shown until the steps begin (topViewOn).
function screenFront() {
  if (!UI.known && !UI.nose && !hasMirror()) return false;
  const cur = S.segs[S.stepIdx];
  // (you drive: the speed has a sign, and after a stop, or running into something, the camera you
  // drove with stays CAM_HOLD s before the plan's way; the auto driver's speed is positive, the
  // step gives the way)
  const dir = UI.manual && Math.abs(S.v) > 0.05 ? Math.sign(S.v) : UI.manual && S.camDir && S.manStill < CAM_HOLD ? S.camDir : S.phase === 'done' || S.phase === 'failed' ? S.camDir || -1
    : S.detected && cur ? Math.sign(cur.s) : !S.detected ? 1 : S.camDir || -1;
  S.camDir = dir;
  return dir > 0;
}
// Element sizes come from a ResizeObserver. Read as clientWidth every frame, right after the
// screen's text had changed, each read forced a synchronous layout (about 1 ms a frame).
const SIZES = new WeakMap();
const sizeRO = new ResizeObserver(es => { for (const e of es) SIZES.set(e.target, { w: Math.round(e.contentRect.width), h: Math.round(e.contentRect.height) }); });
function elSize(el) {
  let z = SIZES.get(el);
  if (!z) { z = { w: el.clientWidth, h: el.clientHeight }; SIZES.set(el, z); sizeRO.observe(el); }
  return z;
}
// rate 2: drawn every other frame (about 30 a second) in the demo and the split view, where this
// camera image is a small dashboard panel; in the workbench it is the main view and keeps the
// full rate.
const cameraView = { el: $('cvCam'), cam: rearCam, rt: rtRear, mirror: false, k: 0.42, main: true, rate: DEMO || EXPLORE ? 2 : 1, res: () => DEMO ? SCREEN.res : dpr };
const views = [cameraView];
// Phones and portrait windows (body.flat) hide the driver's view and the overhead view: not rendered.
const flatLayout = () => document.body.classList.contains('flat');
if (EXPLORE) views.push({ el: $('cvDrive'), cam: orbitCam, main: true });
else if (DEMO) views.push({ el: $('cvDrive'), cam: driverCam, main: true, drive: true, res: driverResolution, skip: flatLayout }, { el: $('cvPip'), cam: pipCam, rate: 2, skip: () => flatLayout() || $('pip').classList.contains('min') });
else views.push(
  { el: $('cvTop'), cam: topCam, top: true },
  { el: $('cvSide'), cam: sideCam, skip: () => UI.sense !== 'exact' },
  { el: $('cvFront'), cam: frontCam, rt: rtFront, mirror: false, k: 0.3 },
  { el: $('cvOrbit'), cam: orbitCam },
);
const topView = views.find(v => v.top);
for (const v of views) v.ctx = v.el.getContext('2d');
// The loop runs only while a view is on screen and the tab is shown. Inside the project page
// the demo is a frame: the observer measures against the top-level window, so scrolling the
// demo out of view stops it too. Stopped means no frames requested: nothing is computed.
let visible = true;
const io = new IntersectionObserver(es => { for (const e of es) e.target._vis = e.isIntersecting; visible = views.some(v => v.el._vis); wake(); }, { threshold: 0 });
views.forEach(v => io.observe(v.el));
document.addEventListener('visibilitychange', () => wake());
// Canvas pixels per CSS pixel. The demo's canvas is rendered at a fixed size and scaled down on
// phones anyway, so a phone with a 3x screen does not need 3x the fill rate: 1 is sharp there.
const COARSE = matchMedia('(pointer: coarse)').matches;
const dpr = Math.min(window.devicePixelRatio || 1, DEMO ? (COARSE ? 1 : 1.25) : 1.5);
// Supersample the cockpit, including its bezel, without letting large windows or phones
// multiply the render-target memory and fill rate without bound.
function driverResolution() {
  const { w, h } = elSize($('cvDrive'));
  return Math.min(COARSE ? 1.25 : 2, Math.max(1.5, window.devicePixelRatio || 1),
    Math.max(1, Math.sqrt(2400000 / Math.max(1, w * h))));
}
// The parking screen in the demo: its CSS size, and how big it appears (the camera image
// inside it is rendered at that size, not at its untransformed layout size).
const SCREEN = { ...SCREEN_PX, res: dpr, key: "" };

function topFrame() {
  // Box around the car now, the slot and (once known) the plan; at least 22 m x 13 m.
  const pts = [S.pose, SC.goal];
  if (S.approach && S.stepIdx === 0 && S.segs.length) pts.push(PC.advance(S.stepStart, S.segs[0].k, S.segs[0].s));
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const p of pts) {
    const b = PC.carBox(p, SC.car);
    x0 = Math.min(x0, b.cx - 3); x1 = Math.max(x1, b.cx + 3); y0 = Math.min(y0, b.cy - 3); y1 = Math.max(y1, b.cy + 3);
  }
  return { cx: (x0 + x1) / 2, cy: (y0 + y1) / 2, hw: Math.max(11, (x1 - x0) / 2 + 1), hh: Math.max(6.5, (y1 - y0) / 2 + 1) };
}

function updateCameras() {
  placeCarCams();
  if (DEMO) { updateDemoCams(); return; }
  const f = topFrame();
  if (!S.view) S.view = f;
  for (const k of ['cx', 'cy', 'hw', 'hh']) S.view[k] += (f[k] - S.view[k]) * 0.08;
  const v = topView, tz = elSize(v.el), aspect = tz.w / Math.max(1, tz.h);
  let hw = S.view.hw, hh = S.view.hh;
  if (hw / hh > aspect) hh = hw / aspect; else hw = hh * aspect;
  Object.assign(topCam, { left: -hw, right: hw, top: hh, bottom: -hh });
  topCam.position.copy(v3(S.view.cx, S.view.cy, 80)); topCam.lookAt(v3(S.view.cx, S.view.cy, 0)); topCam.updateProjectionMatrix();
  if (UI.follow) {
    const p = S.pose, c = Math.cos(p.th), s = Math.sin(p.th);
    const tgt = v3(p.x + SC.car.c0 * c, p.y + SC.car.c0 * s, 0.6);
    const delta = tgt.clone().sub(controls.target);
    controls.target.add(delta); orbitCam.position.add(delta);
  }
  controls.update();
}

// Demo cameras: the driver's eyes (fixed in the car, the steering wheel turning with the
// wheel angle), the fixed overhead view, and the parking screen pinned onto the
// dashboard display by a projective CSS transform.
const pip = { t: null, fix: null, last: performance.now() };
function updateDemoCams() {
  if (EXPLORE) {
    // the free view follows the car gently; dragging turns it, the wheel zooms
    const p = S.pose, tgt = v3(p.x + SC.car.c0 * Math.cos(p.th), p.y + SC.car.c0 * Math.sin(p.th), 0.6);
    const delta = tgt.sub(controls.target).multiplyScalar(0.06);
    controls.target.add(delta); orbitCam.position.add(delta); controls.update();
    return;
  }
  const cab = EGO.cabin;
  EGO.root.updateMatrixWorld(true);
  cab.spin.rotation.z = S.wheelDeg * DEG;
  const M = EGO.root.matrixWorld;
  const dv = views[1];
  // Narrow windows see less of the cabin sideways: the vertical field opens up so the
  // display stays in the picture. The pitch keeps the display's lower edge at the bottom of
  // the picture whatever the field, so a taller one shows more windscreen, not the footwell.
  const dz = elSize(dv.el), asp = dz.w / Math.max(1, dz.h);
  driverCam.fov = cab.fov * Math.max(1, 1.6 / asp); driverCam.aspect = asp;
  const cy = Math.cos(cab.yaw), sy = Math.sin(cab.yaw);
  let pitch = Infinity;
  for (const p of cab.low) pitch = Math.min(pitch, Math.atan2(p.y, p.x * cy + p.z * sy) + driverCam.fov * DEG / 2);
  const look = cab.eye.clone().add(new THREE.Vector3(Math.cos(pitch) * cy, Math.sin(pitch), Math.cos(pitch) * sy));
  driverCam.position.copy(cab.eye).applyMatrix4(M);
  driverCam.up.set(0, 1, 0); driverCam.lookAt(look.applyMatrix4(M));
  driverCam.updateProjectionMatrix(); driverCam.updateMatrixWorld();
  // overhead: one fixed view per run (it does not turn or follow the car)
  const pz = elSize(views[2].el), pasp = pz.w / Math.max(1, pz.h);
  if (!pip.fix || pip.fix.sc !== SC || Math.abs(pip.fix.asp - pasp) > 0.01) pipFrame(pasp);
  placeScreen();
}
// The overhead view: from behind the car's approach and across the lane from the space, raised
// and angled down at it. The distance is the smallest that keeps the space, the lane before it
// and the lane beyond it (where a back-in manoeuvre swings out) in the picture, so every arc
// shows; the car drives in from the near edge.
function pipFrame(asp) {
  const c = SC.car, sl = SC.slot, th = SC.lane.th, ux = Math.cos(th), uy = Math.sin(th);
  const pts = [];
  const boxPts = b => { const cb = Math.cos(b.th), sb = Math.sin(b.th);
    for (const [u, w] of [[-1, -1], [1, -1], [1, 1], [-1, 1]]) pts.push({ x: b.cx + u * b.hx * cb - w * b.hy * sb, y: b.cy + u * b.hx * sb + w * b.hy * cb }); };
  boxPts(sl);
  // along the lane from the space: back in swings out beyond it, nose in stops before it
  const along = (sl.cx - SC.start.x) * ux + (sl.cy - SC.start.y) * uy;
  const laneAt = d => ({ cx: SC.start.x + (along + d) * ux, cy: SC.start.y + (along + d) * uy, th, hx: c.length / 2, hy: c.width / 2 + 0.3 });
  boxPts(laneAt(UI.nose ? -c.length - 3 : -4));
  boxPts(laneAt(UI.nose ? 3 : c.length + 2.5));
  // the space lies to one side of the lane (n = the lane's left normal); the camera stands back
  // along the lane and out to the other side
  const lat = -(sl.cx - SC.start.x) * uy + (sl.cy - SC.lane.y) * ux, away = lat < 0 ? 1 : -1;
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const p of pts) { x0 = Math.min(x0, p.x); x1 = Math.max(x1, p.x); y0 = Math.min(y0, p.y); y1 = Math.max(y1, p.y); }
  const tgt = v3((x0 + x1) / 2, (y0 + y1) / 2, 0);
  const az = 28 * DEG, el = 50 * DEG;
  const hx = -Math.cos(az) * ux + away * Math.sin(az) * -uy, hy = -Math.cos(az) * uy + away * Math.sin(az) * ux;
  const dir = v3(hx, hy).normalize().multiplyScalar(Math.cos(el)).setY(Math.sin(el));
  pipCam.aspect = asp; pipCam.updateProjectionMatrix();
  const fits = d => {
    pipCam.position.copy(tgt).addScaledVector(dir, d); pipCam.lookAt(tgt); pipCam.updateMatrixWorld();
    return pts.every(p => { const q = v3(p.x, p.y, 0.3).project(pipCam); return q.z < 1 && Math.abs(q.x) < 0.9 && Math.abs(q.y) < 0.86; });
  };
  let lo = 4, hi = 160;
  for (let i = 0; i < 24; i++) { const m = (lo + hi) / 2; if (fits(m)) hi = m; else lo = m; }
  fits(hi);
  pip.t = tgt; pip.fix = { sc: SC, asp };
}
// The rear-view mirror's picture: the scene from the view's position reflected in the mirror's
// plane, looking at the mirror, its near plane at the glass (nothing in front of the mirror shows).
// Drawn only when the driver's view is (when the car moves), at most every other frame: about
// 1 ms a frame on average on the laptop's GPU while moving (2.2 ms each time; draw calls, the mirror
// sees the whole street). ?nomirror turns it into plain silvered glass.
const MIRROR = !/[?&]nomirror/.test(location.search);
const mirrorCam = new THREE.PerspectiveCamera(20, 4, 0.1, 400), _mc = new THREE.Vector3(), _mn = new THREE.Vector3(), _me = new THREE.Vector3(), _mf = new THREE.Vector3(), _mcut = new THREE.Plane();
function renderMirror(viewW) {
  const m = EGO && EGO.cabin && EGO.cabin.mirror;
  if (m && frameNo - (m.at || -9) >= 2) {              // at most every other frame: half the cost, and a small mirror
    m.at = frameNo;
    m.face.updateMatrixWorld();
    _mn.set(0, 0, 1).transformDirection(m.face.matrixWorld);
    mirrorShot(m, _mn, viewW * 0.2);
  }
  // The side mirrors (those in the picture), set as a driver sets them for parking: looking back
  // along the car's flank, the body just in the inner edge, tipped down about 12 degrees so the
  // ground beside the rear wheel and the painted lines there are in the lower half. That aim is
  // the normal at the glass's centre; the glass curves away from it (MIRROR_SPEC, sideShot).
  for (const sm of (EGO && EGO.sideMirrors) || []) {
    if (frameNo - (sm.at || -9) < 2) continue;
    sm.face.updateMatrixWorld();
    _mc.setFromMatrixPosition(sm.face.matrixWorld);
    const q = _me.copy(_mc).project(driverCam);
    if (q.z > 1 || Math.abs(q.x) > 1.15 || Math.abs(q.y) > 1.15) continue;
    sm.at = frameNo;
    const toEye = _me.copy(driverCam.position).sub(_mc).normalize();
    _mn.set(-1, -0.17, 0.1 * sm.side).normalize().transformDirection(EGO.root.matrixWorld).add(toEye).normalize();
    // (the own car's windows, hidden from the driver's view, are seen from outside here)
    const gl = EGO.glass.map(o => o.visible); EGO.glass.forEach(o => { o.visible = true; });
    // everything in front of the glass (the housing, its bezel and arm) is cut away: the camera
    // sits on the glass, and without the cut the mirror showed its own back
    _mcut.setFromNormalAndCoplanarPoint(_mf.set(-1, 0, 0).transformDirection(sm.face.matrixWorld), _mc).constant += 0.001;
    renderer.clippingPlanes = [_mcut];
    try { sideShot(sm, _mn, viewW * 0.14); } finally { renderer.clippingPlanes = []; EGO.glass.forEach((o, i) => { o.visible = gl[i]; }); }
  }
}
// Side mirror glass, curved as the real ones are. UN ECE R46 (Europe) asks a car's main exterior
// mirror to be flat or convex, radius at least 1200 mm, and allows an aspherical outer zone whose
// start is marked by a dashed line; FMVSS 111 (US) asks the passenger's mirror to be convex with
// an average radius of 889 to 1651 mm ("objects in mirror are closer than they appear"). Here the
// passenger's (right) mirror is spherical, R 1.4 m; the driver's (left) is spherical, R 1.8 m,
// over the inner 70 % of its width, then aspherical across the width only, its curvature growing to that of a
// 0.4 m radius at the outer edge, as European driver's mirrors are. The radii are assumptions
// inside those rules; the exact profiles are the makers'.
const MIRROR_SPEC = { right: { R0: 1.4, asph: 0, R1: 1.4 }, left: { R0: 1.8, asph: 0.3, R1: 0.4 } };
// The slope of the glass across its width at u (m from the centre, + outward): u / R0 on the
// spherical part, then a curvature growing linearly to 1 / R1 at the edge (half width hw).
function mirrorSlope(u, s, hw) {
  const u1 = s.asph ? hw * (1 - 2 * s.asph) : 1e9;
  if (u <= u1) return u / s.R0;
  const d = u - u1;
  return u / s.R0 + (1 / s.R1 - 1 / s.R0) * d * d / (2 * (hw - u1));
}
// Per pixel: the ray from the eye to the glass, reflected off the curved surface's normal there,
// looked up in a wide picture taken from the glass's centre (sideShot). The glass is about 20 cm
// across and what it shows is metres away, so one viewpoint for that picture is close enough.
function curvedMirrorMat(rt, s, hw) {
  const u1 = s.asph ? hw * (1 - 2 * s.asph) : 1e9;
  return new THREE.ShaderMaterial({
    uniforms: { map: { value: rt.texture }, tint: { value: new THREE.Color(0xd4d8db) }, eye: { value: new THREE.Vector3() }, C: { value: new THREE.Vector3() },
      n0: { value: new THREE.Vector3() }, eu: { value: new THREE.Vector3() }, ev: { value: new THREE.Vector3() }, az: { value: new THREE.Vector3() }, ay: { value: new THREE.Vector3() },
      vp: { value: new THREE.Matrix4() }, mw: { value: new THREE.Matrix4() }, R0: { value: s.R0 }, R1: { value: s.R1 }, u1: { value: u1 }, hw: { value: hw } },
    // vW uses the glass's pose from when the picture was taken (mw): the picture is made every other frame,
    // and mixing a fresh glass position with a stale eye and picture made the reflection shudder
    vertexShader: 'uniform mat4 mw; varying vec3 vW; void main(){ vW = (mw * vec4(position, 1.0)).xyz; gl_Position = projectionMatrix * viewMatrix * modelMatrix * vec4(position, 1.0); }',
    fragmentShader: `
      uniform sampler2D map; uniform vec3 tint, eye, C, n0, eu, ev, az, ay; uniform mat4 vp; uniform float R0, R1, u1, hw; varying vec3 vW;
      float slope(float u){ if (u <= u1) return u / R0; float d = u - u1; return u / R0 + (1.0 / R1 - 1.0 / R0) * d * d / (2.0 * (hw - u1)); }
      void main(){
        float u = dot(vW - C, az), v = dot(vW - C, ay);
        vec3 n = normalize(n0 + slope(u) * eu + (v / R0) * ev);
        vec3 r = reflect(normalize(vW - eye), n);
        vec4 q = vp * vec4(C + r * 60.0, 1.0);
        vec3 col = q.w > 0.0 ? texture2D(map, clamp(q.xy / q.w * 0.5 + 0.5, 0.0, 1.0)).rgb : vec3(0.2);
        col *= tint;
        if (u1 < hw && abs(u - u1) < 0.0013 && fract(v * 45.0) < 0.55) col *= 0.45;   // the aspherical zone's dashed line
        gl_FragColor = vec4(col, 1.0);
        #include <tonemapping_fragment>
        #include <colorspace_fragment>
      }` });
}
const _sa = new THREE.Vector3(), _sb = new THREE.Vector3(), _su = new THREE.Vector3(), _sv = new THREE.Vector3(), _sr = new THREE.Vector3(), _sp = new THREE.Vector3();
// The side mirror's picture: from the glass's centre along the ray reflected there, just wide
// enough for the rays reflected at the glass's edges and corners.
function sideShot(m, n0, px) {
  const f = m.face, s = m.spec, U = f.material.uniforms, hw = m.w / 2, hh = m.h / 2;
  _mc.setFromMatrixPosition(f.matrixWorld);
  const eye = driverCam.position;
  const az = _sa.set(0, 0, m.side).transformDirection(EGO.root.matrixWorld), ay = _sb.set(0, 1, 0).transformDirection(EGO.root.matrixWorld);
  const eu = _su.copy(az).addScaledVector(n0, -az.dot(n0)).normalize(), ev = _sv.copy(ay).addScaledVector(n0, -ay.dot(n0)).normalize();
  const refl = (u, v, out) => {
    const P = _sp.copy(_mc).addScaledVector(az, u).addScaledVector(ay, v);
    const n = _me.copy(n0).addScaledVector(eu, mirrorSlope(u, s, hw)).addScaledVector(ev, v / s.R0).normalize();
    const d = out.copy(P).sub(eye).normalize();
    return d.addScaledVector(n, -2 * d.dot(n));
  };
  refl(0, 0, _sr);
  mirrorCam.position.copy(_mc); mirrorCam.up.set(0, 1, 0); mirrorCam.lookAt(_sp.copy(_mc).add(_sr)); mirrorCam.updateMatrixWorld();
  const inv = mirrorCam.matrixWorldInverse;
  let tx = 0.05, ty = 0.05;
  for (const [a, b] of [[-1, -1], [-1, 1], [1, -1], [1, 1], [0, -1], [0, 1], [-1, 0], [1, 0]]) {
    const r = refl(a * hw, b * hh, _sr).transformDirection(inv);
    if (r.z < -1e-3) { tx = Math.max(tx, Math.abs(r.x / -r.z)); ty = Math.max(ty, Math.abs(r.y / -r.z)); }
  }
  mirrorCam.fov = 2 * Math.atan(ty * 1.04) / DEG; mirrorCam.aspect = tx / ty;
  mirrorCam.near = 0.02; mirrorCam.updateProjectionMatrix();
  U.eye.value.copy(eye); U.C.value.copy(_mc); U.n0.value.copy(n0); U.eu.value.copy(eu); U.ev.value.copy(ev); U.az.value.copy(az); U.ay.value.copy(ay);
  U.vp.value.multiplyMatrices(mirrorCam.projectionMatrix, inv); U.mw.value.copy(f.matrixWorld);
  const pw = Math.max(96, Math.min(640, Math.round(px * Math.max(1, mirrorCam.aspect)))), ph = Math.max(48, Math.round(pw / mirrorCam.aspect));
  if (m.rt.width !== pw || m.rt.height !== ph) m.rt.setSize(pw, ph);
  f.visible = false;
  renderer.setRenderTarget(m.rt); renderer.setScissorTest(false);
  renderer.render(scene, mirrorCam);
  renderer.setRenderTarget(null);
  f.visible = true;
}
// One mirror's picture: the scene from the eye reflected in the mirror's plane (normal n),
// looking at the mirror, its near plane at the glass. wide: a convex mirror's wider field (the
// side mirrors: a flat one shows a few degrees, mostly the own car's flank).
function mirrorShot(m, n, px, wide = 1) {
  const f = m.face;
  _mc.setFromMatrixPosition(f.matrixWorld);
  const d = _me.copy(driverCam.position).sub(_mc).dot(n);
  _me.copy(driverCam.position).addScaledVector(n, -2 * d);
  const L = _me.distanceTo(_mc);
  mirrorCam.position.copy(_me); mirrorCam.up.set(0, 1, 0); mirrorCam.lookAt(_mc);
  mirrorCam.fov = 2 * Math.atan(wide * m.h / 2 / L) / DEG; mirrorCam.aspect = m.w / m.h;
  mirrorCam.near = L * 0.98; mirrorCam.updateProjectionMatrix();
  const pw = Math.max(64, Math.min(512, Math.round(px))), ph = Math.max(16, Math.round(pw * m.h / m.w));
  if (m.rt.width !== pw || m.rt.height !== ph) m.rt.setSize(pw, ph);
  f.visible = false;
  renderer.setRenderTarget(m.rt); renderer.setScissorTest(false);
  renderer.render(scene, mirrorCam);
  renderer.setRenderTarget(null);
  f.visible = true;
}
function setCabinClip(on) {
  const c = EGO && EGO.clip;
  if (!c) return;
  const b = c.box, M = EGO.root.matrixWorld, n = new THREE.Vector3();
  [[-1, 0, 0, b.x0], [1, 0, 0, -b.x1], [0, 0, -1, -b.hz], [0, 0, 1, -b.hz], [0, -1, 0, b.y0]]
    .forEach((d, i) => c.planes[i].set(n.set(d[0], d[1], d[2]), d[3]).applyMatrix4(M));
  if (!on) c.planes[4].set(n.set(0, -1, 0), 1e6);      // clips only above 1000 km: nothing
}
function placeScreen() {
  const sc = $('screen'), cab = EGO.cabin;
  if (document.body.classList.contains('flat')) return;
  cab.screen.updateMatrixWorld(true);
  const { w: W, h: H } = elSize(views[1].el);
  const P = [[-1, 1], [1, 1], [1, -1], [-1, -1]].map(([u, v]) => {
    const q = new THREE.Vector3(u * cab.sw / 2, v * cab.sh / 2, 0.008).applyMatrix4(cab.screen.matrixWorld).project(driverCam);
    return [(q.x + 1) / 2 * W, (1 - q.y) / 2 * H];
  });
  const key = P.map(p => p[0].toFixed(1) + ',' + p[1].toFixed(1)).join(' ');
  if (key === SCREEN.key) return;
  SCREEN.key = key;
  sc.style.transform = homography(SCREEN.w, SCREEN.h, P);
  SCREEN.P = P; placePip();
  // This controls only the camera canvas, not the CSS text or the 3D screen bezel.
  SCREEN.res = clamp(Math.hypot(P[1][0] - P[0][0], P[1][1] - P[0][1]) / SCREEN.w * dpr * 1.35, 0.85, dpr);
}
// The overhead view in the top right corner: 28% of the width (200 to 400 px), smaller if needed
// so it ends above the dashboard display wherever the two share columns. The control bar on the
// left ends before it (--pip-w).
const PIP_GAP = 8;
function placePip() {
  const el = $('pip'), demo = $('demo'), P = SCREEN.P;
  if (!P || EXPLORE || document.body.classList.contains('flat')) return;
  const { w: W } = elSize(views[1].el), bar = document.querySelector('#demo .dbar');
  if (!placePip.bar) {        // the bar's width on one line (its content does not change)
    const st = bar.style; st.maxWidth = 'none'; st.flexWrap = 'nowrap';
    placePip.bar = bar.offsetWidth; st.maxWidth = st.flexWrap = '';
  }
  // the overhead view gives way so the bar stays on one line, down to 160 px
  // The display's top edge (TL to TR) at x; a view w wide at the top right must end above it there.
  const yAt = x => { const t = clamp((x - P[0][0]) / Math.max(1, P[1][0] - P[0][0]), 0, 1); return P[0][1] + t * (P[1][1] - P[0][1]); };
  const fitAbove = (w, floor) => {
    const left = W - PIP_GAP - w;
    if (Math.max(...P.map(p => p[0])) <= left) return w;
    return Math.max(floor, Math.min(w, (Math.min(yAt(left), yAt(W), P[1][1]) - 2 * PIP_GAP) * 16 / 10));
  };
  // the overhead view gives way so the bar stays on one line, down to 160 px
  let w = fitAbove(Math.max(Math.min(160, 0.28 * W), Math.min(clamp(0.28 * W, 200, 400), W - placePip.bar - 3 * PIP_GAP)), 120);
  demo.style.setProperty('--pip-w', (el.classList.contains('min') ? 34 : w).toFixed(0) + 'px');
  // enlarged: over the scene and the menu (which keeps its room for the small view), at most 60 %
  // of the width, still above the display
  if (el.classList.contains('big')) w = fitAbove(Math.max(w, 0.6 * W), w);
  el.style.width = w.toFixed(0) + 'px';
  fitBar();
}
// The menu along the top stays on one line and fits the frame: beside the overhead view (or, in
// the second demo, the screen panel), scaled down when it does not fit. (Phones held upright, the
// flat layout, keep it in the flow, wrapping.) Runs on layout changes only: it reads layout.
function fitBar() {
  const bar = document.querySelector('#demo .dbar'), st = bar.style;
  if (!DEMO || document.body.classList.contains('flat')) { st.transform = st.maxWidth = st.flexWrap = ''; return; }
  st.maxWidth = 'none'; st.flexWrap = 'nowrap'; st.transformOrigin = '0 0';
  const W = $('demo').clientWidth, nat = bar.offsetWidth;
  const avail = EXPLORE ? W - $('screen').offsetWidth - 32
    : W - (parseFloat($('demo').style.getPropertyValue('--pip-w')) || 0) - 3 * PIP_GAP;
  const sc = nat > 0 ? Math.min(1, avail / nat) : 1;
  st.transform = sc < 0.999 ? `scale(${sc.toFixed(3)})` : '';
}
// CSS matrix3d taking the rectangle (0,0)-(w,h) onto the quad P (TL, TR, BR, BL).
function homography(w, h, P) {
  const adj = m => [m[4] * m[8] - m[5] * m[7], m[2] * m[7] - m[1] * m[8], m[1] * m[5] - m[2] * m[4],
    m[5] * m[6] - m[3] * m[8], m[0] * m[8] - m[2] * m[6], m[2] * m[3] - m[0] * m[5],
    m[3] * m[7] - m[4] * m[6], m[1] * m[6] - m[0] * m[7], m[0] * m[4] - m[1] * m[3]];
  const mm = (a, b) => { const c = []; for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) { let t = 0; for (let k = 0; k < 3; k++) t += a[3 * i + k] * b[3 * k + j]; c.push(t); } return c; };
  const mv = (m, v) => [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2], m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
  const basis = (q) => {
    const m = [q[0][0], q[1][0], q[2][0], q[0][1], q[1][1], q[2][1], 1, 1, 1];
    const v = mv(adj(m), [q[3][0], q[3][1], 1]);
    return mm(m, [v[0], 0, 0, 0, v[1], 0, 0, 0, v[2]]);
  };
  // corner order for the basis: TL, TR, BL, then BR
  const src = basis([[0, 0], [w, 0], [0, h], [w, h]]), dst = basis([P[0], P[1], P[3], P[2]]);
  const m = mm(dst, adj(src)), t = m.map(x => x / m[8]);
  return `matrix3d(${[t[0], t[3], 0, t[6], t[1], t[4], 0, t[7], 0, 0, 1, 0, t[2], t[5], 0, t[8]].map(x => x.toFixed(9)).join(',')})`;
}

let frameNo = 0, sceneVer = 0;
// ?perf: time the parts of each frame (ms summed in __sim.PERF; ?perf=gpu waits for the GPU after
// each part, so its time lands there). Off without the flag: one null check per part.
const PERF = /[?&]perf/.test(location.search) ? { gpu: /[?&]perf=gpu/.test(location.search), t: {}, n: 0 } : null;
const perfMark = (k, t0) => {
  if (PERF.gpu) renderer.getContext().finish();
  const t = performance.now(); PERF.t[k] = (PERF.t[k] || 0) + t - t0; return t;
};
// The lot does not move, only the car: the shadow map and the driver's view (which shows no
// helpers) are redrawn only when the scene was rebuilt or the car or its wheel moved.
const carSig = () => sceneVer + ':' + S.pose.x.toFixed(3) + ',' + S.pose.y.toFixed(3) + ',' + S.pose.th.toFixed(4) + ',' + S.wheelDeg.toFixed(1);
// ----------------------------------------------------------------------------------
// Top view (the demo, before the steps): what the sensors have found so far, drawn plainly around
// the car, the way driver displays show it: a light ground, the painted lines the mirror camera
// picked out, a plain grey car for each parked car found (bays: a bay the camera judged occupied,
// or one where the side sensor echoed off a car; kerbside: a stretch of side-sensor echoes), the
// free space in green, outlined while only the camera thinks so and filled once the side sensor
// confirms it, and the stop point. The car's own pose comes from the simulator (as odometry
// would give it); parked cars on both sides come from the corresponding sensors.
// ----------------------------------------------------------------------------------
const TOPC = { bg: 0xe2e5e9, paint: 0xffffff, walk: 0xf0f2f4, kerb: 0xbfc5cc, car: 0x8a9099, glass: 0x3d444d, tyre: 0x30353c, green: 0x2fb457 };
const TOP = { scene: new THREE.Scene(), cam: new THREE.PerspectiveCamera(30, 1, 1, 200), rt: null, key: '', cars: [], lines: [], bays: [],
  tracker: null, ego: null, egoKey: '', th: null, last: 0, CAR: { L: 4.4, W: 1.82, H: 1.45 } };
TOP.scene.background = new THREE.Color(TOPC.bg);
TOP.scene.fog = new THREE.Fog(TOPC.bg, 34, 52);
TOP.scene.add(new THREE.HemisphereLight(0xffffff, 0x8d949e, 2.2));
{ const d = new THREE.DirectionalLight(0xffffff, 1.2); d.position.set(-4, 10, 5); TOP.scene.add(d); }
function topTex(w, h, draw) {
  const c = document.createElement('canvas'); c.width = w; c.height = h; draw(c.getContext('2d'), w, h);
  const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 4; return t;
}
const topMat = {
  car: new THREE.MeshLambertMaterial({ color: TOPC.car }),
  ego: new THREE.MeshLambertMaterial({ color: 0x9aa0a6 }),
  glass: new THREE.MeshLambertMaterial({ color: TOPC.glass }),
  tyre: new THREE.MeshLambertMaterial({ color: TOPC.tyre }),
  // a soft shadow under each car (a blurred box)
  shadow: new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.32, depthWrite: false, map: topTex(256, 128, (g, w, h) => {
    g.shadowColor = '#000'; g.shadowBlur = 16; g.shadowOffsetX = 1000; g.fillStyle = '#000'; g.fillRect(26 - 1000, 26, w - 52, h - 52); }) }),
  paint: new THREE.MeshBasicMaterial({ color: TOPC.paint, side: THREE.DoubleSide }),
  walk: new THREE.MeshBasicMaterial({ color: TOPC.walk, side: THREE.DoubleSide }),
  kerb: new THREE.MeshBasicMaterial({ color: TOPC.kerb, side: THREE.DoubleSide }),
  fill: new THREE.MeshBasicMaterial({ color: TOPC.green, transparent: true, opacity: 0.3, depthWrite: false, side: THREE.DoubleSide }),
  edge: new THREE.MeshBasicMaterial({ color: TOPC.green, side: THREE.DoubleSide }),
  sign: new THREE.MeshBasicMaterial({ transparent: true, depthWrite: false, map: topTex(128, 128, (g, w, h) => {
    g.fillStyle = '#fff'; g.font = `bold ${Math.round(h * 0.78)}px system-ui, -apple-system, "Segoe UI", sans-serif`;
    g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('P', w / 2, h * 0.54); }) }),
};
// A plain car, as car icons draw one, in 3D: a rounded footprint raised into a body with soft
// edges, a glass house that rounds off into the roof (the roof in the body's colour), four
// wheels, a soft shadow. Centred, x forward.
function topCar(L, W, H, bodyMat) {
  const g = new THREE.Group();
  // a rounded rectangle in the plan (x forward, y left), corner radii at the rear and the front
  const plan = (xa, xb, w, ra, rb) => {
    const sh = new THREE.Shape(), y = w / 2;
    sh.moveTo(xa + ra, -y); sh.lineTo(xb - rb, -y); sh.quadraticCurveTo(xb, -y, xb, -y + rb); sh.lineTo(xb, y - rb);
    sh.quadraticCurveTo(xb, y, xb - rb, y); sh.lineTo(xa + ra, y); sh.quadraticCurveTo(xa, y, xa, y - ra); sh.lineTo(xa, -y + ra);
    sh.quadraticCurveTo(xa, -y, xa + ra, -y);
    return sh;
  };
  // raised by h (plus the bevel, whose cap is the plan and whose walls stand bs further out)
  const raise = (sh, h, bt, bs, n) => new THREE.ExtrudeGeometry(sh, { depth: h, bevelEnabled: true, bevelThickness: bt, bevelSize: bs, bevelSegments: n, curveSegments: 6 }).rotateX(-Math.PI / 2);
  const zB = 0.22, zT = 0.5 * H + 0.03, e = 0.12;
  const body = new THREE.Mesh(raise(plan(-L / 2 + e, L / 2 - e, W - 2 * e, 0.38, 0.5), zT - zB - 2 * e, e, e, 3), bodyMat);
  body.position.y = zB + e; g.add(body);
  // the glass house: its walls hidden in the body, its top bevel the windows, sloping in to the roof
  const bs = 0.26, bt = H - zT - 0.02, xr = -0.36 * L + bs, xf = 0.1 * L - bs, wr = 0.84 * W - 2 * bs;
  const glass = new THREE.Mesh(raise(plan(xr, xf, wr, 0.18, 0.22), 0.1, bt, bs, 4), topMat.glass);
  glass.position.y = zT - 0.1; g.add(glass);
  const roof = new THREE.Mesh(raise(plan(xr + 0.05, xf - 0.05, wr - 0.1, 0.14, 0.18), 0.01, 0.02, 0.02, 1), bodyMat);
  roof.position.y = zT + bt - 0.015; g.add(roof);
  const wr0 = 0.31, wheel = new THREE.CylinderGeometry(wr0, wr0, 0.22, 18).rotateX(Math.PI / 2);
  for (const x of [-L / 2 + 0.82, L / 2 - 0.92]) for (const z of [-1, 1]) {
    const m = new THREE.Mesh(wheel, topMat.tyre); m.position.set(x, wr0, z * (W / 2 - 0.13)); g.add(m);
  }
  const sh = new THREE.Mesh(new THREE.PlaneGeometry(L + 0.9, W + 0.9).rotateX(-Math.PI / 2), topMat.shadow);
  sh.position.y = 0.014; sh.renderOrder = 1; g.add(sh);
  return g;
}
TOP.template = topCar(TOP.CAR.L, TOP.CAR.W, TOP.CAR.H, topMat.car);
TOP.template.visible = false; TOP.scene.add(TOP.template);        // (shaders compiled with it, see compileScene)
// flat street features: quads in the street frame, each layer one mesh
const topLayer = (mat, y, order) => { const m = new THREE.Mesh(new THREE.BufferGeometry(), mat); m.position.y = y; m.renderOrder = order; m.frustumCulled = false; TOP.scene.add(m); return m; };
const topWalk = topLayer(topMat.walk, 0.004, 0), topKerb = topLayer(topMat.kerb, 0.008, 0), topPaint = topLayer(topMat.paint, 0.01, 0);
const topFill = topLayer(topMat.fill, 0.018, 2), topEdge = topLayer(topMat.edge, 0.022, 3);
const topSign = new THREE.Mesh(new THREE.PlaneGeometry(1.5, 1.5).rotateX(-Math.PI / 2), topMat.sign);
topSign.renderOrder = 4; topSign.visible = false; TOP.scene.add(topSign);
// rectangles [sA, sB] x [tA, tB] in a street frame, into one layer's geometry
function topQuads(mesh, rects) {
  const pos = new Float32Array(rects.length * 18);
  rects.forEach(([F, sA, sB, tA, tB], i) => {
    const P = [[sA, tA], [sB, tA], [sB, tB], [sA, tB]].map(([s, t]) => PV.fromF(F, s, t));
    [0, 2, 1, 0, 3, 2].forEach((k, j) => pos.set([P[k].x, 0, -P[k].y], 18 * i + 3 * j));
  });
  mesh.geometry.dispose();
  mesh.geometry = new THREE.BufferGeometry(); mesh.geometry.setAttribute('position', new THREE.BufferAttribute(pos, 3));
}
// an outline (solid, or dashed) as thin rectangles
function topOutline(out, F, sA, sB, tA, tB, w, dash) {
  const lo = Math.min(tA, tB), hi = Math.max(tA, tB), sides = [[sA, sB, lo, lo, 1], [sA, sB, hi, hi, 1], [sA, sA, lo, hi, 0], [sB, sB, lo, hi, 0]];
  for (const [a, b, c, d, alongS] of sides) {
    const len = alongS ? b - a : d - c, n = dash ? Math.max(1, Math.round(len / 0.75)) : 1, step = len / n, on = dash ? step * 0.6 : step;
    for (let i = 0; i < n; i++) {
      const u0 = (alongS ? a : c) + i * step + (dash ? step * 0.2 : 0), u1 = u0 + on;
      if (alongS) out.push([F, u0 - (dash ? 0 : w / 2), u1 + (dash ? 0 : w / 2), c - w / 2, c + w / 2]);
      else out.push([F, a - w / 2, a + w / 2, u0, u1]);
    }
  }
}
// The car's own model: its size, the paint chosen for the run.
function topEgo() {
  const car = SC.car, key = [car.wheelbase, car.frontOverhang, car.rearOverhang, car.width, car.height].join();
  if (TOP.egoKey !== key) {
    if (TOP.ego) { TOP.scene.remove(TOP.ego); TOP.ego.traverse(o => { if (o.geometry && o.material !== topMat.shadow) o.geometry.dispose(); }); }
    TOP.ego = topCar(car.wheelbase + car.frontOverhang + car.rearOverhang, car.width, car.height, topMat.ego);
    TOP.scene.add(TOP.ego); TOP.egoKey = key;
  }
  topMat.ego.color.set(UI.paint ? UI.paint.c : '#9aa0a6');
  const p = S.pose, c0 = (car.wheelbase + car.frontOverhang - car.rearOverhang) / 2;
  TOP.ego.position.copy(v3(p.x + c0 * Math.cos(p.th), p.y + c0 * Math.sin(p.th)));
  TOP.ego.rotation.y = p.th;
}
// The parked cars found: each new one rises out of the ground, a known one eases to where it is
// now measured (the estimates move a little as the sensors see more of it). Stable, as a driver
// expects: a car is drawn once it was found in two updates in a row (one-off guesses never
// show); a car drawn stays, also when the sensors have moved on, and a newer estimate that
// overlaps it only moves it (a run of echoes split into cars differently, or two estimates of
// one car, do not make cars blink out and in). A car goes only where the free space was found, or
// where the side sensor has since passed its place without an echo (noCar).
function topCarsTo(list, freeAt, noCar, side) {
  const now = performance.now(), other = TOP.cars.filter(e => e.side !== side), cars = TOP.cars.filter(e => e.side === side), used = new Set();
  // the same car: the two footprints overlap (two parked cars never do), along the car by 0.2 m or
  // more and across it by most of a width (cars side by side in bays stand a bay's width apart)
  const overlaps = (e, d) => { const dx = d.x - e.tx, dy = d.y - e.ty, c = Math.cos(e.tth), s = Math.sin(e.tth);
    return Math.abs(dx * c + dy * s) < (e.tL + d.L) / 2 - 0.2 && Math.abs(-dx * s + dy * c) < 0.8 * TOP.CAR.W; };
  for (const d of list) {
    let k = -1, best = Infinity;
    cars.forEach((e, i) => { const dd = Math.hypot(e.tx - d.x, e.ty - d.y); if (dd < best && overlaps(e, d)) { best = dd; k = i; } });
    if (k >= 0) {
      const e = cars[k];
      if (used.has(e)) continue;                         // a second estimate of a car already updated
      used.add(e); e.seen++;
      if (e.seen === 2) { e.born = now; e.g.visible = true; e.sx = d.x; e.sy = d.y; }
      // a car on the screen stays near where it appeared: a newer estimate within 0.8 m of that
      // moves it (it eases there); one further off is the same car estimated differently, ignored
      if (e.seen < 2 || Math.hypot(d.x - e.sx, d.y - e.sy) < 0.8) Object.assign(e, { tx: d.x, ty: d.y, tth: d.th, tL: d.L });
    } else {
      const g = TOP.template.clone(); g.visible = false; TOP.scene.add(g);
      const e = { g, x: d.x, y: d.y, th: d.th, L: d.L, tx: d.x, ty: d.y, tth: d.th, tL: d.L, born: now, seen: 1, src: d.src, side };
      cars.push(e); used.add(e);
    }
  }
  // free: a car whose footprint reaches into the space found (by more than 0.3 m) goes
  const free = e => { if (!freeAt) return false; const q = PV.toF(freeAt.F, e.tx, e.ty), c = Math.cos(e.tth - freeAt.F.phi), sn = Math.sin(e.tth - freeAt.F.phi);
    const hs = Math.abs(c) * e.tL / 2 + Math.abs(sn) * TOP.CAR.W / 2, ht = Math.abs(sn) * e.tL / 2 + Math.abs(c) * TOP.CAR.W / 2;
    return q.s + hs > freeAt.sA + 0.3 && q.s - hs < freeAt.sB - 0.3 && q.t + ht > Math.min(freeAt.tA, freeAt.tB) + 0.3 && q.t - ht < Math.max(freeAt.tA, freeAt.tB) - 0.3; };
  let next = cars.filter(e => {
    const keep = (used.has(e) || e.seen >= 2) && !free(e) && !(noCar && noCar(e.tx, e.ty));
    if (!keep) TOP.scene.remove(e.g);
    return keep;
  });
  // two drawn cars that overlap are one: the one confirmed more often stays
  next.sort((a, b) => b.seen - a.seen);
  const kept = [];
  for (const e of next) {
    if (kept.some(k => overlaps(k, { x: e.tx, y: e.ty, L: e.tL }))) TOP.scene.remove(e.g); else kept.push(e);
  }
  TOP.cars = other.concat(kept);
}
function topClear() {
  for (const e of TOP.cars) TOP.scene.remove(e.g);
  TOP.cars = []; TOP.lines = []; TOP.bays = []; TOP.key = ''; TOP.left = { lines: [], bays: [], key: '' }; TOP.th = null;
  for (const m of [topWalk, topKerb, topPaint, topFill, topEdge]) topQuads(m, []);
  topSign.visible = false;
}
// What the sensors know now, as features and cars (only when something changed).
function topSync() {
  if (PER.tracker !== TOP.tracker || PER.leftTracker !== TOP.leftTracker) {
    TOP.tracker = PER.tracker; TOP.leftTracker = PER.leftTracker; topClear();
  }
  topSyncSide(PER.tracker, PER.us, TOP, false);
  if (PER.leftTracker) topSyncSide(PER.leftTracker, PER.leftUs, TOP.left, true);
}
function topSyncSide(tr, us, state, left) {
  const key = [tr && tr.frames, us && Math.floor(us.frames / 3), !!PER.W, S.found && !S.detected && !!S.stopAt].join();
  if (!tr || !tr.F || key === state.key) return;
  state.key = key;
  const F = tr.F, v = tr.view, car = SC.car, C = TOP.CAR, chosen = !left && PER.W && PER.W.det;
  const hits = us ? us.samples.filter(q => q.r !== null).map(q => PV.toF(F, q.x + q.ux * q.r, q.y + q.uy * q.r)) : [];
  const walk = [], kerb = [], paint = [], fill = [], edge = [], cars = [];
  let space = null;
  // the side sensor's track: where it started and where it is now (it sits at the rear, so it
  // passes a place after the mirror camera has seen it)
  const sm = us ? us.samples : [], sStart = sm.length ? PV.toF(F, sm[0].x, sm[0].y).s : Infinity, sNow = sm.length ? PV.toF(F, sm[sm.length - 1].x, sm[sm.length - 1].y).s : -Infinity;
  let noCar = null;
  if (v && v.kind === 'perpendicular') {
    // the bay lines seen (kept once seen: the camera's window moves on)
    for (const b of v.bays) for (const s of [b.s0, b.s1]) {
      const l = state.lines.find(q => Math.abs(q.s - s) < 0.3);
      if (l) Object.assign(l, { s, tE: v.tE }); else state.lines.push({ s, tE: v.tE });
    }
    for (const b of v.bays) {
      const m = (b.s0 + b.s1) / 2, o = state.bays.find(q => Math.abs((q.s0 + q.s1) / 2 - m) < 0.8);
      if (o) Object.assign(o, b, { tE: v.tE }); else state.bays.push({ ...b, tE: v.tE });
    }
    // The bays as a regular grid: the lines are painted at one pitch, so the pitch from the lines
    // seen (the spacing of neighbours, 2 to 3.4 m) fills in the lines a parked car hid from the
    // camera. Without that, a bay showed only where the camera saw both its lines.
    const ls = state.lines.map(l => l.s).sort((a, b) => a - b), d = [];
    for (let k = 1; k < ls.length; k++) if (ls[k] - ls[k - 1] > 2.0 && ls[k] - ls[k - 1] < 3.4) d.push(ls[k] - ls[k - 1]);
    const tE = v.tE, grid = [];
    if (d.length) {
      const pitch = d.sort((a, b) => a - b)[Math.floor(d.length / 2)], s0 = ls[0];
      const kA = Math.floor((Math.min(sStart, ls[0]) - 1 - s0) / pitch), kB = Math.ceil((Math.max(tr.camS + 4, ls[ls.length - 1]) - s0) / pitch);
      for (let k = kA; k <= kB; k++) {
        const g = s0 + k * pitch, seen = ls.find(q => Math.abs(q - g) < 0.35);
        grid.push(seen === undefined ? g : seen);
      }
    } else grid.push(...ls);
    for (const g of grid) paint.push([F, g - 0.06, g + 0.06, tE - 5.2, tE]);
    const cq = chosen && PV.fromF(chosen.F, (chosen.s0 + chosen.s1) / 2, chosen.tFront - 1), cm = cq && PV.toF(F, cq.x, cq.y);
    // the noses the side sensor met: echoes within 3 m of the bays' entrance
    const noses = hits.filter(p => p.t < tE + 1.0 && p.t > tE - 3.0);
    const noseIn = (a, b) => { const e = noses.filter(p => p.s > a + 0.35 && p.s < b - 0.35); return e.length >= 3 && e.filter(p => p.s > a + 0.7 && p.s < b - 0.7).length >= 2; };
    const camAt = m => { const c = state.bays.find(q => Math.abs((q.s0 + q.s1) / 2 - m) < 0.8); return c && c.swept ? !c.free : null; };
    const bayEmpty = (a, b) => camAt((a + b) / 2) === false || (sStart < a && sNow > b + 0.3 && !noseIn(a, b));
    for (let k = 0; k + 1 < grid.length; k++) {
      const a = grid[k], b = grid[k + 1], m = (a + b) / 2;
      if (b - a < 2.0 || b - a > 4.0) continue;
      if (cm && Math.abs(cm.s - m) < 0.6) { space = [F, a + 0.12, b - 0.12, tE - 0.1, tE - 5.1]; continue; }
      const e = noses.filter(p => p.s > a + 0.35 && p.s < b - 0.35);
      const passed = sStart < a && sNow > b + 0.3;
      // A bay the camera has swept and judged empty stays empty (the side sensor's beam is wide: in
      // an empty bay it still echoes off the neighbours' corners). Otherwise, passed by the side
      // sensor: a car where it echoed off a nose across the bay's middle, empty where it did not;
      // not passed yet: the camera's judgement, or the sensor's echoes so far. (The floor
      // alone is not enough: it shows cars in empty bays.)
      const empty = bayEmpty(a, b);
      const occupied = !empty && (passed ? noseIn(a, b) : noseIn(a, b) || camAt(m) === true);
      if (occupied) {
        // drawn at the bay's entrance, one depth for all (it does not move as noses are measured)
        const c = PV.fromF(F, m, tE - 0.5 - C.L / 2);
        cars.push({ x: c.x, y: c.y, th: F.phi - Math.PI / 2, L: C.L, src: e.length >= 3 ? 'nose' : 'cam' });
      } else if (empty) topOutline(edge, F, a + 0.15, b - 0.15, tE - 0.15, tE - 5.0, 0.09, true);
    }
    // a car drawn in a bay the side sensor has since passed without an echo off a nose is taken away
    noCar = (x, y) => { const q = PV.toF(F, x, y), k = grid.findIndex((g, i) => i + 1 < grid.length && q.s > g && q.s < grid[i + 1]);
      return k >= 0 && bayEmpty(grid[k], grid[k + 1]); };
  } else if (v && v.kind === 'parallel') {
    // The opposite row can lie beyond the nearest painted lane line. If the side sensor
    // consistently sees a further row, use its measured face rather than that near line.
    const tsAll = hits.map(p => p.t).sort((a, b) => a - b);
    const medianT = tsAll.length >= 10 ? tsAll[Math.floor(tsAll.length / 2)] : NaN;
    const farRow = medianT < v.tKerb - 0.3 && tsAll.filter(t => Math.abs(t - medianT) < 0.3).length >= 10;
    const tLane = farRow ? medianT + 0.15 : v.tLane, tKerb = farRow ? tLane - 2.2 : v.tKerb;
    // the lane line and the kerb where the camera has looked, the pavement beyond
    const sA = (tr.camS0 || 0) - 4, sB = tr.camS + 5;
    paint.push([F, sA, sB, tLane - 0.07, tLane + 0.07]);
    walk.push([F, sA, sB, tKerb - 3.5, tKerb]);
    kerb.push([F, sA, sB, tKerb - 0.16, tKerb]);
    // the parked cars: stretches of echoes off their sides (between two cars the echo falls back
    // deeper, from the next car's end or nothing), each end widened by the beam (about 35 cm), a
    // long one split into cars; one still being passed is drawn once 3 m of it echoed (a car, not
    // a post), as a whole car from where it begins. Nothing is drawn ahead of the side sensor:
    // the camera's guesses there are not reliable.
    const inLane = hits.filter(p => p.t > tKerb - 0.3 && p.t < tLane + 0.6), ts = inLane.map(p => p.t).sort((p, q) => p - q);
    const face = ts.length ? ts[Math.floor(0.8 * (ts.length - 1))] : tLane - 0.15;
    const lane = inLane.filter(p => p.t > face - 0.2).sort((a, b) => a.s - b.s);
    // between two cars the beam's width bridges most of the gap, but the echo still dips deeper
    // there for a moment: a dip ends a run as a gap in the echoes does
    const dips = inLane.filter(p => p.t <= face - 0.2).map(p => p.s);
    // a car drawn where the side sensor has since passed (2 m either side of its middle) without
    // one echo off a car's side within 1.6 m of it is taken away (a camera guess that was wrong)
    noCar = (x, y) => { const q = PV.toF(F, x, y); return sStart < q.s - 2 && sNow > q.s + 2 && !lane.some(p => Math.abs(p.s - q.s) < 1.6); };
    const last = us && us.samples.length ? us.samples[us.samples.length - 1] : null, sNow = last ? PV.toF(F, last.x, last.y).s : -Infinity;
    for (let i = 0; i < lane.length;) {
      let j = i; while (j + 1 < lane.length && lane[j + 1].s - lane[j].s < 0.45 && !dips.some(d => d > lane[j].s && d < lane[j + 1].s)) j++;
      const run = lane.slice(i, j + 1), a = run[0].s + 0.35, closed = sNow > run[run.length - 1].s + 0.6;
      let len = run[run.length - 1].s - 0.35 - a;
      i = j + 1;
      // still being passed: a car of the usual length from where the run begins, and one more for
      // every further car length of echoes (cars in a row merge into one run: the beam's width
      // bridges the gaps between them), each once 3 m of it echoed
      if (!closed) {
        for (let s0 = a; s0 + 3.0 <= a + len; s0 += C.L + 0.7) { const c = PV.fromF(F, s0 + C.L / 2, face - C.W / 2); cars.push({ x: c.x, y: c.y, th: F.phi, L: C.L, src: 'open' }); }
        continue;
      }
      if (len < 1.2) continue;
      const n = Math.max(1, Math.round((len + 0.7) / 5.4)), Lc = (len - (n - 1) * 0.7) / n;
      for (let k = 0; k < n; k++) { const c = PV.fromF(F, a + k * (Lc + 0.7) + Lc / 2, face - C.W / 2); cars.push({ x: c.x, y: c.y, th: F.phi, L: Math.min(5.4, Math.max(3.4, Lc)), src: closed ? 'run' : 'open' }); }
    }
    if (chosen) space = [chosen.F, chosen.s0, chosen.s1, Math.min(chosen.tFront, v.tLane) - 0.1, v.tKerb + 0.15];
    else if (v.gap) topOutline(edge, F, v.gap.lo, v.gap.hi, v.tLane - 0.15, v.tKerb + 0.2, 0.09, true);
  }
  if (left) {
    topCarsTo(cars.map(d => ({ ...d, y: -d.y, th: -d.th })), null,
      noCar && ((x, y) => noCar(x, -y)), 'left');
    return;
  }
  if (space) {
    fill.push(space); topOutline(edge, ...space, 0.1, false);
    const [Fs, sA, sB, tA, tB] = space, c = PV.fromF(Fs, (sA + sB) / 2, (tA + tB) / 2);
    topSign.position.copy(v3(c.x, c.y, 0.03));
  }
  topSign.visible = !!space;
  // the stop point: the car's outline there and a bar at its front bumper
  if (S.found && !S.detected && S.stopAt) {
    const b = PC.carBox(S.stopAt, car), Fb = PV.frameF(b.cx, b.cy, b.th);
    topOutline(edge, Fb, -b.hx, b.hx, -b.hy, b.hy, 0.06, false);
    edge.push([Fb, b.hx + 0.02, b.hx + 0.24, -b.hy - 0.4, b.hy + 0.4]);
  }
  topQuads(topWalk, walk); topQuads(topKerb, kerb); topQuads(topPaint, paint); topQuads(topFill, fill); topQuads(topEdge, edge);
  let freeAt = null;
  if (space) { const [Fs, sA, sB, tA, tB] = space; freeAt = { F: Fs, sA, sB, tA, tB }; }
  topCarsTo(cars, freeAt, noCar, 'right');
}
// The view: from behind and above the car, turning with it, the middle a little behind the car
// and out to the right, the side being searched (a space is confirmed once the car has passed it).
function topCamera(w, h) {
  const now = performance.now(), dt = Math.min(0.1, (now - (TOP.last || now)) / 1000); TOP.last = now;
  const p = S.pose, car = SC.car, c0 = (car.wheelbase + car.frontOverhang - car.rearOverhang) / 2;
  TOP.th = TOP.th === null ? p.th : TOP.th + PC.wrap(p.th - TOP.th) * Math.min(1, dt * 3);
  const c = Math.cos(TOP.th), s = Math.sin(TOP.th), cam = TOP.cam, pitch = 52 * DEG;
  // Look at the car's centre (not offset to the side): the car icon stays in the middle of the
  // overhead view, as a camera display would show it.
  const fx = p.x + c0 * c, fy = p.y + c0 * s;
  cam.aspect = w / h; cam.fov = 40;
  const tv = Math.tan(cam.fov / 2 * DEG), D = Math.max(10.5 / (tv * cam.aspect), 8.5 / tv);
  cam.position.copy(v3(fx - D * Math.cos(pitch) * c, fy - D * Math.cos(pitch) * s, D * Math.sin(pitch)));
  cam.up.set(0, 1, 0); cam.lookAt(v3(fx, fy, 0));
  cam.far = D * 2.5; cam.updateProjectionMatrix();
  TOP.scene.fog.near = D * 1.15; TOP.scene.fog.far = D * 1.75;
  topSign.rotation.y = TOP.th - Math.PI / 2;
  // the cars found: rising in, easing to their latest estimate
  const k = Math.min(1, dt * 6);
  for (const e of TOP.cars) {
    e.x += (e.tx - e.x) * k; e.y += (e.ty - e.y) * k; e.th += PC.wrap(e.tth - e.th) * k; e.L += (e.tL - e.L) * k;
    const a = Math.min(1, (now - e.born) / 450), u = 1 - (1 - a) ** 3;
    e.g.position.copy(v3(e.x, e.y)); e.g.rotation.y = e.th;
    e.g.scale.set(e.L / TOP.CAR.L * (0.9 + 0.1 * u), Math.max(0.01, u), 0.9 + 0.1 * u);
  }
}
const topCopyU = { tDiffuse: { value: null } };
const topCopyMat = new THREE.ShaderMaterial({
  uniforms: topCopyU, vertexShader: postVS,
  fragmentShader: `uniform sampler2D tDiffuse; varying vec2 vUv;
  void main(){ gl_FragColor = vec4(texture2D(tDiffuse, vUv).rgb, 1.0);
    #include <colorspace_fragment>
  }`,
  depthTest: false, depthWrite: false,
});
// shown before the steps: the car drives to the stop point, or you drive before there is a plan
const topViewOn = () => DEMO && !EXPLORE && !!SC && !S.detected && S.phase !== 'done' && S.phase !== 'failed';
function drawTop(w, h) {
  topSync(); topEgo(); topCamera(w, h);
  if (!TOP.rt) TOP.rt = makeRT();
  if (TOP.rt.width !== w || TOP.rt.height !== h) TOP.rt.setSize(w, h);
  renderer.setRenderTarget(TOP.rt); renderer.setScissorTest(false);
  renderer.render(TOP.scene, TOP.cam);
  renderer.setRenderTarget(null);
  topCopyU.tDiffuse.value = TOP.rt.texture;
  drawQuad(topCopyMat, w, h);
}

// The display changes picture (the top view, the rear camera, the front camera): the last frame
// stays over the new one and fades out.
function camFade() {
  if (STILL_MOTION.matches) return;
  const c = $('cvCam');
  if (!c.width || !c.offsetWidth) return;
  const g = document.createElement('canvas');
  g.width = c.width; g.height = c.height; g.getContext('2d').drawImage(c, 0, 0);
  g.className = 'camghost';
  Object.assign(g.style, { left: c.offsetLeft + 'px', top: c.offsetTop + 'px', width: c.offsetWidth + 'px', height: c.offsetHeight + 'px' });
  c.after(g);
  g.animate([{ opacity: 1 }, { opacity: 0 }], { duration: 420, easing: 'ease-in-out', fill: 'forwards' }).onfinish = () => g.remove();
}
// The overview shows which camera the dashboard is using now: a small blue cone from the car,
// along the way it looks (rear or front camera, once parking has started). No cone while
// searching: the mirror camera is not a dashboard camera.
// Only the overview sees it (layer 2); a change of camera fades one cone out and the other in.
const CONE_LAYER = 2, CONE_LEN = 2.2;
const camCones = {};
if (DEMO && !EXPLORE) {
  pipCam.layers.enable(CONE_LAYER);
  for (const k of ['rear', 'front']) {
    const half = 34 * DEG;
    const geo = new THREE.ConeGeometry(CONE_LEN * Math.tan(half), CONE_LEN, 32, 1, true).translate(0, -CONE_LEN / 2, 0);   // apex at 0, along -y
    const mat = new THREE.ShaderMaterial({
      uniforms: { a: { value: 0 } }, transparent: true, depthWrite: false, side: THREE.FrontSide,
      vertexShader: 'varying float vT; void main(){ vT = -position.y / ' + CONE_LEN.toFixed(2) + '; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
      fragmentShader: 'uniform float a; varying float vT; void main(){ float fade = 1.0 - smoothstep(0.45, 0.95, clamp(vT, 0.0, 1.0)); if (fade <= 0.0) discard; gl_FragColor = vec4(0.16, 0.5, 1.0, a * 0.8 * fade); }',
    });
    const m = new THREE.Mesh(geo, mat);
    m.layers.set(CONE_LAYER); m.renderOrder = 5; m.visible = false; m.userData.a = 0;
    scene.add(m); camCones[k] = m;
  }
}
const _cd = new THREE.Vector3(), _cy = new THREE.Vector3(0, -1, 0);
function updateCamCones() {
  if (!camCones.rear || !SC) return;
  const now = performance.now(), dt = Math.min(0.1, (now - (updateCamCones.t || now)) / 1000);
  updateCamCones.t = now;
  // No cone while searching or when done/failed: only the rear or front camera during parking.
  const searching = !S.detected && S.phase !== 'done' && S.phase !== 'failed';
  const on = searching || S.phase === 'done' || S.phase === 'failed' ? null : screenFront() ? 'front' : 'rear';
  const src = { rear: rearCam, front: frontCam };
  for (const [k, m] of Object.entries(camCones)) {
    const want = k === on ? 1 : 0;
    m.userData.a += Math.sign(want - m.userData.a) * Math.min(Math.abs(want - m.userData.a), dt / 0.35);
    if (STILL_MOTION.matches) m.userData.a = want;
    m.visible = m.userData.a > 0.01;
    if (!m.visible) continue;
    const cam = src[k];
    cam.updateMatrixWorld();
    m.position.copy(cam.position);
    m.quaternion.setFromUnitVectors(_cy, cam.getWorldDirection(_cd));
    m.material.uniforms.a.value = m.userData.a;
  }
}
function renderAll() {
  frameNo++;
  const front = screenFront(), sur = topViewOn();
  updateCamCones();
  cameraView.cam = front ? frontCam : rearCam;
  cameraView.mirror = !front && UI.mirror;
  cameraView.k = front ? 0.3 : 0.42;
  const camName = sur ? 'Top view' : front ? 'Front camera' : 'Rear camera';
  if (renderAll.cam && renderAll.cam !== camName) camFade();
  renderAll.cam = camName;
  setText('camLabel', camName);
  const cd = $('camDir');
  renderProx();
  cd.hidden = sur;
  if (cd.title !== camName) {
    cd.classList.toggle('front', front && !sur); cd.classList.toggle('surround', sur);
    cd.setAttribute('aria-label', camName); cd.title = camName;
  }
  const sig = carSig();
  if (sig !== renderAll.sig) { renderAll.sig = sig; renderer.shadowMap.needsUpdate = true; }
  let needW = 0, needH = 0;
  for (const v of views) {
    const r = v.res ? v.res() : dpr;
    const z = elSize(v.el), w = Math.max(16, Math.round(z.w * r)), h = Math.max(16, Math.round(z.h * r));
    v.w = w; v.h = h; needW = Math.max(needW, w); needH = Math.max(needH, h);
    if (v.el.width !== w || v.el.height !== h) { v.el.width = w; v.el.height = h; v.dirty = true; }
  }
  fitRenderer(needW, needH);
  for (const v of views) {
    const rate = v.rate || (v.main ? 1 : 2);
    if (rate > 1 && !v.dirty && frameNo % rate) continue;      // small views at half rate
    if (v.skip && v.skip()) continue;
    const { w, h } = v;
    if (v.drive) { const k = sig + '|' + w + 'x' + h; if (k === v.sig && !v.dirty) continue; v.sig = k; }
    v.dirty = false;
    let pt = PERF ? performance.now() : 0; const pk = PERF ? (v.drive ? 'drive' : v.main ? (v.rt ? 'cam' : 'main') : v.el.id) : '';
    const cam = v.cam, aspect = w / h;
    if (cam.isPerspectiveCamera && cam.aspect !== aspect) { cam.aspect = aspect; cam.updateProjectionMatrix(); }
    if (v === cameraView && sur) drawTop(w, h);
    else if (v.rt) {
      if (v.rt.width !== w || v.rt.height !== h) v.rt.setSize(w, h);
      // the depth view: the scene as the sensor gets it; the camera view: the helpers, but not
      // the driven-path trail (for the outside views only) or the sensor's points
      const depth = UI.depth && v.main;
      scene.overrideMaterial = depth ? depthMat : null;
      renderer.setRenderTarget(v.rt);
      renderer.setScissorTest(false);
      withHidden(depth ? notSensed() : [trail, perceptGroup].filter(Boolean), () => {
        camLabels(true, cam, v.mirror); guideAway(true);
        renderer.render(scene, cam);
        camLabels(false); guideAway(false);
      });
      scene.overrideMaterial = null;
      renderer.setRenderTarget(null);
      postUniforms.tDiffuse.value = v.rt.texture;
      postUniforms.aspect.value = w / h;
      postUniforms.mirror.value = v.mirror ? 1 : 0;
      postUniforms.k.value = v.k;
      drawQuad(depth ? postDepthMat : postMat, w, h);
    } else {
      // Into a linear render target like the camera view, then tone-mapped onto the canvas by a
      // copy pass. Rendered straight to the canvas, every material needed a second shader
      // program (tone mapping and colour space differ from a render target's), and three.js
      // looked each up again at every switch between views.
      const draw = () => {
        const rt = v.rt2 || (v.rt2 = makeRT());
        if (rt.width !== w || rt.height !== h) rt.setSize(w, h);
        renderer.setRenderTarget(rt); renderer.setScissorTest(false);
        renderer.render(scene, v.cam);
        renderer.setRenderTarget(null);
        copyUniforms.tDiffuse.value = rt.texture;
        drawQuad(copyMat, w, h);
      };
      // From the driver's seat: the real scene only (no projected helpers), without the glass.
      if (v.drive) withHidden(helpers().concat(EGO.glass), () => {
        setCabinClip(true);
        try {
          renderMirror(w);
          if (PERF) pt = perfMark('mirror', pt);
          draw();
        } finally { setCabinClip(false); }
      });
      else draw();
    }
    if (PERF) pt = perfMark('render:' + pk, pt);
    v.ctx.drawImage(renderer.domElement, 0, rH - h, w, h, 0, 0, w, h);
    if (PERF) perfMark('copy:' + pk, pt);
  }
}

let last = performance.now(), running = false, booting = true;
const LOOP = { frames: 0 };     // frames drawn (a check that the loop really stops)
// Draw at about 60 frames a second even on a screen that refreshes faster: the simulation is
// slow enough that more frames change nothing visible, and a 144 or 165 Hz panel would
// otherwise render every view two or three times as often (power, heat, battery). 3 ms of
// slack keeps a 144 Hz panel from dropping to 48.
const MIN_FRAME_MS = 1000 / 60 - 3;
let lastDraw = 0;
const active = () => !booting && visible && !document.hidden;
// Asleep, the page's CSS animations (the arrows on the screen) are
// paused too, so nothing at all is drawn.
function wake() {
  if (running || !active()) return;
  running = true; last = performance.now(); lastDraw = 0; pip.last = last;
  document.body.classList.remove('asleep');
  requestAnimationFrame(frame);
}
function frame(t) {
  if (!active()) { running = false; document.body.classList.add('asleep'); return; }
  requestAnimationFrame(frame);
  if (t - lastDraw < MIN_FRAME_MS) return;
  lastDraw = t;
  LOOP.frames++;
  const dt = Math.min(0.2, Math.max(0, t - last) / 1000); last = t;
  // Simulation time follows wall-clock time even when frames are slow (substeps of at
  // most 25 ms), so a low frame rate makes the motion choppy, not slow.
  const n = Math.max(1, Math.ceil(dt * (UI.manual ? 1 : Math.max(1, UI.speed)) / 0.025));   // (a fast run keeps the 25 ms steps of simulated time)
  let pt = PERF ? performance.now() : 0, p0 = pt;
  for (let i = 0; i < n; i++) tick(dt / n);
  if (DEMO) demoLoop(dt);
  if (PERF) pt = perfMark('tick', pt);
  syncVisuals();
  if (PERF) pt = perfMark('visuals', pt);
  renderAll();
  if (PERF) { PERF.t.frame = (PERF.t.frame || 0) + performance.now() - p0; PERF.n++; }
}
function tick(dt) {
  // While moving, the current band is trimmed behind the bumper; rebuild it only every
  // 5 cm of travel, not every frame.
  const trimStale = () => S.builtStep !== S.stepIdx || Math.abs(S.done - (S.builtDone || 0)) > 0.05;
  perceiveStep(false, true);
  if (UI.manual) {
    updateManual(dt);
    if (Math.abs(S.v) > 1e-4 && trimStale()) rebuildOverlay();
  } else {
    const before = S.stepIdx + S.phase;
    update(dt * UI.speed);
    if (before !== S.stepIdx + S.phase) { rebuildOverlay(); renderList(); }
    else if (S.phase === 'drive' && trimStale()) rebuildOverlay();
  }
}
let lastVis = performance.now();
function syncVisuals() {
  const now = performance.now(), dtVis = Math.min(0.1, (now - lastVis) / 1000);
  fadeHelpers(dtVis); animateChevrons(dtVis * (UI.manual ? 1 : UI.speed)); lastVis = now;
  let pt = PERF ? performance.now() : 0;
  updateStepColors(); if (PERF) pt = perfMark('v:colors', pt);
  updateLiveGuide(); if (PERF) pt = perfMark('v:guide', pt);
  updateTrail(); if (PERF) pt = perfMark('v:trail', pt);
  placeEgo(); if (PERF) pt = perfMark('v:ego', pt);
  updateCameras(); if (PERF) pt = perfMark('v:cams', pt);
  renderHud(); if (PERF) perfMark('v:hud', pt);
}

// Fit the stage (main view + small views) into the first screen on wide windows.
function fitStage() {
  if (DEMO) { layoutDemo(); return; }
  const st = $('stage');
  if (window.innerWidth < 1000) { st.style.height = ''; return; }
  const top = st.getBoundingClientRect().top + window.scrollY;
  // The main view keeps a 16:9 camera image: never taller than its width allows.
  const mainW = $('screen').clientWidth || st.clientWidth * 0.76;
  st.style.height = Math.max(380, Math.min(window.innerHeight - top - 12, mainW * 0.56)) + 'px';
}
window.addEventListener('resize', fitStage);

// ----------------------------------------------------------------------------------
// Controls: buttons, sliders, keyboard, clicks in the top view
// ----------------------------------------------------------------------------------
function syncPlay() {
  $('play').textContent = S.playing ? 'Pause' : 'Play';
  $('play').classList.toggle('playing', !!S.playing);
}
function togglePlay() {
  if (UI.manual) toggleManual();          // Play = the auto demo
  if (S.phase === 'done' || S.phase === 'failed') resetRun();
  S.playing = !S.playing; syncPlay();
}
function setScenario(id) {
  UI.scen = id; UI.seed = 0; UI.startRel = undefined; UI.startLat = 0; UI.startHead = 0;
  UI.target = 5; UI.bayW = 2.5; UI.gap = undefined; UI.gapX = 0;
  loadScenario(true);
  if (UI.manual) preset('enter');
}
function newStart() {
  UI.seed = 1 + Math.floor(Math.random() * 100000);
  UI.startRel = undefined; UI.startLat = 0; UI.startHead = 0;
  pickCar(true);
  loadScenario(false);
  // A random start lies beside or past the space; the sensors have to drive past it first.
  if (UI.sense !== 'exact') preset('enter');
}
function preset(name) { UI.startRel = SC.presets[name]; UI.startLat = 0; UI.startHead = 0; loadScenario(false); }
// A skewed, off-centre arrival a little before or beside the space (the scenario shrinks
// the skew if it would touch a parked car).
function presetSkew() {
  const sgn = () => (Math.random() < 0.5 ? -1 : 1);
  UI.startRel = SC.presets.beside + (Math.random() * 5 - 2);
  UI.startLat = +(sgn() * (0.3 + Math.random() * (UI.scen === 'parallel' ? 0.3 : 1.0))).toFixed(1);
  UI.startHead = sgn() * Math.round(6 + Math.random() * 8);
  loadScenario(false);
}
function moveTarget(d) {
  if (UI.scen === 'parallel') keepStart(() => { UI.gapX = clamp(UI.gapX + 2 * d, -20, 25); });
  else keepStart(() => { UI.target = clamp(UI.target + d, 0, (SC.nBays || 11) - 1); });
}
function shiftStart(d) { UI.startRel = clamp(UI.startRel + d, -40, 20); loadScenario(false); }
const speeds = [0.5, 1, 2, 4];
function syncFast() {
  for (const b of document.querySelectorAll('#demo [data-fast]')) {
    const on = UI.speed === +b.dataset.fast;
    b.classList.toggle('on', on); b.setAttribute('aria-pressed', String(on)); b.disabled = !!UI.manual;
    b.title = on ? 'Back to normal speed' : 'Play ' + b.dataset.fast + 'x faster';
  }
}
function cycleSpeed() { UI.speed = speeds[(speeds.indexOf(UI.speed) + 1) % speeds.length]; $('speed').value = String(UI.speed); syncFast(); }
function setCheck(id, val) { $(id).checked = val; $(id).dispatchEvent(new Event('change')); }

$('play').onclick = togglePlay;
$('reset').onclick = () => resetRun();
$('newstart').onclick = newStart;
$('manual').onclick = toggleManual;
$('scen').onchange = e => setScenario(e.target.value);
$('speed').onchange = e => { UI.speed = +e.target.value; };
$('noise').oninput = e => { UI.sigma = +e.target.value; $('noiseV').textContent = Math.round(UI.sigma * 100) + '%'; };
$('mirror').onchange = e => { UI.mirror = e.target.checked; };
$('sense').onchange = e => { UI.sense = e.target.value; resetRun(); };
$('nose').onchange = e => { UI.nose = e.target.value === '1'; loadScenario(false); e.target.blur(); };
$('mountErr').onchange = e => { UI.mountErr = +e.target.value; resetRun(); e.target.blur(); };
$('find').onchange = e => { UI.find = e.target.value; resetRun(); e.target.blur(); };
$('refine').onchange = e => { UI.refine = e.target.checked; resetRun(); e.target.blur(); };
$('depth').onchange = e => { UI.depth = e.target.checked; $('depthBar').style.display = UI.depth ? 'block' : 'none'; };
$('follow').onchange = e => { UI.follow = e.target.checked; };
$('pEnter').onclick = () => preset('enter');
$('pBeside').onclick = () => preset('beside');
$('pPast').onclick = () => preset('past');
$('pSkew').onclick = presetSkew;
{
  const sel = $('carSel');
  sel.innerHTML = '<option value="random">Random model</option>' + PC.CAR_MODELS.map((m, i) => `<option value="${i}">${m.name} (${m.length.toFixed(2)} m)</option>`).join('');
  sel.onchange = e => { UI.carChoice = e.target.value; pickCar(true); loadScenario(false); e.target.blur(); };
}
const slider = (id, fmt, apply) => {
  $(id).oninput = e => { $(id + 'V').textContent = fmt(+e.target.value); };
  $(id).onchange = e => { apply(+e.target.value); e.target.blur(); };
};
slider('target', v => (v + 1) + ' of ' + (SC.nBays || 11), v => keepStart(() => { UI.target = v; }));
slider('bayW', v => v.toFixed(2) + ' m', v => keepStart(() => { UI.bayW = v; }));
slider('gapX', v => v.toFixed(1) + ' m', v => keepStart(() => { UI.gapX = v; }));
slider('gap', v => v.toFixed(2) + ' m', v => keepStart(() => { UI.gap = v; }));
slider('startRel', v => (v >= 0 ? '+' : '') + v.toFixed(1) + ' m', v => { UI.startRel = v; loadScenario(false); });
slider('startLat', v => v.toFixed(1) + ' m', v => { UI.startLat = v; loadScenario(false); });
slider('startHead', v => (v > 0 ? '+' : '') + v.toFixed(0) + ' deg', v => { UI.startHead = v; loadScenario(false); });

// Clicks in the top view: a bay or the kerb sets the target, the lane sets the start.
const ray = new THREE.Raycaster();
$('cvTop').addEventListener('click', e => {
  const r = e.target.getBoundingClientRect();
  ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), topCam);
  const t = -ray.ray.origin.y / ray.ray.direction.y;
  const P = ray.ray.origin.clone().addScaledVector(ray.ray.direction, t);
  const x = P.x, y = -P.z;
  const setStart = () => { UI.startRel = x - SC.slotX; UI.startLat = clamp(+(y - SC.lane.y).toFixed(1), -1.2, 1.2); loadScenario(false); };
  if (UI.scen === 'perpendicular') {
    if (y < 0 && y > -SC.bayD && x > 0 && x < SC.nBays * SC.bayW) keepStart(() => { UI.target = Math.floor(x / SC.bayW); });
    else if (y > 0.5 && y < SC.aisle - 0.5) setStart();
  } else {
    if (y > -0.3 && y < SC.laneP) keepStart(() => { UI.gapX = clamp(+(x - UI.gap / 2).toFixed(1), -20, 25); });
    else if (y > SC.laneP && y < SC.road - SC.laneP) setStart();
  }
});

// Keyboard. The demo runs in its own frame; the lab page has no other tabs any more.
const DRIVE_KEYS = new Set(['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright', ' ', 'shift']);
const TAKE_KEYS = new Set(['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']);
window.addEventListener('keydown', e => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  const tg = e.target;
  if (tg && (tg.tagName === 'TEXTAREA' || (tg.tagName === 'INPUT' && !['range', 'checkbox'].includes(tg.type)))) return;
  const k = e.key.toLowerCase();
  // a drive key in autoplay hands the car over where it is (Manual)
  if (DEMO && !UI.manual && TAKE_KEYS.has(k)) takeOver();
  if (UI.manual && DRIVE_KEYS.has(k)) {
    pressDrive(k, k); e.preventDefault();
    if (document.activeElement && document.activeElement !== document.body) document.activeElement.blur();
    return;
  }
  if (e.repeat && !['-', '=', '_', '+', '[', ']'].includes(k)) return;
  if (DEMO) {
    if (k === 'r') restartRun(false);
    else if (k === 'c' && UI.manual) S.autoWheel = 0;
    else return;
    if (k === 'r') flashKey('dPadReset');
    e.preventDefault(); return;
  }
  switch (k) {
    case ' ': togglePlay(); break;
    case 'r': resetRun(); break;
    case 'n': newStart(); break;
    case 'm': toggleManual(); break;
    case 'x': cycleSpeed(); break;
    case '1': setScenario('perpendicular'); break;
    case '2': setScenario('parallel'); break;
    case '[': moveTarget(-1); break;
    case ']': moveTarget(1); break;
    case 'e': preset('enter'); break;
    case 'b': preset('beside'); break;
    case 'g': preset('past'); break;
    case 'v': presetSkew(); break;
    case '-': shiftStart(-1); break;
    case '_': shiftStart(-5); break;
    case '=': shiftStart(1); break;
    case '+': shiftStart(5); break;
    case 'i': setCheck('mirror', !UI.mirror); break;
    case 'k': setCheck('depth', !UI.depth); break;
    case 'p': { const o = ['camera', 'camultra', 'ultra', 'depth', 'lidar', 'exact']; $('sense').value = o[(o.indexOf(UI.sense) + 1) % o.length]; $('sense').dispatchEvent(new Event('change')); break; }
    case 'f': setCheck('follow', !UI.follow); break;
    case 'c': if (UI.manual) S.autoWheel = 0; break;
      default: return;
  }
  e.preventDefault();
  if (document.activeElement && document.activeElement !== document.body) document.activeElement.blur();
});
window.addEventListener('keyup', e => releaseDrive(e.key.toLowerCase()));
window.addEventListener('blur', () => {
  heldInputs.clear(); keys.clear(); S.blockReverse = false; syncPad();
});
// The on-screen pedals and arrows press down with the keys too (W/S/A/D or the arrow keys).
const PAD_ALT = { w: 'arrowup', s: 'arrowdown', a: 'arrowleft', d: 'arrowright' };
function flashKey(id) {
  const b = $(id); if (!b) return;
  b.classList.add('on'); clearTimeout(b._t); b._t = setTimeout(() => b.classList.remove('on'), 160);
}
function syncPad() {
  for (const b of document.querySelectorAll('#dPad button[data-k]')) b.classList.toggle('on', keys.has(b.dataset.k) || keys.has(PAD_ALT[b.dataset.k]));
}

const planText = () => {
  const lines = [`${SC.title}, ${SC.car.name}: ${S.plan && S.plan.ok ? S.plan.steps + ' steps' : 'no plan'}`];
  S.history.forEach((d, i) => lines.push(`${i + 1}. ${d.steer}. ${d.move}. (done)`));
  S.desc.slice(S.stepIdx).forEach((d, i) => lines.push(`${S.history.length + i + 1}. ${d.steer}${d.approach ? ' (to the start point)' : ''}. ${d.move}.`));
  return lines.join('\n');
};
const copy = txt => { try { navigator.clipboard.writeText(txt); } catch (e) { /* clipboard may be blocked on file:// */ } };
$('copy').onclick = () => copy(planText());
$('copyJson').onclick = () => copy(JSON.stringify({
  scenario: SC.id, seed: SC.seed, car: SC.car.name, start: SC.start, goal: SC.goal,
  maneuverStart: S.approach && S.segs.length ? PC.advance(S.stepStart, S.segs[0].k, S.segs[0].s) : null,
  steps: S.desc.slice(S.stepIdx).map(d => ({ wheelDeg: +d.wheelDeg.toFixed(1), wheelTurns: +(d.wheelDeg / 360).toFixed(3), roadWheelDeg: +d.roadWheelDeg.toFixed(2), gear: d.gear, distanceM: +d.dist.toFixed(3), toStartPoint: !!d.approach, text: d.steer + '. ' + d.move + '.' })),
}, null, 2));

function fillCarTable() {
  const c = SC.car;
  const rows = [
    ['Model', c.name],
    ['Length / width / height', `${c.length.toFixed(2)} / ${c.width.toFixed(2)} / ${c.height.toFixed(2)} m`],
    ['Wheelbase / overhang rear, front', `${c.wheelbase.toFixed(2)} / ${c.rearOverhang.toFixed(2)}, ${c.frontOverhang.toFixed(2)} m`],
    ['Wheel diameter', `${(c.wheelRadius * 200).toFixed(1)} cm`],
    ['Turning circle (kerb to kerb)', `${c.turningCircle.toFixed(1)} m`],
    ['Max road-wheel angle / min radius', `${(c.maxSteer / DEG).toFixed(1)} deg / ${c.rMin.toFixed(2)} m`],
    ['Steering ratio (assumed)', `${c.steeringRatio}:1, full lock ${((c.maxSteer / DEG) * c.steeringRatio / 360).toFixed(2)} turns`],
  ];
  $('carTable').innerHTML = rows.map(r => `<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('');
}

// ----------------------------------------------------------------------------------
// Demo: Autoplay (the default, it loops with a new car and new neighbours) or Park
// yourself (you take over where the car is; after parking the rating stays up until you
// press Reset or Autoplay), Reset, and the scenario.
// ----------------------------------------------------------------------------------
const DEMO_CARS = PC.CAR_MODELS.map((m, i) => i).filter(i => PC.CAR_MODELS[i].shape !== 'van');
function demoRun(fresh) {
  if (fresh) {
    UI.seed = 1 + Math.floor(Math.random() * 100000);
    UI.carChoice = String(DEMO_CARS[Math.floor(Math.random() * DEMO_CARS.length)]);
    pickCar(true);
  }
  UI.target = 5; UI.gap = undefined; UI.gapX = 0;
  // The driver's-seat demo: the right mirror camera and the side ultrasonic sensor find the
  // space as the car drives past it (sense 'surround', see fuse), then the plan and the guidance.
  // The second demo (?explore) has the rear camera find it: bays with the camera alone; kerbside
  // the camera plus the ultrasonic side sensors, which give the true ends of the gap (the camera
  // alone is not precise enough there).
  if (EXPLORE) { UI.known = false; UI.find = 'sensors'; UI.nose = false; UI.sense = UI.exSense === 'camera' && UI.scen === 'parallel' ? 'camultra' : UI.exSense; }
  else { UI.known = false; UI.find = 'sensors'; UI.sense = 'surround'; }
  // Start a few car lengths before the space, autoplay and Manual alike: the sensors judge a
  // space as they pass it, so they must see the car before it too (kerbside the car behind the
  // gap, bays the bay before). Nose in: further out, the stop point lies before the space.
  UI.startRel = UI.scen === 'parallel' ? (UI.nose ? -24 : -20) : (UI.nose ? -16 : -13);
  UI.startLat = 0; UI.startHead = 0;
  // one build per run (the world and both cars take about 0.35 s)
  loadScenario(EXPLORE ? !pip.ex : !pip.t); pip.ex = true;
  S.loopT = 0;
  if (!UI.manual) { S.playing = true; syncPlay(); }
  syncDemo();
}
function syncDemo() {
  if (!DEMO) return;
  $('dAuto').classList.toggle('on', !UI.manual && !UI.handover); $('dSelf').classList.toggle('on', UI.manual || !!UI.handover);
  document.body.classList.toggle('manual', UI.manual);
  for (const b of document.querySelectorAll('#demo [data-scen]')) b.classList.toggle('on', b.dataset.scen === UI.scen);
  // which: kerbside, or a bay nose in or out, the way the car is parking (Manual may take the
  // other way, see replan)
  const nose = SC ? !!SC.nose : !!UI.nose, where = UI.scen === 'parallel' ? 'kerb' : nose ? 'bay-nose' : 'bay-back';
  for (const b of document.querySelectorAll('#demo [data-where]')) b.classList.toggle('on', b.dataset.where === where);
  for (const b of document.querySelectorAll('#demo [data-sense]')) b.classList.toggle('on', b.dataset.sense === UI.exSense);
  syncThumbs();
  const us = UI.sense === 'camultra';
  // the explore demo's caption under its bird's-eye panel (the driver's-seat demo has none)
  if (!EXPLORE) return;
  const cap = { camera: 'Simulation. The rear camera finds and measures the space with classic computer vision on the rendered image' + (us ? ', with simulated ultrasonic sensors for the ends of the gap.' : '.'),
      camultra: 'Simulation. The rear camera finds and measures the space with classic computer vision on the rendered image, with simulated ultrasonic sensors for the ends of the gap.',
      depth: 'Simulation. A depth camera at the rear-camera mount: every point higher than 8 cm above the road is an obstacle.',
      lidar: 'Simulation. A scanning LiDAR at the rear-camera mount, 32 lines: every point higher than 8 cm above the road is an obstacle.' }[UI.sense];
  $('exCap').innerHTML = cap.replace('Simulation. ', '') + '<br>' + (hasCam() ? 'From above, what the camera sees: <b class="y">painted lines</b>, <b class="r">raised objects</b>, ' + (us ? '<b class="g">echoes</b>, ' : '') + '<b class="c">space found</b>.'
    : 'From above: <b class="w">obstacle points</b>, <b class="k">seen ground</b>, <b class="c">space found</b>. In the 3D view: <b class="o">obstacle points</b>, <b class="cy">ground points</b> of the latest frame.');
}
// Slide switches: each thumb sits under its chosen button (it slides there by CSS transition).
function syncThumbs() {
  for (const sw of document.querySelectorAll('#demo .sw')) {
    const on = sw.querySelector('button.on'), th = sw.querySelector('.thumb');
    for (const b of sw.querySelectorAll('button')) b.setAttribute('aria-checked', String(b === on));
    if (!on || !on.offsetWidth) continue;
    th.style.setProperty('--x', on.offsetLeft + 'px'); th.style.setProperty('--w', on.offsetWidth + 'px');
    if (!th.classList.contains('ready')) requestAnimationFrame(() => th.classList.add('ready'));
  }
}
function demoAuto() {
  UI.handover = false;
  if (UI.manual) toggleManual();
  if (S.phase === 'done' || S.phase === 'failed') { syncDemo(); veiled(() => { demoRun(true); syncDemo(); }); return; }
  S.playing = true; syncPlay(); syncDemo();
}
// Manual (the button, a drive key, a pedal or arrow): you take the car where it is, at once,
// with no new run and no fade; mid-parking the plan carries on from there. True when the press
// can drive at once.
function takeOver() {
  if (UI.manual || VEIL.busy) return UI.manual && !VEIL.busy;
  if (S.detected && S.phase !== 'done' && S.phase !== 'failed') handOver();
  else { toggleManual(true); syncDemo(); }
  return true;
}
// Start again: in Manual you are back on the street in the driver's seat, in Autoplay
// the car drives in by itself.
function restartRun(fresh, toManual) {
  syncDemo();                    // the switches slide over at once; the new street comes behind the veil
  veiled(() => {
    UI.handover = false;
    if (toManual && !UI.manual) toggleManual(true);
    demoRun(!!fresh);
    syncDemo();
  });
}
// A new street (a scenario switch, start again, the next autoplay run) is about a second of
// building on a laptop and a first frame that uploads it. The view fades to dark first, the
// street is built and its shaders compiled behind the veil, a few frames are drawn, then it
// fades back in: no frozen picture, no half-built frame. Clicks during the veil only change
// what is built.
const VEIL = { busy: false, next: null, after: null };
const nextFrames = n => new Promise(res => { const f = () => (n-- <= 0 ? res() : requestAnimationFrame(f)); requestAnimationFrame(f); });
async function veiled(fn, after) {
  VEIL.next = fn; VEIL.after = after || null;
  if (VEIL.busy) return;
  VEIL.busy = true;
  const el = $('dVeil');
  el.classList.add('on');
  await new Promise(res => setTimeout(res, 340));          // the fade, and the switch's slide
  try {
    // The toolbar stays live during compilation and the first frames. Keep the veil
    // up until the latest selection has actually been built and drawn.
    while (VEIL.next) {
      const f = VEIL.next; VEIL.next = null; f();
      try { await compileScene(EXPLORE ? orbitCam : driverCam); } catch (e) { /* compiled on first use */ }
      await nextFrames(3);
    }
  } finally {
    el.classList.remove('on');
    VEIL.busy = false;
    const a = VEIL.after; VEIL.after = null; if (a) a();
  }
}
function handOver() {
  UI.handover = false;
  // Right after planning (the usual case) the plan is kept; mid-parking it is made afresh.
  const fresh = S.stepIdx === 0 && !S.history.length && S.phase === 'detect';
  if (!UI.manual) toggleManual(fresh);
  S.autoWheel = 0;            // the driver lets the wheel come back to centre before taking over
  if (fresh && S.segs.length) { S.desc = PC.describe(S.segs, SC.car, 0); if (S.approach) S.desc[0].approach = true; rebuildOverlay(); renderList(); }
  syncDemo();
}
// Autoplay shows the situations in turn: kerbside (reversing in), a bay nose in or nose out, drawn from a
// shuffled deck so each comes once before any repeats and none twice in a row (explore: bays or
// kerbside, back in only). A switch pressed by hand sets the run it starts; the next autoplay
// run draws again.
const SHUFFLE = { deck: [], last: '' };
function shuffleSituation() {
  if (!SHUFFLE.deck.length) {
    const all = EXPLORE ? ['perpendicular:0', 'parallel:0'] : ['perpendicular:0', 'perpendicular:1', 'parallel:0'];
    for (let i = all.length - 1; i > 0; i--) { const j = Math.floor(Math.random() * (i + 1)); [all[i], all[j]] = [all[j], all[i]]; }
    if (all[0] === SHUFFLE.last) all.push(all.shift());
    SHUFFLE.deck = all;
  }
  const [scen, nose] = SHUFFLE.deck.shift().split(':');
  SHUFFLE.last = scen + ':' + nose; UI.scen = scen; UI.nose = nose === '1';
}
function demoLoop(dt) {
  if (UI.manual || (S.phase !== 'done' && S.phase !== 'failed')) { S.loopT = 0; return; }
  S.loopT = (S.loopT || 0) + dt;
  if (S.loopT > (S.phase === 'done' ? 6 : 3)) { S.loopT = -Infinity; veiled(() => { shuffleSituation(); demoRun(true); syncDemo(); }); }
}
// Wide windows: the driver's view with the screen on the dashboard. Narrow or portrait
// windows (phones): the screen alone, flat, with the overhead view under it.
function layoutDemo() {
  // The cockpit stays whenever the frame is landscape (a narrow preview pane or a small project
  // page frame included); the flat screen is for portrait phones and very small frames only.
  const flat = window.innerWidth < 480 || (window.innerWidth < 760 && window.innerWidth < window.innerHeight);
  document.body.classList.toggle('flat', flat);
  const sc = $('screen');
  SCREEN.key = '';
  if (flat || EXPLORE) { sc.style.transform = ''; SCREEN.res = dpr; }
  if (flat || EXPLORE) fitBar();      // otherwise placePip fits it, once the overhead view has its size
}
if (DEMO) {
  for (const b of document.querySelectorAll('#dPad button[data-k]')) {
    const k = b.dataset.k;
    const down = e => { e.preventDefault(); if (!UI.manual && !takeOver()) return; pressDrive(e.pointerId, k); };
    const up = e => { if (heldInputs.get(e.pointerId) === k) releaseDrive(e.pointerId); };
    b.addEventListener('pointerdown', down); b.addEventListener('pointerup', up); b.addEventListener('pointercancel', up); b.addEventListener('pointerleave', up);
  }
  $('dPadReset').onclick = e => { restartRun(false); e.currentTarget.blur(); };
  // the overhead view: closed to a bird button and back (remembered in this browser)
  const setPip = min => {
    $('pip').classList.toggle('min', min); placePip();
    try { localStorage.setItem('parkingPipMin', min ? '1' : '0'); } catch (e) { /* storage may be blocked */ }
    if (!min) views[2].dirty = true;
  };
  try { if (localStorage.getItem('parkingPipMin') === '1') $('pip').classList.add('min'); } catch (e) { /* storage may be blocked */ }
  $('pipX').onclick = e => { e.stopPropagation(); $('pip').classList.remove('big'); setPip(true); e.currentTarget.blur(); };
  // a click on the overhead view enlarges it or shrinks it back: the new size is laid out at once
  // (the picture renders sharp at it) and the box scales from the old size into it
  const pipSize = () => {
    const el = $('pip'), w0 = el.offsetWidth, big = el.classList.toggle('big');
    placePip(); views[2].dirty = true;
    const t = big ? 'Shrink the overhead view' : 'Enlarge the overhead view', zoom = $('pipZoom');
    zoom.title = t; zoom.setAttribute('aria-label', t);
    if (!STILL_MOTION.matches && el.offsetWidth) el.animate([{ transform: `scale(${w0 / el.offsetWidth})` }, { transform: 'none' }], { duration: 300, easing: 'cubic-bezier(.3,1.1,.5,1)' });
  };
  $('pipZoom').onclick = () => pipSize();
  $('pipBtn').onclick = e => { setPip(false); e.currentTarget.blur(); };
  $('dAuto').onclick = e => { demoAuto(); e.currentTarget.blur(); };
  $('dSelf').onclick = e => { takeOver(); e.currentTarget.blur(); };
  // A new setting starts the run again; if you were driving, the car hands over again.
  const restart = () => restartRun(false);
  $('dReset').onclick = e => { restart(); e.currentTarget.blur(); };
  // 2x and 4x: for the impatient; autoplay only (you drive at real speed). Press the active one again to go back.
  for (const b of document.querySelectorAll('#demo [data-fast]')) b.onclick = e => { UI.speed = UI.speed === +b.dataset.fast ? 1 : +b.dataset.fast; syncFast(); e.currentTarget.blur(); };
  for (const b of document.querySelectorAll('#demo [data-scen]')) b.onclick = e => { UI.scen = b.dataset.scen; restart(); e.currentTarget.blur(); };
  // the driver's-seat demo: kerbside (reversing in, as people do there), a bay nose in, or a bay
  // nose out (reversing in); the explore demo keeps its Bays / Kerbside switch
  for (const b of document.querySelectorAll('#demo [data-where]')) b.onclick = e => {
    const w = b.dataset.where; UI.scen = w === 'kerb' ? 'parallel' : 'perpendicular'; UI.nose = w === 'bay-nose'; restart(); e.currentTarget.blur(); };
  for (const b of document.querySelectorAll('#demo [data-sense]')) b.onclick = e => { UI.exSense = b.dataset.sense; restart(); e.currentTarget.blur(); };
  UI.manual = false; UI.speed = 1; UI.wobble = true; UI.find = 'reported';
  UI.nose = /[?&]nose/.test(location.search);
  UI.exSense = (/[?&]sense=(camera|depth|lidar)/.exec(location.search) || [0, 'camera'])[1];
  if (/[?&]lab/.test(location.search)) { const a = $('dLab'); a.hidden = false; }
  window.addEventListener('resize', layoutDemo);
  window.addEventListener('resize', syncThumbs);
  if (document.fonts) document.fonts.ready.then(syncThumbs);
}

pickCar(true);
// the first run: the situation from ?scen= (and ?nose) if given, else the first of the shuffle
if (DEMO) {
  const q = new URLSearchParams(location.search), sc = q.get('scen');
  if (sc === 'parallel' || sc === 'perpendicular') { UI.scen = sc; UI.nose = sc === 'perpendicular' && q.has('nose'); SHUFFLE.last = sc + ':' + (UI.nose ? 1 : 0); }
  else shuffleSituation();
  demoRun(true);
}
else { loadScenario(true); if (UI.manual) preset('enter'); }
bootStage(2);
await painted();
// The first run waits: the car stands still while the loading screen fades and a moment after,
// then autoplay drives off.
const startHold = DEMO && S.playing ? { phase: S.phase } : null;
if (startHold) { S.playing = false; syncPlay(); }
fitStage();
// The shaders (about 40 programs) are compiled before the first frame, in parallel where the
// browser can (KHR_parallel_shader_compile). Compiled on first use they block the page's main
// thread for seconds, and the demo shares it with the project page.
try { await compileScene(DEMO && !EXPLORE ? driverCam : orbitCam); } catch (e) { /* first use compiles them */ }
booting = false;
wake();
// The loading screen (index.html) fades out once a few finished frames are on screen behind it,
// so the street, the display and the controls appear together. A frame scrolled out of view may
// not get animation frames: after 2.5 s it fades regardless.
{
  const boot = document.getElementById('boot');
  if (boot) {
    await Promise.race([new Promise(res => { let n = 4; const f = () => (--n <= 0 ? res() : requestAnimationFrame(f)); requestAnimationFrame(f); }),
      new Promise(res => setTimeout(res, 2500))]);
    bootStage(3);                                   // the wheel completes its two turns, then the screen fades
    await new Promise(res => setTimeout(res, 300));
    boot.classList.add('done');
    setTimeout(() => boot.remove(), 900);
  }
  // autoplay starts 1.4 s after the fade began (the fade takes 0.6 s), unless the visitor has
  // already taken over, switched the run, or the run moved on
  if (startHold) setTimeout(() => {
    if (!UI.manual && !S.playing && !VEIL.busy && S.phase === startHold.phase) { S.playing = true; syncPlay(); }
  }, 1400);
}

// Test hook: advance the auto driver without rendering (headless checks).
function fastForward(seconds) {
  for (let t = 0; t < seconds && S.playing; t += 0.02) {
    const before = S.stepIdx + S.phase;
    perceiveStep();
    update(0.02);
    placeEgo();          // the car's own model (and its shadow) where the cameras see it, as live
    if (before !== S.stepIdx + S.phase) renderList();
  }
  rebuildOverlay(); renderList();
}
// Test hook: a still of the scene from any camera (pos, target as [x, y, z] in three.js
// coordinates), without the helpers; returns a PNG data URL.
function still(pos, tgt, w, h, fov) {
  const cam = new THREE.PerspectiveCamera(fov || 35, w / h, 0.05, 3000);
  cam.position.set(...pos); cam.lookAt(new THREE.Vector3(...tgt));
  fitRenderer(w, h);
  renderer.setRenderTarget(null); renderer.setViewport(0, 0, w, h); renderer.setScissor(0, 0, w, h); renderer.setScissorTest(true);
  renderer.shadowMap.needsUpdate = true;
  withHidden(helpers(), () => renderer.render(scene, cam));
  const cv = document.createElement('canvas'); cv.width = w; cv.height = h;
  cv.getContext('2d').drawImage(renderer.domElement, 0, rH - h, w, h, 0, 0, w, h);
  return cv.toDataURL('image/png');
}
window.__sim = { TOP, THREE, driverCam, LOOP, still, pip, DEMO, demoRun, demoAuto, takeOver, layoutDemo, EGO: () => EGO, S, UI, scene, tick, senseCamera, senseDepth, PV: window.Perceive, PC, loadScenario, placeEgo, PER, WM, perceiveStep, get SC() { return SC; }, togglePlay, resetRun, fastForward, keys, toggleManual, preset, updateManual, manualReverseKey, slotVisible, onManualStop, rescuePlan,
  pipCam, SCREEN, stepColor, renderer, guides: () => [overlay, overlayStatic, marker, guideMesh, trail].filter(Boolean), contactShadows, PERF, MAT, renderAll, buildParkedMeshes, parkedParts, PARTS_CACHE };
})().catch(e => window.dispatchEvent(new ErrorEvent('error', { message: e && e.message ? e.message : String(e) })));
