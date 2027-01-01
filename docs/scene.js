// ============================================================================
// Hoverslam AI :: Deterministic Single-Flight 3D Physics Walkthrough
// - Executes compiled C++20 WebAssembly (hoverslam.wasm) directly at 500 Hz
//   (seamless fallback to 1:1 engine.js mirror only if WASM file absent).
// - Pre-allocated ring buffer + interactive timeline scrubber with event pins.
// - 3D ballistic ghost arc, ground ZEM error vector, 3σ EKF ellipsoid,
//   open-loop ghost comparison ([G]), custom GLSL Mach shock-diamond plume,
//   and live Hoverslam phase-space plot (h vs Vz).
// ============================================================================

import * as THREE from 'https://unpkg.com/three@0.160.0/build/three.module.js';

const toThree = (x, y, z, out = new THREE.Vector3()) => out.set(x, z, -y);
const quatToThree = (w, x, y, z, out = new THREE.Quaternion()) => out.set(x, z, -y, w);
const $ = (id) => document.getElementById(id);

const K_G0 = 9.80665;
const MAX_HISTORY = 2400; // Pre-allocated ring buffer (~40s @ 60 Hz snapshots)

// --- Three.js Renderer & Scene ---
const canvas = $('gl-canvas');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.12;

const scene = new THREE.Scene();
scene.background = new THREE.Color('#05070b');
scene.fog = new THREE.FogExp2('#060a12', 0.00048);

const camera = new THREE.PerspectiveCamera(48, window.innerWidth / window.innerHeight, 0.5, 6500);
scene.add(new THREE.AmbientLight('#2e3e5e', 0.88));
const keyLight = new THREE.DirectionalLight('#fff2dc', 2.4);
keyLight.position.set(240, 420, 180);
scene.add(keyLight);
const rimLight = new THREE.DirectionalLight('#38bdf8', 1.15);
rimLight.position.set(-220, 120, -240);
scene.add(rimLight);
const engineGlow = new THREE.PointLight('#ff9a3c', 0, 190, 1.4);
scene.add(engineGlow);

// --- Starfield ---
{
  const count = 2200;
  const pos = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) {
    const r = 1800 + Math.random() * 2000;
    const th = Math.random() * Math.PI * 2;
    const ph = Math.acos(Math.random() * 0.92 + 0.04);
    pos[i * 3] = r * Math.sin(ph) * Math.cos(th);
    pos[i * 3 + 1] = r * Math.cos(ph);
    pos[i * 3 + 2] = r * Math.sin(ph) * Math.sin(th);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  scene.add(new THREE.Points(g, new THREE.PointsMaterial({ color: '#dbeafe', size: 2.8, transparent: true, opacity: 0.7 })));
}

// --- Ground Grid & Landing Pad ---
{
  scene.add(new THREE.GridHelper(1000, 40, '#1e3a5f', '#0d1a2e'));
  const pad = new THREE.Mesh(
    new THREE.CylinderGeometry(28, 30, 0.4, 48),
    new THREE.MeshStandardMaterial({ color: '#0d1320', roughness: 0.85, metalness: 0.35 })
  );
  pad.position.y = -0.2;
  scene.add(pad);
  const makeRing = (r, color, opacity) => {
    const g = new THREE.RingGeometry(r - 0.38, r + 0.38, 72);
    g.rotateX(-Math.PI / 2);
    const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide }));
    m.position.y = 0.06;
    scene.add(m);
  };
  makeRing(12.0, '#f59e0b', 0.92);
  makeRing(18.0, '#38bdf8', 0.55);
  makeRing(27.0, '#64748b', 0.35);
  const barMat = new THREE.MeshBasicMaterial({ color: '#f59e0b', transparent: true, opacity: 0.65 });
  const b1 = new THREE.Mesh(new THREE.BoxGeometry(16, 0.08, 0.45), barMat);
  const b2 = new THREE.Mesh(new THREE.BoxGeometry(0.45, 0.08, 16), barMat);
  b1.position.y = 0.08; b2.position.y = 0.08;
  scene.add(b1, b2);
}

// --- Booster Mesh (Falcon-9-class) ---
const rocketGroup = new THREE.Group();
scene.add(rocketGroup);
const bodyR = 1.83, bodyH = 41.2, halfH = bodyH * 0.5;

const hull = new THREE.Mesh(
  new THREE.CylinderGeometry(bodyR, bodyR, bodyH * 0.82, 28),
  new THREE.MeshStandardMaterial({ color: '#dde5f0', metalness: 0.45, roughness: 0.35 })
);
hull.position.y = -bodyH * 0.09;
rocketGroup.add(hull);

const soot = new THREE.Mesh(
  new THREE.CylinderGeometry(bodyR + 0.02, bodyR + 0.02, bodyH * 0.24, 28),
  new THREE.MeshStandardMaterial({ color: '#273142', metalness: 0.3, roughness: 0.85 })
);
soot.position.y = -halfH + bodyH * 0.12;
rocketGroup.add(soot);

const interstage = new THREE.Mesh(
  new THREE.CylinderGeometry(bodyR * 1.01, bodyR * 1.01, bodyH * 0.18, 28),
  new THREE.MeshStandardMaterial({ color: '#10151f', metalness: 0.55, roughness: 0.42 })
);
interstage.position.y = halfH - bodyH * 0.09;
rocketGroup.add(interstage);

// 4 Grid Fins + 4 Cyan Aero Force Arrows
const gridFins = [], finArrows = [];
const finMat = new THREE.MeshStandardMaterial({ color: '#94a3b8', metalness: 0.85, roughness: 0.25 });
for (let i = 0; i < 4; i++) {
  const ang = (i * Math.PI) / 2;
  const piv = new THREE.Group();
  piv.position.set(Math.cos(ang) * (bodyR + 0.1), halfH - 2.4, Math.sin(ang) * (bodyR + 0.1));
  piv.rotation.y = -ang;
  const fin = new THREE.Mesh(new THREE.BoxGeometry(2.6, 0.28, 1.9), finMat);
  fin.position.x = 1.3;
  piv.add(fin);
  rocketGroup.add(piv);
  gridFins.push(piv);

  const arr = new THREE.ArrowHelper(
    new THREE.Vector3(0, 1, 0),
    new THREE.Vector3(Math.cos(ang) * (bodyR + 2.8), halfH - 2.4, Math.sin(ang) * (bodyR + 2.8)),
    1, 0x38bdf8, 2.2, 1.2
  );
  arr.line.material.transparent = true;
  arr.cone.material.transparent = true;
  rocketGroup.add(arr);
  finArrows.push(arr);
}

// 4 Landing Legs
const legPivots = [];
const legMat = new THREE.MeshStandardMaterial({ color: '#1a202c', metalness: 0.4, roughness: 0.55 });
for (let i = 0; i < 4; i++) {
  const ang = (i * Math.PI) / 2 + Math.PI / 4;
  const piv = new THREE.Group();
  piv.position.set(Math.cos(ang) * bodyR, -halfH + 4.4, Math.sin(ang) * bodyR);
  piv.rotation.y = -ang;
  const leg = new THREE.Mesh(new THREE.BoxGeometry(0.42, 10.6, 0.9), legMat);
  leg.position.set(0.35, 5.1, 0);
  piv.add(leg);
  rocketGroup.add(piv);
  legPivots.push(piv);
}

// Gimbaled Nozzle + Amber TVC Arrow
const nozzlePivot = new THREE.Group();
nozzlePivot.position.set(0, -halfH, 0);
rocketGroup.add(nozzlePivot);
const bell = new THREE.Mesh(
  new THREE.CylinderGeometry(0.55, 1.15, 2.6, 20, 1, true),
  new THREE.MeshStandardMaterial({ color: '#1e2430', metalness: 0.8, roughness: 0.35, side: THREE.DoubleSide })
);
bell.position.y = -1.2;
nozzlePivot.add(bell);
const tvcArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, -1.5, 0), 1, 0xf59e0b, 3.8, 2.0);
tvcArrow.line.material.transparent = true;
tvcArrow.cone.material.transparent = true;
nozzlePivot.add(tvcArrow);

// Custom GLSL Exhaust Plume with Oscillating Mach Shock Diamonds
const plumeUniforms = { uTime: { value: 0 }, uThrottle: { value: 0 }, uDensity: { value: 1.0 } };
const pGeo = new THREE.CylinderGeometry(1.1, 3.2, 36.0, 28, 24, true);
pGeo.translate(0, -18.0, 0);
const plumeMesh = new THREE.Mesh(pGeo, new THREE.ShaderMaterial({
  uniforms: plumeUniforms,
  transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
  vertexShader: `
    varying vec2 vUv; varying vec3 vNormal; varying vec3 vViewPos;
    uniform float uTime; uniform float uThrottle;
    void main() {
      vUv = uv; vec3 p = position;
      float down = 1.0 - uv.y;
      float taper = mix(1.0, 0.22, pow(down, 1.15));
      float flutter = sin(uTime * 48.0 + p.y * 1.1) * 0.08 * down * uThrottle;
      p.xz *= (taper + flutter);
      vec4 mv = modelViewMatrix * vec4(p, 1.0);
      vViewPos = -mv.xyz; vNormal = normalize(normalMatrix * normal);
      gl_Position = projectionMatrix * mv;
    }`,
  fragmentShader: `
    varying vec2 vUv; varying vec3 vNormal; varying vec3 vViewPos;
    uniform float uTime; uniform float uThrottle; uniform float uDensity;
    void main() {
      if (uThrottle < 0.02) discard;
      float down = 1.0 - vUv.y;
      float ndotv = abs(dot(normalize(vNormal), normalize(vViewPos)));
      float edgeFade = pow(ndotv, 1.45);
      float axialFade = pow(1.0 - down, 1.35) * smoothstep(0.0, 0.06, down);
      float freq = mix(22.0, 38.0, clamp(uDensity, 0.0, 1.2));
      float diamond = pow(max(0.0, cos(down * freq - uTime * 22.0)), 6.0);
      float core = smoothstep(0.75, 0.0, down) * (0.65 + 1.25 * diamond);
      vec3 col = mix(vec3(0.85,0.18,0.05), vec3(1.0,0.48,0.12), clamp(1.0 - down * 1.2, 0.0, 1.0));
      col = mix(col, vec3(1.0,0.96,0.85), clamp(core, 0.0, 1.0));
      gl_FragColor = vec4(col * (1.25 + 0.6 * diamond), (axialFade * edgeFade * 0.92 + core * edgeFade * 0.55) * uThrottle);
    }`,
}));
plumeMesh.position.y = -2.3;
nozzlePivot.add(plumeMesh);

// 3D ES-EKF 3σ Uncertainty Ellipsoid
const ellipMat = new THREE.MeshBasicMaterial({ color: '#38bdf8', wireframe: true, transparent: true, opacity: 0.3, depthWrite: false });
const ellipsoid = new THREE.Mesh(new THREE.SphereGeometry(1, 20, 14), ellipMat);
scene.add(ellipsoid);

// 3D Ghost Ballistic Impact Arc (dashed) & Ground ZEM Error Vector (bright green)
const arcGeo = new THREE.BufferGeometry();
arcGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(28 * 3), 3));
const arcLine = new THREE.Line(arcGeo, new THREE.LineDashedMaterial({ color: '#4ade80', dashSize: 8, gapSize: 5, transparent: true, opacity: 0.72 }));
scene.add(arcLine);

const zemGeo = new THREE.BufferGeometry();
zemGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3));
const zemLine = new THREE.Line(zemGeo, new THREE.LineBasicMaterial({ color: '#4ade80', transparent: true, opacity: 0.92 }));
scene.add(zemLine);

const impactDot = new THREE.Mesh(
  new THREE.RingGeometry(1.5, 3.0, 24).rotateX(-Math.PI / 2),
  new THREE.MeshBasicMaterial({ color: '#4ade80', side: THREE.DoubleSide, transparent: true, opacity: 0.85 })
);
impactDot.position.y = 0.25;
scene.add(impactDot);

// Open-Loop Uncontrolled Ghost Wireframe Rocket ([G] toggle)
let showGhost = false;
const ghostMesh = new THREE.Mesh(
  new THREE.CylinderGeometry(bodyR, bodyR, bodyH, 10, 1, true),
  new THREE.MeshBasicMaterial({ color: '#f43f5e', wireframe: true, transparent: true, opacity: 0.45 })
);
ghostMesh.visible = false;
scene.add(ghostMesh);

// Ambient Wind Shear Streamlines (Magenta)
const windCount = 68;
const windPositions = new Float32Array(windCount * 6);
const windSeeds = Array.from({ length: windCount }, () => ({
  x: (Math.random() - 0.5) * 320, y: (Math.random() - 0.5) * 220, z: (Math.random() - 0.5) * 320,
}));
const windGeo = new THREE.BufferGeometry();
windGeo.setAttribute('position', new THREE.BufferAttribute(windPositions, 3));
scene.add(new THREE.LineSegments(windGeo, new THREE.LineBasicMaterial({ color: '#c084fc', transparent: true, opacity: 0.3 })));

// Trajectory Ribbons (Truth cyan, EKF amber, Ghost red)
const makeTrail = (color, opacity) => {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_HISTORY * 3), 3));
  g.setDrawRange(0, 0);
  const l = new THREE.Line(g, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
  scene.add(l);
  return l;
};
const truthLine = makeTrail('#38bdf8', 0.65);
const ekfLine = makeTrail('#f59e0b', 0.55);
const ghostLine = makeTrail('#f43f5e', 0.42);
ghostLine.visible = false;

// --- Ground-Effect Dust Particles ---
const maxDust = 220;
const dustPos = new Float32Array(maxDust * 3);
const dustVel = new Float32Array(maxDust * 3);
const dustLife = new Float32Array(maxDust).fill(-1);
const dustGeo = new THREE.BufferGeometry();
dustGeo.setAttribute('position', new THREE.BufferAttribute(dustPos, 3));
scene.add(new THREE.Points(dustGeo, new THREE.PointsMaterial({ color: '#cbd5e1', size: 6.0, transparent: true, opacity: 0.36, depthWrite: false })));
let dustCur = 0;

function spawnDust(origin, n, spd) {
  for (let i = 0; i < n; i++) {
    const idx = dustCur++ % maxDust;
    const a = Math.random() * Math.PI * 2;
    const s = spd * (0.45 + Math.random() * 0.9);
    dustPos[idx * 3] = origin.x + Math.cos(a) * 2.5;
    dustPos[idx * 3 + 1] = 1.0 + Math.random() * 2.2;
    dustPos[idx * 3 + 2] = origin.z + Math.sin(a) * 2.5;
    dustVel[idx * 3] = Math.cos(a) * s;
    dustVel[idx * 3 + 1] = 2.0 + Math.random() * 8.0;
    dustVel[idx * 3 + 2] = Math.sin(a) * s;
    dustLife[idx] = 1.0;
  }
}
function updateDust(dt) {
  for (let i = 0; i < maxDust; i++) {
    if (dustLife[i] <= 0) { dustPos[i * 3 + 1] = -999; continue; }
    dustLife[i] -= dt * 0.52;
    dustPos[i * 3] += dustVel[i * 3] * dt;
    dustPos[i * 3 + 1] += dustVel[i * 3 + 1] * dt;
    dustPos[i * 3 + 2] += dustVel[i * 3 + 2] * dt;
    dustVel[i * 3] *= 0.96; dustVel[i * 3 + 2] *= 0.96;
  }
  dustGeo.attributes.position.needsUpdate = true;
}

// --- Runtime Engine Adapter (C++20 WASM primary, engine.js fallback) ---
let wasmMod = null;
let useWasm = false;
let jsSim = null;
let jsGhost = null;

async function initBackend() {
  if (typeof window.HoverslamWasm === 'function') {
    try {
      wasmMod = await window.HoverslamWasm();
      useWasm = true;
      $('runtime-badge').textContent = 'C++20 WASM';
      return;
    } catch (err) {
      console.warn('WASM init failed, falling back to JS mirror:', err);
    }
  }
  useWasm = false;
  jsSim = new HoverslamSim();
  jsGhost = new HoverslamSim();
  $('runtime-badge').textContent = 'JS 1:1 MIRROR';
}

// Pre-allocated state ring buffer (48 floats per frame)
const STRIDE = 48;
const ring = new Float64Array(MAX_HISTORY * STRIDE);
let ringLen = 0;
let scrubIdx = -1; // -1 = live head
let curSeed = 4821;
let paused = false;
let camOverride = 0;
let avgCpuUs = 1.4;
let flightDone = false;
let eventPins = [];
let seenBlackout = false, seenRelock = false, seenBurn = false, seenTouchdown = false;

const PHASE_NAMES = ['AERO_GLIDE', 'IGNITION_WAIT', 'HOVERSLAM', 'FINAL_TOUCHDOWN', 'LANDED', 'CRASHED'];

function packJsState(out) {
  const s = jsSim.truth, e = jsSim.ekf, t = jsSim.telem, p = jsSim.params;
  out[0] = s.pos.x; out[1] = s.pos.y; out[2] = s.pos.z;
  out[3] = s.vel.x; out[4] = s.vel.y; out[5] = s.vel.z;
  out[6] = s.quat.w; out[7] = s.quat.x; out[8] = s.quat.y; out[9] = s.quat.z;
  out[10] = e.pos.x; out[11] = e.pos.y; out[12] = e.pos.z;
  out[13] = e.sigmaPosX; out[14] = e.sigmaPosY; out[15] = e.sigmaPosZ;
  out[16] = s.fuelMass; out[17] = s.act.throttle; out[18] = s.act.gimbalX; out[19] = s.act.gimbalY; out[20] = s.legDeploy;
  out[21] = s.act.finX; out[22] = s.act.finY; out[23] = s.qDyn;
  out[24] = p.dryMass + s.fuelMass; out[25] = s.mdot; out[26] = t.dvRemaining; out[27] = s.time;
  out[28] = s.wind.x; out[29] = s.wind.y; out[30] = t.rho;
  out[31] = t.aCmdWorld.x; out[32] = t.aCmdWorld.y; out[33] = t.aCmdWorld.z;
  out[34] = t.zBurn; out[35] = t.tGo;
  out[36] = PHASE_NAMES.indexOf(jsSim.phase);
  out[37] = t.gpsBlackout ? 1 : 0;
  out[38] = s.grounded ? 1 : 0;
  out[39] = jsSim.result.success ? 1 : 0;
  out[40] = jsSim.result.posErr;
  out[41] = jsSim.result.tiltDeg;
  out[42] = e.posCovTrace;
  out[43] = t.finForceMag;
  out[44] = jsSim.result.vz;
  out[45] = jsGhost.truth.pos.x; out[46] = jsGhost.truth.pos.y; out[47] = jsGhost.truth.pos.z;
}

const liveBuf = new Float64Array(STRIDE);

function readLiveState() {
  if (useWasm) {
    const ptr = wasmMod._hs_state_ptr() / 8;
    liveBuf.set(wasmMod.HEAPF64.subarray(ptr, ptr + STRIDE));
  } else {
    packJsState(liveBuf);
  }
}

function recordFrame() {
  if (ringLen >= MAX_HISTORY) return;
  ring.set(liveBuf, ringLen * STRIDE);
  const idx = ringLen++;
  const blackout = liveBuf[37] > 0.5;
  const phaseIdx = Math.round(liveBuf[36]);
  const grounded = liveBuf[38] > 0.5;

  if (idx === 0) addPin(0, 'Entry', '#38bdf8');
  if (blackout && !seenBlackout) { seenBlackout = true; addPin(idx, 'GPS Loss', '#f59e0b'); }
  if (!blackout && seenBlackout && !seenRelock) { seenRelock = true; addPin(idx, 'GPS Lock', '#38bdf8'); }
  if ((phaseIdx === 2 || phaseIdx === 3) && !seenBurn) { seenBurn = true; addPin(idx, 'Hoverslam', '#fb923c'); }
  if (grounded && !seenTouchdown) { seenTouchdown = true; addPin(idx, 'Touchdown', '#4ade80'); }

  const slider = $('tl-slider');
  slider.max = Math.max(0, ringLen - 1);
  if (scrubIdx === -1) slider.value = idx;
  renderPins();
}

function addPin(idx, label, color) {
  eventPins.push({ idx, label, color });
}
function renderPins() {
  const maxIdx = Math.max(1, ringLen - 1);
  $('tl-pins').innerHTML = eventPins.map((p) => {
    const pct = (p.idx / maxIdx) * 100;
    return `<div class="tl-pin" style="left:${pct}%;background:${p.color};color:${p.color}"></div>` +
           `<div class="tl-pin-label" style="left:${pct}%">${p.label}</div>`;
  }).join('');
}

function startNewScenario(seedOverride) {
  curSeed = seedOverride ?? (1000 + Math.floor(Math.random() * 8999));
  const rr = (a, b) => a + Math.random() * (b - a);
  const ang = Math.random() * Math.PI * 2;
  const offset = rr(180, 320);
  const px = Math.cos(ang) * offset;
  const py = Math.sin(ang) * offset;
  const pz = rr(1450, 1920);
  const vx = -Math.cos(ang) * rr(18, 26);
  const vy = -Math.sin(ang) * rr(18, 26);
  const vz = rr(-146, -128);
  const roll = rr(-12, 12);
  const pitch = rr(-14, 14);
  const yaw = rr(-18, 18);
  const wx = (Math.random() < 0.5 ? -1 : 1) * rr(6, 13.5);
  const wy = rr(-6, 6);

  if (useWasm) {
    wasmMod._hs_reset(curSeed, px, py, pz, vx, vy, vz, roll, pitch, yaw, wx, wy);
  } else {
    const sc = {
      initPos: { x: px, y: py, z: pz }, initVel: { x: vx, y: vy, z: vz },
      initEulerDeg: { x: roll, y: pitch, z: yaw }, initOmega: { x: 0.02, y: -0.02, z: 0.01 },
      initFuelMass: 9800, wind: { baseX: wx, baseY: wy, gustsEnabled: true, gustAmp: 4.2 },
      sensorNoiseScale: 1.1, gpsDropout: true, seed: curSeed,
    };
    jsSim.reset(sc, 'MPC_HOVERSLAM');
    jsGhost.reset(sc, 'OPEN_LOOP');
  }

  ringLen = 0; scrubIdx = -1; flightDone = false; paused = false;
  eventPins = []; seenBlackout = seenRelock = seenBurn = seenTouchdown = false;
  dustLife.fill(-1);
  $('touchdown-toast').classList.remove('show');
  $('t-seed').textContent = curSeed;
  $('tl-end').textContent = '--';
  readLiveState();
  recordFrame();
}

// --- Phase-Space Curve Plotter (h vs Vz) ---
const psCtx = $('phase-canvas').getContext('2d');
function drawPhaseSpace(curAlt, curVz, curIdx) {
  const w = 236, h = 132;
  psCtx.clearRect(0, 0, w, h);
  const maxAlt = 1950, maxVz = 180;
  const xOf = (vz) => 12 + (Math.min(maxVz, Math.max(0, -vz)) / maxVz) * (w - 22);
  const yOf = (alt) => h - 14 - (Math.min(maxAlt, Math.max(0, alt)) / maxAlt) * (h - 24);

  // Subtle axes
  psCtx.strokeStyle = 'rgba(148,163,184,0.22)';
  psCtx.lineWidth = 1;
  psCtx.beginPath();
  psCtx.moveTo(12, 8); psCtx.lineTo(12, h - 14); psCtx.lineTo(w - 8, h - 14);
  psCtx.stroke();

  // Theoretical Suicide-Burn Ignition Curve: h = vz^2 / (2 * a_net)
  psCtx.setLineDash([4, 3]);
  psCtx.strokeStyle = 'rgba(245,158,11,0.72)';
  psCtx.beginPath();
  const aNet = 14.2;
  for (let vz = 0; vz <= maxVz; vz += 4) {
    const alt = (vz * vz) / (2 * aNet) + 18;
    const x = xOf(-vz), y = yOf(alt);
    if (vz === 0) psCtx.moveTo(x, y); else psCtx.lineTo(x, y);
  }
  psCtx.stroke();
  psCtx.setLineDash([]);

  // Recorded vehicle trajectory
  if (curIdx > 1) {
    psCtx.strokeStyle = 'rgba(56,189,248,0.85)';
    psCtx.lineWidth = 1.6;
    psCtx.beginPath();
    for (let i = 0; i <= curIdx; i += 2) {
      const off = i * STRIDE;
      const x = xOf(ring[off + 5]), y = yOf(ring[off + 2]);
      if (i === 0) psCtx.moveTo(x, y); else psCtx.lineTo(x, y);
    }
    psCtx.stroke();
  }

  // Live state dot
  psCtx.fillStyle = '#ffffff';
  psCtx.beginPath();
  psCtx.arc(xOf(curVz), yOf(curAlt), 3.3, 0, Math.PI * 2);
  psCtx.fill();
  psCtx.fillStyle = 'rgba(148,163,184,0.75)';
  psCtx.font = '8px monospace';
  psCtx.fillText('h', 15, 14);
  psCtx.fillText('-Vz (m/s)', w - 50, h - 4);
}

// --- Sync 3D Scene & HUD from ANY state slice (live or scrubbed) ---
const tmpPos = new THREE.Vector3(), tmpEkf = new THREE.Vector3();
const camTarget = new THREE.Vector3(), desiredCamPos = new THREE.Vector3(), desiredTarget = new THREE.Vector3();
let lastHudTick = 0;

function applyStateToScene(st, idx, now, dtReal) {
  const px = st[0], py = st[1], pz = st[2];
  const vx = st[3], vy = st[4], vz = st[5];
  const qw = st[6], qx = st[7], qy = st[8], qz = st[9];
  const ex = st[10], ey = st[11], ez = st[12];
  const sx = st[13], sy = st[14], sz = st[15];
  const th = st[17], gx = st[18], gy = st[19], leg = st[20];
  const fx = st[21], fy = st[22], qDyn = st[23];
  const mass = st[24], mdot = st[25], dvRem = st[26], time = st[27];
  const wx = st[28], wy = st[29], rho = st[30];
  const ax = st[31], ay = st[32], az = st[33];
  const phaseIdx = Math.round(st[36]);
  const blackout = st[37] > 0.5;
  const grounded = st[38] > 0.5;
  const ok = st[39] > 0.5;
  const tdErr = st[40], tdTilt = st[41], trP = st[42], finMag = st[43], tdVz = st[44];
  const gxPos = st[45], gyPos = st[46], gzPos = st[47];

  toThree(px, py, pz, tmpPos);
  toThree(ex, ey, ez, tmpEkf);
  rocketGroup.position.copy(tmpPos);
  quatToThree(qw, qx, qy, qz, rocketGroup.quaternion);

  for (let i = 0; i < 4; i++) legPivots[i].rotation.z = -leg * 1.98;

  const finScale = Math.min(28, (qDyn / 3500) * 14 + 0.01);
  for (let i = 0; i < 4; i++) {
    const defl = (i % 2 === 0 ? fx : fy);
    gridFins[i].rotation.x = defl * 1.4;
    const len = Math.max(0.5, finScale * (0.25 + Math.abs(defl) * 3.8));
    finArrows[i].setLength(len, Math.min(2.6, len * 0.35), Math.min(1.4, len * 0.22));
    const op = qDyn > 180 ? Math.min(0.92, qDyn / 2400) : 0;
    finArrows[i].line.material.opacity = op;
    finArrows[i].cone.material.opacity = op;
  }

  nozzlePivot.rotation.set(gx, 0, gy);
  plumeUniforms.uTime.value = now * 0.001;
  plumeUniforms.uThrottle.value = th;
  plumeUniforms.uDensity.value = rho / 1.225;
  plumeMesh.scale.set(0.8 + th * 0.4, 0.45 + th * 0.85, 0.8 + th * 0.4);
  engineGlow.position.copy(tmpPos).add(new THREE.Vector3(0, -halfH - 6, 0));
  engineGlow.intensity = th * 18.0;
  tvcArrow.visible = th > 0.03;
  if (tvcArrow.visible) tvcArrow.setLength(10 + th * 26, 3.8, 2.0);

  // 3σ ES-EKF Ellipsoid
  ellipsoid.position.copy(tmpEkf);
  const boost = blackout ? 1.85 : 1.0;
  ellipsoid.scale.set(Math.max(2.6, sx * 3 * boost), Math.max(2.6, sz * 3 * boost), Math.max(2.6, sy * 3 * boost));
  ellipMat.color.set(blackout ? '#f59e0b' : '#38bdf8');
  ellipMat.opacity = blackout ? 0.58 : 0.26;

  // 3D Ballistic Ghost Impact Arc & Ground ZEM Error Vector
  const disc = Math.max(0, vz * vz + 2 * K_G0 * Math.max(0, pz));
  const tImp = Math.max(0, (vz + Math.sqrt(disc)) / K_G0);
  const aArr = arcGeo.attributes.position.array;
  for (let k = 0; k < 28; k++) {
    const tt = (k / 27) * tImp;
    aArr[k * 3] = px + vx * tt;
    aArr[k * 3 + 1] = Math.max(0.2, pz + vz * tt - 0.5 * K_G0 * tt * tt);
    aArr[k * 3 + 2] = -(py + vy * tt);
  }
  arcGeo.attributes.position.needsUpdate = true;
  arcLine.computeLineDistances();
  arcLine.visible = !grounded && pz > 8;

  const impX = px + vx * tImp, impY = py + vy * tImp;
  const zArr = zemGeo.attributes.position.array;
  zArr[0] = impX; zArr[1] = 0.28; zArr[2] = -impY;
  zArr[3] = 0;    zArr[4] = 0.28; zArr[5] = 0;
  zemGeo.attributes.position.needsUpdate = true;
  zemLine.visible = !grounded && pz > 5;
  impactDot.position.set(impX, 0.25, -impY);
  impactDot.visible = zemLine.visible;

  // Open-loop ghost rocket
  ghostMesh.visible = showGhost;
  ghostLine.visible = showGhost;
  if (showGhost) {
    ghostMesh.position.set(gxPos, gzPos, -gyPos);
  }

  // Wind streamlines
  const wp = windGeo.attributes.position.array;
  const wvx = wx * 2.2, wvz = -wy * 2.2;
  const wFac = Math.max(0.4, Math.hypot(wvx, wvz) * 0.045);
  for (let i = 0; i < windCount; i++) {
    const sd = windSeeds[i];
    if (!paused && scrubIdx === -1) {
      sd.x = ((sd.x + wvx * dtReal * 2.1 + 160) % 320) - 160;
      sd.z = ((sd.z + wvz * dtReal * 2.1 + 160) % 320) - 160;
    }
    const b = i * 6;
    wp[b] = tmpPos.x + sd.x; wp[b + 1] = Math.max(4, tmpPos.y + sd.y); wp[b + 2] = tmpPos.z + sd.z;
    wp[b + 3] = wp[b] + wvx * wFac; wp[b + 4] = wp[b + 1]; wp[b + 5] = wp[b + 2] + wvz * wFac;
  }
  windGeo.attributes.position.needsUpdate = true;

  // Trails up to current idx
  const n = Math.min(idx + 1, MAX_HISTORY);
  const tArr = truthLine.geometry.attributes.position.array;
  const eArr = ekfLine.geometry.attributes.position.array;
  const gArr = ghostLine.geometry.attributes.position.array;
  for (let i = 0; i < n; i++) {
    const o = i * STRIDE;
    tArr[i * 3] = ring[o];      tArr[i * 3 + 1] = ring[o + 2];  tArr[i * 3 + 2] = -ring[o + 1];
    eArr[i * 3] = ring[o + 10]; eArr[i * 3 + 1] = ring[o + 12]; eArr[i * 3 + 2] = -ring[o + 11];
    gArr[i * 3] = ring[o + 45]; gArr[i * 3 + 1] = ring[o + 47]; gArr[i * 3 + 2] = -ring[o + 46];
  }
  truthLine.geometry.setDrawRange(0, n); truthLine.geometry.attributes.position.needsUpdate = true;
  ekfLine.geometry.setDrawRange(0, n);   ekfLine.geometry.attributes.position.needsUpdate = true;
  ghostLine.geometry.setDrawRange(0, n); ghostLine.geometry.attributes.position.needsUpdate = true;

  // Dust
  if (pz < 35 && th > 0.08 && !grounded && scrubIdx === -1) spawnDust(tmpPos, 3, 24 + th * 30);
  if (!paused && scrubIdx === -1) updateDust(dtReal);

  // Automated Cinematic Camera Director
  const camMode = camOverride !== 0 ? camOverride : (pz > 650 ? 3 : (pz > 120 ? 1 : 2));
  if (camMode === 3) {
    desiredCamPos.set(tmpPos.x + 190, tmpPos.y + 68, tmpPos.z + 250);
    desiredTarget.set(tmpPos.x * 0.65, tmpPos.y * 0.65, tmpPos.z * 0.65);
  } else if (camMode === 1) {
    desiredCamPos.set(tmpPos.x + 84, tmpPos.y + 22, tmpPos.z + 98);
    desiredTarget.copy(tmpPos);
  } else {
    desiredCamPos.set(92, 24, 120);
    desiredTarget.set(tmpPos.x * 0.42, Math.max(18, tmpPos.y * 0.56), tmpPos.z * 0.42);
  }
  camera.position.lerp(desiredCamPos, 0.06);
  camTarget.lerp(desiredTarget, 0.09);
  if (th > 0.15 && !grounded && scrubIdx === -1) {
    const amp = th * Math.max(0.15, 1 - pz / 260) * 0.5;
    camera.position.x += (Math.random() - 0.5) * amp;
    camera.position.y += (Math.random() - 0.5) * amp;
  }
  camera.lookAt(camTarget);

  // HUD update (~20 Hz)
  if (now - lastHudTick >= 45) {
    lastHudTick = now;
    $('t-time').textContent = `${time.toFixed(2)}s`;
    $('t-alt').textContent = `${pz.toFixed(1)} m`;
    $('t-vz').textContent = `${vz.toFixed(1)} m/s`;
    $('t-ekf').textContent = `${(Math.sqrt(trP) * 3).toFixed(2)} m`;
    $('t-cpu').textContent = `${avgCpuUs.toFixed(1)} µs`;
    $('tl-cur').textContent = `T+ ${time.toFixed(2)}s`;

    $('eq-q').textContent = `${(qDyn / 1000).toFixed(2)} kPa`;
    $('eq-fin').textContent = `${(finMag / 1000).toFixed(1)}`;
    $('eq-trp').textContent = `${trP.toFixed(3)} m²`;
    $('eq-mdot').textContent = `${(-mdot).toFixed(1)} kg/s`;
    $('eq-dv').textContent = Math.round(dvRem).toString();
    $('eq-acmd').textContent = `[${ax.toFixed(1)}, ${ay.toFixed(1)}, ${az.toFixed(1)}] m/s²`;

    const gpsEl = $('gps-state');
    gpsEl.textContent = blackout ? '[IMU DEAD-RECKONING]' : '[GPS LOCK]';
    gpsEl.className = blackout ? 'gps-blackout' : 'gps-lock';

    // Dynamic Phase Highlighting on Equation Cards
    const isBurn = phaseIdx === 2 || phaseIdx === 3;
    $('card-aero').className = 'eq-card' + (!blackout && !isBurn && !grounded ? ' active' : '');
    $('card-ekf').className = 'eq-card' + (blackout ? ' active amber-border' : '');
    $('card-tsio').className = 'eq-card' + (isBurn ? ' active amber-border' : '');
    $('card-zem').className = 'eq-card' + ((isBurn || grounded) ? ' active' : '');

    const tag = $('phase-tag');
    if (blackout && !grounded) { tag.textContent = 'GPS BLACKOUT · DEAD-RECKONING'; tag.className = 'blackout'; }
    else if (grounded) { tag.textContent = ok ? 'TOUCHDOWN CONFIRMED' : 'HARD IMPACT'; tag.className = ok ? 'ok' : 'fail'; }
    else if (isBurn) { tag.textContent = PHASE_NAMES[phaseIdx].replace('_', ' '); tag.className = 'burn'; }
    else { tag.textContent = PHASE_NAMES[phaseIdx].replace('_', ' '); tag.className = ''; }

    if (grounded) {
      $('td-title').textContent = ok ? 'TOUCHDOWN CONFIRMED' : 'HARD IMPACT';
      $('td-title').className = ok ? '' : 'fail';
      $('td-stats').textContent = `${tdErr.toFixed(2)} m POS ERR · -${tdVz.toFixed(2)} m/s Vz · ${tdTilt.toFixed(2)}° TILT`;
      $('touchdown-toast').classList.add('show');
    } else {
      $('touchdown-toast').classList.remove('show');
    }

    drawPhaseSpace(pz, vz, idx);
  }
}

// --- Controls & Scrubber Events ---
$('tl-slider').addEventListener('input', (e) => {
  const v = parseInt(e.target.value, 10);
  scrubIdx = (v >= ringLen - 1 && flightDone) ? ringLen - 1 : v;
  paused = true;
  lastHudTick = 0;
});
$('btn-new-seed').addEventListener('click', () => startNewScenario());
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); paused = !paused; if (!paused) scrubIdx = -1; }
  else if (e.key === 'n' || e.key === 'N') startNewScenario();
  else if (e.key === 'g' || e.key === 'G') showGhost = !showGhost;
  else if (e.key === 'h' || e.key === 'H') $('hud').classList.toggle('hidden');
  else if (e.key === '0') camOverride = 0;
  else if (e.key === '1') camOverride = 1;
  else if (e.key === '2') camOverride = 2;
  else if (e.key === '3') camOverride = 3;
});
window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

// --- Main Loop ---
let lastNow = performance.now();
function animate(now) {
  requestAnimationFrame(animate);
  const dtReal = Math.min((now - lastNow) / 1000, 0.05);
  lastNow = now;

  if (!paused && !flightDone && scrubIdx === -1) {
    const steps = 8; // ~480-500 Hz @ 60 FPS
    const t0 = performance.now();
    if (useWasm) {
      wasmMod._hs_step_n(steps);
    } else {
      for (let i = 0; i < steps; i++) {
        if (!jsSim.truth.grounded) jsSim.step();
        if (!jsGhost.truth.grounded) jsGhost.step();
      }
    }
    const elapsedUs = ((performance.now() - t0) * 1000) / steps;
    avgCpuUs = avgCpuUs * 0.9 + elapsedUs * 0.1;

    readLiveState();
    recordFrame();
    if (liveBuf[38] > 0.5) {
      flightDone = true;
      $('tl-end').textContent = `T+ ${liveBuf[27].toFixed(2)}s`;
    }
  }

  const activeIdx = scrubIdx >= 0 ? Math.min(scrubIdx, ringLen - 1) : Math.max(0, ringLen - 1);
  const slice = ring.subarray(activeIdx * STRIDE, (activeIdx + 1) * STRIDE);
  applyStateToScene(slice, activeIdx, now, dtReal);
  renderer.render(scene, camera);
}

// Boot
initBackend().then(() => {
  startNewScenario(4821);
  requestAnimationFrame(animate);
});
