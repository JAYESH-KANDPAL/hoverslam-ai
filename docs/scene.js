// ============================================================================
// Hoverslam AI :: Full-Bleed Three.js + Custom GLSL 3D Physics Visualizer
// Renders every differential equation live in 3D space at 60 FPS while the
// 500 Hz deterministic 6-DOF + 15-state ES-EKF + MPC engine runs continuously.
// ============================================================================

import * as THREE from 'https://unpkg.com/three@0.160.0/build/three.module.js';

// Coordinate transform: Physics ENU (x=E, y=N, z=Up) -> Three.js (x=E, y=Up, z=-N)
const toThree = (p, out = new THREE.Vector3()) => out.set(p.x, p.z, -p.y);
const quatToThree = (q, out = new THREE.Quaternion()) => out.set(q.x, q.z, -q.y, q.w);

const $ = (id) => document.getElementById(id);

// --- Renderer & Scene ---
const canvas = $('gl-canvas');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.12;

const scene = new THREE.Scene();
scene.background = new THREE.Color('#05070b');
scene.fog = new THREE.FogExp2('#070b14', 0.00055);

const camera = new THREE.PerspectiveCamera(48, window.innerWidth / window.innerHeight, 0.5, 6000);
camera.position.set(160, 120, 190);

// --- Lighting ---
scene.add(new THREE.AmbientLight('#2e3e5e', 0.85));
const keyLight = new THREE.DirectionalLight('#fff2dc', 2.4);
keyLight.position.set(220, 420, 180);
scene.add(keyLight);
const rimLight = new THREE.DirectionalLight('#38bdf8', 1.15);
rimLight.position.set(-220, 120, -240);
scene.add(rimLight);
const engineGlow = new THREE.PointLight('#ff9a3c', 0, 180, 1.4);
scene.add(engineGlow);

// --- Starfield ---
{
  const count = 2400;
  const pos = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) {
    const r = 1800 + Math.random() * 2000;
    const th = Math.random() * Math.PI * 2;
    const ph = Math.acos(Math.random() * 0.92 + 0.04); // upper hemisphere
    pos[i * 3] = r * Math.sin(ph) * Math.cos(th);
    pos[i * 3 + 1] = r * Math.cos(ph);
    pos[i * 3 + 2] = r * Math.sin(ph) * Math.sin(th);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  const m = new THREE.PointsMaterial({ color: '#dbeafe', size: 3.0, transparent: true, opacity: 0.72, sizeAttenuation: true });
  scene.add(new THREE.Points(g, m));
}

// --- Ground Grid & Landing Pad ---
{
  const grid = new THREE.GridHelper(900, 36, '#1e3a5f', '#0d1a2e');
  grid.position.y = 0;
  scene.add(grid);

  // Pad deck
  const padGeo = new THREE.CylinderGeometry(28, 30, 0.4, 48);
  const padMat = new THREE.MeshStandardMaterial({ color: '#0d1320', roughness: 0.85, metalness: 0.35 });
  const pad = new THREE.Mesh(padGeo, padMat);
  pad.position.y = -0.2;
  scene.add(pad);

  // Concentric glowing target rings
  const makeRing = (r, color, opacity) => {
    const g = new THREE.RingGeometry(r - 0.38, r + 0.38, 72);
    g.rotateX(-Math.PI / 2);
    const m = new THREE.MeshBasicMaterial({ color, transparent: true, opacity, side: THREE.DoubleSide });
    const mesh = new THREE.Mesh(g, m);
    mesh.position.y = 0.06;
    scene.add(mesh);
  };
  makeRing(12.0, '#f59e0b', 0.9);
  makeRing(18.0, '#38bdf8', 0.55);
  makeRing(27.0, '#64748b', 0.35);

  // Crosshair bars
  const barMat = new THREE.MeshBasicMaterial({ color: '#f59e0b', transparent: true, opacity: 0.65 });
  const bar1 = new THREE.Mesh(new THREE.BoxGeometry(16, 0.08, 0.45), barMat);
  const bar2 = new THREE.Mesh(new THREE.BoxGeometry(0.45, 0.08, 16), barMat);
  bar1.position.y = 0.08;
  bar2.position.y = 0.08;
  scene.add(bar1, bar2);
}

// --- Detailed Falcon-9-Class Booster Mesh ---
const rocketGroup = new THREE.Group();
scene.add(rocketGroup);

const bodyRadius = 1.83;
const bodyHeight = 41.2;
const halfH = bodyHeight * 0.5;

// White/metallic fuselage
const hull = new THREE.Mesh(
  new THREE.CylinderGeometry(bodyRadius, bodyRadius, bodyHeight * 0.82, 28),
  new THREE.MeshStandardMaterial({ color: '#dde5f0', metalness: 0.45, roughness: 0.35 })
);
hull.position.y = -bodyHeight * 0.09;
rocketGroup.add(hull);

// Lower reentry soot band
const soot = new THREE.Mesh(
  new THREE.CylinderGeometry(bodyRadius + 0.02, bodyRadius + 0.02, bodyHeight * 0.24, 28),
  new THREE.MeshStandardMaterial({ color: '#273142', metalness: 0.3, roughness: 0.85 })
);
soot.position.y = -halfH + bodyHeight * 0.12;
rocketGroup.add(soot);

// Upper black carbon interstage
const interstage = new THREE.Mesh(
  new THREE.CylinderGeometry(bodyRadius * 1.01, bodyRadius * 1.01, bodyHeight * 0.18, 28),
  new THREE.MeshStandardMaterial({ color: '#10151f', metalness: 0.55, roughness: 0.42 })
);
interstage.position.y = halfH - bodyHeight * 0.09;
rocketGroup.add(interstage);

// 4 Articulated Titanium Grid Fins + 4 Cyan Aero Force Arrows
const gridFins = [];
const finArrows = [];
const finMat = new THREE.MeshStandardMaterial({ color: '#94a3b8', metalness: 0.85, roughness: 0.25 });
for (let i = 0; i < 4; i++) {
  const angle = (i * Math.PI) / 2;
  const pivot = new THREE.Group();
  pivot.position.set(Math.cos(angle) * (bodyRadius + 0.1), halfH - 2.4, Math.sin(angle) * (bodyRadius + 0.1));
  pivot.rotation.y = -angle;

  const fin = new THREE.Mesh(new THREE.BoxGeometry(2.6, 0.28, 1.9), finMat);
  fin.position.x = 1.3;
  pivot.add(fin);
  rocketGroup.add(pivot);
  gridFins.push(pivot);

  const arrow = new THREE.ArrowHelper(
    new THREE.Vector3(0, 1, 0),
    new THREE.Vector3(Math.cos(angle) * (bodyRadius + 2.8), halfH - 2.4, Math.sin(angle) * (bodyRadius + 2.8)),
    1, 0x38bdf8, 2.2, 1.2
  );
  arrow.line.material.transparent = true;
  arrow.cone.material.transparent = true;
  rocketGroup.add(arrow);
  finArrows.push({ arrow, angle });
}

// 4 Unfolding Carbon-Fiber Landing Legs
const legPivots = [];
const legMat = new THREE.MeshStandardMaterial({ color: '#1a202c', metalness: 0.4, roughness: 0.55 });
for (let i = 0; i < 4; i++) {
  const angle = (i * Math.PI) / 2 + Math.PI / 4;
  const pivot = new THREE.Group();
  pivot.position.set(Math.cos(angle) * bodyRadius, -halfH + 4.4, Math.sin(angle) * bodyRadius);
  pivot.rotation.y = -angle;

  const leg = new THREE.Mesh(new THREE.BoxGeometry(0.42, 10.6, 0.9), legMat);
  leg.position.set(0.35, 5.1, 0);
  pivot.add(leg);
  rocketGroup.add(pivot);
  legPivots.push(pivot);
}

// Gimbaled Merlin Engine Nozzle + Amber TVC Thrust Vector Arrow
const nozzlePivot = new THREE.Group();
nozzlePivot.position.set(0, -halfH, 0);
rocketGroup.add(nozzlePivot);

const bell = new THREE.Mesh(
  new THREE.CylinderGeometry(0.55, 1.15, 2.6, 20, 1, true),
  new THREE.MeshStandardMaterial({ color: '#1e2430', metalness: 0.8, roughness: 0.35, side: THREE.DoubleSide })
);
bell.position.y = -1.2;
nozzlePivot.add(bell);

const tvcArrow = new THREE.ArrowHelper(
  new THREE.Vector3(0, 1, 0),
  new THREE.Vector3(0, -1.5, 0),
  1, 0xf59e0b, 3.8, 2.0
);
tvcArrow.line.material.transparent = true;
tvcArrow.cone.material.transparent = true;
nozzlePivot.add(tvcArrow);

// --- Custom GLSL Exhaust Plume with Oscillating Mach Shock Diamonds ---
const plumeUniforms = {
  uTime: { value: 0 },
  uThrottle: { value: 0 },
  uDensity: { value: 1.0 },
};

const plumeGeo = new THREE.ConeGeometry(2.8, 36.0, 28, 24, true);
plumeGeo.translate(0, -18.0, 0);
plumeGeo.rotateX(Math.PI); // apex at bottom, wide mouth near nozzle -> flip so base at nozzle
// Re-orient cleanly so y=0 is at nozzle and y=-36 is tip
const pGeo = new THREE.CylinderGeometry(1.1, 3.2, 36.0, 28, 24, true);
pGeo.translate(0, -18.0, 0);

const plumeMat = new THREE.ShaderMaterial({
  uniforms: plumeUniforms,
  transparent: true,
  depthWrite: false,
  blending: THREE.AdditiveBlending,
  side: THREE.DoubleSide,
  vertexShader: `
    varying vec2 vUv;
    varying vec3 vNormal;
    varying vec3 vViewPos;
    uniform float uTime;
    uniform float uThrottle;
    void main() {
      vUv = uv;
      vec3 p = position;
      float down = 1.0 - uv.y;
      float taper = mix(1.0, 0.22, pow(down, 1.15));
      float flutter = sin(uTime * 48.0 + p.y * 1.1) * 0.08 * down * uThrottle;
      p.xz *= (taper + flutter);
      vec4 mv = modelViewMatrix * vec4(p, 1.0);
      vViewPos = -mv.xyz;
      vNormal = normalize(normalMatrix * normal);
      gl_Position = projectionMatrix * mv;
    }
  `,
  fragmentShader: `
    varying vec2 vUv;
    varying vec3 vNormal;
    varying vec3 vViewPos;
    uniform float uTime;
    uniform float uThrottle;
    uniform float uDensity;
    void main() {
      if (uThrottle < 0.02) discard;
      float down = 1.0 - vUv.y; // 0 at nozzle -> 1 at tip
      float ndotv = abs(dot(normalize(vNormal), normalize(vViewPos)));
      float edgeFade = pow(ndotv, 1.45);
      float axialFade = pow(1.0 - down, 1.35) * smoothstep(0.0, 0.06, down);

      // Mach shock diamonds respond to throttle & atmospheric density
      float diamondFreq = mix(22.0, 38.0, clamp(uDensity, 0.0, 1.2));
      float diamond = pow(max(0.0, cos(down * diamondFreq - uTime * 22.0)), 6.0);
      float core = smoothstep(0.75, 0.0, down) * (0.65 + 1.25 * diamond);

      vec3 whiteHot = vec3(1.0, 0.96, 0.85);
      vec3 amber    = vec3(1.0, 0.48, 0.12);
      vec3 outerRed = vec3(0.85, 0.18, 0.05);

      vec3 col = mix(outerRed, amber, clamp(1.0 - down * 1.2, 0.0, 1.0));
      col = mix(col, whiteHot, clamp(core, 0.0, 1.0));

      float alpha = (axialFade * edgeFade * 0.92 + core * edgeFade * 0.55) * uThrottle;
      gl_FragColor = vec4(col * (1.25 + 0.6 * diamond), alpha);
    }
  `,
});

const plumeMesh = new THREE.Mesh(pGeo, plumeMat);
plumeMesh.position.y = -2.3;
nozzlePivot.add(plumeMesh);

// --- 3D 15-State ES-EKF 3σ Uncertainty Ellipsoid ---
const ellipGeo = new THREE.SphereGeometry(1, 20, 14);
const ellipMat = new THREE.MeshBasicMaterial({
  color: '#38bdf8',
  wireframe: true,
  transparent: true,
  opacity: 0.35,
  depthWrite: false,
});
const ellipsoid = new THREE.Mesh(ellipGeo, ellipMat);
scene.add(ellipsoid);

// --- Ambient Wind Shear Streamlines (Magenta/Violet Flow Ribbons) ---
const windLinesCount = 72;
const windPositions = new Float32Array(windLinesCount * 2 * 3);
const windSeeds = [];
for (let i = 0; i < windLinesCount; i++) {
  windSeeds.push({
    x: (Math.random() - 0.5) * 320,
    y: (Math.random() - 0.5) * 220,
    z: (Math.random() - 0.5) * 320,
    len: 14 + Math.random() * 24,
  });
}
const windGeo = new THREE.BufferGeometry();
windGeo.setAttribute('position', new THREE.BufferAttribute(windPositions, 3));
const windMat = new THREE.LineBasicMaterial({ color: '#c084fc', transparent: true, opacity: 0.32 });
const windLines = new THREE.LineSegments(windGeo, windMat);
scene.add(windLines);

// --- Trajectory Ribbons (Truth cyan vs EKF amber) ---
const maxTrailPts = 360;
const makeTrail = (color, opacity) => {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(maxTrailPts * 3), 3));
  g.setDrawRange(0, 0);
  const l = new THREE.Line(g, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
  scene.add(l);
  return l;
};
const truthLine = makeTrail('#38bdf8', 0.65);
const ekfLine = makeTrail('#f59e0b', 0.55);

// --- Ground-Effect Radial Dust/Smoke Particles ---
const maxDust = 260;
const dustPos = new Float32Array(maxDust * 3);
const dustVel = new Float32Array(maxDust * 3);
const dustLife = new Float32Array(maxDust);
for (let i = 0; i < maxDust; i++) dustLife[i] = -1;
const dustGeo = new THREE.BufferGeometry();
dustGeo.setAttribute('position', new THREE.BufferAttribute(dustPos, 3));
const dustMat = new THREE.PointsMaterial({ color: '#cbd5e1', size: 6.5, transparent: true, opacity: 0.38, depthWrite: false });
const dustPoints = new THREE.Points(dustGeo, dustMat);
scene.add(dustPoints);
let dustCursor = 0;

function spawnDust(originThree, count, radialSpeed) {
  for (let i = 0; i < count; i++) {
    const idx = dustCursor % maxDust;
    dustCursor++;
    const a = Math.random() * Math.PI * 2;
    const sp = radialSpeed * (0.45 + Math.random() * 0.9);
    dustPos[idx * 3] = originThree.x + Math.cos(a) * 2.5;
    dustPos[idx * 3 + 1] = 1.0 + Math.random() * 2.5;
    dustPos[idx * 3 + 2] = originThree.z + Math.sin(a) * 2.5;
    dustVel[idx * 3] = Math.cos(a) * sp;
    dustVel[idx * 3 + 1] = 2.0 + Math.random() * 9.0;
    dustVel[idx * 3 + 2] = Math.sin(a) * sp;
    dustLife[idx] = 1.0;
  }
}

function updateDust(dt) {
  for (let i = 0; i < maxDust; i++) {
    if (dustLife[i] <= 0) {
      dustPos[i * 3 + 1] = -999;
      continue;
    }
    dustLife[i] -= dt * 0.52;
    dustPos[i * 3] += dustVel[i * 3] * dt;
    dustPos[i * 3 + 1] += dustVel[i * 3 + 1] * dt;
    dustPos[i * 3 + 2] += dustVel[i * 3 + 2] * dt;
    dustVel[i * 3] *= 0.96;
    dustVel[i * 3 + 2] *= 0.96;
  }
  dustGeo.attributes.position.needsUpdate = true;
}

// --- Simulation State & Autonomous Loop ---
const sim = new HoverslamSim();
let paused = false;
let camOverride = 0; // 0=Auto Director, 1=Chase, 2=Pad, 3=High Orbit
let touchdownHold = 0;
let accum = 0;
let lastNow = performance.now();
let lastHudTick = 0;
const tmpPos = new THREE.Vector3();
const tmpEkf = new THREE.Vector3();
const camTarget = new THREE.Vector3();
const desiredCamPos = new THREE.Vector3();
const desiredTarget = new THREE.Vector3();

function randomShowcaseScenario() {
  const rr = (a, b) => a + Math.random() * (b - a);
  const wx = (Math.random() < 0.5 ? -1 : 1) * rr(8.0, 14.0);
  const wy = rr(-7.0, 7.0);
  return {
    initPos: { x: rr(-220, 220), y: rr(-180, 180), z: 1650 },
    initVel: { x: rr(-24, 24), y: rr(-20, 20), z: -140 },
    initEulerDeg: { x: rr(-7, 7), y: rr(-9, 9), z: rr(-15, 15) },
    initOmega: { x: rr(-0.03, 0.03), y: rr(-0.03, 0.03), z: 0.01 },
    initFuelMass: 9800,
    wind: { baseX: wx, baseY: wy, gustsEnabled: true, gustAmp: 4.2 },
    sensorNoiseScale: 1.15,
    gpsDropout: true, // Always showcase 600m -> 250m blackout!
    seed: Math.floor(Math.random() * 1e9),
  };
}

function resetShowcase() {
  sim.reset(randomShowcaseScenario(), 'MPC_HOVERSLAM');
  touchdownHold = 0;
  dustLife.fill(-1);
  $('touchdown-toast').classList.remove('show');
}
resetShowcase();

// --- Minimal Keyboard Shortcuts ---
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); paused = !paused; }
  else if (e.key === 'h' || e.key === 'H') { $('hud').classList.toggle('hidden'); }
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

// --- HUD Update (20 Hz live-substituting real equations) ---
function updateHUD() {
  const s = sim.truth;
  const p = sim.params;
  const t = sim.telem;
  const mass = p.dryMass + s.fuelMass;
  const windSpd = Math.hypot(s.wind.x, s.wind.y);

  $('t-time').textContent = `${s.time.toFixed(2)}s`;
  $('t-alt').textContent = `${s.pos.z.toFixed(1)} m`;
  $('t-vz').textContent = `${s.vel.z.toFixed(1)} m/s`;
  $('t-mach').textContent = t.mach.toFixed(2);
  $('t-mass').textContent = `${Math.round(mass).toLocaleString()} kg`;
  $('t-ekf').textContent = `${(sim.ekf.sigmaPos * 3).toFixed(2)} m`;

  const tag = $('phase-tag');
  if (t.gpsBlackout && !s.grounded) {
    tag.textContent = 'GPS BLACKOUT · IMU DEAD-RECKONING';
    tag.className = 'blackout';
  } else if (sim.phase === 'HOVERSLAM' || sim.phase === 'FINAL_TOUCHDOWN') {
    tag.textContent = sim.phase.replace('_', ' ');
    tag.className = 'burn';
  } else if (sim.phase === 'LANDED') {
    tag.textContent = 'TOUCHDOWN CONFIRMED';
    tag.className = 'ok';
  } else if (sim.phase === 'CRASHED') {
    tag.textContent = 'HARD IMPACT';
    tag.className = 'fail';
  } else {
    tag.textContent = sim.phase.replace('_', ' ');
    tag.className = '';
  }

  $('eq-mdot').textContent = `${(-s.mdot).toFixed(1)} kg/s`;
  $('eq-dv').textContent = Math.round(t.dvRemaining).toString();
  $('eq-q').textContent = `${(s.qDyn / 1000).toFixed(2)} kPa`;
  $('eq-fin').textContent = `${(t.finForceMag / 1000).toFixed(1)}`;
  $('eq-wind').textContent = windSpd.toFixed(1);
  $('eq-trp').textContent = `${sim.ekf.posCovTrace.toFixed(3)} m²`;

  const gpsEl = $('gps-state');
  if (t.gpsBlackout) {
    gpsEl.textContent = '[IMU DEAD-RECKONING]';
    gpsEl.className = 'gps-blackout';
  } else {
    gpsEl.textContent = '[GPS LOCK]';
    gpsEl.className = 'gps-lock';
  }

  const ac = t.aCmdWorld;
  $('eq-acmd').textContent = `[${ac.x.toFixed(1)}, ${ac.y.toFixed(1)}, ${ac.z.toFixed(1)}] m/s²`;
}

// --- Main 60 FPS Render Loop ---
function animate(now) {
  requestAnimationFrame(animate);
  const dtReal = Math.min((now - lastNow) / 1000, 0.05);
  lastNow = now;

  // Step 500 Hz physics deterministically
  if (!paused) {
    if (!sim.truth.grounded) {
      accum += dtReal;
      let sub = 0;
      while (accum >= sim.params.dt && sub < 25) {
        sim.step();
        accum -= sim.params.dt;
        sub++;
      }
    } else {
      if (touchdownHold === 0) {
        const toast = $('touchdown-toast');
        $('td-title').textContent = sim.result.success ? 'TOUCHDOWN CONFIRMED' : 'HARD IMPACT';
        $('td-title').className = sim.result.success ? '' : 'fail';
        $('td-stats').textContent =
          `${sim.result.posErr.toFixed(2)} m off center · ${sim.result.vz.toFixed(2)} m/s Vz · ${sim.result.tiltDeg.toFixed(2)}° tilt`;
        toast.classList.add('show');
      }
      touchdownHold += dtReal;
      if (touchdownHold >= 3.5) resetShowcase();
    }
  }

  const s = sim.truth;
  toThree(s.pos, tmpPos);
  toThree(sim.ekf.pos, tmpEkf);

  // Sync booster mesh transform
  rocketGroup.position.copy(tmpPos);
  quatToThree(s.quat, rocketGroup.quaternion);

  // Articulated landing legs (unfold smoothly below 110 m AGL)
  for (let i = 0; i < 4; i++) {
    legPivots[i].rotation.z = -s.legDeploy * 1.98;
  }

  // Articulated grid fins & dynamic cyan aero arrows
  const finScale = Math.min(28, (s.qDyn / 3500) * 14 + 0.01);
  for (let i = 0; i < 4; i++) {
    const defl = (i % 2 === 0 ? s.act.finX : s.act.finY);
    gridFins[i].rotation.x = defl * 1.4;
    const len = Math.max(0.5, finScale * (0.25 + Math.abs(defl) * 3.8));
    finArrows[i].arrow.setLength(len, Math.min(2.6, len * 0.35), Math.min(1.4, len * 0.22));
    const op = s.qDyn > 180 ? Math.min(0.92, s.qDyn / 2400) : 0;
    finArrows[i].arrow.line.material.opacity = op;
    finArrows[i].arrow.cone.material.opacity = op;
    finArrows[i].arrow.setDirection(new THREE.Vector3(0, 1, Math.sin(defl * 1.5)).normalize());
  }

  // Gimbaled Merlin nozzle & amber TVC thrust vector arrow
  nozzlePivot.rotation.set(s.act.gimbalX, 0, s.act.gimbalY);
  const th = s.act.throttle;
  plumeUniforms.uTime.value = now * 0.001;
  plumeUniforms.uThrottle.value = th;
  plumeUniforms.uDensity.value = sim.telem.rho / 1.225;
  plumeMesh.scale.set(0.8 + th * 0.4, 0.45 + th * 0.85, 0.8 + th * 0.4);
  engineGlow.position.copy(tmpPos).add(new THREE.Vector3(0, -halfH - 6, 0));
  engineGlow.intensity = th * 18.0;

  if (th > 0.03) {
    tvcArrow.visible = true;
    tvcArrow.setLength(10 + th * 26, 3.8, 2.0);
    tvcArrow.line.material.opacity = 0.92;
    tvcArrow.cone.material.opacity = 0.92;
  } else {
    tvcArrow.visible = false;
  }

  // 3D 15-State ES-EKF 3σ Uncertainty Ellipsoid (swells amber during GPS blackout!)
  ellipsoid.position.copy(tmpEkf);
  const sx = Math.max(2.6, sim.ekf.sigmaPosX * 3.0);
  const sy = Math.max(2.6, sim.ekf.sigmaPosZ * 3.0);
  const sz = Math.max(2.6, sim.ekf.sigmaPosY * 3.0);
  const visualBoost = sim.telem.gpsBlackout ? 1.85 : 1.0;
  ellipsoid.scale.set(sx * visualBoost, sy * visualBoost, sz * visualBoost);
  ellipMat.color.set(sim.telem.gpsBlackout ? '#f59e0b' : '#38bdf8');
  ellipMat.opacity = sim.telem.gpsBlackout ? 0.58 : 0.28;

  // Ambient wind shear streamlines anchored near rocket
  const wx = s.wind.x * 2.2;
  const wz = -s.wind.y * 2.2;
  const wp = windGeo.attributes.position.array;
  const wLenFactor = Math.max(0.4, Math.hypot(wx, wz) * 0.045);
  for (let i = 0; i < windLinesCount; i++) {
    const sd = windSeeds[i];
    sd.x += wx * dtReal * 2.2;
    sd.z += wz * dtReal * 2.2;
    if (sd.x > 160) sd.x -= 320;
    if (sd.x < -160) sd.x += 320;
    if (sd.z > 160) sd.z -= 320;
    if (sd.z < -160) sd.z += 320;
    const base = i * 6;
    wp[base] = tmpPos.x + sd.x;
    wp[base + 1] = Math.max(4, tmpPos.y + sd.y);
    wp[base + 2] = tmpPos.z + sd.z;
    wp[base + 3] = wp[base] + wx * wLenFactor;
    wp[base + 4] = wp[base + 1];
    wp[base + 5] = wp[base + 2] + wz * wLenFactor;
  }
  windGeo.attributes.position.needsUpdate = true;

  // Update trajectory ribbons
  const syncTrail = (line, pts) => {
    const arr = line.geometry.attributes.position.array;
    const n = Math.min(pts.length, maxTrailPts);
    for (let i = 0; i < n; i++) {
      arr[i * 3] = pts[i].x;
      arr[i * 3 + 1] = pts[i].z;
      arr[i * 3 + 2] = -pts[i].y;
    }
    line.geometry.setDrawRange(0, n);
    line.geometry.attributes.position.needsUpdate = true;
  };
  syncTrail(truthLine, sim.truthTrail);
  syncTrail(ekfLine, sim.ekfTrail);

  // Ground-effect radial dust/smoke below 35m AGL
  if (s.pos.z < 35 && th > 0.08 && !s.grounded) {
    spawnDust(tmpPos, 4, 24 + th * 32);
  }
  if (!paused) updateDust(dtReal);

  // Automated Cinematic Camera Director
  const alt = s.pos.z;
  const activeCam = camOverride !== 0
    ? camOverride
    : (alt > 650 ? 3 : (alt > 120 ? 1 : 2));

  if (activeCam === 3) {
    // Wide high-altitude tracking shot showing full descent arc
    desiredCamPos.set(tmpPos.x + 190, tmpPos.y + 65, tmpPos.z + 240);
    desiredTarget.set(tmpPos.x * 0.72, tmpPos.y * 0.72, tmpPos.z * 0.72);
  } else if (activeCam === 1) {
    // Tight dramatic chase shot during grid-fin guidance & GPS blackout
    desiredCamPos.set(tmpPos.x + 82, tmpPos.y + 22, tmpPos.z + 96);
    desiredTarget.copy(tmpPos);
  } else {
    // Hero low-angle landing pad shot for final 120m hoverslam
    desiredCamPos.set(92, 24, 118);
    desiredTarget.set(tmpPos.x * 0.45, Math.max(18, tmpPos.y * 0.58), tmpPos.z * 0.45);
  }
  camera.position.lerp(desiredCamPos, 0.055);
  camTarget.lerp(desiredTarget, 0.085);

  // Subtle throttle-coupled camera micro-shake
  if (th > 0.15 && !s.grounded) {
    const prox = Math.max(0.15, 1 - alt / 260);
    const amp = th * prox * 0.55;
    camera.position.x += (Math.random() - 0.5) * amp;
    camera.position.y += (Math.random() - 0.5) * amp;
  }
  camera.lookAt(camTarget);

  renderer.render(scene, camera);

  // 20 Hz live equation overlay update
  if (now - lastHudTick >= 50) {
    updateHUD();
    lastHudTick = now;
  }
}

requestAnimationFrame(animate);
