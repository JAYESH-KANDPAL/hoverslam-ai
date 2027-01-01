// ============================================================================
// Hoverslam AI :: UI Controller, Live Equations, Sparklines & Monte Carlo
// ============================================================================

const sim = new HoverslamSim();
const renderer = new HoverslamRenderer(document.getElementById('scene'));

let running = true;
let simSpeed = 1.0;
let lastFrame = performance.now();
let accum = 0;
let lastRateTick = performance.now();
let stepsThisSec = 0;
let liveHz = 500;

const $ = (id) => document.getElementById(id);

// --- Tabs ---
document.querySelectorAll('.tab').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.tab').forEach((b) => b.classList.remove('active'));
    document.querySelectorAll('.tab-body').forEach((p) => p.classList.remove('active'));
    btn.classList.add('active');
    $('tab-' + btn.dataset.tab).classList.add('active');
  });
});

// --- Playback buttons ---
$('btn-play').addEventListener('click', () => {
  running = !running;
  $('btn-play').textContent = running ? 'Pause' : 'Play';
});
$('btn-step').addEventListener('click', () => {
  running = false;
  $('btn-play').textContent = 'Play';
  for (let i = 0; i < 10; i++) sim.step();
  updateTelemetry();
});
$('btn-reset').addEventListener('click', () => relaunchCurrent());
$('btn-verdict-retry').addEventListener('click', () => relaunchCurrent());
$('btn-random').addEventListener('click', () => {
  const r = (a, b) => a + Math.random() * (b - a);
  const sc = readScenarioFromUI();
  sc.seed = Math.floor(Math.random() * 1e8);
  sc.initPos = { x: Math.round(r(-240, 240)), y: Math.round(r(-220, 220)), z: Math.round(r(1400, 1850)) };
  sc.initVel = { x: Math.round(r(-32, 32)), y: Math.round(r(-30, 30)), z: Math.round(r(-155, -122)) };
  sc.wind.baseX = Math.round(r(-14, 14) * 10) / 10;
  sc.wind.baseY = Math.round(r(-12, 12) * 10) / 10;
  renderer.particles = [];
  sim.reset(sc, $('ctrl-mode').value);
  running = true;
  $('btn-play').textContent = 'Pause';
  $('verdict').classList.remove('show', 'fail');
});

document.querySelectorAll('[data-speed]').forEach((b) => {
  b.addEventListener('click', () => {
    simSpeed = parseFloat(b.dataset.speed);
    document.querySelectorAll('[data-speed]').forEach((x) => x.classList.remove('active'));
    b.classList.add('active');
  });
});

document.querySelectorAll('[data-cam]').forEach((b) => {
  b.addEventListener('click', () => {
    renderer.setCameraMode(b.dataset.cam);
    document.querySelectorAll('[data-cam]').forEach((x) => x.classList.remove('active'));
    b.classList.add('active');
  });
});

// --- Scenario Controls ---
function bindSlider(id, outId, fmt = (v) => v) {
  const el = $(id), out = $(outId);
  const sync = () => { out.textContent = fmt(parseFloat(el.value)); };
  el.addEventListener('input', sync);
  sync();
}
bindSlider('ctrl-alt', 'val-alt', (v) => `${v} m`);
bindSlider('ctrl-offset', 'val-offset', (v) => `${v} m`);
bindSlider('ctrl-wind-x', 'val-wind-x', (v) => `${v.toFixed(1)} m/s`);
bindSlider('ctrl-wind-y', 'val-wind-y', (v) => `${v.toFixed(1)} m/s`);
bindSlider('ctrl-noise', 'val-noise', (v) => `${v.toFixed(1)}x`);

function readScenarioFromUI() {
  const off = parseFloat($('ctrl-offset').value);
  return {
    initPos: { x: off, y: -Math.round(off * 0.5), z: parseFloat($('ctrl-alt').value) },
    initVel: { x: -off * 0.13, y: off * 0.065, z: -138 },
    initEulerDeg: { x: -6, y: 11, z: 18 },
    initOmega: { x: 0.02, y: -0.03, z: 0.01 },
    initFuelMass: 9800,
    wind: {
      baseX: parseFloat($('ctrl-wind-x').value),
      baseY: parseFloat($('ctrl-wind-y').value),
      gustsEnabled: $('ctrl-gusts').checked,
      gustAmp: 6.5,
    },
    sensorNoiseScale: parseFloat($('ctrl-noise').value),
    gpsDropout: $('ctrl-dropout').checked,
    seed: 20270101,
  };
}

function relaunchCurrent() {
  renderer.particles = [];
  sim.reset(readScenarioFromUI(), $('ctrl-mode').value);
  running = true;
  $('btn-play').textContent = 'Pause';
  $('verdict').classList.remove('show', 'fail');
}

$('btn-apply').addEventListener('click', relaunchCurrent);
$('ctrl-mode').addEventListener('change', relaunchCurrent);

// --- Sparkline drawing ---
function drawSpark(canvasId, values, color, minV, maxV) {
  const c = $(canvasId);
  if (!c || values.length < 2) return;
  const ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  ctx.clearRect(0, 0, w, h);

  let lo = minV !== undefined ? minV : Math.min(...values);
  let hi = maxV !== undefined ? maxV : Math.max(...values);
  if (hi - lo < 1e-4) { hi = lo + 1; }

  ctx.strokeStyle = 'rgba(255,255,255,0.06)';
  ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(0, h * 0.5); ctx.lineTo(w, h * 0.5); ctx.stroke();

  ctx.strokeStyle = color;
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  for (let i = 0; i < values.length; i++) {
    const x = (i / (values.length - 1)) * w;
    const y = h - ((values[i] - lo) / (hi - lo)) * (h - 6) - 3;
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

// --- Live Telemetry & Equation Panel Update ---
function updateTelemetry() {
  const s = sim.truth;
  const p = sim.params;
  const t = sim.telem;
  const range = Math.hypot(s.pos.x, s.pos.y);
  const vh = Math.hypot(s.vel.x, s.vel.y);
  const tiltDeg = qTiltAngle(s.quat) * RAD2DEG;
  const totalMass = p.dryMass + s.fuelMass;
  const aNet = Math.max(0.5, (0.91 * p.maxThrust) / totalMass - K_G0);

  // HUD
  $('hud-time').textContent = `${s.time.toFixed(2)}s`;
  $('hud-hz').textContent = `${liveHz} Hz`;
  const pill = $('hud-phase');
  pill.textContent = sim.phase;
  pill.className = 'phase-pill';
  if (sim.phase === 'HOVERSLAM' || sim.phase === 'FINAL_TOUCHDOWN') pill.classList.add('burn');
  if (sim.phase === 'LANDED') pill.classList.add('ok');
  if (sim.phase === 'CRASHED') pill.classList.add('fail');

  const gpsBadge = $('hud-gps');
  if (t.gpsBlackout) {
    gpsBadge.innerHTML = '<span>GPS:</span>BLACKOUT (IMU+RADAR)';
    gpsBadge.classList.add('warn');
  } else {
    gpsBadge.innerHTML = '<span>GPS:</span>LOCK (10 Hz)';
    gpsBadge.classList.remove('warn');
  }

  // Metric Grid
  $('m-alt').textContent = `${s.pos.z.toFixed(1)} m`;
  $('m-range').textContent = `${range.toFixed(1)} m`;
  $('m-vz').textContent = `${s.vel.z.toFixed(1)} m/s`;
  $('m-vh').textContent = `${vh.toFixed(1)} m/s`;
  $('m-fuel').textContent = `${s.fuelMass.toFixed(0)} kg`;
  $('m-th').textContent = `${(s.act.throttle * 100).toFixed(1)} %`;
  $('m-twr').textContent = s.twr.toFixed(2);
  $('m-tilt').textContent = `${tiltDeg.toFixed(1)}°`;
  $('m-gimbal').textContent = `${(Math.hypot(s.act.gimbalX, s.act.gimbalY) * RAD2DEG).toFixed(1)}°`;
  $('m-fin').textContent = `${(Math.hypot(s.act.finX, s.act.finY) * RAD2DEG).toFixed(1)}°`;
  $('m-ekf').textContent = `${t.ekfPosErr.toFixed(2)} m`;
  $('m-tgo').textContent = `${t.tGo.toFixed(2)} s`;

  // Live Substituted Equations
  $('eq-tsiolkovsky').innerHTML =
    `ṁ = -${(s.act.thrust / 1000).toFixed(0)} kN / (${p.isp} × 9.81) = <span class="eq-val amber">${(-s.mdot).toFixed(1)} kg/s</span>` +
    `<br>Δv<sub>rem</sub> = I<sub>sp</sub>g₀ ln(${totalMass.toFixed(0)}/${p.dryMass}) = <span class="eq-val hi">${t.dvRemaining.toFixed(0)} m/s</span>`;

  const marginCls = t.ignitionMargin > 100 ? 'eq-val hi' : t.ignitionMargin > 0 ? 'eq-val amber' : 'eq-val green';
  $('eq-burn').innerHTML =
    `z<sub>burn</sub> = (${Math.abs(s.vel.z).toFixed(1)}²) / (2×${aNet.toFixed(1)}) + 18 = <span class="eq-val amber">${t.zBurn.toFixed(1)} m</span>` +
    `<br>Margin (z − z<sub>burn</sub>) = <span class="${marginCls}">${t.ignitionMargin.toFixed(1)} m</span>`;

  const finPct = Math.round(t.aeroAuthority * 100);
  $('eq-aero').innerHTML =
    `q<sub>dyn</sub> = ½ρv² = <span class="eq-val hi">${s.qDyn.toFixed(0)} Pa</span> | Wind: (${s.wind.x.toFixed(1)}, ${s.wind.y.toFixed(1)}) m/s` +
    `<br>Control Split: <span class="eq-val">${finPct}% Grid Fins</span> / <span class="eq-val amber">${100 - finPct}% TVC</span>`;

  $('eq-ekf').innerHTML =
    `NIS = yᵀS⁻¹y = <span class="eq-val hi">${sim.ekf.lastNis.toFixed(2)}</span> | ‖K‖<sub>F</sub> = <span class="eq-val">${sim.ekf.lastGainNorm.toFixed(2)}</span>` +
    `<br>tr(P) = <span class="eq-val">${sim.ekf.trace().toFixed(2)}</span> | 1σ<sub>p</sub> = ${sim.ekf.sigmaPos.toFixed(2)} m | 1σ<sub>v</sub> = ${sim.ekf.sigmaVel.toFixed(2)} m/s`;

  const q = s.quat;
  $('eq-quat').innerHTML =
    `q = [${q.w.toFixed(3)}, ${q.x.toFixed(3)}, ${q.y.toFixed(3)}, ${q.z.toFixed(3)}]` +
    `<br>J<sub>MPC</sub> = <span class="eq-val amber">${t.mpcCost.toFixed(0)}</span> | ω = (${s.omega.x.toFixed(2)}, ${s.omega.y.toFixed(2)}, ${s.omega.z.toFixed(2)}) r/s`;

  // Sparklines
  if (sim.history.length > 1) {
    drawSpark('sp-alt', sim.history.map((d) => d.alt), '#38bdf8', 0);
    drawSpark('sp-vz', sim.history.map((d) => d.vz), '#f59e0b');
    drawSpark('sp-th', sim.history.map((d) => d.th), '#22c55e', 0, 100);
    drawSpark('sp-ekf', sim.history.map((d) => d.ekfErr), '#a78bfa', 0);
    $('sp-alt-val').textContent = `${s.pos.z.toFixed(0)}m`;
    $('sp-vz-val').textContent = `${s.vel.z.toFixed(0)}m/s`;
    $('sp-th-val').textContent = `${(s.act.throttle * 100).toFixed(0)}%`;
    $('sp-ekf-val').textContent = `${t.ekfPosErr.toFixed(1)}m`;
  }

  // Landing verdict popup
  if (sim.result.landed && !$('verdict').classList.contains('show')) {
    const v = $('verdict');
    v.classList.add('show');
    if (!sim.result.success) v.classList.add('fail');
    $('verdict-title').textContent = sim.result.success ? 'TOUCHDOWN CONFIRMED' : 'HARD IMPACT / MISS';
    $('verdict-title').style.color = sim.result.success ? '#4ade80' : '#f87171';
    $('v-pos').textContent = `${sim.result.posErr.toFixed(2)} m`;
    $('v-vz').textContent = `${sim.result.vz.toFixed(2)} m/s`;
    $('v-tilt').textContent = `${sim.result.tiltDeg.toFixed(2)}°`;
    $('v-fuel').textContent = `${sim.result.fuelRem.toFixed(0)} kg`;
    $('v-ekf').textContent = `${sim.result.ekfErr.toFixed(2)} m`;
    $('v-time').textContent = `${sim.result.duration.toFixed(1)} s`;
  }
}

// --- 25-Flight Monte Carlo Dispersion Suite ---
$('btn-mc').addEventListener('click', () => {
  const btn = $('btn-mc');
  btn.disabled = true;
  btn.textContent = 'Running 25 flights...';

  setTimeout(() => {
    const mcSim = new HoverslamSim();
    const mode = $('ctrl-mode').value;
    const runs = [];
    let okCount = 0, sumPos = 0, sumVz = 0, sumEkf = 0, totalSteps = 0;
    const t0 = performance.now();

    for (let i = 0; i < 25; i++) {
      const seed = 9100 + i;
      const rr = (a, b) => a + Math.random() * (b - a);
      const sc = {
        initPos: { x: rr(-220, 220), y: rr(-220, 220), z: rr(1450, 1850) },
        initVel: { x: rr(-30, 30), y: rr(-30, 30), z: rr(-152, -124) },
        initEulerDeg: { x: rr(-8, 8), y: rr(-8, 8), z: rr(-15, 15) },
        initOmega: { x: rr(-0.04, 0.04), y: rr(-0.04, 0.04), z: 0 },
        initFuelMass: 9800,
        wind: { baseX: rr(-11, 11), baseY: rr(-11, 11), gustsEnabled: true, gustAmp: 6.0 },
        sensorNoiseScale: parseFloat($('ctrl-noise').value),
        gpsDropout: $('ctrl-dropout').checked,
        seed,
      };
      mcSim.reset(sc, mode);
      let s = 0;
      while (!mcSim.truth.grounded && s < 25000) {
        mcSim.step();
        s++;
      }
      totalSteps += s;
      if (mcSim.result.success) okCount++;
      sumPos += mcSim.result.posErr;
      sumVz += mcSim.result.vz;
      sumEkf += mcSim.result.ekfErr;
      runs.push({ x: mcSim.truth.pos.x, y: mcSim.truth.pos.y, ok: mcSim.result.success, err: mcSim.result.posErr });
    }

    const elapsed = (performance.now() - t0) / 1000;
    const hz = Math.round(totalSteps / Math.max(elapsed, 0.001));
    $('mc-rate').textContent = `${okCount}/25 (${Math.round((okCount / 25) * 100)}%)`;
    $('mc-err').textContent = `${(sumPos / 25).toFixed(2)} m`;
    $('mc-vz').textContent = `${(sumVz / 25).toFixed(2)} m/s`;
    $('mc-hz').textContent = `${hz.toLocaleString()} Hz`;

    drawMonteCarlo(runs);
    btn.disabled = false;
    btn.textContent = 'Run 25-Flight Dispersion';
  }, 20);
});

function drawMonteCarlo(runs) {
  const c = $('mc-canvas');
  const ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  const cx = w / 2, cy = h / 2;
  const maxR = 28; // m radius plotted
  const scale = (Math.min(w, h) * 0.42) / maxR;

  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = '#04070e';
  ctx.fillRect(0, 0, w, h);

  // Rings
  [25, 18, 12, 6].forEach((r, idx) => {
    ctx.strokeStyle = r === 12 ? 'rgba(245,158,11,0.75)' : r === 18 ? 'rgba(34,197,94,0.45)' : 'rgba(148,163,184,0.18)';
    ctx.lineWidth = r === 12 ? 1.8 : 1;
    ctx.beginPath(); ctx.arc(cx, cy, r * scale, 0, Math.PI * 2); ctx.stroke();
    ctx.fillStyle = 'rgba(148,163,184,0.6)';
    ctx.font = '9px monospace';
    ctx.fillText(`${r}m`, cx + r * scale - 14, cy - 3);
  });
  ctx.strokeStyle = 'rgba(255,255,255,0.08)';
  ctx.beginPath(); ctx.moveTo(0, cy); ctx.lineTo(w, cy); ctx.moveTo(cx, 0); ctx.lineTo(cx, h); ctx.stroke();

  // Touchdown points
  for (const r of runs) {
    const px = clamp(cx + r.x * scale, 6, w - 6);
    const py = clamp(cy - r.y * scale, 6, h - 6);
    ctx.fillStyle = r.ok ? 'rgba(34,197,94,0.9)' : 'rgba(239,68,68,0.9)';
    ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = '#04070e'; ctx.lineWidth = 1; ctx.stroke();
  }
}

// --- Main Loop (fixed 500 Hz physics accumulator) ---
function frame(now) {
  const realDt = Math.min((now - lastFrame) / 1000, 0.05);
  lastFrame = now;

  if (running && !sim.truth.grounded) {
    accum += realDt * simSpeed;
    const maxSub = 25;
    let count = 0;
    while (accum >= sim.params.dt && count < maxSub) {
      sim.step();
      accum -= sim.params.dt;
      stepsThisSec++;
      count++;
    }
  }
  if (now - lastRateTick >= 1000) {
    liveHz = Math.max(0, Math.round(stepsThisSec / ((now - lastRateTick) / 1000)));
    stepsThisSec = 0;
    lastRateTick = now;
  }

  renderer.render(sim, realDt * simSpeed);
  updateTelemetry();
  requestAnimationFrame(frame);
}

// Initial draw
drawMonteCarlo([]);
requestAnimationFrame(frame);
