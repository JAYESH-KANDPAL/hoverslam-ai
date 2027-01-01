// ============================================================================
// Hoverslam AI :: Browser 6-DOF Physics + 15-State ES-EKF + MPC Engine
// 1:1 mathematical mirror of the C++20 core headers in /include/hoverslam/.
// Runs deterministically at 500 Hz (dt = 0.002 s) using fixed-timestep math.
// ============================================================================

const K_PI = Math.PI;
const K_G0 = 9.80665;
const DEG2RAD = K_PI / 180.0;
const RAD2DEG = 180.0 / K_PI;

function clamp(x, lo, hi) {
  return x < lo ? lo : x > hi ? hi : x;
}

// --- Vec3 helpers (plain objects for zero-GC-friendly reuse) ---
function v3(x = 0, y = 0, z = 0) { return { x, y, z }; }
function vAdd(a, b) { return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z }; }
function vSub(a, b) { return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z }; }
function vScale(a, s) { return { x: a.x * s, y: a.y * s, z: a.z * s }; }
function vDot(a, b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
function vCross(a, b) {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}
function vNormSq(a) { return a.x * a.x + a.y * a.y + a.z * a.z; }
function vNorm(a) { return Math.sqrt(vNormSq(a)); }
function vNormalize(a) {
  const n = vNorm(a);
  return n > 1e-12 ? { x: a.x / n, y: a.y / n, z: a.z / n } : { x: 0, y: 0, z: 0 };
}

// --- Quaternion helpers (Hamilton, body -> world) ---
function qId() { return { w: 1, x: 0, y: 0, z: 0 }; }
function qConj(q) { return { w: q.w, x: -q.x, y: -q.y, z: -q.z }; }
function qMul(a, b) {
  return {
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}
function qNorm(q) {
  const n = Math.hypot(q.w, q.x, q.y, q.z);
  if (n < 1e-12) return qId();
  const inv = 1 / n;
  const out = { w: q.w * inv, x: q.x * inv, y: q.y * inv, z: q.z * inv };
  if (out.w < 0) { out.w = -out.w; out.x = -out.x; out.y = -out.y; out.z = -out.z; }
  return out;
}
function qRotate(q, v) {
  const qv = { x: q.x, y: q.y, z: q.z };
  const t = vScale(vCross(qv, v), 2.0);
  return vAdd(vAdd(v, vScale(t, q.w)), vCross(qv, t));
}
function qInvRotate(q, v) { return qRotate(qConj(q), v); }
function qDeriv(q, w) {
  return {
    w: 0.5 * (-q.x * w.x - q.y * w.y - q.z * w.z),
    x: 0.5 * ( q.w * w.x + q.y * w.z - q.z * w.y),
    y: 0.5 * ( q.w * w.y - q.x * w.z + q.z * w.x),
    z: 0.5 * ( q.w * w.z + q.x * w.y - q.y * w.x),
  };
}
function qFromRotvec(rv) {
  const th = vNorm(rv);
  if (th < 1e-8) return qNorm({ w: 1, x: 0.5 * rv.x, y: 0.5 * rv.y, z: 0.5 * rv.z });
  const h = 0.5 * th;
  const s = Math.sin(h) / th;
  return qNorm({ w: Math.cos(h), x: rv.x * s, y: rv.y * s, z: rv.z * s });
}
function qFromTwoVec(from, to) {
  const a = vNormalize(from);
  const b = vNormalize(to);
  const d = vDot(a, b);
  if (d > 0.999999) return qId();
  if (d < -0.999999) {
    let axis = vCross({ x: 1, y: 0, z: 0 }, a);
    if (vNormSq(axis) < 1e-6) axis = vCross({ x: 0, y: 1, z: 0 }, a);
    axis = vNormalize(axis);
    return { w: 0, x: axis.x, y: axis.y, z: axis.z };
  }
  const c = vCross(a, b);
  return qNorm({ w: 1 + d, x: c.x, y: c.y, z: c.z });
}
function qErrVec(q, qt) {
  let dq = qMul(qConj(q), qt);
  if (dq.w < 0) { dq.w = -dq.w; dq.x = -dq.x; dq.y = -dq.y; dq.z = -dq.z; }
  const v = { x: dq.x, y: dq.y, z: dq.z };
  const vn = vNorm(v);
  if (vn < 1e-9) return vScale(v, 2);
  const ang = 2 * Math.atan2(vn, dq.w);
  return vScale(v, ang / vn);
}
function qTiltAngle(q) {
  const up = qRotate(q, { x: 0, y: 0, z: 1 });
  return Math.acos(clamp(up.z, -1, 1));
}
function qToMat3(q) {
  const xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
  const xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
  const wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
  return [
    1 - 2 * (yy + zz), 2 * (xy - wz),     2 * (xz + wy),
    2 * (xy + wz),     1 - 2 * (xx + zz), 2 * (yz - wx),
    2 * (xz - wy),     2 * (yz + wx),     1 - 2 * (xx + yy),
  ];
}
function m3v(R, v) {
  return {
    x: R[0] * v.x + R[1] * v.y + R[2] * v.z,
    y: R[3] * v.x + R[4] * v.y + R[5] * v.z,
    z: R[6] * v.x + R[7] * v.y + R[8] * v.z,
  };
}

// --- Generic Float64Array matrix helpers (for 15x15 ES-EKF) ---
function matMul(A, rA, cA, B, cB, out) {
  for (let i = 0; i < rA; i++) {
    const iOff = i * cB;
    for (let j = 0; j < cB; j++) out[iOff + j] = 0;
    const aRow = i * cA;
    for (let k = 0; k < cA; k++) {
      const aik = A[aRow + k];
      if (aik === 0) continue;
      const bRow = k * cB;
      for (let j = 0; j < cB; j++) out[iOff + j] += aik * B[bRow + j];
    }
  }
  return out;
}
function matTranspose(A, r, c, out) {
  for (let i = 0; i < r; i++) {
    for (let j = 0; j < c; j++) out[j * r + i] = A[i * c + j];
  }
  return out;
}
function matInvert(A, n) {
  const a = new Float64Array(A);
  const inv = new Float64Array(n * n);
  for (let i = 0; i < n; i++) inv[i * n + i] = 1;
  for (let i = 0; i < n; i++) {
    let piv = i;
    let mx = Math.abs(a[i * n + i]);
    for (let r = i + 1; r < n; r++) {
      const v = Math.abs(a[r * n + i]);
      if (v > mx) { mx = v; piv = r; }
    }
    if (mx < 1e-12) return null;
    if (piv !== i) {
      for (let c = 0; c < n; c++) {
        let t = a[i * n + c]; a[i * n + c] = a[piv * n + c]; a[piv * n + c] = t;
        t = inv[i * n + c]; inv[i * n + c] = inv[piv * n + c]; inv[piv * n + c] = t;
      }
    }
    const f = 1 / a[i * n + i];
    for (let c = 0; c < n; c++) { a[i * n + c] *= f; inv[i * n + c] *= f; }
    for (let r = 0; r < n; r++) {
      if (r === i) continue;
      const fac = a[r * n + i];
      if (fac === 0) continue;
      for (let c = 0; c < n; c++) {
        a[r * n + c] -= fac * a[i * n + c];
        inv[r * n + c] -= fac * inv[i * n + c];
      }
    }
  }
  return inv;
}

// --- Deterministic PRNG (Mulberry32 + Box-Muller Gaussian) ---
class Rng {
  constructor(seed = 20270101) {
    this.s = (seed >>> 0) || 1;
    this.hasSpare = false;
    this.spare = 0;
  }
  uniform() {
    let t = (this.s += 0x6D2B79F5);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  range(lo, hi) { return lo + (hi - lo) * this.uniform(); }
  normal() {
    if (this.hasSpare) { this.hasSpare = false; return this.spare; }
    let u1 = this.uniform();
    if (u1 < 1e-12) u1 = 1e-12;
    const u2 = this.uniform();
    const mag = Math.sqrt(-2 * Math.log(u1));
    this.spare = mag * Math.sin(2 * K_PI * u2);
    this.hasSpare = true;
    return mag * Math.cos(2 * K_PI * u2);
  }
}

// --- Booster Parameters (mirrors include/hoverslam/rocket_params.hpp) ---
const DEFAULT_PARAMS = {
  dryMass: 25600.0,
  initFuelMass: 12000.0,
  isp: 282.0,
  height: 41.2,
  diameter: 3.66,
  nozzleOffset: 14.0,
  gridFinOffset: 24.0,
  legSpan: 18.0,
  maxThrust: 845000.0,
  minThrottle: 0.40,
  throttleTau: 0.06,
  maxGimbalRad: 10.0 * DEG2RAD,
  gimbalTau: 0.04,
  crossSectionArea: 10.52,
  sideArea: 150.8,
  cdAxial: 0.82,
  cdNormal: 1.15,
  finArea: 1.85,
  finClAlpha: 2.65,
  maxFinRad: 20.0 * DEG2RAD,
  finTau: 0.05,
  rho0: 1.225,
  scaleHeight: 8500.0,
  padRadius: 12.0,
  maxTouchdownVz: 4.2,
  maxTouchdownVh: 3.0,
  maxTouchdownTilt: 7.5 * DEG2RAD,
  dt: 0.002, // 500 Hz
};

function airDensity(p, alt) {
  return p.rho0 * Math.exp(-clamp(alt, 0, 120000) / p.scaleHeight);
}
function inertiaDiag(p, mass) {
  const r = 0.5 * p.diameter;
  const h = p.height;
  return {
    x: (1 / 12) * mass * (3 * r * r + h * h),
    y: (1 / 12) * mass * (3 * r * r + h * h),
    z: 0.5 * mass * r * r,
  };
}
function tsiolkovskyDv(p, fuel) {
  return fuel > 0 ? p.isp * K_G0 * Math.log((p.dryMass + fuel) / p.dryMass) : 0;
}
function computeWind(w, alt, t) {
  const shear = 0.45 + 0.55 * clamp(alt / 600, 0, 1);
  let gx = 0, gy = 0;
  if (w.gustsEnabled) {
    gx = w.gustAmp * (0.62 * Math.sin(0.55 * t + 0.7) + 0.38 * Math.sin(1.37 * t + 2.1));
    gy = w.gustAmp * (0.55 * Math.cos(0.47 * t + 1.3) + 0.45 * Math.sin(1.13 * t + 0.4));
  }
  return { x: (w.baseX + gx) * shear, y: (w.baseY + gy) * shear, z: 0 };
}

// --- 15-State Error-State Extended Kalman Filter ---
class ErrorStateEKF {
  constructor() {
    this.N = 15;
    this.P = new Float64Array(225);
    this.F = new Float64Array(225);
    this.Ft = new Float64Array(225);
    this.FP = new Float64Array(225);
    this.tmp15 = new Float64Array(225);
    this.pos = v3();
    this.vel = v3();
    this.quat = qId();
    this.accelBias = v3();
    this.gyroBias = v3();
    this.lastNis = 0;
    this.lastGainNorm = 0;
    this.sigmaPos = 0;
    this.sigmaVel = 0;
    this.sigmaAttDeg = 0;
    this.gpsActive = false;
  }

  reset(pos, vel, quat) {
    this.pos = { ...pos };
    this.vel = { ...vel };
    this.quat = qNorm(quat);
    this.accelBias = v3();
    this.gyroBias = v3();
    this.P.fill(0);
    for (let i = 0; i < 3; i++) {
      this.P[i * 15 + i] = 4.0;
      this.P[(i + 3) * 15 + (i + 3)] = 0.5;
      this.P[(i + 6) * 15 + (i + 6)] = 0.01;
      this.P[(i + 9) * 15 + (i + 9)] = 0.04;
      this.P[(i + 12) * 15 + (i + 12)] = 1e-4;
    }
    this.lastNis = 0;
    this.lastGainNorm = 0;
    this.updateSigmas();
  }

  symmetrize() {
    const P = this.P;
    for (let r = 0; r < 15; r++) {
      for (let c = r + 1; c < 15; c++) {
        const avg = 0.5 * (P[r * 15 + c] + P[c * 15 + r]);
        P[r * 15 + c] = avg;
        P[c * 15 + r] = avg;
      }
    }
  }

  updateSigmas() {
    const P = this.P;
    this.sigmaPosX = Math.sqrt(Math.max(0, P[0]));
    this.sigmaPosY = Math.sqrt(Math.max(0, P[16]));
    this.sigmaPosZ = Math.sqrt(Math.max(0, P[32]));
    this.posCovTrace = Math.max(0, P[0] + P[16] + P[32]);
    this.sigmaPos = Math.sqrt(this.posCovTrace);
    this.sigmaVel = Math.sqrt(Math.max(0, P[48] + P[64] + P[80]));
    this.sigmaAttDeg = Math.sqrt(Math.max(0, P[96] + P[112] + P[128])) * RAD2DEG;
  }

  trace() {
    let s = 0;
    for (let i = 0; i < 15; i++) s += this.P[i * 15 + i];
    return s;
  }

  predict(imu, dt) {
    const acc = vSub(imu.accel, this.accelBias);
    const gyr = vSub(imu.gyro, this.gyroBias);
    const R = qToMat3(this.quat);
    const aw = vAdd(m3v(R, acc), { x: 0, y: 0, z: -K_G0 });

    this.pos = vAdd(this.pos, vAdd(vScale(this.vel, dt), vScale(aw, 0.5 * dt * dt)));
    this.vel = vAdd(this.vel, vScale(aw, dt));
    this.quat = qNorm(qMul(this.quat, qFromRotvec(vScale(gyr, dt))));

    // Build F = I + Fc * dt
    const F = this.F;
    F.fill(0);
    for (let i = 0; i < 15; i++) F[i * 15 + i] = 1;
    // dp / dv
    F[0 * 15 + 3] = dt; F[1 * 15 + 4] = dt; F[2 * 15 + 5] = dt;
    // dv / dtheta = -R * [acc]_x * dt
    const S = [0, -acc.z, acc.y, acc.z, 0, -acc.x, -acc.y, acc.x, 0];
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        let sum = 0;
        for (let k = 0; k < 3; k++) sum += R[r * 3 + k] * S[k * 3 + c];
        F[(3 + r) * 15 + (6 + c)] = -sum * dt;
        F[(3 + r) * 15 + (9 + c)] = -R[r * 3 + c] * dt;
      }
    }
    // dtheta / dtheta = I - [gyr]_x * dt
    F[6 * 15 + 7] = gyr.z * dt;  F[6 * 15 + 8] = -gyr.y * dt;
    F[7 * 15 + 6] = -gyr.z * dt; F[7 * 15 + 8] = gyr.x * dt;
    F[8 * 15 + 6] = gyr.y * dt;  F[8 * 15 + 7] = -gyr.x * dt;
    // dtheta / dbg = -I * dt
    F[6 * 15 + 12] = -dt; F[7 * 15 + 13] = -dt; F[8 * 15 + 14] = -dt;

    matMul(F, 15, 15, this.P, 15, this.FP);
    matTranspose(F, 15, 15, this.Ft);
    matMul(this.FP, 15, 15, this.Ft, 15, this.P);

    const dt2 = dt * dt;
    const qv = 0.18 * 0.18 * dt2;
    const qa = 0.005 * 0.005 * dt2;
    const qba = 0.003 * 0.003 * dt;
    const qbg = 0.00025 * 0.00025 * dt;
    for (let i = 0; i < 3; i++) {
      this.P[(i + 3) * 15 + (i + 3)] += qv;
      this.P[(i + 6) * 15 + (i + 6)] += qa;
      this.P[(i + 9) * 15 + (i + 9)] += qba;
      this.P[(i + 12) * 15 + (i + 12)] += qbg;
    }
    this.symmetrize();
    this.updateSigmas();
  }

  applyUpdate(H, R, y, m) {
    const N = 15;
    const Ht = new Float64Array(N * m);
    matTranspose(H, m, N, Ht);
    const HP = new Float64Array(m * N);
    matMul(H, m, N, this.P, N, HP);
    const S = new Float64Array(m * m);
    matMul(HP, m, N, Ht, m, S);
    for (let i = 0; i < m * m; i++) S[i] += R[i];
    const Sinv = matInvert(S, m);
    if (!Sinv) return;

    const PHt = new Float64Array(N * m);
    matMul(this.P, N, N, Ht, m, PHt);
    const K = new Float64Array(N * m);
    matMul(PHt, N, m, Sinv, m, K);

    // NIS = y^T * S^-1 * y
    let nis = 0;
    for (let i = 0; i < m; i++) {
      let s = 0;
      for (let j = 0; j < m; j++) s += Sinv[i * m + j] * y[j];
      nis += y[i] * s;
    }
    this.lastNis = nis;
    let kn2 = 0;
    for (let i = 0; i < K.length; i++) kn2 += K[i] * K[i];
    this.lastGainNorm = Math.sqrt(kn2);

    // dx = K * y
    const dx = new Float64Array(N);
    for (let r = 0; r < N; r++) {
      let s = 0;
      for (let c = 0; c < m; c++) s += K[r * m + c] * y[c];
      dx[r] = s;
    }
    this.pos = vAdd(this.pos, { x: dx[0], y: dx[1], z: dx[2] });
    this.vel = vAdd(this.vel, { x: dx[3], y: dx[4], z: dx[5] });
    this.quat = qNorm(qMul(this.quat, qFromRotvec({ x: dx[6], y: dx[7], z: dx[8] })));
    this.accelBias = vAdd(this.accelBias, { x: dx[9], y: dx[10], z: dx[11] });
    this.gyroBias = vAdd(this.gyroBias, { x: dx[12], y: dx[13], z: dx[14] });

    // Joseph-form: P = (I - KH)P(I - KH)^T + KRK^T
    const IKH = new Float64Array(N * N);
    matMul(K, N, m, H, N, IKH);
    for (let i = 0; i < N * N; i++) IKH[i] = -IKH[i];
    for (let i = 0; i < N; i++) IKH[i * N + i] += 1;
    const IKHt = new Float64Array(N * N);
    matTranspose(IKH, N, N, IKHt);
    const t1 = new Float64Array(N * N);
    matMul(IKH, N, N, this.P, N, t1);
    matMul(t1, N, N, IKHt, N, this.P);

    const KR = new Float64Array(N * m);
    matMul(K, N, m, R, m, KR);
    const Kt = new Float64Array(m * N);
    matTranspose(K, N, m, Kt);
    matMul(KR, N, m, Kt, N, this.tmp15);
    for (let i = 0; i < N * N; i++) this.P[i] += this.tmp15[i];
    this.symmetrize();
    this.updateSigmas();
  }

  updateGps(gps) {
    if (!gps.valid) return;
    const H = new Float64Array(6 * 15);
    for (let i = 0; i < 6; i++) H[i * 15 + i] = 1;
    const R = new Float64Array(36);
    const pv = 1.8 * 1.8, vv = 0.4 * 0.4;
    R[0] = pv; R[7] = pv; R[14] = pv * 1.5;
    R[21] = vv; R[28] = vv; R[35] = vv * 1.2;
    const y = [
      gps.pos.x - this.pos.x, gps.pos.y - this.pos.y, gps.pos.z - this.pos.z,
      gps.vel.x - this.vel.x, gps.vel.y - this.vel.y, gps.vel.z - this.vel.z,
    ];
    this.applyUpdate(H, R, y, 6);
  }

  updateAlt(alt) {
    if (!alt.valid) return;
    const H = new Float64Array(15);
    H[2] = 1;
    const R = new Float64Array([0.25]);
    this.applyUpdate(H, R, [alt.altitude - this.pos.z], 1);
  }
}

// --- Unified Simulator ---
class HoverslamSim {
  constructor() {
    this.params = { ...DEFAULT_PARAMS };
    this.ekf = new ErrorStateEKF();
    this.mode = 'MPC_HOVERSLAM';
    this.reset(this.defaultScenario(), 'MPC_HOVERSLAM');
  }

  defaultScenario() {
    return {
      initPos: { x: 195, y: -110, z: 1650 },
      initVel: { x: -24, y: 13, z: -140 },
      initEulerDeg: { x: -6, y: 11, z: 18 },
      initOmega: { x: 0.02, y: -0.03, z: 0.01 },
      initFuelMass: 9800,
      wind: { baseX: 11.2, baseY: -5.4, gustsEnabled: true, gustAmp: 4.5 },
      sensorNoiseScale: 1.15,
      gpsDropout: true,
      seed: 20270101,
    };
  }

  reset(scenario, mode = this.mode) {
    this.scenario = JSON.parse(JSON.stringify(scenario));
    this.mode = mode;
    this.rng = new Rng(scenario.seed);

    const e = scenario.initEulerDeg;
    const qz = qFromRotvec({ x: 0, y: 0, z: e.z * DEG2RAD });
    const qy = qFromRotvec({ x: 0, y: e.y * DEG2RAD, z: 0 });
    const qx = qFromRotvec({ x: e.x * DEG2RAD, y: 0, z: 0 });

    this.truth = {
      pos: { ...scenario.initPos },
      vel: { ...scenario.initVel },
      quat: qNorm(qMul(qMul(qz, qy), qx)),
      omega: { ...scenario.initOmega },
      fuelMass: clamp(scenario.initFuelMass, 0, this.params.initFuelMass),
      act: { thrust: 0, throttle: 0, gimbalX: 0, gimbalY: 0, finX: 0, finY: 0, finRoll: 0 },
      time: 0,
      specificForce: v3(),
      qDyn: 0,
      mdot: 0,
      twr: 0,
      legDeploy: 0,
      wind: computeWind(scenario.wind, scenario.initPos.z, 0),
      grounded: false,
    };

    const s = clamp(scenario.sensorNoiseScale, 0, 5);
    this.sensorScale = s;
    this.accelBias = v3(0.12 * s * this.rng.normal(), 0.12 * s * this.rng.normal(), 0.15 * s * this.rng.normal());
    this.gyroBias = v3(0.006 * s * this.rng.normal(), 0.006 * s * this.rng.normal(), 0.006 * s * this.rng.normal());
    this.tick = 0;

    this.ekf.reset(
      vAdd(this.truth.pos, { x: 1.5, y: -1.2, z: 2.0 }),
      vAdd(this.truth.vel, { x: -0.4, y: 0.3, z: -0.5 }),
      this.truth.quat
    );

    this.burnCommitted = false;
    this.phase = 'AERO_GLIDE';
    this.telem = {
      tGo: 0, zBurn: 0, ignitionMargin: 0, mpcCost: 0,
      cmdThrottle: 0, aeroAuthority: 0, ekfPosErr: 0, ekfVelErr: 0,
      ekfAttErrDeg: 0, gpsBlackout: false, dvRemaining: tsiolkovskyDv(this.params, this.truth.fuelMass),
      zem: v3(), zev: v3(), aCmdWorld: v3(), mach: 0, rho: airDensity(this.params, scenario.initPos.z),
      finForceMag: 0,
    };
    this.lastCmd = { engineOn: false, throttle: 0, gimbalX: 0, gimbalY: 0, finX: 0, finY: 0, finRoll: 0 };
    this.result = { landed: false, success: false, posErr: 0, vz: 0, vh: 0, tiltDeg: 0, fuelRem: 0, ekfErr: 0, duration: 0 };
    this.truthTrail = [{ ...this.truth.pos }];
    this.ekfTrail = [{ ...this.ekf.pos }];
    this.history = [];
  }

  evalForces(pos, vel, quat, omega, fuel, act, t) {
    const p = this.params;
    const mass = p.dryMass + Math.max(0, fuel);
    const wind = computeWind(this.scenario.wind, pos.z, t);
    const vAirW = vSub(vel, wind);
    const vAirB = qInvRotate(quat, vAirW);
    const spdSq = vNormSq(vAirW);
    const spd = Math.sqrt(spdSq);
    const rho = airDensity(p, pos.z);
    const qDyn = 0.5 * rho * spdSq;

    let thrustB = v3();
    let tauTvc = v3();
    if (act.thrust > 0 && fuel > 0) {
      const gx = act.gimbalX, gy = act.gimbalY;
      const dir = { x: Math.sin(gy) * Math.cos(gx), y: -Math.sin(gx), z: Math.cos(gx) * Math.cos(gy) };
      thrustB = vScale(dir, act.thrust);
      tauTvc = vCross({ x: 0, y: 0, z: -p.nozzleOffset }, thrustB);
    }

    let aeroB = v3();
    let tauAero = v3();
    if (spd > 0.1) {
      const vx = vAirB.x, vy = vAirB.y, vz = vAirB.z;
      aeroB = {
        x: -0.5 * rho * p.sideArea * p.cdNormal * Math.abs(vx) * vx,
        y: -0.5 * rho * p.sideArea * p.cdNormal * Math.abs(vy) * vy,
        z: -0.5 * rho * p.crossSectionArea * p.cdAxial * Math.abs(vz) * vz,
      };
      tauAero = vAdd(tauAero, vCross({ x: 0, y: 0, z: 3.2 }, aeroB));

      const qEff = Math.min(qDyn, 95000);
      const gain = 4.0 * qEff * p.finArea * p.finClAlpha;
      const flowDir = vz <= 0 ? 1 : -1;
      const finForce = {
        x: flowDir * gain * clamp(act.finY, -p.maxFinRad, p.maxFinRad),
        y: -flowDir * gain * clamp(act.finX, -p.maxFinRad, p.maxFinRad),
        z: 0,
      };
      aeroB = vAdd(aeroB, finForce);
      tauAero = vAdd(tauAero, vCross({ x: 0, y: 0, z: p.gridFinOffset }, finForce));
      tauAero.z += 2.2 * qEff * p.finArea * p.diameter * clamp(act.finRoll, -p.maxFinRad, p.maxFinRad);
    }

    const damp = 12000 + 18 * qDyn;
    const tauDamp = { x: -damp * omega.x, y: -damp * omega.y, z: -0.35 * damp * omega.z };
    const nonGravB = vAdd(thrustB, aeroB);
    const forceWorld = vAdd(qRotate(quat, nonGravB), { x: 0, y: 0, z: -mass * K_G0 });
    return {
      forceWorld,
      torqueBody: vAdd(vAdd(tauTvc, tauAero), tauDamp),
      specificForce: vScale(nonGravB, 1 / mass),
      qDyn,
      wind,
    };
  }

  computeControl() {
    const p = this.params;
    const pos = this.ekf.pos;
    const vel = this.ekf.vel;
    const quat = this.ekf.quat;
    const omega = this.truth.omega;
    const fuel = this.truth.fuelMass;
    const qDyn = this.truth.qDyn;
    const mass = p.dryMass + Math.max(0, fuel);
    const z = Math.max(0, pos.z);
    const vz = vel.z;
    const cmd = { engineOn: false, throttle: 0, gimbalX: 0, gimbalY: 0, finX: 0, finY: 0, finRoll: 0 };

    if (this.mode === 'OPEN_LOOP') {
      this.phase = 'AERO_GLIDE';
      this.telem.cmdThrottle = 0;
      this.telem.mpcCost = 0;
      return cmd;
    }

    const aMaxUp = (0.91 * p.maxThrust) / mass - K_G0;
    const downSpd = Math.max(0, -vz);
    const zBurn = aMaxUp > 0.5 ? (downSpd * downSpd) / (2 * aMaxUp) + 18.0 : 0;
    this.telem.zBurn = zBurn;
    this.telem.ignitionMargin = z - zBurn;

    if (!this.burnCommitted && fuel > 50) {
      if ((z <= zBurn && vz < -8) || (z < 120 && vz < -2)) this.burnCommitted = true;
    }

    const tGo = this.burnCommitted
      ? clamp(downSpd / Math.max(aMaxUp, 2), 0.35, 30)
      : clamp((vz + Math.sqrt(Math.max(0, vz * vz + 2 * K_G0 * z))) / K_G0, 0.5, 45);
    this.telem.tGo = tGo;

    this.phase = !this.burnCommitted
      ? (z < zBurn + 180 ? 'IGNITION_WAIT' : 'AERO_GLIDE')
      : (z < 28 ? 'FINAL_TOUCHDOWN' : 'HOVERSLAM');

    let desiredUp = { x: 0, y: 0, z: 1 };
    let desiredThrottle = 0;
    let mpcCost = 0;

    if (this.mode === 'PD_BASELINE') {
      const ax = clamp(-0.18 * pos.x - 0.55 * vel.x, -6.5, 6.5);
      const ay = clamp(-0.18 * pos.y - 0.55 * vel.y, -6.5, 6.5);
      const az = this.burnCommitted ? clamp(K_G0 - 0.35 * z + 1.15 * (-1.5 - vz), 0, p.maxThrust / mass) : 0;
      const aCmd = { x: ax, y: ay, z: az };
      if (this.burnCommitted && fuel > 0) {
        cmd.engineOn = true;
        desiredThrottle = clamp((vNorm(aCmd) * mass) / p.maxThrust, p.minThrottle, 1);
        desiredUp = vNorm(aCmd) > 0.5 ? vNormalize(aCmd) : { x: 0, y: 0, z: 1 };
      }
    } else {
      if (!this.burnCommitted) {
        const lx = clamp(-0.08 * pos.x - 0.19 * vel.x, -0.32, 0.32);
        const ly = clamp(-0.08 * pos.y - 0.19 * vel.y, -0.32, 0.32);
        desiredUp = vNormalize({ x: lx, y: ly, z: 1 });
        this.telem.zem = { x: -(pos.x + vel.x * tGo), y: -(pos.y + vel.y * tGo), z: -(pos.z + vel.z * tGo) };
        this.telem.zev = { x: -vel.x, y: -vel.y, z: -vel.z };
        this.telem.aCmdWorld = { x: lx * K_G0, y: ly * K_G0, z: 0 };
      } else {
        const targetVz = z < 12 ? -1.4 : -0.8;
        const zem = { x: -(pos.x + vel.x * tGo), y: -(pos.y + vel.y * tGo), z: -(pos.z + vel.z * tGo) };
        const zev = { x: -vel.x, y: -vel.y, z: targetVz - vel.z };
        this.telem.zem = zem;
        this.telem.zev = zev;
        let ax = (6 * zem.x) / (tGo * tGo) - (2 * zev.x) / tGo;
        let ay = (6 * zem.y) / (tGo * tGo) - (2 * zev.y) / tGo;

        const maxTilt = (z < 20 ? 5 : 26) * DEG2RAD;
        const maxLat = Math.tan(maxTilt) * (K_G0 + 6);
        const latMag = Math.hypot(ax, ay);
        if (latMag > maxLat) { const s = maxLat / latMag; ax *= s; ay *= s; }

        const tVz = z > 10 ? -Math.sqrt(Math.max(0, 2 * 0.86 * aMaxUp * (z - 2.5))) : -1.35;
        let az = K_G0 + clamp(2.1 * (tVz - vz) + (0.6 * zem.z) / (tGo * tGo), -K_G0 * 0.35, aMaxUp + K_G0);
        if (z < 12) {
          ax = clamp(-0.9 * pos.x - 2.1 * vel.x, -2.8, 2.8);
          ay = clamp(-0.9 * pos.y - 2.1 * vel.y, -2.8, 2.8);
          az = K_G0 + 2.6 * (-1.35 - vz);
        }

        let aThrust = { x: ax, y: ay, z: Math.max(0.5, az) };

        // 10-step discrete receding-horizon quadratic cost
        let pk = { ...pos }, vk = { ...vel };
        const dtH = clamp(tGo / 10, 0.08, 1.2);
        for (let k = 0; k < 10; k++) {
          const an = { x: aThrust.x, y: aThrust.y, z: aThrust.z - K_G0 };
          pk = vAdd(pk, vAdd(vScale(vk, dtH), vScale(an, 0.5 * dtH * dtH)));
          vk = vAdd(vk, vScale(an, dtH));
          mpcCost += 0.15 * vNormSq(pk) + 0.45 * vNormSq(vk) + 0.002 * vNormSq(aThrust);
        }

        const maxA = p.maxThrust / mass;
        const minA = (p.maxThrust * p.minThrottle) / mass;
        const mag = vNorm(aThrust);
        if (mag > maxA) aThrust = vScale(aThrust, maxA / mag);
        else if (mag < minA && z > 2) aThrust = vScale(vNormalize(aThrust), minA);

        desiredUp = vNormalize(aThrust);
        desiredThrottle = clamp((vNorm(aThrust) * mass) / p.maxThrust, p.minThrottle, 1);
        cmd.engineOn = fuel > 0 && z > 0.25;
        this.telem.aCmdWorld = { ...aThrust };
        if (Math.hypot(pos.x, pos.y) > 120 && z < 80) {
          desiredUp = vNormalize({ x: 0.35 * desiredUp.x, y: 0.35 * desiredUp.y, z: desiredUp.z });
        }
      }
    }

    const qt = qFromTwoVec({ x: 0, y: 0, z: 1 }, desiredUp);
    const attErr = qErrVec(quat, qt);
    const tauCmd = vSub(vScale(attErr, 3.8), vScale(omega, 2.4));
    const aeroAuth = clamp((qDyn - 250) / 3800, 0, 1);
    this.telem.aeroAuthority = aeroAuth;

    cmd.gimbalX = clamp(tauCmd.x * 0.14, -p.maxGimbalRad, p.maxGimbalRad);
    cmd.gimbalY = clamp(-tauCmd.y * 0.14, -p.maxGimbalRad, p.maxGimbalRad);
    cmd.finX = clamp(tauCmd.x * 0.35 * (0.25 + 0.75 * aeroAuth), -p.maxFinRad, p.maxFinRad);
    cmd.finY = clamp(tauCmd.y * 0.35 * (0.25 + 0.75 * aeroAuth), -p.maxFinRad, p.maxFinRad);
    cmd.finRoll = clamp(-omega.z * 0.8, -p.maxFinRad, p.maxFinRad);
    cmd.throttle = desiredThrottle;
    this.telem.cmdThrottle = cmd.engineOn ? desiredThrottle : 0;
    this.telem.mpcCost = mpcCost;
    return cmd;
  }

  step() {
    if (this.truth.grounded) return;
    const p = this.params;
    const dt = p.dt;
    const s = this.truth;

    this.lastCmd = this.computeControl();
    const cmd = this.lastCmd;

    // Actuator first-order lag
    const targetTh = cmd.engineOn && s.fuelMass > 0 ? clamp(cmd.throttle, p.minThrottle, 1) : 0;
    const aTh = 1 - Math.exp(-dt / p.throttleTau);
    const aGm = 1 - Math.exp(-dt / p.gimbalTau);
    const aFn = 1 - Math.exp(-dt / p.finTau);
    s.act.throttle += aTh * (targetTh - s.act.throttle);
    if (!cmd.engineOn && s.act.throttle < 0.015) s.act.throttle = 0;
    s.act.thrust = s.fuelMass > 0 ? s.act.throttle * p.maxThrust : 0;
    s.act.gimbalX += aGm * (clamp(cmd.gimbalX, -p.maxGimbalRad, p.maxGimbalRad) - s.act.gimbalX);
    s.act.gimbalY += aGm * (clamp(cmd.gimbalY, -p.maxGimbalRad, p.maxGimbalRad) - s.act.gimbalY);
    s.act.finX += aFn * (clamp(cmd.finX, -p.maxFinRad, p.maxFinRad) - s.act.finX);
    s.act.finY += aFn * (clamp(cmd.finY, -p.maxFinRad, p.maxFinRad) - s.act.finY);
    s.act.finRoll += aFn * (clamp(cmd.finRoll, -p.maxFinRad, p.maxFinRad) - s.act.finRoll);

    // RK4 6-DOF integration
    const deriv = (pos, vel, q, w, fuel, t) => {
      const m = p.dryMass + Math.max(0, fuel);
      const I = inertiaDiag(p, m);
      const ft = this.evalForces(pos, vel, q, w, fuel, s.act, t);
      const Iw = { x: I.x * w.x, y: I.y * w.y, z: I.z * w.z };
      const wxIw = vCross(w, Iw);
      return {
        dp: vel,
        dv: vScale(ft.forceWorld, 1 / m),
        dq: qDeriv(q, w),
        dw: { x: (ft.torqueBody.x - wxIw.x) / I.x, y: (ft.torqueBody.y - wxIw.y) / I.y, z: (ft.torqueBody.z - wxIw.z) / I.z },
        dm: fuel > 0 ? -s.act.thrust / (p.isp * K_G0) : 0,
      };
    };
    const addQ = (q, dq, h) => qNorm({ w: q.w + dq.w * h, x: q.x + dq.x * h, y: q.y + dq.y * h, z: q.z + dq.z * h });

    const t0 = s.time;
    const k1 = deriv(s.pos, s.vel, s.quat, s.omega, s.fuelMass, t0);
    const k2 = deriv(vAdd(s.pos, vScale(k1.dp, 0.5 * dt)), vAdd(s.vel, vScale(k1.dv, 0.5 * dt)), addQ(s.quat, k1.dq, 0.5 * dt), vAdd(s.omega, vScale(k1.dw, 0.5 * dt)), Math.max(0, s.fuelMass + k1.dm * 0.5 * dt), t0 + 0.5 * dt);
    const k3 = deriv(vAdd(s.pos, vScale(k2.dp, 0.5 * dt)), vAdd(s.vel, vScale(k2.dv, 0.5 * dt)), addQ(s.quat, k2.dq, 0.5 * dt), vAdd(s.omega, vScale(k2.dw, 0.5 * dt)), Math.max(0, s.fuelMass + k2.dm * 0.5 * dt), t0 + 0.5 * dt);
    const k4 = deriv(vAdd(s.pos, vScale(k3.dp, dt)), vAdd(s.vel, vScale(k3.dv, dt)), addQ(s.quat, k3.dq, dt), vAdd(s.omega, vScale(k3.dw, dt)), Math.max(0, s.fuelMass + k3.dm * dt), t0 + dt);

    const h6 = dt / 6;
    s.pos = { x: s.pos.x + (k1.dp.x + 2 * k2.dp.x + 2 * k3.dp.x + k4.dp.x) * h6, y: s.pos.y + (k1.dp.y + 2 * k2.dp.y + 2 * k3.dp.y + k4.dp.y) * h6, z: s.pos.z + (k1.dp.z + 2 * k2.dp.z + 2 * k3.dp.z + k4.dp.z) * h6 };
    s.vel = { x: s.vel.x + (k1.dv.x + 2 * k2.dv.x + 2 * k3.dv.x + k4.dv.x) * h6, y: s.vel.y + (k1.dv.y + 2 * k2.dv.y + 2 * k3.dv.y + k4.dv.y) * h6, z: s.vel.z + (k1.dv.z + 2 * k2.dv.z + 2 * k3.dv.z + k4.dv.z) * h6 };
    s.quat = qNorm({ w: s.quat.w + (k1.dq.w + 2 * k2.dq.w + 2 * k3.dq.w + k4.dq.w) * h6, x: s.quat.x + (k1.dq.x + 2 * k2.dq.x + 2 * k3.dq.x + k4.dq.x) * h6, y: s.quat.y + (k1.dq.y + 2 * k2.dq.y + 2 * k3.dq.y + k4.dq.y) * h6, z: s.quat.z + (k1.dq.z + 2 * k2.dq.z + 2 * k3.dq.z + k4.dq.z) * h6 });
    s.omega = { x: s.omega.x + (k1.dw.x + 2 * k2.dw.x + 2 * k3.dw.x + k4.dw.x) * h6, y: s.omega.y + (k1.dw.y + 2 * k2.dw.y + 2 * k3.dw.y + k4.dw.y) * h6, z: s.omega.z + (k1.dw.z + 2 * k2.dw.z + 2 * k3.dw.z + k4.dw.z) * h6 };
    s.fuelMass = Math.max(0, s.fuelMass + (k1.dm + 2 * k2.dm + 2 * k3.dm + k4.dm) * h6);
    s.time += dt;

    const ft = this.evalForces(s.pos, s.vel, s.quat, s.omega, s.fuelMass, s.act, s.time);
    const totalMass = p.dryMass + s.fuelMass;
    s.specificForce = ft.specificForce;
    s.qDyn = ft.qDyn;
    s.mdot = s.fuelMass > 0 ? s.act.thrust / (p.isp * K_G0) : 0;
    s.twr = s.act.thrust / (totalMass * K_G0);
    s.wind = ft.wind;
    if (s.pos.z < 110) s.legDeploy = clamp(s.legDeploy + dt * 0.55, 0, 1);

    // Sensor fusion (500 Hz IMU, 10 Hz GPS, 50 Hz radar altimeter)
    const ns = this.sensorScale;
    const sdt = Math.sqrt(dt);
    this.accelBias.x += 0.003 * ns * sdt * this.rng.normal();
    this.accelBias.y += 0.003 * ns * sdt * this.rng.normal();
    this.accelBias.z += 0.003 * ns * sdt * this.rng.normal();
    this.gyroBias.x += 0.00025 * ns * sdt * this.rng.normal();
    this.gyroBias.y += 0.00025 * ns * sdt * this.rng.normal();
    this.gyroBias.z += 0.00025 * ns * sdt * this.rng.normal();

    const imu = {
      accel: vAdd(vAdd(s.specificForce, this.accelBias), { x: 0.18 * ns * this.rng.normal(), y: 0.18 * ns * this.rng.normal(), z: 0.18 * ns * this.rng.normal() }),
      gyro: vAdd(vAdd(s.omega, this.gyroBias), { x: 0.0045 * ns * this.rng.normal(), y: 0.0045 * ns * this.rng.normal(), z: 0.0045 * ns * this.rng.normal() }),
    };
    this.ekf.predict(imu, dt);

    const blackout = this.scenario.gpsDropout && s.pos.z >= 250 && s.pos.z <= 600;
    this.telem.gpsBlackout = blackout;
    this.telem.rho = airDensity(p, s.pos.z);
    this.telem.mach = vNorm(s.vel) / 340.29;
    this.telem.finForceMag = 4.0 * Math.min(s.qDyn, 95000) * p.finArea * p.finClAlpha * Math.hypot(s.act.finX, s.act.finY);
    if (this.tick % 50 === 0 && !blackout) {
      this.ekf.updateGps({
        valid: true,
        pos: vAdd(s.pos, { x: 1.65 * ns * this.rng.normal(), y: 1.65 * ns * this.rng.normal(), z: 2.05 * ns * this.rng.normal() }),
        vel: vAdd(s.vel, { x: 0.35 * ns * this.rng.normal(), y: 0.35 * ns * this.rng.normal(), z: 0.39 * ns * this.rng.normal() }),
      });
    }
    if (this.tick % 10 === 0 && s.pos.z < 2500) {
      this.ekf.updateAlt({ valid: true, altitude: Math.max(0, s.pos.z + 0.45 * ns * this.rng.normal()) });
    }
    this.tick++;

    this.telem.ekfPosErr = vNorm(vSub(this.ekf.pos, s.pos));
    this.telem.ekfVelErr = vNorm(vSub(this.ekf.vel, s.vel));
    this.telem.ekfAttErrDeg = vNorm(qErrVec(this.ekf.quat, s.quat)) * RAD2DEG;
    this.telem.dvRemaining = tsiolkovskyDv(p, s.fuelMass);

    // Record trails / sparklines at ~20 Hz
    if (this.tick % 25 === 0) {
      this.truthTrail.push({ ...s.pos });
      this.ekfTrail.push({ ...this.ekf.pos });
      if (this.truthTrail.length > 360) { this.truthTrail.shift(); this.ekfTrail.shift(); }
      this.history.push({
        t: s.time, alt: s.pos.z, vz: s.vel.z, th: s.act.throttle * 100, ekfErr: this.telem.ekfPosErr,
      });
      if (this.history.length > 180) this.history.shift();
    }

    // Ground contact check
    if (s.pos.z <= 0) {
      s.pos.z = 0;
      s.grounded = true;
      const rXy = Math.hypot(s.pos.x, s.pos.y);
      const vh = Math.hypot(s.vel.x, s.vel.y);
      const vzAbs = Math.abs(s.vel.z);
      const tiltRad = qTiltAngle(s.quat);
      const ok = rXy <= p.padRadius * 1.5 && vzAbs <= p.maxTouchdownVz && vh <= p.maxTouchdownVh && tiltRad <= p.maxTouchdownTilt;
      this.phase = ok ? 'LANDED' : 'CRASHED';
      this.result = {
        landed: true, success: ok, posErr: rXy, vz: vzAbs, vh,
        tiltDeg: tiltRad * RAD2DEG, fuelRem: s.fuelMass,
        ekfErr: this.telem.ekfPosErr, duration: s.time,
      };
    }
  }
}

window.HoverslamSim = HoverslamSim;
window.K_G0 = K_G0;
window.RAD2DEG = RAD2DEG;
window.qRotate = qRotate;
window.qTiltAngle = qTiltAngle;
