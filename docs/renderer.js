// ============================================================================
// Hoverslam AI :: Interactive 3D Perspective Canvas Renderer (Zero dependencies)
// Renders: Falcon-class booster, 4 articulated grid fins, unfolding landing
// legs, gimbaled engine bell, Mach-diamond exhaust plume, RCS nitrogen puffs,
// truth vs 15-state EKF trajectory ribbons, landing pad & wind arrow.
// ============================================================================

class HoverslamRenderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.camMode = 'chase'; // chase | pad | top | free
    this.yaw = -0.68;
    this.pitch = 0.28;
    this.dist = 145;
    this.target = { x: 0, y: 0, z: 25 };
    this.dragging = false;
    this.lastX = 0;
    this.lastY = 0;
    this.particles = [];
    this.stars = [];
    for (let i = 0; i < 140; i++) {
      this.stars.push({
        x: Math.random(), y: Math.random() * 0.72,
        r: Math.random() < 0.85 ? 1 : 1.6, a: 0.25 + Math.random() * 0.65,
      });
    }
    this.bindInput();
  }

  bindInput() {
    this.canvas.addEventListener('pointerdown', (e) => {
      this.dragging = true;
      this.lastX = e.clientX;
      this.lastY = e.clientY;
      this.canvas.setPointerCapture(e.pointerId);
    });
    this.canvas.addEventListener('pointermove', (e) => {
      if (!this.dragging) return;
      const dx = e.clientX - this.lastX;
      const dy = e.clientY - this.lastY;
      this.lastX = e.clientX;
      this.lastY = e.clientY;
      this.yaw -= dx * 0.007;
      this.pitch = Math.max(-0.08, Math.min(1.48, this.pitch + dy * 0.006));
      if (this.camMode === 'top') this.camMode = 'chase';
    });
    this.canvas.addEventListener('pointerup', () => { this.dragging = false; });
    this.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      this.dist = Math.max(42, Math.min(950, this.dist * (e.deltaY > 0 ? 1.1 : 0.91)));
    }, { passive: false });
  }

  setCameraMode(mode) {
    this.camMode = mode;
    if (mode === 'chase') { this.pitch = 0.22; this.dist = 135; }
    if (mode === 'pad')   { this.pitch = 0.14; this.dist = 165; }
    if (mode === 'top')   { this.pitch = 1.44; this.dist = 520; }
    if (mode === 'free')  { this.pitch = 0.36; this.dist = 280; }
  }

  resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = this.canvas.clientWidth;
    const h = this.canvas.clientHeight;
    if (this.canvas.width !== Math.round(w * dpr) || this.canvas.height !== Math.round(h * dpr)) {
      this.canvas.width = Math.round(w * dpr);
      this.canvas.height = Math.round(h * dpr);
      this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    this.w = w;
    this.h = h;
  }

  // Camera basis (world Z is Up)
  buildCamera(sim) {
    const p = sim.truth.pos;
    if (this.camMode === 'chase') {
      const want = { x: p.x * 0.92, y: p.y * 0.92, z: Math.max(22, p.z + 10) };
      this.target.x += (want.x - this.target.x) * 0.12;
      this.target.y += (want.y - this.target.y) * 0.12;
      this.target.z += (want.z - this.target.z) * 0.12;
    } else if (this.camMode === 'pad') {
      this.target.x += (0 - this.target.x) * 0.15;
      this.target.y += (0 - this.target.y) * 0.15;
      this.target.z += (Math.max(18, p.z * 0.38) - this.target.z) * 0.15;
    } else if (this.camMode === 'top') {
      this.target.x += (p.x * 0.4 - this.target.x) * 0.1;
      this.target.y += (p.y * 0.4 - this.target.y) * 0.1;
      this.target.z += (0 - this.target.z) * 0.1;
    }

    const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
    const cy = Math.cos(this.yaw), sy = Math.sin(this.yaw);
    const camPos = {
      x: this.target.x + this.dist * cp * cy,
      y: this.target.y + this.dist * cp * sy,
      z: Math.max(4.0, this.target.z + this.dist * sp),
    };
    const fwd = normalize3({
      x: this.target.x - camPos.x,
      y: this.target.y - camPos.y,
      z: this.target.z - camPos.z,
    });
    const worldUp = { x: 0, y: 0, z: 1 };
    let right = cross3(fwd, worldUp);
    if (len3(right) < 1e-4) right = { x: 1, y: 0, z: 0 };
    right = normalize3(right);
    const up = cross3(right, fwd);
    const focal = Math.min(this.w, this.h) * 0.92;
    return { pos: camPos, fwd, right, up, focal };
  }

  project(cam, pt) {
    const dx = pt.x - cam.pos.x;
    const dy = pt.y - cam.pos.y;
    const dz = pt.z - cam.pos.z;
    const zc = dx * cam.fwd.x + dy * cam.fwd.y + dz * cam.fwd.z;
    if (zc <= 1.0) return null;
    const xc = dx * cam.right.x + dy * cam.right.y + dz * cam.right.z;
    const yc = dx * cam.up.x + dy * cam.up.y + dz * cam.up.z;
    const s = cam.focal / zc;
    return { x: this.w * 0.5 + xc * s, y: this.h * 0.5 - yc * s, s, zc };
  }

  spawnParticles(sim, dt) {
    const s = sim.truth;
    const q = s.quat;
    // Exhaust smoke & embers
    if (s.act.throttle > 0.05 && !s.grounded) {
      const nozzle = add3(s.pos, qRotate(q, { x: 0, y: 0, z: -20.6 }));
      const exhaustDir = qRotate(q, {
        x: -Math.sin(s.act.gimbalY),
        y: Math.sin(s.act.gimbalX),
        z: -Math.cos(s.act.gimbalX) * Math.cos(s.act.gimbalY),
      });
      const count = s.pos.z < 90 ? 5 : 2;
      for (let i = 0; i < count; i++) {
        const sp = (40 + 75 * s.act.throttle) * (0.7 + Math.random() * 0.5);
        this.particles.push({
          x: nozzle.x + (Math.random() - 0.5) * 1.6,
          y: nozzle.y + (Math.random() - 0.5) * 1.6,
          z: nozzle.z,
          vx: exhaustDir.x * sp + (Math.random() - 0.5) * 18,
          vy: exhaustDir.y * sp + (Math.random() - 0.5) * 18,
          vz: exhaustDir.z * sp + (Math.random() - 0.5) * 10,
          life: 0,
          maxLife: s.pos.z < 90 ? 0.9 + Math.random() * 0.6 : 0.45 + Math.random() * 0.3,
          size: s.pos.z < 90 ? 3.2 : 2.1,
          kind: Math.random() < 0.38 ? 'fire' : 'smoke',
        });
      }
    }
    // Touchdown dust ring
    if (s.grounded && sim.result.landed && this.particles.length < 180 && s.time < sim.result.duration + 0.05) {
      for (let i = 0; i < 4; i++) {
        const a = Math.random() * Math.PI * 2;
        const sp = 14 + Math.random() * 24;
        this.particles.push({
          x: s.pos.x, y: s.pos.y, z: 1.5,
          vx: Math.cos(a) * sp, vy: Math.sin(a) * sp, vz: 3 + Math.random() * 8,
          life: 0, maxLife: 1.2 + Math.random() * 0.8, size: 5.5, kind: 'dust',
        });
      }
    }
    // Update
    for (let i = this.particles.length - 1; i >= 0; i--) {
      const pt = this.particles[i];
      pt.life += dt;
      if (pt.life >= pt.maxLife) { this.particles.splice(i, 1); continue; }
      pt.x += pt.vx * dt;
      pt.y += pt.vy * dt;
      pt.z += pt.vz * dt;
      if (pt.z < 0.6) {
        pt.z = 0.6;
        pt.vz *= -0.15;
        pt.vx *= 1.12;
        pt.vy *= 1.12;
      }
      pt.vx *= 0.96; pt.vy *= 0.96;
    }
    if (this.particles.length > 320) this.particles.splice(0, this.particles.length - 320);
  }

  render(sim, frameDt) {
    this.resize();
    const ctx = this.ctx;
    const w = this.w, h = this.h;
    const alt = sim.truth.pos.z;
    const cam = this.buildCamera(sim);

    // 1. Dynamic atmospheric sky gradient (deep space -> dusk blue horizon)
    const spaceMix = Math.max(0, Math.min(1, alt / 1600));
    const sky = ctx.createLinearGradient(0, 0, 0, h);
    sky.addColorStop(0, spaceMix > 0.5 ? '#03060e' : '#061024');
    sky.addColorStop(0.55, `rgb(${Math.round(9 + (1 - spaceMix) * 14)}, ${Math.round(16 + (1 - spaceMix) * 26)}, ${Math.round(32 + (1 - spaceMix) * 44)})`);
    sky.addColorStop(1, '#111b2e');
    ctx.fillStyle = sky;
    ctx.fillRect(0, 0, w, h);

    // Stars
    for (const st of this.stars) {
      ctx.fillStyle = `rgba(220, 235, 255, ${st.a * (0.35 + 0.65 * spaceMix)})`;
      ctx.fillRect(st.x * w, st.y * h, st.r, st.r);
    }

    // 2. Ground grid & landing pad (world z = 0)
    ctx.lineWidth = 1;
    const gridSpan = 280, step = 40;
    for (let g = -gridSpan; g <= gridSpan; g += step) {
      this.drawLine3D(ctx, cam, { x: g, y: -gridSpan, z: 0 }, { x: g, y: gridSpan, z: 0 }, 'rgba(56,189,248,0.09)', 1);
      this.drawLine3D(ctx, cam, { x: -gridSpan, y: g, z: 0 }, { x: gridSpan, y: g, z: 0 }, 'rgba(56,189,248,0.09)', 1);
    }

    // Droneship / landing pad concentric rings
    this.drawRing3D(ctx, cam, 36, 0.08, 'rgba(148,163,184,0.32)', 1.5);
    this.drawRing3D(ctx, cam, 18, 0.12, 'rgba(56,189,248,0.55)', 2.0);
    this.drawRing3D(ctx, cam, 12, 0.15, 'rgba(245,158,11,0.85)', 2.2);
    this.drawRing3D(ctx, cam, 4.5, 0.18, 'rgba(255,255,255,0.75)', 1.5);
    // Crosshair 'X' on pad
    this.drawLine3D(ctx, cam, { x: -12, y: 0, z: 0.2 }, { x: 12, y: 0, z: 0.2 }, 'rgba(245,158,11,0.55)', 1.5);
    this.drawLine3D(ctx, cam, { x: 0, y: -12, z: 0.2 }, { x: 0, y: 12, z: 0.2 }, 'rgba(245,158,11,0.55)', 1.5);

    // Wind indicator vector above pad
    const wd = sim.truth.wind;
    const wLen = Math.hypot(wd.x, wd.y);
    if (wLen > 0.5) {
      const tip = { x: wd.x * 2.2, y: wd.y * 2.2, z: 2.5 };
      this.drawLine3D(ctx, cam, { x: 0, y: 0, z: 2.5 }, tip, 'rgba(56,189,248,0.85)', 2.5);
    }

    // 3. Trajectory ribbons (Truth vs 15-state EKF estimate)
    this.drawTrail(ctx, cam, sim.truthTrail, 'rgba(56,189,248,0.85)', 2.0, false);
    this.drawTrail(ctx, cam, sim.ekfTrail, 'rgba(245,158,11,0.85)', 1.5, true);

    // Ground shadow under booster
    const sh = this.project(cam, { x: sim.truth.pos.x, y: sim.truth.pos.y, z: 0.2 });
    if (sh) {
      const sr = Math.max(4, Math.min(28, 12 * sh.s * (1 - Math.min(alt / 500, 0.7))));
      ctx.fillStyle = 'rgba(0,0,0,0.42)';
      ctx.beginPath();
      ctx.ellipse(sh.x, sh.y, sr, sr * 0.55, 0, 0, Math.PI * 2);
      ctx.fill();
    }

    // Vertical drop-line to ground
    if (alt > 4 && alt < 600) {
      ctx.setLineDash([4, 5]);
      this.drawLine3D(ctx, cam, { x: sim.truth.pos.x, y: sim.truth.pos.y, z: 0 }, sim.truth.pos, 'rgba(148,163,184,0.28)', 1);
      ctx.setLineDash([]);
    }

    // 4. Particles (behind/around booster)
    this.spawnParticles(sim, Math.min(frameDt, 0.05));
    for (const pt of this.particles) {
      const pr = this.project(cam, pt);
      if (!pr) continue;
      const frac = pt.life / pt.maxLife;
      const rad = Math.max(1.5, pt.size * pr.s * (1 + frac * 2.4));
      if (pt.kind === 'fire') {
        ctx.fillStyle = `rgba(255, ${Math.round(200 - 140 * frac)}, ${Math.round(90 - 80 * frac)}, ${(1 - frac) * 0.75})`;
      } else if (pt.kind === 'dust') {
        ctx.fillStyle = `rgba(186, 198, 214, ${(1 - frac) * 0.32})`;
      } else {
        ctx.fillStyle = `rgba(215, 224, 238, ${(1 - frac) * 0.28})`;
      }
      ctx.beginPath();
      ctx.arc(pr.x, pr.y, rad, 0, Math.PI * 2);
      ctx.fill();
    }

    // 5. Render the 6-DOF Rocket Booster
    this.drawBooster(ctx, cam, sim);
  }

  drawBooster(ctx, cam, sim) {
    const s = sim.truth;
    const p = sim.params;
    const q = s.quat;
    const halfH = p.height * 0.5;
    const toW = (local) => add3(s.pos, qRotate(q, local));

    const bot = toW({ x: 0, y: 0, z: -halfH + 1.4 });
    const mid = toW({ x: 0, y: 0, z: halfH * 0.35 });
    const top = toW({ x: 0, y: 0, z: halfH });
    const pBot = this.project(cam, bot);
    const pMid = this.project(cam, mid);
    const pTop = this.project(cam, top);
    if (!pBot || !pTop) return;

    // 5a. Exhaust Plume (Mach diamonds + glowing outer cone)
    if (s.act.throttle > 0.04) {
      const th = s.act.throttle;
      const nozzlePt = toW({ x: 0, y: 0, z: -halfH });
      const flameDirB = {
        x: -Math.sin(s.act.gimbalY),
        y: Math.sin(s.act.gimbalX),
        z: -Math.cos(s.act.gimbalX) * Math.cos(s.act.gimbalY),
      };
      const tipOuter = toW({
        x: flameDirB.x * (18 + 34 * th + Math.random() * 5),
        y: flameDirB.y * (18 + 34 * th + Math.random() * 5),
        z: -halfH + flameDirB.z * (18 + 34 * th + Math.random() * 5),
      });
      const tipCore = toW({
        x: flameDirB.x * (11 + 19 * th),
        y: flameDirB.y * (11 + 19 * th),
        z: -halfH + flameDirB.z * (11 + 19 * th),
      });
      const pNoz = this.project(cam, nozzlePt);
      const pOut = this.project(cam, tipOuter);
      const pCore = this.project(cam, tipCore);
      if (pNoz && pOut && pCore) {
        const bw = Math.max(3, 2.2 * pNoz.s * (0.8 + 0.5 * th));
        const dx = pOut.x - pNoz.x, dy = pOut.y - pNoz.y;
        const l = Math.hypot(dx, dy) || 1;
        const nx = -dy / l, ny = dx / l;

        // Outer amber plume
        const grad = ctx.createLinearGradient(pNoz.x, pNoz.y, pOut.x, pOut.y);
        grad.addColorStop(0, 'rgba(255,248,210,0.95)');
        grad.addColorStop(0.35, 'rgba(251,146,60,0.82)');
        grad.addColorStop(1, 'rgba(239,68,68,0)');
        ctx.fillStyle = grad;
        ctx.beginPath();
        ctx.moveTo(pNoz.x + nx * bw, pNoz.y + ny * bw);
        ctx.lineTo(pOut.x, pOut.y);
        ctx.lineTo(pNoz.x - nx * bw, pNoz.y - ny * bw);
        ctx.closePath();
        ctx.fill();

        // Inner white-hot core
        ctx.fillStyle = 'rgba(255,255,255,0.92)';
        ctx.beginPath();
        ctx.moveTo(pNoz.x + nx * bw * 0.45, pNoz.y + ny * bw * 0.45);
        ctx.lineTo(pCore.x, pCore.y);
        ctx.lineTo(pNoz.x - nx * bw * 0.45, pNoz.y - ny * bw * 0.45);
        ctx.closePath();
        ctx.fill();
      }
    }

    // 5b. Four unfolding carbon-fiber landing legs
    const legAng = s.legDeploy * (1.88); // 0 = folded up along fuselage, 1 = deployed down
    for (let i = 0; i < 4; i++) {
      const a = (i * Math.PI) / 2 + Math.PI / 4;
      const ca = Math.cos(a), sa = Math.sin(a);
      const hinge = toW({ x: ca * 1.9, y: sa * 1.9, z: -halfH + 4.8 });
      const reach = 1.9 + Math.sin(legAng) * 7.8;
      const footZ = -halfH + 4.8 + Math.cos(legAng) * 10.2;
      const foot = toW({ x: ca * reach, y: sa * reach, z: footZ });
      const strut = toW({ x: ca * 1.9, y: sa * 1.9, z: -halfH + 11.5 });
      this.drawLine3D(ctx, cam, hinge, foot, '#1f2937', Math.max(2, 1.1 * pBot.s));
      this.drawLine3D(ctx, cam, hinge, foot, '#64748b', Math.max(1, 0.45 * pBot.s));
      if (s.legDeploy > 0.15) {
        this.drawLine3D(ctx, cam, strut, foot, '#475569', Math.max(1, 0.35 * pBot.s));
      }
    }

    // 5c. Fuselage cylinder (white top + scorched soot lower section + black interstage)
    const bodyWidth = Math.max(4.5, p.diameter * pBot.s * 1.05);
    ctx.lineCap = 'butt';
    // Lower soot-stained booster section
    ctx.strokeStyle = '#cbd5e1';
    ctx.lineWidth = bodyWidth;
    ctx.beginPath();
    ctx.moveTo(pBot.x, pBot.y);
    ctx.lineTo(pTop.x, pTop.y);
    ctx.stroke();

    // Subtle specular highlight strip
    const bdx = pTop.x - pBot.x, bdy = pTop.y - pBot.y;
    const bl = Math.hypot(bdx, bdy) || 1;
    const bnx = -bdy / bl, bny = bdx / bl;
    ctx.strokeStyle = 'rgba(255,255,255,0.55)';
    ctx.lineWidth = Math.max(1.2, bodyWidth * 0.25);
    ctx.beginPath();
    ctx.moveTo(pBot.x + bnx * bodyWidth * 0.18, pBot.y + bny * bodyWidth * 0.18);
    ctx.lineTo(pTop.x + bnx * bodyWidth * 0.18, pTop.y + bny * bodyWidth * 0.18);
    ctx.stroke();

    // Black carbon interstage band at top
    if (pMid) {
      ctx.strokeStyle = '#111827';
      ctx.lineWidth = bodyWidth * 1.02;
      ctx.beginPath();
      ctx.moveTo(pMid.x, pMid.y);
      ctx.lineTo(pTop.x, pTop.y);
      ctx.stroke();
    }

    // 5d. Four articulated titanium grid fins at interstage
    for (let i = 0; i < 4; i++) {
      const a = (i * Math.PI) / 2;
      const ca = Math.cos(a), sa = Math.sin(a);
      const base = toW({ x: ca * 2.0, y: sa * 2.0, z: halfH - 2.6 });
      const defl = (i % 2 === 0 ? s.act.finX : s.act.finY) * 2.2;
      const tip = toW({ x: ca * 5.2 - sa * defl, y: sa * 5.2 + ca * defl, z: halfH - 2.6 + defl * 0.4 });
      this.drawLine3D(ctx, cam, base, tip, '#38bdf8', Math.max(2, 0.9 * pTop.s));
    }

    // 5e. RCS cold-gas nitrogen puffs when correcting attitude rate
    if (Math.hypot(s.omega.x, s.omega.y) > 0.08 && !s.grounded) {
      const puffBase = toW({ x: 2.0, y: 0, z: halfH - 1.2 });
      const puffTip = toW({ x: 7.5 + Math.random() * 4, y: 0, z: halfH - 1.2 });
      this.drawLine3D(ctx, cam, puffBase, puffTip, 'rgba(226,232,240,0.42)', Math.max(1.5, 0.7 * pTop.s));
    }
  }

  drawTrail(ctx, cam, pts, color, lw, dashed) {
    if (pts.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    if (dashed) ctx.setLineDash([5, 5]);
    ctx.beginPath();
    let started = false;
    for (let i = 0; i < pts.length; i++) {
      const pr = this.project(cam, pts[i]);
      if (!pr) { started = false; continue; }
      if (!started) { ctx.moveTo(pr.x, pr.y); started = true; }
      else ctx.lineTo(pr.x, pr.y);
    }
    ctx.stroke();
    if (dashed) ctx.setLineDash([]);
  }

  drawLine3D(ctx, cam, a, b, color, lw) {
    const pa = this.project(cam, a);
    const pb = this.project(cam, b);
    if (!pa || !pb) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.beginPath();
    ctx.moveTo(pa.x, pa.y);
    ctx.lineTo(pb.x, pb.y);
    ctx.stroke();
  }

  drawRing3D(ctx, cam, radius, z, color, lw) {
    const segs = 40;
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.beginPath();
    let started = false;
    for (let i = 0; i <= segs; i++) {
      const a = (i / segs) * Math.PI * 2;
      const pr = this.project(cam, { x: Math.cos(a) * radius, y: Math.sin(a) * radius, z });
      if (!pr) { started = false; continue; }
      if (!started) { ctx.moveTo(pr.x, pr.y); started = true; }
      else ctx.lineTo(pr.x, pr.y);
    }
    ctx.stroke();
  }
}

function add3(a, b) { return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z }; }
function cross3(a, b) { return { x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x }; }
function len3(a) { return Math.hypot(a.x, a.y, a.z); }
function normalize3(a) { const l = len3(a) || 1; return { x: a.x / l, y: a.y / l, z: a.z / l }; }

window.HoverslamRenderer = HoverslamRenderer;
