// Tennis-ball flight model: gravity + quadratic drag (RK4) + ground bounce, return solve and serve synthesis.
// One-ball port of Tennislab tennislab_mj/.../crl_g1_tenniscond_fmp_v3/modules/flight_model.py (the training
// code); function names and formulas follow that file. Vectors are plain [x, y, z] arrays.

export function flightParams(p) {
  return {
    gravity: 9.81,
    dragK: p.drag_k,
    eZ: p.bounce_e_z,
    eXY: p.bounce_e_xy,
    radius: p.ball_radius,
    groundZ: 0.0,
    minBounceSpeed: 0.4,
    maxBounces: 2,
    get contactZ() { return this.groundZ + this.radius; },
  };
}

const norm = (v) => Math.hypot(v[0], v[1], v[2]);

function accel(v, fp) {
  const k = fp.dragK > 0 ? fp.dragK * norm(v) : 0;
  return [-k * v[0], -k * v[1], -fp.gravity - k * v[2]];
}

export function flightStep(p, v, h, fp) {
  const k1v = accel(v, fp);
  const k2p = [v[0] + 0.5 * h * k1v[0], v[1] + 0.5 * h * k1v[1], v[2] + 0.5 * h * k1v[2]];
  const k2v = accel(k2p, fp);
  const k3p = [v[0] + 0.5 * h * k2v[0], v[1] + 0.5 * h * k2v[1], v[2] + 0.5 * h * k2v[2]];
  const k3v = accel(k3p, fp);
  const k4p = [v[0] + h * k3v[0], v[1] + h * k3v[1], v[2] + h * k3v[2]];
  const k4v = accel(k4p, fp);
  const p2 = [0, 1, 2].map((i) => p[i] + (h / 6) * (v[i] + 2 * k2p[i] + 2 * k3p[i] + k4p[i]));
  const v2 = [0, 1, 2].map((i) => v[i] + (h / 6) * (k1v[i] + 2 * k2v[i] + 2 * k3v[i] + k4v[i]));
  return [p2, v2];
}

// One step with bounce handling: returns [p, v, bounces].
export function propagate(p, v, bounces, h, fp) {
  const [pn, vn] = flightStep(p, v, h, fp);
  const cz = fp.contactZ;
  const crossed = p[2] > cz && pn[2] <= cz && vn[2] < 0 && bounces < fp.maxBounces;
  if (!crossed) return [pn, vn, bounces];
  const frac = Math.min(Math.max((p[2] - cz) / Math.max(p[2] - pn[2], 1e-9), 0), 1);
  const pc = [0, 1, 2].map((i) => p[i] + (pn[i] - p[i]) * frac);
  const vc = [0, 1, 2].map((i) => v[i] + (vn[i] - v[i]) * frac);
  if (Math.abs(vc[2]) < fp.minBounceSpeed) return [[pc[0], pc[1], cz], [0, 0, 0], fp.maxBounces];
  const vb = [fp.eXY * vc[0], fp.eXY * vc[1], -fp.eZ * vc[2]];
  const tau = (1 - frac) * h;
  const pr = [pc[0] + vb[0] * tau, pc[1] + vb[1] * tau,
    Math.max(cz + vb[2] * tau - 0.5 * fp.gravity * tau * tau, cz)];
  const vr = [vb[0], vb[1], vb[2] - fp.gravity * tau];
  return [pr, vr, bounces + 1];
}

// Uniform-grid prediction t = i·h, i = 0..numSteps: {pos, vel, bounces} arrays.
export function rollout(p0, v0, numSteps, h, fp) {
  let p = p0.slice(), v = v0.slice(), b = 0;
  const pos = [p], vel = [v], bounces = [b];
  for (let i = 0; i < numSteps; i++) {
    [p, v, b] = propagate(p, v, b, h, fp);
    pos.push(p); vel.push(v); bounces.push(b);
  }
  return { pos, vel, bounces };
}

// State at time T (≤ Tmax) on the shared grid (training: state_at_time, one trajectory).
export function stateAtTime(p0, v0, T, Tmax, h, fp) {
  let p = p0.slice(), v = v0.slice(), b = 0, rem = T;
  const n = Math.round(Tmax / h) + 1;
  for (let i = 0; i < n; i++) {
    if (rem <= h) {
      const [pl, vl] = flightStep(p, v, Math.min(Math.max(rem, 0), h), fp);
      return [pl, vl, b];
    }
    [p, v, b] = propagate(p, v, b, h, fp);
    rem -= h;
  }
  return [p, v, b];
}

// First touchdown of a free flight (no bounce): {xy, landed, cleared, zNet} (training: landing_xy).
export function landingXY(p0, v0, fp, horizon = 3.0, h = 0.02, netX = null, netZ = 0.0) {
  let p = p0.slice(), v = v0.slice();
  let xy = [p0[0], p0[1]], landed = false, crossed = false, cleared = true, zNet = 0;
  const cz = fp.contactZ;
  const steps = Math.round(horizon / h);
  for (let i = 0; i < steps; i++) {
    const [pn, vn] = flightStep(p, v, h, fp);
    if (netX !== null && !landed && !crossed && p[0] < netX && pn[0] >= netX) {
      const fx = Math.min(Math.max((netX - p[0]) / Math.max(pn[0] - p[0], 1e-9), 0), 1);
      const zc = p[2] + (pn[2] - p[2]) * fx;
      cleared = zc > netZ;
      zNet = zc;
      crossed = true;
    }
    const crossing = !landed && p[2] > cz && pn[2] <= cz && vn[2] < 0;
    if (crossing) {
      const f = Math.min(Math.max((p[2] - cz) / Math.max(p[2] - pn[2], 1e-9), 0), 1);
      xy = [p[0] + (pn[0] - p[0]) * f, p[1] + (pn[1] - p[1]) * f];
      landed = true;
    }
    p = pn; v = vn;
    if (!landed) xy = [p[0], p[1]];
  }
  if (netX !== null) cleared = cleared && crossed;
  return { xy, landed, cleared, zNet };
}

// Commanded return velocity for hit → net plane → landing target, with drag (training: solve_return).
export function solveReturn(pHit, tLandXY, netX, netPassZ, fp, groundZ = 0.0, refineH = 0.1, horizon = 2.5) {
  const h = Math.max(pHit[2] - groundZ, 0.2);
  const closedForm = (target) => {
    const dxy = [target[0] - pHit[0], target[1] - pHit[1]];
    const dd = Math.hypot(dxy[0], dxy[1]);
    const rr = (netX - pHit[0]) / (target[0] - pHit[0]);
    const tanT = Math.max((netPassZ - h * (1 - rr * rr)) / Math.max(rr * dd * (1 - rr), 1e-6), 0);
    const c2 = 1 / (1 + tanT * tanT);
    const ct = Math.sqrt(c2);
    let sp = Math.sqrt(fp.gravity * dd * dd / (2 * c2 * (h + dd * tanT)));
    sp *= 1 + 0.5 * fp.dragK * dd / ct;
    const dn = Math.max(dd, 1e-8);
    return [sp * ct * dxy[0] / dn, sp * ct * dxy[1] / dn, sp * tanT * ct];
  };
  const v = closedForm(tLandXY);
  const pred = landingXY(pHit, v, fp, horizon, refineH).xy;
  return closedForm([2 * tLandXY[0] - pred[0], 2 * tLandXY[1] - pred[1]]);
}

export function apexPopupTime(z, fp) {
  return Math.sqrt(2 * Math.max(z - fp.contactZ, 1e-6) / fp.gravity);
}

// Feasible flight-time band [lo, hi] of an apex-hit one-bounce serve from the launcher box (training: apex_T_band).
export function apexTBand(P, fp, cfg, margin = 0.02) {
  const g = fp.gravity;
  const t2 = apexPopupTime(P[2], fp);
  const s = g * t2 / fp.eZ;
  const [loZ, hiZ] = cfg.launcher_box_z;
  const discLo = s * s - 2 * g * (loZ - fp.contactZ);
  const tB = (s + Math.sqrt(Math.max(discLo, 0))) / g;
  const tA = (s - Math.sqrt(Math.max(discLo, 0))) / g;
  const discHi = s * s - 2 * g * (hiZ - fp.contactZ);
  const tLo1 = discHi > 0 ? (s + Math.sqrt(discHi)) / g : tA;
  const tLoX = fp.eXY * t2 * ((cfg.launcher_box_x[0] - P[0]) / cfg.bounce_ahead_range[1] - 1);
  return [t2 + Math.max(tLo1 + margin, tLoX), t2 + tB - margin];
}

// Serve [L, vL, feasible] reaching P at the post-bounce apex at exactly time T (training: synthesize_launches_apex).
export function synthesizeServe(P, T, fp, cfg, rng) {
  const g = fp.gravity, K = cfg.launch_max_tries;
  const t2 = apexPopupTime(P[2], fp), t1 = T - t2, s = g * t2 / fp.eZ;
  const rxt = 1 + t1 / (fp.eXY * t2);
  let aLo = Math.max((cfg.launcher_box_x[0] - P[0]) / rxt, cfg.bounce_ahead_range[0]);
  const aHi = Math.min((cfg.launcher_box_x[1] - P[0]) / rxt, cfg.bounce_ahead_range[1]);
  aLo = Math.min(aLo, aHi);
  const Lz = fp.contactZ + s * t1 - 0.5 * g * t1 * t1;
  let best = null;
  for (let k = 0; k < K; k++) {
    const ahead = aLo + (aHi - aLo) * rng.random();
    const jy = -cfg.bounce_y_jitter + 2 * cfg.bounce_y_jitter * rng.random();
    const B = [P[0] + ahead, P[1] + jy];
    const v1 = [(P[0] - B[0]) / t2 / fp.eXY, (P[1] - B[1]) / t2 / fp.eXY];
    const vL = [v1[0], v1[1], g * t1 - s];
    const L = [B[0] - v1[0] * t1, B[1] - v1[1] * t1, Lz];
    const sp = norm(vL);
    const feas = L[0] >= cfg.launcher_box_x[0] && L[0] <= cfg.launcher_box_x[1]
      && L[1] >= cfg.launcher_box_y[0] && L[1] <= cfg.launcher_box_y[1]
      && L[2] >= cfg.launcher_box_z[0] && L[2] <= cfg.launcher_box_z[1]
      && vL[0] < 0 && sp >= cfg.launch_speed_range[0] && sp <= cfg.launch_speed_range[1];
    const key = (feas ? 0 : 1e6) + rng.random();
    if (best === null || key < best.key) best = { key, L, vL, feas };
  }
  let vL = best.vL, bestVL = vL, bestMiss = Infinity;
  for (let it = 0; it < (cfg.launch_refine_iters ?? 1); it++) {
    const [r] = stateAtTime(best.L, vL, T, cfg.launch_T_max, cfg.launch_refine_h ?? 0.05, fp);
    const e = [P[0] - r[0], P[1] - r[1], P[2] - r[2]];
    const miss = norm(e);
    if (miss < bestMiss) { bestMiss = miss; bestVL = vL; }
    vL = [vL[0] + e[0] / T, vL[1] + e[1] / T, vL[2] + e[2] / T];
  }
  return [best.L, bestVL, best.feas];
}
