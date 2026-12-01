// The tennis demo's simulation core: MuJoCo (WASM) robot at 200 Hz + analytic ball + estimator + policy observation.
// Port of tools/reference_sim.py (itself the one-robot form of the training env's control step). No DOM here, so
// the same file runs in the browser and in the Node golden test.
import { flightParams, propagate, landingXY, solveReturn, apexTBand, synthesizeServe } from './flight.js';
import { BallEstimator, NEUTRAL } from './estimator.js';
import { Rng } from './rng.js';

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const rotZ = (v, ang) => {
  const c = Math.cos(ang), s = Math.sin(ang);
  return [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]];
};

export function yawOf(q) {
  const [w, x, y, z] = q;
  return Math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z));
}

export class TennisSim {
  // mj: loaded MuJoCo module; model/data: MjModel/MjData of demo/assets/scene/scene.xml; cfg: config.json
  constructor(mj, model, data, cfg, seed = 1) {
    this.mj = mj; this.m = model; this.d = data; this.cfg = cfg;
    const p = (this.p = cfg.params);
    const ix = (this.ix = cfg.index);
    this.rng = new Rng(seed);
    this.q0 = cfg.default_joint_pos;
    this.scale = cfg.action_scale;
    this.fp = flightParams(p);
    this.launchCfg = {
      launcher_box_x: p.launcher_box_x, launcher_box_y: p.launcher_box_y, launcher_box_z: p.launcher_box_z,
      bounce_ahead_range: p.bounce_ahead_range, bounce_y_jitter: p.bounce_y_jitter,
      launch_speed_range: p.launch_speed_range, launch_max_tries: p.launch_max_tries,
      launch_refine_iters: p.launch_refine_iters, launch_refine_h: p.launch_refine_h,
      launch_T_max: p.tau_before_range[1],
    };
    this.est = new BallEstimator(this.fp, cfg.estimator);
    this.dt = cfg.physics_dt;
    this.ctrlDt = cfg.control_dt;
    this.decim = Math.round(this.ctrlDt / this.dt);
    this.reach = p.ball_radius + p.analytic_racket_half_thickness;
    this.coolSteps = Math.max(1, Math.round(p.analytic_strike_cooldown_s / this.dt));
    this.netPassZ = p.net_height + p.net_clear_margin;
    this.nObs = 105;
    this.H = cfg.obs_history;
    this.velBuf = new mj.DoubleBuffer(6);
    this.geomBody = model.geom_bodyid;
    this.cycles = [];       // per-ball log: command, strike, landing (HUD + tests)
    this.injectLaunch = null;   // golden test: [L, vL] for the next serve
    this.injectJitter = null;   // golden test: bounce jitter draws (queue)
    this.reset();
  }

  // ------------------------------------------------------------------ reset / cycles
  reset(yaw = 0, xy = [0, 0], qpos = null) {
    const { mj, m, d, ix } = this;
    mj.mj_resetData(m, d);
    if (qpos) {
      d.qpos.set(qpos);
    } else {
      d.qpos[0] = xy[0]; d.qpos[1] = xy[1]; d.qpos[2] = this.cfg.root_init_z;
      d.qpos[3] = Math.cos(yaw / 2); d.qpos[4] = 0; d.qpos[5] = 0; d.qpos[6] = Math.sin(yaw / 2);
      for (let j = 0; j < 29; j++) d.qpos[ix.qadr[j]] = this.q0[j];
    }
    this.action = new Float64Array(29);
    this.hist = new Float32Array(this.H * this.nObs);
    this.simStep = 0;
    this.ctrlStep = 0;
    this.abPos = this.p.ball_park_offset.slice();
    this.abVel = [0, 0, 0];
    this.abBounces = 0;
    this.abPrevDist = 0;
    this.abPrevValid = false;
    this.abLastStrike = -1e9;
    this.abStruck = false;
    this.reaction = null;
    this.launched = true;
    this.hitLatched = true;
    this.sched = -1;
    this.floorT = -1;
    this.ballT = 0;
    this.desP = [0, 0, 0];
    this.tLand = [7.8, 0, 0];
    this.tSinceHit = 10;
    this.pending = null;
    this.auto = false;          // serve again after every follow-through (continuous feed)
    this.feed = null;           // the continuous feed's command generator (default: training distribution)
    this.cycle = null;
    this.est.reset();
    this.syncCommand(true);
    this.writeBall();
    mj.mj_forward(m, d);
    this.fell = false;
  }

  sampleCommand(P = null, tLand = null) {
    const p = this.p, rng = this.rng;
    if (!P) {
      const axis = ([lo, hi], t) => {
        const c = p.hit_box_concentration;
        if (c <= 0 || t == null) return rng.uniform(lo, hi);
        const f = Math.min(Math.max((t - lo) / (hi - lo), 0), 1);
        return lo + (hi - lo) * rng.beta(1 + c * f, 1 + c * (1 - f));
      };
      P = [axis(p.hit_box_x, p.hit_box_target[0]), axis(p.hit_box_y, p.hit_box_target[1]),
        axis(p.hit_box_z, p.hit_box_target[2])];
    }
    if (!tLand) tLand = [rng.uniform(...p.t_land_box_x), rng.uniform(...p.t_land_box_y), 0];
    let [lo, hi] = apexTBand(P, this.fp, this.launchCfg);
    lo = Math.max(lo, p.tau_before_range[0]);
    hi = Math.max(Math.min(hi, p.tau_before_range[1]), lo + 1e-3);
    return { P, tLand, tauBefore: lo + (hi - lo) * rng.random(), tauAfter: rng.uniform(...p.tau_after_range), tauMax: hi };
  }

  // A serve through a point the user picked (clamped to the hit box): the longest feasible flight, which leaves the
  // most time to walk there, and no bounce jitter, so the ball really passes through the point.
  aimCommand(point) {
    const p = this.p;
    const P = [p.hit_box_x, p.hit_box_y, p.hit_box_z].map(([lo, hi], k) => Math.min(Math.max(point[k], lo), hi));
    const cmd = this.sampleCommand(P);
    return Object.assign(cmd, { tauBefore: cmd.tauMax, exact: true });
  }

  // training placement: the robot's pose relative to the cycle's hit point for a forehand / backhand
  placementFor(cmd, backhand) {
    const p = this.p, rng = this.rng, pre = backhand ? 'bh' : 'fh';
    const yawRel = rng.uniform(...p[`${pre}_yaw_rel_deg`]) * Math.PI / 180;
    const rx = rng.uniform(...p[`${pre}_relpos_x_range`]), ry = rng.uniform(...p[`${pre}_relpos_y_range`]);
    const yaw = Math.atan2(cmd.tLand[1] - cmd.P[1], cmd.tLand[0] - cmd.P[0]) + yawRel;
    const off = rotZ([rx, ry, 0], yaw);
    return { yaw, xy: [cmd.P[0] - off[0], cmd.P[1] - off[1]] };
  }

  beginCycle(cmd) {
    this.desP = cmd.P.slice();
    this.sched = cmd.tauBefore;
    this.floorT = -cmd.tauAfter;
    this.tLand = cmd.tLand.slice();
    this.ballT = cmd.tauBefore;
    this.est.reset();
    this.est.setPreferred(this.desP);
    let L, vL, feas = true;
    if (this.injectLaunch) { [L, vL] = this.injectLaunch; this.injectLaunch = null; }
    else [L, vL, feas] = synthesizeServe(this.desP, this.ballT, this.fp, this.launchCfg, this.rng);
    this.abPos = L.slice(); this.abVel = vL.slice(); this.abBounces = 0;
    this.abPrevValid = false;
    this.reaction = null;
    this.launched = true;
    this.hitLatched = false;
    this.cycle = { cmd, launch: [L, vL, feas], t: this.ctrlStep, struck: false, land: null, cleared: null,
      landed: null, trail: [] };
    this.cycles.push(this.cycle);
    this.writeBall();
  }

  // A serve to the robot's forehand or backhand from where it stands now: the training placement inverted — the
  // hit point sits at the stroke's offset in a frame turned by the stroke's yaw from the return direction.
  strokeCommand(backhand) {
    const p = this.p, rng = this.rng, pre = backhand ? 'bh' : 'fh';
    const d = this.d;
    const tLand = [rng.uniform(...p.t_land_box_x), rng.uniform(...p.t_land_box_y), 0];
    const yaw = Math.atan2(tLand[1] - d.qpos[1], tLand[0] - d.qpos[0])
      + rng.uniform(...p[`${pre}_yaw_rel_deg`]) * Math.PI / 180;
    const off = rotZ([rng.uniform(...p[`${pre}_relpos_x_range`]), rng.uniform(...p[`${pre}_relpos_y_range`]), 0], yaw);
    const clamp = (x, [lo, hi]) => Math.min(Math.max(x, lo), hi);
    const z = clamp(0.8 + 0.25 * (rng.random() * 2 - 1), p.hit_box_z);
    const P = [clamp(d.qpos[0] + off[0], p.hit_box_x), clamp(d.qpos[1] + off[1], p.hit_box_y), z];
    return this.sampleCommand(P, tLand);
  }

  // queue a serve; it starts as soon as the current cycle's follow-through has elapsed
  serve(cmd) { this.pending = cmd; }

  writeBall() {
    const { d } = this, qa = this.ix.ball_qadr, da = this.ix.ball_dadr;
    d.qpos[qa] = this.abPos[0]; d.qpos[qa + 1] = this.abPos[1]; d.qpos[qa + 2] = this.abPos[2];
    d.qpos[qa + 3] = 1; d.qpos[qa + 4] = 0; d.qpos[qa + 5] = 0; d.qpos[qa + 6] = 0;
    for (let k = 0; k < 6; k++) d.qvel[da + k] = k < 3 ? this.abVel[k] : 0;
  }

  // ------------------------------------------------------------------ physics
  ballSubstep() {
    const { mj, m, d, p, fp, ix } = this;
    const pPrev = this.abPos;
    let [pn, v, b] = propagate(this.abPos, this.abVel, this.abBounces, this.dt, fp);
    const bounced = b > this.abBounces && this.launched && !this.hitLatched && this.sched > 0;
    if (bounced && p.bounce_perturb && !this.cycle?.cmd.exact) {
      const u = this.injectJitter?.length ? this.injectJitter.shift()
        : [0, 1, 2].map(() => this.rng.random() * 2 - 1);
      v = v.map((x, k) => x * (1 + p.bounce_vel_jitter_frac * u[k]));
      if (this.cycle) this.cycle.jitter = u;
    }
    const g = ix.racket_head_geom, xm = d.geom_xmat, o = 9 * g;
    const c = [d.geom_xpos[3 * g], d.geom_xpos[3 * g + 1], d.geom_xpos[3 * g + 2]];
    const n = [xm[o + 1], xm[o + 4], xm[o + 7]];   // R·ŷ: second column of the row-major matrix
    const sNow = dot(sub(pn, c), n);
    const side = this.abPrevDist >= 0 ? 1 : -1;
    const sPrev = this.abPrevDist;
    const cooldown = this.simStep - this.abLastStrike < this.coolSteps;
    const crossing = this.abPrevValid && this.launched && !cooldown && side * sNow < this.reach;
    let hit = false;
    this.reaction = null;
    if (crossing) {
      const f = Math.min(Math.max((side * sPrev - this.reach) / Math.max(side * sPrev - side * sNow, 1e-9), 0), 1);
      const pcon = [0, 1, 2].map((k) => pPrev[k] + f * (pn[k] - pPrev[k]));
      const r = sub(pcon, c);
      const local = [xm[o] * r[0] + xm[o + 3] * r[1] + xm[o + 6] * r[2], 0,
        xm[o + 2] * r[0] + xm[o + 5] * r[1] + xm[o + 8] * r[2]];      // Rᵀ r (x and z)
      const [fx, fz] = p.analytic_racket_footprint, rb = fp.radius;
      const inside = (local[0] / (fx + rb)) ** 2 + (local[2] / (fz + rb)) ** 2 <= 1;
      if (inside) {
        mj.mj_objectVelocity(m, d, 1 /* mjOBJ_BODY */, ix.racket_body, this.velBuf, 0);
        const vel = this.velBuf.GetView();
        const rb0 = 3 * ix.racket_body;
        // mjOBJ_BODY velocity is the body's COM velocity, so the lever arm starts at xipos (not xpos)
        const arm = [pcon[0] - d.xipos[rb0], pcon[1] - d.xipos[rb0 + 1], pcon[2] - d.xipos[rb0 + 2]];
        const wv = cross([vel[0], vel[1], vel[2]], arm);
        const vr = [vel[3] + wv[0], vel[4] + wv[1], vel[5] + wv[2]];
        const nIn = n.map((x) => side * x);
        const relN = dot(sub(v, vr), nIn);
        if (relN < 0) {
          hit = true;
          const j = -(1 + p.strike_e) * relN;
          v = v.map((x, k) => x + j * nIn[k]);
          const push = this.reach + 1e-3 - side * sNow;
          pn = pn.map((x, k) => x + push * nIn[k]);
          this.abLastStrike = this.simStep;
          this.abStruck = true;
          const F = nIn.map((x) => -p.ball_mass * j * x / this.dt);
          const rc = [pcon[0] - d.xipos[rb0], pcon[1] - d.xipos[rb0 + 1], pcon[2] - d.xipos[rb0 + 2]];
          this.reaction = [...F, ...cross(rc, F)];
          if (this.cycle) { this.cycle.contact = pcon; this.cycle.face = side; }
        }
      }
    }
    this.abPrevDist = dot(sub(pn, c), n);
    this.abPrevValid = true;
    this.abPos = pn; this.abVel = v; this.abBounces = b;
    this.writeBall();
    return hit;
  }

  fallen() {
    const { d, p, ix } = this;
    if (d.qpos[2] < p.base_too_low_height) return true;
    let maxAll = 0, maxArm = 0;
    for (let j = 0; j < 29; j++) maxAll = Math.max(maxAll, Math.abs(d.qvel[ix.dadr[j]]));
    for (const a of ix.arm_dadr) maxArm = Math.max(maxArm, Math.abs(d.qvel[a]));
    if (maxArm > p.vel_guard[0] || maxAll > p.vel_guard[1]) return true;
    for (let i = 0; i < 7; i++) if (!Number.isFinite(d.qpos[i])) return true;
    const con = d.contact;
    let fall = false;
    for (let i = 0, nc = con.size(); i < nc && !fall; i++) {
      const c = con.get(i);
      const b1 = this.geomBody[c.geom1], b2 = this.geomBody[c.geom2];
      if ((b1 === 0 && ix.fall_body[b2]) || (b2 === 0 && ix.fall_body[b1])) fall = true;
      c.delete?.();
    }
    con.delete();
    return fall;
  }

  // the policy input: 5 × 105 history, oldest first
  policyInput() { return this.hist; }

  // one 50 Hz control step with the policy's action (training: G1Env.step)
  advance(action) {
    const { mj, m, d, ix, p } = this;
    for (let j = 0; j < 29; j++) {
      this.action[j] = action[j];
      d.ctrl[ix.act[j]] = this.q0[j] + this.scale[j] * action[j];
    }
    this.abStruck = false;
    const xf = d.xfrc_applied, rb = 6 * ix.racket_body;
    for (let s = 0; s < this.decim; s++) {
      this.simStep += 1;
      for (let k = 0; k < 6; k++) xf[rb + k] = this.reaction ? this.reaction[k] : 0;
      this.reaction = null;
      mj.mj_step(m, d);
      mj.mj_kinematics(m, d);
      mj.mj_comPos(m, d);
      mj.mj_comVel(m, d);
      this.ballSubstep();
    }
    this.ctrlStep += 1;
    this.sched -= this.ctrlDt;
    if (this.sched <= this.floorT && (this.pending || this.auto)) {
      const cmd = this.pending || (this.feed ? this.feed() : this.sampleCommand());
      this.pending = null;
      this.beginCycle(cmd);
    }
    // ball update: strike latch and landing prediction
    this.tSinceHit += this.ctrlDt;
    const struck = this.abStruck && this.sched > -0.3;
    const newStrike = struck && this.launched && !this.hitLatched;
    this.hitLatched = this.hitLatched || struck;
    if (newStrike) {
      const r = landingXY(this.abPos, this.abVel, this.fp, 2.5, 0.1, p.net_x, p.net_height);
      this.tSinceHit = 0;
      Object.assign(this.cycle, { struck: true, land: r.xy, landed: r.landed, cleared: r.cleared,
        outVel: this.abVel.slice(), strikeStep: this.ctrlStep });
    }
    const incoming = (this.launched && !this.hitLatched && this.sched > -0.3) || (!this.launched && this.sched > 0);
    this.est.update(this.abPos, this.abVel, incoming, this.hitLatched && this.launched, this.tLand, this.ctrlDt);
    this.syncCommand(this.est.replanned);
    this.fell = this.fallen();
    const frame = this.obsFrame();
    this.hist.copyWithin(0, this.nObs);
    this.hist.set(frame, (this.H - 1) * this.nObs);
    return frame;
  }

  syncCommand(replanned) {
    const e = this.est;
    this.hitPos = e.hitPos.slice();
    this.hitDir = e.hitDir.slice();
    this.t2hit = e.t2hit;
    if (replanned) {
      const v = solveReturn(this.hitPos, this.tLand, this.p.net_x, this.netPassZ, this.fp);
      const sp = Math.hypot(v[0], v[1]);
      this.vout = [this.hitDir[0] * sp, this.hitDir[1] * sp, v[2]];
    }
  }

  obsFrame() {
    const { d, ix, cfg } = this;
    const root = [d.qpos[0], d.qpos[1], d.qpos[2]];
    let [w, x, y, z] = [d.qpos[3], d.qpos[4], d.qpos[5], d.qpos[6]];
    const qn = Math.hypot(w, x, y, z); w /= qn; x /= qn; y /= qn; z /= qn;
    const yaw = Math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z));
    // projected gravity Rᵀ(0,0,-1) = −(third row of R)
    const grav = [-(2 * (x * z - w * y)), -(2 * (y * z + w * x)), -(1 - 2 * (x * x + y * y))];
    const f = new Float32Array(this.nObs);
    let k = 0;
    for (let i = 0; i < 3; i++) f[k++] = d.qvel[3 + i];
    for (let i = 0; i < 3; i++) f[k++] = grav[i];
    for (let j = 0; j < 29; j++) f[k++] = d.qpos[ix.qadr[j]] - this.q0[j];
    for (let j = 0; j < 29; j++) f[k++] = d.qvel[ix.dadr[j]];
    for (let j = 0; j < 29; j++) f[k++] = this.action[j];
    const [lo, hi] = cfg.t2hit_clamp;
    const put = (v) => { for (const e of v) f[k++] = e; };
    put(rotZ(sub(this.hitPos, root), -yaw));
    put(rotZ(this.vout, -yaw));
    f[k++] = Math.min(Math.max(this.t2hit, lo), hi);
    const win = cfg.ball_obs_window;
    const active = this.launched && ((!this.hitLatched && this.sched > -win) || this.tSinceHit < win);
    put(active ? rotZ(sub(this.abPos, root), -yaw) : [0, 0, 0]);
    put(rotZ(sub(this.tLand, root), -yaw).slice(0, 2));
    for (let i = 0; i < this.nObs; i++) {
      const e = f[i];
      f[i] = Number.isFinite(e) ? Math.min(Math.max(e, -100), 100) : 0;
    }
    return f;
  }

  get estState() { return this.est.state; }
  get idle() { return this.est.state === NEUTRAL && this.sched <= this.floorT; }
}
