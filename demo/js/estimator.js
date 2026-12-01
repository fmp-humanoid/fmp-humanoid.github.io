// Hit-target estimator for one robot: bounce-aware rollout → preferred intercept → NEUTRAL/ARMED/COMMITTED
// command cycle. Port of Tennislab .../crl_g1_tenniscond_fmp_v3/modules/ball_estimator.py (ground-truth ball).
import { rollout } from './flight.js';

export const NEUTRAL = 0, ARMED = 1, COMMITTED = 2;

// torch.finfo(float32).max: the training code's 'infinite' cost. It is FINITE, so a neighbour outside the box
// still passes the refinement's isfinite test (the sub-grid step then leans toward it) — kept for parity.
const BIG = 3.4028234663852886e38;
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];

export class BallEstimator {
  constructor(fp, cfg, origin = [0, 0, 0]) {
    this.fp = fp;
    this.cfg = cfg;
    this.boxLo = [origin[0] + cfg.hit_box_x[0], origin[1] + cfg.hit_box_y[0], origin[2] + cfg.hit_box_z[0]];
    this.boxHi = [origin[0] + cfg.hit_box_x[1], origin[1] + cfg.hit_box_y[1], origin[2] + cfg.hit_box_z[1]];
    this.pref = origin.slice();
    this.w = cfg.axis_weights;
    this.neutralPos = [0, 1, 2].map((i) => origin[i] + cfg.neutral_offset[i]);
    this.gridDt = cfg.grid_dt;
    this.numSteps = Math.round(cfg.horizon / this.gridDt);
    this.replanEvery = cfg.replan_every;
    this.tick = 0;
    this.replanned = false;
    this.reset();
  }

  setPreferred(pos) { this.pref = pos.slice(); }

  reset() {
    this.state = NEUTRAL;
    this.hitPos = this.neutralPos.slice();
    this.hitDir = [1, 0, 0];
    this.hitVel = [0, 0, 0];
    this.t2hit = this.cfg.neutral_t2hit;
  }

  intercept(ballPos, ballVel) {
    const { pos, vel, bounces } = rollout(ballPos, ballVel, this.numSteps, this.gridDt, this.fp);
    const lo = this.boxLo, hi = this.boxHi, n = this.numSteps;
    const costIn = new Array(n + 1), miss = new Array(n + 1);
    let bestIn = -1, bestFb = -1;
    for (let i = 0; i <= n; i++) {
      const p = pos[i];
      const usable = bounces[i] < this.fp.maxBounces && i * this.gridDt >= this.cfg.min_lead;
      const inBox = p[0] >= lo[0] && p[0] <= hi[0] && p[1] >= lo[1] && p[1] <= hi[1] && p[2] >= lo[2] && p[2] <= hi[2];
      const d = sub(p, this.pref);
      const cost = d[0] * d[0] * this.w[0] + d[1] * d[1] * this.w[1] + d[2] * d[2] * this.w[2];
      costIn[i] = usable && inBox ? cost : BIG;
      const c = [0, 1, 2].map((k) => Math.min(Math.max(p[k], lo[k]), hi[k]));
      miss[i] = usable ? Math.hypot(p[0] - c[0], p[1] - c[1], p[2] - c[2]) : BIG;
      if (bestIn < 0 || costIn[i] < costIn[bestIn]) bestIn = i;
      if (bestFb < 0 || miss[i] < miss[bestFb]) bestFb = i;
    }
    const hasIn = costIn[bestIn] < BIG;
    const fbOk = miss[bestFb] <= this.cfg.fallback_radius;
    const pick = hasIn ? bestIn : bestFb;
    const sel = hasIn ? costIn : miss;
    const i0 = Math.min(Math.max(pick, 1), n - 1);
    const cm = sel[i0 - 1], c0 = sel[i0], cp = sel[i0 + 1];
    const denom = cm - 2 * c0 + cp;
    const refinable = pick === i0 && Number.isFinite(cm) && Number.isFinite(cp) && denom > 1e-9;
    const delta = refinable ? Math.min(Math.max(0.5 * (cm - cp) / Math.max(denom, 1e-9), -1), 1) : 0;
    const interp = (arr) => {
      const a0 = arr[i0], am = arr[i0 - 1], ap = arr[i0 + 1];
      return delta >= 0 ? [0, 1, 2].map((k) => a0[k] + delta * (ap[k] - a0[k]))
        : [0, 1, 2].map((k) => a0[k] - delta * (am[k] - a0[k]));
    };
    let p = refinable ? interp(pos) : pos[pick].slice();
    if (hasIn) p = [0, 1, 2].map((k) => Math.min(Math.max(p[k], lo[k]), hi[k]));
    const v = refinable ? interp(vel) : vel[pick].slice();
    const t = refinable ? (i0 + delta) * this.gridDt : pick * this.gridDt;
    return { p, v, t, valid: hasIn || fbOk };
  }

  update(ballPos, ballVel, incoming, hitLatched, tLand, dt) {
    const c = this.cfg;
    this.tick += 1;
    this.replanned = this.tick % this.replanEvery === 0;
    let ip = this.hitPos, iv = this.hitVel, it = this.t2hit, valid = false;
    if (this.replanned) {
      const r = this.intercept(ballPos, ballVel);
      ip = r.p; iv = r.v; it = r.t; valid = r.valid && incoming;
    }
    const armed = this.state === ARMED, committed = this.state === COMMITTED;
    // ARMED: slew toward the re-planned intercept, countdown when no valid replan
    if (armed && valid) {
      const d = sub(ip, this.hitPos);
      const dist = Math.hypot(d[0], d[1], d[2]);
      const step = Math.min(dist, c.slew_rate * dt * this.replanEvery);
      const s = step / Math.max(dist, 1e-8);
      this.hitPos = [0, 1, 2].map((k) => this.hitPos[k] + d[k] * s);
      this.hitVel = iv.slice();
      this.t2hit = it;
    } else if (armed) {
      this.t2hit -= dt;
    }
    if (armed && !incoming && !hitLatched) this.state = NEUTRAL;
    // NEUTRAL → ARMED once the predicted contact enters the arm window
    if (this.state === NEUTRAL && valid && it <= c.arm_time && it > c.commit_time) {
      this.hitPos = ip.slice(); this.hitVel = iv.slice(); this.t2hit = it; this.state = ARMED;
    }
    // ARMED → COMMITTED at the commit horizon or on a hit
    if (this.state === ARMED && (this.t2hit <= c.commit_time || hitLatched)) this.state = COMMITTED;
    // COMMITTED (as of the tick start): frozen target, countdown, then NEUTRAL
    if (committed) {
      this.t2hit -= dt;
      if (this.t2hit < -c.follow_through) this.state = NEUTRAL;
    }
    if (this.state === NEUTRAL) {
      this.hitPos = this.neutralPos.slice();
      this.hitVel = [0, 0, 0];
      this.t2hit = c.neutral_t2hit;
      this.hitDir = [1, 0, 0];
    } else {
      const d = [tLand[0] - this.hitPos[0], tLand[1] - this.hitPos[1]];
      const dn = Math.max(Math.hypot(d[0], d[1]), 1e-8);
      this.hitDir = [d[0] / dn, d[1] / dn, 0];
    }
  }
}
