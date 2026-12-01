// Seeded random numbers: mulberry32 uniforms, Marsaglia–Tsang gamma, Beta via two gammas.
export class Rng {
  constructor(seed = 1) { this.s = seed >>> 0; this._spare = null; }

  random() {
    let t = (this.s = (this.s + 0x6d2b79f5) >>> 0);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }

  uniform(lo, hi) { return lo + (hi - lo) * this.random(); }

  normal() {
    if (this._spare !== null) { const s = this._spare; this._spare = null; return s; }
    let u, v, q;
    do { u = 2 * this.random() - 1; v = 2 * this.random() - 1; q = u * u + v * v; } while (q >= 1 || q === 0);
    const f = Math.sqrt(-2 * Math.log(q) / q);
    this._spare = v * f;
    return u * f;
  }

  gamma(a) {
    if (a < 1) return this.gamma(a + 1) * Math.pow(this.random(), 1 / a);
    const d = a - 1 / 3, c = 1 / Math.sqrt(9 * d);
    for (;;) {
      let x, v;
      do { x = this.normal(); v = 1 + c * x; } while (v <= 0);
      v = v * v * v;
      const u = this.random();
      if (u < 1 - 0.0331 * x * x * x * x || Math.log(u) < 0.5 * x * x + d * (1 - v + Math.log(v))) return d * v;
    }
  }

  beta(a, b) { const x = this.gamma(a); return x / (x + this.gamma(b)); }
}
