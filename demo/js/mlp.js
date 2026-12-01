// The tennis policy as a plain-JS MLP (weights from tools/export_policy.py): normalize → clip → [dense → ELU]×3 → dense.
// Float32 weights, float64 accumulation; matches onnxruntime to ~1e-5 (tools/golden_test.mjs).
export class MLP {
  constructor(buffer, spec) {
    const f = new Float32Array(buffer);
    let o = 0;
    const take = (n) => { const a = f.subarray(o, o + n); o += n; return a; };
    const n0 = spec.layers[0][0];
    this.mean = take(n0);
    this.div = take(n0);
    this.layers = spec.layers.map(([nin, nout]) => ({ nin, nout, W: take(nin * nout), b: take(nout) }));
    if (o !== f.length) throw new Error(`policy.bin size mismatch: used ${o} of ${f.length} floats`);
    [this.lo, this.hi] = spec.clip;
    this.bufs = [new Float64Array(n0), ...this.layers.map((l) => new Float64Array(l.nout))];
  }

  run(obs) {
    let x = this.bufs[0];
    for (let i = 0; i < x.length; i++) x[i] = Math.min(Math.max((obs[i] - this.mean[i]) / this.div[i], this.lo), this.hi);
    const last = this.layers.length - 1;
    this.layers.forEach(({ nin, nout, W, b }, li) => {
      const y = this.bufs[li + 1];
      for (let r = 0; r < nout; r++) {
        let s = b[r];
        const row = r * nin;
        for (let c = 0; c < nin; c++) s += W[row + c] * x[c];
        y[r] = li < last && s <= 0 ? Math.expm1(s) : s;
      }
      x = y;
    });
    return x;
  }
}
