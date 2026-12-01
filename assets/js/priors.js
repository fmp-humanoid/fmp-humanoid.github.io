// Where the style reward comes from, as four animated diagrams (the paper's figure on motion tracking, AMP, SMP and
// FMP). Each <svg data-diagram="track|amp|smp|fmp"> is drawn in a 432 x 372 box. The grey band is the motion data,
// the dark dot the robot's recent motion. The four play together and loop while they are on screen. With reduced
// motion they show their final state.
(() => {
  const NS = 'http://www.w3.org/2000/svg';
  const C = { data: 'var(--dg-data)', halo1: 'var(--dg-halo1)', halo2: 'var(--dg-halo2)', ink: 'var(--ink)', grey: 'var(--dg-grey)',
    blue: 'var(--blue)', orange: 'var(--dg-orange)', teal: 'var(--dg-teal)', purple: 'var(--dg-purple)', paper: 'var(--dg-paper)' };
  const clamp = (v) => Math.min(1, Math.max(0, v));
  const ease = (p) => 1 - Math.pow(1 - p, 3);
  const back = (p) => { const c = 1.7; return 1 + (c + 1) * Math.pow(p - 1, 3) + c * Math.pow(p - 1, 2); };
  const smooth = (p) => p * p * (3 - 2 * p);
  const k01 = (t, a, b) => ease(clamp((t - a) / (b - a)));
  const quad = (a, b, c, u) => [(1 - u) * (1 - u) * a[0] + 2 * u * (1 - u) * b[0] + u * u * c[0], (1 - u) * (1 - u) * a[1] + 2 * u * (1 - u) * b[1] + u * u * c[1]];
  const mix = (a, b, p) => [a[0] + (b[0] - a[0]) * p, a[1] + (b[1] - a[1]) * p];
  // colours go into the style, so that they can be CSS variables (light and dark)
  function S(parent, tag, attrs = {}, text) {
    const e = document.createElementNS(NS, tag);
    for (const k in attrs) { if (k === 'fill' || k === 'stroke') e.style[k] = attrs[k]; else e.setAttribute(k, attrs[k]); }
    if (text != null) e.textContent = text;
    parent.appendChild(e); return e;
  }
  const BAND = [[34, 100], [190, 24], [398, 172]];   // the motion data, in the three panels of the priors
  // a line from a towards b that is drawn up to the fraction p, with an arrowhead at its tip (and at its start: both)
  function arrow(parent, color, o = {}) {
    const g = S(parent, 'g'), w = o.width || 3;
    const line = S(g, 'line', { stroke: color, 'stroke-width': w, 'stroke-linecap': 'round', ...(o.dash ? { 'stroke-dasharray': o.dash } : {}) });
    const tip = S(g, 'path', { fill: color }), tail = o.both ? S(g, 'path', { fill: color }) : null;
    const head = (e, at, from, size) => { const an = Math.atan2(at[1] - from[1], at[0] - from[0]);
      e.setAttribute('d', `M${at[0]} ${at[1]}L${at[0] - size * Math.cos(an - .44)} ${at[1] - size * Math.sin(an - .44)}L${at[0] - size * Math.cos(an + .44)} ${at[1] - size * Math.sin(an + .44)}Z`); };
    return (a, b, p = 1) => {
      const len = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, cut = (o.gap || 0) / len;       // stop short of both ends
      const a2 = mix(a, b, cut), e = mix(a, b, cut + (1 - 2 * cut) * p), size = o.head || 12;
      g.style.opacity = p > .02 ? 1 : 0;
      const l0 = tail ? mix(a2, e, Math.min(.45, size * .8 / len)) : a2, l1 = mix(e, a2, Math.min(.45, size * .8 / len));
      line.setAttribute('x1', l0[0]); line.setAttribute('y1', l0[1]); line.setAttribute('x2', l1[0]); line.setAttribute('y2', l1[1]);
      head(tip, e, a2, size); if (tail) head(tail, a2, e, size);
    };
  }
  const label = (parent, text, color, anchor = 'start') => S(parent, 'text', { fill: color, 'text-anchor': anchor }, text);
  const at = (e, p, dx = 0, dy = 0) => { e.setAttribute('x', p[0] + dx); e.setAttribute('y', p[1] + dy); };
  const show = (e, p) => { e.style.opacity = p; };
  function dataBand(svg, halos) {
    const g = S(svg, 'g');
    if (halos) {
      S(g, 'path', { d: 'M16 104Q190 6 412 172Q430 262 300 272Q110 274 34 214Q4 160 16 104Z', fill: C.halo2 });
      S(g, 'path', { d: 'M22 102Q190 12 406 170Q404 222 296 226Q136 214 48 168Q14 134 22 102Z', fill: C.halo1 });
    }
    S(g, 'path', { d: `M${BAND[0]}Q${BAND[1]} ${BAND[2]}`, fill: 'none', stroke: C.data, 'stroke-width': 20, 'stroke-linecap': 'round' });
    at(label(g, 'motion data', C.grey), [30, 38]);
  }
  function robotDot(svg, p) {
    const dot = S(svg, 'circle', { r: 10, fill: C.ink });
    at(label(svg, 'robot’s recent motion', C.ink, 'middle'), [150, 348]);
    const set = (q) => { dot.setAttribute('cx', q[0]); dot.setAttribute('cy', q[1]); };
    set(p); return { set };
  }
  function gauge(svg, color) {   // a score: one number per step, shown as a level
    const g = S(svg, 'g');
    S(g, 'rect', { x: 292, y: 296, width: 112, height: 12, rx: 6, fill: C.halo1 });
    const fill = S(g, 'rect', { x: 292, y: 296, width: 0, height: 12, rx: 6, fill: color });
    at(label(g, 'score', color, 'middle'), [348, 348]);
    const link = arrow(g, color, { width: 2.5, head: 10 });
    return { set: (v, p) => { show(g, p); fill.setAttribute('width', 112 * v); link([170, 302], [282, 302], p); } };
  }
  const DIAGRAM = {
    // motion tracking: one clip is selected, and the frame that the clock points at is the reference
    track: { draw(svg) {
      const A = [34, 126], B = [190, 54], Cn = [398, 200], D0 = [150, 304];
      const tiles = [0, 1, 2].map((i) => { const g = S(svg, 'g');
        S(g, 'rect', { x: 30 + i * 56, y: 14, width: 46, height: 32, rx: 9, fill: C.paper, stroke: C.grey, 'stroke-width': 1.5 });
        S(g, 'path', { d: `M${39 + i * 56} ${36 - i * 2}q${12 + i * 3} ${-16 + i * 7} 28 ${-5 + i * 4}`, fill: 'none', stroke: C.data, 'stroke-width': 3.5, 'stroke-linecap': 'round' });
        return g; });
      const ring = S(svg, 'rect', { x: 86, y: 14, width: 46, height: 32, rx: 9, fill: 'none', stroke: C.ink, 'stroke-width': 2.6 });
      const sel = label(svg, 'selected clip', C.ink); at(sel, [204, 37]);
      const clip = S(svg, 'path', { d: `M${A}Q${B} ${Cn}`, fill: 'none', stroke: C.data, 'stroke-width': 16, 'stroke-linecap': 'round' });
      const mid = S(svg, 'path', { d: `M${A}Q${B} ${Cn}`, fill: 'none', stroke: C.paper, 'stroke-width': 2, 'stroke-dasharray': '9 8' });
      const gap = arrow(svg, C.orange, { dash: '9 7', both: true, gap: 17 });
      const mark = S(svg, 'rect', { width: 22, height: 22, rx: 3, fill: C.paper, stroke: C.ink, 'stroke-width': 3 });
      const when = label(svg, 'aligned in time', C.ink), err = label(svg, 'tracking error', C.orange);
      const robot = robotDot(svg, D0);
      const L = clip.getTotalLength() || 420;
      return (tau) => {
        tiles.forEach((g, i) => show(g, k01(tau, .15 + .1 * i, .5 + .1 * i)));
        show(ring, k01(tau, .7, 1)); show(sel, k01(tau, .7, 1.1));
        const d = k01(tau, .9, 1.6);
        clip.style.strokeDasharray = L; clip.style.strokeDashoffset = L * (1 - d); show(clip, d > 0 ? 1 : 0); show(mid, k01(tau, 1.4, 1.8) * .9);
        const run = clamp((tau - 1.8) / 3.6), m = quad(A, B, Cn, .16 + .58 * run);   // the clock: at a constant rate
        const dd = [D0[0] + 44 * Math.sin(1.5 * Math.PI * smooth(run)), D0[1] - 12 * Math.sin(Math.PI * smooth(run))];
        robot.set(dd);
        mark.setAttribute('x', m[0] - 11); mark.setAttribute('y', m[1] - 11); show(mark, k01(tau, 1.6, 1.9));
        at(when, m, -14, -24); show(when, k01(tau, 1.8, 2.2));
        gap(dd, m, k01(tau, 2.1, 2.7)); at(err, mix(dd, m, .42), 16, 6); show(err, k01(tau, 2.5, 2.9));
      };
    } },
    // AMP: a discriminator is trained against the policy's samples; the reward is its score
    amp: { draw(svg) {
      dataBand(svg, false);
      const rnd = (() => { let s = 7; return () => (s = (s * 16807) % 2147483647) / 2147483647; })();
      const bound = S(svg, 'path', { fill: 'none', stroke: C.teal, 'stroke-width': 3, 'stroke-dasharray': '10 8', 'stroke-linecap': 'round' });
      const who = label(svg, 'discriminator', C.teal); at(who, [30, 152]);
      const pts = Array.from({ length: 22 }, () => ({ x: 34 + 250 * rnd(), y: 214 + 58 * rnd(), ph: 6.28 * rnd(), el: S(svg, 'path', { stroke: C.teal, 'stroke-width': 2.4, 'stroke-linecap': 'round', fill: 'none' }) }));
      const l1 = label(svg, 'policy', C.teal), l2 = label(svg, 'samples', C.teal); at(l1, [312, 240]); at(l2, [312, 263]);
      robotDot(svg, [150, 302]); const g = gauge(svg, C.teal);
      return (tau) => {
        const w = tau, up = 16 * k01(tau, 1.2, 4);                  // the samples move, and the boundary with them
        const y = (i) => 186 - up * .7 + 9 * Math.sin(1.9 * w + i * 1.7);
        bound.setAttribute('d', `M20 ${y(0)}Q120 ${y(1) - 24} 220 ${y(2) + 4}T412 ${y(3) + 34}`); show(bound, k01(tau, .9, 1.4));
        show(who, k01(tau, 1.1, 1.5));
        pts.forEach((q, i) => { const x = q.x + 5 * Math.sin(1.3 * w + q.ph), yy = q.y - up + 4 * Math.cos(1.7 * w + q.ph);
          q.el.setAttribute('d', `M${x - 5} ${yy - 5}l10 10M${x + 5} ${yy - 5}l-10 10`); show(q.el, k01(tau, .3 + .03 * i, .6 + .03 * i)); });
        show(l1, k01(tau, .8, 1.2)); show(l2, k01(tau, .8, 1.2));
        g.set(.42 + .3 * k01(tau, 1.6, 4) + .06 * Math.sin(2.6 * w), k01(tau, 1.6, 2.2));
      };
    } },
    // SMP: the motion is noised at several levels; the reward is the noise-prediction error of a frozen diffusion model
    smp: { draw(svg) {
      dataBand(svg, true);
      const D = [150, 302], N = [[60, 246], [122, 200], [214, 176]], E = [[86, 196], [152, 152], [254, 146]];
      const noise = N.map(() => arrow(svg, C.grey, { dash: '7 6', width: 2.5, head: 10, gap: 14 }));
      const errs = N.map(() => arrow(svg, C.purple, { width: 3.5, head: 12 }));
      const dots = N.map((n) => S(svg, 'circle', { cx: n[0], cy: n[1], r: 8, fill: C.paper, stroke: C.grey, 'stroke-width': 2.6 }));
      const l1 = label(svg, 'noise-prediction error', C.purple, 'end'); at(l1, [424, 252]);
      robotDot(svg, D); const g = gauge(svg, C.purple);
      return (tau) => {
        const w = tau;
        N.forEach((n, i) => {
          noise[i](D, n, k01(tau, .4 + .2 * i, .9 + .2 * i)); show(dots[i], k01(tau, .8 + .2 * i, 1 + .2 * i));
          const e = [E[i][0] + 5 * Math.sin(2.1 * w + i * 2), E[i][1] + 4 * Math.cos(1.7 * w + i)];   // evaluated independently
          errs[i](mix(n, e, .22), e, k01(tau, 1.5 + .15 * i, 2 + .15 * i));
        });
        show(l1, k01(tau, 1.9, 2.3));
        g.set(.4 + .28 * k01(tau, 2.1, 4) + .05 * Math.sin(2.4 * w + 1), k01(tau, 2.1, 2.7));
      };
    } },
    // FMP: the motion is noised once and carried along the flow to one reference, which the policy tracks; the
    // reference follows the robot's motion and the task condition
    fmp: { draw(svg) {
      dataBand(svg, true);
      const D0 = [150, 302];
      const noise = arrow(svg, C.grey, { dash: '7 6', width: 2.5, head: 10, gap: 14 });
      const hops = [0, 1, 2, 3].map(() => arrow(svg, C.blue, { width: 3.6, head: 12, gap: 5 }));
      const gap = arrow(svg, C.orange, { dash: '9 7', both: true, gap: 17 });
      const joints = [0, 1, 2].map(() => S(svg, 'circle', { r: 4.5, fill: C.blue }));
      const xs = S(svg, 'circle', { r: 8, fill: C.paper, stroke: C.grey, 'stroke-width': 2.6 });
      const ref = S(svg, 'rect', { width: 24, height: 24, rx: 3, fill: C.paper, stroke: C.blue, 'stroke-width': 3.4 });
      const lRef = label(svg, 'reference', C.blue, 'middle'), lErr = label(svg, 'tracking error', C.orange);
      const lNoise = label(svg, 'add noise', C.grey); at(lNoise, [10, 300]);
      const lFlow1 = label(svg, 'flow', C.blue), lFlow2 = label(svg, 'updates', C.blue); at(lFlow1, [22, 146]); at(lFlow2, [22, 170]);
      const chip = S(svg, 'g');
      S(chip, 'rect', { x: 226, y: 8, width: 198, height: 40, rx: 20, fill: C.blue });
      const icon = S(chip, 'g', { transform: 'translate(238 16)', fill: 'none', stroke: '#fff', 'stroke-width': 1.9, 'stroke-linecap': 'round' });
      S(icon, 'circle', { cx: 12, cy: 12, r: 8.6 }); S(icon, 'circle', { cx: 12, cy: 12, r: 4.4 }); S(icon, 'circle', { cx: 12, cy: 12, r: .9, fill: '#fff' });
      at(label(chip, 'task condition', '#fff'), [270, 35]);
      chip.style.transformBox = 'view-box'; chip.style.transformOrigin = '325px 28px';
      const robot = robotDot(svg, D0);
      return (tau) => {
        const move = smooth(clamp((tau - 3.0) / .9)) - .6 * smooth(clamp((tau - 4.0) / .8));   // the robot moves on
        const cond = smooth(clamp((tau - 5.5) / .9));                                          // the condition changes
        const d = [D0[0] + 54 * move, D0[1] - 6 * move], n = [d[0] - 78, d[1] - 62];
        const T = quad(BAND[0], BAND[1], BAND[2], .47 + .13 * move + .24 * cond), c = [n[0] + 44 + 30 * cond, T[1] + 56];
        robot.set(d);
        noise(d, n, k01(tau, .4, .9)); xs.setAttribute('cx', n[0]); xs.setAttribute('cy', n[1]); show(xs, k01(tau, .8, 1)); show(lNoise, k01(tau, .5, .9));
        const P = [0, .25, .5, .75, 1].map((u) => quad(n, c, T, u));
        hops.forEach((h, i) => h(P[i], P[i + 1], k01(tau, 1.0 + .3 * i, 1.3 + .3 * i)));
        joints.forEach((j, i) => { j.setAttribute('cx', P[i + 1][0]); j.setAttribute('cy', P[i + 1][1]); show(j, k01(tau, 1.25 + .3 * i, 1.35 + .3 * i)); });
        show(lFlow1, k01(tau, 1.2, 1.6)); show(lFlow2, k01(tau, 1.2, 1.6));
        ref.setAttribute('x', T[0] - 12); ref.setAttribute('y', T[1] - 12); show(ref, clamp((tau - 2.2) / .14));
        at(lRef, T, 0, -22); show(lRef, k01(tau, 2.3, 2.7));
        gap(d, T, k01(tau, 2.5, 3.0)); at(lErr, mix(d, T, .45), 16, 6); show(lErr, k01(tau, 2.8, 3.2));
        const cp = clamp((tau - 5.0) / .4); show(chip, clamp(cp * 2.5)); chip.style.transform = `scale(${.84 + .16 * back(cp)})`;
      };
    } },
  };

  const root = document.querySelector('[data-priors]');
  if (!root) return;
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  const cards = [...root.querySelectorAll('svg[data-diagram]')].map((svg) => ({ svg, update: DIAGRAM[svg.dataset.diagram].draw(svg) }));
  const LEN = 7.2, HOLD = 3.2, FADE = .45, CYCLE = LEN + HOLD;   // all four play together, hold, fade and start again
  cards.forEach((c) => c.update(LEN));
  if (reduce) return;
  let raf = 0, t0 = 0;
  const tick = (now) => {
    const t = ((now - t0) / 1000) % CYCLE;
    for (const c of cards) {
      c.update(Math.min(t, LEN));
      c.svg.style.opacity = Math.min(1, t / FADE, (CYCLE - t) / FADE);
    }
    raf = requestAnimationFrame(tick);
  };
  // only while the row is on screen; every visit starts at the beginning
  new IntersectionObserver((entries) => {
    const on = entries.some((e) => e.isIntersecting);
    if (on && !raf) { t0 = performance.now(); raf = requestAnimationFrame(tick); }
    if (!on && raf) { cancelAnimationFrame(raf); raf = 0; }
  }, { threshold: 0.05 }).observe(root);
})();
