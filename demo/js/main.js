// Demo page: load MuJoCo (WASM), the scene and the policy, then run sim + render in one requestAnimationFrame loop.
import loadMujoco from '../../vendor/mujoco-4.0.1/mujoco.js';
import { TennisSim } from './tennis.js';
import { MLP } from './mlp.js';
import { View, COURT } from './render.js';

const $ = (s) => document.querySelector(s);
const ASSETS = new URL('../assets/', import.meta.url);
const params = new URLSearchParams(location.search);
if (params.has('embed')) document.body.classList.add('embed');

function setProgress(frac, label) {
  $('#bar').style.width = `${Math.round(100 * frac)}%`;
  if (label) $('#loadLabel').textContent = label;
}

async function fetchBytes(url, onBytes) {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`${url}: HTTP ${res.status}`);
  const total = +res.headers.get('content-length') || 0;
  if (!res.body || !total) { const b = new Uint8Array(await res.arrayBuffer()); onBytes?.(b.length); return b; }
  const reader = res.body.getReader();
  const chunks = [];
  let n = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value); n += value.length; onBytes?.(value.length);
  }
  const out = new Uint8Array(n);
  let o = 0;
  for (const c of chunks) { out.set(c, o); o += c.length; }
  return out;
}

async function boot() {
  const t0 = performance.now();
  // expected sizes only drive the progress bar
  const expect = { wasm: 11.2e6, meshes: 16.9e6, policy: 1.75e6 };
  const all = expect.wasm + expect.meshes + expect.policy;
  let got = 0;
  const tick = (n) => { got += n; setProgress(Math.min(got / all, 0.99)); };
  setProgress(0.01, 'Loading the physics engine…');
  const wasmUrl = new URL('../../vendor/mujoco-4.0.1/mujoco.wasm', import.meta.url);
  const wasmBytes = await fetchBytes(wasmUrl, tick);
  const mj = await loadMujoco({ wasmBinary: wasmBytes.buffer });
  setProgress(got / all, 'Loading the robot…');
  const manifest = await (await fetch(new URL('scene/manifest.json', ASSETS))).json();
  mj.FS.mkdir('/w'); mj.FS.mkdir('/w/assets');
  await Promise.all(manifest.assets.map(async (f) => {
    mj.FS.writeFile(`/w/assets/${f}`, await fetchBytes(new URL(`scene/assets/${f}`, ASSETS), tick));
  }));
  mj.FS.writeFile('/w/scene.xml', await (await fetch(new URL('scene/scene.xml', ASSETS))).text());
  const model = mj.MjModel.from_xml_path('/w/scene.xml');
  const data = new mj.MjData(model);
  setProgress(got / all, 'Loading the policy…');
  const [cfg, spec, weights] = await Promise.all([
    fetch(new URL('config.json', ASSETS)).then((r) => r.json()),
    fetch(new URL('policy.json', ASSETS)).then((r) => r.json()),
    fetchBytes(new URL('policy.bin', ASSETS), tick),
  ]);
  const mlp = new MLP(weights.buffer, spec);
  const sim = new TennisSim(mj, model, data, cfg, (Date.now() & 0xffff) + 1);
  const view = new View($('#c'), mj, model);
  setProgress(1, 'Ready');
  console.info(`[demo] loaded in ${((performance.now() - t0) / 1000).toFixed(1)} s`);
  return { mj, sim, view, mlp };
}

function main({ sim, view, mlp }) {
  const ui = {
    speed: 1, feed: 'random', markers: true, cam: 'broadcast',
    stats: { balls: 0, returned: 0, onTarget: 0, inCourt: 0 }, seen: 0, fallAt: null, paused: false,
    aim: false, aimCmd: null,
  };
  const startPose = () => {
    const keep = sim.cycles;
    sim.reset(0, [-0.3, 0]);
    sim.cycles = keep;
    view.setCamera(ui.cam);
  };
  startPose();

  // ---------------------------------------------------------------- controls
  const seg = (sel, key, fn) => {
    document.querySelectorAll(`${sel} button`).forEach((b) => b.addEventListener('click', () => {
      document.querySelectorAll(`${sel} button`).forEach((x) => x.setAttribute('aria-pressed', String(x === b)));
      fn(b.dataset[key]);
    }));
  };
  // One ball: stop any continuous feed and serve a single forehand / backhand. Continuous feed: serve again after every
  // follow-through, all forehands, all backhands, or random (the training distribution of hit points).
  const NAME = { forehand: 'Forehand', backhand: 'Backhand', random: 'Random' };
  const command = (kind) => (kind === 'random' ? sim.sampleCommand() : sim.strokeCommand(kind === 'backhand'));
  const setFeed = (kind) => {
    ui.feed = kind;
    sim.auto = !!kind;
    sim.feed = kind ? () => command(kind) : null;
    document.querySelectorAll('#feed button').forEach((x) => x.setAttribute('aria-pressed', String(x.dataset.feed === kind)));
    if (kind && sim.idle && !sim.pending) sim.serve(command(kind));
  };
  // Click to aim: the third one-ball option. While it is on, a click (not a drag, which orbits the camera) on the
  // scene picks a hit point in the box and serves one ball through it.
  view.setAimBox(sim.est.boxLo, sim.est.boxHi, sim.p.hit_box_target);
  const setAim = (on) => {
    ui.aim = view.aim.on = on;
    view.aim.hover = null;
    $('#aim').setAttribute('aria-pressed', String(on));
    document.body.classList.toggle('aiming', on);
  };
  $('#aim').addEventListener('click', () => {
    setAim(!ui.aim);
    if (ui.aim) setFeed(null);
    toast(ui.aim ? 'Click a point in the box: the next ball goes there' : 'Aiming off');
  });
  const canvas = $('#c');
  let tap = null;
  canvas.addEventListener('pointerdown', (e) => { tap = e.isPrimary ? { x: e.clientX, y: e.clientY, t: e.timeStamp } : null; });
  canvas.addEventListener('pointermove', (e) => {
    if (ui.aim && e.pointerType === 'mouse') view.aim.hover = e.buttons ? null : view.pick(e.clientX, e.clientY);
  });
  canvas.addEventListener('pointerleave', () => { view.aim.hover = null; });
  canvas.addEventListener('pointercancel', () => { tap = null; });
  canvas.addEventListener('pointerup', (e) => {
    const t = tap;
    tap = null;
    if (!ui.aim || !t || Math.hypot(e.clientX - t.x, e.clientY - t.y) > 6 || e.timeStamp - t.t > 500) return;
    const P = view.pick(e.clientX, e.clientY);
    if (!P) return;
    ui.aimCmd = sim.aimCommand(P);
    sim.serve(ui.aimCmd);
    toast('Ball on its way to your point');
  });
  document.querySelectorAll('[data-one]').forEach((b) => b.addEventListener('click', () => {
    setAim(false);
    setFeed(null);
    sim.serve(command(b.dataset.one));
    toast(`One ${b.dataset.one} ball on its way`);
  }));
  document.querySelectorAll('[data-feed]').forEach((b) => b.addEventListener('click', () => {
    const kind = ui.feed === b.dataset.feed ? null : b.dataset.feed;
    if (kind) setAim(false);
    setFeed(kind);
    toast(kind ? `Continuous feed: ${NAME[kind].toLowerCase()}` : 'Feed stopped');
  }));
  seg('#speed', 'speed', (v) => { ui.speed = +v; });
  seg('#cam', 'cam', (v) => { ui.cam = v; view.setCamera(v); });
  setFeed(ui.feed);
  $('#reset').addEventListener('click', () => { startPose(); setFeed(ui.feed); toast('Reset'); });
  $('#markers').addEventListener('click', () => {
    ui.markers = !ui.markers; $('#markers').setAttribute('aria-pressed', String(ui.markers));
    $('#legend').hidden = !ui.markers;
  });
  document.addEventListener('visibilitychange', () => { ui.paused = document.hidden; last = performance.now(); });
  window.addEventListener('message', (e) => { if (e.data === 'pause') ui.paused = true; if (e.data === 'play') { ui.paused = false; last = performance.now(); } });

  let toastTimer = null;
  function toast(text, kind = '') {
    const t = $('#toast');
    t.textContent = text; t.className = `toast show ${kind}`;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { t.className = 'toast'; }, 2200);
  }

  const STATE = ['Ready', 'Tracking the ball', 'Swinging'];
  function hud(rate) {
    const s = ui.stats;
    $('#sBalls').textContent = s.balls;
    $('#sRet').textContent = s.returned;
    $('#sOver').textContent = s.onTarget;
    $('#sIn').textContent = s.inCourt;
    $('#state').textContent = STATE[sim.estState];
    $('#state').dataset.s = sim.estState;
    const t = sim.estState === 0 ? '' : `${Math.max(sim.t2hit, 0).toFixed(2)} s to contact`;
    $('#t2hit').textContent = t;
    if (rate !== null) $('#rate').textContent = `${rate.toFixed(2)}× real time`;
  }

  function onCycleEvents() {
    // finished balls: a cycle is final once the next one has begun or its follow-through has passed
    while (ui.seen < sim.cycles.length) {
      const c = sim.cycles[ui.seen];
      const done = c !== sim.cycle || sim.sched <= sim.floorT;
      if (!done) break;
      ui.seen++;
      ui.stats.balls++;
      if (c.struck) {
        ui.stats.returned++;
        const [lx, ly] = c.land;
        const miss = Math.hypot(lx - c.cmd.tLand[0], ly - c.cmd.tLand[1]);
        if (c.cleared && miss < 1) ui.stats.onTarget++;
        const inside = c.cleared && lx > COURT.netX && lx < COURT.netX + COURT.half && Math.abs(ly) < COURT.singles;
        if (inside) ui.stats.inCourt++;
        const off = c.cmd.exact && c.contact ? ` · ${Math.hypot(...c.contact.map((x, k) => x - c.cmd.P[k])).toFixed(2)} m from your point` : '';
        const stroke = (c.face < 0 ? 'Forehand' : 'Backhand') + off;
        toast(`${stroke} · ${!c.cleared ? 'into the net' : `lands ${miss.toFixed(1)} m from the target${inside ? '' : ', out'}`}`, inside ? 'good' : '');
      } else {
        toast('Missed');
      }
    }
  }

  // ---------------------------------------------------------------- loop
  let last = performance.now(), acc = 0, rateT = last, rateSim = 0, lastStrike = -1;
  const ro = new ResizeObserver(() => {
    const c = $('#c');
    view.resize(c.clientWidth, c.clientHeight);
  });
  ro.observe($('#c'));
  // the dock wraps onto two lines on narrow screens: the toast and the legend sit just above it
  new ResizeObserver(([e]) => document.body.style.setProperty('--dock-h', `${e.target.offsetHeight}px`)).observe($('.dock'));
  function frame(now) {
    requestAnimationFrame(frame);
    const wall = Math.min((now - last) / 1000, 0.1);
    last = now;
    if (ui.paused) return;
    acc += wall * ui.speed;
    let n = 0;
    const maxSteps = 4;   // a slow device runs slower than real time instead of falling behind
    while (acc >= sim.ctrlDt && n < maxSteps) {
      if (ui.fallAt !== null) {
        if (sim.ctrlStep - ui.fallAt > 40) { ui.fallAt = null; startPose(); setFeed(ui.feed); }
        else { acc -= sim.ctrlDt; n++; continue; }
      }
      const prev = sim.cycle;
      sim.advance(mlp.run(sim.policyInput()));
      if (sim.cycle !== prev) view.pushTrail(sim.abPos, true);
      else view.pushTrail(sim.abPos);
      if (sim.cycle?.struck && sim.cycle.strikeStep !== lastStrike) lastStrike = sim.cycle.strikeStep;
      if (sim.fell && ui.fallAt === null) { ui.fallAt = sim.ctrlStep; toast('The robot fell — resetting'); }
      acc -= sim.ctrlDt; n++; rateSim += sim.ctrlDt;
    }
    if (n === maxSteps) acc = Math.min(acc, sim.ctrlDt);
    onCycleEvents();
    const a = ui.aimCmd;   // the chosen point stays marked until its ball has been played
    view.aim.target = a && (sim.pending === a || (sim.cycle?.cmd === a && sim.sched > sim.floorT)) ? a.P : null;
    view.update(sim, ui.markers);
    let rate = null;
    if (now - rateT > 1000) { rate = rateSim / ((now - rateT) / 1000); rateT = now; rateSim = 0; }
    hud(rate);
  }
  requestAnimationFrame(frame);
  $('#loader').classList.add('done');
}

boot().then(main).catch((e) => {
  console.error(e);
  $('#loadLabel').textContent = `Could not start the demo: ${e.message}`;
  $('#loader').classList.add('error');
});
