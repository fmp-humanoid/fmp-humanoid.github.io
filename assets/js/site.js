// FMP project page: lazy autoplaying clips, scroll reveal, synced comparison tabs, the demo launcher, BibTeX copy.
const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;

// Clips load when they come near the viewport and play only while visible (muted, looped, inline).
const vids = [...document.querySelectorAll('video[data-src]')];
const vio = new IntersectionObserver((entries) => {
  for (const e of entries) {
    const v = e.target;
    if (e.isIntersecting) {
      if (!v.src) { v.src = v.dataset.src; v.load(); }
      if (!reduce && !v.dataset.user) v.play().catch(() => {});
    } else if (!v.paused) v.pause();
  }
}, { rootMargin: '300px 0px' });
vids.forEach((v) => { v.muted = true; v.loop = true; v.playsInline = true; vio.observe(v); });

// The narrated video (with sound): the poster and a play button until it is started, the native controls while it
// plays, and the poster again when it has ended. Nothing is downloaded before the first click.
const film = document.querySelector('.film');
if (film) {
  const fv = film.querySelector('video');
  const on = () => { film.classList.add('playing'); fv.controls = true; };
  const start = () => { on(); fv.play().catch(() => {}); fv.focus({ preventScroll: true }); };
  fv.controls = false;
  film.querySelector('.film-play').addEventListener('click', start);
  fv.addEventListener('click', () => { if (!fv.controls) start(); });
  fv.addEventListener('play', on);
  fv.addEventListener('ended', () => { fv.controls = false; film.classList.remove('playing'); fv.load(); });
}

// play / pause button on each clip
document.querySelectorAll('.vid').forEach((box) => {
  const v = box.querySelector('video');
  if (!v) return;
  const b = document.createElement('button');
  b.className = 'ctl';
  b.type = 'button';
  const icon = () => {
    b.innerHTML = v.paused
      ? '<svg width="12" height="14" viewBox="0 0 12 14" fill="currentColor"><path d="M1 1v12l10-6z"/></svg>'
      : '<svg width="12" height="14" viewBox="0 0 12 14" fill="currentColor"><rect x="1" y="1" width="3.5" height="12" rx="1"/><rect x="7.5" y="1" width="3.5" height="12" rx="1"/></svg>';
    b.setAttribute('aria-label', v.paused ? 'Play' : 'Pause');
  };
  b.addEventListener('click', () => { if (v.paused) { delete v.dataset.user; v.play(); } else { v.dataset.user = '1'; v.pause(); } });
  v.addEventListener('play', icon); v.addEventListener('pause', icon);
  icon();
  box.appendChild(b);
});

// Step captions: a clip made of equal-length segments (data-step-s seconds each) shows the current segment's label.
document.querySelectorAll('video[data-steps]').forEach((v) => {
  const labels = v.dataset.steps.split('|'), seg = +v.dataset.stepS;
  const el = document.createElement('span');
  el.className = 'step';
  v.parentElement.appendChild(el);
  const show = () => { el.textContent = labels[Math.min(Math.floor(v.currentTime / seg + 1e-3), labels.length - 1)]; };
  show();
  if ('requestVideoFrameCallback' in v) { const tick = () => { show(); v.requestVideoFrameCallback(tick); }; v.requestVideoFrameCallback(tick); }
  else v.addEventListener('timeupdate', show);
  v.addEventListener('seeked', show);
});

// Comparison tabs: swap the clip of every figure in the group, keeping the playback time (the arms of a comparison
// replay the same seeded command sequence, so the same instant shows the same command).
document.querySelectorAll('[data-tabs]').forEach((bar) => {
  const group = bar.dataset.tabs;
  bar.querySelectorAll('button').forEach((btn) => btn.addEventListener('click', () => {
    bar.querySelectorAll('button').forEach((x) => x.setAttribute('aria-selected', String(x === btn)));
    document.querySelectorAll(`[data-group="${group}"]`).forEach((fig) => {
      const v = fig.querySelector('video');
      const key = btn.dataset.key;
      const src = fig.dataset[`src${key}`] ?? v.dataset.src.replace(/_[a-z]+\.mp4$/, `_${key}.mp4`);
      const t = v.currentTime;
      v.dataset.src = src;
      v.poster = src.replace(/\.mp4$/, '.jpg');
      if (v.src) { v.src = src; v.addEventListener('loadedmetadata', () => { v.currentTime = t; v.play().catch(() => {}); }, { once: true }); }
      const tag = fig.querySelector('.tag');
      if (tag) { tag.textContent = btn.dataset.label ?? btn.textContent; tag.classList.toggle('ours', key === 'fmp' || key === 'cond'); }
      const cap = fig.querySelector('.cap');
      if (cap && btn.dataset.cap) { cap.innerHTML = btn.dataset.cap; noWidow(cap); }
    });
  }));
});

// Reveal on scroll
document.documentElement.classList.add('js');
const rio = new IntersectionObserver((entries) => {
  for (const e of entries) if (e.isIntersecting) { e.target.classList.add('in'); rio.unobserve(e.target); }
}, { rootMargin: '0px 0px -8% 0px' });
document.querySelectorAll('.rv').forEach((el) => rio.observe(el));

// The live demo loads only on request (≈ 20 MB), inside an iframe that pauses when scrolled away.
const frame = document.querySelector('.demo-frame');
if (frame) {
  const start = () => {
    if (frame.querySelector('iframe')) return;
    const f = document.createElement('iframe');
    f.src = 'demo/?embed=1';
    f.title = 'Live tennis demo';
    f.allow = 'fullscreen';
    frame.querySelector('.start').remove();
    frame.querySelector('.poster')?.remove();
    frame.appendChild(f);
    new IntersectionObserver(([e]) => f.contentWindow?.postMessage(e.isIntersecting ? 'play' : 'pause', '*'), { threshold: 0.15 }).observe(frame);
  };
  frame.querySelector('[data-start]')?.addEventListener('click', start);
  if (location.hash === '#demo-live') start();
}

// The navigation marks the section that is on screen (each link points at a section id).
const navLinks = [...document.querySelectorAll('.nav .links a[href^="#"]')];
const navTargets = navLinks.map((a) => document.querySelector(a.getAttribute('href'))).filter(Boolean);
const spy = new IntersectionObserver((entries) => {
  for (const e of entries) if (e.isIntersecting) navLinks.forEach((a) => {
    if (a.getAttribute('href') === '#' + e.target.id) a.setAttribute('aria-current', 'true'); else a.removeAttribute('aria-current');
  });
}, { rootMargin: '-45% 0px -50% 0px' });
navTargets.forEach((t) => spy.observe(t));
// above the first linked section (hero, highlights) no link is marked
new IntersectionObserver(([e]) => { if (e.isIntersecting) navLinks.forEach((a) => a.removeAttribute('aria-current')); },
  { rootMargin: '-45% 0px -50% 0px' }).observe(document.getElementById('highlights') ?? document.body);

// BibTeX copy
document.querySelectorAll('[data-copy]').forEach((b) => b.addEventListener('click', async () => {
  const text = document.querySelector(b.dataset.copy).innerText.trim();
  try { await navigator.clipboard.writeText(text); b.textContent = 'Copied'; } catch { b.textContent = 'Select and copy'; }
  setTimeout(() => { b.textContent = 'Copy'; }, 1600);
}));

// No single word alone on the last line: tie the last two words of every text block with a no-break space
// (a fallback and complement to CSS text-wrap: pretty). Function declaration, so the tabs above can call it.
function noWidow(el) {
  const walker = document.createTreeWalker(el, NodeFilter.SHOW_TEXT);
  let last = null;
  for (let n = walker.nextNode(); n; n = walker.nextNode()) if (n.nodeValue.trim()) last = n;
  if (!last || el.textContent.trim().split(/\s+/).length < 4) return;
  last.nodeValue = last.nodeValue.replace(/[ \n]+(\S+\s*)$/, '\u00a0$1');
}
document.querySelectorAll('main p, main h2, main .big, main .facts span, main .demo-notes div, main caption').forEach(noWidow);
