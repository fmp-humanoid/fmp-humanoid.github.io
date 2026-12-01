// three.js view of the demo: robot meshes from the compiled MuJoCo model, 0.75-scale court, ball + trail and the
// command markers. Draws the latest physics state each frame (no pose interpolation).
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';
import { toCreasedNormals } from 'three/addons/BufferGeometryUtils.js';

const COURT = (() => {   // the training court: 0.75 × regulation, net plane at x = 4.8 (tools/README)
  const s = 0.75, netX = 4.8;
  return {
    netX, netH: 0.914, half: 11.885 * s, singles: 4.115 * s, doubles: 5.485 * s, service: 6.40 * s,
  };
})();
export { COURT };

const C = {
  shell: 0xeef0f3, joint: 0x2a2c31, racket: 0x1d1d1f, strings: 0xd8e3ea,
  court: 0x3d6fa8, apron: 0x6c8f6a, line: 0xffffff, ball: 0xd7f23c,
  hit: 0x0071e3, land: 0xff9f0a, pred: 0xffffff, aim: 0xff2d55,
};

export class View {
  constructor(canvas, mj, model) {
    this.mj = mj; this.m = model;
    const r = (this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false }));
    r.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    r.outputColorSpace = THREE.SRGBColorSpace;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = 1.05;
    r.shadowMap.enabled = true;
    r.shadowMap.type = THREE.PCFSoftShadowMap;
    const scene = (this.scene = new THREE.Scene());
    scene.background = new THREE.Color(0xdfe7ef);
    scene.fog = new THREE.Fog(0xdfe7ef, 28, 70);
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.05, 200);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.controls.minDistance = 1.2;
    this.controls.maxDistance = 30;
    scene.add(new THREE.HemisphereLight(0xffffff, 0x8a9aa8, 1.35));
    const sun = (this.sun = new THREE.DirectionalLight(0xffffff, 2.2));
    sun.position.set(-3, -5, 9);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -4, right: 4, top: 4, bottom: -4, near: 1, far: 30 });
    sun.shadow.bias = -0.0004;
    scene.add(sun, sun.target);
    this.buildCourt();
    this.buildRobot();
    this.buildMarkers();
    this.follow = new THREE.Vector3(0, 0, 0.8);
    this.camMode = 'broadcast';
  }

  buildCourt() {
    const g = new THREE.Group();
    const flat = (w, h, color, x, y, z = 0) => {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshStandardMaterial({ color, roughness: 0.92 }));
      m.position.set(x, y, z); m.receiveShadow = true; g.add(m); return m;
    };
    const { netX, half, singles, doubles, service } = COURT;
    flat(80, 60, C.apron, netX, 0, -0.002);
    flat(2 * half + 6, 2 * doubles + 4, C.court, netX, 0, -0.001);
    const lw = 0.05 * 0.75;
    const line = (x0, y0, x1, y1) => {
      const len = Math.hypot(x1 - x0, y1 - y0), m = flat(len + lw, lw, C.line, (x0 + x1) / 2, (y0 + y1) / 2, 0.001);
      m.rotation.z = Math.atan2(y1 - y0, x1 - x0);
    };
    for (const s of [-1, 1]) {
      line(netX - half, s * doubles, netX + half, s * doubles);
      line(netX - half, s * singles, netX + half, s * singles);
      line(netX + s * half, -doubles, netX + s * half, doubles);
      line(netX + s * service, -singles, netX + s * service, singles);
    }
    line(netX - service, 0, netX + service, 0);
    // net: translucent mesh panel + white tape, posts at the doubles sidelines
    const netW = 2 * doubles + 0.6;
    const net = new THREE.Mesh(new THREE.PlaneGeometry(netW, COURT.netH),
      new THREE.MeshStandardMaterial({ color: 0x1d1d1f, transparent: true, opacity: 0.38, side: THREE.DoubleSide, roughness: 1 }));
    net.rotation.set(Math.PI / 2, Math.PI / 2, 0);
    net.position.set(netX, 0, COURT.netH / 2);
    g.add(net);
    const tape = new THREE.Mesh(new THREE.BoxGeometry(0.03, netW, 0.05), new THREE.MeshStandardMaterial({ color: 0xffffff }));
    tape.position.set(netX, 0, COURT.netH);
    g.add(tape);
    for (const s of [-1, 1]) {
      const post = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 1.07, 16), new THREE.MeshStandardMaterial({ color: 0x2a2c31 }));
      post.rotation.x = Math.PI / 2; post.position.set(netX, s * netW / 2, 0.535); post.castShadow = true; g.add(post);
    }
    this.scene.add(g);
  }

  buildRobot() {
    const { m } = this;
    const nb = m.nbody;
    this.bodies = [];
    for (let b = 0; b < nb; b++) {
      const grp = new THREE.Group();
      this.scene.add(grp);
      this.bodies.push(grp);
    }
    const vert = m.mesh_vert, face = m.mesh_face;
    const meshCache = new Map();
    const meshGeom = (id) => {
      if (meshCache.has(id)) return meshCache.get(id);
      const va = m.mesh_vertadr[id], vn = m.mesh_vertnum[id], fa = m.mesh_faceadr[id], fn = m.mesh_facenum[id];
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(vert.subarray(3 * va, 3 * (va + vn))), 3));
      geo.setIndex(new THREE.BufferAttribute(new Uint32Array(face.subarray(3 * fa, 3 * (fa + fn))), 1));
      const ng = toCreasedNormals(geo, Math.PI / 5);   // smooth shading, sharp only across edges > 36°
      meshCache.set(id, ng);
      return ng;
    };
    const mat = (rgba) => {
      const dark = rgba[0] < 0.4;
      return new THREE.MeshStandardMaterial({ color: dark ? C.joint : C.shell, roughness: dark ? 0.55 : 0.38, metalness: dark ? 0.1 : 0.05 });
    };
    // visual meshes (group 1); a body without one (the ball hands) shows its collision mesh (group 0) instead
    const hasVisual = new Set();
    for (let i = 0; i < m.ngeom; i++) if (m.geom_type[i] === 7 && m.geom_group[i] === 1) hasVisual.add(m.geom_bodyid[i]);
    for (let i = 0; i < m.ngeom; i++) {
      const type = m.geom_type[i], group = m.geom_group[i], body = m.geom_bodyid[i];
      const rgba = m.geom_rgba.subarray(4 * i, 4 * i + 4);
      let obj = null;
      if (type === 7 && (group === 1 || (group === 0 && !hasVisual.has(body)))) {
        const isRacket = rgba[0] < 0.15;
        obj = new THREE.Mesh(meshGeom(m.geom_dataid[i]), isRacket
          ? new THREE.MeshStandardMaterial({ color: C.racket, roughness: 0.35, metalness: 0.3 }) : mat(rgba));
      } else if (type === 4 && group === 3) {     // racket string bed (the strike ellipse)
        const s = m.geom_size.subarray(3 * i, 3 * i + 3);
        const geo = new THREE.SphereGeometry(1, 40, 12);
        obj = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: C.strings, transparent: true, opacity: 0.55, roughness: 0.8 }));
        obj.scale.set(s[0], s[1] * 0.25, s[2]);
      } else if (type === 2 && body === m.nbody - 1) {   // ball (last body)
        this.ballMesh = new THREE.Mesh(new THREE.SphereGeometry(m.geom_size[3 * i], 24, 16),
          new THREE.MeshStandardMaterial({ color: C.ball, roughness: 0.7, emissive: 0x2a3000 }));
        this.ballMesh.castShadow = true;
        this.scene.add(this.ballMesh);
        continue;
      }
      if (!obj) continue;
      obj.castShadow = true;
      obj.position.fromArray(m.geom_pos.subarray(3 * i, 3 * i + 3));
      const q = m.geom_quat.subarray(4 * i, 4 * i + 4);
      obj.quaternion.set(q[1], q[2], q[3], q[0]);
      this.bodies[body].add(obj);
    }
  }

  buildMarkers() {
    const s = this.scene;
    // commanded contact point (estimator output): a ring + dot
    this.hitMarker = new THREE.Group();
    const ring = new THREE.Mesh(new THREE.TorusGeometry(0.07, 0.008, 8, 40), new THREE.MeshBasicMaterial({ color: C.hit }));
    ring.rotation.y = Math.PI / 2;
    this.hitMarker.add(ring, new THREE.Mesh(new THREE.SphereGeometry(0.012, 12, 8), new THREE.MeshBasicMaterial({ color: C.hit })));
    s.add(this.hitMarker);
    // landing target (command) on the far court: a cross
    this.landMarker = new THREE.Group();
    for (const a of [Math.PI / 4, -Math.PI / 4]) {
      const bar = new THREE.Mesh(new THREE.PlaneGeometry(0.5, 0.07), new THREE.MeshBasicMaterial({ color: C.land }));
      bar.rotation.z = a; bar.position.z = 0.004; this.landMarker.add(bar);
    }
    s.add(this.landMarker);
    // predicted landing of the return: a ring that appears at the strike
    this.predMarker = new THREE.Mesh(new THREE.RingGeometry(0.16, 0.22, 40), new THREE.MeshBasicMaterial({ color: C.pred, transparent: true, opacity: 0.9 }));
    this.predMarker.position.z = 0.005;
    this.predMarker.visible = false;
    s.add(this.predMarker);
    // click-to-aim: the box of reachable hit points, the point under the cursor and the chosen point (pins)
    const pin = (opacity) => {
      const mat = new THREE.MeshBasicMaterial({ color: C.aim, transparent: true, opacity });
      const g = new THREE.Group();
      g.head = new THREE.Mesh(new THREE.SphereGeometry(0.045, 20, 14), mat);
      g.stem = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, 1, 8).rotateX(Math.PI / 2).translate(0, 0, 0.5), mat);
      const foot = new THREE.Mesh(new THREE.RingGeometry(0.07, 0.1, 32), mat);
      foot.position.z = 0.006;
      g.add(g.head, g.stem, foot);
      g.visible = false;
      s.add(g);
      return g;
    };
    this.aimHover = pin(0.45);
    this.aimTarget = pin(0.95);
    this.aim = { on: false, hover: null, target: null };
    this.raycaster = new THREE.Raycaster();
    this.trailN = 40;
    this.trail = [];
    this.trailGeo = new THREE.BufferGeometry();
    this.trailGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * this.trailN), 3));
    this.trailLine = new THREE.Line(this.trailGeo, new THREE.LineBasicMaterial({ color: 0xc6dd2b, transparent: true, opacity: 0.85 }));
    this.trailLine.frustumCulled = false;
    s.add(this.trailLine);
  }

  pushTrail(p, reset = false) {
    if (reset) this.trail = [];
    this.trail.push([p[0], p[1], p[2]]);
    if (this.trail.length > this.trailN) this.trail.shift();
    const a = this.trailGeo.attributes.position.array;
    const n = this.trail.length;
    for (let i = 0; i < this.trailN; i++) {
      const q = this.trail[Math.min(i, n - 1)] || p;
      a[3 * i] = q[0]; a[3 * i + 1] = q[1]; a[3 * i + 2] = q[2];
    }
    this.trailGeo.attributes.position.needsUpdate = true;
    this.trailGeo.setDrawRange(0, n);
  }

  setCamera(mode) { this.camMode = mode; this.snapCam = true; }

  // the box of hit points a click can choose from (world frame), drawn while aiming
  setAimBox(lo, hi, centre) {
    this.aimLo = lo; this.aimHi = hi; this.aimCentre = new THREE.Vector3(...centre);
    const size = [0, 1, 2].map((k) => hi[k] - lo[k]);
    this.aimBox = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(...size)),
      new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.55 }));
    this.aimBox.position.set(...[0, 1, 2].map((k) => (lo[k] + hi[k]) / 2));
    this.aimBox.visible = false;
    this.scene.add(this.aimBox);
  }

  // Screen point → hit point. A click has no depth, so it is read on the vertical plane that faces the camera through
  // the middle of the box (a horizontal plane when looking almost straight down), then clamped into the box:
  // orbit the camera to reach the third axis.
  pick(clientX, clientY) {
    const r = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(((clientX - r.left) / r.width) * 2 - 1, 1 - ((clientY - r.top) / r.height) * 2);
    this.raycaster.setFromCamera(ndc, this.camera);
    const fwd = this.camera.getWorldDirection(new THREE.Vector3());
    const n = Math.abs(fwd.z) > 0.9 ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(fwd.x, fwd.y, 0).normalize();
    const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(n, this.aimCentre);
    const p = this.raycaster.ray.intersectPlane(plane, new THREE.Vector3());
    if (!p) return null;
    return p.toArray().map((x, k) => Math.min(Math.max(x, this.aimLo[k]), this.aimHi[k]));
  }

  update(sim, showMarkers = true) {
    const d = sim.d;
    for (let b = 1; b < this.bodies.length; b++) {
      const g = this.bodies[b];
      g.position.set(d.xpos[3 * b], d.xpos[3 * b + 1], d.xpos[3 * b + 2]);
      g.quaternion.set(d.xquat[4 * b + 1], d.xquat[4 * b + 2], d.xquat[4 * b + 3], d.xquat[4 * b]);
    }
    const bp = sim.abPos;
    const inPlay = !!sim.cycle;
    this.ballMesh.visible = inPlay;
    this.trailLine.visible = inPlay;
    if (inPlay) this.ballMesh.position.set(bp[0], bp[1], bp[2]);
    const armed = sim.estState !== 0;
    this.hitMarker.visible = showMarkers && armed;
    if (armed) {
      this.hitMarker.position.fromArray(sim.hitPos);
      this.hitMarker.rotation.z = Math.atan2(sim.hitDir[1], sim.hitDir[0]);
    }
    this.landMarker.visible = showMarkers && !!sim.cycle;
    this.landMarker.position.set(sim.tLand[0], sim.tLand[1], 0);
    const c = sim.cycle;
    this.predMarker.visible = showMarkers && !!(c && c.struck && c.land && sim.ctrlStep - c.strikeStep < 150);
    if (this.predMarker.visible) this.predMarker.position.set(c.land[0], c.land[1], 0.005);
    const a = this.aim;
    this.aimBox.visible = a.on;
    for (const [g, P] of [[this.aimHover, a.on && a.hover], [this.aimTarget, a.target]]) {
      g.visible = !!P;
      if (!P) continue;
      g.position.set(P[0], P[1], 0);
      g.head.position.z = P[2];
      g.stem.scale.z = P[2];
    }
    // camera: follow the pelvis softly; presets place the eye relative to the court
    const pel = new THREE.Vector3(d.qpos[0], d.qpos[1], 0.85);
    this.follow.lerp(pel, 0.06);
    const delta = this.follow.clone().sub(this.controls.target);
    if (this.snapCam) {
      const eye = {
        broadcast: new THREE.Vector3(-5.2, -1.4, 2.6),
        side: new THREE.Vector3(0.6, -5.2, 1.4),
        behind: new THREE.Vector3(-3.0, 0.0, 1.5),
        wide: new THREE.Vector3(-4.0, -9.0, 6.5),
      }[this.camMode];
      this.controls.target.copy(this.follow);
      this.camera.position.copy(this.follow).add(eye);
      this.snapCam = false;
    } else {
      this.controls.target.add(delta);
      this.camera.position.add(delta);
    }
    this.sun.position.set(this.follow.x - 3, this.follow.y - 5, 9);
    this.sun.target.position.copy(this.follow);
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }

  resize(w, h) {
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }
}
