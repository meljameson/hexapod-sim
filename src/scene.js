// three.js view. World (x fwd, y left, z up, inches) maps to three.js (x, y up, z = −y) in feet.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { CSS2DRenderer, CSS2DObject } from 'three/addons/renderers/CSS2DRenderer.js';
import { machinePose } from './machine.js';
import { m3 } from './hexapod.js';

const FT = 1 / 12;
const T = (p) => new THREE.Vector3(p[0] * FT, p[2] * FT, -p[1] * FT);
const Tdir = (d) => new THREE.Vector3(d[0], d[2], -d[1]);
const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const INSET = 0.36;   // inset height as a fraction of the viewport
// Starting camera offset from the entry point, in ft (back, up, toward the viewer).
// Scale it to start further out or closer in.
const START_VIEW = new THREE.Vector3(-8, 4, 12).multiplyScalar(1.8);

export function createScene(host) {
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));   // phones report 3; 2 looks the same and renders far faster
  host.appendChild(renderer.domElement);
  const labels = new CSS2DRenderer();
  labels.domElement.className = 'scene-labels';
  host.appendChild(labels.domElement);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 2000);
  camera.layers.enable(1);
  const inset = new THREE.PerspectiveCamera(30, 1, 0.05, 200);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;

  scene.add(new THREE.HemisphereLight(0xffffff, 0x444444, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(-30, 60, 40);
  scene.add(sun);

  const world = new THREE.Group();     // path-dependent geometry, rebuilt per simulation
  const machine = new THREE.Group();
  scene.add(world, machine);

  const mat = {
    shell: new THREE.MeshStandardMaterial({ color: 0x8f9aa6, metalness: 0.3, roughness: 0.6, side: THREE.DoubleSide }),
    plate: new THREE.MeshStandardMaterial({ color: 0x9aa3ab, metalness: 0.5, roughness: 0.5, side: THREE.DoubleSide }),
    cutter: new THREE.MeshStandardMaterial({ color: 0xb8892e, metalness: 0.4, roughness: 0.5 }),
    tooth: new THREE.MeshStandardMaterial({ color: 0xc03030, roughness: 0.6 }),
    tube: new THREE.MeshStandardMaterial({ color: 0x333333, roughness: 0.9 }),
    pad: new THREE.MeshStandardMaterial({ color: 0xc9a227, metalness: 0.3, roughness: 0.5, side: THREE.DoubleSide }),
    joint: new THREE.MeshStandardMaterial({ color: 0xdddddd, metalness: 0.6, roughness: 0.3 }),
  };

  let sim = null, parts = null, tunnel = null, tunnelDs = 6, follow = true, lastCenter = null, gauge = null;

  // Text label in the main view only (layer 1 is hidden from the hexapod inset).
  function label(text, cls = '') {
    const el = document.createElement('div');
    el.className = `scene-label ${cls}`;
    el.textContent = text;
    const o = new CSS2DObject(el);
    o.layers.set(1);
    return o;
  }
  // Hide main-view labels whose anchor lands inside the inset, so "3 ft deep" etc. don't sit on top of it.
  const _p = new THREE.Vector3();
  function hideLabelsUnderInset(w, h, x, y, iw, ih) {
    scene.traverseVisible((o) => {
      if (!o.isCSS2DObject) return;
      o.getWorldPosition(_p).project(camera);
      const sx = (_p.x + 1) / 2 * w, sy = (1 - _p.y) / 2 * h;
      const under = sx > x - 30 && sx < x + iw + 30 && sy > y - 10 && sy < y + ih + 10;
      o.element.style.visibility = under ? 'hidden' : '';
    });
  }
  function line(points, color, dashed = false) {
    const g = new THREE.BufferGeometry().setFromPoints(points);
    const m = dashed
      ? new THREE.LineDashedMaterial({ color, dashSize: 0.25, gapSize: 0.2, transparent: true, opacity: 0.8 })
      : new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.8 });
    const l = new THREE.Line(g, m);
    if (dashed) l.computeLineDistances();
    l.layers.set(1);
    return l;
  }

  // Scale references: distance stakes on the surface, depth lines beside the bore,
  // and a live surface-to-cutterhead depth gauge.
  function buildScale() {
    const path = sim.path;
    const ink = new THREE.Color(css('--text-secondary'));
    const faint = new THREE.Color(css('--text-muted'));
    const x0 = path.poseAt(path.entryS).x * FT, x1 = path.poseAt(path.exitS).x * FT;
    const near = 2.2;                    // ft toward the default camera, clear of the bore

    for (let d = 0; d <= x1 - x0 + 1e-6; d += 10) {
      const x = x0 + d;
      world.add(line([new THREE.Vector3(x, 0, -near), new THREE.Vector3(x, 0, near)], ink));
      world.add(line([new THREE.Vector3(x, 0, near), new THREE.Vector3(x, 0.6, near)], ink));
      const l = label(d === 0 ? '0 ft · entry' : `${d} ft`);
      l.position.set(x, 0.85, near);
      world.add(l);
    }
    const exit = label(`exit · ${(x1 - x0).toFixed(1)} ft`);
    exit.position.set(x1, 1.4, near);
    world.add(exit);

    const maxDepth = Math.ceil(-Math.min(...Array.from({ length: 200 }, (_, i) => path.poseAt(path.length * i / 199).z)) * FT);
    // Depth axis at the entry end: a vertical rule with a labelled tick per foot, and dashed
    // depth lines running the length of the route.
    world.add(line([new THREE.Vector3(x0, 0, near), new THREE.Vector3(x0, -maxDepth, near)], ink));
    for (let dft = 1; dft <= maxDepth; dft++) {
      world.add(line([new THREE.Vector3(x0 - 0.4, -dft, near), new THREE.Vector3(x0, -dft, near)], ink));
      world.add(line([new THREE.Vector3(x0, -dft, near), new THREE.Vector3(x1, -dft, near)], faint, true));
      const l = label(`${dft} ft deep`, 'axis');
      l.position.set(x0 - 0.5, -dft, near);
      l.center.set(1, 0.5);                    // right-align against the axis
      world.add(l);
    }

    const gl = line([new THREE.Vector3(), new THREE.Vector3(0, -1, 0)], new THREE.Color(css('--series-2')));
    const gt = label('', 'gauge');
    world.add(gl, gt);
    gauge = { line: gl, text: gt };
  }

  function cyl(r, len, material, open = false) {
    const g = new THREE.CylinderGeometry(r, r, len, 40, 1, open);
    g.rotateX(Math.PI / 2);            // axis along +Z
    return new THREE.Mesh(g, material);
  }

  function buildMachine() {
    machine.clear();
    const M = sim.cfg.machine;
    const R = M.od / 2 * FT;
    const rear = new THREE.Group(), front = new THREE.Group();
    const rearShell = cyl(R, M.rearLength * FT, mat.shell, true);
    rearShell.position.z = -M.rearLength * FT / 2;
    const frontShell = cyl(R, M.frontLength * FT, mat.shell, true);
    frontShell.position.z = M.frontLength * FT / 2;

    // Cutterhead with cross spokes and teeth.
    const head = new THREE.Group();
    head.position.z = M.frontLength * FT;
    const disc = cyl(23.63 / 2 * FT, 1.5 * FT, mat.cutter);
    head.add(disc);
    for (let k = 0; k < 4; k++) {
      const spoke = new THREE.Mesh(new THREE.BoxGeometry(22 * FT, 2.4 * FT, 1.2 * FT), mat.cutter);
      spoke.rotation.z = k * Math.PI / 4 * 2;
      spoke.position.z = 1.2 * FT;
      head.add(spoke);
      const tooth = new THREE.Mesh(new THREE.BoxGeometry(1.6 * FT, 1.6 * FT, 1.6 * FT), mat.tooth);
      tooth.position.set(Math.cos(k * Math.PI / 2 + Math.PI / 4) * 11.6 * FT, Math.sin(k * Math.PI / 2 + Math.PI / 4) * 11.6 * FT, 1.2 * FT);
      head.add(tooth);
    }
    // Front gripper inner tubes just behind the cutterhead.
    const tubes = [10, 14, 18].map((d) => {
      const m = new THREE.Mesh(new THREE.TorusGeometry(R, 1.5 * FT, 12, 48), mat.tube.clone());
      m.position.z = (M.frontLength - d) * FT;
      front.add(m);
      return m;
    });
    // Rear gripper shells either side, ~1 ft behind the rear plate.
    const pads = [0, Math.PI].map((a) => {
      const g = new THREE.CylinderGeometry(R, R, 30 * FT, 24, 1, true, a - 0.9 + Math.PI / 2, 1.8);
      g.rotateX(Math.PI / 2);
      const m = new THREE.Mesh(g, mat.pad.clone());
      m.position.z = -(14 + 15) * FT;
      rear.add(m);
      return m;
    });

    const preset = sim.cfg.hexapod;
    const rearPlate = new THREE.Mesh(new THREE.CircleGeometry(12 * FT, 48), mat.plate);
    const frontPlate = new THREE.Mesh(new THREE.RingGeometry(8.125 * FT, 11.75 * FT, 48), mat.plate);
    const jointsOf = (plate) => plate.angles.map((a) => {
      const j = new THREE.Mesh(new THREE.SphereGeometry(1.0 * FT, 16, 12), mat.joint);
      j.position.set(plate.radius * Math.cos(a * Math.PI / 180) * FT, plate.radius * Math.sin(a * Math.PI / 180) * FT, 0);
      return j;
    });
    rear.add(rearShell, rearPlate, ...jointsOf(preset.rear));
    front.add(frontShell, frontPlate, head, ...jointsOf(preset.front));

    const legColors = [1, 2, 3, 4, 5, 6].map((k) => new THREE.Color(css(`--series-${k}`)));
    const legs = legColors.map((c) => {
      const g = new THREE.CylinderGeometry(1.3 * FT, 1.3 * FT, 1, 16);
      const m = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: c, roughness: 0.5, metalness: 0.2 }));
      machine.add(m);
      return m;
    });
    machine.add(rear, front);
    parts = { rear, front, legs, legColors, tubes, pads, shells: [rearShell, frontShell] };
    setXray(mat.shell.transparent);
  }

  function buildWorld() {
    world.clear();
    const path = sim.path;
    const pts = [];
    for (let s = 0; s <= path.length; s += tunnelDs) { const p = path.poseAt(s); pts.push(T([p.x, 0, p.z])); }
    const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
      new THREE.LineDashedMaterial({ color: css('--text-muted'), dashSize: 0.5, gapSize: 0.35 }));
    line.computeLineDistances();
    line.layers.set(1);
    world.add(line);

    const bore = [];
    for (let s = path.entryS; s <= path.exitS; s += tunnelDs) { const p = path.poseAt(s); bore.push(T([p.x, 0, p.z])); }
    const curve = new THREE.CatmullRomCurve3(bore);
    const tg = new THREE.TubeGeometry(curve, bore.length - 1, sim.cfg.machine.cutDiameter / 2 * FT, 24, false);
    tunnel = new THREE.Mesh(tg, new THREE.MeshStandardMaterial({
      color: new THREE.Color(css('--soil')), roughness: 1, transparent: true, opacity: 0.22, side: THREE.DoubleSide, depthWrite: false,
    }));
    tunnel.userData.radial = 24;
    tunnel.layers.set(1);              // main view only; the inset looks straight at the hexapod
    world.add(tunnel);

    const a = path.poseAt(0), b = path.poseAt(path.length);
    const len = (b.x - a.x) * FT + 20, cx = (a.x + b.x) / 2 * FT;
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(len, 30), new THREE.MeshStandardMaterial({
      color: 0x6f8f4e, transparent: true, opacity: 0.18, side: THREE.DoubleSide, depthWrite: false,
    }));
    ground.rotation.x = -Math.PI / 2;
    ground.position.set(cx, 0, 0);
    ground.layers.set(1);
    const soil = new THREE.Mesh(new THREE.BoxGeometry(len, 9, 30), new THREE.MeshStandardMaterial({
      color: new THREE.Color(css('--soil')), transparent: true, opacity: 0.08, depthWrite: false,
    }));
    soil.position.set(cx, -4.5, 0);
    soil.layers.set(1);
    world.add(ground, soil);
    buildScale();
  }

  function setXray(on) {
    mat.shell.transparent = on; mat.shell.opacity = on ? 0.18 : 1; mat.shell.depthWrite = !on;
    mat.shell.needsUpdate = true;
  }

  function placeSection(group, frame) {
    const [x, y, z] = [0, 1, 2].map((j) => Tdir(m3.col(frame.R, j)));
    group.matrixAutoUpdate = false;
    group.matrix.makeBasis(x, y, z).setPosition(T(frame.origin));
    group.matrixWorldNeedsUpdate = true;
  }

  const up = new THREE.Vector3(0, 1, 0);
  function update(state, sample) {
    if (!sim) return;
    const st = machinePose(sim.path, sim.hex, sim.cfg.machine, sim.roll, state.sB, state.sP);
    placeSection(parts.rear, st.rear);
    placeSection(parts.front, st.front);
    const Rr = st.rear.R;
    const pulse = 0.5 + 0.5 * Math.sin(performance.now() / 120);
    sim.hex.legs.forEach(({ b, p }, i) => {
      const bw = T(m3.mulV(Rr, b).map((c, k) => c + st.rear.origin[k]));
      const pw = T(m3.mulV(st.front.R, p).map((c, k) => c + st.front.origin[k]));
      const leg = parts.legs[i];
      const d = pw.clone().sub(bw);
      leg.position.copy(bw).addScaledVector(d, 0.5);
      leg.quaternion.setFromUnitVectors(up, d.clone().normalize());
      leg.scale.set(1, d.length(), 1);
      const over = Math.abs(sample.forces[i]) > sim.cfg.actuator.ratedDynamic;
      leg.material.emissive.set(over ? css('--critical') : '#000000');
      leg.material.emissiveIntensity = over ? pulse : 0;
    });
    const good = new THREE.Color(css('--good'));
    for (const t of parts.tubes) {
      t.material.color.set(state.grips.front ? good : new THREE.Color(0x333333));
      t.scale.setScalar(state.grips.front ? 1.03 : 1);
    }
    for (const p of parts.pads) {
      p.material.emissive.set(state.grips.rear ? good : new THREE.Color(0x000000));
      p.material.emissiveIntensity = state.grips.rear ? 0.35 : 0;
      p.scale.set(state.grips.rear ? 1.033 : 1, state.grips.rear ? 1.033 : 1, 1);
    }
    if (tunnel) {
      const segs = Math.max(0, Math.floor((state.sP + sim.cfg.machine.frontLength - sim.path.entryS) / tunnelDs));
      tunnel.geometry.setDrawRange(0, segs * tunnel.userData.radial * 6);
    }
    if (gauge) {
      const zf = m3.col(st.front.R, 2);
      const tip = T(st.front.origin.map((c, k) => c + zf[k] * sim.cfg.machine.frontLength));
      const below = tip.y < -0.05;
      gauge.line.visible = gauge.text.visible = below;
      if (below) {
        gauge.line.geometry.setFromPoints([new THREE.Vector3(tip.x, 0, tip.z), tip]);
        const inches = -tip.y * 12;
        gauge.text.element.textContent = `${(inches / 12).toFixed(1)} ft (${inches.toFixed(0)} in) deep`;
        gauge.text.position.set(tip.x + 0.9, tip.y / 2, tip.z);
      }
    }
    const center = T(st.rear.origin).lerp(T(st.front.origin), 0.5);
    if (follow) {
      if (lastCenter) camera.position.add(center.clone().sub(lastCenter));
      controls.target.copy(center);
    }
    lastCenter = center;
    // Side-on close-up of the hexapod for the inset.
    const side = Tdir(m3.col(Rr, 0));
    inset.position.copy(center).addScaledVector(side, -6.5).add(new THREE.Vector3(0, 0.6, 0));
    inset.lookAt(center);
  }

  let lastInset = '';
  function render() {
    controls.update();
    const w = host.clientWidth, h = host.clientHeight;
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, w, h);
    renderer.setClearColor(new THREE.Color(css('--scene-bg')));
    renderer.clear();
    camera.aspect = w / h; camera.updateProjectionMatrix();
    renderer.render(scene, camera);
    labels.render(scene, camera);
    // On a narrow (phone) viewport the 1.5:1 inset would cover half the scene, so cap its width.
    const iw = Math.round(Math.min(h * INSET * 1.5, w * 0.45)), ih = Math.round(iw / 1.5);
    const x = w - iw - 8, y = h - ih - 8;   // inset rectangle in CSS px, from the top-left
    const key = `${w}x${h}:${iw}`;
    if (key !== lastInset) {
      lastInset = key;
      host.parentElement.style.setProperty('--inset-top', `${y}px`);
      host.parentElement.style.setProperty('--inset-w', `${iw}px`);
    }
    hideLabelsUnderInset(w, h, x, y, iw, ih);
    renderer.setScissorTest(true);
    renderer.setScissor(w - iw - 8, 8, iw, ih);
    renderer.setViewport(w - iw - 8, 8, iw, ih);
    renderer.setClearColor(new THREE.Color(css('--surface-1')));
    renderer.clear();
    inset.aspect = iw / ih; inset.updateProjectionMatrix();
    renderer.render(scene, inset);
  }

  function resize() {
    renderer.setSize(host.clientWidth, host.clientHeight);
    labels.setSize(host.clientWidth, host.clientHeight);
  }
  new ResizeObserver(resize).observe(host);
  resize();
  renderer.autoClear = false;

  return {
    setSim(s) {
      sim = s; buildWorld(); buildMachine(); lastCenter = null;
      const p = s.path.poseAt(s.path.entryS);
      controls.target.copy(T([p.x, 0, p.z]));
      camera.position.copy(controls.target).add(START_VIEW);
    },
    update, render,
    setFollow(on) { follow = on; },
    setXray,
  };
}
