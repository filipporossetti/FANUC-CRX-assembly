// Live 3D view of the CRX-10iA from its real meshes (crx_description, Apache-2.0, see crx10ia/LICENSE).
// Joint chain from the URDF. FANUC J3 is measured from the horizontal, so the URDF joint 3 is J2 + J3
// (checked against the controller: the flange-to-tool offset comes out 190 mm in every pose).
import * as THREE from "three";
import { STLLoader } from "./three/STLLoader.js";
import { OrbitControls } from "./three/OrbitControls.js";
import { CSS2DRenderer, CSS2DObject } from "./three/CSS2DRenderer.js";

const CHAIN = [  // [origin xyz (m), axis] per joint, parent -> child
  [[0, 0, 0.1277], [0, 0, 1]],
  [[0, 0, 0.1173], [0, 1, 0]],
  [[0, 0, 0.540], [0, -1, 0]],
  [[0.540, 0, 0], [-1, 0, 0]],
  [[0, -0.150, 0], [0, -1, 0]],
  [[0.160, 0, 0], [-1, 0, 0]],
];
const WORLD_Z = 0.245;         // FANUC world origin above the robot base (J2 axis height)
const TABLE_Z = -0.1669;       // table surface in FANUC world (tool point touching it)
const PLATE = { x: [-0.405, 0.410], y: [-0.860, -0.320] };   // table plate (around the hole grid)

export function mount(el) {
  const W = () => el.clientWidth, H = () => el.clientHeight;
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
  renderer.setSize(W(), H());
  el.appendChild(renderer.domElement);
  el.style.position = "relative";
  const labels = new CSS2DRenderer();
  labels.setSize(W(), H());
  Object.assign(labels.domElement.style, { position: "absolute", inset: "0", pointerEvents: "none" });
  el.appendChild(labels.domElement);

  const scene = new THREE.Scene();
  const cam = new THREE.PerspectiveCamera(35, W() / H(), 0.05, 20);
  const tags = [];
  cam.up.set(0, 0, 1);
  cam.position.set(2.2, 1.2, 1.8);
  const ctl = new OrbitControls(cam, renderer.domElement);
  ctl.target.set(0, -0.35, 0.62);
  ctl.enableDamping = true;
  ctl.update();

  scene.add(new THREE.HemisphereLight(0xffffff, 0x9aa3b5, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(2, 1.5, 3);
  scene.add(sun);

  // table plate with its hole grid
  const tw = PLATE.x[1] - PLATE.x[0], td = PLATE.y[1] - PLATE.y[0];
  const plate = new THREE.Mesh(new THREE.BoxGeometry(tw, -td, 0.012),
    new THREE.MeshStandardMaterial({ color: 0xdfe3ea, roughness: 0.85 }));
  plate.position.set((PLATE.x[0] + PLATE.x[1]) / 2, (PLATE.y[0] + PLATE.y[1]) / 2, WORLD_Z + TABLE_Z - 0.006);
  scene.add(plate);
  const holeMat = new THREE.MeshBasicMaterial({ color: 0x4a5160 });
  const holeGeo = new THREE.CircleGeometry(0.004, 10);
  for (let i = 0; i < 16; i++) for (let j = 0; j < 9; j++) {
    const h = new THREE.Mesh(holeGeo, holeMat);
    h.position.set(-0.3744 + 0.05026 * i - 0.000587 * j, -0.3501 - 0.000283 * i - 0.05951 * j, WORLD_Z + TABLE_Z + 0.0005);
    scene.add(h);
  }
  const grid = new THREE.GridHelper(3, 30, 0xd5d9e1, 0xe4e7ed);
  grid.rotation.x = Math.PI / 2;
  scene.add(grid);

  // the robot: base + 6 links, each a group placed by the joint chain
  const white = new THREE.MeshStandardMaterial({ color: 0xf2f3f5, roughness: 0.45, metalness: 0.05 });
  const green = new THREE.MeshStandardMaterial({ color: 0x35b16a, roughness: 0.5 });
  const dark = new THREE.MeshStandardMaterial({ color: 0x2b3038, roughness: 0.6 });
  const base = new THREE.Group();
  scene.add(base);
  const joints = [], frames = [];
  let parent = base;
  CHAIN.forEach(([o, a]) => {
    const pos = new THREE.Group();
    pos.position.set(...o);
    const j = new THREE.Group();
    j.userData.axis = new THREE.Vector3(...a);
    pos.add(j);
    parent.add(pos);
    joints.push(j);
    frames.push(pos);
    const w = document.createElement("div");
    const d = document.createElement("div");
    w.appendChild(d);
    d.className = "jtag";
    d.style.transform = ["translate(16px,6px)", "translate(16px,-14px)", "translate(16px,-8px)",
                         "translate(-75%,16px)", "translate(16px,-26px)", "translate(16px,8px)"][joints.length - 1];
    const tag = new CSS2DObject(w);
    j.add(tag);
    tags.push(d);
    parent = j;
  });

  // joint markers (axis) and angle arcs: the green sector goes from the joint's zero to its angle.
  // FANUC J3 is measured from the horizontal, so its arc sits in a frame that undoes J2.
  const REF = [[1, 0, 0], [0, 0, 1], [1, 0, 0], [0, 0, 1], [1, 0, 0], [0, 0, 1]];   // link direction at 0°
  const RAD = [0.22, 0.2, 0.19, 0.15, 0.14, 0.12];
  const arcMat = new THREE.MeshBasicMaterial({ color: 0x2e9e5b, transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthTest: false });
  const edgeMat = new THREE.LineBasicMaterial({ color: 0x1f7a44, depthTest: false });
  const zeroMat = new THREE.LineBasicMaterial({ color: 0x8c94a5, depthTest: false });
  const axisMat = new THREE.MeshBasicMaterial({ color: 0x1532ef, depthTest: false, transparent: true, opacity: 0.85 });
  const arcs = frames.map((pos, i) => {
    const axis = new THREE.Vector3(...CHAIN[i][1]), ref = new THREE.Vector3(...REF[i]);
    const holder = new THREE.Group();              // the J3 holder is turned back by J2 in set()
    pos.add(holder);
    const g = new THREE.Group();
    g.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(ref, axis.clone().cross(ref), axis));
    holder.add(g);
    const marker = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.07, 12), axisMat);
    marker.rotation.x = Math.PI / 2; marker.renderOrder = 10; g.add(marker);   // joint axis (local Z)
    const dot = new THREE.Mesh(new THREE.SphereGeometry(0.013, 14, 10), axisMat);
    dot.renderOrder = 10; g.add(dot);
    const zero = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(RAD[i], 0, 0)]), zeroMat);
    zero.renderOrder = 9; g.add(zero);
    const fill = new THREE.Mesh(new THREE.BufferGeometry(), arcMat); fill.renderOrder = 8; g.add(fill);
    const edge = new THREE.Line(new THREE.BufferGeometry(), edgeMat); edge.renderOrder = 9; g.add(edge);
    return { holder, fill, edge, r: RAD[i] };
  });
  function setArc(a, ang) {
    a.fill.geometry.dispose(); a.edge.geometry.dispose();
    const len = Math.abs(ang) < 1e-4 ? 1e-4 : Math.abs(ang), start = ang < 0 ? ang : 0;
    a.fill.geometry = new THREE.CircleGeometry(a.r, 48, start, len);
    const pts = [new THREE.Vector3()];
    for (let k = 0; k <= 48; k++) { const t = start + len * k / 48; pts.push(new THREE.Vector3(a.r * Math.cos(t), a.r * Math.sin(t), 0)); }
    pts.push(new THREE.Vector3());
    a.edge.geometry = new THREE.BufferGeometry().setFromPoints(ang < 0 ? pts.reverse() : pts);
  }

  // gripper and wrist camera on the flange (link 6: +X out of the flange, camera looks along -Y)
  const tool = new THREE.Group();
  joints[5].add(tool);
  const body = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.032, 0.11, 24), dark);
  body.rotation.z = -Math.PI / 2; body.position.x = 0.055; tool.add(body);
  for (const s of [-1, 1]) {
    const jaw = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.016, 0.012), dark);
    jaw.position.set(0.15, 0, s * 0.012); tool.add(jaw);
  }
  const camBox = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.03, 0.035), new THREE.MeshStandardMaterial({ color: 0x1532ef, roughness: 0.5 }));
  camBox.position.set(0.06, -0.05, 0); tool.add(camBox);
  const tip = new THREE.Mesh(new THREE.SphereGeometry(0.006, 12, 8), new THREE.MeshBasicMaterial({ color: 0xe5484d }));
  tip.position.x = 0.19; tool.add(tip);   // tool point (pad tips)

  const loader = new STLLoader();
  const files = ["link_base", "link_1", "link_2", "link_3", "link_4", "link_5", "link_6"];
  let loaded = 0;
  files.forEach((f, k) => loader.load(`/static/crx10ia/${f}.stl`, geo => {
    geo.computeVertexNormals();
    const mat = k === 0 ? dark : (k === 6 ? dark : white);
    const m = new THREE.Mesh(geo, mat);
    m.scale.setScalar(0.001);
    (k === 0 ? base : joints[k - 1]).add(m);
    loaded++;
    dirty = true;
  }));

  let dirty = true;
  function set(js) {
    if (!js || js.length < 6) return;
    const r = js.map(v => v * Math.PI / 180);
    const q = [r[0], r[1], r[1] + r[2], r[3], r[4], r[5]];
    joints.forEach((j, i) => j.quaternion.setFromAxisAngle(j.userData.axis, q[i]));
    arcs[2].holder.quaternion.setFromAxisAngle(new THREE.Vector3(0, -1, 0), r[1]);   // J3 from the horizontal
    arcs.forEach((a, i) => setArc(a, r[i]));
    tags.forEach((d, i) => { d.innerHTML = `<span>J${i + 1}</span>${js[i].toFixed(1)}°`; });
    dirty = true;
  }
  ctl.addEventListener("change", () => { dirty = true; });
  new ResizeObserver(() => {
    renderer.setSize(W(), H()); labels.setSize(W(), H()); cam.aspect = W() / H(); cam.updateProjectionMatrix(); dirty = true;
  }).observe(el);
  (function loop() {
    requestAnimationFrame(loop);
    ctl.update();
    if (dirty) { renderer.render(scene, cam); labels.render(scene, cam); dirty = false; }
  })();
  return { set };
}
