// Digital twin of the 4-DOF arm. Polls /api/pose and draws the arm with
// three.js. Geometry and limits mirror controller/lib/ArmKinematics/ArmConfig.h
// (defaultArmConfig) and controller/lib/ArmKinematics/ToolHead.h (gripper):
// change them here too if the arm is re-measured.
//
// World frame as in the firmware: mm, Z up, origin at the shoulder pivot,
// base yaw 0 = +X, positive toward +Y.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const ARM = {
  l1: 140, // shoulder to elbow
  l2: 155, // elbow to wrist
  tool: { radial: 0, z: -85 }, // gripper: TCP 85 mm below the wrist point
  joints: [
    { name: "J1 Base", min: -70, max: 70 },
    { name: "J2 Shoulder", min: 25, max: 110 },
    { name: "J3 Elbow", min: 5, max: 50 },
    { name: "J4 Wrist", min: -70, max: 70 },
  ],
  home: [0, 67, 32, 0],
};

const POLL_MS = 500;
const STALE_MS = 15000; // no report for this long = offline
const BASE_TOP = -12;   // drawing only: the pedestal ends just below the pivot
const FLOOR_Z = -160;   // drawing only (lowest TCP is about -145): not measured

const rad = THREE.MathUtils.degToRad;

// Same formula as arm::forwardKinematics.
function forwardKinematics(q) {
  const yaw = rad(q[0]), b = rad(q[1]), a = rad(q[2]);
  const r = ARM.l1 * Math.cos(b) + ARM.l2 * Math.cos(a) + ARM.tool.radial;
  return {
    x: r * Math.cos(yaw),
    y: r * Math.sin(yaw),
    z: ARM.l1 * Math.sin(b) - ARM.l2 * Math.sin(a) + ARM.tool.z,
  };
}

// ---------- scene ----------
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const view = document.getElementById("view");
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
view.prepend(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0f1216);
const camera = new THREE.PerspectiveCamera(40, 1, 1, 5000);
camera.position.set(420, -520, 330);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(120, 0, -20);
controls.enableDamping = true;
controls.update();

scene.add(new THREE.HemisphereLight(0xdde6f0, 0x20242a, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(300, -400, 600);
scene.add(sun);

const grid = new THREE.GridHelper(800, 16, 0x3a4350, 0x252b33);
grid.rotation.x = Math.PI / 2; // into the XY plane
grid.position.z = FLOOR_Z;
scene.add(grid);

// Axes at the floor below the origin: X red, Y green, Z blue.
const axes = new THREE.AxesHelper(80);
axes.position.z = FLOOR_Z + 0.5;
scene.add(axes);

const mat = (color, extra = {}) =>
  new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.15, ...extra });
const linkMat = mat(0x4cc2ff);
const jointMat = mat(0xd7dde5);
const baseMat = mat(0x3a4350);

// Pedestal (fixed) and turntable (yaws).
const pedestal = new THREE.Mesh(new THREE.CylinderGeometry(55, 62, BASE_TOP - FLOOR_Z - 14, 40), baseMat);
pedestal.rotation.x = Math.PI / 2;
pedestal.position.z = (FLOOR_Z + BASE_TOP - 14) / 2;
scene.add(pedestal);

const yawGroup = new THREE.Group(); // local +X = radial direction of the arm
scene.add(yawGroup);
const turntable = new THREE.Mesh(new THREE.CylinderGeometry(48, 48, 14, 40), mat(0x5b6573));
turntable.rotation.x = Math.PI / 2;
turntable.position.z = BASE_TOP - 7;
yawGroup.add(turntable);
const bracket = new THREE.Mesh(new THREE.BoxGeometry(30, 44, -BASE_TOP + 8), mat(0x5b6573));
bracket.position.z = BASE_TOP / 2 + 2;
yawGroup.add(bracket);
// Arrow on the turntable showing yaw 0 direction of the arm.
const nose = new THREE.Mesh(new THREE.ConeGeometry(7, 18, 16), mat(0xf0b429));
nose.rotation.z = -Math.PI / 2;
nose.position.set(52, 0, BASE_TOP - 7);
yawGroup.add(nose);

function makeLink(length, w, h) {
  const geo = new THREE.BoxGeometry(length, w, h);
  geo.translate(length / 2, 0, 0); // pivot at one end
  return new THREE.Mesh(geo, linkMat);
}
function makePin(r, len) {
  const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, 24), jointMat);
  return m; // cylinder axis = local Y = joint axis
}

const upperArm = makeLink(ARM.l1, 16, 16);
const forearm = makeLink(ARM.l2, 13, 13);
const shoulderPin = makePin(11, 34);
const elbowPin = makePin(9.5, 28);
const wristPin = makePin(8, 22);
yawGroup.add(upperArm, forearm, shoulderPin, elbowPin, wristPin);

// Parallelogram: the tool stays level, so the wrist head only turns about Z
// (joint 4, 0 = radially outward). It carries the ultrasonic sensor, which
// faces where the arm goes, and the gripper hanging below.
const wristGroup = new THREE.Group();
yawGroup.add(wristGroup);
const wristHub = new THREE.Mesh(new THREE.CylinderGeometry(9, 9, 18, 24), jointMat);
wristHub.rotation.x = Math.PI / 2;
wristGroup.add(wristHub);
const head = new THREE.Mesh(new THREE.BoxGeometry(18, 44, 20), mat(0x2b3440));
head.position.set(16, 0, 0);
wristGroup.add(head);
for (const sy of [-11, 11]) { // the two "eyes" of the ultrasonic sensor
  const eye = new THREE.Mesh(new THREE.CylinderGeometry(7.5, 7.5, 8, 20), mat(0xb8c2cc));
  eye.rotation.z = Math.PI / 2;
  eye.position.set(28, sy, 0);
  wristGroup.add(eye);
}

// Gripper: a post down from the wrist and two fingers ending at the TCP.
const gripMat = mat(0x8a93a0);
const post = new THREE.Mesh(new THREE.BoxGeometry(14, 14, 50), gripMat);
post.position.set(ARM.tool.radial, 0, -25);
wristGroup.add(post);
const palm = new THREE.Mesh(new THREE.BoxGeometry(16, 40, 8), gripMat);
palm.position.set(ARM.tool.radial, 0, -52);
wristGroup.add(palm);
for (const sy of [-13, 13]) {
  const finger = new THREE.Mesh(new THREE.BoxGeometry(10, 5, ARM.tool.z * -1 - 56), gripMat);
  finger.position.set(ARM.tool.radial, sy, (ARM.tool.z - 56) / 2);
  wristGroup.add(finger);
}

// TCP as reported by the ESP32 (world frame) and its trail.
const tcpMarker = new THREE.Mesh(new THREE.SphereGeometry(6, 20, 14), mat(0xf05252, { emissive: 0x401010 }));
scene.add(tcpMarker);
const TRAIL_MAX = 400;
const trailPos = new Float32Array(TRAIL_MAX * 3);
const trailGeo = new THREE.BufferGeometry();
trailGeo.setAttribute("position", new THREE.BufferAttribute(trailPos, 3));
trailGeo.setDrawRange(0, 0);
scene.add(new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xf05252, transparent: true, opacity: 0.55 })));
let trailCount = 0;
function pushTrail(p) {
  if (trailCount > 0) {
    const i = (trailCount - 1) * 3;
    if (Math.hypot(p.x - trailPos[i], p.y - trailPos[i + 1], p.z - trailPos[i + 2]) < 1) return;
  }
  if (trailCount === TRAIL_MAX) {
    trailPos.copyWithin(0, 3);
    trailCount--;
  }
  trailPos.set([p.x, p.y, p.z], trailCount * 3);
  trailCount++;
  trailGeo.setDrawRange(0, trailCount);
  trailGeo.attributes.position.needsUpdate = true;
}

function pose(q) {
  const b = rad(q[1]), a = rad(q[2]);
  yawGroup.rotation.z = rad(q[0]);
  const ex = ARM.l1 * Math.cos(b), ez = ARM.l1 * Math.sin(b);
  const wx = ex + ARM.l2 * Math.cos(a), wz = ez - ARM.l2 * Math.sin(a);
  upperArm.rotation.y = -b;            // +X toward +Z by b
  forearm.position.set(ex, 0, ez);
  forearm.rotation.y = a;              // +X toward -Z by a
  elbowPin.position.set(ex, 0, ez);
  wristPin.position.set(wx, 0, wz);
  wristGroup.position.set(wx, 0, wz);
  wristGroup.rotation.z = rad(q[3]);
}

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h, false);
  renderer.domElement.style.width = w + "px";
  renderer.domElement.style.height = h + "px";
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(view);
resize();

// ---------- panel ----------
const jointsEl = document.getElementById("joints");
const jointUi = ARM.joints.map((j) => {
  const el = document.createElement("div");
  el.className = "joint";
  el.innerHTML = `<div class="row"><span class="name">${j.name}</span><span class="val num">–</span></div>
    <div class="bar"><i></i></div><div class="lim num"><span>${j.min}</span><span>${j.max}</span></div>`;
  jointsEl.append(el);
  return { val: el.querySelector(".val"), tick: el.querySelector("i") };
});
const $ = (id) => document.getElementById(id);
const fmt = (v) => (v >= 0 ? " " : "") + v.toFixed(1);

function showPanel(p) {
  p.q.forEach((v, i) => {
    const j = ARM.joints[i];
    jointUi[i].val.textContent = fmt(v);
    const f = Math.min(1, Math.max(0, (v - j.min) / (j.max - j.min)));
    jointUi[i].tick.style.left = f * 100 + "%";
  });
  $("tx").textContent = p.x.toFixed(1);
  $("ty").textContent = p.y.toFixed(1);
  $("tz").textContent = p.z.toFixed(1);
  const fk = forwardKinematics(p.q);
  $("fkErr").textContent = Math.hypot(fk.x - p.x, fk.y - p.y, fk.z - p.z).toFixed(1) + " mm";
  if (p.uptime_ms != null) {
    const s = Math.floor(p.uptime_ms / 1000);
    $("uptime").textContent = `${Math.floor(s / 3600)}h ${Math.floor(s / 60) % 60}m ${s % 60}s`;
  }
}

function showLink(state, text) {
  $("link").className = "pill " + state;
  $("linkText").textContent = text;
}

// ---------- data ----------
const target = { q: [...ARM.home], tcp: forwardKinematics(ARM.home) };
const shown = { q: [...ARM.home], tcp: { ...target.tcp } };
let lastUpdatedAt = null;

async function poll() {
  try {
    const res = await fetch("/api/pose", { cache: "no-store" });
    if (!res.ok) throw new Error("HTTP " + res.status);
    const { pose: p, server_time } = await res.json();
    if (!p) {
      showLink("off", "No data received from the ESP32 yet");
    } else {
      const age = server_time - p.updated_at;
      if (p.updated_at !== lastUpdatedAt) {
        const first = lastUpdatedAt === null;
        lastUpdatedAt = p.updated_at;
        target.q = p.q;
        target.tcp = { x: p.x, y: p.y, z: p.z };
        if (first) { // jump to the first pose instead of easing from home
          shown.q = [...p.q];
          shown.tcp = { ...target.tcp };
        }
        showPanel(p);
      }
      if (age < STALE_MS) showLink("ok", `Online · updated ${(age / 1000).toFixed(1)} s ago`);
      else showLink("off", `Offline · last update ${new Date(p.updated_at).toLocaleTimeString("en-US")}`);
    }
  } catch (e) {
    showLink("stale", "Cannot reach server");
  }
}

// Poll only while the tab is visible: every request counts against the
// Cloudflare free quota.
let timer = null;
function schedule() {
  clearTimeout(timer);
  if (document.hidden) return;
  poll().finally(() => { timer = setTimeout(schedule, POLL_MS); });
}
document.addEventListener("visibilitychange", schedule);
schedule();

// Reports arrive a few times a second: ease toward them every frame so the
// twin moves smoothly instead of jumping.
const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  const k = 1 - Math.exp(-clock.getDelta() / 0.12);
  for (let i = 0; i < 4; i++) shown.q[i] += (target.q[i] - shown.q[i]) * k;
  for (const c of ["x", "y", "z"]) shown.tcp[c] += (target.tcp[c] - shown.tcp[c]) * k;
  pose(shown.q);
  tcpMarker.position.set(shown.tcp.x, shown.tcp.y, shown.tcp.z);
  if (lastUpdatedAt !== null) pushTrail(shown.tcp);
  controls.update();
  renderer.render(scene, camera);
});
