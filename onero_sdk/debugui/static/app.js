/**
 * onero SDK Debug UI — app.js
 *
 * Sections:
 *   1.  Config & shared state
 *   2.  Three.js scene setup
 *   3.  URDF robot loading  (real mesh + ghost preview)
 *   4.  MoveL / MoveP target gizmo
 *   5.  Panel rendering  (MoveJ / Servo / MoveL / MoveP / Freedrive tabs)
 *   6.  SSE state stream  (+ polling fallback)
 *   7.  API helpers
 *   8.  Bootstrap
 */

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import URDFLoader from '/static/vendor/urdf-loader/URDFLoader.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

// ─────────────────────────────────────────────────────────────
// 1.  Config & shared state
// ─────────────────────────────────────────────────────────────

const SIDES = ['left', 'right'];
const MOUNTINGS = [
  'upright', 'ceiling', 'a1_vertical',
  'side_mount_left', 'side_mount_right', 'humanoid_left', 'humanoid_right',
];

// These defaults are overwritten once /api/state is fetched
const CFG = {
  left:  { api: '/left/api',  model: 'a1_l', panel: 'leftPanel',  label: '左臂',
           poseFrame: 'base', worldFromBase: new THREE.Matrix4(),
           baseFromWorld: new THREE.Matrix4(), basePosition: new THREE.Vector3() },
  right: { api: '/right/api', model: 'a1_r', panel: 'rightPanel', label: '右臂',
           poseFrame: 'base', worldFromBase: new THREE.Matrix4(),
           baseFromWorld: new THREE.Matrix4(), basePosition: new THREE.Vector3() },
};

function matrix4FromRotation(rows) {
  if (!Array.isArray(rows) || rows.length !== 3 || rows.some(r => !Array.isArray(r) || r.length !== 3)) {
    return new THREE.Matrix4();
  }
  return new THREE.Matrix4().set(
    rows[0][0], rows[0][1], rows[0][2], 0,
    rows[1][0], rows[1][1], rows[1][2], 0,
    rows[2][0], rows[2][1], rows[2][2], 0,
    0, 0, 0, 1,
  );
}

// Whether the server runs in single-arm mode (served at /api instead of /left|right/api)
let singleArmSide = null;   // 'left' | 'right' | null (dual)

// Live arm state — updated by SSE
const armState = {
  left:  { joints: [], limits: null, enabled: false, moving: false, freedrive: false,
           servo_active: false, command_active: false, end_effector: null,
           tool_model: null, gripper: null, model: 'a1_l', num_joints: 7, error_seq: 0 },
  right: { joints: [], limits: null, enabled: false, moving: false, freedrive: false,
           servo_active: false, command_active: false, end_effector: null,
           tool_model: null, gripper: null, model: 'a1_r', num_joints: 7, error_seq: 0 },
};

// Preview joint values (driven by UI sliders, not hardware)
const preview = { left: [], right: [] };
const previewLocked = { left: false, right: false };
const movejPending = { left: null, right: null }; // null | queued | active
const dragging = { left: false, right: false };

// Auto-send state (unused timer slot kept for compat)
const autoSendState = {
  left:  {},
  right: {},
};

// Servo 100Hz loop state (client side)
const servoLoop = { left: null, right: null };   // setInterval handle

function fmt(v) { return Number(v).toFixed(4); }
function setHud(msg) { document.getElementById('hud').textContent = msg; }
function setStatus(side, msg) {
  const el = document.getElementById(`${side}_status`);
  if (el) el.textContent = '[' + new Date().toLocaleTimeString() + '] ' + msg;
}

function apiBase(side) {
  if (singleArmSide) return '/api';
  return CFG[side].api;
}

// ─────────────────────────────────────────────────────────────
// 2.  Three.js scene
// ─────────────────────────────────────────────────────────────

const canvas   = document.getElementById('canvas3d');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));

const scene  = new THREE.Scene();
scene.background = new THREE.Color(0x10151f);

const camera = new THREE.PerspectiveCamera(50, 2, 0.03, 6);
camera.up.set(0, 0, 1);
camera.position.set(0.9, -1.1, 0.65);
camera.lookAt(0, 0, 0);

const orbitControls = new OrbitControls(camera, renderer.domElement);
orbitControls.target.set(0, 0, -0.05);
orbitControls.update();

// Lighting
scene.add(new THREE.AmbientLight(0x606070));
const dirLight = new THREE.DirectionalLight(0xffffff, 2);
dirLight.position.set(1, -1, 1.5);
scene.add(dirLight);

// Grid & axes
const grid = new THREE.GridHelper(1.2, 24, 0x334466, 0x1a2a3a);
grid.rotation.x = Math.PI / 2;
scene.add(grid);
[
  [new THREE.Vector3(1,0,0), 0xff5555],
  [new THREE.Vector3(0,1,0), 0x55ff55],
  [new THREE.Vector3(0,0,1), 0x5588ff],
].forEach(([dir, color]) =>
  scene.add(new THREE.ArrowHelper(dir, new THREE.Vector3(0,0,0), 0.35, color, 0.05, 0.03)));

// Torso reference
const torso = new THREE.Mesh(
  new THREE.CylinderGeometry(0.035, 0.045, 0.42, 16),
  new THREE.MeshPhongMaterial({ color: 0x64748b }),
);
torso.rotation.x = Math.PI / 2;
torso.position.set(0, 0, -0.16);
scene.add(torso);

const shoulderMarkers = {};
for (const s of SIDES) {
  const sh = new THREE.Mesh(
    new THREE.SphereGeometry(0.025, 16, 16),
    new THREE.MeshPhongMaterial({ color: 0xfbbf24 }),
  );
  sh.position.copy(CFG[s].basePosition);
  scene.add(sh);
  shoulderMarkers[s] = sh;
}

function resize() {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize);
resize();
(function animate() { requestAnimationFrame(animate); renderer.render(scene, camera); })();

// ─────────────────────────────────────────────────────────────
// 3.  URDF robot loading
// ─────────────────────────────────────────────────────────────

const robots     = { left: null, right: null };
const toolRobots = { left: null, right: null };
const jointToolGhosts = { left: null, right: null };
const cartesianToolGhosts = { left: null, right: null };
const toolOpening = { left: 0.5, right: 0.5 };
const robotGroups = { left: null, right: null };
const ghostGroup = { left: null, right: null };
const ghostAxes  = { left: [], right: [] };
const showGhost  = { left: true, right: true };

function jointName(side, i) { return `joint${i + 1}-${CFG[side].model}`; }

function makeRGBAxes(size = 0.06) {
  const g = new THREE.Group();
  [[new THREE.Vector3(size,0,0), 0xff2222],
   [new THREE.Vector3(0,size,0), 0x22ff22],
   [new THREE.Vector3(0,0,size), 0x2255ff]].forEach(([end, color]) => {
    const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), end]);
    g.add(new THREE.Line(geo, new THREE.LineBasicMaterial({
      color, depthTest: false, depthWrite: false, linewidth: 2 })));
  });
  return g;
}

function applyRealMaterial(robot) {
  robot.traverse(o => {
    if (!o.material) return;
    const fn = m => { m.side = THREE.DoubleSide; };
    Array.isArray(o.material) ? o.material.forEach(fn) : fn(o.material);
  });
}

function buildGhostAxes(side, robot) {
  const axes = [];
  for (let i = 0; i < 7; i++) {
    const j = robot.joints[jointName(side, i)];
    if (!j) continue;
    const ax = makeRGBAxes(0.06);
    ghostGroup[side].add(ax);
    axes.push({ ax, joint: j });
  }
  ghostAxes[side] = axes;
  updateGhost(side);
}

function updateMountDisplay(side) {
  const c = CFG[side];
  const group = robotGroups[side];
  if (group) {
    group.position.copy(c.basePosition);
    group.setRotationFromMatrix(c.worldFromBase);
  }
  const gg = ghostGroup[side];
  if (gg) {
    gg.position.copy(c.basePosition);
    gg.setRotationFromMatrix(c.worldFromBase);
  }
  if (shoulderMarkers[side]) shoulderMarkers[side].position.copy(c.basePosition);
}

function applyFrameConfig(side, data) {
  const c = CFG[side];
  c.poseFrame = data.pose_frame === 'world' ? 'world' : 'base';
  c.worldFromBase = matrix4FromRotation(data.R_world_base);
  c.baseFromWorld = c.worldFromBase.clone().invert();
  const bp = data.base_position;
  c.basePosition = Array.isArray(bp) && bp.length >= 3
    ? new THREE.Vector3(Number(bp[0]), Number(bp[1]), Number(bp[2]))
    : new THREE.Vector3();
  updateMountDisplay(side);
}

function createUrdfLoader() {
  const loader = new URDFLoader();
  loader.loadMeshCb = (path, manager, done) => {
    const url = path.replace(/^.*(\/assets\/meshes\/)/, '/assets/meshes/');
    new STLLoader(manager).load(
      url,
      geom => done(new THREE.Mesh(geom, new THREE.MeshPhongMaterial({
        color: 0xaabbcc, side: THREE.DoubleSide,
      }))),
      null,
      err => done(null, err),
    );
  };
  return loader;
}

function applyToolOpening(side, root, normalized) {
  if (!root) return;
  const p = Math.max(0, Math.min(1, Number(normalized)));
  toolOpening[side] = p;
  const coupling = armState[side].tool_model?.opening_joints || [];
  root.traverse(obj => {
    if (!obj || typeof obj.setJointValue !== 'function' || !obj.name) return;
    for (const target of coupling) {
      if (obj.name.endsWith(target.suffix)) {
        obj.setJointValue(Number(target.offset || 0) + p * Number(target.scale || 0));
      }
    }
  });
}

function makeToolGhost(tool, color, opacity) {
  const container = new THREE.Group();
  const clone = tool.clone(true);
  clone.traverse(obj => {
    if (!obj.isMesh) return;
    const material = new THREE.MeshPhongMaterial({
      color, transparent: true, opacity, depthWrite: false,
      side: THREE.DoubleSide,
    });
    obj.material = material;
  });
  container.add(clone);
  container.userData.toolRoot = clone;
  container.visible = false;
  return container;
}

function updateToolOpening(side, normalized) {
  applyToolOpening(side, toolRobots[side], normalized);
  const jointGhost = jointToolGhosts[side];
  const cartGhost = cartesianToolGhosts[side];
  if (jointGhost) applyToolOpening(side, jointGhost.userData.toolRoot, normalized);
  if (cartGhost) applyToolOpening(side, cartGhost.userData.toolRoot, normalized);
  const value = document.getElementById(`${side}_gripper_value`);
  const range = document.getElementById(`${side}_gripper_range`);
  if (value) value.textContent = `${Math.round(toolOpening[side] * 100)}%`;
  if (range && Number(range.value) !== toolOpening[side]) range.value = toolOpening[side];
  updateGhost(side);
}

function commandGripperOpening(side, normalized) {
  updateToolOpening(side, normalized);
  const gripper = armState[side].gripper;
  if (!gripper || !gripper.hardware_control) {
    setStatus(side, 'visual preview only; no hardware gripper configured');
    return Promise.resolve({ ok: true, msg: 'visual preview only' });
  }
  return api(side, 'gripper/position', { position: toolOpening[side] })
    .then(d => {
      setStatus(side, d.msg || (d.ok ? 'gripper command sent' : 'gripper command failed'));
      return d;
    });
}

function loadTool(side) {
  const spec = armState[side].tool_model;
  const robot = robots[side];
  if (!spec || !spec.urdf || !robot || toolRobots[side]) return;
  const flange = robot.links && robot.links.Link7;
  if (!flange) {
    setHud(`Tool mount failed (${side}): Link7 not found`);
    return;
  }
  const loader = createUrdfLoader();
  loader.load(`/assets/tools/${spec.urdf}`, tool => {
    applyRealMaterial(tool);
    const xyz = spec.mount_xyz || [0, 0, 0];
    const rpy = spec.mount_rpy || [0, 0, 0];
    tool.position.set(Number(xyz[0]), Number(xyz[1]), Number(xyz[2]));
    // URDF rpy is fixed-axis roll/pitch/yaw: Rz(yaw) * Ry(pitch) * Rx(roll).
    // Three.js's matching Euler composition order is ZYX, not XYZ.
    tool.rotation.set(Number(rpy[0]), Number(rpy[1]), Number(rpy[2]), 'ZYX');
    flange.add(tool);
    toolRobots[side] = tool;

    const jointGhost = makeToolGhost(tool, 0x60a5fa, 0.32);
    ghostGroup[side].add(jointGhost);
    jointToolGhosts[side] = jointGhost;

    const cartGhost = makeToolGhost(tool, BALL_COLORS[side], 0.38);
    scene.add(cartGhost);
    cartesianToolGhosts[side] = cartGhost;

    updateToolOpening(side, Number(spec.opening_default ?? 0.5));
    setHud(`URDF + tool loaded: ${CFG[side].model} / ${spec.name}`);
  }, undefined, err => setHud(`Tool load failed (${side}): ${err}`));
}

function loadRobot(side) {
  const c = CFG[side];
  const group = new THREE.Group();
  robotGroups[side] = group;
  scene.add(group);

  const gg = new THREE.Group();
  ghostGroup[side] = gg;
  updateMountDisplay(side);
  gg.visible = showGhost[side];
  scene.add(gg);

  const loader = createUrdfLoader();
  loader.load(`/assets/urdf/${c.model}.urdf`, robot => {
    applyRealMaterial(robot);
    group.add(robot);
    robots[side] = robot;
    updateRobot(side);
    buildGhostAxes(side, robot);
    loadTool(side);
    if (!armState[side].tool_model) setHud(`URDF loaded: ${c.model}`);
  }, undefined, err => setHud(`URDF load failed (${side}): ${err}`));
}

function updateRobot(side) {
  const r = robots[side];
  if (!r) return;
  const displayed = previewLocked[side] ? preview[side] : armState[side].joints;
  displayed.forEach((q, i) => {
    const j = r.joints[jointName(side, i)];
    if (j) j.setJointValue(q);
  });
}

function updateGhost(side) {
  if (!showGhost[side]) return;
  const axes = ghostAxes[side];
  if (!axes || !axes.length) return;
  const robot = robots[side];
  if (!robot) return;

  // Temporarily apply preview, snap joint axes, restore real pose
  const saved = preview[side].map((q, i) => {
    const j = robot.joints[jointName(side, i)];
    const cur = j ? j.angle : 0;
    if (j) j.setJointValue(q);
    return cur;
  });
  robot.updateMatrixWorld(true);

  axes.forEach(({ ax, joint }) => {
    const wp = new THREE.Vector3();
    const wq = new THREE.Quaternion();
    joint.getWorldPosition(wp);
    joint.getWorldQuaternion(wq);
    ghostGroup[side].updateMatrixWorld(true);
    const inv = new THREE.Matrix4().copy(ghostGroup[side].matrixWorld).invert();
    wp.applyMatrix4(inv);
    ax.position.copy(wp);
    const gq = new THREE.Quaternion();
    ghostGroup[side].getWorldQuaternion(gq);
    ax.quaternion.copy(gq.invert().multiply(wq));
  });

  const toolGhost = jointToolGhosts[side];
  const flange = robot.links && robot.links.Link7;
  if (toolGhost && flange) {
    ghostGroup[side].updateMatrixWorld(true);
    flange.updateMatrixWorld(true);
    const local = new THREE.Matrix4()
      .copy(ghostGroup[side].matrixWorld).invert()
      .multiply(flange.matrixWorld);
    local.decompose(toolGhost.position, toolGhost.quaternion, toolGhost.scale);
    toolGhost.visible = showGhost[side];
  }

  saved.forEach((q, i) => {
    const j = robot.joints[jointName(side, i)];
    if (j) j.setJointValue(q);
  });
  robot.updateMatrixWorld(true);
}

function setGhostVisible(side, v) {
  showGhost[side] = v;
  if (ghostGroup[side]) ghostGroup[side].visible = v;
}

// ─────────────────────────────────────────────────────────────
// 4.  MoveL / MoveP target gizmo
// ─────────────────────────────────────────────────────────────

/** Convert between the server's Cartesian API frame and displayed world. */
function eeToScene(pos, side) {
  if (!pos || pos.length < 3) return null;
  const c = CFG[side];
  const point = new THREE.Vector3(...pos);
  if (c.poseFrame === 'world') return point;
  return point.applyMatrix4(c.worldFromBase).add(c.basePosition);
}

function sceneToEe(pos, side) {
  const c = CFG[side];
  if (c.poseFrame === 'world') return [pos.x, pos.y, pos.z];
  const base = pos.clone().sub(c.basePosition).applyMatrix4(c.baseFromWorld);
  return [base.x, base.y, base.z];
}

const BALL_COLORS = { left: 0x3b82f6, right: 0xf97316 };

const ballMeshes        = {};
const eeDotMeshes       = {};
const transformControls = {};
const cartesianBallMode = { left: null, right: null };
const cartesianDirty    = { left: false, right: false };

for (const s of SIDES) {
  const ball = new THREE.Mesh(
    new THREE.SphereGeometry(0.025, 20, 20),
    new THREE.MeshPhongMaterial({ color: BALL_COLORS[s], transparent: true, opacity: 0.85 }),
  );
  ball.userData.side = s;
  ball.visible = false;
  // TransformControls stays in world space so red/green/blue handles always
  // match the global X/Y/Z arrows. Position conversion uses server metadata.
  scene.add(ball);
  ballMeshes[s] = ball;

  const control = new TransformControls(camera, renderer.domElement);
  control.setMode('translate');
  control.setSpace('world');
  control.setSize(0.7);
  control.setTranslationSnap(0.001);
  control.enabled = false;
  control.visible = false;
  control.addEventListener('dragging-changed', event => {
    orbitControls.enabled = !event.value;
    if (!event.value && cartesianDirty[s] && cartesianBallMode[s]) {
      const mode = cartesianBallMode[s];
      cartesianDirty[s] = false;
      sendCartesian(s, mode);
    }
  });
  control.addEventListener('objectChange', () => updateCartesianBallTarget(s));
  scene.add(control);
  transformControls[s] = control;

  const dot = new THREE.Mesh(
    new THREE.SphereGeometry(0.012, 12, 12),
    new THREE.MeshPhongMaterial({ color: BALL_COLORS[s], transparent: true, opacity: 0.45 }),
  );
  dot.visible = false;
  scene.add(dot);
  eeDotMeshes[s] = dot;
}

function setCartesianInputs(side, mode, pos) {
  if (!pos || pos.length < 3) return;
  ['x', 'y', 'z'].forEach((axis, i) => {
    const input = document.getElementById(`${side}_${mode}_${axis}`);
    if (input) input.value = Number(pos[i]).toFixed(4);
  });
}

function currentCartesianTarget(side, mode) {
  const values = ['x', 'y', 'z'].map(axis => {
    const input = document.getElementById(`${side}_${mode}_${axis}`);
    return input ? Number(input.value) : NaN;
  });
  return values.every(Number.isFinite) ? values : null;
}

function resetCartesianTarget(side, mode) {
  const ee = armState[side].end_effector;
  if (ee && ee.pos) setCartesianInputs(side, mode, ee.pos);
}

function updateCartesianToolGhost(side) {
  const ghost = cartesianToolGhosts[side];
  const robot = robots[side];
  const flange = robot && robot.links && robot.links.Link7;
  if (!ghost || !flange || !cartesianBallMode[side]) return;
  flange.getWorldQuaternion(ghost.quaternion);
  ghost.position.copy(ballMeshes[side].position);
  ghost.visible = true;
}

function activateCartesianBall(side, mode, active) {
  const control = transformControls[side];
  cartesianBallMode[side] = active ? mode : null;
  cartesianDirty[side] = false;
  ballMeshes[side].visible  = active;
  eeDotMeshes[side].visible = active;
  control.enabled = active;
  control.visible = active;
  if (active) {
    const ee = armState[side].end_effector;
    const pos = eeToScene(ee ? ee.pos : null, side);
    if (pos) ballMeshes[side].position.copy(pos);
    if (ee && ee.pos) setCartesianInputs(side, mode, ee.pos);
    control.attach(ballMeshes[side]);
    updateCartesianToolGhost(side);
  } else {
    control.detach();
    if (cartesianToolGhosts[side]) cartesianToolGhosts[side].visible = false;
  }
}

function updateEeDot(side) {
  const ee = armState[side].end_effector;
  const pos = eeToScene(ee ? ee.pos : null, side);
  if (pos) eeDotMeshes[side].position.copy(pos);
}

function updateCartesianBallTarget(side) {
  const mode = cartesianBallMode[side];
  if (!mode) return;

  // The gizmo represents an absolute Cartesian target. Do not clamp drag
  // distance in the UI: reachability belongs to IK and URDF joint limits,
  // while execution speed/acceleration remain bounded by the motion API.
  const target = sceneToEe(ballMeshes[side].position, side);
  setCartesianInputs(side, mode, target);
  updateCartesianToolGhost(side);
  cartesianDirty[side] = true;
}

function sendCartesian(side, mode) {
  const ee = armState[side].end_effector;
  const target = currentCartesianTarget(side, mode);
  if (!ee || !ee.pos || !target) {
    setStatus(side, `${mode}: invalid target`);
    return;
  }

  const delta = target.map((v, i) => v - ee.pos[i]);
  if (delta.reduce((sum, v) => sum + Math.abs(v), 0) < 1e-9) return;

  const speedInput = document.getElementById(
    mode === 'movel' ? `${side}_lspeed` : `${side}_pspeed`,
  );
  const speed = speedInput ? Number(speedInput.value) : undefined;
  api(side, mode, { position: target, speed }).then(d => {
    setStatus(side, `${mode}: ${d.ok ? 'ok' : 'fail'} ${d.msg || ''}`);
    if (!d.ok && ee && ee.pos) {
      ballMeshes[side].position.copy(eeToScene(ee.pos, side));
      setCartesianInputs(side, mode, ee.pos);
      cartesianDirty[side] = false;
    }
  });
}

// ─────────────────────────────────────────────────────────────
// 5.  Panel rendering
// ─────────────────────────────────────────────────────────────

function updateMountingControls(side) {
  const card = document.getElementById(`${side}_card_freedrive`);
  if (!card) return;
  const s = armState[side];
  const selected = s.mounting;
  const locked = s.mountPending || s.freedrive || s.servo_active || s.command_active
    || (s.mounting_requires_disable && s.enabled);
  card.querySelectorAll('[data-mount]').forEach(btn => {
    btn.setAttribute('aria-pressed', String(btn.dataset.mount === selected));
    btn.disabled = !selected || locked;
  });
  card.querySelector(`#${side}_fd_start`).disabled =
    !s.enabled || s.freedrive || s.command_active || Boolean(s.mountPending);
  const gravity = s.gravity_direction?.map(v => Number(v.toFixed(2))).join(', ');
  card.querySelector('.mountGravity').textContent = gravity
    ? `基座重力 [${gravity}] m/s²` : '';
  card.querySelector('.mountHint').textContent =
    s.mountPending ? '正在切换安装方式…' :
    s.freedrive ? '退出 Freedrive 后可切换安装方式。' :
    s.servo_active || s.command_active ? '停止运动和 Servo 后可切换安装方式。' :
    s.mounting_requires_disable && s.enabled ? '真机需在未使能时设置安装方式。' :
    selected === 'custom' ? '当前为 custom，选择预设将替换此配置。' :
    '请按实际安装方向选择，重力补偿将同步更新。';
}

function renderPanel(side) {
  const c      = CFG[side];
  const s      = armState[side];
  const limits = s.limits || Array(7).fill([-3.14, 3.14]);
  const panel  = document.getElementById(c.panel);
  const hasGripper = Boolean(s.tool_model || s.gripper?.hardware_control);
  const initialOpening = Number(
    s.gripper?.position ?? s.tool_model?.opening_default ?? 0.5);

  panel.innerHTML = `
<div class="panelHeader">
  <span class="connDot" id="${side}_dot"></span>
  <span class="armTitle">${c.label} <small id="${side}_modlabel"></small></span>
  <span id="${side}_connlabel" style="font-size:11px;color:#6b7a91">--</span>
</div>

<div class="stiffRow">
  <span style="font-size:11px;color:#6b7a91;margin-right:2px">刚度：</span>
  ${['stiff','medium','soft'].map(k =>
    `<button class="stiffBtn" data-stiff="${k}" id="${side}_stiff_${k}">${k}</button>`
  ).join('')}
</div>

<div class="controlRow">
  <button class="btn ok"   id="${side}_en">Enable</button>
  <button class="btn warn" id="${side}_dis">Disable</button>
  <button class="btn warn" id="${side}_stop">Stop</button>
  <button class="btn ghost" id="${side}_home">Home</button>
</div>

<div class="modeTabs">
  <button class="modeTab active" data-mode="movej">MoveJ</button>
  <button class="modeTab" data-mode="servo">Servo</button>
  <button class="modeTab" data-mode="movel">MoveL</button>
  <button class="modeTab" data-mode="movep">MoveP</button>
  ${hasGripper ? '<button class="modeTab" data-mode="gripper">Gripper</button>' : ''}
  <button class="modeTab" data-mode="freedrive">Freedrive</button>
</div>

<!-- MoveJ -->
<div class="modeCard active" id="${side}_card_movej">
  <div class="cardToolbar">
    <button class="btn" id="${side}_mj_app">Apply</button>
    <label style="font-size:12px"><input id="${side}_mj_auto" type="checkbox"/> Auto</label>
    <label style="font-size:12px;margin-left:4px"><input id="${side}_mj_ghost" type="checkbox" checked/> Ghost</label>
    <span style="margin-left:auto;font-size:11px;color:#6b7a91">speed(rad/s)</span>
    <input id="${side}_mj_speed" class="speed" type="number" min="0.05" max="5" step="0.05" value="0.5"/>
  </div>
  <div class="joints" id="${side}_mj_joints"></div>
</div>

<!-- Servo -->
<div class="modeCard" id="${side}_card_servo">
  <div class="cardToolbar">
    <span class="servoActive" id="${side}_sv_led"></span>
    <button class="btn ok"   id="${side}_sv_start">Start</button>
    <button class="btn warn" id="${side}_sv_stop">Stop</button>
    <label style="font-size:12px;margin-left:4px"><input id="${side}_sv_ghost" type="checkbox" checked/> Ghost</label>
  </div>
  <div class="gainRow">
    <label>kp</label>
    <input id="${side}_sv_kp" type="number" min="0" max="500" step="5" value="50"/>
    <label style="margin-left:8px">kd</label>
    <input id="${side}_sv_kd" type="number" min="0" max="20"  step="0.1" value="1.0"/>
    <span style="margin-left:auto;font-size:11px;color:#6b7a91">100 Hz servoj</span>
  </div>
  <div class="cardInfo">⚠ 实时控制 — 滑条拖动即时跟踪。启动后勿切换其他运动模式。</div>
  <div class="joints" id="${side}_sv_joints"></div>
</div>

<!-- MoveL -->
<div class="modeCard" id="${side}_card_movel">
  <div class="cardToolbar">
    <button class="btn ok" id="${side}_lv_act">Drag Ball</button>
    <button class="btn" id="${side}_lv_current">Current</button>
    <button class="btn ok" id="${side}_lv_apply">Apply</button>
    <button class="btn warn" id="${side}_lv_deact">Stop</button>
  </div>
  <div class="gainRow">
    <label>X</label><input id="${side}_movel_x" type="number" step="0.001"/>
    <label>Y</label><input id="${side}_movel_y" type="number" step="0.001"/>
    <label>Z</label><input id="${side}_movel_z" type="number" step="0.001"/>
  </div>
  <div class="gainRow">
    <label>speed (m/s)</label>
    <input id="${side}_lspeed" type="number" min="0.02" max="0.5" step="0.01" value="0.1"/>
  </div>
  <div class="cardInfo">笛卡尔直线路径。拖动红/绿/蓝箭头控制 X/Y/Z，拖动方块控制对应平面；松手后发送一次。目标可任意拖动，可达性由 IK 与关节限位判断。</div>
  <div class="poseRow" id="${side}_pose_row">EE: --</div>
</div>

<!-- MoveP -->
<div class="modeCard" id="${side}_card_movep">
  <div class="cardToolbar">
    <button class="btn ok" id="${side}_pv_act">Drag Ball</button>
    <button class="btn" id="${side}_pv_current">Current</button>
    <button class="btn ok" id="${side}_pv_apply">Apply</button>
    <button class="btn warn" id="${side}_pv_stop">Stop</button>
  </div>
  <div class="gainRow">
    <label>X</label><input id="${side}_movep_x" type="number" step="0.001"/>
    <label>Y</label><input id="${side}_movep_y" type="number" step="0.001"/>
    <label>Z</label><input id="${side}_movep_z" type="number" step="0.001"/>
  </div>
  <div class="gainRow">
    <label>speed (rad/s)</label>
    <input id="${side}_pspeed" type="number" min="0.05" max="5" step="0.05" value="0.5"/>
  </div>
  <div class="cardInfo">拖动红/绿/蓝箭头控制 X/Y/Z，松手后执行点到点运动；路径不保证直线，可达性由 IK 与关节限位判断。</div>
  <div class="poseRow" id="${side}_movep_pose">EE: --</div>
</div>

${hasGripper ? `
<!-- Gripper hardware / visual control -->
<div class="modeCard" id="${side}_card_gripper">
  <div class="cardToolbar">
    <button class="btn ok" id="${side}_gripper_enable">Enable Gripper</button>
    <button class="btn warn" id="${side}_gripper_disable">Disable Gripper</button>
  </div>
  <div class="cardToolbar">
    <button class="btn" id="${side}_gripper_close">Close</button>
    <button class="btn" id="${side}_gripper_mid">50%</button>
    <button class="btn" id="${side}_gripper_open">Open</button>
    <span id="${side}_gripper_value" style="margin-left:auto">${Math.round(initialOpening * 100)}%</span>
  </div>
  <div class="gripperControl">
    <span>Closed</span>
    <input id="${side}_gripper_range" type="range" min="0" max="1" step="0.01" value="${initialOpening}"/>
    <span>Open</span>
  </div>
  <div class="cardInfo">${s.gripper?.hardware_control
    ? `实体夹爪 CAN 控制已启用（${s.gripper.protocol || 'unknown'}）；拖动时仅预览，释放后发送一次命令。`
    : '视觉开合预览；未配置实体夹爪协议，不发送硬件命令。'}</div>
</div>` : ''}

<!-- Freedrive -->
<div class="modeCard" id="${side}_card_freedrive">
  <div class="mountHeader">
    <strong>安装方式</strong>
    <span class="mountGravity"></span>
  </div>
  <div class="mountOptions" role="group" aria-label="安装方式">
    ${MOUNTINGS.map(preset =>
      `<button data-mount="${preset}">${preset}</button>`
    ).join('')}
  </div>
  <div class="mountHint"></div>
  <div class="cardToolbar">
    <button class="btn ok"   id="${side}_fd_start">Enable</button>
    <button class="btn warn" id="${side}_fd_stop">Disable</button>
    <span style="margin-left:auto;font-size:11px;color:#6b7a91">damping</span>
    <input id="${side}_fd_damp" class="speed" type="number" min="0" max="5" step="0.1" value="0.5"/>
  </div>
  <div class="cardInfo">零重力示教模式 — 手动引导机械臂，释放后自动保持位置。<br>
    需要安装 <code>onero-sdk[dynamics]</code>（pinocchio）。</div>
  <div class="poseRow" id="${side}_fd_pose">EE: --</div>
</div>

<div class="status" id="${side}_status"></div>`;

  // ── MoveJ sliders ──────────────────────────────────
  _buildSliders(`${side}_mj_joints`, side, limits, s.joints, (i, v) => {
    // input: update preview & ghost only, do NOT send during drag
    preview[side][i] = v;
    previewLocked[side] = true;
    updateGhost(side);
    updateRobot(side);
  }, () => {
    // change (pointerup / release): send once if Auto is checked
    const auto = panel.querySelector(`#${side}_mj_auto`);
    if (auto && auto.checked) sendMoveJ(side);
  });

  // ── Servo sliders ──────────────────────────────────
  _buildSliders(`${side}_sv_joints`, side, limits, s.joints, (i, v) => {
    preview[side][i] = v;
    previewLocked[side] = true;
    updateGhost(side);
    updateRobot(side);
    if (s.servo_active) {
      api(side, 'servo/target', { joints: preview[side].slice() });
    }
  }, null);

  // ── Tab switching ──────────────────────────────────
  panel.querySelectorAll('.modeTab').forEach(btn => {
    btn.onclick = () => {
      panel.querySelectorAll('.modeTab').forEach(b => b.classList.remove('active'));
      panel.querySelectorAll('.modeCard').forEach(c => c.classList.remove('active'));
      btn.classList.add('active');
      const mode = btn.dataset.mode;
      panel.querySelector(`#${side}_card_${mode}`).classList.add('active');
      // Deactivate the Cartesian target ball when leaving its active mode and
      // initialize targets from the latest measured pose, not stale UI values.
      if (cartesianBallMode[side] && cartesianBallMode[side] !== mode) {
        activateCartesianBall(side, cartesianBallMode[side], false);
      }
      if (mode !== 'movej' && mode !== 'servo' && !movejPending[side]) {
        previewLocked[side] = false;
        preview[side] = armState[side].joints.slice();
        updateRobot(side);
        updateGhost(side);
      }
      if (mode === 'movel' || mode === 'movep') resetCartesianTarget(side, mode);
    };
  });

  // ── Stiffness ──────────────────────────────────────
  panel.querySelectorAll('.stiffBtn').forEach(btn => {
    btn.onclick = () => {
      panel.querySelectorAll('.stiffBtn').forEach(b => b.classList.remove('active'));
      btn.classList.add('active');
      api(side, 'set_stiffness', { stiffness: btn.dataset.stiff })
        .then(d => setStatus(side, d.msg));
    };
  });

  // ── Control buttons ────────────────────────────────
  panel.querySelector(`#${side}_en`)  .onclick = () =>
    api(side, 'enable').then(d => setStatus(side, d.msg));
  panel.querySelector(`#${side}_dis`) .onclick = () =>
    api(side, 'disable').then(d => setStatus(side, d.msg));
  panel.querySelector(`#${side}_stop`).onclick = () =>
    api(side, 'stop').then(d => setStatus(side, d.msg));
  panel.querySelector(`#${side}_home`).onclick = () =>
    api(side, 'home').then(d => setStatus(side, d.msg));

  // ── MoveJ buttons ──────────────────────────────────
  panel.querySelector(`#${side}_mj_app`).onclick = () => sendMoveJ(side);
  panel.querySelector(`#${side}_mj_ghost`).onchange = ev =>
    setGhostVisible(side, ev.target.checked);

  // ── Servo buttons ──────────────────────────────────
  panel.querySelector(`#${side}_sv_start`).onclick = () => {
    const kp = parseFloat(panel.querySelector(`#${side}_sv_kp`).value);
    const kd = parseFloat(panel.querySelector(`#${side}_sv_kd`).value);
    api(side, 'servo/start', { kp, kd })
      .then(d => setStatus(side, d.msg));
  };
  panel.querySelector(`#${side}_sv_stop`).onclick = () =>
    api(side, 'servo/stop').then(d => setStatus(side, d.msg));
  panel.querySelector(`#${side}_sv_ghost`).onchange = ev =>
    setGhostVisible(side, ev.target.checked);

  // ── Cartesian motion buttons ──────────────────────
  panel.querySelector(`#${side}_lv_act`).onclick = () => activateCartesianBall(side, 'movel', true);
  panel.querySelector(`#${side}_lv_current`).onclick = () => resetCartesianTarget(side, 'movel');
  panel.querySelector(`#${side}_lv_apply`).onclick = () => sendCartesian(side, 'movel');
  panel.querySelector(`#${side}_lv_deact`).onclick = () => {
    activateCartesianBall(side, 'movel', false);
    api(side, 'stop').then(d => setStatus(side, d.msg));
  };
  panel.querySelector(`#${side}_pv_act`).onclick = () => activateCartesianBall(side, 'movep', true);
  panel.querySelector(`#${side}_pv_current`).onclick = () => resetCartesianTarget(side, 'movep');
  panel.querySelector(`#${side}_pv_apply`).onclick = () => sendCartesian(side, 'movep');
  panel.querySelector(`#${side}_pv_stop`).onclick = () => {
    activateCartesianBall(side, 'movep', false);
    api(side, 'stop').then(d => setStatus(side, d.msg));
  };

  // ── Gripper: preview while dragging, one hardware command on release ──
  const gripperRange = panel.querySelector(`#${side}_gripper_range`);
  if (gripperRange) {
    panel.querySelector(`#${side}_gripper_enable`).onclick = () =>
      api(side, 'gripper/enable').then(d => setStatus(side, d.msg));
    panel.querySelector(`#${side}_gripper_disable`).onclick = () =>
      api(side, 'gripper/disable').then(d => setStatus(side, d.msg));
    gripperRange.oninput = () => updateToolOpening(side, Number(gripperRange.value));
    gripperRange.onchange = () => commandGripperOpening(side, Number(gripperRange.value));
    panel.querySelector(`#${side}_gripper_close`).onclick = () => commandGripperOpening(side, 0);
    panel.querySelector(`#${side}_gripper_mid`).onclick = () => commandGripperOpening(side, 0.5);
    panel.querySelector(`#${side}_gripper_open`).onclick = () => commandGripperOpening(side, 1);
  }

  // ── Freedrive buttons ─────────────────────────────
  updateMountingControls(side);
  panel.querySelectorAll('[data-mount]').forEach(btn => {
    btn.onclick = async () => {
      if (btn.getAttribute('aria-pressed') === 'true' || s.mountPending) return;
      s.mountPending = true;
      updateMountingControls(side);
      try {
        const result = await api(side, 'set_mounting', { mounting: btn.dataset.mount });
        if (result.ok) applyState(side, result.state);
        setStatus(side, result.ok ? `已切换为 ${btn.dataset.mount}` : result.msg);
      } catch (err) {
        setStatus(side, `安装方式切换失败：${err.message}`);
      } finally {
        s.mountPending = false;
        updateMountingControls(side);
      }
    };
  });
  panel.querySelector(`#${side}_fd_start`).onclick = () => {
    const damp = parseFloat(panel.querySelector(`#${side}_fd_damp`).value);
    api(side, 'freedrive/start', { damping: damp })
      .then(d => setStatus(side, d.msg));
  };
  panel.querySelector(`#${side}_fd_stop`).onclick = () =>
    api(side, 'freedrive/stop').then(d => setStatus(side, d.msg));
}

/** Build a grid of joint sliders in the given container. */
function _buildSliders(containerId, side, limits, initJoints, onInput, onChange) {
  const el = document.getElementById(containerId);
  if (!el) return;
  el.innerHTML = '';
  limits.forEach((lim, i) => {
    const q = (initJoints && initJoints[i] !== undefined) ? initJoints[i] : 0;
    const div = document.createElement('div');
    div.className = 'joint';
    div.innerHTML = `
      <label>J${i+1}: <span id="${containerId}_v${i}">${fmt(q)}</span></label>
      <input type="range" min="${lim[0]}" max="${lim[1]}" step="0.001" value="${q}"
             id="${containerId}_r${i}"/>`;
    const inp = div.querySelector('input');
    const endDrag = () => { dragging[side] = false; };
    inp.addEventListener('pointerdown', ev => {
      dragging[side] = true;
      try { inp.setPointerCapture(ev.pointerId); } catch (_) {}
    });
    inp.addEventListener('pointerup', endDrag);
    inp.addEventListener('pointercancel', endDrag);
    inp.addEventListener('lostpointercapture', endDrag);
    inp.addEventListener('blur', endDrag);
    inp.addEventListener('input', () => {
      const v = Number(inp.value);
      document.getElementById(`${containerId}_v${i}`).textContent = fmt(v);
      if (onInput) onInput(i, v);
    });
    if (onChange) inp.addEventListener('change', () => {
      endDrag();
      onChange(i, Number(inp.value));
    });
    el.appendChild(div);
  });
}

/** Sync slider positions to match hardware state. */
function syncSlidersToState(side, joints) {
  if (dragging[side] || previewLocked[side]) return;
  ['mj', 'sv'].forEach(prefix => {
    const cid = `${side}_${prefix}_joints`;
    joints.forEach((q, i) => {
      const r = document.getElementById(`${cid}_r${i}`);
      const v = document.getElementById(`${cid}_v${i}`);
      if (r) r.value = q;
      if (v) v.textContent = fmt(q);
      if (!previewLocked[side]) preview[side][i] = q;
    });
  });
}

// ─────────────────────────────────────────────────────────────
// MoveJ send
// ─────────────────────────────────────────────────────────────

const MOVEJ_MIN_DELTA = 0.005;  // rad — ignore sends with tiny displacement

function sendMoveJ(side) {
  // Skip if displacement from current hardware state is negligible
  const cur = armState[side].joints;
  const tgt = preview[side];
  if (cur.length && tgt.length) {
    const maxD = Math.max(...tgt.map((q, i) => Math.abs(q - (cur[i] || 0))));
    if (maxD < MOVEJ_MIN_DELTA) {
      previewLocked[side] = false;
      preview[side] = cur.slice();
      syncSlidersToState(side, cur);
      updateGhost(side);
      return;
    }
  }
  const panel = document.getElementById(CFG[side].panel);
  const speedEl = panel && panel.querySelector(`#${side}_mj_speed`);
  const speed = speedEl ? parseFloat(speedEl.value) || 0.5 : 0.5;
  movejPending[side] = 'queued';
  api(side, 'movej', { joints: tgt.slice(), speed }).then(d => {
    setStatus(side, `movej: ${d.ok ? 'ok' : 'fail'} ${d.msg || ''}`);
    if (!d.ok) {
      movejPending[side] = null;
      previewLocked[side] = false;
      preview[side] = armState[side].joints.slice();
      syncSlidersToState(side, preview[side]);
      updateGhost(side);
    }
  });
}

// ─────────────────────────────────────────────────────────────
// Overlay cards
// ─────────────────────────────────────────────────────────────

function updateOverlay(side, state) {
  const el = document.getElementById(`overlay_${side}`);
  if (!el) return;

  const dot   = document.getElementById(`${side}_dot`);
  const conn  = document.getElementById(`${side}_connlabel`);
  const modlb = document.getElementById(`${side}_modlabel`);
  const svled = document.getElementById(`${side}_sv_led`);

  if (dot) {
    dot.className = 'connDot' +
      (state.fault ? ' fault' : state.enabled ? ' enabled' : state.connected !== false ? ' connected' : '');
  }
  if (conn)  conn.textContent  = state.enabled ? 'enabled' : 'disabled';
  if (modlb) modlb.textContent = state.model || '';
  if (svled) svled.className   = 'servoActive' + (state.servo_active ? ' on' : '');

  // Pose rows
  const ee = state.end_effector || state.pose;
  const poseStr = ee
    ? `EE: (${fmt(ee.pos[0])}, ${fmt(ee.pos[1])}, ${fmt(ee.pos[2])})`
    : 'EE: --';
  ['pose_row', 'movep_pose', 'fd_pose'].forEach(id => {
    const pel = document.getElementById(`${side}_${id}`);
    if (pel) { pel.innerHTML = `<span>Pose</span>${poseStr}`; }
  });

  updateEeDot(side);

  // Stiffness buttons — no persistent highlight (server doesn't return current stiffness)
  // Overlay status card
  const msgs = [state.model || '', state.msg || ''];
  if (state.fault) msgs.push(`⚠ ${state.fault}`);
  el.className = 'overlayCard' + (state.fault ? ' fault' : '');
  el.innerHTML = `<div class="title">${CFG[side].label}</div>${msgs.filter(Boolean).join('<br>')}`;
  if (state.num_joints === 0) el.style.display = 'none';
  else el.style.display = '';
}

// ─────────────────────────────────────────────────────────────
// 6.  SSE state stream
// ─────────────────────────────────────────────────────────────

let pollTimer = null;
let sseActive = false;

function applyState(side, data) {
  const s = armState[side];
  if (data.joints && data.joints.length > 0) {
    const nextErrorSeq = Number(data.error_seq || 0);
    const hasNewError = nextErrorSeq > s.error_seq;
    const mountChanged = s.mounting !== data.mounting;
    const refreshMounting = mountChanged || s.enabled !== data.enabled ||
      s.freedrive !== data.freedrive || s.servo_active !== data.servo_active ||
      s.command_active !== data.command_active;
    applyFrameConfig(side, data);
    s.joints        = data.joints;
    s.limits        = data.limits || s.limits;
    s.enabled       = data.enabled;
    s.moving        = data.moving;
    s.freedrive     = data.freedrive;
    s.servo_active  = data.servo_active;
    s.command_active = Boolean(data.command_active);
    s.mounting = data.mounting;
    s.mounting_requires_disable = data.mounting_requires_disable;
    s.gravity_direction = data.gravity_direction;
    if (refreshMounting) updateMountingControls(side);
    s.end_effector  = data.pose || null;
    s.tool_model    = data.tool_model || null;
    s.gripper       = data.gripper || null;
    s.model         = data.model || s.model;
    s.urdf_file     = data.urdf_file || s.urdf_file;
    s.num_joints    = data.num_joints || s.num_joints;
    s.error_seq     = nextErrorSeq;
    if (s.gripper && Number.isFinite(Number(s.gripper.position))) {
      updateToolOpening(side, Number(s.gripper.position));
    }

    // An unreachable target leaves the arm at its measured pose. Snap the
    // gizmo back once so the next drag starts from reality rather than from
    // the failed target; do not keep snapping while the user retries.
    const control = transformControls[side];
    if (control && cartesianBallMode[side] && !control.dragging) {
      control.enabled = !s.command_active;
    }
    if ((hasNewError || mountChanged) && cartesianBallMode[side] && control && !control.dragging && data.pose) {
      const mode = cartesianBallMode[side];
      ballMeshes[side].position.copy(eeToScene(data.pose.pos, side));
      setCartesianInputs(side, mode, data.pose.pos);
      updateCartesianToolGhost(side);
      cartesianDirty[side] = false;
    }

    if (movejPending[side] === 'queued' && s.command_active) {
      movejPending[side] = 'active';
    }
    const movejFinished = (
      movejPending[side] === 'active' && !s.command_active
    ) || (
      movejPending[side] === 'queued' && !s.command_active && data.msg === 'movej done'
    );
    if (movejFinished || hasNewError) {
      movejPending[side] = null;
      previewLocked[side] = false;
      preview[side] = data.joints.slice();
    }

    updateRobot(side);
    if (!previewLocked[side]) syncSlidersToState(side, data.joints);
    updateOverlay(side, data);
  }
}

function startSSE(hz = 30) {
  const url = `/api/stream?hz=${hz}`;
  const es  = new EventSource(url);
  sseActive = true;
  setHud('SSE connected');

  es.onmessage = ev => {
    try {
      const payload = JSON.parse(ev.data);
      for (const side of SIDES) {
        if (payload[side]) applyState(side, payload[side]);
      }
    } catch (_) {}
  };

  es.onerror = () => {
    sseActive = false;
    es.close();
    setHud('SSE disconnected, polling…');
    startPolling(1000);
  };
}

function startPolling(interval = 1000) {
  if (pollTimer) return;
  pollTimer = setInterval(async () => {
    for (const side of SIDES) {
      try {
        const r = await fetch(`${apiBase(side)}/state`);
        const d = await r.json();
        applyState(side, d);
      } catch (_) {}
    }
  }, interval);
}

// ─────────────────────────────────────────────────────────────
// 7.  API helpers
// ─────────────────────────────────────────────────────────────

function api(side, endpoint, body) {
  return fetch(`${apiBase(side)}/${endpoint}`, {
    method:  'POST',
    headers: { 'Content-Type': 'application/json' },
    body:    JSON.stringify(body || {}),
  }).then(r => r.json());
}

// ─────────────────────────────────────────────────────────────
// 8.  Bootstrap
// ─────────────────────────────────────────────────────────────

async function boot() {
  // Detect single vs dual mode from the first reachable state endpoint.
  // Dual-mode server has /left/api/state; single-arm has /api/state.
  let dualMode = true;
  try {
    const r = await fetch('/left/api/state');
    if (!r.ok) throw new Error();
    const d = await r.json();
    if (!d || d.num_joints === 0) throw new Error();
  } catch (_) {
    dualMode = false;
  }

  if (!dualMode) {
    // Single-arm: figure out which side
    try {
      const r  = await fetch('/api/state');
      const d  = await r.json();
      const sd = d.side || 'right';
      singleArmSide = sd;
      CFG[sd].api   = '/api';
      // Hide the other panel
      const other = sd === 'right' ? 'left' : 'right';
      document.getElementById(CFG[other].panel).style.display = 'none';
      document.getElementById(`overlay_${other}`).style.display = 'none';
      // Apply initial state
      applyState(sd, d);
      armState[sd].limits = d.limits || armState[sd].limits;
      preview[sd] = (d.joints || []).slice();
    } catch (_) {}
  } else {
    // Dual arm
    for (const sd of SIDES) {
      try {
        const r = await fetch(`${CFG[sd].api}/state`);
        const d = await r.json();
        applyState(sd, d);
        armState[sd].limits = d.limits || armState[sd].limits;
        preview[sd] = (d.joints || []).slice();
      } catch (_) {}
    }
  }

  // Render panels
  for (const side of SIDES) {
    const panel = document.getElementById(CFG[side].panel);
    if (panel.style.display === 'none') continue;
    renderPanel(side);
    // Init preview from initial state
    if (!preview[side].length) preview[side] = Array(armState[side].num_joints || 7).fill(0);
  }

  // Load URDF models
  for (const side of SIDES) {
    const panel = document.getElementById(CFG[side].panel);
    if (panel.style.display !== 'none') {
      CFG[side].model = armState[side].urdf_file || armState[side].model.toLowerCase().replace('a1r','a1_r').replace('a1l','a1_l') || CFG[side].model;
      loadRobot(side);
    }
  }

  // Start state stream
  startSSE(30);
}

boot().catch(err => setHud('boot error: ' + err));
