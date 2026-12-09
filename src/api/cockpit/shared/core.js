/* =================================================================
   Configuration
   ================================================================= */
const QS = new URLSearchParams(location.search);
const CFG = {
  servoPeriodMs: 50,          // 20 Hz servo streaming while a button / stick / key is held
  heartbeatMs: 150,           // WS heartbeat, lease timeout on armd is 2500 ms
  // The lease is acquired on the first control input and released after this long without
  // one, only while torque is off (a release while torqued starts armd's watchdog park).
  // ?lease_idle_ms= shortens it for tests.
  leaseIdleMs: Math.max(500, Number(QS.get('lease_idle_ms')) || 30000),
  leaseAckTimeoutMs: 3000,    // no lease_granted/rejected for the current seq within this window -> onAcquireTimeout
  staleMs: 2000,              // telemetry older than this locks the controls (tolerance for Wi-Fi AP jitter)
  deadzone: 0.08,
  maxLead: 0.20,              // rad, servo target may lead measured position by at most this (safe margin under backend 0.35rad threshold)
  gripLead: 0.8,              // rad, gripper target lead; Damiao POS_VEL speed ~2.2/s x lead, so 0.8 rad ~ full 1.8 rad/s
  gripRate: 0.35,             // gripper stroke fraction per second at 100 % speed (≈2 rad/s motor limit over 5.7 rad)
  limitMargin: 0.02,          // rad, keep targets inside soft limits
  gripClosed: 0.0,            // J6 rad at 0 % open
  gripOpen: -5.7,             // J7 rad at 100 % open (measured mechanical stop -5.87; open is negative)
  speeds: [0.3, 0.6, 1.0],    // fraction of joint max velocity
  defaultSpeeds: [0.3, 0.6, 1.0],
  benchSpeeds: [0.05, 0.1],   // doc_based_unqualified bench-only presets (5% / 10%)
  video: {
    mjpeg: QS.get('video') || '',                           // explicit MJPEG URL overrides the ws stream
    // Camera app H.264-over-WebSocket (debug_stream, --stream-mode ws).
    ws: QS.get('ws') || `ws://${location.hostname}:${QS.get('wsport') || 8001}/`,
  },
  simpleSpeed: 0.3,           // simple mode: one fixed speed fraction (expert mode uses the 1-4 selector)
  // Inspect uses URDF model radians J1..J6 (mapped through CFG.cart.sign/off).
  // inspect: TCP x 250 mm, z 300 mm, tool 60 deg below horizontal (IK solution).
  // park: the folded rest pose = the schema's home_positions (from the profile's zero_reference; joint
  //       angles, all 0 on the B601-DM), torque released once the arm arrives (same sequence armd runs
  //       on shutdown). Override with ?inspect=deg,deg,deg,deg / ?park=...
  presets: {
    inspect: [0, -1.167, -1.565, 1.435, 0, 0],
    park: null,
  },
};
for (const k of ['inspect', 'park']) {
  const a = (QS.get(k) || '').split(',').map(Number);
  if ((a.length === 4 || a.length === 6 || a.length === 7) && a.every(Number.isFinite)) {
    CFG.presets[k] = a.map((d) => d * Math.PI / 180);
  }
}
let GRIP = 6;
const DEG = 180 / Math.PI;
const CLIENT_ID = 'web-' + Math.random().toString(36).slice(2, 8);
const $ = (id) => document.getElementById(id);
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));

/* IK-BEGIN */
// Analytic IK for reBot B601-DM (J1 yaw, J2/J3/J4 pitch chain; J5 wrist swing held at 0;
// J6 wrist roll and J7 gripper are not part of the IK).
// Model angles follow the URDF (rebot-arm-workspace/assets/urdf_b601dm): metres, radians,
// base frame x forward / y left / z up. Lateral link offsets cancel to < 0.1 mm and are ignored.
// Pitch = tool axis angle below horizontal (0 = level, +pi/2 = pointing down).
const IK = (() => {
  const S0 = [0.0200, 0.1402];        // J2 axis (r, z) at J1 = 0
  const A = [-0.264, 0];              // J2 -> J3 at q = 0, (x, z)
  const B = [0.2426, 0.054];          // J3 -> J4
  const W = [0.2617, -0.0025];        // J4 -> TCP (end_link) with J5 = 0
  const LA = Math.hypot(...A), LB = Math.hypot(...B), LW = Math.hypot(...W);
  const DB = Math.atan2(B[1], B[0]), DW = Math.atan2(W[1], W[0]);
  const LIM = [[-Math.PI, Math.PI], [-2.5, 2.5], [-3.0, 3.0], [-Math.PI, Math.PI]]; // Kinematic bounds
  const TAU = 2 * Math.PI;
  // rotate (x, z) by phi about +y (positive phi tips +x downward)
  const rot = (v, p) => [v[0] * Math.cos(p) + v[1] * Math.sin(p), -v[0] * Math.sin(p) + v[1] * Math.cos(p)];
  const near = (a, ref) => a + TAU * Math.round((ref - a) / TAU);

  function fk(q) {
    const p2 = -q[1], p3 = p2 + q[2], p4 = p3 + q[3];
    const a = rot(A, p2), b = rot(B, p3), w = rot(W, p4);
    const r = S0[0] + a[0] + b[0] + w[0], z = S0[1] + a[1] + b[1] + w[1];
    return { x: r * Math.cos(q[0]), y: r * Math.sin(q[0]), z, pitch: p4 - DW };
  }
  // distance from the shoulder axis to the TCP (workspace sphere)
  function reach(p) {
    const r = Math.hypot(p.x, p.y);
    return Math.hypot(r - S0[0], p.z - S0[1]);
  }

  // opts: { prev: [q1..q4], branch, inLimits(q) -> bool, rMin, cosMax }
  // returns { ok, q, branch, err }  err in 'reach' | 'singular' | 'limit'
  function solve(p, opts) {
    const prev = opts.prev;
    const rMin = opts.rMin ?? 0.03, cosMax = opts.cosMax ?? 0.998;
    let yaw = Math.atan2(p.y, p.x), rr = Math.hypot(p.x, p.y);
    if (rr < rMin) { yaw = prev[0]; rr = p.x * Math.cos(yaw) + p.y * Math.sin(yaw); } // over the base axis
    const aw = -p.pitch;                              // CCW angle of the J4 -> TCP vector
    let best = null, err = 'reach';
    for (let k = 0; k < 2; k++) {                     // k = 1: reach over the back
      const q1 = near(k ? yaw + Math.PI : yaw, prev[0]);
      const r = k ? -rr : rr;
      const px = r - LW * Math.cos(aw) - S0[0], pz = p.z - LW * Math.sin(aw) - S0[1];
      const c = (px * px + pz * pz - LA * LA - LB * LB) / (2 * LA * LB);
      if (Math.abs(c) > 1) continue;
      if (Math.abs(c) > cosMax) { if (err === 'reach') err = 'singular'; continue; }
      for (const sg of [1, -1]) {
        const g = sg * Math.acos(c);
        const aa = Math.atan2(pz, px) - Math.atan2(LB * Math.sin(g), LA + LB * Math.cos(g));
        const ab = aa + g;
        const q2 = aa - Math.PI, p3 = DB - ab;
        const q = [q1, near(q2, prev[1]), 0, 0];
        q[2] = near(p3 + q[1], prev[2]);
        q[3] = near(DW - aw - (-q[1] + q[2]), prev[3]);
        let lim = true;
        if (opts.inLimits) {
          lim = opts.inLimits(q);
        } else {
          for (let i = 0; i < 4; i++) if (q[i] < LIM[i][0] || q[i] > LIM[i][1]) lim = false;
        }
        if (!lim) { err = 'limit'; continue; }
        let d = 0;
        for (let i = 0; i < 4; i++) d += (q[i] - prev[i]) ** 2;
        const branch = k * 2 + (sg > 0 ? 0 : 1);
        if (branch === opts.branch) d *= 0.8;         // hysteresis: prefer staying on the current branch
        if (!best || d < best.d) best = { q, branch, d };
      }
    }
    if (!best) return { ok: false, err };
    return { ok: true, q: best.q, branch: best.branch, dist: Math.sqrt(best.d) };
  }
  return { fk, solve, reach, LIM };
})();
/* IK-END */

CFG.cart = {
  hz: clamp(Number(QS.get('carthz')) || 40, 30, 50), // joint-target stream rate while moving
  vmax: 0.30,                 // m/s TCP speed at 100 % speed
  wmax: 1.5,                  // rad/s wrist pitch rate at 100 % speed
  steps: [1, 5, 10],          // tap step: mm for XYZ, degrees for pitch
  holdDelay: 350,             // ms before a held step button turns into continuous motion
  reachMax: (Number(QS.get('reach')) || 520) / 1000, // m, shoulder -> TCP sphere
  zMin: 0.0,                  // m, TCP may not go below the base mounting plane
  maxJump: 0.3,               // rad, a single IK update larger than this is treated as a branch flip
  tailMs: 300,                // keep streaming this long after the last change
  settleMs: 2000,             // ... and while the arm is still converging, up to this long
  tx: QS.get('tx') === 'rest' ? 'rest' : 'ws', // ws = cartesian_joint_stream frames, rest = /motion/servo
  // joint rad = sign * model rad + offset, J1..J6. Model = URDF joint angles. Set from the schema's
  // model_joint_map (armd: model = s * joint + o, so sign = s, off = -s * o); the defaults are the
  // B601-DM values (official convention: URDF angle = joint angle). J1..J4 can be overridden with
  // ?iksign=1,1,1,1&ikoff=0,0,0,0 (offset in degrees).
  sign: [1, 1, 1, 1, 1, 1],
  off: [0, 0, 0, 0, 0, 0],
};
function cartUrlMap() {
  const sg = (QS.get('iksign') || '').split(',').map(Number);
  if (sg.length === 4 && sg.every((x) => x === 1 || x === -1)) CFG.cart.sign.splice(0, 4, ...sg);
  const of = (QS.get('ikoff') || '').split(',').map(Number);
  if (of.length === 4 && of.every(Number.isFinite)) CFG.cart.off.splice(0, 4, ...of.map((d) => d / 180 * Math.PI));
}
cartUrlMap();
// camera-view cartesian frame (7-DOF arm only). camFlip / camRotDeg tune the camera mount on the real arm
// (?camflip=1 flips the image vertical, ?camrot=<deg> adds a roll about the optical axis).
CFG.view = {
  wmax: 0.8,                  // rad/s look-around / pitch rate at 100 % speed
  camFlip: QS.get('camflip') === '1',
  camRotDeg: Number(QS.get('camrot')) || 0,
  qEndCam: null, // camera_mount.q_end_cam from the schema (calibrated mount)
  levelCos: Math.cos(15 * Math.PI / 180), // no auto-level while the optical axis is within 15 deg of vertical
  wPos: 0.2,                  // m/rad, orientation weight in the IK error
  maxRot: 30 * Math.PI / 180, // anti-windup: goal orientation at most this far from the solved pose
  Rec: null,                  // R_end_cam, set once VIK is defined
};
CFG.simple = {
  lr: QS.get('simple_lr') === 'strafe' ? 'strafe' : 'turn', // Simple WASM left/right: 'turn' (base J1 yaw, default) | 'strafe'
};

/* =================================================================
   State
   ================================================================= */
const S = {
  obs: null, obsAt: 0, epoch: null,
  dof: 7, schemaLoaded: false,
  limits: [
    { min_position: -3.14159, max_position: 3.14159, max_velocity: 2.0 },
    { min_position: -2.0944, max_position: 2.0944, max_velocity: 2.0 },
    { min_position: -2.61799, max_position: 2.61799, max_velocity: 2.0 },
    { min_position: -3.14159, max_position: 3.14159, max_velocity: 3.0 },
    { min_position: -2.0944, max_position: 2.0944, max_velocity: 3.0 },
    { min_position: -6.28318, max_position: 6.28318, max_velocity: 4.0 },
    { min_position: -5.0, max_position: 5.0, max_velocity: 3.0 },
  ],
  ws: null, wsCount: 0, hz: 0,
  rtt: null, lastReqAt: 0,
  state: 'Offline', fault: '', faultCode: null,
  speedIdx: 1,
  docBasedUnqualified: false,
  clientId: CLIENT_ID,
  presetRunning: false,
  ctl: 'joint', input: 'btn',
  mode: 'jog',                // derived: jog | stick | cart
  axes: { l: [0, 0], r: [0, 0], wrist: 0 },
  hold: [[0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0]], // per joint: [neg pressed count, pos pressed count]
  keys: new Set(),
  grip: null,                 // 0..1 gripper open fraction command
  gripCmdAt: 0,
  servoTarget: null, servoLastAt: 0, servoInflight: false,
  leaseGeneration: null,      // WS motion lease generation granted by armd (null = not held)
  wsObsSeen: false,           // true after at least one valid observation accepted on current S.ws
  obsWs: null,                // WebSocket instance that last accepted observation is bound to
  obsTs: -Infinity,           // last accepted observation timestamp
  minObsTs: -Infinity,        // post-release monotonic floor so pre-release WS frames cannot overwrite REST snapshot
  controlEpoch: 0,            // monotonic local control-intent epoch
  leaseReleased: null,        // null | { reason: 'reconnect' | 'expired' | 'restart' }
  bootId: null,               // armd boot_id of the last socket's first observation; kept across sockets (page memory only)
  connLost: false,            // a live socket dropped; true until a new socket delivers a valid observation
  lastIntentAt: 0,            // Date.now() of the last control input (idle lease release)
  preemptCooldownUntil: 0,    // Date.now() until which the preempt confirm button stays disabled
  sequenceId: 0,              // per-connection monotonic servo frame id
  rec: { active: false, startedAt: 0 },
  detections: [],
  detLastReceivedAt: 0,
  ui: 'simple',               // simple | expert
  uiUserSet: false,
  profileId: null,
  rest: null,
  hb: { n: 0, hz: 0, at: 0 }, // lease heartbeats sent: count this second, rate, last send time
  preset: null,               // { name, until } while a preset motion runs
  auth: { enforced: false, role: 'program', expiresIn: null },
};
// The armd move_relative control family (declared by the profile's ui block, see arm_ui.js).
const isSoArmProfile = () => armCartPath() === 'so';
let schemaReady = null;
const speedScale = () => CFG.speeds[S.speedIdx];
// 5-DOF cartesian teleop state (model frame, metres / radians)
const C = {
  goal: null,                 // pose the operator asked for {x, y, z, pitch}
  cmd: null,                  // rate-limited pose that last solved; streamed as joint targets
  q: null, branch: null,      // IK solution (model J1..J4) for cmd
  j5: 0,                      // J5 (wrist swing on the 7-DOF arm), held while in this mode
  frame: store('rebot.cart.frame') === 'base' ? 'base' : 'view', // view (camera frame, 7-DOF only) | base
  T: null, Tg: null,          // view frame: solved / goal end_link pose (4x4, base frame)
  q6: null,                   // view frame: IK solution (model J1..J6) for T
  wq: [0, 0],                 // view frame: queued wrist look steps (model rad, J4 / J5) from step buttons
  hold: { x: [0, 0], y: [0, 0], z: [0, 0], p: [0, 0], r: [0, 0] }, // continuous holds per axis [neg, pos]
  axes: { xy: [0, 0], z: 0, p: 0, r: 0, sxy: [0, 0], sz: 0, sp: 0, sr: 0 }, // r: expert wrist pad roll; s*: simple cockpit (sxy = X/Y, sz = lift, sp/sr = wrist stick pitch / J5)
  stepIdx: 1,
  lastTick: 0, lastInput: 0, tailUntil: 0, stallSince: 0,
  gripJog: 0,                 // -1 (close) .. +1 (open) continuous rate jog
  status: 'idle', msg: '', solveUs: null, restInflight: false, sending: false, gripDrag: false, gripGestureBlocked: false,
  cartHoldActive: false, cartActionId: null, cartActionUntil: 0, cartReq: null, stepActionId: null,
};

/* =================================================================
   Helpers
   ================================================================= */
/* Cause and next step for the codes armd and the page give for common refusals (errWhy). A toast with one of
   them shows it under its message; OPERATOR_REQUIRED adds an Unlock button (opts.path / opts.body name the
   refused request for the dialog's reason, opts.retry runs after the unlock: only for requests that do not move
   the arm). Numeric HTTP statuses are not mapped here: the call site knows what a 502 means. */
const EC_KEYS = {
  OPERATOR_REQUIRED: 'err.operator_required', LEASE_REQUIRED: 'err.nolease', NO_LEASE: 'err.nolease', LEASE_BUSY: 'ec.lease_busy',
  LEASE_LOST: 'ec.lease_lost', NOT_ARMED: 'ec.not_armed', RATE_LIMITED: 'ec.rate', INSECURE_TRANSPORT: 'ec.insecure',
  VISION_DOWN: 'ec.vision_down', VISION_TIMEOUT: 'ec.vision_timeout', MODEL_NOT_LOADED: 'vm.noyolo', COMMAND_TIMEOUT: 'err.cmdtimeout',
  VISION_BUSY: 'ec.vision_busy', ION_BUDGET: 'ec.ion_budget', MODEL_NOT_FOUND: 'ec.model_nf',
  MODEL_SWITCH_FAILED: 'ec.model_switch_failed', MODEL_SWITCH_REFUSED: 'ec.model_switch_refused', UNSUPPORTED: 'ec.unsupported',
};
const errWhy = (code) => (EC_KEYS[code] ? t(EC_KEYS[code]) : '');
function toast(msg, kind = '', code = '', opts = null) {
  const op = code === 'OPERATOR_REQUIRED';
  // the operator dialog is open and already says why
  if (op && typeof opIsOpen === 'function' && opIsOpen()) return null;
  const box = $('toasts');
  const msgText = String(msg);
  const codeText = String(code || '');
  const ms = opts && opts.ms ? opts.ms : op || (opts && opts.act) ? 9000 : kind === 'err' || kind === 'warn' ? 4200 : 2600;
  const dup = [...box.children].find((x) => x._toastMsg === msgText);
  const incident = opts && opts.incident;
  if (dup) {
    const keep = (!codeText || dup._toastCode === codeText) && !(opts && (opts.act || opts.retry));
    clearTimeout(dup._toastTimer);
    if (keep) {
      // The newer incident takes over this toast: the one it presented before is replaced.
      if (incident) { const was = dup._incident; dup._incident = incident; dup.dataset.incident = incident; if (was) lgPresentationEnd(was); }
      dup._toastTimer = setTimeout(() => dup.remove(), ms); return dup;
    }
    dup.remove();
  }
  const el = document.createElement('div');
  el.className = 'toast ' + kind;
  el._toastMsg = msgText;
  el._toastCode = codeText;
  if (incident) { el._incident = incident; el.dataset.incident = incident; }
  const why = errWhy(code);
  if (why && !msgText.includes(why)) {
    const tx = document.createElement('span'); tx.className = 'toast-txt';
    const a = document.createElement('span'); a.textContent = msg;
    const b = document.createElement('span'); b.className = 'toast-why'; b.textContent = why;
    tx.append(a, b); el.appendChild(tx);
  } else el.textContent = msg;
  if (code && !op) { const c = document.createElement('code'); c.textContent = code; el.appendChild(c); }
  if (opts && opts.act) {
    const btn = document.createElement('button');
    btn.type = 'button'; btn.className = 'btn btn-primary toast-act'; btn.textContent = opts.act.label;
    btn.addEventListener('click', () => { el.remove(); opts.act.fn(); });
    el.classList.add('has-act'); el.appendChild(btn);
  } else if (op && S.auth.enforced) {
    const btn = document.createElement('button');
    btn.type = 'button'; btn.className = 'btn btn-primary toast-act'; btn.textContent = t('op.unlock');
    btn.addEventListener('click', () => {
      el.remove();
      const o = opts || {};
      opRequire(o.path || '', o.body, { retry: !!o.retry }).then((ok) => { if (ok && o.retry) o.retry(); });
    });
    el.classList.add('has-act'); el.appendChild(btn);
  }
  box.appendChild(el);
  placeToasts();
  el._toastTimer = setTimeout(() => el.remove(), ms);
  while (box.children.length > 3) { clearTimeout(box.firstChild._toastTimer); box.firstChild.remove(); }
  return el;
}
// Toasts never cover Stop, E-stop, Enable or the lease/status line: when the default (top) placement would,
// the container moves to the bottom centre (.at-bottom). Re-checked on each toast, resize and scroll.
const TOAST_KEEP_CLEAR = ['btn-stop', 'btn-estop', 'btn-enable', 'lease-status', 'fault-msg', 'tidy-bar-stop'];
let toastPlaceRaf = 0;
function placeToasts() {
  const box = $('toasts');
  if (!box || !box.children.length) return;
  box.style.top = ''; box.style.bottom = ''; box.style.maxHeight = ''; box.style.overflowY = '';
  box.classList.remove('at-bottom');
  const protectedRects = TOAST_KEEP_CLEAR.map((id) => $(id)).filter((e) => e && !e.hidden && e.getClientRects().length).map((e) => e.getBoundingClientRect());
  const overlaps = (tr) => protectedRects.some((r) => tr.left < r.right && r.left < tr.right && tr.top < r.bottom && r.top < tr.bottom);
  const hit = overlaps(box.getBoundingClientRect());
  box.classList.toggle('at-bottom', hit);
  if (hit && overlaps(box.getBoundingClientRect())) {
    const horizontal = box.getBoundingClientRect();
    const spans = protectedRects
      .filter((r) => horizontal.left < r.right && r.left < horizontal.right)
      .map((r) => ({ start: Math.max(8, r.top - 4), end: Math.min(window.innerHeight - 8, r.bottom + 4) }))
      .sort((a, b) => a.start - b.start);
    const merged = [];
    for (const span of spans) {
      const last = merged[merged.length - 1];
      if (last && span.start <= last.end) last.end = Math.max(last.end, span.end);
      else merged.push({ ...span });
    }
    let cursor = 8, best = { start: 8, end: 8 };
    for (const span of merged) {
      if (span.start - cursor > best.end - best.start) best = { start: cursor, end: span.start };
      cursor = Math.max(cursor, span.end);
    }
    if (window.innerHeight - 8 - cursor > best.end - best.start) best = { start: cursor, end: window.innerHeight - 8 };
    box.classList.remove('at-bottom');
    box.style.top = best.start + 'px'; box.style.bottom = 'auto';
    box.style.maxHeight = Math.max(1, best.end - best.start) + 'px'; box.style.overflowY = 'auto';
    // The constrained rectangle is the final authority; retain an explicit marker for browser regression checks.
    box.dataset.keepClear = overlaps(box.getBoundingClientRect()) ? 'failed' : 'ok';
  } else {
    box.dataset.keepClear = 'ok';
  }
}
const queuePlaceToasts = () => { if (!toastPlaceRaf) toastPlaceRaf = requestAnimationFrame(() => { toastPlaceRaf = 0; placeToasts(); }); };
window.addEventListener('resize', queuePlaceToasts);
window.addEventListener('scroll', queuePlaceToasts, { capture: true, passive: true });
if (typeof MutationObserver !== 'undefined') {
  const toastGuardObserver = new MutationObserver(queuePlaceToasts);
  for (const id of TOAST_KEEP_CLEAR) {
    const e = $(id);
    if (e) toastGuardObserver.observe(e, { subtree: true, childList: true, attributes: true, characterData: true });
  }
  // Any removal of a toast (expiry, eviction, action, dismissal) ends the presentation of the incident it carried.
  const tb = $('toasts');
  if (tb) new MutationObserver((ms) => { for (const m of ms) for (const n of m.removedNodes) if (n._incident && !n.isConnected) lgPresentationEnd(n._incident); }).observe(tb, { childList: true });
}
// Removes the toasts showing `msg` (a toast whose statement no longer holds).
function dismissToast(msg) {
  const box = $('toasts');
  if (!box) return;
  for (const x of [...box.children]) if (x._toastMsg === String(msg)) { clearTimeout(x._toastTimer); x.remove(); }
}
function buzz(ms) { if (navigator.vibrate) try { navigator.vibrate(ms); } catch (_) {} }
function store(k, v) { try { if (v === undefined) return localStorage.getItem(k); localStorage.setItem(k, v); } catch (_) {} return null; }

const actuatorPaths = new Set(['/api/v1/mode/gravity_comp', '/api/v1/torque', '/api/v1/arm', '/api/v1/motion/home', '/api/v1/motion/jog', '/api/v1/motion/servo', '/api/v1/motion/unload', '/api/v1/motion/stop', '/api/v1/safety/clear_fault']);
const pendingCommands = new Map();
let nextRequestId = 0;
// An epoch change rejects pending commands except those sent with opts.keepAcrossEpoch: their own terminal may
// latch a fault (a partial Restore) and still arrives on the same socket under the same request id.
function rejectPendingCommands(message, epochChange = false) {
  for (const [id, pending] of pendingCommands) {
    if (epochChange && pending.keepAcrossEpoch) continue;
    clearTimeout(pending.timer); pending.reject(new Error(message)); pendingCommands.delete(id);
  }
}
function syncEpoch(epoch) {
  if (!Number.isSafeInteger(epoch) || epoch < 0) return;
  if (S.epoch != null && epoch < S.epoch) return;
  const changed = S.epoch !== epoch;
  lgEpoch(epoch); // first: an unknown outcome created by the rejection below belongs to the new epoch
  if (S.epoch != null && changed) {
    rejectPendingCommands(t('err.epoch'), true);
    invalidateControlIntents();
  }
  S.epoch = epoch;
  if (changed) msSyncScope();
}
function formatWorkspaceViolation(o) {
  if (!o || typeof o !== 'object') return '';
  if (o.return_unverified === true || (o.witness && o.witness.kind === 'return_unverified')) {
    const constraint = (typeof o.constraint_id === 'string' && o.constraint_id)
      || (typeof o.geometry_id === 'string' && o.geometry_id)
      || 'workspace';
    const jog = o.advice && typeof o.advice === 'object' && typeof o.advice.label === 'string' && o.advice.label
      ? o.advice.label : '';
    return jog ? t('ws.return_unverified_advice', { constraint, jog }) : t('ws.return_unverified', { constraint });
  }
  if (!o.constraint_id) return '';
  const cid = o.constraint_id, gid = (typeof o.geometry_id === 'string' && o.geometry_id) || 'end_origin';
  const raw = String(o.reason || o.message || '');
  if (/^(?:invalid workspace check\b|.+sweep could not verify\b)/i.test(raw)) return '';
  if (/^box_(?:min|max)_[xyz]$/.test(cid)) {
    const partKey = gid === 'camera_mount' ? 'ws.part.camera' : gid.startsWith('capsule:') ? 'ws.part.arm' : 'ws.part.gripper';
    const distM = /\bis\s+(\d+(?:\.\d+)?)\s*(cm|mm)\b/i.exec(raw) || /(\d+(?:\.\d+)?)\s*(cm|mm)/i.exec(raw);
    const usePark = /\bpress Park\b/i.test(raw) || /would go .* deeper/i.test(raw);
    const args = { part: t(partKey), gid, edge: t('ws.edge.' + cid), dir: t('ws.dir.' + cid), cid, escape: t(usePark ? 'ws.escape.park' : 'ws.escape.home') };
    const wm = /box_(?:min|max)_[xyz]\s+(-?\d+(?:\.\d+)?)\s*m,\s*limit\s+(-?\d+(?:\.\d+)?)\s*m;\s*previous depth\s+(\d+(?:\.\d+)?\s*(?:m|mm)),\s*new depth\s+(\d+(?:\.\d+)?\s*(?:m|mm))(?:;\s*this move would go\s+(\d+(?:\.\d+)?\s*mm)\s+deeper)?/i.exec(raw);
    if (distM && wm) {
      const wArgs = { ...args, dist: distM[1] + ' ' + distM[2].toLowerCase(), val: wm[1], lim: wm[2], prev: wm[3], depth: wm[4] };
      return wm[5] ? t('ws.box_edge_witness_deep', { ...wArgs, delta: wm[5] }) : t('ws.box_edge_witness', wArgs);
    }
    if (distM) return t('ws.box_edge', { ...args, dist: distM[1] + ' ' + distM[2].toLowerCase() });
    return raw ? '' : t('ws.box_edge_nocm', args);
  }
  if (cid === 'sweep_budget') {
    const koM = /^path check near keep-out box '(.+)' needs more than (\d+) FK evaluations;\s*(.+)$/i.exec(raw);
    if (koM) {
      return t(/\bpress Park\b/i.test(koM[3]) ? 'ws.sweep_budget_keepout_park' : 'ws.sweep_budget_keepout', { name: koM[1], n: koM[2], gid });
    }
    const unM = /^return path could not be checked \(needs more than (\d+) FK evaluations\);.*?(?:\(near (box_(?:min|max)_[xyz]|max_reach|floor_z|self_collision:.+?) on (.+)\))?$/i.exec(raw);
    if (!unM) return '';
    const n = unM[1], blk = unM[2] || '', blkGid = unM[3] || gid;
    const jogKey = /^box_(?:min|max)_[xyz]$/.test(blk) ? 'ws.jog.' + blk : blk === 'max_reach' ? 'ws.jog.max_reach'
      : blk === 'floor_z' ? 'ws.jog.floor_z' : blk.startsWith('self_collision:') ? 'ws.jog.self_collision' : 'ws.jog.inward';
    const ctx = blk ? t('ws.sweep_budget_ctx', { blk, gid: blkGid }) : '';
    return t('ws.sweep_budget', { n, dir: t(jogKey), ctx });
  }
  if (cid === 'max_reach') {
    const rm = /reach\s+(\d+(?:\.\d+)?)\s*m\s*\(limit\s+(\d+(?:\.\d+)?)\s*m,\s*new depth\s+(\d+(?:\.\d+)?\s*(?:m|mm))\s+over,\s*previous depth\s+(\d+(?:\.\d+)?\s*(?:m|mm))(?:;\s*this move would go\s+(\d+(?:\.\d+)?\s*mm)\s+deeper)?\)/i.exec(raw);
    if (rm) {
      const rArgs = { gid, val: rm[1], lim: rm[2], depth: rm[3], prev: rm[4] };
      return rm[5] ? t('ws.max_reach_deep', { ...rArgs, delta: rm[5] }) : t('ws.max_reach', rArgs);
    }
  }
  return '';
}
function formatWsDist(depthM) {
  if (typeof depthM !== 'number' || !Number.isFinite(depthM) || depthM <= 0) return '';
  if (depthM >= 0.001) return (depthM * 100).toFixed(1) + ' cm';
  return Math.max(0.1, depthM * 1000).toFixed(1) + ' mm';
}
function wsEdgeAndDir(edgeId) {
  if (!edgeId || typeof edgeId !== 'string') {
    return { edge: t('ws.edge.unknown'), dir: t('ws.dir.unknown') };
  }
  if (edgeId.startsWith('keepout:')) {
    const name = edgeId.slice('keepout:'.length) || '?';
    return { edge: t('ws.edge.keepout', { name }), dir: t('ws.dir.keepout', { name }) };
  }
  const ek = 'ws.edge.' + edgeId, dk = 'ws.dir.' + edgeId;
  return {
    edge: t(ek) !== ek ? t(ek) : edgeId,
    dir: t(dk) !== dk ? t(dk) : t('ws.dir.unknown'),
  };
}
function formatGcWorkspaceBanner(gc) {
  if (!gc || !gc.workspace_outside) return '';
  const { edge } = wsEdgeAndDir(gc.workspace_edge);
  const dist = formatWsDist(gc.workspace_depth_m);
  return dist ? t('gc.ws.banner', { edge, dist }) : t('gc.ws.banner_nodist', { edge });
}
function formatGcExitBlocked(gc) {
  if (!gc || !gc.workspace_outside) return '';
  const { edge, dir: fallbackDir } = wsEdgeAndDir(gc.workspace_edge);
  const rk = gc.workspace_recovery_dir ? 'ws.rdir.' + gc.workspace_recovery_dir : '';
  const dir = rk && t(rk) !== rk ? t(rk) : fallbackDir;
  const dist = formatWsDist(gc.workspace_depth_m);
  return dist
    ? t('gc.ws.exit_blocked', { edge, dist, dir })
    : t('gc.ws.exit_blocked_nodist', { edge, dir });
}
function formatGcExitOutsideError(response) {
  if (!response || typeof response !== 'object') return t('err.gc_exit_outside_workspace');
  const raw = String(response.message || response.reason || '');
  if (response.workspace_unverified === true || /could not be verified/i.test(raw)) {
    return LANG === 'en' && raw ? raw : t('err.gc_exit_workspace_unverified');
  }
  if (LANG === 'en' && raw) return raw;
  const cid = response.workspace_edge || response.constraint_id || '';
  if (cid) {
    const { edge } = wsEdgeAndDir(cid);
    const dist = formatWsDist(response.workspace_depth_m);
    if (dist) return t('gc.ws.banner', { edge, dist });
    const distMatch = /(\d+(?:\.\d+)?)\s*(cm|mm)/i.exec(raw);
    return distMatch
      ? t('gc.ws.banner', { edge, dist: distMatch[1] + ' ' + distMatch[2].toLowerCase() })
      : t('gc.ws.banner_nodist', { edge });
  }
  const tailMatch = /\((box_(?:min|max)_[xyz]|max_reach|floor_z|keepout:.+?)\);/.exec(raw);
  if (tailMatch) {
    const { edge } = wsEdgeAndDir(tailMatch[1]);
    const distMatch = /(\d+(?:\.\d+)?)\s*(cm|mm)/i.exec(raw);
    return distMatch
      ? t('gc.ws.banner', { edge, dist: distMatch[1] + ' ' + distMatch[2].toLowerCase() })
      : t('gc.ws.banner_nodist', { edge });
  }
  return t('err.gc_exit_outside_workspace');
}
function formatMotorTimeoutUnset(response) {
  const base = String(response.message || response.error || '').trim();
  const repair = typeof response.repair === 'string' ? response.repair.trim() : '';
  const joints = Array.isArray(response.joints) ? response.joints : [];
  const obs = response.observed && typeof response.observed === 'object' ? response.observed : null;
  let text = base;
  if (!text) {
    text = joints.length
      ? 'MOTOR_TIMEOUT_UNSET (' + joints.map((j) => (obs && obs[j] !== undefined ? `${j}=${obs[j]}` : j)).join(', ') + ')'
      : 'MOTOR_TIMEOUT_UNSET';
  }
  if (repair && !text.includes(repair)) {
    text = text.endsWith('.') ? `${text} ${repair}` : `${text}. ${repair}`;
  }
  return text;
}
/* ---- Recovery incident ledger (1.6.3 cockpit-refusal-ledger-design) ----
   One accepted command terminal creates at most one incident with exactly one owner: motor_settings (its banner),
   latch (the Feetech banner), toast, or fault (the status line, the inline torque-off text, or the PIN dialog for
   OPERATOR_REQUIRED). lgRoute assigns the owner when the reply arrives; entries retire only on events (terminal,
   accepted observation, epoch / boot / driver generation, user action, end of a presentation). Renders only read. */
const LEDGER = { seq: 0, run: 0, sock: 0, sockFence: 0, epoch: null, gen: null, invalidAt: 0, enableAck: 0, entries: [] };
const PI_CODES = new Set(['FEETECH_POSITION_INHIBITED', 'FEETECH_POSITION_INHIBITED_DISARM_REQUIRED', 'FEETECH_POSITION_INHIBITED_REST_REQUIRED',
  'FEETECH_POSITION_INHIBITED_BLOCKING_STATUS', 'FEETECH_POSITION_INHIBITED_CALLER_NOT_AUTHORIZED', 'FEETECH_POSITION_INHIBITED_RECOVERY_UNCONFIRMED']);
const LG_BUSY = new Set(['DRIVER_BUSY', 'MOTION_BUSY', 'FAULT_ACTIVE', 'ESTOP_ACTIVE']);
const lgObj = (v) => (v && typeof v === 'object' && !Array.isArray(v) ? v : {});
const lgFlat = (r) => Object.assign({}, lgObj(r && r.details), lgObj(r));
const lgLive = (pred) => LEDGER.entries.filter((e) => !e.retired && pred(e));
const lgLatest = (pred) => { const a = lgLive(pred); return a.length ? a[a.length - 1] : null; };
const lgEl = (id) => (typeof document !== 'undefined' && document.getElementById ? document.getElementById(id) : null);
function lgRetire(e, why) {
  if (!e || e.retired) return;
  e.retired = why;
  const box = e.presented === 'toast' ? lgEl('toasts') : null;
  const el = box && [...box.children].find((x) => x._incident === e.id);
  if (el) { clearTimeout(el._toastTimer); el.remove(); }
}
const lgRetireAll = (pred, why) => lgLive(pred).forEach((e) => lgRetire(e, why));
const lgSockId = () => (S.ws ? S.ws.lgId || (S.ws.lgId = ++LEDGER.sock) : 0);
// Dispatch: the source control and scope are captured when the request leaves; sent_seq shares the clock with entry ids.
function lgDispatch(src, extra = null) {
  const latch = typeof piKey === 'function' && typeof piInhObs === 'function' ? piKey(piInhObs()) || null : null;
  return Object.assign({ src: src || null, sent_seq: ++LEDGER.seq, run: LEDGER.run, ws_id: lgSockId(), epoch: S.epoch, latch_key: latch, done: false }, extra);
}
const lgFlow = (src) => ({ main: 'enable', latch: 'enable', latch_off: 'torque_off', clear: 'clear', restore: 'restore' }[src] || 'other');
const lgUnknown = (err) => !!err && (err.code === 'COMMAND_TIMEOUT' || (!err.status && !err.reply));
// Typed J7 evidence only from distinct integer register values (null or strings are not coerced).
function lgJ7(d) {
  const m = d && d.ctrl_mode_readback_mismatch;
  return m && m.joint === 7 && Number.isSafeInteger(m.expected) && Number.isSafeInteger(m.observed) && m.expected !== m.observed ? { joint: 7, expected: m.expected, observed: m.observed } : null;
}
// The matching fault presentation: the status line showing this stop.
function lgFaultShown(code) {
  const fm = lgEl('fault-msg');
  return !!(fm && fm.classList.contains('show') && fm.getClientRects().length && isLive() && S.state === (code === 'ESTOP_ACTIVE' ? 'EStop' : 'Fault'));
}
// The routing function (state table): {owner, kind}, or null when no incident is created.
function lgRoute(req, d, err) {
  const src = req.src, code = String((err && err.code) || '');
  if (src === 'restore') return { owner: 'motor_settings', kind: 'restore' };
  if (code === 'MOTOR_NO_REPLY') return { owner: 'motor_settings', kind: 'no_reply' };
  if (code === 'MOTOR_TIMEOUT_UNSET') return { owner: 'motor_settings', kind: 'timeout' };
  if ((code === 'ENABLE_FAILED' || code === 'CLEAR_FAULT_REJECTED') && Number.isSafeInteger(d.epoch_id) && lgJ7(d)) return { owner: 'motor_settings', kind: 'j7' };
  if (!src) return null;
  // REST (non-quiet): transport failure or abort after dispatch = unknown outcome; any other refusal = toast.
  if (src === 'rest') return { owner: 'toast', kind: lgUnknown(err) ? 'unknown' : 'refusal' };
  // The first clear-fault refusal while waiting for a heartbeat or probe reply is retried silently.
  if (src === 'clear' && !req.retried && code === 'CLEAR_FAULT_REJECTED' && /heartbeat|CAN TX probe sent/i.test(err.message || '')) return null;
  if (lgUnknown(err)) return src === 'latch' || src === 'latch_off' ? { owner: 'latch', kind: src === 'latch' ? 'unknown_enable' : 'unknown_torque_off' } : { owner: 'toast', kind: 'unknown' };
  if (src === 'latch_off') return { owner: 'latch', kind: 'torque_off_refused' };
  if (PI_CODES.has(code) || (src === 'latch' && LG_BUSY.has(code))) return { owner: 'latch', kind: 'refusal' };
  if (src === 'main' && (code === 'FAULT_ACTIVE' || code === 'ESTOP_ACTIVE') && lgFaultShown(code)) return { owner: 'fault', kind: 'stopped', state: S.state };
  if (src === 'clear' && code === 'TORQUE_OFF_WOULD_DROP') return { owner: 'fault', kind: 'inline' };
  return { owner: 'toast', kind: 'refusal' };
}
// The single completion path of a dispatched request (WS terminal, timeout, epoch rejection, REST reply). Returns the
// error to reject with; `incident` names the entry whose owner presents it, so the caller presents nothing.
function lgTerminal(req, reply, err) {
  if (!req || req.done) return err;
  req.done = true;
  if (err) err.lgSeen = true;
  if (req.run !== LEDGER.run || req.ws_id < LEDGER.sockFence) return err; // fenced: an older run, or a socket before the boot binding
  const d = lgFlat(reply);
  if (err && typeof isCancelledErr === 'function' && isCancelledErr(err)) return err;
  const cur = LEDGER.epoch ?? S.epoch; // right after a run reset the ledger has not seen this run's epoch yet
  if (Number.isSafeInteger(d.epoch_id) && cur != null && d.epoch_id < cur) return err; // demonstrably stale
  if (req.src === 'restore') {
    const ev = typeof msRestoreResult === 'function' ? msRestoreResult(req, reply, err) : null;
    if (ev) lgAdd({ owner: 'motor_settings', kind: 'restore', req, d, err, evidence: ev });
    return err;
  }
  if (!err) { lgSucceeded(req, d); return null; }
  if (err.code === 'MOTOR_NO_REPLY' && (!Number.isSafeInteger(d.epoch_id) || d.epoch_id !== cur
    || req.sent_seq <= Math.max(LEDGER.enableAck, lgLatest((e) => e.kind === 'no_reply')?.sent_seq ?? 0))) return err;
  const r = lgRoute(req, d, err);
  if (!r) return err;
  const e = lgAdd({ owner: r.owner, kind: r.kind, req, d, err });
  if (r.state) e.evidence.state = r.state; // the fault line presents this stop (Fault or EStop), not the next one
  err.incident = e.id;
  return err;
}
function lgAdd({ owner, kind, req, d, err, evidence = null }) {
  const e = { id: ++LEDGER.seq, kind, owner, source_control: req.src, flow: lgFlow(req.src), request_id: req.request_id ?? null, sent_seq: req.sent_seq,
    received_at: Date.now(), code: String((err && err.code) || (lgUnknown(err) ? 'NO_REPLY' : '')), epoch: Number.isSafeInteger(d.epoch_id) ? d.epoch_id : LEDGER.epoch,
    run: LEDGER.run, ws_id: req.ws_id, latch_key: req.latch_key, retried: !!req.retried, evidence, retired: null, presented: null };
  if (!evidence) {
    const hook = owner === 'motor_settings' ? (typeof msEvidenceFor === 'function' ? msEvidenceFor : null) : owner === 'latch' ? (typeof piEvidenceFor === 'function' ? piEvidenceFor : null) : null;
    const msg = String(d.message || d.error || (err && err.message) || '');
    if (e.code === 'FEETECH_POSITION_OUTSIDE_LIMITS') {
      e.evidence = { message: msg, text: t('toast.enable_fail') + formatFeetechLimitRefusal(d.joints, d.unreadable_joints, d.setting_mismatch) };
    } else if (e.code === 'FEETECH_GOAL_MISMATCH') {
      const info = d.goal_mismatch;
      const detail = Number.isInteger(info?.servo_id) && Number.isInteger(info.expected)
        ? t(Number.isInteger(info.observed) ? 'feetech.goal.mismatch' : 'feetech.goal.unverified', {
            ...info,
            register: t(info.register === 'present position' ? 'feetech.goal.present' : 'feetech.goal.target'),
          })
        : '';
      e.evidence = { message: msg, text: t('toast.enable_fail') + detail + t('feetech.goal.recovery') };
    } else {
      e.evidence = hook ? hook(e, d, err) : { message: msg, text: kind === 'inline' && typeof formatTorqueOffWouldDrop === 'function' ? formatTorqueOffWouldDrop(err) : e.flow === 'enable' ? t('toast.enable_fail') + ((err && err.message) || t('toast.enable_fail_def')) : (err && err.message) || msg };
    }
  }
  const ready = kind === 'restore' && e.evidence.receiptReady;
  if (owner === 'motor_settings' && kind !== 'restore') LEDGER.invalidAt = e.id; // an older Restore can no longer become Ready
  // A newer incident replaces its owner's previous presentation; a partial Restore's axis rows stay until Retry.
  const keepRows = (o) => o.kind === 'restore' && !o.evidence.receiptReady;
  // A Ready receipt resolves TIMEOUT refusals only: Restore does not verify J7, which stays until an Enable does.
  if (kind === 'no_reply') lgRetireAll((o) => o.kind === 'no_reply' || (o.kind === 'restore' && o.evidence.receiptReady), 'replaced');
  else if (owner !== 'toast') lgRetireAll((o) => o.owner === owner && o.kind !== 'no_reply' && (kind === 'restore' && !ready ? o.kind === 'restore' : !(keepRows(o) && kind !== 'restore') && !(ready && o.kind === 'j7')), 'replaced');
  LEDGER.entries.push(e);
  if (LEDGER.entries.length > 80) LEDGER.entries = LEDGER.entries.filter((x, i, a) => !x.retired || i >= a.length - 40);
  lgPresent(e);
  return e;
}
function lgPresent(e) {
  if (e.owner === 'fault' && e.kind === 'inline' && typeof showTorqueOffInline === 'function') { showTorqueOffInline(e.evidence.text); e.presented = 'inline'; }
  if (e.owner !== 'toast') return;
  // Presented in the same task as the reply. OPERATOR_REQUIRED: the PIN dialog is the sole presentation when it is open
  // or the caller opens it now (a first attempt: commandRPC and api do); the final attempt after an unlock opens
  // nothing, so a toast owns it.
  if (e.code === 'OPERATOR_REQUIRED' && ((typeof opIsOpen === 'function' && opIsOpen()) || !e.retried)) { e.presented = 'pin'; lgPinMark(); return; }
  const feetechLimits = e.code === 'FEETECH_POSITION_OUTSIDE_LIMITS';
  const el = toast(e.evidence.text, 'err', e.code, feetechLimits ? { incident: e.id, ms: 9000 } : { incident: e.id });
  if (feetechLimits && el) el.classList.add('feetech-limit-refusal');
  if (el) e.presented = 'toast'; else lgRetire(e, 'unpresented');
}
function lgPinMark() { const m = lgEl('op-modal'); if (m) m.dataset.incident = lgLive((x) => x.presented === 'pin').map((x) => x.id).join(' '); }
// A presentation ended (toast expiry, eviction, replacement, action, dismissal; PIN dialog closed): retire that exact id.
function lgPresentationEnd(id) {
  if (id === 'pin') { lgRetireAll((x) => x.presented === 'pin', 'pin_closed'); lgPinMark(); return; }
  const e = LEDGER.entries.find((x) => x.id === id);
  if (e && e.presented === 'toast') lgRetire(e, 'presentation_end');
}
// Success: Enable consumes prior Enable refusals and the ready receipt; torque-off and clear-fault retire only their flow.
function lgSucceeded(req, reply) {
  const flow = lgFlow(req.src);
  if (req.enable && reply.epoch_id === (LEDGER.epoch ?? S.epoch)) {
    LEDGER.enableAck = Math.max(LEDGER.enableAck, req.sent_seq);
    lgRetireAll((e) => e.kind === 'no_reply' && e.sent_seq < req.sent_seq, 'enabled');
  }
  if (flow === 'enable') lgRetireAll((e) => e.kind !== 'no_reply' && (e.flow === 'enable' || e.kind === 'timeout' || e.kind === 'j7' || (e.kind === 'restore' && e.evidence.receiptReady)), 'enabled');
  else if (flow === 'torque_off' || flow === 'clear') lgRetireAll((e) => e.flow === flow, 'succeeded');
}
// Epoch advance retires timeout, no-reply, typed J7 and latch evidence; Restore results are run-scoped.
function lgEpoch(epoch) {
  if (LEDGER.epoch != null && epoch > LEDGER.epoch) lgRetireAll((e) => (e.owner === 'latch' || e.kind === 'timeout' || e.kind === 'no_reply' || e.kind === 'j7') && !(e.epoch >= epoch), 'epoch');
  if (LEDGER.epoch == null || epoch > LEDGER.epoch) { LEDGER.epoch = epoch; LEDGER.enableAck = 0; }
}
// A confirmed boot or driver-generation change retires every old-run entry and fences its pending requests.
function lgRunChange() { LEDGER.run++; LEDGER.epoch = S.epoch ?? null; // the same frame's epoch (null on a new socket)
  LEDGER.gen = null; LEDGER.enableAck = 0; LEDGER.invalidAt = LEDGER.seq; lgRetireAll(() => true, 'run'); }
// Accepted observation: the stop it presented is gone, then the panels' evidence events.
function lgObserve() {
  lgRetireAll((e) => e.owner === 'fault' && (!isStopped() || (e.kind === 'stopped' && S.state !== e.evidence.state) || (e.kind === 'inline' && !(S.obs && S.obs.is_torqued))), 'fault_cleared');
  if (typeof msObserve === 'function') msObserve();
  if (typeof piObserve === 'function') piObserve();
}
// Freshness loss is an event too (no frame arrives to report it): the fault line disappears with the telemetry, and
// the latch banner records "not ready" for a refusal of the matching latch.
function lgFreshness() {
  if (!S.obs) return;
  if (!isLive()) lgRetireAll((e) => e.owner === 'fault' && e.kind === 'stopped', 'telemetry_lost');
  // The status line stopped being visible (diagnostics closed, another layout) while the stop lasts: a toast owns it.
  else if (!lgFaultShown(S.state === 'EStop' ? 'ESTOP_ACTIVE' : 'FAULT_ACTIVE')) for (const e of lgLive((x) => x.owner === 'fault' && x.kind === 'stopped')) { e.owner = 'toast'; lgPresent(e); }
  if (typeof piFreshnessLost === 'function') piFreshnessLost();
}
if (typeof setInterval === 'function') setInterval(lgFreshness, 100);
// Test and older-armd injection: one terminal of `src` through the same reducer.
function lgInject(src, reply) { return lgTerminal(lgDispatch(src), reply, rpcError(reply)); }
function rpcError(response) {
  let message;
  if (response.code === 'HANDOVER_SETTLING') {
    message = t('err.settling');
  } else if (response.code === 'UNSUPPORTED') {
    message = t('err.park_unsupported');
  } else if (response.code === 'COLLISION_HOLD') {
    message = t('err.collision_hold');
  } else if (response.code === 'OPERATOR_REQUIRED') {
    message = t('err.operator_required');
    opRefused();
  } else if (response.code === 'WORKSPACE_VIOLATION') {
    message = formatWorkspaceViolation(response) || response.reason || response.message || response.error || t('err.workspace');
  } else if (response.code === 'GC_EXIT_OUTSIDE_WORKSPACE') {
    message = formatGcExitOutsideError(response);
  } else if (response.code === 'MOTOR_TIMEOUT_UNSET') {
    message = formatMotorTimeoutUnset(response);
  } else if (response.code === 'MOTOR_NO_REPLY') {
    message = formatMotorNoReply(response);
  } else if (response.code === 'ADAPTER_UNQUALIFIED') {
    message = t('err.adapter_unqualified');
  } else if (['SCAN_REQUIRED', 'SCAN_RX_ERROR', 'SCAN_TX_ERROR', 'SCAN_STALE_OR_DUPLICATE', 'SCAN_MODEL_MISMATCH', 'SCAN_BUDGET_EXHAUSTED', 'SCAN_AXIS_NO_REPLY'].includes(response.code)) {
    message = t('err.' + response.code.toLowerCase());
  } else {
    message = response.message || response.error || t('err.rejected');
  }
  return Object.assign(new Error(message), { code: response.code, status: response.status, reply: response });
}
function formatMotorNoReply(response) {
  const joints = response.joints ?? response.details?.joints;
  return Array.isArray(joints) && joints.length
    ? t('err.motor_no_reply_joints', { joints: joints.join(LANG === 'zh' ? '、' : ', ') })
    : t('err.motor_no_reply');
}
function formatFeetechLimitRefusal(joints, unreadableJoints, mismatch) {
  const validJoint = (joint) => Number.isInteger(joint) && joint > 0 && joint <= 255;
  const rows = Array.isArray(joints) ? joints.filter((row) => row && validJoint(row.joint)
    && [row.present, row.min, row.max, row.mode].every(Number.isInteger)) : [];
  const unreadable = Array.isArray(unreadableJoints) ? unreadableJoints.filter(validJoint) : [];
  const setting = mismatch && Number.isInteger(mismatch.servo_id)
    && mismatch.servo_id >= 0 && mismatch.servo_id <= 253
    && ['homing offset', 'protection current', 'overload torque', 'mode', 'minimum angle limit', 'maximum angle limit'].includes(mismatch.setting)
    && [mismatch.expected, mismatch.observed].every(Number.isInteger)
    ? t(mismatch.setting.endsWith('angle limit') ? 'feetech.limits.bound' : 'feetech.limits.mismatch',
      { ...mismatch, setting: t('feetech.setting.' + mismatch.setting) })
    : '';
  if (!rows.length && !unreadable.length && !setting) return t('feetech.limits.repair_unknown');
  const name = (joint) => {
    const label = `J${joint}`, part = jointMeta(joint - 1)?.part;
    return part ? `${label} (${t(part)})` : label;
  };
  const names = (group) => group.map(name).join(LANG === 'zh' ? '、' : ', ');
  const position = rows.filter((row) => row.present < row.min || row.present > row.max).map((row) => row.joint);
  const wrongMode = rows.filter((row) => row.mode !== 0).map((row) => row.joint);
  return [
    setting,
    position.length ? t('feetech.limits.repair', { joints: names(position) }) : '',
    wrongMode.length ? t('feetech.limits.mode', { joints: names(wrongMode) }) : '',
    unreadable.length ? t('feetech.limits.unreadable', { joints: names(unreadable) }) : '',
    ...rows.map((row) => t('feetech.limits.row', { ...row, joint: name(row.joint) })),
  ].filter(Boolean).join('\n');
}
/* A command refused with OPERATOR_REQUIRED opens the operator dialog with the reason for `path`. The few
   user-initiated, repeatable ones (opCanRetry) run once more after the unlock; every other one fails as before. */
let motionIntentSeq = 0;
const MOTION_START_PATHS = new Set(['/api/v1/motion/home', '/api/v1/motion/jog', '/api/v1/motion/servo', '/api/v1/motion/unload', '/api/v1/action/move_to', '/api/v1/action/move_to_pose', '/api/v1/action/move_relative', '/api/v1/action/run_sequence', '/api/v1/action/replay', '/api/v1/action/gripper', '/api/v1/action/gripper_zero_check', '/api/v1/action/gripper_calibrate', '/api/v1/action/measure_multiview', '/api/v1/action/calib_hover']);
const isMotionStartingCommand = (path, body) => MOTION_START_PATHS.has(path) || (path === '/api/v1/action/grasp' && !(body && body.dry_run === true)) || (path === '/api/v1/torque' && !!(body && body.enable === true)) || (path === '/api/v1/mode/gravity_comp' && !(body && body.enable === false));
function commandRPC(path, body, acquire = true, timeoutMs = 2000, opts = null) {
  const snap = { ws: S.ws, epoch: S.epoch, controlEpoch: S.controlEpoch, leaseGen: S.leaseGeneration, faultKey: path === '/api/v1/safety/clear_fault' ? mitFaultKey() : null };
  return commandRPCOnce(path, body, acquire, timeoutMs, opts).catch(async (e) => {
    const waitingForProbe = /CAN TX probe sent/i.test(e?.message || '');
    if (path === '/api/v1/safety/clear_fault' && !opts?.retried && e?.code === 'CLEAR_FAULT_REJECTED' && (waitingForProbe || /heartbeat/i.test(e.message || ''))) {
      const retryGen = S.leaseGeneration;
      if (S.ws !== snap.ws || retryGen == null || (snap.leaseGen != null && retryGen !== snap.leaseGen)) throw cancelledError();
      if (!waitingForProbe) sendHeartbeat(S.ws);
      await new Promise((r) => setTimeout(r, waitingForProbe ? 260 : 60));
      if (S.ws !== snap.ws || S.epoch !== snap.epoch || S.controlEpoch !== snap.controlEpoch || S.leaseGeneration !== retryGen || (snap.faultKey != null && mitFaultKey() !== snap.faultKey)) throw cancelledError();
      return commandRPCOnce(path, body, false, timeoutMs, { ...opts, retried: true });
    }
    if (e.code !== 'OPERATOR_REQUIRED') throw e;
    const expectedGen = snap.leaseGen != null ? snap.leaseGen : S.leaseGeneration;
    const unlocked = opRequire(path, body);
    if (!opCanRetry(path, body)) throw e;
    return unlocked.then(async (ok) => {
      if (!ok) throw e;
      await wsOpen(5000);
      if ((opts && opts.controlSnap && !isControlSnapValid(opts.controlSnap))
        || S.ws !== snap.ws || S.epoch !== snap.epoch || S.controlEpoch !== snap.controlEpoch || S.leaseGeneration !== expectedGen) throw cancelledError();
      return commandRPCOnce(path, body, acquire, timeoutMs, { ...opts, retried: true }); // the final attempt: it always has an owner
    });
  });
}
function commandRPCOnce(path, body, acquire = true, timeoutMs = 2000, opts = null) {
  const refused = armGate(path, body, opts && opts.arm); // the descriptor gate: nothing leaves for a refused command
  if (refused) return Promise.reject(refused);
  const isDryRunGrasp = path === '/api/v1/action/grasp' && !!(body && body.dry_run === true);
  if (isDryRunGrasp) {
    if (!S.ws || S.ws.readyState !== 1) return Promise.reject(Object.assign(new Error(t('err.disconnected')), { code: 'CONNECTION' }));
    const request_id = ++nextRequestId, ws = S.ws;
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => { pendingCommands.delete(request_id); reject(Object.assign(new Error(t('err.cmdtimeout')), { code: 'COMMAND_TIMEOUT' })); }, timeoutMs);
      pendingCommands.set(request_id, { resolve, reject, timer, ws, epoch: S.epoch });
      const payload = { type: 'command', request_id, path, body: body || {}, client_id: CLIENT_ID };
      if (S.leaseGeneration != null) payload.generation = S.leaseGeneration;
      if (S.epoch != null) payload.epoch_id = S.epoch;
      try { ws.send(JSON.stringify(payload)); } catch (error) { clearTimeout(timer); pendingCommands.delete(request_id); reject(error); }
    });
  }
  if (opts && opts.controlSnap && !isControlSnapValid(opts.controlSnap)) return Promise.reject(cancelledError());
  if (path === '/api/v1/motion/stop') {
    if (!S.ws || S.ws.readyState !== 1 || S.leaseGeneration == null || S.epoch == null) return Promise.reject(Object.assign(new Error(t('err.nolease')), { code: 'LEASE_REQUIRED' }));
  } else if (acquire && S.leaseGeneration == null) {
    if (opts && opts.directLease) {
      const snap = { ws: S.ws, epoch: S.epoch, controlEpoch: S.controlEpoch, faultKey: path === '/api/v1/safety/clear_fault' ? mitFaultKey() : null };
      return acquireLeaseDirect().then(async () => {
        if (path === '/api/v1/safety/clear_fault' && S.faultCode === 'WATCHDOG_TIMEOUT') {
          await new Promise((r) => setTimeout(r, 40));
        }
        if (S.ws !== snap.ws || S.epoch !== snap.epoch || S.controlEpoch !== snap.controlEpoch || (snap.faultKey != null && mitFaultKey() !== snap.faultKey)) throw cancelledError();
        return commandRPCOnce(path, body, false, timeoutMs, opts);
      });
    }
    return requireLeaseOrPrompt();
  }
  if (!S.ws || S.ws.readyState !== 1 || S.leaseGeneration == null || S.epoch == null) {
    return Promise.reject(Object.assign(new Error(t('err.nolease')), { code: 'LEASE_REQUIRED' }));
  }
  const request_id = ++nextRequestId, ws = S.ws;
  const enable = (path === '/api/v1/torque' || path === '/api/v1/arm') && body?.enable === true;
  if (path !== '/api/v1/motion/stop') S.lastIntentAt = Date.now();
  // Every settlement goes through the ledger's completion path, which reduces it before the promise settles.
  const lg = lgDispatch(opts && opts.ledger, { request_id, enable, op: opts && opts.op, retried: !!(opts && opts.retried) });
  return new Promise((resolve0, reject0) => {
    const resolve = (v) => { lgTerminal(lg, v, null); resolve0(v); };
    const reject = (e) => reject0(lgTerminal(lg, e && e.reply, e) || e);
    const timer = setTimeout(() => {
      pendingCommands.delete(request_id);
      reject(Object.assign(new Error(t('err.cmdtimeout')), { code: 'COMMAND_TIMEOUT' }));
    }, timeoutMs);
    pendingCommands.set(request_id, { resolve, reject, timer, ws, epoch: S.epoch, keepAcrossEpoch: !!(opts && opts.keepAcrossEpoch) });
    try { ws.send(JSON.stringify({ type: 'command', request_id, path, body: body || {}, generation: S.leaseGeneration, epoch_id: S.epoch, client_id: CLIENT_ID })); if (isMotionStartingCommand(path, body)) motionIntentSeq++; }
    catch (error) { clearTimeout(timer); pendingCommands.delete(request_id); lg.done = true; reject0(error); } // never dispatched
  });
}
async function api(path, body, { quiet = false, method = 'POST', directLease = false, ledger = null, arm = null } = {}) {
  if (method === 'POST' && actuatorPaths.has(path)) {
    try { const data = await commandRPC(path, body, true, 2000, directLease || ledger || arm ? { directLease, ledger, arm } : null); syncEpoch(data.epoch_id); return data; }
    catch (error) { if (!quiet && !isCancelledErr(error) && !error.incident && error.code !== 'MOTOR_NO_REPLY') toast(error.message, 'err', error.code); throw error; }
  }
  const refused = method === 'GET' ? null : armGate(path, body, arm);
  if (refused) throw refused;
  const t0 = performance.now(), reqWs = S.ws, lg = lgDispatch(quiet ? null : 'rest');
  S.lastReqAt = Date.now();
  let res;
  const controller = new AbortController();
  const requestTimeout = setTimeout(() => controller.abort(), path === '/api/v1/safety/e_stop' ? 700 : 4000);
  try {
    res = await fetch(path, {
      signal: controller.signal,
      method,
      headers: body !== undefined ? { 'Content-Type': 'application/json' } : undefined,
      body: body !== undefined ? JSON.stringify(body) : undefined,
    });
  } catch (e) {
    // Transport failure or abort after dispatch on the same socket: one unknown outcome (a toast for a non-quiet
    // request); the rethrown error carries its incident id. A replaced socket's request is fenced.
    if (S.ws === reqWs) { const x = lgTerminal(lg, null, Object.assign(new Error(t('err.reqfail')), { code: path })); try { e.lgSeen = true; if (x.incident) e.incident = x.incident; } catch (_) {} } else lg.done = true;
    throw e;
  } finally { clearTimeout(requestTimeout); }
  const dt = performance.now() - t0;
  S.rtt = S.rtt == null ? dt : S.rtt * 0.8 + dt * 0.2;
  let data = null;
  try { data = await res.json(); } catch (_) {}
  if (!res.ok) {
    const err = new Error((data && (data.message || data.error)) || ('HTTP ' + res.status));
    err.code = (data && data.code) || String(res.status);
    err.status = res.status;
    // Same rule as WS terminals: a reply from a replaced socket or an older safety epoch is not current evidence.
    const current = S.ws === reqWs && !(data && Number.isSafeInteger(data.epoch_id) && S.epoch != null && data.epoch_id < S.epoch);
    if (err.code === 'MOTOR_TIMEOUT_UNSET' && data) err.message = formatMotorTimeoutUnset(Object.assign({}, data.details || {}, data));
    if (err.code === 'MOTOR_NO_REPLY' && data) err.message = formatMotorNoReply(data);
    err.reply = data;
    // armd stamps REST rest/TIMEOUT refusals with the request's epoch: one without it, or from an older epoch, is dropped.
    if (err.code === 'OPERATOR_REQUIRED') { err.message = t('err.operator_required'); opRequire(path, body); }
    if (current && (err.code !== 'MOTOR_TIMEOUT_UNSET' || Number.isSafeInteger(data && data.epoch_id))) lgTerminal(lg, data, err);
    throw err;
  }
  if (data && method !== 'GET' && S.ws === reqWs) syncEpoch(data.epoch_id);
  lgTerminal(lg, data, null);
  return data;
}

function parseState(s) {
  if (typeof s === 'string') return { name: s, detail: '' };
  if (s && typeof s === 'object') {
    const name = Object.keys(s)[0];
    if (name !== 'Fault') return { name, detail: '' };
    const r = s.Fault;
    if (typeof r === 'string') return { name, detail: r };
    const kind = Object.keys(r || {})[0] || 'Unknown';
    const v = r[kind];
    let detail = kind;
    if (kind === 'JointLimitExceeded' && v) detail = t('fault.limit', { name: v.joint_name, val: (v.value * DEG).toFixed(1) });
    else if (kind === 'ThermalTrip' && v) detail = t('fault.thermal', { j: v.joint_idx + 1, temp: Number(v.temperature).toFixed(1), limit: v.limit });
    else if (kind === 'Other') detail = String(v);
    return { name, detail };
  }
  return { name: 'Unknown', detail: '' };
}
const isLive = (staleMs = CFG.staleMs) => S.obs && Date.now() - S.obsAt < staleMs;
// Joint feedback fit for a pose sample (hand-eye capture, wizard settle): armd calls it valid (`feedback_valid`,
// judged against the profile's feedback bound) and every joint's feedback age is within FEEDBACK_FRESH_MS (the bound
// the status bar uses for "fresh"). An observation can carry a fresh receipt time with frozen joints and the last
// velocity, so neither the receipt time nor zero velocity says the joints are current.
// 'ok' | 'offline' | 'invalid' (feedback_valid false) | 'old' (a joint's age missing or above the bound).
const FEEDBACK_FRESH_MS = 250;
function jointFeedbackState(o = S.obs) {
  if (!o || !isLive() || !Array.isArray(o.positions)) return 'offline';
  if (o.feedback_valid === false) return 'invalid';
  const ages = o.feedback_age_ms;
  if (Array.isArray(ages) && ages.length) {
    const n = Math.min(S.dof || ages.length, ages.length);
    for (let i = 0; i < n; i++) if (!(Number.isFinite(ages[i]) && ages[i] <= FEEDBACK_FRESH_MS)) return 'old';
  }
  return 'ok';
}
const obsFresh = () => !!(S.ws && S.ws.readyState === 1 && S.wsObsSeen && S.obsWs === S.ws && isLive());
const canSendStop = () => !!(S.ws && S.ws.readyState === 1 && S.leaseGeneration != null && S.epoch != null);
const isOperational = () => S.state === 'Armed' || S.state === 'Moving';
// collision guard protective stop (observation.collision.active): enabled, but motion commands are held
const colHold = () => !!(S.obs && S.obs.collision && S.obs.collision.active);
const canMove = () => ARM.valid && isOperational() && !colHold();
const CONTROL_INPUT_SEL = '.disc, .pad, .preset, .ex-pre-btn, #btn-home, #btn-pose, #s-grip, #grip-range, .jbtn, .pose-go, #btn-gc';
const pageHasControl = () => !!(isLive() && isOperational() && !colHold() && S.leaseGeneration != null);
function syncControlInputsUi(active) {
  document.body.classList.toggle('controls-unavailable', !active);
  const state = active ? 'active' : 'unavailable';
  for (const el of document.querySelectorAll(CONTROL_INPUT_SEL)) {
    if (el.dataset.controlState !== state) el.dataset.controlState = state;
  }
}
const isStopped = () => S.state === 'EStop' || S.state === 'Fault';
const gripFrac = (rad) => clamp((rad - CFG.gripClosed) / (CFG.gripOpen - CFG.gripClosed), 0, 1);
const gripRad = () => CFG.gripClosed + (S.grip ?? 0) * (CFG.gripOpen - CFG.gripClosed);
// While rate-jogging, keep the commanded opening within gripLead of the real jaw so
// releasing stops promptly and a reversal acts at once (no wound-up target).
const gripNoWindup = (frac, measuredRad) => {
  const lead = CFG.gripLead / Math.abs(CFG.gripOpen - CFG.gripClosed), m = gripFrac(measuredRad);
  return clamp(frac, m - lead, m + lead);
};

