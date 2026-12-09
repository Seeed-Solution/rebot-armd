/* =================================================================
   Arm UI descriptor and command gate.
   ARM: one frozen object per /api/v1/observation/schema, built only from the validated `ui` block armd
   publishes (control family, calibration operations, presets, jog signs) plus joints, limits and jaw.
   armUi.allows(kind, detail) is the single authority on what the cockpit may offer and send for it:
   the UI hides controls with it, and every motion / action command passes armGate (commandRPC, api)
   or armSendFrame (WS servo and preset frames) before it leaves the page.
   A replacement descriptor first drops held inputs and pending targets.
   ================================================================= */
const NO_JAW = Infinity; // GRIP without a jaw: every `length > GRIP` / `i === GRIP` test is false
const ARM_KEYS = [['A', 'D', 'KeyA', 'KeyD'], ['S', 'W', 'KeyS', 'KeyW'], ['↓', '↑', 'ArrowDown', 'ArrowUp'],
  ['Q', 'E', 'KeyQ', 'KeyE'], ['←', '→', 'ArrowLeft', 'ArrowRight'], ['R', 'F', 'KeyR', 'KeyF']];
const JAW_KEYS = ['Z', 'X', 'KeyZ', 'KeyX'];
const ARM_CALIB_OPS = ['inspect', 'wizard', 'hand_eye'];
// Server actions the descriptor offers only when schema.capabilities says armd serves them (missing = refused).
const ARM_ACTION_CAPS = Object.freeze({ grasp: (c) => c.grasp === true, measure: (c) => c.measure_multiview === true,
  move_to_pose: (c) => c.poses === true, run_sequence: (c) => !!(c.teach && c.teach.sequences === true), replay: (c) => c.replay === true });
const armUiCaps = (c) => Object.freeze(Object.fromEntries(Object.entries(ARM_ACTION_CAPS).map(([k, f]) => [k, !!(c && typeof c === 'object' && f(c))])));
const armUiInvalid = (reason) => Object.freeze({ valid: false, reason, profileId: null, dof: 0, jointNames: [], joints: [], limits: [], jaw: null, cartesian: 'joint_only', family: null, calibration: Object.freeze([]), declared: false, presets: Object.freeze({}), caps: armUiCaps(null) });
let ARM = armUiInvalid('loading');

function armUiFromSchema(sc) {
  if (!sc || typeof sc !== 'object') return armUiInvalid('schema');
  const dof = sc.dof, names = sc.joint_names, lim = sc.limits;
  if (!Number.isInteger(dof) || dof < 1 || dof > 16) return armUiInvalid('dof');
  if (!Array.isArray(names) || names.length !== dof || !names.every((n) => typeof n === 'string' && n.length > 0 && n.length <= 64)) return armUiInvalid('joint_names');
  if (!Array.isArray(lim) || lim.length !== dof || !lim.every((l) => l && Number.isFinite(l.min_position) && Number.isFinite(l.max_position) && l.min_position < l.max_position)) return armUiInvalid('limits');
  // Jaw only with an explicit in-range index, the gripper capability and a travel inside that joint's limits.
  const g = sc.gripper_joint, gp = sc.gripper_policy;
  const positive = (n) => Number.isFinite(n) && n > 0 ? n : null;
  const travel = gp && Number.isFinite(gp.closed_rad) && Number.isFinite(gp.open_rad) && gp.closed_rad !== gp.open_rad;
  const jaw = Number.isInteger(g) && g >= 0 && g < dof && sc.capabilities?.gripper === true && travel
    && [gp.closed_rad, gp.open_rad].every((x) => x >= lim[g].min_position - 1e-6 && x <= lim[g].max_position + 1e-6)
    ? Object.freeze({ index: g, closed: gp.closed_rad, open: gp.open_rad,
      maxCloseTorqueNm: positive(gp.max_close_torque_nm), holdingTorqueNm: positive(gp.holding_torque_nm) }) : null;
  const ui = sc.ui && typeof sc.ui === 'object' ? sc.ui : {};
  const signs = Array.isArray(ui.jog_sign) && ui.jog_sign.length === dof && ui.jog_sign.every((x) => x === 1 || x === -1) ? ui.jog_sign : null;
  let k = 0;
  const joints = names.map((name, i) => {
    const isJaw = !!jaw && i === jaw.index, keys = isJaw ? JAW_KEYS : (ARM_KEYS[k++] || ['', '', null, null]);
    return Object.freeze({ index: i, key: 'J' + (i + 1), name, jaw: isJaw, sign: signs ? signs[i] : 1, kn: keys[0], kp: keys[1], codes: keys[2] ? [keys[2], keys[3]] : null });
  });
  // Declared motor-space presets: one finite value per joint inside its limits (armd validated them too).
  const presets = {};
  if (ui.presets && typeof ui.presets === 'object') {
    for (const [n, q] of Object.entries(ui.presets)) {
      if (Array.isArray(q) && q.length === dof && q.every((x, i) => Number.isFinite(x) && x >= lim[i].min_position - 1e-6 && x <= lim[i].max_position + 1e-6)) presets[n] = Object.freeze(q.slice());
    }
  }
  const cartesian = ['client_ik_b601', 'move_relative'].includes(ui.cartesian) ? ui.cartesian : 'joint_only';
  // Control family from the declaration only. The client also checks the shape each implementation indexes:
  // B601 client IK drives J1..J6 with the jaw at J7; move_relative drives J4 / J5 as wrist pitch / roll and needs a jaw.
  const family = cartesian === 'client_ik_b601' && dof === 7 && jaw && jaw.index === 6 ? 'b601'
    : cartesian === 'move_relative' && dof >= 5 && jaw ? 'so' : null;
  const calibration = family && Array.isArray(ui.calibration) ? ui.calibration.filter((c) => ARM_CALIB_OPS.includes(c)) : [];
  return Object.freeze({
    valid: true, reason: '', profileId: sc.profile_id || null, dof, jointNames: Object.freeze(names.slice()), joints: Object.freeze(joints), jaw,
    limits: Object.freeze(lim.map((l) => Object.freeze([l.min_position, l.max_position]))),
    cartesian, family, calibration: Object.freeze(calibration), declared: ui.declared === true, presets: Object.freeze(presets),
    caps: armUiCaps(sc.capabilities),
  });
}
const armUiKey = (d) => JSON.stringify([d.valid, d.reason, d.profileId, d.joints, d.limits, d.jaw, d.cartesian, d.family, d.calibration, d.presets, d.caps]);

// The Cartesian implementation for a descriptor: 'b601' (client IK), 'so' (armd move_relative) or null.
const armCartPath = (d = ARM) => (d.valid ? d.family : null);
// The built-in Inspect target belongs to the B601 client-IK family and is declared with calibration "inspect";
// any other arm offers a preset only when ui.presets names it. home / park are armd-side motions.
function armPresetAvailable(name, d = ARM) {
  if (!d.valid) return false;
  if (name === 'home' || name === 'park') return true;
  if (d.presets[name]) return true;
  return name === 'inspect' && d.family === 'b601' && d.calibration.includes('inspect');
}
// A target the arm can take: one finite value per joint inside its limits and a jaw target inside the declared travel.
function armUiTargetOk(t, d = ARM) {
  if (!d.valid || !Array.isArray(t) || t.length !== d.dof || !t.every((x, i) => Number.isFinite(x) && x >= d.limits[i][0] - 1e-6 && x <= d.limits[i][1] + 1e-6)) return false;
  const j = d.jaw;
  return !j || (t[j.index] >= Math.min(j.closed, j.open) - 1e-6 && t[j.index] <= Math.max(j.closed, j.open) + 1e-6);
}

/* ---------- the authority ---------- */
// kind: a command ('servo', 'jog', 'preset', 'home', 'park', 'enable', 'move_relative', 'move_to', 'calib_hover', 'gripper',
// 'move_to_pose', 'run_sequence', 'replay', 'grasp', 'measure') or a UI feature ('cart_mode', 'view_frame', 'calib.wizard', 'calib.hand_eye').
// detail: { via: 'joint' | 'preset' | 'b601' | 'so' | 'wizard', name, targets }.
// why() returns '' when allowed, else the refusal reason (an i18n suffix of armui.why.*).
const armUi = {
  why(kind, detail = {}, d = ARM) {
    if (!d.valid) return 'invalid';
    const calib = (op) => (d.family === 'b601' && d.calibration.includes(op) ? '' : 'calib');
    const target = () => (detail.targets === undefined || armUiTargetOk(detail.targets, d) ? '' : 'target');
    switch (kind) {
      case 'servo': case 'jog': {
        const via = detail.via || 'joint';
        if (via === 'preset') return armPresetAvailable(detail.name, d) ? target() : 'preset';
        if (via === 'wizard') return calib('wizard') || target(); // backlash approach jog of the calibration wizard
        if (via !== 'joint' && via !== d.family) return 'family';
        return target();
      }
      case 'preset': return armPresetAvailable(detail.name, d) ? target() : 'preset';
      case 'home': case 'park': case 'enable': return ''; // armd-side motions and torque / gravity-comp enable: a valid descriptor
      case 'move_to_pose': case 'run_sequence': case 'replay': case 'grasp': case 'measure': return d.caps[kind] ? '' : 'capability';
      case 'cart_mode': return d.family ? '' : 'family';
      case 'move_relative': return d.family === 'so' ? '' : 'family';
      case 'view_frame': return d.family === 'b601' ? '' : 'family';
      case 'move_to': case 'calib_hover': return detail.via === 'wizard' || kind === 'calib_hover' ? calib('wizard') : 'family';
      case 'calib.wizard': return calib('wizard');
      case 'calib.hand_eye': return calib('hand_eye');
      case 'gripper': return d.jaw ? '' : 'jaw';
      default: return 'unknown';
    }
  },
  allows(kind, detail, d) { return !this.why(kind, detail, d); },
};

// Motion / action routes and the command kind each one is checked as: [kind, targets(body), applies(body)].
// A route under /motion/ or /action/ missing here is refused (fail closed); /motion/stop is never gated.
// Torque / arm and gravity-comp are gated only when they enable (disable and leaving gravity comp always pass).
const armEnables = (b) => !!(b && b.enable === true);
const ARM_CMD_ROUTES = {
  '/api/v1/torque': ['enable', null, armEnables],
  '/api/v1/arm': ['enable', null, armEnables],
  '/api/v1/mode/gravity_comp': ['enable', null, (b) => !(b && b.enable === false)],
  '/api/v1/motion/servo': ['servo', (b) => b && b.targets],
  '/api/v1/motion/jog': ['jog', (b) => b && b.target_positions],
  '/api/v1/motion/home': ['home'],
  '/api/v1/motion/unload': ['park'],
  '/api/v1/action/move_relative': ['move_relative'],
  '/api/v1/action/move_to': ['move_to'],
  '/api/v1/action/calib_hover': ['calib_hover'],
  '/api/v1/action/move_to_pose': ['move_to_pose'],
  '/api/v1/action/run_sequence': ['run_sequence'],
  '/api/v1/action/replay': ['replay'],
  '/api/v1/action/grasp': ['grasp'],
  '/api/v1/action/measure_multiview': ['measure'],
  '/api/v1/action/gripper': ['gripper'],
  '/api/v1/action/gripper_zero_check': ['gripper'],
  '/api/v1/action/gripper_calibrate': ['gripper'],
};
const ARM_UNGATED = new Set(['/api/v1/motion/stop']);
const armRefusedLogged = new Set();
let armRefusedToastAt = 0;
function armRefusal(kind, why) {
  const key = kind + ':' + why + ':' + (ARM.profileId || '');
  if (!armRefusedLogged.has(key)) { armRefusedLogged.add(key); console.warn('[arm-ui] refused', kind, why, ARM.profileId); }
  const msg = t('armui.refused', { why: t('armui.why.' + why) });
  if (Date.now() - armRefusedToastAt > 2000) { armRefusedToastAt = Date.now(); toast(msg, 'warn', 'ARM_UI_REFUSED'); }
  // cancelled: callers drop it without a second toast
  return Object.assign(new Error(msg), { code: 'ARM_UI_REFUSED', cancelled: true, kind, why });
}
// The chokepoint for commands: null when `path` may be sent with `body`, else the refusal error (logged, toasted).
// ctx: { via, name } of the sender (see armUi.why).
function armGate(path, body, ctx) {
  if (typeof path !== 'string' || ARM_UNGATED.has(path)) return null;
  const route = ARM_CMD_ROUTES[path];
  if (!route) return /^\/api\/v1\/(motion|action)\//.test(path) ? armRefusal(path, 'unknown') : null;
  const [kind, targets, applies] = route;
  if (applies && !applies(body)) return null;
  const why = armUi.why(kind, { ...(ctx || {}), targets: targets ? targets(body) : undefined });
  return why ? armRefusal(kind, why) : null;
}
// The only sender of raw WS motion frames (servo, preset). Returns true when the frame was sent.
function armSendFrame(frame, ctx) {
  const kind = frame && frame.type;
  const why = kind === 'servo' ? armUi.why('servo', { ...(ctx || {}), targets: frame.positions })
    : kind === 'preset' ? armUi.why('preset', { name: frame.name, targets: frame.positions === undefined ? undefined : frame.positions })
      : 'unknown';
  if (why) { armRefusal(kind || 'frame', why); return false; }
  if (!S.ws || S.ws.readyState !== 1) return false;
  S.ws.send(JSON.stringify(frame));
  return true;
}

// Install a descriptor. A different one first releases every held input (stopping a running stream) and
// clears pending targets and jaw travel, so nothing built for the old arm reaches the new one.
function armUiInstall(next) {
  if (armUiKey(next) === armUiKey(ARM)) return false;
  if (typeof releaseAll === 'function') releaseAll({ sendStop: canSendStop() });
  ARM = next;
  GRIP = next.jaw ? next.jaw.index : NO_JAW;
  CFG.gripClosed = next.jaw ? next.jaw.closed : NaN;
  CFG.gripOpen = next.jaw ? next.jaw.open : NaN;
  S.grip = null; S.gripCmdAt = 0; S.servoTarget = null; S.streamActive = false; S.keys.clear();
  S.hold = Array.from({ length: next.dof }, () => [0, 0]);
  if (typeof PCARD !== 'undefined') PCARD.key = '';
  armUiApply();
  // Re-apply the wanted mode (Simple drives the TCP, Expert its stored choice); setMode forces joint without a family.
  // Also refreshes the joint heading.
  if (typeof setMode === 'function') setMode(S.ui === 'simple' ? 'cart' : (store('rebot.ctl') || S.ctl), S.input);
  if (typeof applyFrame === 'function') applyFrame();
  if (typeof renderKbHelp === 'function') renderKbHelp();
  return true;
}
// Show / hide every descriptor-dependent control from armUi (the gate uses the same answers).
function armUiApply(d = ARM) {
  const cart = armUi.allows('cart_mode', {}, d);
  $('btn-tidy').hidden = !(armUi.allows('grasp', {}, d) && armUi.allows('move_to_pose', {}, d));
  const cartBtn = document.querySelector('#mode-seg [data-mode="cart"]');
  if (cartBtn) cartBtn.hidden = !cart;
  for (const el of document.querySelectorAll('.armui-cart, .kb-cart')) el.hidden = !cart;
  const note = $('armui-note');
  if (note) note.hidden = !d.valid || cart;
  for (const b of document.querySelectorAll('[data-preset], [data-ex-preset]')) b.hidden = !armUi.allows('preset', { name: b.dataset.preset || b.dataset.exPreset }, d);
  for (const el of document.querySelectorAll('.armui-jaw')) el.hidden = !d.jaw;
  for (const el of document.querySelectorAll('.armui-jaw-key')) el.textContent = d.jaw ? 'J' + (d.jaw.index + 1) : '';
}
