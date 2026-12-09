// Run with node --test tests/test_cockpit_tidy.js.
'use strict';
const assert = require('node:assert/strict');
const { readFileSync } = require('node:fs');
const { join } = require('node:path');
const { test } = require('node:test');
const vm = require('node:vm');

const source = readFileSync(join(__dirname, '../src/api/cockpit/panels/vision/tidy.js'), 'utf8');
const graspSource = readFileSync(join(__dirname, '../src/api/cockpit/panels/vision/grasp.js'), 'utf8');
const coreSource = readFileSync(join(__dirname, '../src/api/cockpit/shared/core.js'), 'utf8');
const i18n = ['zh', 'en', 'i18n'].map((name) => readFileSync(join(__dirname, '../src/api/cockpit/i18n', name + '.js'), 'utf8')).join('\n');
const html = readFileSync(join(__dirname, '../src/api/index.html'), 'utf8');
const noop = () => {};
const DEG = 180 / Math.PI;
const inspect = [0, 0.4, -0.6, 0.5, 0.1, -0.3, -1];

// Use the shipping inputs' defaults, steps and ranges and dispatch their real listeners.
function panel(overrides = {}) {
  const elements = new Map(), saved = new Map();
  function element(tag = '') {
    const attr = (name) => tag.match(new RegExp(name + '="([^"]*)"'))?.[1] || '';
    const events = {}, classes = new Set();
    let value = attr('value');
    return {
      children: [], style: {}, hidden: /\bhidden\b/.test(tag), checked: /\bchecked\b/.test(tag),
      get firstChild() { return this.children[0]; }, get lastChild() { return this.children.at(-1); },
      append(...nodes) { this.children.push(...nodes); },
      min: attr('min'), max: attr('max'), step: attr('step'), defaultValue: value,
      get value() { return value; }, set value(v) { value = String(v); },
      get valueAsNumber() { return value === '' ? NaN : Number(value); },
      reportValidity() {
        if (attr('type') !== 'number') return true;
        const n = this.valueAsNumber;
        if (!Number.isFinite(n) || (this.min && n < Number(this.min)) || (this.max && n > Number(this.max))) return false;
        if (this.step === 'any') return true;
        const steps = (n - Number(this.min || this.defaultValue || 0)) / Number(this.step || 1);
        return Math.abs(steps - Math.round(steps)) < 1e-9;
      },
      addEventListener: (name, fn) => { events[name] = fn; },
      fire(name, event = {}) { return events[name]({ target: this, ...event }); },
      click() { if (!this.disabled) this.fire('click'); },
      classList: { contains: (c) => classes.has(c), toggle: (c, on) => on ? classes.add(c) : classes.delete(c) },
      replaceChildren(...nodes) { this.options = this.children = nodes; }, add(opt) { this.options.push(opt); },
      querySelector: () => element(), querySelectorAll: () => [], closest: () => null,
      setAttribute: noop, focus: noop,
    };
  }
  for (const [tag, id] of html.matchAll(/<\w+\b[^>]*\bid="([^"]+)"[^>]*>/g)) {
    elements.set(id, element(tag));
  }
  const ctx = vm.createContext({
    $: (id) => elements.get(id), store: (k, v) => v === undefined ? saved.get(k) : saved.set(k, String(v)),
    document: { addEventListener: noop, createElement: () => element() },
    window: { addEventListener: noop, matchMedia: () => ({ matches: false, addEventListener: noop }) }, addEventListener: noop,
    Option: class { constructor(text, value) { Object.assign(this, { text, value }); } },
    setText: (el, text) => { el.textContent = text; }, t: (key) => key, toast: noop,
    DEG, GRIP: 6, toModel6: (p) => p.slice(0, 6), toMotor6: (q) => q.slice(), clampTarget: (p) => p.slice(),
    modelLimits6: () => null, presetTarget: () => inspect.slice(),
    PS: { list: [] }, CFG: { staleMs: 2000 }, isLive: () => false,
    ARM: { jaw: null }, S: {}, videoSrcRes: () => null, clamp: (v, lo, hi) => Math.min(hi, Math.max(lo, v)),
    i18nHooks: [], holdCancels: [], bindStopButton: noop, ...overrides,
  });
  vm.runInContext(graspSource, ctx);
  Object.assign(ctx, { placeObjCard: noop, renderSVis: noop, gsetTasksRender: noop }, overrides);
  ctx.GR = Object.assign(vm.runInContext('GR', ctx), overrides.GR);
  vm.runInContext(source, ctx);
  return ctx;
}
const { tidyTarget, tidyTrackCenter, tidyMinorSpanPx } = panel();
const box = (u, v, label = 'cup') => ({ x0: u - 0.05, x1: u + 0.05, y0: v - 0.05, y1: v + 0.05, label });
const pixelSquare = (px) => ({ x0: 0.5 - px / 1280, x1: 0.5 + px / 1280, y0: 0.5 - px / 720, y1: 0.5 + px / 720 });

test('selects the nearest eligible center and excludes markers, tiny boxes and background masks', () => {
  const strip = { x0: 0, y0: 0.45, x1: 1, y1: 0.55 };
  const tiny = { x0: 0.49, y0: 0.49, x1: 0.51, y1: 0.51 };
  const rejected = [strip, tiny, { ...box(0.5, 0.5), aruco: {} }, box(0.279, 0.5), box(0.721, 0.5)];
  assert.equal(tidyTarget(rejected), null);
  for (const u of [0.28, 0.72]) assert.ok(tidyTarget([box(u, 0.5)]));
  const candidates = [...rejected, box(0.4, 0.5, 'far'), box(0.52, 0.51, 'near')];
  assert.equal(tidyTarget(candidates).label, 'near');
});

test('uses the contour area centroid and falls back to the box midpoint for a degenerate outline', () => {
  const d = { x0: 0.2, y0: 0.1, x1: 0.68, y1: 0.5, contour: [[0.2, 0.1], [0.68, 0.5], [0.2, 0.5]] };
  const target = tidyTarget([d], true);
  assert.ok(Math.abs(target.point[0] - 0.36) < 1e-9);
  assert.ok(Math.abs(target.point[1] - 1.1 / 3) < 1e-9);
  assert.equal(tidyTarget([{ ...d, contour: [[0, 0], [0, 0], [0, 0]] }], true), null);
});

test('confidence, valid box coordinates and the noise floor apply even with auto-grasp off', () => {
  const ctx = panel();
  toggle(ctx, 'auto-grasp', false);
  const d = box(0.5, 0.5);
  for (const invalid of [null, { ...d, score: 0.4499 }, { ...d, aruco: {} }, { ...d, x0: NaN },
    { ...d, y1: Infinity }, { ...d, x1: 1.01 }, { ...d, y0: -0.01 }, { ...d, x1: d.x0 }, { ...d, y1: d.y0 - 0.01 }]) {
    assert.equal(ctx.tidyTarget([invalid]), null);
  }
  for (const score of [0.45, undefined, NaN]) assert.ok(ctx.tidyTarget([{ ...d, score }]));
  const small = { x0: 0.375, x1: 0.625, y0: 0.02, y1: 0.04 };
  assert.ok(ctx.tidyTarget([small]));
  assert.equal(ctx.tidyTarget([{ ...small, y1: 0.0399 }]), null);
});

test('65% area is inclusive by default and raising the cap admits larger targets', () => {
  const ctx = panel();
  toggle(ctx, 'auto-grasp', false);
  const atCap = { x0: 0.0625, x1: 0.875, y0: 0.1, y1: 0.9 };
  const aboveCap = { ...atCap, y1: 0.9001 };
  assert.ok(ctx.tidyTarget([atCap], true));
  assert.equal(ctx.tidyTarget([aboveCap], true), null);
  assert.equal([...ctx.tidyCandidates([atCap, aboveCap], 0.45)].length, 1);
  edit(ctx, 'max-area', 70);
  assert.ok(ctx.tidyTarget([aboveCap], true));
});

test('full-frame, opposing-border and over-90% strips are excluded without size or width tags', () => {
  const ctx = panel();
  toggle(ctx, 'auto-grasp', false);
  const d = box(0.5, 0.5), skipped = [];
  for (const mask of [{ x0: 0, x1: 1, y0: 0, y1: 1 }, { ...d, x0: 0.02, x1: 0.98 },
    { ...d, y0: 0.02, y1: 0.98 }, { ...d, x0: 0.045, x1: 0.955 }, { ...d, y0: 0.045, y1: 0.955 }]) {
    assert.equal(ctx.tidyTarget([mask], false, ctx.tidyConfig(), 0, [], skipped), null);
  }
  assert.deepEqual(skipped, []);
  assert.ok(ctx.tidyTarget([{ ...d, x0: 0, x1: 0.90 }], true));
  assert.ok(ctx.tidyTarget([{ ...d, y0: 0, y1: 0.90 }], true));
});

test('vertical edge entry defers centered locks until the centroid reaches the middle third', () => {
  for (const [outsideZone, entering, middle] of [
    [{ y0: 0.02, y1: 0.22 }, { y0: 0, y1: 0.69 }, { y0: 0, y1: 0.70 }],
    [{ y0: 0.78, y1: 0.98 }, { y0: 0.313, y1: 0.997 }, { y0: 0.303, y1: 0.997 }],
  ]) {
    const d = { ...box(0.5, 0.5), ...entering }, skipped = [];
    const outside = { ...d, ...outsideZone };
    assert.ok(tidyTarget([outside]));
    assert.equal(tidyTarget([outside], true, undefined, 0, undefined, skipped), null);
    assert.ok(tidyTarget([d], false, undefined, 0, undefined, skipped));
    assert.deepEqual(skipped, []);
    assert.equal(tidyTarget([d], true, undefined, 0, undefined, skipped), null);
    assert.deepEqual(skipped.map((item) => item.reason), ['edge']);
    assert.ok(tidyTarget([{ ...d, ...middle }], true));
  }
});

test('side slivers are deferred even at a fixed pitch and large side-touching objects still lock', () => {
  const ctx = panel();
  edit(ctx, 'zone-w', 80);
  const stopped = { canMoveUp: false, canMoveDown: false };
  for (const [sliver, large] of [
    [{ x0: 0.02, x1: 0.36 }, { x0: 0.02, x1: 0.38 }],
    [{ x0: 0.64, x1: 0.98 }, { x0: 0.62, x1: 0.98 }],
  ]) {
    const d = { ...box(0.5, 0.5), ...sliver }, skipped = [];
    assert.equal(ctx.tidyTarget([d], true, ctx.tidyConfig(), 0, undefined, skipped, stopped), null);
    assert.deepEqual(skipped.map((item) => item.reason), ['edge']);
    assert.ok(ctx.tidyTarget([{ ...d, ...large }], true));
  }
});

test('the width estimate uses calibrated focal lengths, frame resolution and the 15% jaw allowance', () => {
  const setup = { image_size_px: [800, 600], fx_px: 600, fy_px: 1000, table_z_m: 0.2, max_grasp_width_m: 0.04 };
  for (const size of [[640, 360], [1280, 720]]) {
    const ctx = panel({ GR: { setup }, S: { obs: { tcp: { xyz_m: [0, 0, 0.5] } } }, videoSrcRes: () => size });
    // At 640x360 the scaled mean focal length is 540 px. The 46 mm jaw limit falls at 82.8 px.
    assert.ok(ctx.tidyTarget([pixelSquare(82)]));
    assert.equal(ctx.tidyTarget([pixelSquare(83)]), null);
  }
});

test('depth is clamped to [0.12, 0.55] m and missing calibration uses the default depth and jaw width', () => {
  const tcp = { xyz_m: [0, 0, 0] };
  const setup = { table_z_m: 0, max_grasp_width_m: 0.02 };
  const ctx = panel({ GR: { setup }, S: { obs: { tcp } } });
  assert.ok(ctx.tidyTarget([pixelSquare(114)]));
  assert.equal(ctx.tidyTarget([pixelSquare(116)]), null);
  tcp.xyz_m[2] = 2;
  setup.max_grasp_width_m = 0.06;
  assert.ok(ctx.tidyTarget([pixelSquare(75)]));
  assert.equal(ctx.tidyTarget([pixelSquare(76)]), null);
  setup.max_grasp_width_m = 0;
  setup.fx_px = setup.fy_px = 400;
  for (const [tcpZ, tableZ] of [[null, 0], [2, undefined]]) {
    tcp.xyz_m[2] = tcpZ;
    setup.table_z_m = tableZ;
    assert.ok(ctx.tidyTarget([pixelSquare(114)]));
    assert.equal(ctx.tidyTarget([pixelSquare(116)]), null);
  }
});

test('minor span follows a diagonal pen contour and falls back to the box for missing or degenerate contours', () => {
  const d = { x0: 224 / 640, x1: 416 / 640, y0: 84 / 360, y1: 276 / 360 };
  const pen = { ...d, contour: [[224, 95], [235, 84], [416, 265], [405, 276]].map(([x, y]) => [x / 640, y / 360]) };
  const ctx = panel({ GR: { setup: { max_grasp_width_m: 0.01 } } });
  assert.ok(Math.abs(tidyMinorSpanPx(pen, 640, 360) - 11 * Math.SQRT2) < 1e-6);
  assert.ok(ctx.tidyTarget([pen]));
  for (const contour of [undefined, pen.contour.slice(0, 2), Array(3).fill(pen.contour[0])]) {
    assert.ok(Math.abs(tidyMinorSpanPx({ ...d, contour }, 640, 360) - 192) < 1e-6);
    assert.equal(ctx.tidyTarget([{ ...d, contour }]), null);
  }
});

test('the 40% minor-span guard applies even with a wide jaw', () => {
  const ctx = panel({ GR: { setup: { max_grasp_width_m: 0.3 } } });
  assert.ok(ctx.tidyTarget([pixelSquare(144)]));
  assert.equal(ctx.tidyTarget([pixelSquare(145)]), null);
});

test('both width limits apply only when auto-grasp and its width filter are enabled', () => {
  // At default calibration 100 px exceeds the 4 cm jaw limit, while 145 px exceeds 40% of 360 px.
  for (const [px, jaw] of [[100, 0.04], [145, 0.3]]) {
    const ctx = panel({ GR: { setup: { max_grasp_width_m: jaw } } });
    const detections = [pixelSquare(px)], skipped = [];
    assert.equal(ctx.tidyTarget(detections, true, ctx.tidyConfig(), 0, [], skipped), null);
    assert.deepEqual(skipped.map((item) => item.reason), ['wide']);

    toggle(ctx, 'auto-grasp', false);
    assert.equal(ctx.$('tidy-width-filter').checked, true);
    assert.equal(ctx.$('tidy-width-filter').disabled, true);
    assert.equal(ctx.$('tidy-max-area').disabled, false);
    assert.ok(ctx.tidyTarget(detections, true));

    toggle(ctx, 'auto-grasp', true);
    assert.equal(ctx.$('tidy-width-filter').disabled, false);
    toggle(ctx, 'width-filter', false);
    assert.ok(ctx.tidyTarget(detections, true));
  }
});

test('three consecutive centered frames accumulate only while Euclidean centroid drift stays within 0.04', () => {
  let state = { streak: 0, prevPoint: null, holdFrames: 0 };
  const frame = (point) => (state = tidyTrackCenter(tidyTarget(point ? [box(...point)] : [], true), state));
  assert.equal(frame([0.5, 0.32]).streak, 1);
  assert.equal(frame([0.46, 0.32]).streak, 2);
  assert.equal(frame([0.49, 0.35]).streak, 1); // each axis moved 0.03, but the distance exceeds 0.04
  near(state.prevPoint[0], 0.49);
  near(state.prevPoint[1], 0.35);
  assert.equal(frame([0.50, 0.35]).streak, 2);
  assert.equal(frame([0.51, 0.35]).streak, 3);
  for (const point of [[0.5, 0.319], [0.5, 0.681], null]) {
    frame(point);
    assert.equal(state.streak, 0);
    assert.equal(state.prevPoint, null);
    assert.equal(state.holdFrames, 0);
    assert.equal(frame([0.5, 0.68]).streak, 1);
  }
  assert.equal(tidyTarget([box(0.5, 0.3), box(0.7, 0.55, 'centered')], true).label, 'centered');
});

test('uses the active grasp task or preferred available backend and supplies plugin coordinates', () => {
  let task = null;
  const context = panel({
    GR: { strategies: ['legacy', 'ibvs_mask'], strategy: 'legacy' },
    graspSelectedInvalid: () => null, graspTaskCur: () => task,
    graspTasks: () => ({ pinch: { planner: 'other_plugin' } }),
  });
  const target = tidyTarget([box(0.5, 0.5)]);
  const { tidyGraspBody } = context;
  const ibvs = tidyGraspBody(target);
  assert.equal(ibvs.strategy, 'ibvs_mask');
  assert.equal(ibvs.tag, 'tidy');
  assert.equal(ibvs.point_norm, target.point);
  assert.equal(ibvs.box_norm, target.box);
  assert.equal(ibvs.close_torque_nm, 1);
  for (const gripTorqueNm of [undefined, 0, -0.1, NaN, Infinity]) {
    assert.ok(!('close_torque_nm' in tidyGraspBody(target, { gripTorqueNm })));
  }
  context.GR.strategies = ['legacy'];
  assert.equal(tidyGraspBody(target).point_norm, undefined);
  task = 'pinch';
  const custom = tidyGraspBody(target);
  assert.equal(custom.task, 'pinch');
  assert.equal(custom.strategy, undefined);
  assert.equal(custom.point_norm, target.point);
});

function edit(ctx, key, value, event = 'change') {
  const el = ctx.$('tidy-' + key);
  el.value = value;
  return el.fire(event);
}

function toggle(ctx, key, checked) {
  const input = ctx.$('tidy-' + key);
  input.checked = checked;
  input.fire('change');
}

function addRule(ctx, labels, pose) {
  edit(ctx, 'rule-labels', labels, 'input');
  edit(ctx, 'rule-pose', pose);
  ctx.$('tidy-rule-add').fire('click');
}

test('advanced zone and score settings govern centered selection and the displayed run zone', () => {
  const ctx = panel();
  edit(ctx, 'zone-w', 20);
  edit(ctx, 'zone-h', 60);
  edit(ctx, 'min-score', 0.7);
  const cfg = ctx.tidyConfig();
  assert.equal(ctx.tidyTarget([box(0.399, 0.5)], true, cfg), null);
  assert.equal(ctx.tidyTarget([{ ...box(0.5, 0.25), score: 0.69 }], true, cfg), null);
  assert.ok(ctx.tidyTarget([{ ...box(0.5, 0.25), score: 0.7 }], true, cfg));
  assert.equal(ctx.tidyTarget([box(0.5, 0.19)], true, cfg), null);
  vm.runInContext('TIDY', ctx).running = { cfg };
  const strokes = [];
  ctx.tidyDrawZone({ save: noop, restore: noop, fillRect: noop, setLineDash: noop, fillText: noop,
    strokeRect: (...args) => strokes.push(args) }, { x: 10, y: 20, w: 200, h: 100 });
  assert.deepEqual(strokes[0].map(Math.round), [90, 40, 40, 60]);
});

test('custom observe move opens first, uses the run speed and starts scanning at settled measured positions', async () => {
  const commands = [], settled = [0.2, 0.1, -0.4, 0.7, 0.3, -0.1, -0.95];
  const ctx = panel({ S: { obs: { positions: inspect.slice() } }, clampTarget: (p) => p });
  ctx.tidyCheck = ctx.tidyStatus = noop;
  ctx.presetTarget = () => assert.fail('custom inspection should not request a preset target');
  ctx.tidyAction = async (_, path, body) => {
    commands.push([path, { ...body }]);
    return { state: 'done' };
  };
  ctx.tidySettle = async (_, ms) => { commands.push(ms); ctx.S.obs.positions = settled; };
  const run = { inspectPose: 'shelf', cfg: { moveSpeed: 0.75 } };
  const target = await ctx.tidyInspect(run);
  assert.deepEqual([...target], settled);
  assert.notEqual(target, settled);
  assert.deepEqual(commands, [
    ['/api/v1/action/gripper', { command: 'open', tag: 'tidy' }],
    ['/api/v1/action/move_to_pose', { name: 'shelf', include_gripper: false, speed_scale: 0.75, tag: 'tidy' }], 200,
  ]);
  ctx.tidySettle = noop;
  for (const positions of [null, settled.slice(0, 6), [...settled.slice(0, 6), NaN]]) {
    ctx.S.obs.positions = positions;
    await assert.rejects(ctx.tidyInspect(run), /tidy.inspectFailed/);
  }
});

test('main inspect preset maps all six model joints and keeps the measured jaw', () => {
  const motionSource = (file) => readFileSync(join(__dirname, '../src/api/cockpit/panels/motion', file), 'utf8');
  const mapping = motionSource('teleop.js').match(/^const toMotor(?:6)? = .*;$/gm).join('\n');
  const clampTarget = motionSource('input.js').match(/^function clampTarget\([\s\S]*?^\}/m)[0];
  const presetTarget = motionSource('simple.js').match(/^function presetTarget\([\s\S]*?^\}/m)[0];
  const sign = [-1, 1, -1, 1, -1, -1], off = [0.2, -0.1, 0.3, 0.1, -0.25, 0.4];
  for (const [search, model] of [
    ['', [0, -1.167, -1.565, 1.435, 0, 0]],
    ['?inspect=10,-20,30,-40', [10, -20, 30, -40, 0, 0].map((d) => d / DEG)],
    ['?inspect=10,-20,30,-40,50,-60,70', [10, -20, 30, -40, 50, -60].map((d) => d / DEG)],
  ]) {
    const ctx = vm.createContext({ URLSearchParams, location: { search }, store: noop, window: { addEventListener: noop },
      ARM: { presets: {}, jaw: { index: 6 } }, armPresetAvailable: () => true });
    vm.runInContext([coreSource, mapping, clampTarget, presetTarget].join('\n'), ctx);
    const { cart, presets } = vm.runInContext('CFG', ctx);
    if (!search) assert.deepEqual([...presets.inspect], model);
    Object.assign(cart, { sign, off });
    const s = vm.runInContext('S', ctx);
    s.obs = { positions: [0, 0, 0, 0, 1.2, -1.1, -5] }; // jaw at its soft limit
    const target = ctx.presetTarget('inspect');
    model.forEach((rad, i) => near(target[i], sign[i] * rad + off[i]));
    assert.equal(target.length, 7);
    assert.equal(target[6], s.obs.positions[6]);
    s.obs.positions[6] = -0.8;
    const profile = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, -0.7];
    ctx.ARM.presets.inspect = profile;
    assert.deepEqual([...ctx.presetTarget('inspect')], [...profile.slice(0, 6), -0.8]);
  }
});

test('default inspection straightens the wrist, bounds J4, preserves the open jaw and waits for settled feedback', async () => {
  const sent = [], run = { inspectPose: '', snap: { leaseGen: 3 }, cfg: { upRad: 0.3, downRad: 0.65 } };
  const offsets = [0, 0, 0, 1.9, 0.25, -0.4];
  // Reversed encoders with nonzero wrist offsets distinguish model zero from motor zero.
  const convert = (angles) => offsets.map((offset, i) => offset - angles[i]);
  const ctx = panel({
    S: { epoch: 5, obsAt: 100, obs: { positions: inspect.slice() } }, CLIENT_ID: 'test', motionIntentSeq: 0,
    toModel6: convert, toMotor6: convert, modelLimits6: () => ({ lo: offsets.map(() => -2), hi: offsets.map(() => 2) }),
    jointFeedbackState: () => 'ok', presetArmdBusy: () => false,
    armSendFrame: (frame) => { sent.push(frame); return true; },
  });
  ctx.tidyStatus = ctx.tidyCheck = noop;
  ctx.tidyAction = async (_, path, body) => {
    assert.equal(path, '/api/v1/action/gripper');
    assert.equal(body.command, 'open');
    ctx.S.obs.positions[6] = -0.9;
    return { state: 'done' };
  };
  vm.runInContext('TIDY', ctx).running = run;
  ctx.tidyWait = async (_, ready) => {
    assert.equal(ready(), false);
    ctx.tidyMotionReply({ type: 'preset_ack', name: 'inspect' });
    assert.equal(ready(), false);
    ctx.S.obs.positions = sent[0].positions.slice();
    assert.equal(ready(), false);
    ctx.S.obsAt += 249;
    assert.equal(ready(), false);
    ctx.S.obsAt++;
    assert.equal(ready(), true);
  };
  const target = await ctx.tidyInspect(run);
  assert.equal(run.inspectPending, false);
  assert.deepEqual([...target], [...inspect.slice(0, 3), offsets[3] - run.cfg.downRad, offsets[4], offsets[5], -0.9]);
  assert.deepEqual({ ...sent[0] }, { type: 'preset', name: 'inspect', positions: target, client_id: 'test', epoch_id: 5, generation: 3 });
  // The preset pitch is 1.4 model radians. Check the other edge, an in-range pitch, and hardware saturation.
  for (const [upRad, downRad, expected] of [[1.6, 1.8, 1.6], [1, 2, 1.4], [2.1, 2.2, 2]]) {
    near(convert(ctx.tidyDefaultInspectTarget({ upRad, downRad }))[3], expected);
  }
});

async function simulateSweep(params, onTick, { startPitch = inspect[3], maxPitch = 1, intervals = [50], lang } = {}) {
  let now = 100, tick = 0;
  const frames = [];
  const start = inspect.slice();
  start[3] = startPitch;
  const state = { obs: { positions: start.slice() }, detLastReceivedAt: 0, sequenceId: 0 };
  const scan = panel({
    S: state, GRIP: 6, CLIENT_ID: 'test', motionIntentSeq: 0, CFG: { maxLead: 0.2 },
    VM: {}, DET: { avail: true, enabled: true }, performance: { now: () => now },
    toMotor6: (q) => q.slice(), toModel6: (p) => p.slice(0, 6), clampTarget: (p) => p,
    modelLimits6: () => ({ lo: inspect.map(() => -1), hi: [1, 1, 1, maxPitch, 1, 1] }),
    armSendFrame: (frame) => {
      frames.push({ now, ...frame });
      state.obs.positions = frame.positions;
      return true;
    },
    setTimeout: (fn) => {
      now += intervals[tick++ % intervals.length];
      assert.ok(now < 20000, 'scan should have locked');
      onTick(now, state);
      fn();
    },
  });
  scan.tidyCheck = noop;
  if (lang) {
    scan.store('lang', lang);
    vm.runInContext(i18n, scan);
  }
  const cfg = { ...scan.tidyConfig(), ...params };
  const result = await scan.tidyScan({ snap: { leaseGen: 1 }, cfg }, start);
  return { result, frames, now, status: scan.$('tidy-status').textContent };
}

async function runSweep(settled) {
  const schedule = new Map([
    [150, box(0.5, 0.2)], [200, box(0.5, 0.8)], [250, box(0.5, 0.5)],
    [350, box(0.5, 0.52)], [450, box(0.6, 0.55)], [500, box(0.59, 0.56)],
    [600, box(0.60, 0.55, 'locked')], [750, settled],
  ]);
  const { result, frames, now } = await simulateSweep({ upRad: 0.1, downRad: 1, sweepSec: 5 }, (time, state) => {
    assert.ok(time < 1000, 'scan should lock after the third stable centered frame');
    if (schedule.has(time)) {
      state.detLastReceivedAt = time;
      state.detections = [schedule.get(time)];
    }
  });
  assert.deepEqual(frames.map((f) => f.now), [150, 200, 250, 300, 350, 400, 450, 500, 550, 600]);
  near(frames[0].positions[3], 0.491);
  near(frames[1].positions[3], 0.482);
  for (const f of frames.slice(2)) near(f.positions[3], frames[1].positions[3]);
  for (const f of frames) {
    for (const i of [0, 1, 2, 4, 5, 6]) assert.equal(f.positions[i], inspect[i]);
  }
  assert.equal(now, 900);
  return result;
}

test('sweep holds J4 on every servo tick until distinct stable frames lock and accepts a nearby update after settling', async () => {
  assert.equal((await runSweep(box(0.61, 0.56, 'settled'))).label, 'settled');
});

test('a single displaced detection during the settle cannot replace the locked target', async () => {
  assert.equal((await runSweep(box(0.5, 0.5, 'reflection'))).label, 'locked');
});

test('sweep advances until the box clears the entry margin and accepts an edge update after settling', async () => {
  const cfg = { upRad: 0, downRad: 1, sweepSec: 5 };
  for (const [edge, clear] of [
    [{ y0: 0.05, y1: 0.61 }, { y0: 0.051, y1: 0.611 }],
    [{ y0: 0.39, y1: 0.95 }, { y0: 0.389, y1: 0.949 }],
  ]) {
    const { frames, result } = await simulateSweep(cfg, (time, s) => {
      s.detLastReceivedAt = time;
      const bounds = time < 350 || time > 450 ? edge : clear;
      s.detections = [{ ...box(0.5, 0.5), ...bounds, label: time > 450 ? 'settled' : 'cup' }];
    });
    assert.deepEqual(frames.map((f) => f.now), [150, 200, 250, 300, 350, 400, 450]);
    frames.forEach((f, i) => near(f.positions[3], inspect[3] - 0.01 * Math.min(i + 1, 4)));
    assert.equal(result.label, 'settled');
  }
});

test('persistent edge entries lock within 0.03 radians of their respective sweep limit', async () => {
  const cfg = { upRad: 0.25, downRad: 0.75, sweepSec: 2 };
  for (const [bounds, limit] of [[{ y0: 0.05, y1: 0.61 }, cfg.upRad], [{ y0: 0.39, y1: 0.95 }, cfg.downRad]]) {
    const { frames, result } = await simulateSweep(cfg, (time, s) => {
      s.detLastReceivedAt = time;
      s.detections = [{ ...box(0.5, 0.5), ...bounds }];
    });
    assert.ok(Math.abs(frames.at(-5).positions[3] - limit) > 0.03);
    const lockedPitch = frames.at(-4).positions[3];
    assert.ok(Math.abs(lockedPitch - limit) <= 0.03);
    for (const frame of frames.slice(-3)) assert.equal(frame.positions[3], lockedPitch);
    assert.equal(result.label, 'cup');
  }
});

test('a single-pitch scan can immediately lock a top or bottom entry', async () => {
  const cfg = { upRad: 0.5, downRad: 0.5 };
  for (const bounds of [{ y0: 0.05, y1: 0.61 }, { y0: 0.39, y1: 0.95 }]) {
    const { frames, result } = await simulateSweep(cfg, (time, s) => {
      s.detLastReceivedAt = time;
      s.detections = [{ ...box(0.5, 0.5), ...bounds }];
    });
    assert.deepEqual(frames.map((f) => f.positions[3]), [0.5, 0.5, 0.5]);
    assert.equal(result.label, 'cup');
  }
});

test('scan and settle use the configured zone, confidence and distinct confirmation frame count', async () => {
  const cfg = { upRad: -0.5, downRad: 1, sweepSec: 5, stableFrames: 2, minScore: 0.7,
    zone: { left: 0.4, right: 0.6, top: 0.2, bottom: 0.8 } };
  const { frames, result } = await simulateSweep(cfg, (time, s) => {
    s.detLastReceivedAt = time;
    if (time < 250) s.detections = [box(0.35, 0.5)];
    else if (time < 350 || time > 400) s.detections = [{ ...box(0.5, 0.25, 'low score'), score: 0.6 }];
    else s.detections = [box(0.5, 0.25, 'confirmed')];
  });
  assert.deepEqual(frames.map((f) => f.now), [150, 200, 250, 300, 350, 400]);
  assert.equal(result.label, 'confirmed');
});

function detectAfter(until) {
  return (time, state) => {
    state.detLastReceivedAt = time;
    state.detections = time >= until ? [box(0.5, 0.5)] : [];
  };
}
const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-9, actual + ' ≠ ' + expected);

test('scan status shows the active J4 bounds in degrees after applying model limits', async () => {
  const cfg = { upRad: 32 / DEG, downRad: 87 / DEG };
  for (const [lang, expected] of [['en', 'Scanning table (32°–57°)'], ['zh', '正在扫描桌面（32°–57°）']]) {
    const { status } = await simulateSweep(cfg, detectAfter(300), { lang });
    assert.equal(status, expected); // the simulated J4 upper limit is 1 radian
  }
});

test('off-center detections near both limits allow the full 82° → 45° → 82° sweep in the configured time', async () => {
  const cfg = { upRad: 45 / DEG, downRad: 82 / DEG, sweepSec: 3 };
  const { frames } = await simulateSweep(cfg, (time, s) => {
    s.detLastReceivedAt = time;
    const pitch = s.obs.positions[3] * DEG;
    if (time > 6100) s.detections = [box(0.5, 0.5)];
    else if (time >= 300 && pitch > 75) s.detections = [box(0.5, 0.8)];
    else if (pitch < 52) s.detections = [box(0.5, 0.2)];
    else s.detections = [];
  }, { startPitch: cfg.downRad, maxPitch: 2 });
  const sweep = frames.filter((f) => f.now <= 6100);
  assert.equal(sweep.length, 120);
  for (const f of sweep) {
    const seconds = (f.now - 100) / 1000;
    near(f.positions[3] * DEG, 82 - 37 * Math.min(seconds, 6 - seconds) / cfg.sweepSec);
  }
});

test('persistent centered jitter exhausts the hold and a later centered target can hold again after a miss', async () => {
  const cfg = { upRad: 0, downRad: 1, sweepSec: 5, stableFrames: 4 };
  const { frames, result } = await simulateSweep(cfg, (time, s) => {
    s.detLastReceivedAt = time;
    if (time < 200 || time === 1200) s.detections = [];
    else if (time < 1200) s.detections = [box(time % 100 === 0 ? 0.4 : 0.6, 0.5)];
    else s.detections = [box(0.5, 0.5, 'stable')];
  });
  let q = inspect[3];
  for (const f of frames) {
    // Six distinct jitter frames hold at 200–450 ms. The seventh releases the hold.
    if (f.now < 200 || (f.now >= 500 && f.now <= 1200)) q -= 0.01;
    near(f.positions[3], q);
  }
  assert.equal(frames.at(-1).now, 1400);
  assert.equal(result.label, 'stable');
});

test('a held pitch keeps sending servo frames until the camera has been silent for 5000 ms', async () => {
  let lastTick;
  await assert.rejects(simulateSweep({ upRad: 0, downRad: 1 }, (time, s) => {
    lastTick = time;
    if (time === 150) {
      s.detLastReceivedAt = time;
      s.detections = [box(0.5, 0.5)];
    } else {
      assert.equal(s.sequenceId, (time - 150) / 50);
      near(s.obs.positions[3], inspect[3]);
    }
  }), /tidy.noFrames/);
  assert.equal(lastTick, 5150);
});

test('measured pitch outside the safety envelope aborts even on a confirming frame', async () => {
  await assert.rejects(simulateSweep({ upRad: 0, downRad: 1, stableFrames: 2 }, (time, s) => {
    s.detLastReceivedAt = time;
    s.detections = [box(0.5, 0.5)];
    if (time === 200) s.obs.positions[3] = -0.21;
  }), /tidy.scanFailed/);
});

test('sweep clamps to model limits and caps angular speed at 0.8 rad/s with irregular ticks', async () => {
  const { frames } = await simulateSweep({ upRad: -2, downRad: 2, sweepSec: 1.5 }, detectAfter(7000),
    { intervals: [90, 5, 230, 70] });
  let q = inspect[3], last = null, dir = -1;
  for (const f of frames) {
    const dt = last == null ? 0.05 : Math.min(0.15, Math.max(0.01, (f.now - last) / 1000));
    if (q <= -1) dir = 1;
    if (q >= 1) dir = -1;
    if (f.now < 7000) q = Math.min(1, Math.max(-1, q + dir * 0.8 * dt));
    near(f.positions[3], q);
    last = f.now;
  }
  for (const end of [-1, 1]) assert.ok(frames.some((f) => f.positions[3] === end));
});

test('entry from either side of the sweep window advances at the configured speed', async () => {
  for (const startPitch of [-0.8, 0.8]) {
    const { frames } = await simulateSweep({ upRad: -0.2, downRad: 0.2, sweepSec: 2 }, detectAfter(3500), { startPitch });
    let q = startPitch;
    for (const f of frames) {
      if (f.now < 3500) q -= Math.sign(startPitch) * 0.01;
      near(f.positions[3], q);
    }
    assert.ok(Math.abs(q) < 0.2);
  }
  await assert.rejects(simulateSweep({ upRad: -0.2, downRad: 0.2 }, (time, state) => {
    detectAfter(Infinity)(time, state);
    state.obs.positions[3] = 0.71; // outside even the starting envelope plus maxLead
  }), /tidy.scanFailed/);
});

test('equal limits approach at 0.25 rad/s and hold the single pitch while detections continue', async () => {
  for (const startPitch of [-0.8, 0.8, 0.2, 0.2 - 1e-7]) {
    const { frames } = await simulateSweep({ upRad: 0.2, downRad: 0.2 }, detectAfter(4600), { startPitch });
    let q = startPitch;
    for (const f of frames) {
      q += Math.sign(0.2 - q) * Math.min(0.0125, Math.abs(0.2 - q));
      near(f.positions[3], q);
    }
    for (const f of frames.slice(-8)) assert.equal(f.positions[3], 0.2);
  }
});

test('a successful grasp resets the failure streak and counts only a completed release at the drop point', async () => {
  const run = { drop: 'bin', cfg: { autoGrasp: true, dropRules: [], maxFails: 2, moveSpeed: 0.65 } };
  const commands = [], outcomes = ['failed', 'done', 'failed', 'failed'];
  const retries = [];
  const ctx = panel({
    t: (key, vars) => { if (key === 'tidy.retry') retries.push([vars.n, vars.max]); return key; },
    graspCodeText: () => 'target lost',
  });
  const state = vm.runInContext('TIDY', ctx);
  Object.assign(ctx, {
    tidyInspect: noop, tidyScan: () => ({ label: 'cup' }), tidyGraspBody: () => ({}),
    tidyStatus: noop, tidyRender: noop, tidySettle: noop, tidyCheck: noop,
    tidyAction: async (_, path, body) => {
      commands.push(path.split('/').pop());
      if (path.endsWith('/grasp')) {
        assert.ok(outcomes.length);
        return { state: outcomes.shift() };
      }
      assert.equal(state.pickedCount, 0);
      if (path.endsWith('/move_to_pose')) {
        assert.equal(body.include_gripper, false);
        assert.equal(body.speed_scale, 0.65);
        assert.equal(body.tag, 'tidy');
        assert.equal(body.name, 'bin');
      } else assert.equal(body.command, 'open');
      return { state: 'done' };
    },
  });
  await assert.rejects(ctx.tidyLoop(run), /tidy.failLimit/);
  assert.deepEqual(retries, [[1, 2], [1, 2]]);
  assert.deepEqual(commands, ['grasp', 'grasp', 'move_to_pose', 'gripper', 'grasp', 'grasp']);
  assert.equal(state.pickedCount, 1);
});

test('Stop while a grasp acknowledgement is pending fences the old run', async () => {
  let ack, stops = 0;
  const run = { moved: false, snap: {} }, arm = {};
  const ctx = panel({
    ARM: arm, S: { obs: { is_torqued: true } }, motionIntentSeq: 0, isLive: () => true, canMove: () => true,
    isStopped: () => false, colHold: () => false, gcOn: () => false, isControlSnapValid: () => true,
    canSendStop: () => true, isSameLease: () => true, cancelledError: () => new Error('stopped'),
    clearInterval: noop, stopMotion: () => stops++, graspRPC: () => new Promise((resolve) => { ack = resolve; }),
  });
  ctx.tidyStatus = noop;
  const state = vm.runInContext('TIDY', ctx);
  state.running = run;
  Object.assign(run, { arm, intent: 0 });
  const pending = ctx.tidyAction(run, '/api/v1/action/grasp', {});
  ctx.tidyEnd('tidy.stopped', {}, true);
  state.running = { ...run }; // even if another run already started
  ack({ action_id: 42 });
  await assert.rejects(pending, /stopped/);
  assert.equal(stops, 1);
});

test('active Tidy tolerates a telemetry gap under 8 s while it still has control and motion is safe', () => {
  const now = 10000, ws = { readyState: 1 }, arm = {};
  const s = { ws, leaseGeneration: 7, obsAt: now - 7999, obs: { is_torqued: true, stop_generation: 1 } };
  const ctx = panel({
    Date: { now: () => now }, S: s, ARM: arm, motionIntentSeq: 0,
    canMove: () => true, colHold: () => false, gcOn: () => false, isStopped: () => s.state === 'EStop',
    lockReason: () => 'locked', canSendStop: () => s.ws.readyState === 1 && s.leaseGeneration != null,
    isControlSnapValid: (snap) => s.leaseGeneration === snap.leaseGen && s.ws === snap.ws,
  });
  vm.runInContext(coreSource.match(/^const isLive = .*;$/m)[0], ctx);
  const run = { arm, intent: 0, stopGeneration: 1, snap: { ws, leaseGen: 7 } };
  vm.runInContext('TIDY', ctx).running = run;
  assert.throws(() => ctx.tidyMoveReady(), /locked/, 'starting still requires fresh telemetry');
  assert.doesNotThrow(() => ctx.tidyCheck(run));
  for (const [obj, field, value, error] of [
    [s, 'obsAt', now - 8001, /locked/],
    [ws, 'readyState', 3, /tidy.controlLost/],
    [s, 'leaseGeneration', null, /tidy.controlLost/],
    [s.obs, 'stop_generation', 2, /tidy.interrupted/],
    [s, 'state', 'EStop', /locked/],
    [s.obs, 'fault', { message: 'drive fault' }, /drive fault/],
    [ctx.document, 'hidden', true, /tidy.interrupted/],
  ]) {
    const previous = obj[field];
    obj[field] = value;
    assert.throws(() => ctx.tidyCheck(run), error, field);
    obj[field] = previous;
  }
});

test('hold cancellation keeps the lease expiry or disconnect reason across subsequent cancellations', () => {
  for (const [reason, status] of [['expired', 'tidy.leaseExpired'], ['reconnect', 'tidy.disconnected']]) {
    const ctx = panel({ S: { leaseReleased: { reason } }, clearInterval: noop });
    const state = vm.runInContext('TIDY', ctx);
    state.running = {};
    ctx.holdCancels.forEach((fn) => fn());
    ctx.S.leaseReleased = null;
    ctx.holdCancels.forEach((fn) => fn());
    assert.equal(state.running, null);
    assert.equal(state.status, status);
  }
});

test('drawer updates live model J4 every 200 ms and captures rounded, bounded degrees only from live feedback', async () => {
  const positions = inspect.slice(), timers = new Map();
  let live = true;
  const ctx = panel({
    S: { obs: { positions } }, isLive: () => live,
    toModel6: (p) => p.map((q, i) => i === 3 ? 0.1 - q : q),
    modelLimits6: () => ({ lo: [0, 0, 0, -40.4 / DEG], hi: [0, 0, 0, 75.8 / DEG] }),
    setInterval: (fn, ms) => { assert.equal(ms, 200); timers.set(1, fn); return 1; },
    clearInterval: (id) => timers.delete(id), visPopOpen: noop, exVpopOpen: noop, posesLoad: () => true,
  });
  await ctx.tidyDrawer(true);
  const $ = ctx.$;
  assert.equal($('tidy-live-j4').textContent, '-22.9°');
  assert.equal($('tidy-inspect-info').textContent, 'J4 -22.9°');
  positions[3] = 0.1 - 31.6 / DEG;
  timers.get(1)();
  assert.equal($('tidy-live-j4').textContent, '31.6°');
  $('tidy-up-cap').fire('click');
  assert.equal(ctx.store('rebot.tidy.v3.up-limit'), '32');
  positions[3] = -2;
  $('tidy-down-cap').fire('click');
  assert.equal($('tidy-down-limit').value, '75');
  assert.equal(ctx.store('rebot.tidy.v3.down-limit'), '75');
  for (const sample of [NaN, undefined]) {
    positions[3] = sample;
    timers.get(1)();
    assert.equal($('tidy-live-j4').textContent, '--');
    assert.equal($('tidy-up-cap').disabled, true);
    assert.equal($('tidy-down-cap').disabled, true);
  }
  live = false;
  positions[3] = 0;
  timers.get(1)();
  $('tidy-up-cap').fire('click');
  assert.equal($('tidy-up-limit').value, '32');
  assert.equal($('tidy-live-j4').textContent, '--');
  await ctx.tidyDrawer(false);
  assert.equal(timers.size, 0);
});

test('settings persist across panels and reset to the current model defaults while preserving both pose selections', () => {
  const saved = new Map([['rebot.tidy.inspect', 'shelf'], ['rebot.tidy.drop', 'bin']]);
  const poses = [{ name: 'shelf' }, { name: 'bin' }];
  const env = { PS: { list: poses }, presetTarget: () => null,
    store: (k, v) => v === undefined ? saved.get(k) : saved.set(k, String(v)) };
  const ctx = panel(env);
  assert.equal(ctx.$('tidy-up-limit').value, '32');
  assert.equal(ctx.$('tidy-down-limit').value, '87');
  const changes = { 'up-limit': 12, 'down-limit': 42, 'sweep-sec': 7.5, 'move-speed': 75, 'zone-w': 64,
    'zone-h': 22, 'stable-frames': 7, 'min-score': 0.65, 'max-area': 80, 'max-fails': 2 };
  for (const [key, value] of Object.entries(changes)) edit(ctx, key, value);
  toggle(ctx, 'width-filter', false);
  assert.equal(saved.get(prefix + 'width-filter'), '0');
  assert.equal(saved.get(prefix + 'max-area'), '80');
  const restored = panel(env);
  restored.tidyFillPoses();
  for (const [key, value] of Object.entries(changes)) assert.equal(restored.$('tidy-' + key).value, String(value));
  assert.equal(restored.tidyConfig().maxArea, 0.80);
  assert.equal(restored.tidyConfig().widthFilter, false);

  // A schema arriving later supplies whole-degree limits and the default preset pitch.
  restored.modelLimits6 = () => ({ lo: [0, 0, 0, 8.4 / DEG], hi: [0, 0, 0, 81.8 / DEG] });
  restored.presetTarget = () => [0, 0, 0, 79.6 / DEG];
  restored.tidyRender();
  assert.equal(restored.$('tidy-up-limit').min, '9');
  assert.equal(restored.$('tidy-down-limit').max, '81');
  assert.equal(restored.$('tidy-up-limit').value, '12');
  restored.$('tidy-reset').fire('click');
  const defaults = [30, 81, 5, 50, 44, 36, 3, 0.45, 65, 3];
  assert.equal(restored.tidyConfig().widthFilter, true);
  assert.equal(saved.get(prefix + 'width-filter'), '1');
  for (const [index, key] of Object.keys(changes).entries()) {
    assert.equal(saved.get('rebot.tidy.v3.' + key), '');
    assert.equal(restored.$('tidy-' + key).value, String(defaults[index]));
  }
  restored.presetTarget = () => [0, 0, 0, 47.6 / DEG];
  restored.tidyRender();
  assert.equal(restored.$('tidy-up-limit').value, '9');
  assert.equal(restored.$('tidy-down-limit').value, '53');
  assert.equal(restored.$('tidy-inspect-select').value, 'shelf');
  assert.equal(restored.$('tidy-drop-select').value, 'bin');
  assert.equal(saved.get('rebot.tidy.inspect'), 'shelf');
  assert.equal(saved.get('rebot.tidy.drop'), 'bin');
  assert.deepEqual(poses, [{ name: 'shelf' }, { name: 'bin' }]);
});

test('both drawers show saved and live Z, record at either pitch, and save only an edited table height', async () => {
  const timers = new Map(), writes = [], reads = [];
  let live = true, nextTimer = 0;
  let setup = { table_z_m: 0.011047, grip_pixel_norm: [0.5, 0.5], approach_height_m: 0.12,
    grasp_height_m: 0.025, camera_tilt_deg: -17.23, ibvs_forward_offset_m: 0,
    ibvs_lateral_offset_m: 0, ibvs_roll_offset_m: 0, ibvs_roll_offset_dir: 'forward' };
  const ctx = panel({
    S: { obs: { positions: inspect, tcp: { xyz_m: [0, 0, 0.0112] } } }, isLive: () => live,
    setInterval(fn, ms) { assert.equal(ms, 200); timers.set(++nextTimer, fn); return nextTimer; },
    clearInterval: (id) => timers.delete(id), posesLoad: async () => true, syncEpoch: noop,
    visPopOpen: noop, exVpopOpen: noop,
    commandRPC: async (path, body) => {
      assert.equal(path, '/api/v1/grasp/setup');
      writes.push({ ...body });
      const z = body.table_z_from_tcp ? 0.0124 : body.table_z_from_tcp_any_pitch ? -0.0108 : body.table_z_m;
      if (z !== undefined) setup = { ...setup, table_z_m: z };
      return { setup };
    },
  });
  const $ = ctx.$;
  ctx.fetch = async (path) => { reads.push(path); return { ok: true, json: async () => ({ supported: true, setup }) }; };
  ctx.store('lang', 'en');
  vm.runInContext(i18n, ctx);
  await $('btn-tidy').fire('click');
  await new Promise(setImmediate);
  assert.deepEqual(reads, ['/api/v1/grasp/setup']);
  assert.equal($('tidy-table-z').textContent, '11.0 mm');
  assert.equal($('tidy-live-tcp-z').textContent, '11.2 mm');
  for (const stale of [true, false]) {
    live = !stale;
    ctx.S.obs.tcp.xyz_m[2] = -0.0254;
    timers.get(1)();
    assert.equal($('tidy-live-tcp-z').textContent, stale ? '--' : '-25.4 mm');
    for (const id of ['tcp', 'any']) assert.equal($('tidy-table-' + id).disabled, stale);
  }
  const state = vm.runInContext('TIDY', ctx);
  for (const unavailable of ['busy', 'running', 'setup']) {
    state.busy = unavailable === 'busy';
    state.running = unavailable === 'running' ? {} : null;
    ctx.GR.setup = unavailable === 'setup' ? null : setup;
    ctx.tidyRender();
    for (const id of ['tcp', 'any']) assert.equal($('tidy-table-' + id).disabled, true, unavailable);
  }
  assert.equal($('tidy-table-z').textContent, '--');
  ctx.GR.setup = setup;
  ctx.tidyRender();
  for (const drawer of ['tidy', 'gset']) {
    if (drawer === 'gset') {
      $('tidy-open-gset').fire('click');
      await new Promise(setImmediate);
      assert.equal($('tidy-drawer').hidden, true);
      assert.equal($('gset').hidden, false);
      assert.equal(timers.size, 1);
      assert.ok(!timers.has(1));
      ctx.S.obs.tcp.xyz_m[2] = 0.0124;
      timers.get(2)();
      assert.equal($('gset-live-z').textContent, 'Current TCP Z: 12.4 mm');
    }
    for (const [button, field, mm] of [['tcp', 'table_z_from_tcp', '12.4'], ['any', 'table_z_from_tcp_any_pitch', '-10.8']]) {
      if (drawer === 'gset') {
        $('gset-table-mm').value = '20';
        $('gset-table-mm').fire('input');
      }
      await $(drawer + '-table-' + button).fire('click');
      assert.deepEqual(writes.at(-1), { [field]: true });
      assert.equal(ctx.GR.tableZEdited, false);
      assert.equal($('gset-table-mm').value, mm);
      assert.equal($('tidy-table-z').textContent, mm + ' mm');
    }
  }
  const field = $('gset-table-mm');
  assert.deepEqual([field.step, field.min, field.max], ['any', '-500', '500']);
  await $('gset-save').fire('click');
  assert.ok(!('table_z_m' in writes.at(-1)));
  ctx.document.activeElement = field;
  field.value = '-15.3';
  field.fire('input');
  ctx.S.obs.tcp = null;
  timers.get(2)();
  assert.equal($('gset-live-z').textContent, 'Current TCP Z: --');
  ctx.document.activeElement = null;
  ctx.gsetRender();
  assert.equal(field.value, '-15.3');
  await $('gset-save').fire('click');
  near(writes.at(-1).table_z_m, -0.0153);
  assert.equal($('tidy-table-z').textContent, '-15.3 mm');
  assert.equal(ctx.GR.tableZEdited, false);
  const count = writes.length;
  for (const invalid of ['', '501']) {
    field.value = invalid;
    field.fire('input');
    await $('gset-save').fire('click');
    assert.equal(writes.length, count);
  }
  $('gset-close').fire('click');
  assert.equal($('gset').hidden, true);
  assert.equal(timers.size, 0);
});

test('grip torque persists, clamps to the current jaw policy and resets to the profile maximum', () => {
  const armUi = readFileSync(join(__dirname, '../src/api/cockpit/shared/arm_ui.js'), 'utf8');
  const descriptor = vm.runInNewContext(armUi + '\narmUiFromSchema');
  const arm = (max, holding) => descriptor({
    dof: 1, joint_names: ['jaw'], limits: [{ min_position: -1, max_position: 0 }],
    gripper_joint: 0, capabilities: { gripper: true },
    gripper_policy: { closed_rad: 0, open_rad: -1, max_close_torque_nm: max, holding_torque_nm: holding },
  });
  const saved = new Map();
  const env = { store: (k, v) => v === undefined ? saved.get(k) : saved.set(k, String(v)) };
  const ctx = panel(env);
  edit(ctx, 'grip-torque', 0.55);
  assert.equal(saved.get('rebot.tidy.v3.grip-torque'), '0.55');
  const restored = panel(env), input = restored.$('tidy-grip-torque');
  assert.equal(input.value, '0.55');
  restored.store('lang', 'en');
  vm.runInContext(i18n, restored);
  restored.ARM = arm(0.42000001, 0.18);
  restored.tidyRender();
  assert.equal(input.min, '0.2');
  assert.equal(input.max, '0.42');
  assert.equal(input.value, '0.42');
  assert.match(restored.$('tidy-torque-hint').textContent, /0\.42 N·m/);
  input.value = '';
  restored.tidyRender();
  assert.equal(input.value, '', 'render preserves in-progress edits');
  edit(restored, 'grip-torque', 0.01);
  assert.equal(restored.tidyConfig().gripTorqueNm, 0.2);
  restored.$('tidy-reset').fire('click');
  assert.equal(saved.get('rebot.tidy.v3.grip-torque'), '');
  assert.equal(input.defaultValue, '0.42');
  assert.equal(restored.tidyConfig().gripTorqueNm, 0.42);
  restored.ARM = arm(0.12, 0.11);
  restored.tidyRender();
  assert.equal(input.min, input.max);
  for (const invalid of [undefined, 0, -0.5, NaN, '0.5']) {
    restored.ARM = arm(invalid, invalid);
    assert.equal(restored.ARM.jaw.maxCloseTorqueNm, null);
    assert.equal(restored.ARM.jaw.holdingTorqueNm, null);
    restored.tidyRender();
    assert.equal(input.min, '0.15');
    assert.equal(input.value, '1');
  }
});

test('record creates and overwrites tidy_inspect by ID, and the test buttons dispatch the selected move', async () => {
  const calls = [], presets = [];
  const ctx = panel({
    PS: { list: [{ name: 'bin' }], rev: 10 }, posesLoad: () => true,
    requireLeaseSyncOrPrompt: () => ({}), isControlSnapValid: () => true, armPresetAvailable: () => true,
    armUi: { allows: () => true }, runPreset: (name, target) => presets.push([name, [...target]]), poseErr: (e) => e.message,
    commandRPC: (path, body) => {
      calls.push([path, { ...body }]);
      if (path.endsWith('/save')) {
        if (!body.id) ctx.PS.list.push({ name: body.name, id: 'abc', positions: inspect.slice(), tcp: { position: [0.1, 0.2, 0.3] } });
        ctx.PS.rev++;
      }
    },
  });
  let ready = 0;
  ctx.tidyMoveReady = () => { ready++; };
  ctx.tidyFillPoses();
  edit(ctx, 'drop-select', 'bin');
  edit(ctx, 'move-speed', 80);
  edit(ctx, 'down-limit', 20);
  const click = (id) => ctx.$('tidy-' + id).fire('click');
  await click('inspect-test');
  assert.deepEqual(presets, [['inspect', [...inspect.slice(0, 4), 0, 0, inspect[6]]]]);
  ctx.armPresetAvailable = () => false;
  await click('inspect-test');
  assert.equal(presets.length, 1);
  await click('inspect-record');
  assert.equal(ctx.store('rebot.tidy.inspect'), 'tidy_inspect');
  assert.equal(ctx.$('tidy-inspect-select').value, 'tidy_inspect');
  assert.equal(ctx.$('tidy-inspect-info').textContent, 'XYZ · 100, 200, 300 mm · J4 28.6°');
  await click('inspect-record');
  await click('inspect-test');
  await click('drop-test');
  assert.equal(ready, 4);
  assert.deepEqual(calls, [
    ['/api/v1/poses/save', { name: 'tidy_inspect', expected_revision: 10 }],
    ['/api/v1/poses/save', { name: 'tidy_inspect', id: 'abc', expected_revision: 11 }],
    ['/api/v1/action/move_to_pose', { name: 'tidy_inspect', include_gripper: false, speed_scale: 0.8, tag: 'tidy-test' }],
    ['/api/v1/action/move_to_pose', { name: 'bin', include_gripper: false, speed_scale: 0.8, tag: 'tidy-test' }],
  ]);
});

test('start checks the limit order and validates the selected observe pose before and after reloading', async () => {
  const modes = ['reversed', 'stale', 'removed', 'became stale', 'no preset', 'default', 'custom'];
  for (const mode of modes) {
    const named = { name: 'shelf', stale: mode === 'stale' }, drop = { name: 'bin' };
    const custom = !['no preset', 'default'].includes(mode);
    let loads = 0, started = null;
    const ctx = panel({
      PS: { list: [drop, named] }, S: { obs: {} }, ARM: {}, motionIntentSeq: 0,
      armUi: { allows: () => true }, armPresetAvailable: () => mode === 'default',
      presetTarget: () => mode === 'default' ? inspect.slice() : null,
      requireLeaseSyncOrPrompt: () => ({}), releaseAll: noop, presetArmdBusy: () => false,
      setInterval: noop, clearInterval: noop, posesLoad: () => {
        loads++;
        if (mode === 'removed') ctx.PS.list = [drop];
        if (mode === 'became stale') named.stale = true;
        return true;
      },
    });
    ctx.tidyMoveReady = ctx.tidyCheck = noop;
    ctx.tidyLoop = (run) => { started = run; };
    ctx.tidyFillPoses('bin', custom ? 'shelf' : '');
    if (mode === 'reversed') {
      edit(ctx, 'up-limit', 88, 'input');
      assert.equal(ctx.$('tidy-limit-hint').textContent, 'tidy.limitError');
      assert.ok(ctx.$('tidy-limit-hint').classList.contains('bad'));
    }
    const blocked = ['reversed', 'stale', 'no preset'].includes(mode);
    if (mode === 'custom' || mode === 'default') {
      edit(ctx, 'up-limit', 10, 'input');
      edit(ctx, 'down-limit', 45, 'input');
    }
    assert.equal(ctx.$('tidy-start').disabled, blocked, mode);
    await ctx.tidyStart();
    assert.equal(loads, blocked ? 0 : 1, mode);
    if (['default', 'custom'].includes(mode)) {
      assert.equal(started.inspectPose, custom ? 'shelf' : '');
      assert.equal(started.drop, 'bin');
      assert.equal(started.cfg.stableFrames, 3);
      near(started.cfg.upRad * DEG, 10);
      near(started.cfg.downRad * DEG, 45);
    } else {
      assert.equal(started, null, mode);
      assert.equal(ctx.$('tidy-start').disabled, true);
    }
    if (named.stale) {
      assert.ok(ctx.$('tidy-inspect-select').options.find((o) => o.value === 'shelf').text.includes('⚠'));
      assert.ok(ctx.$('tidy-inspect-info').classList.contains('bad'));
    }
  }
});

test('busy and running lock every parameter, pose control, rule editor and background control', () => {
  const ctx = panel({ PS: { list: [{ name: 'bin' }] }, isLive: () => true, S: { obs: { positions: inspect } } });
  ctx.tidyFillPoses('bin', '');
  assert.equal(ctx.$('tidy-bg-clear').disabled, true);
  ctx.tidySetBackground([{ j4: 10, u: 0.5, v: 0.5, w: 0.1, h: 0.1 }], true);
  addRule(ctx, 'cup', 'bin');
  edit(ctx, 'rule-labels', 'bottle', 'input');
  const remove = ctx.$('tidy-rule-list').firstChild.lastChild;
  const inputs = [...html.matchAll(/<(?:input|select) id="(tidy-[^"]+)"/g)].map((m) => m[1]);
  const controls = [...inputs, ...['up-cap', 'down-cap', 'reset', 'inspect-record', 'drop-record', 'inspect-test',
    'drop-test', 'start', 'bg-learn', 'bg-clear', 'rule-add'].map((k) => 'tidy-' + k)];
  const state = vm.runInContext('TIDY', ctx);
  for (const [busy, running] of [[true, null], [false, {}], [false, null]]) {
    Object.assign(state, { busy, running });
    ctx.tidyRender();
    for (const id of controls) assert.equal(ctx.$(id).disabled, busy || !!running, id);
    assert.equal(remove.disabled, busy || !!running);
    assert.equal(ctx.$('tidy-stop').disabled, !running);
  }
  remove.fire('click');
  assert.deepEqual(JSON.parse(ctx.store('rebot.tidy.v3.drop-rules')), []);
  ctx.$('tidy-bg-clear').fire('click');
  assert.deepEqual(JSON.parse(ctx.store('rebot.tidy.v3.bg-samples')), []);
  assert.equal(ctx.store('rebot.tidy.v3.bg-on'), '0');
  assert.equal(ctx.$('tidy-bg-clear').disabled, true);
});

test('inline table Apply and Enter save only a valid millimetre value', async () => {
  const writes = [];
  const setup = { grip_pixel_norm: [0.5, 0.5], table_z_m: 0 };
  const ctx = panel({
    syncEpoch: noop,
    commandRPC: async (path, body) => {
      assert.equal(path, '/api/v1/grasp/setup');
      writes.push({ ...body });
      return { setup: { ...setup, ...body } };
    },
  });
  const field = ctx.$('gset-table-mm'), apply = ctx.$('gset-table-apply');
  const enter = () => field.fire('keydown', { key: 'Enter', preventDefault: noop });
  assert.match(html, /<button\b[^>]*id="gset-table-apply"[^>]*data-op="\/api\/v1\/grasp\/setup"/);
  ctx.gsetRender();
  assert.equal(apply.disabled, true);
  field.value = '10.8';
  enter();
  assert.deepEqual(writes, []);
  ctx.GR.setup = setup;
  ctx.gsetRender();
  assert.equal(apply.disabled, false);
  for (const [value, submit] of [['10.8', () => apply.fire('click')], ['12.3', enter],
    ['-10.875', enter], ['0', enter], ['-500', () => apply.fire('click')], ['500', enter]]) {
    ctx.$('gset-approach').value = ''; // the full form could not be saved
    field.value = value;
    field.fire('input');
    assert.equal(field.reportValidity(), true, value);
    const before = writes.length;
    submit();
    assert.deepEqual(writes.slice(before), [{ table_z_m: Number(value) / 1000 }]);
    await new Promise(setImmediate);
    assert.equal(ctx.GR.tableZEdited, false);
    assert.equal(Number(field.value), Number(value));
  }
  const count = writes.length;
  for (const invalid of ['', 'NaN', 'Infinity', '-500.01', '500.01']) {
    field.value = invalid;
    field.fire('input');
    apply.click();
    enter();
  }
  field.value = '12.3';
  field.fire('keydown', { key: 'Tab' });
  assert.equal(writes.length, count);
});

test('capture failures show the same actionable hint in the setup status and toast in each language', async () => {
  const still = { zh: '请等机械臂完全静止后再记录桌面高度', en: 'Wait until the arm is completely still before recording table height.' };
  const cases = [
    ['requires the tool within 5 deg of vertical (current tilt 23.7 deg)', {
      zh: '夹爪不够垂直（当前倾角 23.7°，要求 ≤ 5°），请调直或改用「任意角度记录桌面」',
      en: 'Gripper tilt is 23.7° (needs ≤ 5°). Straighten vertically or use "Record at any angle".',
    }],
    ['requires the gripper closed (measured -1.500 rad, closed 0.000 rad)', {
      zh: '记录垂直桌面高度前请先闭合夹爪（或改用「任意角度记录桌面」）',
      en: 'Close the gripper first for vertical capture (or use "Record at any angle").',
    }],
    ['requires the arm to remain still for at least 0.2 s with fresh distinct hardware samples', still],
    ['requires measured joint velocities <= 0.02 rad/s', still],
    ['requires the arm to be stationary', still],
  ];
  for (const lang of ['zh', 'en']) {
    const toasts = [];
    let message;
    const ctx = panel({
      GR: { setup: { grip_pixel_norm: [0.5, 0.5] } },
      isCancelledErr: () => false, toast: (...args) => toasts.push(args),
      commandRPC: async () => { throw Object.assign(new Error(message), { code: 'INVALID_COMMAND' }); },
    });
    ctx.store('lang', lang);
    vm.runInContext(i18n, ctx);
    ctx.gsetRender();
    assert.equal(ctx.t('gset.table.apply'), lang === 'zh' ? '应用' : 'Apply');
    for (const [reason, hint] of cases) {
      message = 'table_z_from_tcp ' + reason;
      await ctx.$('gset-table-tcp').fire('click');
      assert.deepEqual(toasts.splice(0), [[hint[lang], 'err', 'INVALID_COMMAND']]);
      assert.equal(ctx.$('gset-status').textContent, hint[lang]);
    }
    message = 'table_z_from_tcp requires fresh joint feedback';
    await ctx.$('gset-table-any').fire('click');
    assert.ok(toasts[0][0].includes(message));
    assert.equal(ctx.$('gset-status').textContent, message);
  }
});

test('English and Chinese have matching keys and translate Tidy and grasp setup labels and hints', () => {
  const { zh, en } = vm.runInNewContext(i18n + '\nI18N', { store: () => 'en' });
  assert.deepEqual(Object.keys(zh).sort(), Object.keys(en).sort());
  for (const [key, chinese, english] of [
    ['tidy.maxArea', '最大目标面积（%）', 'Max object area (%)'],
    ['tidy.widthFilter', '自动抓取时按夹爪开口过滤过宽目标', 'Filter objects wider than gripper during auto-grasp'],
    ['tidy.tag.size', '超大', 'Large'], ['tidy.tag.wide', '超宽', 'Wide'], ['tidy.tag.edge', '入镜中', 'Entering'],
  ]) assert.deepEqual([zh[key], en[key]], [chinese, english]);
  for (const [, key] of (source + graspSource + html).matchAll(/["']((?:tidy|grasp|gset)\.\w+(?:\.\w+)*)["']/g)) {
    assert.ok(zh[key] && en[key], key);
    const tokens = (s) => [...s.matchAll(/\{(\w+)\}/g)].map((m) => m[1]).sort();
    assert.deepEqual(tokens(en[key]), tokens(zh[key]), key);
  }
});

test('gripper force trips show holding info only during a running grasp', () => {
  const teleop = readFileSync(join(__dirname, '../src/api/cockpit/panels/motion/teleop.js'), 'utf8');
  const render = teleop.match(/^function renderMotionLimit\([\s\S]*?^\}/m)[0];
  for (const [lang, holding, stopped] of [
    ['zh', '已达设定夹取力矩上限，保持夹持', '夹爪力过大，已停止'],
    ['en', 'Reached configured grip torque limit; holding', 'Gripper force too high; stopped'],
  ]) {
    const toasts = [];
    const ctx = panel({ ML: {}, toast: (...args) => toasts.push(args) });
    ctx.store('lang', lang);
    vm.runInContext(i18n + '\n' + render, ctx);
    assert.equal(ctx.t('ml.grip_force_grasp'), holding);
    let trips = 3;
    const obs = (action) => ctx.renderMotionLimit({
      action, gripper: { force_limit_trips: trips }, motion_limit: { reason: 'gripper_force' },
    });
    for (const [action, message, severity] of [
      [{ kind: 'grasp', state: 'running' }, holding, 'info'],
      [{ kind: 'grasp', state: 'done' }, stopped, 'err'],
      [{ kind: 'gripper', state: 'running' }, stopped, 'err'],
      [undefined, stopped, 'err'],
    ]) {
      obs(action);
      assert.deepEqual(toasts, []);
      assert.equal(ctx.$('ml-chip').textContent, message);
      trips++;
      obs(action);
      assert.deepEqual(toasts.splice(0), [[message, severity, 'GRIPPER_FORCE']]);
    }
  }
});

const prefix = 'rebot.tidy.v3.';
const detectSource = readFileSync(join(__dirname, '../src/api/cockpit/panels/vision/detect.js'), 'utf8');
const publishSource = detectSource.match(/^function publishLiveDetections\([\s\S]*?^\}/m)[0];

// Run the drawer's actual start, lease checks, inspection, servo loop and stop listeners
// against a simulated clock. Only the arm, detector transport and browser are mocked.
function mockRun(onTick = noop, overrides = {}) {
  let now = 100;
  const commands = [], frames = [], toasts = [], modes = [], timers = new Map();
  const s = { obs: { positions: inspect.slice(), is_torqued: true, stop_generation: 1 }, obsAt: now, sequenceId: 0 };
  const ctx = panel({
    S: s, ARM: {}, CFG: { maxLead: 0.2, staleMs: 2000 }, CLIENT_ID: 'test', motionIntentSeq: 0,
    performance: { now: () => now }, modelLimits6: () => ({ lo: inspect.map(() => -2), hi: inspect.map(() => 2) }),
    armUi: { allows: () => true }, armPresetAvailable: () => true, jointFeedbackState: () => 'ok',
    presetArmdBusy: () => false, posesLoad: () => true, releaseAll: noop, requireLeaseSyncOrPrompt: () => ({ leaseGen: 2 }),
    canMove: () => true, isLive: () => true, isStopped: () => false, colHold: () => false, gcOn: () => false,
    isControlSnapValid: () => true, isSameLease: () => true, canSendStop: () => true, stopMotion: noop,
    cancelledError: () => new Error('stopped'), lockReason: () => 'stopped',
    VM: { mode: 'off', state: 'ok' }, DET: { avail: true, enabled: false },
    setVisionMode(mode) { modes.push(mode); ctx.VM.mode = mode; ctx.DET.enabled = true; },
    armSendFrame(frame) {
      frames.push({ ...frame, now });
      s.obs.positions = frame.positions;
      if (frame.type === 'preset') ctx.tidyMotionReply({ type: 'preset_ack', name: frame.name });
      return true;
    },
    commandRPC(path, body) {
      commands.push({ path, body });
      if (path === '/api/v1/motion/jog') s.obs.positions = body.target_positions;
      s.obs.action = { id: commands.length, state: 'done' };
      return { action_id: commands.length };
    },
    bindStopButton: (el, _, stop) => el.addEventListener('click', stop),
    setInterval(fn) { timers.set(1, fn); return 1; }, clearInterval: (id) => timers.delete(id),
    setTimeout(fn, ms) {
      now += ms;
      assert.ok(now < 20000, 'simulated run must finish');
      s.obsAt = now;
      onTick(ctx, now, frames);
      for (const watch of timers.values()) watch();
      fn();
    },
    toast: (...args) => toasts.push(args), ...overrides,
  });
  vm.runInContext(publishSource, ctx);
  edit(ctx, 'up-limit', 10);
  edit(ctx, 'down-limit', 20);
  edit(ctx, 'sweep-sec', 1.5);
  ctx.tidyFillPoses();
  const state = vm.runInContext('TIDY', ctx);
  return { ctx, state, s, commands, frames, toasts, modes, timers };
}

test('stop-on-detect locks a large single-edge object without a drop pose, valid rules, or a grasp command', async () => {
  const saved = new Map([[prefix + 'drop-rules', JSON.stringify([{ labels: ['cup'], pose: 'missing' }])]]);
  const contour = [[0.225, 0.687], [0.775, 0.687], [0.775, 0.997], [0.225, 0.997]];
  const detected = { label: 'cup', x0: 0.225, x1: 0.775, y0: 0.687, y1: 0.997, score: 0.87, contour };
  const { ctx, state, frames, commands, toasts, timers } = mockRun((ctx, _, frames) => {
    if (ctx.DET.enabled) ctx.publishLiveDetections(frames.some((f) => f.type === 'servo') ? [detected] : [], 'det_ws');
  }, { store: (k, v) => v === undefined ? saved.get(k) : saved.set(k, v) });
  assert.equal(ctx.$('tidy-start').disabled, true);
  toggle(ctx, 'auto-grasp', false);
  edit(ctx, 'zone-h', 70);
  assert.equal(saved.get(prefix + 'auto-grasp'), '0');
  assert.equal(ctx.$('tidy-start').disabled, false);
  assert.equal(ctx.$('tidy-rule-error').hidden, true);
  ctx.store('lang', 'en');
  vm.runInContext(i18n, ctx);
  await ctx.$('tidy-start').fire('click');
  assert.equal(state.status, 'tidy.foundStopped');
  assert.equal(state.vars.label, 'cup');
  const sel = ctx.GR.sel;
  assert.deepEqual([...sel.box], [detected.x0, detected.y0, detected.x1, detected.y1]);
  near(sel.point[0], 0.5); near(sel.point[1], 0.842);
  assert.equal(sel.score, 0.87);
  assert.equal(sel.seenAt, ctx.performance.now());
  assert.equal(ctx.selContour(sel).pts, contour);
  assert.equal(ctx.$('grasp-bar').hidden, false);
  assert.equal(ctx.$('grasp-label').textContent, 'cup');
  assert.equal(ctx.$('grasp-go').disabled, false);
  assert.equal(ctx.$('grasp-place-row').hidden, false);
  assert.equal(ctx.$('grasp-place-target').classList.contains('bad'), true);
  assert.equal(state.running, null);
  assert.equal(state.pickedCount, 0);
  assert.equal(timers.size, 0);
  assert.equal(ctx.$('tidy-bar').hidden, true);
  assert.match(ctx.$('tidy-status').textContent, /Detected cup/);
  assert.deepEqual(toasts, [[ctx.$('tidy-status').textContent, 'info']]);
  assert.deepEqual(commands.map((c) => c.path), ['/api/v1/action/gripper']);
  const servo = frames.filter((f) => f.type === 'servo');
  assert.equal(servo.length, 4); // one sweep step, then three centered frames
  for (const f of servo) assert.equal(f.positions[3], servo[0].positions[3]);
});

test('manual placement settings sync in both directions, persist on reload and reset together', () => {
  const saved = new Map();
  const env = { store: (k, v) => v === undefined ? saved.get(k) : saved.set(k, String(v)) };
  const ctx = panel(env), inline = ctx.$('grasp-auto-place');
  assert.equal(inline.checked, true);
  assert.equal(ctx.$('tidy-auto-place').checked, true);
  assert.equal(ctx.$('tidy-return-observe').checked, false);
  toggle(ctx, 'auto-place', false);
  assert.equal(inline.checked, false);
  assert.equal(ctx.$('tidy-return-observe').disabled, true);
  inline.checked = true;
  inline.fire('change');
  assert.equal(ctx.$('tidy-auto-place').checked, true);
  assert.equal(ctx.$('tidy-return-observe').disabled, false);
  toggle(ctx, 'return-observe', true);
  inline.checked = false;
  inline.fire('change');
  const restored = panel(env);
  restored.tidyRender();
  assert.equal(restored.$('grasp-auto-place').checked, false);
  assert.equal(restored.$('tidy-auto-place').checked, false);
  assert.equal(restored.$('tidy-return-observe').checked, true);
  assert.equal(restored.$('tidy-return-observe').disabled, true);
  restored.$('tidy-reset').fire('click');
  assert.equal(restored.$('grasp-auto-place').checked, true);
  assert.equal(restored.$('tidy-return-observe').checked, false);
  assert.equal(saved.get(prefix + 'auto-place'), '1');
  assert.equal(saved.get(prefix + 'return-observe'), '0');
});

// Exercise the object-card click, grasp acknowledgement, telemetry and Tidy continuation on
// the same simulated arm. Like commandRPC, the transport advances the intent at dispatch.
function manualGrasp(poses = [{ name: 'bin' }, { name: 'cups' }, { name: 'shelf' }]) {
  const rig = mockRun(), { ctx, s, commands } = rig;
  Object.assign(s, { leaseGeneration: 7, epoch: 3, detections: [box(0.5, 0.5)] });
  ctx.DET.enabled = true;
  ctx.GR.setup = {};
  ctx.store('rebot.tidy.drop', 'bin');
  ctx.store('rebot.tidy.inspect', 'shelf');
  const rpc = ctx.commandRPC;
  Object.assign(ctx, {
    graspVideoPoint: () => [0.5, 0.5], aruAt: () => undefined, buzz: noop,
    leaseModalOrPending: () => false, isLocked: () => false, syncEpoch: noop,
    captureControlSnap: () => ({ leaseGen: s.leaseGeneration, epoch: s.epoch }),
    isControlSnapValid: (snap) => snap.leaseGen === s.leaseGeneration && snap.epoch === s.epoch,
    posesLoad: async () => { ctx.PS.list = poses; return true; },
    commandRPC: async (path, body) => {
      ctx.motionIntentSeq++;
      const ack = rpc(path, body);
      if (path.endsWith('/grasp')) Object.assign(s.obs.action, { kind: 'grasp', state: 'running' });
      return ack;
    },
  });
  function select() { ctx.$('video-box').fire('click'); }
  function finish(state = 'done') {
    s.obs.action = { kind: 'grasp', id: 1, state };
    ctx.graspOnObs(s.obs);
    return new Promise(setImmediate); // allow the fenced placement and simulated settle timers to finish
  }
  return { ...rig, select, finish, paths: () => commands.map(({ path }) => path.split('/').pop()) };
}

test('a click and immediate Go share the lazy pose load, route by label, cap torque and optionally return', async () => {
  for (const returnObserve of [false, true]) {
    const { ctx, state, s, commands, timers, toasts, select, finish, paths } = manualGrasp();
    let release, loads = 0;
    ctx.posesLoad = () => new Promise((resolve) => {
      loads++;
      release = () => { ctx.PS.list = ['cups', 'bin', 'shelf'].map((name) => ({ name })); resolve(true); };
    });
    ctx.tidySaveRules([{ labels: ['cup'], pose: 'cups' }]);
    edit(ctx, 'grip-torque', 0.35);
    toggle(ctx, 'return-observe', returnObserve);
    select();
    assert.equal(ctx.$('grasp-place-target').textContent, 'grasp.placeUnset');
    const grasp = ctx.$('grasp-go').fire('click');
    assert.equal(commands.length, 0);
    assert.equal(loads, 1);
    release();
    await grasp;
    assert.deepEqual(paths(), ['grasp']);
    assert.equal(commands[0].body.close_torque_nm, 0.35);
    const pending = ctx.GR.pendingPlace;
    assert.equal(pending.actionId, 1);
    assert.equal(pending.intent, ctx.motionIntentSeq);
    assert.equal(pending.snap.leaseGen, s.leaseGeneration);
    assert.equal(pending.stopGeneration, s.obs.stop_generation);
    assert.equal(pending.arm, ctx.ARM);
    assert.equal(pending.label, 'cup');
    assert.equal(ctx.$('grasp-place-target').textContent, 'cups');
    assert.equal(ctx.$('grasp-place-target').classList.contains('bad'), false);
    assert.equal(ctx.$('grasp-place-row').hidden, true);
    toggle(ctx, 'return-observe', !returnObserve); // the grasp owns the original choice
    const placed = finish();
    assert.equal(ctx.GR.pendingPlace, null);
    assert.equal(ctx.$('tidy-bar').hidden, false);
    assert.equal(timers.size, 1);
    await placed;
    assert.deepEqual(paths(), ['grasp', 'move_to_pose', 'gripper', ...(returnObserve ? ['move_to_pose'] : [])]);
    assert.deepEqual({ ...commands[1].body }, { name: 'cups', speed_scale: 0.5, include_gripper: false, tag: 'tidy' });
    assert.deepEqual({ ...commands[2].body }, { command: 'open', tag: 'tidy' });
    if (returnObserve) assert.equal(commands[3].body.name, 'shelf');
    assert.equal(state.running, null);
    assert.equal(timers.size, 0);
    assert.equal(state.pickedCount, 1);
    assert.equal(state.vars.name, 'cups');
    assert.deepEqual(toasts, [['tidy.placedDone', 'ok']]);
    await finish();
    assert.equal(state.pickedCount, 1);
  }
});

test('manual Go loads the saved default itself and skips a stale observe pose after releasing', async () => {
  const { ctx, state, commands, finish, toasts } = manualGrasp([{ name: 'bin' }, { name: 'shelf', stale: true }]);
  ctx.tidySaveRules([{ labels: ['cup'], pose: 'deleted' }]);
  toggle(ctx, 'return-observe', true);
  ctx.GR.sel = { label: 'cup', box: [0.4, 0.4, 0.6, 0.6], score: 1 };
  await ctx.graspGo();
  assert.equal(ctx.GR.pendingPlace.dropName, 'bin');
  await finish();
  assert.equal(commands.length, 3);
  assert.equal(state.pickedCount, 1);
  assert.deepEqual(toasts, [['tidy.returnSkipped', 'warn'], ['tidy.placedDone', 'ok']]);
});

test('manual return uses the default observe preset and warns if that preset is unavailable', async () => {
  for (const mode of ['scan pose', 'declared preset', 'unavailable']) {
    const { ctx, state, frames, select, finish, toasts } = manualGrasp();
    ctx.store('rebot.tidy.inspect', '');
    ctx.armUi.allows = (op) => op !== 'view_frame' || mode === 'scan pose';
    ctx.armPresetAvailable = () => mode !== 'unavailable';
    toggle(ctx, 'return-observe', true);
    select();
    await ctx.graspGo();
    await finish();
    assert.equal(state.status, 'tidy.placedDone');
    assert.equal(state.pickedCount, 1);
    if (mode === 'unavailable') {
      assert.equal(frames.length, 0);
      assert.equal(toasts[0][0], 'tidy.returnSkipped');
    } else {
      assert.deepEqual(frames.map((f) => f.name), ['inspect']);
      const expected = mode === 'scan pose' ? ctx.tidyDefaultInspectTarget(ctx.tidyConfig()) : inspect;
      assert.deepEqual([...frames[0].positions], [...expected]);
    }
  }
});

test('failed drop moves and failed releases end the run without counting a placement or returning', async () => {
  for (const failure of ['move_to_pose', 'gripper']) {
    const { ctx, state, s, select, finish, paths } = manualGrasp();
    toggle(ctx, 'return-observe', true);
    select();
    await ctx.graspGo();
    const rpc = ctx.commandRPC;
    ctx.commandRPC = (path, body) => {
      const ack = rpc(path, body);
      if (path.endsWith('/' + failure)) s.obs.action.state = 'failed';
      return ack;
    };
    await finish();
    assert.deepEqual(paths(), failure === 'gripper' ? ['grasp', 'move_to_pose', 'gripper'] : ['grasp', 'move_to_pose']);
    assert.equal(state.pickedCount, 0);
    assert.equal(state.running, null);
    assert.equal(state.status, 'tidy.error');
  }
});

test('missing or stale drop, disabled auto-place, and profiles without pose moves all allow grasp-only', async () => {
  for (const mode of ['missing', 'stale', 'off', 'unsupported']) {
    const { ctx, select, finish, toasts, paths } = manualGrasp(mode === 'missing' ? [] : [{ name: 'bin', stale: mode === 'stale' }]);
    if (mode === 'off') toggle(ctx, 'auto-place', false);
    if (mode === 'unsupported') ctx.armUi.allows = (op) => op !== 'move_to_pose';
    select();
    assert.equal(ctx.$('grasp-place-row').hidden, mode === 'unsupported');
    await ctx.graspGo();
    assert.equal(ctx.GR.pendingPlace, null);
    await finish();
    assert.deepEqual(paths(), ['grasp'], mode);
    const warn = mode === 'missing' || mode === 'stale';
    assert.deepEqual(toasts, [...(warn ? [['grasp.noDrop', 'warn']] : []), ['grasp.res.ok', 'ok']], mode);
  }
});

test('only a matching successful grasp may start placement, with its original lease and intent', async () => {
  for (const reason of ['grasp Stop', 'E-stop', 'failed', 'cancelled', 'other grasp', 'other run', 'lease', 'stop generation', 'intent']) {
    const { ctx, state, s, select, finish, paths } = manualGrasp();
    select();
    await ctx.graspGo();
    const pending = ctx.GR.pendingPlace;
    assert.ok(pending, reason);
    if (reason === 'grasp Stop') ctx.graspStop('button');
    if (reason === 'E-stop') {
      s.state = 'EStop';
      ctx.holdCancels.forEach((cancel) => cancel());
    }
    if (reason === 'lease') s.leaseGeneration++;
    if (reason === 'stop generation') s.obs.stop_generation++;
    if (reason === 'intent') ctx.motionIntentSeq++;
    if (reason === 'other run') state.running = {};
    if (reason === 'other grasp') {
      ctx.graspOnObs({ timestamp: 2, action: { kind: 'grasp', id: 27, finished_at: 1, state: 'done' } });
      assert.equal(ctx.GR.pendingPlace, pending);
      assert.deepEqual(paths(), ['grasp']);
      pending.actionId = 27;
    }
    await finish(['failed', 'cancelled'].includes(reason) ? reason : 'done');
    assert.equal(ctx.GR.pendingPlace, null, reason);
    assert.equal(state.pickedCount, 0, reason);
    assert.deepEqual(paths(), ['grasp'], reason);
  }
});

test('Stop during pose lookup, grasp ack, terminal observation, or placement move fences every later command', async () => {
  for (const phase of ['poses', 'ack', 'observation', 'move']) {
    const { ctx, state, select, finish, paths } = manualGrasp();
    let resume;
    const delayed = (original) => (...args) => {
      const result = original(...args);
      return new Promise((resolve) => { resume = () => resolve(result); });
    };
    if (phase === 'poses') {
      ctx.posesLoad = () => new Promise((resolve) => { resume = () => { ctx.PS.list = [{ name: 'bin' }]; resolve(true); }; });
    }
    select();
    if (phase === 'ack') ctx.commandRPC = delayed(ctx.commandRPC);
    const grasp = ctx.graspGo();
    await new Promise(setImmediate);
    if (phase === 'move' || phase === 'observation') {
      if (phase === 'move') ctx.commandRPC = delayed(ctx.commandRPC);
      finish();
      assert.equal(ctx.$('tidy-bar').hidden, false);
      if (phase === 'move') {
        await new Promise(setImmediate);
        ctx.$('tidy-bar-stop').fire('click');
      } else {
        // The same WS observation carries grasp completion and a transition to E-stop.
        ctx.isStopped = () => true;
        ctx.holdCancels.forEach((cancel) => cancel());
      }
    } else ctx.holdCancels.forEach((cancel) => cancel());
    if (resume) resume();
    await grasp;
    if (phase === 'ack') await finish();
    await new Promise(setImmediate);
    assert.equal(ctx.GR.pendingPlace, null, phase);
    assert.equal(state.running, null, phase);
    assert.equal(state.pickedCount, 0, phase);
    assert.deepEqual(paths(), phase === 'poses' ? [] : phase === 'move' ? ['grasp', 'move_to_pose'] : ['grasp'], phase);
  }
});

test('terminal telemetry before the grasp ack places once, and a rejected grasp never places', async () => {
  for (const accepted of [true, false]) {
    const { ctx, s, select, state, toasts, paths } = manualGrasp();
    const rpc = ctx.commandRPC;
    let respond;
    ctx.commandRPC = (path, body) => {
      ctx.commandRPC = rpc;
      const ack = rpc(path, body);
      return new Promise((resolve, reject) => {
        respond = () => accepted ? resolve(ack) : reject(new Error('grasp rejected'));
      });
    };
    ctx.isCancelledErr = () => false;
    select();
    const grasp = ctx.graspGo();
    await new Promise(setImmediate);
    s.obs.previous_action = { ...s.obs.action, state: 'done', finished_at: 10 };
    s.obs.timestamp = 10;
    s.obs.action = null;
    ctx.graspOnObs(s.obs);
    assert.equal(toasts.length, 0);
    respond();
    await grasp;
    await new Promise(setImmediate);
    assert.equal(ctx.GR.pendingPlace, null);
    assert.equal(state.pickedCount, Number(accepted));
    assert.deepEqual(paths(), accepted ? ['grasp', 'move_to_pose', 'gripper'] : ['grasp']);
  }
});

test('a repeated pair of grasp results produces one placement and one notification per result', async () => {
  const { ctx, state, s, select, toasts, finish } = manualGrasp();
  select();
  await ctx.graspGo();
  s.obs.timestamp = 20;
  s.obs.previous_action = { kind: 'grasp', id: 27, state: 'cancelled', finished_at: 19 };
  await finish();
  await finish();
  assert.deepEqual(toasts.map(([key]) => key), ['grasp.res.cancel', 'tidy.placedDone']);
  assert.equal(state.pickedCount, 1);
});

test('auto-grasp sends the run’s grip torque to the grasp endpoint', async () => {
  const requests = [];
  const { ctx } = mockRun((ctx) => {
    if (ctx.DET.enabled) {
      ctx.$('tidy-grip-torque').value = '1';
      ctx.publishLiveDetections([box(0.5, 0.5)], 'det_ws');
    }
  }, {
    PS: { list: [{ name: 'bin' }] }, GR: { strategies: ['ibvs_mask'] },
    graspSelectedInvalid: () => null, graspTaskCur: () => null,
    graspRPC(path, body) { requests.push({ path, body }); throw new Error('end test after grasp submission'); },
  });
  ctx.tidyFillPoses('bin');
  edit(ctx, 'grip-torque', 0.35);
  await ctx.tidyStart();
  assert.equal(requests.length, 1);
  assert.equal(requests[0].path, '/api/v1/action/grasp');
  assert.equal(requests[0].body.close_torque_nm, 0.35);
});

test('auto-grasp validates the default and every rule before and after refreshing poses', async () => {
  for (const when of ['before', 'after']) for (const what of ['missing rule', 'stale rule', 'missing default', 'stale default']) {
    const list = [{ name: 'bin' }, { name: 'drinks' }];
    const invalidate = () => {
      const index = list.findIndex((p) => p.name === (what.endsWith('rule') ? 'drinks' : 'bin'));
      if (what.startsWith('stale')) list[index].stale = true;
      else list.splice(index, 1);
    };
    let loads = 0;
    const { ctx, state, commands } = mockRun(noop, { PS: { list }, posesLoad() { loads++; invalidate(); return true; } });
    ctx.tidyFillPoses('bin');
    addRule(ctx, 'cup', 'drinks');
    if (when === 'before') invalidate();
    ctx.tidyRender();
    assert.equal(ctx.$('tidy-start').disabled, when === 'before');
    await ctx.tidyStart();
    assert.equal(loads, when === 'before' ? 0 : 1);
    assert.equal(commands.length, 0);
    assert.equal(state.running, null);
    assert.equal(state.status, 'tidy.error');
    assert.equal(ctx.$('tidy-start').disabled, true);
    if (what.endsWith('rule')) {
      assert.equal(ctx.$('tidy-rule-error').textContent, 'tidy.ruleInvalid');
      assert.equal(ctx.$('tidy-rule-error').hidden, false);
      assert.equal(ctx.$('tidy-rule-list').firstChild.firstChild.classList.contains('bad'), true);
    }
  }
});

test('routing uses the first matching normalized label, preserves rules on reset and places at the routed pose', async () => {
  const saved = new Map(), list = ['bin', 'drinks', 'other'].map((name) => ({ name }));
  const env = { PS: { list }, store: (k, v) => v === undefined ? saved.get(k) : saved.set(k, String(v)) };
  const ctx = panel(env);
  ctx.tidyFillPoses('bin');
  addRule(ctx, ' CUP, Bottle， 罐 ，cup, ', 'drinks');
  addRule(ctx, 'cup, object', 'other');
  const samples = [{ j4: 14, u: 0.5, v: 0.5, w: 0.1, h: 0.1 }];
  ctx.tidySetBackground(samples, true);
  toggle(ctx, 'auto-grasp', false);
  const restored = panel(env);
  assert.equal(restored.$('tidy-auto-grasp').checked, false);
  restored.$('tidy-reset').fire('click');
  const run = { drop: 'bin', cfg: restored.tidyConfig() };
  assert.equal(run.cfg.autoGrasp, true);
  assert.equal(saved.get(prefix + 'auto-grasp'), '1');
  assert.equal(run.cfg.bgEnabled, true);
  assert.deepEqual(JSON.parse(JSON.stringify(run.cfg.bgSamples)), samples);
  assert.deepEqual(JSON.parse(saved.get(prefix + 'drop-rules')), [
    { labels: ['cup', 'bottle', '罐'], pose: 'drinks' }, { labels: ['cup', 'object'], pose: 'other' },
  ]);
  for (const label of ['Cup ', ' BOTTLE', '罐']) assert.equal(restored.tidyDropForTarget({ label }, run), 'drinks');
  for (const label of ['plate', 'object', 'obj', '']) assert.equal(restored.tidyDropForTarget({ label }, run), 'bin');
  list[1].stale = true;
  assert.equal(restored.tidyDropForTarget({ label: 'cup' }, run), 'bin');
  list[1].stale = false;
  const actions = [];
  Object.assign(restored, {
    tidyInspect: () => { if (actions.length) throw new Error('next cycle'); },
    tidyScan: () => ({ label: ' CUP ' }), tidyGraspBody: () => ({}), tidySettle: noop, tidyCheck: noop,
    tidyAction: (_, path, body) => { actions.push([path, body.name || body.command]); return { state: 'done' }; },
  });
  await assert.rejects(restored.tidyLoop(run), /next cycle/);
  assert.deepEqual(actions, [
    ['/api/v1/action/grasp', undefined], ['/api/v1/action/move_to_pose', 'drinks'], ['/api/v1/action/gripper', 'open'],
  ]);
});

test('learning covers both measured endpoints and stores all eligible regions across frames and 2° bins', async () => {
  const small = box(0.5, 0.5), wider = { ...small, x0: 0.43, x1: 0.57 };
  const table = { x0: 0.02, x1: 0.82, y0: 0.05, y1: 0.65 }; // 48% area, too wide to grasp
  const bad = [{ ...box(0.8, 0.5), aruco: {} }, { ...box(0.65, 0.5), score: 0.44 },
    { ...box(0.3, 0.5), x0: 0, x1: 1 }, { ...box(0.4, 0.1), y0: 0, y1: 1 },
    { ...box(0.75, 0.5), x1: 0.71 }, { x0: 0.15, x1: 0.90, y0: 0.25, y1: 0.95 }];
  const { ctx, state, frames, modes, toasts, commands } = mockRun((ctx) => {
    if (!ctx.DET.enabled) return;
    // Two sources deliver before the next 50 ms servo tick. The left blob only appears in the first.
    ctx.publishLiveDetections([small, box(0.12, 0.2), table, ...bad], 'det_ws');
    ctx.publishLiveDetections([wider, box(0.51, 0.51), box(0.9, 0.85)], 'telemetry_ws');
  }, { PS: { list: [{ name: 'shelf' }] }, armPresetAvailable: () => false, presetTarget: () => null });
  ctx.tidyFillPoses('', 'shelf');
  assert.equal(ctx.$('tidy-bg-learn').disabled, false);
  assert.equal(ctx.$('tidy-start').disabled, true);
  edit(ctx, 'zone-w', 20);
  edit(ctx, 'zone-h', 20);
  edit(ctx, 'max-area', 50);
  assert.equal(ctx.tidyConfig().autoGrasp && ctx.tidyConfig().widthFilter, true);
  await ctx.$('tidy-bg-learn').fire('click');
  assert.equal(state.status, 'tidy.bgDone');
  assert.equal(state.running, null);
  assert.deepEqual(modes, ['yolo']);
  const samples = JSON.parse(ctx.store(prefix + 'bg-samples'));
  assert.equal(ctx.store(prefix + 'bg-on'), '1');
  assert.equal(ctx.$('tidy-bg-on').checked, true);
  assert.equal(toasts.at(-1)[1], 'ok');
  assert.equal(state.vars.n, 24);
  assert.equal(samples.length, 24);
  assert.equal(ctx.$('tidy-bg-clear').disabled, false);
  for (const j4 of [10, 12, 14, 16, 18, 20]) {
    const bin = samples.filter((s) => s.j4 === j4).sort((a, b) => a.u - b.u);
    assert.equal(bin.length, 4);
    for (const [i, u] of [0.12, 0.42, 0.5, 0.9].entries()) near(bin[i].u, u);
    near(bin[1].v, 0.35);
    near(bin[1].w, 0.8);
    near(bin[1].h, 0.6);
    near(bin[2].w, 0.14);
    near(bin[2].h, 0.1);
  }
  assert.deepEqual(commands.map((c) => c.path), ['/api/v1/action/gripper', '/api/v1/action/move_to_pose', '/api/v1/motion/jog']);
  assert.equal(commands[1].body.name, 'shelf');
  assert.deepEqual([...commands[2].body.target_positions.slice(3, 6)], [20 / DEG, 0, 0]);
  for (const f of frames) {
    assert.equal(f.positions[4], 0);
    assert.equal(f.positions[5], 0);
    assert.ok(f.positions[3] >= 10 / DEG && f.positions[3] <= 20 / DEG);
  }
  const servo = frames.filter((f) => f.type === 'servo');
  const up = servo.findIndex((f) => Math.abs(f.positions[3] - 10 / DEG) <= 1e-6);
  assert.ok(up > 0 && up < servo.length - 1);
  near(servo.at(-1).positions[3], 20 / DEG);
  const cfg = ctx.tidyConfig();
  const suppressed = [];
  assert.equal(ctx.tidyTarget([small], true, cfg, 24, suppressed), null);
  assert.deepEqual(suppressed.map((b) => [...b]), [[small.x0, small.y0, small.x1, small.y1]]);
  assert.ok(ctx.tidyTarget([small], true, cfg, 24.01));
  assert.ok(ctx.tidyTarget([small], true, cfg, NaN));
  const real = { label: 'mug', x0: 0.38, y0: 0.40, x1: 0.62, y1: 0.60 };
  assert.equal(ctx.tidyTarget([small, real], true, cfg, 14).label, 'mug');
  toggle(ctx, 'bg-on', false);
  assert.ok(ctx.tidyTarget([small], true, ctx.tidyConfig(), 14));
});

test('learning completes at both sweep endpoints with 1.5° of steady-state J4 sag', async () => {
  const { ctx, state, frames } = mockRun((ctx, _, frames) => {
    if (!ctx.DET.enabled) return;
    const frame = frames.at(-1);
    if (frame?.type === 'servo') {
      ctx.S.obs.positions = frame.positions.slice();
      ctx.S.obs.positions[3] += 1.5 / DEG;
    }
    ctx.publishLiveDetections([box(0.5, 0.5)], 'det_ws');
  });
  await ctx.tidyLearnBg();
  assert.equal(state.status, 'tidy.bgDone');
  assert.equal(state.running, null);
  const pitches = frames.filter((f) => f.type === 'servo').map((f) => f.positions[3]);
  near(Math.min(...pitches), 10 / DEG);
  near(pitches.at(-1), 20 / DEG);
});

test('background matching requires both size ratios, centroid distance and a finite nearby pitch', () => {
  const ctx = panel(), s = { j4: 14, u: 0, v: 0, w: 1, h: 1 };
  const match = (w, h, point = [0.03, 0.04], pitch = 10) => ctx.tidyIsBackground(point, w, h, pitch, [s]);
  for (const [w, h] of [[0.6, 1.65], [1.65, 0.6]]) assert.equal(match(w, h), true);
  for (const [w, h] of [[0.599, 1], [1.651, 1], [1, 0.599], [1, 1.651]]) assert.equal(match(w, h), false);
  assert.equal(match(1, 1, [0.04, 0.04]), false);
  assert.equal(match(1, 1, [0, 0], 18), true);
  for (const angle of [18.01, 9.99, NaN, null]) assert.equal(match(1, 1, [0, 0], angle), false);
});

test('scanning draws amber dashed size, width and edge tags and clears them on empty frames and after lock', async () => {
  const large = { x0: 0.07, x1: 0.92, y0: 0.1, y1: 0.9 }; // 68% of the frame
  const wide = { x0: 0.3, x1: 0.7, y0: 0.25, y1: 0.75 }; // 50% minor span
  const entering = { x0: 0.45, x1: 0.55, y0: 0.05, y1: 0.61 };
  let drew = false;
  const { ctx, state } = mockRun((ctx, _, frames) => {
    if (!ctx.DET.enabled) return;
    if (frames.length === 1) {
      const strokes = [], labels = [];
      ctx.tidyDrawZone({
        save: noop, restore: noop, fillRect: noop,
        setLineDash(dash) { this.dash = [...dash]; },
        strokeRect(...coords) { strokes.push([this.strokeStyle, this.dash, coords.map(Math.round)]); },
        fillText(label) { labels.push(label); },
      }, { x: 10, y: 20, w: 100, h: 200 });
      assert.deepEqual(labels, ['扫描居中区', '超大', '超宽', '入镜中']);
      assert.deepEqual(strokes.slice(1), [
        ['rgba(245,185,90,.8)', [3, 4], [17, 40, 85, 160]],
        ['rgba(245,185,90,.8)', [3, 4], [40, 70, 40, 100]],
        ['rgba(245,185,90,.8)', [3, 4], [55, 30, 10, 112]],
      ]);
      drew = true;
    }
    if (frames.length === 2) assert.equal(state.sizeSkipped.length, 0);
    const detections = frames.length === 1 ? [] : [large, wide, entering];
    if (frames.length >= 2) detections.push(box(0.5, 0.5));
    ctx.publishLiveDetections(detections, 'det_ws');
  });
  ctx.store('lang', 'zh');
  vm.runInContext(i18n, ctx);
  ctx.tidyCheck = noop;
  state.running = { cfg: ctx.tidyConfig(), snap: { leaseGen: 2 } };
  const target = await ctx.tidyScan(state.running, inspect);
  assert.equal(target.label, 'cup');
  assert.ok(drew);
  assert.equal(state.running.scanning, false);
  assert.equal(state.sizeSkipped.length, 0);
});

test('the scan overlays suppressed background and locks a larger object at the same centroid', async () => {
  const small = box(0.5, 0.5), large = { label: 'bottle', x0: 0.4, x1: 0.6, y0: 0.4, y1: 0.6 };
  let drew = false;
  const { ctx, state } = mockRun((ctx, _, frames) => {
    if (!ctx.DET.enabled) return;
    const servo = frames.filter((f) => f.type === 'servo');
    if (servo.length === 2) {
      const strokes = [], labels = [], dashes = [];
      ctx.tidyDrawZone({ save: noop, restore: noop, fillRect: noop, fillText: (s) => labels.push(s),
        strokeRect: (...r) => strokes.push(r.map(Math.round)), setLineDash: (d) => dashes.push([...d]) },
      { x: 10, y: 20, w: 200, h: 100 });
      assert.deepEqual(labels, ['tidy.zone', 'BG']);
      assert.deepEqual(strokes.at(-1), [100, 65, 20, 10]);
      assert.deepEqual(dashes.at(-1), [3, 4]);
      drew = true;
    }
    ctx.publishLiveDetections(servo.length >= 3 ? [small, large] : [small], 'det_ws');
  });
  ctx.tidySetBackground([{ j4: 20, u: 0.5, v: 0.5, w: 0.1, h: 0.1 }], true);
  toggle(ctx, 'auto-grasp', false);
  await ctx.tidyStart();
  assert.equal(state.status, 'tidy.foundStopped');
  assert.equal(state.vars.label, 'bottle');
  assert.ok(drew);
  assert.equal(state.bgSuppressed.length, 0);
});

test('learning at a single pitch samples live frames for 1500 ms and rejects snapshot-only input', async () => {
  for (const live of [true, false]) {
    const { ctx, state, frames } = mockRun((ctx, now) => {
      if (live) ctx.publishLiveDetections([box(0.5, 0.5)], 'det_ws');
      else Object.assign(ctx.S, { detections: [box(0.5, 0.5)], detSource: 'snapshot', detLastReceivedAt: now });
    });
    edit(ctx, 'up-limit', 20);
    await ctx.tidyLearnBg();
    const servo = frames.filter((f) => f.type === 'servo');
    if (live) {
      assert.equal(state.status, 'tidy.bgDone');
      assert.equal(servo.at(-1).now - servo[0].now, 1500);
      assert.ok(servo.every((f) => f.positions[3] === 20 / DEG));
      assert.equal(JSON.parse(ctx.store(prefix + 'bg-samples')).length, 1);
    } else {
      assert.equal(state.vars.why, 'tidy.noFrames');
      assert.equal(servo.length, 0);
      assert.equal(ctx.store(prefix + 'bg-samples'), undefined);
    }
  }
});

test('interrupting learning discards partial samples and fences further motion', async () => {
  for (const reason of ['tidy-stop', 'tidy-bar-stop', 'E-stop', 'lease', 'intent', 'generation', 'hidden']) {
    let frameCount = 0;
    const { ctx, state, frames, timers } = mockRun((ctx, _, frames) => {
      if (!ctx.DET.enabled) return;
      ctx.publishLiveDetections([box(0.5, 0.5)], 'det_ws');
      if (!frames.some((f) => f.type === 'servo')) return;
      frameCount = frames.length;
      assert.equal(ctx.$('tidy-bar').hidden, false);
      if (reason === 'E-stop') {
        ctx.isStopped = () => true;
        ctx.holdCancels.forEach((fn) => fn());
      } else if (reason === 'lease') ctx.isControlSnapValid = () => false;
      else if (reason === 'intent') ctx.motionIntentSeq++;
      else if (reason === 'generation') ctx.S.obs.stop_generation++;
      else if (reason === 'hidden') ctx.document.hidden = true;
      else ctx.$(reason).fire('click');
    });
    const old = [{ j4: 2, u: 0.1, v: 0.3, w: 0.1, h: 0.1 }];
    ctx.tidySetBackground(old, false);
    await ctx.tidyLearnBg();
    assert.ok(frameCount > 0, reason);
    assert.equal(frames.length, frameCount, reason);
    assert.equal(state.running, null, reason);
    assert.equal(timers.size, 0);
    assert.equal(state.status, reason.startsWith('tidy-') ? 'tidy.stopped' : 'tidy.error', reason);
    assert.deepEqual(JSON.parse(ctx.store(prefix + 'bg-samples')), old);
    assert.equal(ctx.store(prefix + 'bg-on'), '0');
  }
});

test('stored settings tolerate malformed JSON and learning caps samples while still merging known regions', () => {
  for (const raw of ['{broken', '{}', '[null, 2, {}]']) {
    const ctx = panel({ store: () => raw });
    assert.equal(ctx.tidyConfig().bgSamples.length, 0);
    assert.equal(ctx.tidyConfig().dropRules.length, 0);
  }
  const { ctx, state, s } = mockRun();
  ctx.DET.enabled = true;
  const run = { cfg: ctx.tidyConfig(), samples: [] };
  state.running = run;
  for (let angle = -200; angle <= 200; angle += 2) {
    s.obs.positions[3] = angle / DEG;
    ctx.publishLiveDetections([box(0.5, 0.5)], 'det_ws');
  }
  assert.equal(run.samples.length, 200);
  s.obs.positions[3] = -200 / DEG;
  ctx.publishLiveDetections([{ ...box(0.5, 0.5), x0: 0.42, x1: 0.58 }], 'det_ws');
  near(run.samples[0].w, 0.16);
});

test('learning validates the selected observe pose and ordered pitch limits before moving', async () => {
  for (const cause of ['reversed', 'missing', 'stale on refresh']) {
    let loads = 0;
    const list = cause === 'missing' ? [] : [{ name: 'shelf' }];
    const { ctx, state, commands } = mockRun(noop, {
      PS: { list }, posesLoad() { loads++; list[0].stale = true; return true; },
    });
    ctx.tidyFillPoses('', 'shelf');
    if (cause === 'reversed') edit(ctx, 'up-limit', 30);
    assert.equal(ctx.$('tidy-bg-learn').disabled, cause !== 'stale on refresh');
    await ctx.tidyLearnBg();
    assert.equal(ctx.$('tidy-bg-learn').disabled, true);
    assert.equal(loads, cause === 'stale on refresh' ? 1 : 0);
    assert.equal(state.status, 'tidy.error');
    assert.equal(commands.length, 0);
  }
});

test('background summary displays the saved region count and pitch range in both languages', () => {
  const samples = [{ j4: 82, u: 0.5, v: 0.5, w: 0.1, h: 0.1 }, { j4: 44, u: 0.3, v: 0.6, w: 0.1, h: 0.1 }];
  for (const [lang, summary, empty] of [['zh', '已学习 2 处背景区域（44°–82°）', '未学习空桌背景'],
    ['en', 'Learned 2 background regions (44°–82°)', 'No table background learned']]) {
    const ctx = panel({ store: (k) => k === 'lang' ? lang : k === prefix + 'bg-samples' ? JSON.stringify(samples) : null });
    vm.runInContext(i18n, ctx);
    ctx.tidyRender();
    assert.equal(ctx.$('tidy-bg-info').textContent, summary);
    ctx.$('tidy-bg-clear').fire('click');
    assert.equal(ctx.$('tidy-bg-info').textContent, empty);
  }
});
