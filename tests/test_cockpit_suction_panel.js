// Run with node; unit-checks the cockpit's renderSuctionPanel() against disabled_in_release,
// unattached, ready, and stock-jaw states.
'use strict';
const vm = require('node:vm');
const assert = require('node:assert/strict');

const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();

function fnSource(name) {
  const plain = html.indexOf('function ' + name + '(');
  assert.notEqual(plain, -1, 'missing function ' + name);
  return html.slice(plain, html.indexOf('\n}', plain) + 2);
}

function makeEl(id, cls = '') {
  const classes = new Set(cls ? cls.split(/\s+/) : []);
  return {
    id,
    hidden: false,
    disabled: false,
    textContent: '',
    dataset: {},
    get className() { return Array.from(classes).join(' '); },
    set className(v) {
      classes.clear();
      for (const c of String(v || '').split(/\s+/)) if (c) classes.add(c);
    },
    classList: {
      contains: (c) => classes.has(c),
      toggle: (c, force) => {
        const on = force === undefined ? !classes.has(c) : !!force;
        if (on) classes.add(c); else classes.delete(c);
        return on;
      },
    },
  };
}

const IDS = [
  's-suction-panel', 'ex-suction-panel',
  's-suction-link', 'ex-suction-link',
  's-suction-z1', 's-suction-z2', 'ex-suction-z1', 'ex-suction-z2',
  's-suction-ret', 'ex-suction-ret',
  'btn-suction-all', 'btn-suction-z1', 'btn-suction-z2', 'btn-suction-stop', 'btn-suction-vent', 'btn-suction-takeover',
  'ex-btn-suction-all', 'ex-btn-suction-z1', 'ex-btn-suction-z2', 'ex-btn-suction-stop', 'ex-btn-suction-vent', 'ex-btn-suction-takeover',
  's-grip-cluster', 's-grip-top', 'ex-grip-slider', 'grip-col',
];

const els = {};
for (const id of IDS) els[id] = makeEl(id);

const context = vm.createContext({ console });
vm.runInContext(`
  let LANG = 'zh';
  const els = globalThis._els;
  const $ = (id) => els[id] || null;
  const setText = (el, txt) => { if (el) el.textContent = String(txt); };
  const isStopped = () => !!(S.obs && S.obs.e_stop);
  const leaseOther = () => null;
  let S = { obs: {}, activeTool: null, caps: {} };
  ${fnSource('renderSuctionPanel')}
`, Object.assign(context, { _els: els }));

const run = (code) => vm.runInContext(code, context);

// 1. Active suction tool with tool_io disabled_in_release (1.6.7 state):
//    panel is shown, jaw controls hidden, badge clearly reports unavailable (disabled_in_release),
//    and all suction action buttons remain disabled even when live & in control.
run(`
  LANG = 'zh';
  S.activeTool = { id: 'electronic-sucker', kind: 'suction' };
  S.obs = { e_stop: false };
  S.caps = { tool_io: false, tool_io_reason: 'disabled_in_release' };
  renderSuctionPanel(true, true);
`);
assert.equal(els['s-suction-panel'].hidden, false, 'Simple suction panel visible');
assert.equal(els['ex-suction-panel'].hidden, false, 'Expert suction panel visible');
for (const gid of ['s-grip-cluster', 's-grip-top', 'ex-grip-slider', 'grip-col']) {
  assert.equal(els[gid].hidden, true, `${gid} hidden for suction tool`);
}
for (const pfx of ['s', 'ex']) {
  const badge = els[pfx + '-suction-link'];
  assert.match(badge.textContent, /disabled_in_release/, `${pfx} badge must surface disabled_in_release: ${badge.textContent}`);
  assert.match(badge.textContent, /不可用|Unavailable/i, `${pfx} badge must state unavailable: ${badge.textContent}`);
  assert.match(badge.className, /\bbad\b/, `${pfx} badge must carry bad severity class: ${badge.className}`);
  assert.equal(badge.dataset.reason, 'disabled_in_release', `${pfx} badge dataset.reason`);
  const bp = pfx === 's' ? 'btn-suction-' : 'ex-btn-suction-';
  for (const k of ['all', 'z1', 'z2', 'stop', 'vent']) {
    assert.equal(els[bp + k].disabled, true, `${bp + k} must be disabled when tool_io is disabled_in_release`);
  }
  assert.equal(els[bp + 'takeover'].hidden, true, `${bp}takeover must stay hidden`);
}

// English wording check for disabled_in_release as well.
run(`LANG = 'en'; renderSuctionPanel(true, true);`);
assert.match(els['s-suction-link'].textContent, /Unavailable/i);
assert.match(els['s-suction-link'].textContent, /disabled_in_release/);

// 2. Active suction tool unattached WITHOUT disabled_in_release reason falls back to '未接入'.
run(`
  LANG = 'zh';
  S.caps = { tool_io: false };
  S.obs = { e_stop: false };
  renderSuctionPanel(true, true);
`);
assert.equal(els['s-suction-link'].textContent, '未接入');
assert.equal(els['s-suction-link'].dataset.reason, '');
assert.equal(els['btn-suction-all'].disabled, true);

// 3. Connected & ready suction adapter enables controls.
run(`
  S.caps = { tool_io: true };
  S.obs = { e_stop: false, tool_io: { link: 'ready', actuating_mask: 0, venting_mask: 0, vacuum: false } };
  renderSuctionPanel(true, true);
`);
assert.equal(els['s-suction-link'].textContent, '已连接');
assert.match(els['s-suction-link'].className, /\bok\b/);
assert.equal(els['btn-suction-all'].disabled, false);
assert.equal(els['btn-suction-vent'].disabled, false);

// 4. Stock jaw gripper hides suction panels.
run(`
  S.activeTool = { id: 'stock', kind: 'gripper' };
  S.caps = { tool_io: false };
  S.obs = { e_stop: false };
  renderSuctionPanel(true, true);
`);
assert.equal(els['s-suction-panel'].hidden, true);
assert.equal(els['ex-suction-panel'].hidden, true);

console.log('PASS: cockpit renderSuctionPanel handles disabled_in_release, unattached, ready, and stock-jaw states');
