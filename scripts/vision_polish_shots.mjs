#!/usr/bin/env node
// Headless check of the grasp setup drawer and the single-shot detection overlay (no armd needed).
//   PLAYWRIGHT=/path/to/playwright/index.mjs CHROME=/path/to/chrome OUT=/dir node scripts/vision_polish_shots.mjs
// Serves src/api/index.html with a mocked 7-DOF schema, a grasp setup as a calibrated B601-DM reports it
// (camera_tilt_deg -36.995338439941406, grip_pixel_norm [0.5, 0.5]) and a perception API 2 rebot-vision
// mock whose global mode is "yolo"; replaces the control WebSocket with an in-page mock that
// acknowledges commands. For simple / expert x zh / en x 1280x800 / 375x812 it checks:
//   - grasp setup drawer: the tilt field shows 1 decimal; Save without an edit sends no camera_tilt_deg
//   - camera_down true: the grip point reads "not used: camera-down acquisition", the pick button is
//     hidden and no grip ring is drawn; camera_down false: the value, the pick button and the ring
//   - vision mode selector: with the provider's global mode "yolo" and this page's overlay off, the
//     selector reads "Show: Off" (it is this page's overlay, not the device mode)
//   - Detect once with the overlay off: the boxes stay for SNAP_HOLD_MS (4 s) through the detection state
//     poll (refreshDetState, which used to clear them), then go; they go at once when an arm joint moves
//     more than SNAP_MOVE_RAD (not for jitter below it or gripper motion) or the user taps the video
//   - toolbar: at 360, 375, 390, 414 and 430 px, simple and expert, zh and en, with the recognition popover open: every
//     toolbar button, including the four toggles of the vision selector (Off / YOLO / ArUco / Depth (est.)), is the
//     element at its centre and inside the viewport and the popover; again with YOLO, ArUco and Depth all on (the
//     depth panel open)
// Writes PNGs (default .cache/vision-polish-shots/).
import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { readCockpitHtmlBuffer } from './source_paths.mjs';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const { chromium } = await import(process.env.PLAYWRIGHT || 'playwright');
const out = process.env.OUT || path.join(root, '.cache/vision-polish-shots');
fs.mkdirSync(out, { recursive: true });
const html = readCockpitHtmlBuffer();
const LIMITS = [[-3.14159, 3.14159, 2], [-2.0944, 2.0944, 2], [-2.61799, 2.61799, 2], [-3.14159, 3.14159, 3], [-2.0944, 2.0944, 3], [-6.28318, 6.28318, 4], [-5, 5, 3]]
  .map(([a, b, v]) => ({ min_position: a, max_position: b, max_velocity: v }));
const TILT = -36.995338439941406;
const SETUP = { table_z_m: 0.012, approach_height_m: 0.15, grasp_height_m: 0.015, lift_height_m: 0.12, grip_pixel_norm: [0.5, 0.5], camera_tilt_deg: TILT,
  ibvs_forward_offset_m: 0.005, ibvs_lateral_offset_m: 0, ibvs_roll_offset_m: 0.010, ibvs_roll_offset_dir: 'ccw_inner',
  image_size_px: [640, 360], fx_px: 600, fy_px: 600, centre_tol_px: 10, acquire_camera_down: 'auto' };
const V = { mode: 'yolo', subs: new Map(), trig: 0 };
const json = (res, o, code = 200) => { res.writeHead(code, { 'content-type': 'application/json' }); res.end(JSON.stringify(o)); };
// a small RDM1 depth map (48x28, 300..600 mm left to right) for the Depth toggle
function depthMap() {
  const W = 48, H = 28;
  let js = JSON.stringify({ format: 'u16le_mm', width: W, height: H, units: 'mm', invalid: 0, frame_id: 7, ts_ms: Date.now(), mapping: { image_w: 640, image_h: 360, fit: 'stretch', x0: 0, y0: 0, x1: 640, y1: 360 } });
  while ((8 + Buffer.byteLength(js)) % 8) js += ' ';
  const jb = Buffer.from(js), buf = Buffer.alloc(8 + jb.length + W * H * 2);
  buf.write('RDM1', 0, 'latin1'); buf.writeUInt32LE(jb.length, 4); jb.copy(buf, 8);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) buf.writeUInt16LE(Math.round(300 + 300 * x / (W - 1)), 8 + jb.length + 2 * (y * W + x));
  return buf;
}
const srv = http.createServer((req, res) => {
  const u = req.url.split('?')[0];
  if (u === '/' || u === '/index.html') { res.writeHead(200, { 'content-type': 'text/html; charset=utf-8' }); res.end(html); return; }
  if (u === '/api/v1/observation/schema') return json(res, { dof: 7, limits: LIMITS });
  let b = '';
  req.on('data', (c) => { b += c; });
  req.on('end', () => {
    const j = b ? JSON.parse(b) : null;
    if (u === '/api/v1/detection/inference') return json(res, { enabled: false, fps: 1, active_fps: 5, idle_fps: 1, mode: V.mode });
    if (u === '/api/v1/vision/mode') return json(res, { api_version: 2, mode: V.mode, modes: ['off', 'yolo', 'aruco', 'both'], enabled: false, fps: 1, active_fps: 5, idle_fps: 1,
      trigger: true, available: { yolo: true, aruco: true, depth: true }, depth_model: { name: 'zipdepth', path: '/userdata/local/models/zipdepth.cvimodel', metric: true },
      per_request_pipelines: true, subscriptions: true });
    if (u === '/api/v1/vision/depth') { res.writeHead(200, { 'content-type': 'application/octet-stream' }); res.end(depthMap()); return; }
    if (u === '/api/v1/vision/subscribe' && req.method === 'POST') { V.subs.set('s1', j.pipelines); return json(res, { api_version: 2, id: 's1', client: j.client, pipelines: j.pipelines, fps: 5, ttl_ms: j.ttl_ms }); }
    if (u.startsWith('/api/v1/vision/subscribe/')) { if (req.method === 'DELETE') V.subs.delete('s1'); return json(res, { api_version: 2, id: 's1' }); }
    if (u === '/api/v1/detection/trigger') {
      V.trig++;
      return json(res, { api_version: 2, success: true, frame_id: 100 + V.trig, width: 640, height: 360, pipelines: { yolo: { ran: true }, aruco: { ran: false } },
        detections: [{ class_id: 41, format: 'xywh_center', class_name: 'cup', confidence: 0.91, x: 250 / 640, y: 200 / 360, w: 100 / 640, h: 120 / 360 }], markers: [] });
    }
    res.writeHead(404); res.end();
  });
}).listen(0, '127.0.0.1');
await new Promise((r) => srv.once('listening', r));
const base = `http://127.0.0.1:${srv.address().port}/`;
const browser = await chromium.launch({ headless: true, executablePath: process.env.CHROME || undefined });

// In-page mock: arm observation (window.__q), a fake video frame, the grasp setup endpoint and a
// command-acknowledging socket.
const feed = ([setup, camDown]) => {
  window.__sent = [];
  window.__setup = setup;
  window.__camDown = camDown;
  window.__q = [0, -1.167, -1.565, 1.435, 0, Math.PI / 2, -5.6];
  window.connectWS = () => {};
  if (S.ws && S.ws.close) { const old = S.ws; old.onclose = null; old.onerror = null; old.onmessage = null; try { old.close(); } catch (_) {} }
  const fake = {
    readyState: 1, close() {},
    send(m) {
      const o = JSON.parse(m);
      window.__sent.push(o);
      if (o.type !== 'command') return;
      setTimeout(() => {
        const p = pendingCommands.get(o.request_id);
        if (!p) return;
        clearTimeout(p.timer); pendingCommands.delete(o.request_id);
        const ack = { type: 'command_ack', request_id: o.request_id, status: 'accepted', epoch_id: 1 };
        if (o.path === '/api/v1/grasp/setup') { window.__setup = { ...window.__setup, ...o.body }; ack.setup = window.__setup; ack.persisted = true; }
        p.resolve(ack);
      }, 15);
    },
  };
  const realFetch = window.fetch.bind(window);
  window.fetch = (u, o) => (String(u).startsWith('/api/v1/grasp/setup')
    ? Promise.resolve(new Response(JSON.stringify({ supported: true, setup: window.__setup, path: '/userdata/rebot-teleop/grasp_setup.json', revision: 1,
      ...(window.__camDown === undefined ? {} : { camera_down: window.__camDown }) }), { status: 200, headers: { 'content-type': 'application/json' } }))
    : realFetch(u, o));
  const poster = document.createElement('canvas');
  poster.width = 640; poster.height = 360;
  const g = poster.getContext('2d');
  const grad = g.createLinearGradient(0, 0, 0, 360); grad.addColorStop(0, '#b9a38a'); grad.addColorStop(1, '#8f7a63');
  g.fillStyle = grad; g.fillRect(0, 0, 640, 360);
  g.fillStyle = '#e8eef4'; g.beginPath(); g.ellipse(250, 200, 48, 58, 0, 0, Math.PI * 2); g.fill();
  const v = document.getElementById('video-stream');
  v.poster = poster.toDataURL();
  Object.defineProperty(v, 'videoWidth', { get: () => 640 });
  Object.defineProperty(v, 'videoHeight', { get: () => 360 });
  setInterval(() => {
    if (S.ws !== fake) S.ws = fake;
    const q = window.__q;
    const o = { positions: q.slice(), commanded_positions: q.slice(), velocities: [0, 0, 0, 0, 0, 0, 0], safety_state: 'Armed', enable_state: 'Enabled', is_torqued: true,
      feedback_age_ms: [5, 5, 5, 5, 5, 5, 5], epoch_id: 1, timestamp: performance.now() / 1000, action: null, previous_action: null };
    S.obs = o; S.obsAt = Date.now(); S.state = 'Armed'; S.epoch = 1; S.leaseGeneration = 1;
    renderActionChip(o); graspOnObs(o); detHoldOnObs(o); // as the observation handler does
    const vh = document.getElementById('vhint'); if (vh) vh.classList.add('hide');
  }, 30);
  // records every grip-ring draw (graspDraw strokes a 9 px arc at the grip pixel)
  window.__rings = 0;
  const arc = CanvasRenderingContext2D.prototype.arc;
  CanvasRenderingContext2D.prototype.arc = function (x, y, r, ...rest) { if (r === 9) window.__rings++; return arc.call(this, x, y, r, ...rest); };
};

const shots = [];
let bad = 0, checks = 0;
const check = (name, ok, d = '') => { checks++; if (!ok) { bad++; console.log(`  FAIL ${name} ${d}`); } };
const T = {
  zh: { cd: '未使用：相机朝下对准', gset: '抓取设置', show: '显示', off: '关', aria: '本页画面显示' },
  en: { cd: 'Not used: camera-down acquisition', gset: 'Grasp setup', show: 'Show', off: 'Off', aria: 'Shown on this page' },
};
const noHScroll = (page) => page.evaluate(() => ({ sw: document.scrollingElement.scrollWidth, iw: window.innerWidth }));
const sent = (page, p) => page.evaluate((p) => window.__sent.filter((m) => m.type === 'command' && m.path === p), p);
const openVis = (page) => page.evaluate(() => {
  const b = document.getElementById('btn-vis');
  if (!document.body.classList.contains('vis-open') && b && !b.hidden && getComputedStyle(b).display !== 'none') b.click();
});
const closeVis = (page) => page.evaluate(() => { if (document.body.classList.contains('vis-open')) document.getElementById('btn-vis').click(); });
const drawer = (page) => page.evaluate(() => {
  const vis = (id) => { const el = document.getElementById(id); const r = el.getBoundingClientRect(); return !el.closest('[hidden]') && r.width > 0 && r.height > 0; };
  const d = document.querySelector('#gset .calib-drawer');
  return { open: !document.getElementById('gset').hidden, grip: document.getElementById('gset-grip').textContent, pick: vis('gset-grip-pick'),
    hint: document.getElementById('gset-grip-hint').textContent, tilt: document.getElementById('gset-tilt').value, dOverflow: d.scrollWidth > d.clientWidth + 1 };
});
// overlay state: detections, hold, and painted pixels of the overlay canvas
const overlay = (page) => page.evaluate(() => {
  const c = ov.cv, d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data;
  let px = 0;
  for (let i = 3; i < d.length; i += 4) if (d[i] > 0) px++;
  return { n: S.detections.length, held: detHeld(), px, src: S.detSource };
});
const shoot = async (page) => {
  await openVis(page); await page.click('#btn-trigger'); await page.waitForTimeout(250); await closeVis(page); await page.waitForTimeout(100);
};
const rings = async (page) => { await page.evaluate(() => { window.__rings = 0; }); await page.waitForTimeout(300); return page.evaluate(() => window.__rings); };

// every toolbar button (view switch, recognition chip, Detect, vision selector, single shot, grasp setup)
// is the element at its own centre, i.e. nothing covers it; with the recognition popover open (simple mode, expert on a phone)
const toolbarHits = (page) => page.evaluate(() => {
  const els = [...document.querySelectorAll('#view-switch button, #btn-vis, #det-ctl button')].filter((e) => {
    const r = e.getBoundingClientRect(), cs = getComputedStyle(e);
    return !e.closest('[hidden]') && r.width > 0 && r.height > 0 && cs.display !== 'none' && cs.visibility !== 'hidden';
  });
  const pop = document.getElementById('det-ctl').getBoundingClientRect();
  return els.map((e) => {
    const r = e.getBoundingClientRect(), h = document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2);
    const inPop = !document.getElementById('det-ctl').contains(e) || (r.left >= pop.left - 0.5 && r.right <= pop.right + 0.5 && r.top >= pop.top - 0.5 && r.bottom <= pop.bottom + 0.5);
    return { id: e.id || 'vm-' + e.dataset.vm, ok: (h === e || e.contains(h)) && r.left >= 0 && r.right <= innerWidth + 0.5 && inPop && !e.disabled,
      hit: h ? (h.id || h.className || h.tagName) : null, x: [Math.round(r.left), Math.round(r.right)], inPop };
  });
});
const WANT = { simple: ['vs-video', 'vs-3d', 'btn-vis', 'btn-det', 'vm-off', 'vm-yolo', 'vm-aruco', 'vm-depth', 'btn-trigger', 'btn-gset'],
  expert: ['vs-video', 'vs-3d', 'btn-vis', 'btn-det', 'vm-off', 'vm-yolo', 'vm-aruco', 'vm-depth', 'btn-trigger', 'btn-gset'] };
for (const ui of ['simple', 'expert']) for (const lang of ['zh', 'en']) for (const w of [360, 375, 390, 414, 430]) {
  const tag = `toolbar_${ui}_${lang}_${w}`;
  const ctx = await browser.newContext({ viewport: { width: w, height: 812 }, deviceScaleFactor: 1 });
  await ctx.addInitScript(([l]) => { try { localStorage.clear(); localStorage.setItem('lang', l); } catch (_) {} }, [lang]);
  const page = await ctx.newPage();
  await page.goto(base + (ui === 'expert' ? '?ui=expert' : ''), { waitUntil: 'domcontentloaded' });
  await page.evaluate(feed, [SETUP, true]);
  await page.waitForTimeout(800);
  await openVis(page); await page.waitForTimeout(150);
  const sc0 = await noHScroll(page);
  const hits = await toolbarHits(page);
  const ids = hits.map((x) => x.id);
  check(`${tag} toolbar buttons present`, WANT[ui].every((id) => ids.includes(id)), JSON.stringify(ids));
  check(`${tag} toolbar buttons uncovered, inside the viewport and the popover, enabled`, hits.every((x) => x.ok), JSON.stringify(hits.filter((x) => !x.ok)));
  check(`${tag} no h-scroll`, sc0.sw <= sc0.iw, JSON.stringify(sc0));
  const file = path.join(out, `${tag}.png`); await page.screenshot({ path: file, clip: { x: 0, y: 0, width: w, height: 360 } }); shots.push(file);
  console.log(`${tag}  ${hits.length} buttons, covered: ${JSON.stringify(hits.filter((x) => !x.ok))}`);
  // YOLO, ArUco and Depth all on (longest state; the depth panel opens over the video): still reachable
  for (const m of ['yolo', 'aruco', 'depth']) { await openVis(page); await page.click(`#vmode button[data-vm="${m}"]`); await page.waitForTimeout(250); }
  await openVis(page); await page.waitForTimeout(300);
  const st = await page.evaluate(() => ({ pressed: [...document.querySelectorAll('#vmode button[aria-pressed="true"]')].map((b) => b.dataset.vm), panel: !document.getElementById('depth-panel').hidden }));
  const hits2 = await toolbarHits(page);
  check(`${tag} all three on`, st.pressed.join() === 'yolo,aruco,depth' && st.panel, JSON.stringify(st));
  check(`${tag} toolbar buttons uncovered with all three on`, WANT[ui].every((id) => hits2.some((x) => x.id === id)) && hits2.every((x) => x.ok), JSON.stringify(hits2.filter((x) => !x.ok)));
  const file2 = path.join(out, `${tag}_all_on.png`); await page.screenshot({ path: file2, clip: { x: 0, y: 0, width: w, height: 480 } }); shots.push(file2);
  await ctx.close();
}

const combos = [];
for (const ui of ['simple', 'expert']) for (const lang of ['zh', 'en']) for (const vp of ['1280x800', '375x812']) combos.push([ui, lang, vp]);
for (const [ui, lang, vp] of combos) {
  const tag = `${ui}_${lang}_${vp}`;
  const L = T[lang];
  const [w, h] = vp.split('x').map(Number);
  const ctx = await browser.newContext({ viewport: { width: w, height: h }, deviceScaleFactor: 1 });
  await ctx.addInitScript(([l]) => { try { localStorage.clear(); localStorage.setItem('lang', l); } catch (_) {} }, [lang]);
  const page = await ctx.newPage();
  const errs = [];
  page.on('pageerror', (e) => errs.push(e.message));
  V.subs.clear(); V.trig = 0;
  await page.goto(base + (ui === 'expert' ? '?ui=expert' : ''), { waitUntil: 'domcontentloaded' });
  await page.evaluate(feed, [SETUP, true]);
  await page.waitForTimeout(700);

  // 3. vision mode selector: global mode yolo, overlay off -> "Show" + Off
  await openVis(page);
  const vm = await page.evaluate(() => {
    const w = document.getElementById('vmode'), k = document.getElementById('vm-k'), r = k.getBoundingClientRect();
    return { prefix: !k.hidden && r.width > 0 ? k.textContent : null, aria: w.getAttribute('aria-label'), on: [...w.querySelectorAll('button.on')].map((b) => b.textContent), mode: VM.mode };
  });
  check(`${tag} selector reads as this page's overlay`, vm.mode === 'yolo' && vm.prefix === L.show && vm.aria === L.aria && vm.on.join() === L.off, JSON.stringify(vm));
  await closeVis(page);

  // 1 + 2. grasp setup drawer, camera-down acquisition (calibrated 38 deg mount)
  await page.evaluate(() => graspLoadSetup(true));
  await openVis(page); await page.click('#btn-gset'); await page.waitForTimeout(300);
  let d = await drawer(page);
  let sc = await noHScroll(page);
  check(`${tag} tilt 1 decimal`, d.tilt === '-37.0', JSON.stringify(d));
  check(`${tag} grip unused (camera-down)`, d.open && d.grip === L.cd && !d.pick && d.hint === (lang === 'zh' ? '当前安装用相机朝下对准：抓取时相机先垂直朝下，把物体对准画面中心，再转为夹爪朝下。不使用这个点。'
    : 'This mount uses camera-down acquisition: a grasp first points the camera straight down and centres the object in the image, then turns the gripper down. This point is not used.') && !d.dOverflow, JSON.stringify(d));
  check(`${tag} no grip ring (camera-down)`, await rings(page) === 0);
  check(`${tag} no h-scroll (gset)`, sc.sw <= sc.iw, JSON.stringify(sc));
  let file = path.join(out, `gset_cameradown_${tag}.png`); await page.screenshot({ path: file }); shots.push(file);
  console.log(`${tag}  gset tilt=${d.tilt} grip="${d.grip}" pick=${d.pick} overflow=${d.dOverflow} scroll=${sc.sw}<=${sc.iw}`);
  await page.fill('#gset-approach', '160');
  await page.click('#gset-save'); await page.waitForTimeout(200);
  const w1 = (await sent(page, '/api/v1/grasp/setup')).at(-1);
  check(`${tag} save keeps stored tilt`, w1 && !('camera_tilt_deg' in w1.body) && await page.evaluate(() => window.__setup.camera_tilt_deg) === -36.995338439941406
    && await page.evaluate(() => document.getElementById('gset-tilt').value) === '-37.0', JSON.stringify(w1 && w1.body));

  // camera_down false (look-down acquisition): the value, the pick button and the ring are back
  await page.evaluate(() => { window.__camDown = false; });
  await page.click('#gset-reload'); await page.waitForTimeout(300);
  d = await drawer(page);
  check(`${tag} grip used (look-down)`, d.grip === '50% , 50%' && d.pick && !d.dOverflow, JSON.stringify(d));
  check(`${tag} grip ring (look-down)`, await rings(page) > 0);
  if (lang === 'en' || vp === '375x812') { file = path.join(out, `gset_lookdown_${tag}.png`); await page.screenshot({ path: file }); shots.push(file); }
  await page.click('#gset-close'); await page.waitForTimeout(100);
  await page.evaluate(() => { window.__camDown = true; graspLoadSetup(true); });
  await page.waitForTimeout(150);

  // 4. Detect once: held, survives the detection state poll, gone after 4 s
  await shoot(page);
  let o = await overlay(page);
  check(`${tag} single shot shown`, V.trig === 1 && o.n === 1 && o.held && o.px > 200 && o.src === 'snapshot', JSON.stringify(o));
  file = path.join(out, `detect_once_${tag}.png`); await page.screenshot({ path: file }); shots.push(file);
  console.log(`${tag}  detect once n=${o.n} held=${o.held} px=${o.px}`);
  await page.evaluate(() => refreshDetState()); await page.waitForTimeout(1500);
  o = await overlay(page);
  check(`${tag} kept through the state poll (1.8 s)`, o.n === 1 && o.held && o.px > 200, JSON.stringify(o));
  await page.evaluate(() => { window.__q[0] += 0.003; window.__q[6] += 0.5; }); await page.waitForTimeout(200);
  o = await overlay(page);
  check(`${tag} kept through jitter and gripper motion`, o.n === 1 && o.held && o.px > 200, JSON.stringify(o));
  await page.waitForTimeout(2600);
  o = await overlay(page);
  check(`${tag} gone after 4 s`, !o.held && o.px === 0, JSON.stringify(o));

  // arm motion drops it
  await shoot(page);
  await page.evaluate(() => { window.__q[1] += 0.02; }); await page.waitForTimeout(200);
  o = await overlay(page);
  check(`${tag} cleared by arm motion`, o.n === 0 && !o.held && o.px === 0, JSON.stringify(o));

  // a tap on the video dismisses it
  await shoot(page);
  // a point of the video that no control covers (on a phone the HUD takes much of the small video box)
  const tap = await page.evaluate(() => {
    const r = document.getElementById('video-box').getBoundingClientRect(), c = getVideoContentRect(r.width, r.height);
    for (let v = 0.95; v > 0.05; v -= 0.05) for (let u = 0.95; u > 0.05; u -= 0.05) {
      const x = r.left + c.x + u * c.w, y = r.top + c.y + v * c.h, h = document.elementFromPoint(x, y);
      if (h && ['video-overlay', 'video-stream', 'video-box'].includes(h.id)) return [x, y];
    }
    return null;
  });
  check(`${tag} free video point`, !!tap);
  if (tap) await page.mouse.click(tap[0], tap[1]); await page.waitForTimeout(150);
  o = await overlay(page);
  check(`${tag} dismissed by a tap`, o.n === 0 && !o.held && o.px === 0, JSON.stringify(o));

  check(`${tag} page errors`, errs.length === 0, [...new Set(errs)].join(' | ').slice(0, 300));
  await ctx.close();
}
await browser.close();
srv.close();
console.log(bad ? `${bad} of ${checks} checks failed` : `${shots.length} screenshots, ${checks} checks passed`);
process.exit(bad ? 1 : 0);
