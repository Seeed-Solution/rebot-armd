/* Tidy Table orchestrates existing armd actions. Each run owns its lease snapshot and
   every continuation checks its run before sending the next motion. */
const TIDY_PARAMS = ['up-limit', 'down-limit', 'sweep-sec', 'move-speed', 'grip-torque', 'zone-w', 'zone-h', 'stable-frames', 'min-score', 'max-area', 'max-fails'];
const TIDY_PARAM_PREFIX = 'rebot.tidy.v3.';
const TIDY_MAX_OMEGA = 0.8; // model J4 rad/s
const TIDY_BORDER = 0.02;
const TIDY_ENTER_BORDER = 0.05;
const TIDY_MAX_DRIFT = 0.04;
const TIDY_BG_CAP = 200;
const TIDY = { running: null, busy: false, pickedCount: 0, status: 'tidy.idle', vars: {}, liveTimer: null,
  dropRules: [], bgSamples: [], bgSuppressed: [], sizeSkipped: [], manualPosesLoad: null };

function tidyStoredList(key) {
  try {
    const data = JSON.parse(store(TIDY_PARAM_PREFIX + key));
    return Array.isArray(data) ? data : [];
  } catch (_) { return []; }
}

function tidyLabels(text) {
  return [...new Set(text.split(/[,，]/).map((label) => label.trim().toLowerCase()).filter(Boolean))];
}

function tidyLoadSettings() {
  $('tidy-auto-grasp').checked = store(TIDY_PARAM_PREFIX + 'auto-grasp') !== '0';
  $('tidy-width-filter').checked = store(TIDY_PARAM_PREFIX + 'width-filter') !== '0';
  $('grasp-auto-place').checked = $('tidy-auto-place').checked = store(TIDY_PARAM_PREFIX + 'auto-place') !== '0';
  $('tidy-return-observe').checked = store(TIDY_PARAM_PREFIX + 'return-observe') === '1';
  $('tidy-bg-on').checked = store(TIDY_PARAM_PREFIX + 'bg-on') === '1';
  TIDY.bgSamples = tidyStoredList('bg-samples').filter((s) => s && Number.isFinite(s.j4)
    && [s.u, s.v, s.w, s.h].every((v) => Number.isFinite(v) && v >= 0 && v <= 1)
    && s.w > 0 && s.h > 0).slice(0, TIDY_BG_CAP);
  TIDY.dropRules = tidyStoredList('drop-rules')
    .filter((r) => typeof r?.pose === 'string' && Array.isArray(r.labels))
    .map((r) => ({ pose: r.pose, labels: tidyLabels(r.labels.filter((l) => typeof l === 'string').join(',')) }))
    .filter((r) => r.labels.length);
}

function tidyModelJ4(positions) {
  if (!Number.isFinite(positions?.[3])) return null;
  const degrees = toModel6(positions)[3] * DEG;
  return Number.isFinite(degrees) ? degrees : null;
}

function tidyParamValue(input, raw) {
  if (raw == null || String(raw).trim() === '' || !Number.isFinite(Number(raw))) return Number(input.defaultValue);
  const min = Number(input.min), max = Number(input.max), step = Number(input.step);
  if (Number(raw) >= max) return max; // a profile torque limit can fall between steps
  const snapped = min + Math.round((Number(raw) - min) / step) * step;
  return clamp(Number(snapped.toFixed(6)), min, max);
}

// The arm schema can arrive after the drawer opens. Only replace fields when their
// bounds or defaults change so a live telemetry tick never interrupts normal typing.
function tidySyncLimits(inspectJ4) {
  const limits = modelLimits6();
  const lo = limits?.lo?.[3] * DEG, hi = limits?.hi?.[3] * DEG;
  const min = Number.isFinite(lo) ? Math.ceil(lo - 1e-9) : -180;
  const max = Number.isFinite(hi) ? Math.floor(hi + 1e-9) : 180;
  for (const [key, offset, fallback] of [['up-limit', -50, 32], ['down-limit', 5, 87]]) {
    const input = $('tidy-' + key);
    const def = clamp(inspectJ4 == null ? fallback : Math.round(inspectJ4 + offset), min, max);
    if (Number(input.min) === min && Number(input.max) === max && Number(input.defaultValue) === def) continue;
    input.min = String(min);
    input.max = String(max);
    input.defaultValue = String(def);
    input.value = tidyParamValue(input, store(TIDY_PARAM_PREFIX + key));
  }
}

function tidySyncTorque() {
  const input = $('tidy-grip-torque');
  const max = Number((ARM.jaw?.maxCloseTorqueNm ?? 1).toFixed(2));
  const min = Math.min(max, Math.max(0.15, Math.ceil((ARM.jaw?.holdingTorqueNm ?? 0.0667) * 20) / 20));
  if (Number(input.min) !== min || Number(input.max) !== max || Number(input.defaultValue) !== max) {
    input.min = String(min);
    input.max = input.defaultValue = String(max);
    input.value = tidyParamValue(input, store(TIDY_PARAM_PREFIX + 'grip-torque'));
  }
  setText($('tidy-torque-hint'), t('tidy.torqueHint', { max: max.toFixed(2) }));
}

function tidyLoadParams() {
  tidySyncLimits(tidyModelJ4(presetTarget('inspect')));
  tidySyncTorque();
  for (const key of TIDY_PARAMS) {
    const input = $('tidy-' + key);
    input.value = tidyParamValue(input, store(TIDY_PARAM_PREFIX + key));
  }
}

function tidySaveParam(key, raw) {
  const input = $('tidy-' + key);
  input.value = tidyParamValue(input, raw);
  store(TIDY_PARAM_PREFIX + key, raw === '' ? '' : input.value);
  tidyRender();
}

function tidyLimitsReversed() {
  const up = $('tidy-up-limit'), down = $('tidy-down-limit');
  return Number(up.value || up.defaultValue) > Number(down.value || down.defaultValue);
}

function tidyGripTorqueNm() {
  tidySyncTorque();
  const input = $('tidy-grip-torque');
  return tidyParamValue(input, input.value);
}

function tidyConfig() {
  const value = (key) => {
    const input = $('tidy-' + key);
    return tidyParamValue(input, input.value);
  };
  const w = value('zone-w'), h = value('zone-h');
  return {
    autoGrasp: $('tidy-auto-grasp').checked, dropRules: TIDY.dropRules,
    maxArea: value('max-area') / 100, widthFilter: $('tidy-width-filter').checked,
    bgEnabled: $('tidy-bg-on').checked, bgSamples: TIDY.bgSamples,
    upRad: value('up-limit') / DEG, downRad: value('down-limit') / DEG,
    sweepSec: value('sweep-sec'), moveSpeed: value('move-speed') / 100,
    gripTorqueNm: tidyGripTorqueNm(),
    zone: { left: (100 - w) / 200, right: (100 + w) / 200, top: (100 - h) / 200, bottom: (100 + h) / 200 },
    stableFrames: value('stable-frames'), minScore: value('min-score'), maxFails: value('max-fails'),
  };
}

function tidyContourCenter(points) {
  if (!points || points.length < 3) return null;
  let area2 = 0, x = 0, y = 0;
  let a = points[points.length - 1];
  for (const b of points) {
    const cross = a[0] * b[1] - b[0] * a[1];
    area2 += cross;
    x += (a[0] + b[0]) * cross;
    y += (a[1] + b[1]) * cross;
    a = b;
  }
  if (Math.abs(area2) < 1e-10) return null;
  const point = [x / (3 * area2), y / (3 * area2)];
  return point.every((v) => v >= 0 && v <= 1) ? point : null;
}

function tidyMinorSpanPx(det, imgW, imgH) {
  const boxSpan = Math.min((det.x1 - det.x0) * imgW, (det.y1 - det.y0) * imgH);
  if (!det.contour || det.contour.length < 3) return boxSpan;
  const pixels = det.contour.map(([u, v]) => [u * imgW, v * imgH]);
  pixels.sort((a, b) => a[0] - b[0] || a[1] - b[1]);

  // Build the convex hull so even stair-stepped diagonal masks have a diagonal caliper axis.
  function halfHull(points) {
    const half = [];
    for (const p of points) {
      while (half.length >= 2) {
        const a = half[half.length - 2], b = half[half.length - 1];
        if ((b[0] - a[0]) * (p[1] - a[1]) > (b[1] - a[1]) * (p[0] - a[0])) break;
        half.pop();
      }
      half.push(p);
    }
    half.pop(); // The other half supplies this endpoint.
    return half;
  }
  const lower = halfHull(pixels);
  const hull = lower.concat(halfHull(pixels.reverse()));
  if (hull.length < 3) return boxSpan;

  // At minimum width one jaw lies along a hull edge. The opposite jaw touches the farthest vertex.
  let span = Infinity, a = hull[hull.length - 1];
  for (const b of hull) {
    const dx = b[0] - a[0], dy = b[1] - a[1];
    let maxCross = 0;
    for (const [x, y] of hull) maxCross = Math.max(maxCross, dx * (y - a[1]) - dy * (x - a[0]));
    span = Math.min(span, maxCross / Math.hypot(dx, dy));
    a = b;
  }
  return span;
}

function tidyWidthFilter() {
  const setup = GR.setup;
  const [refW, refH] = setup?.image_size_px || [640, 360];
  const [imgW, imgH] = videoSrcRes() || [refW, refH];
  const focal = 0.5 * ((setup?.fx_px || 600) * imgW / refW + (setup?.fy_px || 600) * imgH / refH);
  const tcpZ = S.obs?.tcp?.xyz_m?.[2], tableZ = setup?.table_z_m;
  const depth = Number.isFinite(tcpZ) && Number.isFinite(tableZ) ? clamp(tcpZ - tableZ, 0.12, 0.55) : 0.30;
  const limit = (setup?.max_grasp_width_m > 0 ? setup.max_grasp_width_m : 0.075) * 1.15;
  return (d) => {
    const minorPx = tidyMinorSpanPx(d, imgW, imgH);
    return minorPx * depth / focal > limit || minorPx / Math.min(imgW, imgH) > 0.40;
  };
}

function* tidyCandidates(detections, minScore, opts = {}) {
  const maxArea = Number.isFinite(opts.maxArea) ? opts.maxArea : 0.65;
  const tooWide = opts.enforceWidth && tidyWidthFilter();
  for (const d of detections) {
    if (!d || d.aruco || d.score < minScore) continue;
    const box = [d.x0, d.y0, d.x1, d.y1];
    const w = d.x1 - d.x0, h = d.y1 - d.y0;
    const area = w * h;
    if (!box.every((v) => Number.isFinite(v) && v >= 0 && v <= 1) || w <= 0 || h <= 0 || area < 0.005) continue;
    const touchesLeft = d.x0 <= TIDY_BORDER, touchesRight = d.x1 >= 1 - TIDY_BORDER;
    const touchesTop = d.y0 <= TIDY_BORDER, touchesBottom = d.y1 >= 1 - TIDY_BORDER;
    if ((touchesLeft && touchesRight) || (touchesTop && touchesBottom) || w > 0.90 || h > 0.90) continue;
    if (area > maxArea) {
      opts.skippedOut?.push({ box, reason: 'size' });
      continue;
    }
    if (tooWide && tooWide(d)) {
      opts.skippedOut?.push({ box, reason: 'wide' });
      continue;
    }
    const point = tidyContourCenter(d.contour) || [(d.x0 + d.x1) / 2, (d.y0 + d.y1) / 2];
    yield { label: d.label, score: d.score, contour: d.contour, box, point, w, h };
  }
}

function tidyIsBackground(point, w, h, j4Deg, bgSamples) {
  if (!Number.isFinite(j4Deg) || !Array.isArray(bgSamples)) return false;
  return bgSamples.some((s) => {
    const rw = w / Math.max(s.w, 1e-4), rh = h / Math.max(s.h, 1e-4);
    return Math.abs(s.j4 - j4Deg) <= 4 && Math.hypot(point[0] - s.u, point[1] - s.v) <= 0.05
      && rw >= 0.6 && rw <= 1.65 && rh >= 0.6 && rh <= 1.65;
  });
}

function tidyEdgeEntering(box, [u, v], sweep = {}) {
  return (box[1] <= TIDY_ENTER_BORDER && v < 0.35 && sweep.canMoveUp !== false)
    || (box[3] >= 1 - TIDY_ENTER_BORDER && v > 0.65 && sweep.canMoveDown !== false)
    || (box[0] <= TIDY_BORDER && u < 0.20)
    || (box[2] >= 1 - TIDY_BORDER && u > 0.80);
}

function tidyTarget(detections, centerOnly = false, cfg = tidyConfig(), j4Deg, suppressedOut, skippedOut, sweep = {}) {
  let best = null, nearest = Infinity;
  const opts = { maxArea: cfg.maxArea, enforceWidth: !!(cfg.autoGrasp && cfg.widthFilter), skippedOut };
  for (const { label, score, contour, box, point, w, h } of tidyCandidates(detections, cfg.minScore, opts)) {
    if (cfg.bgEnabled && tidyIsBackground(point, w, h, j4Deg, cfg.bgSamples)) {
      if (suppressedOut) suppressedOut.push(box);
      continue;
    }
    const [u, v] = point;
    if (u < cfg.zone.left || u > cfg.zone.right) continue;
    const centered = v >= cfg.zone.top && v <= cfg.zone.bottom;
    if (centerOnly && !centered) continue;
    if (centerOnly && tidyEdgeEntering(box, point, sweep)) {
      skippedOut?.push({ box, reason: 'edge' });
      continue;
    }
    const distance = Math.hypot(u - 0.5, v - 0.5);
    if (distance < nearest) {
      nearest = distance;
      best = { label, score, contour, box, point };
    }
  }
  return best;
}

function tidyPointStable([u, v], prevPoint) {
  return prevPoint && Math.hypot(u - prevPoint[0], v - prevPoint[1]) <= TIDY_MAX_DRIFT;
}

function tidyTrackCenter(target, { streak, prevPoint, holdFrames }) {
  if (!target) return { streak: 0, prevPoint: null, holdFrames: 0 };
  return {
    streak: tidyPointStable(target.point, prevPoint) ? streak + 1 : 1,
    prevPoint: target.point,
    holdFrames: holdFrames + 1,
  };
}

function tidyDrawZone(g, rect) {
  const z = TIDY.running.cfg.zone, x = rect.x + z.left * rect.w, y = rect.y + z.top * rect.h;
  const w = (z.right - z.left) * rect.w, h = (z.bottom - z.top) * rect.h;
  g.save();
  g.fillStyle = 'rgba(140,192,32,.06)';
  g.fillRect(x, y, w, h);
  g.strokeStyle = 'rgba(223,245,175,.85)';
  g.lineWidth = 1.5;
  g.setLineDash([6, 5]);
  g.strokeRect(x, y, w, h);
  g.fillStyle = 'rgba(240,255,214,.9)';
  g.font = '12px sans-serif';
  g.fillText(t('tidy.zone'), x + 6, y + 15);
  if (TIDY.running.scanning) {
    g.setLineDash([3, 4]);
    g.lineWidth = 1;
    g.strokeStyle = g.fillStyle = 'rgba(190,195,200,.7)';
    const drawBox = ([left, top, right, bottom], label) => {
      const bx = rect.x + left * rect.w, by = rect.y + top * rect.h;
      g.strokeRect(bx, by, (right - left) * rect.w, (bottom - top) * rect.h);
      g.fillText(label, bx + 3, by + 12);
    };
    for (const box of TIDY.bgSuppressed) drawBox(box, 'BG');
    g.strokeStyle = g.fillStyle = 'rgba(245,185,90,.8)';
    for (const item of TIDY.sizeSkipped) drawBox(item.box, t('tidy.tag.' + item.reason));
  }
  g.restore();
}

const tidyPose = (name) => PS.list.find((p) => p.name === name);
const tidyPoseValid = (name) => {
  const p = tidyPose(name);
  return !!p && !p.stale;
};

function tidyDropForTarget(target, run) {
  const label = (target.label || '').trim().toLowerCase();
  const drop = run?.drop ?? $('tidy-drop-select').value;
  if (!label || label === 'object' || label === 'obj') return drop;
  const rule = (run?.cfg.dropRules ?? TIDY.dropRules).find((r) => r.labels.includes(label));
  return rule && tidyPoseValid(rule.pose) ? rule.pose : drop;
}

function tidyResolveManualDrop(label) {
  const name = tidyDropForTarget({ label });
  return tidyPoseValid(name) ? name : null;
}

function tidyManualPoses() {
  if (PS.list.length) { tidyFillPoses(); return; }
  if (!TIDY.manualPosesLoad) {
    TIDY.manualPosesLoad = posesLoad(true).then(() => tidyFillPoses()).finally(() => { TIDY.manualPosesLoad = null; });
  }
  return TIDY.manualPosesLoad;
}

function tidyRenderManualDrop() {
  const name = tidyResolveManualDrop(GR.sel?.label);
  const target = $('grasp-place-target');
  setText(target, name || t('grasp.placeUnset'));
  target.classList.toggle('bad', !name);
}

function tidyFillRules() {
  const rows = TIDY.dropRules.map((rule) => {
    const row = document.createElement('li'), text = document.createElement('span'), del = document.createElement('button');
    del.type = 'button';
    del.className = 'btn';
    del.textContent = t('tidy.ruleRemove');
    del.addEventListener('click', () => {
      if (TIDY.running || TIDY.busy) return;
      tidySaveRules(TIDY.dropRules.filter((r) => r !== rule));
    });
    row.append(text, del);
    return row;
  });
  $('tidy-rule-list').replaceChildren(...rows);
}

function tidySaveRules(rules) {
  TIDY.dropRules = rules;
  store(TIDY_PARAM_PREFIX + 'drop-rules', JSON.stringify(rules));
  tidyFillRules();
  tidyRender();
}

function tidySetBackground(samples, enabled) {
  TIDY.bgSamples = samples;
  $('tidy-bg-on').checked = enabled;
  // store() guards localStorage writes on browsers with restricted storage.
  store(TIDY_PARAM_PREFIX + 'bg-samples', JSON.stringify(samples));
  store(TIDY_PARAM_PREFIX + 'bg-on', enabled ? '1' : '0');
}

function tidyPoseInfo(kind, pose) {
  if (!pose) return t(kind === 'inspect' ? 'tidy.noInspect' : 'tidy.noDrop');
  const xyz = pose.tcp?.position?.map((v) => Math.round(v * 1000)).join(', ');
  if (kind === 'drop') {
    if (pose.stale) return t('pose.stale');
    if (xyz) return 'XYZ · ' + xyz + ' mm';
    return (pose.positions || []).map((v, i) => 'J' + (i + 1) + ' ' + (v * DEG).toFixed(1) + '°').join(' · ');
  }
  const pitch = tidyModelJ4(pose.positions);
  return [xyz && 'XYZ · ' + xyz + ' mm', pitch != null && 'J4 ' + pitch.toFixed(1) + '°',
    pose.stale && t('pose.stale')].filter(Boolean).join(' · ');
}

function tidyRender() {
  const run = TIDY.running, busy = !!run || TIDY.busy;
  const inspectName = $('tidy-inspect-select').value;
  const inspect = tidyPose(inspectName), drop = tidyPose($('tidy-drop-select').value);
  const presetJ4 = tidyModelJ4(presetTarget('inspect'));
  tidySyncLimits(presetJ4);
  tidySyncTorque();
  const reversed = tidyLimitsReversed();
  const inspectOk = inspectName ? inspect && !inspect.stale : presetJ4 != null;
  const autoGrasp = $('tidy-auto-grasp').checked;
  const badRule = TIDY.dropRules.find((r) => !tidyPoseValid(r.pose));
  const ruleError = $('tidy-rule-error');
  ruleError.hidden = !autoGrasp || !badRule;
  setText(ruleError, ruleError.hidden ? '' : t('tidy.ruleInvalid', { name: badRule.pose }));
  for (const [i, rule] of TIDY.dropRules.entries()) {
    const row = $('tidy-rule-list').children[i], bad = !tidyPoseValid(rule.pose);
    row.firstChild.classList.toggle('bad', bad);
    setText(row.firstChild, (bad ? '⚠ ' : '') + rule.labels.join(', ') + ' → ' + rule.pose);
    row.lastChild.disabled = busy;
  }
  $('tidy-inspect-test').disabled = busy || !inspectOk;
  $('tidy-drop-test').disabled = busy || !drop || !!drop.stale;
  $('tidy-start').disabled = busy || !inspectOk || reversed || (autoGrasp && (!drop || !!drop.stale || !!badRule));
  $('tidy-bg-learn').disabled = busy || !inspectOk || reversed;
  $('tidy-width-filter').disabled = busy || !autoGrasp;
  const angles = TIDY.bgSamples.map((s) => s.j4);
  $('tidy-bg-clear').disabled = busy || !angles.length;
  setText($('tidy-bg-info'), angles.length ? t('tidy.bgInfo', {
    n: angles.length, up: Math.min(...angles), down: Math.max(...angles),
  }) : t('tidy.bgEmpty'));
  $('tidy-rule-add').disabled = busy || !tidyPoseValid($('tidy-rule-pose').value) || !tidyLabels($('tidy-rule-labels').value).length;
  $('tidy-stop').disabled = !run;
  $('tidy-bar').hidden = !run;
  for (const key of [...TIDY_PARAMS, 'inspect-select', 'drop-select', 'inspect-record', 'drop-record', 'reset',
    'auto-grasp', 'auto-place', 'bg-on', 'rule-labels', 'rule-pose']) {
    $('tidy-' + key).disabled = busy;
  }
  const autoPlace = $('tidy-auto-place').checked;
  $('grasp-auto-place').checked = autoPlace;
  $('grasp-auto-place').disabled = busy || !!GR.sending;
  $('tidy-return-observe').disabled = busy || !autoPlace;
  if (GR.sel) tidyRenderManualDrop();
  setText($('tidy-table-z'), graspHeightText(GR.setup?.table_z_m));
  setText($('tidy-live-tcp-z'), graspLiveZText());
  $('tidy-table-tcp').disabled = $('tidy-table-any').disabled = busy || !isLive() || !GR.setup;
  const live = isLive() ? tidyModelJ4(S.obs.positions) : null;
  setText($('tidy-live-j4'), live == null ? '--' : live.toFixed(1) + '°');
  $('tidy-up-cap').disabled = $('tidy-down-cap').disabled = busy || live == null;
  const hint = $('tidy-limit-hint');
  setText(hint, t(reversed ? 'tidy.limitError' : 'tidy.limitHint'));
  hint.classList.toggle('bad', reversed);
  const inspectInfo = $('tidy-inspect-info'), dropInfo = $('tidy-drop-info');
  inspectInfo.classList.toggle('bad', !inspectOk);
  dropInfo.classList.toggle('bad', autoGrasp && (!drop || !!drop.stale));
  setText(inspectInfo, !inspectName && presetJ4 != null ? 'J4 ' + presetJ4.toFixed(1) + '°' : tidyPoseInfo('inspect', inspect));
  setText(dropInfo, !autoGrasp && !drop ? '' : tidyPoseInfo('drop', drop));
  const status = t(TIDY.status, TIDY.vars);
  setText($('tidy-status'), status);
  setText($('tidy-count'), String(TIDY.pickedCount));
  setText($('tidy-bar-status'), t('tidy.progress', { phase: status, n: TIDY.pickedCount }));
}

function tidyStatus(key, vars = {}) {
  TIDY.status = key;
  TIDY.vars = vars;
  tidyRender();
}

function tidyFillPoses(drop = store('rebot.tidy.drop') ?? (tidyPose('tidy_drop') ? 'tidy_drop' : ''), inspect = store('rebot.tidy.inspect') || '') {
  for (const [id, name, placeholder] of [['inspect-select', inspect, 'tidy.defaultInspect'], ['drop-select', drop, 'tidy.select'],
    ['rule-pose', $('tidy-rule-pose').value, 'tidy.select']]) {
    const select = $('tidy-' + id);
    select.replaceChildren(new Option(t(placeholder), ''));
    for (const p of PS.list) select.add(new Option(p.stale ? '⚠ ' + p.name : p.name, p.name));
    // Keep a removed selection visibly invalid until the operator chooses its replacement.
    if (name && !tidyPose(name)) select.add(new Option('⚠ ' + name, name));
    select.value = name;
  }
  tidyRender();
}

async function tidyLoadPoses() {
  if (!await posesLoad(true)) throw new Error(t('tidy.poseLoad'));
}

function tidyMoveReady(staleMs = CFG.staleMs) {
  if (!isLive(staleMs) || !canMove() || !S.obs.is_torqued || isStopped() || colHold()) throw new Error(lockReason());
  if (S.obs.fault || S.obs.disable_pending || gcOn()) throw new Error(S.obs.fault?.message || t('tidy.unavailable'));
}

function tidyRunFence(snap = captureControlSnap()) {
  return { snap, stopGeneration: S.obs?.stop_generation, intent: motionIntentSeq, arm: ARM };
}

function tidyIntentCurrent(run) {
  return run.stopGeneration === S.obs?.stop_generation && run.intent === motionIntentSeq && ARM === run.arm && !document.hidden;
}

function tidyCheck(run) {
  if (run !== TIDY.running) throw cancelledError();
  tidyMoveReady(Math.max(CFG.staleMs, typeof WS_LIVE_TELEMETRY_DEADLINE_MS === 'number' ? WS_LIVE_TELEMETRY_DEADLINE_MS : 8000));
  if (!isControlSnapValid(run.snap) || !canSendStop() || (S.obs.lease_holder != null && S.obs.lease_holder !== CLIENT_ID)) {
    throw new Error(t('tidy.controlLost'));
  }
  if (!tidyIntentCurrent(run)) throw new Error(t('tidy.interrupted'));
}

function tidyWatchRun(run) {
  TIDY.running = run;
  // Also watch while an RPC, camera request or board read is pending.
  run.watch = setInterval(() => { try { tidyCheck(run); } catch (e) { tidyFail(run, e); } }, 50);
  tidyStatus('tidy.check');
}

function tidyEnd(key, vars = {}, stop = false) {
  const run = TIDY.running;
  if (!run) return;
  TIDY.running = null;
  tidyClearScanDiagnostics();
  clearInterval(run.watch);
  tidyStatus(key, vars);
  if (stop && run.moved && isSameLease(run.snap) && canSendStop()) stopMotion();
}

function tidyFail(run, e) {
  if (run !== TIDY.running) return;
  tidyEnd('tidy.error', { why: e.message }, true);
  toast(e.message, 'err', e.code || '');
}

// The shared Stop, E-stop, disconnect, epoch change and background handlers all invalidate control intents.
holdCancels.push(() => {
  if (!TIDY.running) return;
  const reason = S.leaseReleased?.reason;
  if (reason === 'expired') tidyEnd('tidy.leaseExpired');
  else if (reason === 'reconnect') tidyEnd('tidy.disconnected');
  else if (isStopped()) tidyEnd('tidy.error', { why: lockReason() });
  else if (!isSameLease(TIDY.running.snap)) tidyEnd('tidy.controlLost');
  else tidyEnd('tidy.stopped');
});

async function tidyWait(run, read, timeout = Infinity, timeoutKey = 'tidy.actionTimeout') {
  const until = performance.now() + timeout;
  for (;;) {
    tidyCheck(run);
    if (performance.now() >= until) throw new Error(t(timeoutKey));
    const value = read();
    if (value) return value;
    await new Promise((resolve) => setTimeout(resolve, 50));
  }
}

function tidySettle(run, ms) {
  const until = performance.now() + ms;
  return tidyWait(run, () => performance.now() >= until);
}

function tidyResult(id) {
  return [S.obs.action, S.obs.previous_action].find((a) => a && a.id === id && a.state && a.state !== 'running');
}

async function tidyAction(run, path, body) {
  tidyCheck(run);
  run.moved = true;
  const pending = path === '/api/v1/action/grasp' ? graspRPC(path, body) : commandRPC(path, body);
  run.intent = motionIntentSeq;
  const ack = await pending;
  tidyCheck(run);
  if (ack.action_id == null) throw new Error(t('tidy.noAction'));
  return tidyWait(run, () => tidyResult(ack.action_id), 120000);
}

function tidyRequireDone(result) {
  if (result.state !== 'done') throw new Error(graspCodeText(result.code, result.message || result.state, result));
}

function tidyMotionReply(reply) {
  const run = TIDY.running;
  if (!run) return;
  if (run.inspectPending && reply.name === 'inspect' && reply.type === 'preset_ack') run.inspectAck = reply;
  if ((run.inspectPending && reply.type === 'preset_reject') || (run.scanning && reply.type === 'servo_reject')) {
    tidyFail(run, new Error(graspCodeText(reply.code, reply.message || reply.reason, reply)));
  }
}

function tidyScanLimits(cfg) {
  const { lo, hi } = modelLimits6();
  const up = clamp(cfg.upRad, lo[3], hi[3]), down = clamp(cfg.downRad, lo[3], hi[3]);
  if (up > down) throw new Error(t('tidy.limitError'));
  return { up, down };
}

function tidyDefaultInspectTarget(cfg = null, raw = presetTarget('inspect')) {
  if (!raw) throw new Error(t('tidy.noInspect'));
  const q = toModel6(raw);
  q[4] = 0;
  q[5] = 0;
  if (cfg) {
    const { up, down } = tidyScanLimits(cfg);
    q[3] = clamp(q[3], up, down);
  }
  const target = toMotor6(q);
  const jaw = S.obs?.positions?.[GRIP];
  target[GRIP] = Number.isFinite(jaw) ? jaw : raw[GRIP];
  return clampTarget(target);
}

async function tidyInspect(run, forScan = true) {
  tidyStatus('tidy.inspect');
  if (forScan) tidyRequireDone(await tidyAction(run, '/api/v1/action/gripper', { command: 'open', tag: 'tidy' }));
  tidyCheck(run);
  let target;
  if (run.inspectPose) {
    tidyRequireDone(await tidyAction(run, '/api/v1/action/move_to_pose', tidyPoseMoveBody(run.inspectPose, run.cfg, 'tidy')));
    await tidySettle(run, 200);
    tidyCheck(run);
    if (!forScan) return;
    const positions = Array.isArray(S.obs.positions) ? [...S.obs.positions] : [];
    if (positions.length !== GRIP + 1 || !positions.every(Number.isFinite)) {
      throw new Error(t('tidy.inspectFailed'));
    }
    // Background samples and later comparisons need the same camera orientation.
    if (!run.learning && !(run.cfg.bgEnabled && run.cfg.bgSamples.length)) return clampTarget(positions);
    target = tidyDefaultInspectTarget(run.cfg, positions);
    if (target.every((p, i) => Math.abs(p - positions[i]) < 1e-6)) return target;
    tidyRequireDone(await tidyAction(run, '/api/v1/motion/jog', { target_positions: target, speed_scale: run.cfg.moveSpeed }));
  } else {
    target = forScan || armUi.allows('view_frame') ? tidyDefaultInspectTarget(run.cfg) : presetTarget('inspect');
    run.inspectPending = true;
    run.inspectAck = null;
    if (!armSendFrame({ type: 'preset', name: 'inspect', positions: target, epoch_id: S.epoch,
      client_id: CLIENT_ID, generation: run.snap.leaseGen })) throw new Error(t('tidy.inspectFailed'));
    run.intent = ++motionIntentSeq;
    S.lastIntentAt = Date.now();
  }
  let nearSince = null;
  await tidyWait(run, () => {
    if (run.inspectPending) {
      const ack = run.inspectAck;
      if (!ack) return false;
      const result = ack.action_id != null && tidyResult(ack.action_id);
      if (result) tidyRequireDone(result);
    }
    const near = target.slice(0, 6).every((q, i) => Math.abs(S.obs.positions[i] - q) <= 0.04);
    if (!near || jointFeedbackState() !== 'ok' || presetArmdBusy()) nearSince = null;
    else if (nearSince == null) nearSince = S.obsAt;
    return nearSince != null && S.obsAt - nearSince >= 250;
  }, 15000, 'tidy.inspectFailed');
  run.inspectPending = false;
  return target;
}

const tidyLiveFrame = () => S.detSource !== 'snapshot' && (!DET.avail || DET.enabled) && S.detLastReceivedAt;

// Both live detection publishers call this at receipt, including frames between servo ticks.
function tidyLearnFrame(detections) {
  const run = TIDY.running;
  if (!run?.samples || !tidyLiveFrame()) return;
  const measured = tidyModelJ4(S.obs?.positions);
  if (measured == null) return;
  const j4 = 2 * Math.round(measured / 2);
  const opts = { maxArea: run.cfg.maxArea, enforceWidth: false };
  for (const { point: [u, v], w, h } of tidyCandidates(detections, run.cfg.minScore, opts)) {
    const s = run.samples.find((s) => s.j4 === j4 && Math.hypot(s.u - u, s.v - v) <= 0.04);
    if (s) {
      s.w = Math.max(w, s.w);
      s.h = Math.max(h, s.h);
    } else if (run.samples.length < TIDY_BG_CAP) run.samples.push({ j4, u, v, w, h });
  }
}

async function tidySweep(run, target, advance) {
  tidyCheck(run);
  tidyStatus('tidy.vision');
  const start = performance.now();
  if (run.learning) run.samples = [];
  S.detHoldUntil = 0;
  const mode = VM.subs ? OV.pipes : VM.mode;
  if (VM.state === 'ok' && (!DET.enabled || mode === 'aruco' || mode === 'off')) {
    await setVisionMode(mode === 'aruco' || mode === 'both' ? 'both' : 'yolo');
  } else if (DET.avail && !DET.enabled) await toggleDet();
  await tidyWait(run, () => tidyLiveFrame() > start, Math.max(0, 5000 - (performance.now() - start)), 'tidy.noFrames');

  const cfg = run.cfg, { up, down } = tidyScanLimits(cfg);
  tidyStatus(run.learning ? 'tidy.bgLearning' : 'tidy.scan', { up: Math.round(up * DEG), down: Math.round(down * DEG) });
  run.scanning = true;
  const q = toModel6(target);
  const span = Math.max(0, down - up);
  const omega = span > 1e-6 ? Math.min(span / cfg.sweepSec, TIDY_MAX_OMEGA) : Math.min(0.25, TIDY_MAX_OMEGA);
  const startQ3 = q[3], envLo = Math.min(up, startQ3), envHi = Math.max(down, startQ3);
  let lastDetAt = start, lastTick = null;
  const result = await tidyWait(run, () => {
    const now = performance.now(), at = tidyLiveFrame();
    const fresh = at > lastDetAt;
    if (fresh) lastDetAt = at;
    if (now - lastDetAt >= 5000) throw new Error(t('tidy.noFrames'));
    const dt = lastTick == null ? 0.05 : clamp((now - lastTick) / 1000, 0.01, 0.15);
    lastTick = now;
    const measured = Number.isFinite(S.obs.positions?.[3]) ? toModel6(S.obs.positions)[3] : NaN;
    if (!Number.isFinite(measured) || measured < envLo - CFG.maxLead || measured > envHi + CFG.maxLead) {
      throw new Error(t('tidy.scanFailed'));
    }
    const { goal, done } = advance({ up, down, pitch: q[3], measured, fresh, now });
    const next = goal >= q[3] ? Math.min(goal, q[3] + omega * dt) : Math.max(goal, q[3] - omega * dt);
    q[3] = clamp(next, measured - CFG.maxLead, measured + CFG.maxLead);
    const positions = clampTarget([...toMotor6(q), target[GRIP]]);
    if (!armSendFrame({ type: 'servo', positions, sequence_id: ++S.sequenceId, epoch_id: S.epoch,
      client_id: CLIENT_ID, generation: run.snap.leaseGen }, { via: 'b601' })) throw new Error(t('tidy.scanFailed'));
    run.intent = ++motionIntentSeq;
    S.lastIntentAt = Date.now();
    return done;
  });
  return { result, lastDetAt };
}

function tidyClearScanDiagnostics() {
  TIDY.bgSuppressed.length = 0;
  TIDY.sizeSkipped.length = 0;
}

function tidyFrameTarget(cfg, j4Deg, sweep) {
  tidyClearScanDiagnostics();
  return tidyTarget(S.detections, true, cfg, j4Deg, TIDY.bgSuppressed, TIDY.sizeSkipped, sweep);
}

async function tidyScan(run, target) {
  const cfg = run.cfg;
  let dir = -1, tracking = { streak: 0, prevPoint: null, holdFrames: 0 };
  const { result: locked, lastDetAt } = await tidySweep(run, target, ({ up, down, pitch, measured, fresh }) => {
    let confirmed = null;
    if (fresh) {
      const selected = tidyFrameTarget(cfg, measured * DEG, {
        canMoveUp: up !== down && pitch > up + 0.03,
        canMoveDown: up !== down && pitch < down - 0.03,
      });
      tracking = tidyTrackCenter(selected, tracking);
      if (tracking.streak >= cfg.stableFrames) confirmed = selected;
    }
    if (pitch <= up + 1e-6 && pitch < down) dir = 1;
    else if (pitch >= down - 1e-6) dir = -1;
    const holding = tracking.holdFrames > 0 && tracking.holdFrames <= cfg.stableFrames + 2;
    return { goal: holding || confirmed ? pitch : dir === 1 ? down : up, done: confirmed };
  });
  await tidySettle(run, 300);
  tidyCheck(run);
  run.scanning = false;
  tidyClearScanDiagnostics();
  if (tidyLiveFrame() > lastDetAt) {
    const settled = tidyTarget(S.detections, true, cfg, tidyModelJ4(S.obs.positions), undefined, undefined,
      { canMoveUp: false, canMoveDown: false });
    if (settled && tidyPointStable(settled.point, locked.point)) return settled;
  }
  return locked;
}

async function tidyLearnSweep(run) {
  const target = await tidyInspect(run);
  let reachedUp = false, holdSince = null;
  await tidySweep(run, target, ({ up, down, pitch, measured, fresh, now }) => {
    const endpoint = reachedUp ? down : up;
    const arrived = Math.abs(pitch - endpoint) <= 1e-6 && Math.abs(measured - endpoint) <= 0.04;
    if (!arrived) holdSince = null;
    else if (fresh) {
      if (up !== down && reachedUp) return { goal: down, done: true };
      reachedUp = true;
      if (holdSince == null) holdSince = now;
      if (up === down && now - holdSince >= 1500) return { goal: up, done: true };
    }
    return { goal: reachedUp ? down : up };
  });
  tidyCheck(run);
  tidySetBackground(run.samples, true);
  tidyEnd('tidy.bgDone', { n: run.samples.length });
  toast(t('tidy.bgDone', { n: run.samples.length }), 'ok');
}

function tidyGraspBody(target, cfg = tidyConfig()) {
  const invalid = graspSelectedInvalid();
  if (invalid) throw new Error(invalid.reason);
  const task = graspTaskCur();
  const planner = task ? graspTasks()[task].planner || 'top_down'
    : GR.strategies.includes('ibvs_mask') ? 'ibvs_mask' : GR.strategy;
  const body = { label: target.label, box_norm: target.box, ts_ms: Date.now(), tag: 'tidy',
    ...(task ? { task } : { strategy: planner }) };
  if (!['legacy', 'top_down', 'adaptive'].includes(planner)) body.point_norm = target.point;
  if (Number.isFinite(cfg.gripTorqueNm) && cfg.gripTorqueNm > 0) body.close_torque_nm = cfg.gripTorqueNm;
  return body;
}

const tidyPoseMoveBody = (name, cfg, tag) => ({ name, include_gripper: false, speed_scale: cfg.moveSpeed, tag });

async function tidyPlace(run, dropName) {
  tidyStatus('tidy.place', { name: dropName });
  tidyRequireDone(await tidyAction(run, '/api/v1/action/move_to_pose', tidyPoseMoveBody(dropName, run.cfg, 'tidy')));
  await tidySettle(run, 200);
  tidyRequireDone(await tidyAction(run, '/api/v1/action/gripper', { command: 'open', tag: 'tidy' }));
  tidyCheck(run);
  TIDY.pickedCount++;
  tidyRender();
}

async function tidyPlaceAfterManualGrasp(pending) {
  if (TIDY.running) return;
  const run = { ...pending, cfg: tidyConfig(), inspectPose: $('tidy-inspect-select').value };
  tidyWatchRun(run);
  try {
    // applyObservation finishes updating safety state and cancelling holds after graspOnObs returns.
    await Promise.resolve();
    tidyCheck(run);
    tidyValidatePose('drop', pending.dropName);
    await tidyPlace(run, pending.dropName);
    tidyCheck(run);
    if (pending.returnObserve) {
      let valid = true;
      try {
        tidyValidatePose('inspect', run.inspectPose);
        if (!run.inspectPose && armUi.allows('view_frame')) tidyScanLimits(run.cfg);
      } catch (e) { valid = false; toast(t('tidy.returnSkipped', { why: e.message }), 'warn'); }
      if (valid) await tidyInspect(run, false);
    }
    tidyCheck(run);
    const vars = { name: pending.dropName };
    tidyEnd('tidy.placedDone', vars);
    toast(t('tidy.placedDone', vars), 'ok');
  } catch (e) { tidyFail(run, e); }
}

async function tidyLoop(run) {
  let fails = 0;
  for (;;) {
    const inspect = await tidyInspect(run);
    const target = await tidyScan(run, inspect);
    if (!run.cfg.autoGrasp) {
      tidyCheck(run);
      const vars = { label: target.label };
      tidyEnd('tidy.foundStopped', vars);
      const now = performance.now();
      GR.sel = { label: target.label, score: target.score ?? 1, box: [...target.box], point: [...target.point], seenAt: now,
        contour: target.contour || null, contourBox: target.box, contourAt: now };
      renderGrasp();
      toast(t('tidy.foundStopped', vars), 'info');
      return;
    }
    tidyStatus('tidy.grasp', { label: target.label });
    const result = await tidyAction(run, '/api/v1/action/grasp', tidyGraspBody(target, run.cfg));
    if (result.state !== 'done') {
      const why = graspCodeText(result.code, result.message || result.state, result);
      const max = run.cfg.maxFails;
      if (++fails >= max) throw new Error(t('tidy.failLimit', { max, why }));
      toast(t('tidy.retry', { n: fails, max, why }), 'warn');
      continue;
    }
    fails = 0;
    await tidyPlace(run, tidyDropForTarget(target, run));
    await tidySettle(run, 250);
  }
}

function tidyValidatePose(kind, name) {
  if (kind === 'inspect' && !name) {
    if (!armPresetAvailable('inspect')) throw new Error(t('tidy.noInspect'));
    return;
  }
  const p = tidyPose(name);
  if (!p) throw new Error(t(kind === 'inspect' ? 'tidy.noInspect' : 'tidy.noDrop'));
  if (p.stale) throw new Error(t('pose.stale'));
}

function tidyStart() { return tidyBegin(false); }
function tidyLearnBg() { return tidyBegin(true); }

async function tidyBegin(learning) {
  if (TIDY.running || TIDY.busy) return;
  const drop = $('tidy-drop-select').value, inspectPose = $('tidy-inspect-select').value;
  let run;
  try {
    const cfg = tidyConfig();
    function validate() {
      if (tidyLimitsReversed()) throw new Error(t('tidy.limitError'));
      tidyValidatePose('inspect', inspectPose);
      if (!learning && cfg.autoGrasp) {
        tidyValidatePose('drop', drop);
        const bad = cfg.dropRules.find((r) => !tidyPoseValid(r.pose));
        if (bad) throw new Error(t('tidy.ruleInvalid', { name: bad.pose }));
      }
    }
    validate();
    tidyMoveReady();
    const snap = requireLeaseSyncOrPrompt();
    if (!snap) return;
    if (!armUi.allows('grasp') || !armUi.allows('move_to_pose') || !armUi.allows('view_frame')) throw new Error(t('tidy.profile'));
    if (presetArmdBusy() || S.presetRunning) throw new Error(t('tidy.busy'));
    releaseAll();
    run = { ...tidyRunFence(snap), drop, inspectPose, cfg, learning };
    TIDY.pickedCount = 0;
    tidyWatchRun(run);
    await tidyLoadPoses();
    tidyCheck(run);
    tidyFillPoses(drop, inspectPose);
    validate();
    if (presetArmdBusy()) throw new Error(t('tidy.busy'));
    tidyDrawer(false);
    if (learning) await tidyLearnSweep(run);
    else await tidyLoop(run);
  } catch (e) {
    if (run) tidyFail(run, e);
    else { tidyStatus('tidy.error', { why: e.message }); toast(e.message, 'err'); }
  }
}

async function tidyPoseCommand(kind, record) {
  if (TIDY.running || TIDY.busy) return;
  const name = record ? 'tidy_' + kind : $('tidy-' + kind + '-select').value;
  const snap = requireLeaseSyncOrPrompt();
  if (!snap) return;
  TIDY.busy = true;
  tidyRender();
  try {
    if (!record && kind === 'inspect' && !name) {
      tidyMoveReady();
      tidyValidatePose(kind, name);
      const target = armUi.allows('view_frame') ? tidyDefaultInspectTarget() : undefined;
      await runPreset('inspect', target);
      return;
    }
    await tidyLoadPoses();
    if (!isControlSnapValid(snap)) throw cancelledError();
    if (record) {
      const existing = tidyPose(name);
      const body = { name };
      if (existing?.id) body.id = existing.id;
      if (PS.rev != null) body.expected_revision = PS.rev;
      await commandRPC('/api/v1/poses/save', body);
      store('rebot.tidy.' + kind, name);
      await tidyLoadPoses();
      tidyStatus('pose.saved', { name });
    } else {
      tidyValidatePose(kind, name);
      tidyMoveReady();
      await commandRPC('/api/v1/action/move_to_pose', tidyPoseMoveBody(name, tidyConfig(), 'tidy-test'));
      tidyStatus('pose.moving', { name });
    }
  } catch (e) {
    if (e.code === 'POLICY_REVISION_MISMATCH') await posesLoad(true);
    tidyStatus('tidy.error', { why: poseErr(e) });
  } finally {
    TIDY.busy = false;
    tidyFillPoses();
  }
}

async function tidyDrawer(open) {
  $('tidy-drawer').hidden = !open;
  $('btn-tidy').setAttribute('aria-expanded', String(open));
  if (!open) {
    clearInterval(TIDY.liveTimer);
    TIDY.liveTimer = null;
    $('btn-tidy').focus({ preventScroll: true });
    return;
  }
  visPopOpen(false);
  exVpopOpen(false);
  $('tidy-close').focus({ preventScroll: true });
  if (TIDY.liveTimer == null) TIDY.liveTimer = setInterval(tidyRender, 200);
  if (typeof graspLoadSetup === 'function') graspLoadSetup(true).then(() => tidyRender());
  if (TIDY.busy || TIDY.running) { tidyRender(); return; }
  TIDY.busy = true;
  tidyRender();
  try { await tidyLoadPoses(); }
  catch (e) { tidyStatus('tidy.error', { why: e.message }); }
  finally { TIDY.busy = false; tidyFillPoses(); }
}

tidyLoadParams();
tidyLoadSettings();
tidyFillRules();
for (const key of ['auto-grasp', 'width-filter', 'auto-place', 'return-observe', 'bg-on']) {
  const input = $('tidy-' + key);
  input.addEventListener('change', () => {
    store(TIDY_PARAM_PREFIX + key, input.checked ? '1' : '0');
    tidyRender();
  });
}
$('grasp-auto-place').addEventListener('change', (e) => {
  $('tidy-auto-place').checked = e.target.checked;
  store(TIDY_PARAM_PREFIX + 'auto-place', e.target.checked ? '1' : '0');
  tidyRender();
});
for (const [id, field] of [['tidy-table-tcp', 'table_z_from_tcp'], ['tidy-table-any', 'table_z_from_tcp_any_pitch']]) {
  $(id).addEventListener('click', () => gsetWrite({ [field]: true }).then(() => tidyRender()));
}
$('tidy-open-gset').addEventListener('click', () => { tidyDrawer(false); gsetOpen(true); });
$('tidy-rule-labels').addEventListener('input', tidyRender);
$('tidy-rule-pose').addEventListener('change', tidyRender);
$('tidy-rule-add').addEventListener('click', () => {
  if (TIDY.running || TIDY.busy) return;
  const input = $('tidy-rule-labels'), labels = tidyLabels(input.value), pose = $('tidy-rule-pose').value;
  if (!labels.length || !tidyPoseValid(pose)) return;
  input.value = '';
  tidySaveRules([...TIDY.dropRules, { labels, pose }]);
});
$('tidy-bg-learn').addEventListener('click', tidyLearnBg);
$('tidy-bg-clear').addEventListener('click', () => {
  if (TIDY.running || TIDY.busy) return;
  tidySetBackground([], false);
  tidyRender();
});
for (const key of TIDY_PARAMS) {
  const input = $('tidy-' + key);
  input.addEventListener('change', () => tidySaveParam(key, input.value));
}
for (const side of ['up', 'down']) {
  const key = side + '-limit';
  $('tidy-' + key).addEventListener('input', tidyRender);
  $('tidy-' + side + '-cap').addEventListener('click', () => {
    if (TIDY.running || TIDY.busy || !isLive()) return;
    const pitch = tidyModelJ4(S.obs.positions);
    if (pitch != null) tidySaveParam(key, Math.round(pitch));
  });
}
$('tidy-reset').addEventListener('click', () => {
  if (TIDY.running || TIDY.busy) return;
  for (const key of TIDY_PARAMS) store(TIDY_PARAM_PREFIX + key, '');
  for (const [key, checked] of [['auto-grasp', true], ['width-filter', true], ['auto-place', true], ['return-observe', false]]) {
    $('tidy-' + key).checked = checked;
    store(TIDY_PARAM_PREFIX + key, checked ? '1' : '0');
  }
  tidyLoadParams();
  tidyRender();
});
$('btn-tidy').addEventListener('click', () => tidyDrawer(true));
$('tidy-close').addEventListener('click', () => tidyDrawer(false));
$('tidy-drawer').addEventListener('click', (e) => { if (e.target === e.currentTarget) tidyDrawer(false); });
document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && !$('tidy-drawer').hidden) tidyDrawer(false); });
for (const kind of ['inspect', 'drop']) {
  $('tidy-' + kind + '-select').addEventListener('change', (e) => { store('rebot.tidy.' + kind, e.target.value); tidyRender(); });
  $('tidy-' + kind + '-record').addEventListener('click', () => tidyPoseCommand(kind, true));
  $('tidy-' + kind + '-test').addEventListener('click', () => tidyPoseCommand(kind, false));
}
$('tidy-start').addEventListener('click', tidyStart);
for (const id of ['tidy-stop', 'tidy-bar-stop']) bindStopButton($(id), {}, () => tidyEnd('tidy.stopped'));
i18nHooks.push(() => { tidyFillRules(); tidyFillPoses(); });
