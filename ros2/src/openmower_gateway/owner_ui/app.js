import {reviewRows} from './consent.mjs';

'use strict';

/** Find an owner console control by its HTML ID. */
const $ = id => document.getElementById(id);
/** Last settings snapshot, including the revision used to detect conflicting edits. */
let settings;
/** Pending telemetry preview, valid only for the currently selected level. */
let review;
/** Prevent concurrent form submissions while a request is in flight. */
let busy = false;

/** Display the result of the last action in the shared status area. */
function feedback(message, error = false) {
  $('status').textContent = message;
  $('status').classList.toggle('error', error);
}

/** Switch between login and owner controls and clear pending reviews on logout. */
function showConsole(active) {
  $('console').hidden = !active;
  $('login').hidden = active;
  $('logout').hidden = !active;
  if (!active) clearReview();
}

/** Post JSON to the local owner API and return to login if the session expires. */
async function request(endpoint, body) {
  const response = await fetch('/owner/api/' + endpoint, {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    credentials: 'same-origin',
    body: JSON.stringify(body),
    cache: 'no-store',
  });
  const result = await response.json();
  if (response.status === 401) showConsole(false);
  if (!response.ok || result.error) {
    throw new Error(result.error?.message || result.error || 'The mower did not accept the request.');
  }
  return result;
}

/** Return the result of a method on the owner RPC endpoint. */
async function rpc(method, params = {}) {
  const result = await request('rpc', {method, params});
  return result.result;
}

/** Run one console action and restore the form state on success or error. */
async function run(action) {
  if (busy) return;
  busy = true;
  feedback('');
  document.body.setAttribute('aria-busy', 'true');
  try {
    await action();
  } catch (error) {
    feedback(error.message, true);
  } finally {
    busy = false;
    document.body.removeAttribute('aria-busy');
  }
}

/** Compare saved and live settings to list the actions needed for the selected fields. */
export function settingsActivation(view, names = Object.keys(view.fields)) {
  const pending = new Set();
  const effective = view.effective_values ?? {};
  for (const name of names) {
    const field = view.fields[name];
    if (!field) continue;
    if (!Object.hasOwn(effective, name)) {
      pending.add('unavailable');
    } else if (effective[name] !== view.values[name]) {
      pending.add(field.apply_mode);
    }
  }
  const notes = [];
  if (pending.has('idle')) {
    notes.push(pending.size === 1 ? 'Apply them while idle.' : 'Apply the live changes while idle.');
  }
  if (pending.has('restart')) notes.push('Restart the mower to load the restart-only changes.');
  if (pending.has('unavailable')) {
    notes.push(view.effective_values ? 'Some current mission values are unavailable.'
                                     : 'Current mission values are unavailable.');
  }
  return notes;
}

/** Build the form from field metadata and flag differences between saved and live values. */
function renderSettings(showSaved) {
  $('fields').replaceChildren();
  for (const [name, field] of Object.entries(settings.fields)) {
    const label = document.createElement('label');
    label.textContent = field.title;
    const input = document.createElement('input');
    input.name = name;
    const live = settings.effective_values?.[name];
    const saved = settings.values[name];
    const value = showSaved || field.apply_mode === 'restart' ? saved : (live ?? saved);
    if (field.type === 'boolean') {
      input.type = 'checkbox';
      input.checked = value;
    } else {
      input.type = 'number';
      input.min = field.minimum;
      input.max = field.maximum;
      input.step = field.type === 'integer' ? '1' : 'any';
      input.required = true;
      input.value = value;
    }
    input.disabled = Boolean(field.readOnly);
    label.append(input);
    const note = document.createElement('small');
    const status = field.reason_code === 'LIVE_SETTINGS_UNAVAILABLE' ? 'Live value unavailable.'
      : field.apply_mode === 'restart' ? 'Applies after restart.' : '';
    const difference = live !== undefined && live !== saved ? `Live ${live} · Saved ${saved}` : '';
    note.textContent = [field.description, status, difference].filter(Boolean).join(' ');
    label.append(note);
    $('fields').append(label);
  }
  const notes = settingsActivation(settings);
  $('settings-state').textContent = !settings.effective_values
    ? 'Live mission values are unavailable. Saved values are shown.'
    : notes.join(' ') || 'Available live values match saved settings.';
}

/** Refresh the revision and display either saved values or the current live values. */
async function loadSettings(showSaved = false) {
  settings = await rpc('params.get');
  renderSettings(showSaved);
}

/** Validate the form and return only edits against the chosen revision and value set. */
function edits(live = false) {
  if (!$('coverage').reportValidity()) return null;
  const fields = [...$('fields').querySelectorAll('input:not(:disabled)')];
  const updates = fields.filter(input => !live || settings.fields[input.name].live_editable)
    .map(input => [input.name, input.type === 'checkbox' ? input.checked : Number(input.value)])
    .filter(([name, value]) => value !== (live ? settings.effective_values?.[name] : settings.values[name]));
  if (!updates.length) throw new Error(live ? 'No live settings changed.' : 'No saved settings changed.');
  return {expected_revision: settings.revision, params: Object.fromEntries(updates)};
}

/** Translate the stored telemetry level into an owner-facing label. */
function levelLabel(level) {
  return {NONE: 'Off', LOW: 'Low', FULL: 'Full'}[level] || level;
}

/** Show both the saved preference and the level currently permitted for transmission. */
async function loadTelemetry() {
  const current = await rpc('telemetry.get');
  $('saved-level').textContent = levelLabel(current.level);
  $('outbound-level').textContent = levelLabel(current.outbound_level);
  const control = [...$('levels').querySelectorAll('input')].find(input => input.value === current.level);
  if (control) control.checked = true;
}

/** Discard the preview and disable confirmation until the owner reviews a new one. */
function clearReview() {
  review = null;
  $('preview').hidden = true;
  $('preview-content').textContent = '';
  $('preview-details').replaceChildren();
  $('preview-limits').replaceChildren();
  $('report').textContent = '';
  $('telemetry-confirm').disabled = true;
}

/** Fit reported areas, tracks and docks to a common preview scale. */
function drawMap(report) {
  const canvas = $('preview-map');
  if (!report?.map?.areas?.length) {
    canvas.hidden = true;
    return;
  }
  const rings = report.map.areas.flatMap(area => [area.boundary, ...area.holes]);
  const tracks = [...(report.plan || []).map(segment => segment.points),
                  (report.trace || []).map(sample => sample.point)];
  const docks = report.map.docks.map(dock => dock.point);
  const points = [...rings.flat(), ...tracks.flat(), ...docks];
  if (!points.length) return;
  const bounds = points.reduce(([minX, minY, maxX, maxY], [x, y]) =>
    [Math.min(minX, x), Math.min(minY, y), Math.max(maxX, x), Math.max(maxY, y)],
    [Infinity, Infinity, -Infinity, -Infinity]);
  const [minX, minY, maxX, maxY] = bounds;
  const ratio = Math.min((canvas.width - 40) / Math.max(maxX - minX, 1),
                         (canvas.height - 40) / Math.max(maxY - minY, 1));
  /** Convert map coordinates to pixels with the canvas origin at the top left. */
  const mapPoint = ([x, y]) => [20 + (x - minX) * ratio, canvas.height - 20 - (y - minY) * ratio];
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  /** Draw separate paths and close only polygon rings. */
  function stroke(lines, color, close) {
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    for (const line of lines) {
      if (!line.length) continue;
      ctx.beginPath();
      ctx.moveTo(...mapPoint(line[0]));
      for (const point of line.slice(1)) ctx.lineTo(...mapPoint(point));
      if (close) ctx.closePath();
      ctx.stroke();
    }
  }
  stroke(rings, '#20583d', true);
  stroke(tracks, '#8a5933', false);
  ctx.fillStyle = '#245b8b';
  for (const dock of docks) {
    ctx.beginPath();
    ctx.arc(...mapPoint(dock), 4, 0, 2 * Math.PI);
    ctx.fill();
  }
  canvas.hidden = false;
}

/** Show the destinations, limits and payload before enabling confirmation. */
function renderReview() {
  $('preview-level').textContent = levelLabel(review.preview_level) + ' preview';
  $('preview-content').textContent = review.contents || '';
  for (const [title, value] of reviewRows(review)) {
    if (!value) continue;
    const term = document.createElement('dt');
    const detail = document.createElement('dd');
    term.textContent = title;
    detail.textContent = value;
    $('preview-details').append(term, detail);
  }
  for (const item of review.limitations || []) {
    const row = document.createElement('li');
    row.textContent = item;
    $('preview-limits').append(row);
  }
  $('preview-report').hidden = !review.report;
  $('report').textContent = review.report ? JSON.stringify(review.report, null, 2) : '';
  drawMap(review.report);
  $('preview').hidden = false;
  $('telemetry-confirm').textContent = 'Confirm ' + levelLabel(review.preview_level);
  $('telemetry-confirm').disabled = false;
}

$('login-form').addEventListener('submit', event => {
  event.preventDefault();
  const username = $('username').value;
  const password = $('password').value;
  $('password').value = '';
  run(async () => {
    await request('login', {username, password});
    $('username').value = '';
    await loadSettings();
    await loadTelemetry();
    showConsole(true);
  });
});

$('logout').addEventListener('click', () => run(async () => {
  await request('logout', {});
  showConsole(false);
  settings = null;
  $('fields').replaceChildren();
}));

$('settings-preview').addEventListener('click', () => run(async () => {
  const patch = edits();
  if (!patch) return;
  const result = await rpc('params.preview', patch);
  const changed = Object.entries(result.params).filter(([key, value]) => value !== settings.values[key]);
  feedback(changed.length ? changed.map(([key, value]) => settings.fields[key].title + ' → ' + value).join(' · ')
                          : 'These values match the saved settings.');
}));

$('settings-apply').addEventListener('click', () => run(async () => {
  const patch = edits(true);
  if (!patch) return;
  await rpc('params.set', patch);
  await loadSettings();
  feedback('Settings applied for this session.');
}));

$('settings-save').addEventListener('click', () => run(async () => {
  const patch = edits();
  if (!patch) return;
  await rpc('params.save', patch);
  await loadSettings(true);
  feedback(['Settings saved to the mower.', ...settingsActivation(settings, Object.keys(patch.params))].join(' '));
}));

$('settings-rollback').addEventListener('click', () => run(async () => {
  await rpc('params.rollback', {expected_revision: settings.revision});
  await loadSettings();
  feedback('Saved live settings restored for this session.');
}));

$('levels').addEventListener('change', clearReview);
$('telemetry-preview').addEventListener('click', () => run(async () => {
  const level = document.querySelector('input[name=level]:checked').value;
  clearReview();
  review = await rpc('telemetry.preview', {level});
  if (document.querySelector('input[name=level]:checked').value !== level) {
    clearReview();
    return;
  }
  renderReview();
}));
$('telemetry-confirm').addEventListener('click', () => run(async () => {
  if (!review) return;
  const params = {level: review.preview_level, ...(review.confirmation ? {confirmation: review.confirmation} : {})};
  clearReview();
  await rpc('telemetry.set', params);
  await loadTelemetry();
  feedback('Project telemetry preference saved.');
}));

$('login-form').querySelector('button').disabled = false;
