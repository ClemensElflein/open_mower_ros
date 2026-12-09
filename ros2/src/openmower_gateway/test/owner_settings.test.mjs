import assert from 'node:assert/strict';
import test from 'node:test';

// Register the page handlers while loading the same helper the browser uses.
const element = {addEventListener() {}, querySelector: () => ({})};
globalThis.document = {getElementById: () => element};
const {settingsActivation} = await import('../owner_ui/app.js');
delete globalThis.document;

const fields = {
  '/mower_logic/outline_count': {apply_mode: 'idle'},
  '/mower_logic/docking_waiting_time': {apply_mode: 'restart'},
};
const [outline, docking] = Object.keys(fields);
const view = effective_values => ({
  fields,
  values: {[outline]: 3, [docking]: 5},
  effective_values,
  requires_restart: true,
});

test('a saved live edit can be applied while idle even when the legacy flag is true', () => {
  assert.deepEqual(settingsActivation(view({[outline]: 2, [docking]: 4}), [outline]), [
    'Apply them while idle.',
  ]);
  assert.deepEqual(settingsActivation(view({[outline]: 3, [docking]: 4}), [outline]), []);
});

test('restart-only and mixed changes give distinct instructions', () => {
  const settings = view({[outline]: 2, [docking]: 4});
  assert.deepEqual(settingsActivation(settings, [docking]), [
    'Restart the mower to load the restart-only changes.',
  ]);
  assert.deepEqual(settingsActivation(settings), [
    'Apply the live changes while idle.',
    'Restart the mower to load the restart-only changes.',
  ]);
});

test('unavailable mission values do not imply a required restart', () => {
  assert.deepEqual(settingsActivation(view(null), [outline]), [
    'Current mission values are unavailable.',
  ]);
  assert.deepEqual(settingsActivation(view({[docking]: 4})), [
    'Restart the mower to load the restart-only changes.',
    'Some current mission values are unavailable.',
  ]);
});
