import assert from 'node:assert/strict';
import test from 'node:test';
import {reviewRows} from '../owner_ui/consent.mjs';

test('LOW review identifies both recipients, released metrics, thresholds, and retention', () => {
  const rows = new Map(reviewRows({
    preview_level: 'LOW', aggregators: ['https://leader.example', 'https://helper.example'],
    relay: 'https://relay.example', metrics: {esc_heat: ['normal', 'hot']},
    thresholds: {reports: 100, per_cell: 20, window_seconds: 86400},
    expiry: {pending_hours: 24, aggregate_low_days: 90, received_full_days: 30},
  }));
  assert.equal(rows.get('Aggregation leader'), 'https://leader.example');
  assert.equal(rows.get('Aggregation helper'), 'https://helper.example');
  assert.equal(rows.get('Relay'), 'https://relay.example');
  assert.equal(rows.get('Motor controller temperature'), 'normal / hot');
  assert.equal(rows.get('Minimum batch size'), '100 reports');
  assert.equal(rows.get('Minimum count for each published category'), '20 reports');
  assert.equal(rows.get('Aggregation window'), '24 hours');
  assert.equal(rows.get('Pending report expiry'), '24 hours');
  assert.equal(rows.get('Aggregate retention'), '90 days');
  assert.equal(rows.has('Received report retention'), false);
});
