import assert from 'node:assert/strict';
import { test } from 'node:test';

import { COLUMNS, holdFromMessage, parseLine } from '../js/telemetry.js';

test('parses a full row', () => {
  const { type, data } = parseLine('Running,4.31,-0.20,0.010,0.012,4.30,0.009,-0.120,5.20,0.150,-0.050');
  assert.equal(type, 'telemetry');
  assert.equal(data.state, 'Running');
  assert.equal(data.angle, 4.31);
  assert.equal(data.speed_mps, 0.009);
  assert.equal(data.turn_mps, -0.05);
});

test('tolerates missing, empty, unreadable and extra columns', () => {
  const short = parseLine('Disarmed,91.45,0.08').data;
  assert.equal(short.rate, 0.08);
  assert.equal(short.speed_mps, null);
  assert.equal(short.turn_mps, null);
  assert.equal(parseLine('Waiting,,x').data.angle, null);
  assert.equal(parseLine('Waiting,,x').data.rate, null);
  const long = parseLine('Waiting,1,2,3,4,5,6,7,8,9,10,11,12').data;
  assert.equal(long.turn_mps, 10);
  assert.deepEqual(Object.keys(long), COLUMNS);
});

test('separates messages, the header and noise', () => {
  assert.deepEqual(parseLine('# ok: session'), { type: 'message', text: '# ok: session' });
  assert.equal(parseLine(COLUMNS.join(',')).type, 'header');
  assert.equal(parseLine('boot: ESP-IDF').type, 'other');
  assert.equal(parseLine('Running').type, 'other');
});

test('reads position holding from replies', () => {
  assert.equal(holdFromMessage('# ok: hold on'), true);
  assert.equal(holdFromMessage('# ok: hold off'), false);
  assert.equal(holdFromMessage('# rejected: hold on'), null);
});
