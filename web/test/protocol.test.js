import assert from 'node:assert/strict';
import { test } from 'node:test';

import { LineAssembler, chunkLine, driveLine } from '../js/protocol.js';

const bytes = (text) => new TextEncoder().encode(text);
const text = (chunks) => Buffer.concat(chunks.map((c) => Buffer.from(c))).toString();

test('reassembles split and joined lines', () => {
  const lines = new LineAssembler();
  assert.deepEqual(lines.push(bytes('Disar')), []);
  assert.deepEqual(lines.push(bytes('med,1\n# ok: st')), ['Disarmed,1']);
  assert.deepEqual(lines.push(bytes('op\r\n\nRunning,2\n')), ['# ok: stop', 'Running,2']);
});

test('reassembles a character split between notifications', () => {
  const lines = new LineAssembler();
  const all = bytes('# 5°\n');
  assert.deepEqual(lines.push(all.slice(0, 4)), []);
  assert.deepEqual(lines.push(all.slice(4)), ['# 5°']);
});

test('drops an overlong line whole and recovers', () => {
  const lines = new LineAssembler(10);
  assert.deepEqual(lines.push(bytes('0123456789ab')), []);
  assert.deepEqual(lines.push(bytes('cdefghijklmnop')), []);
  assert.deepEqual(lines.push(bytes('tail\nok\n')), ['ok']);
  assert.deepEqual(lines.push(bytes('0123456789ab\nfine\n')), ['fine']);
});

test('chunks lines with their newline', () => {
  assert.equal(chunkLine('stop').length, 1);
  assert.equal(text(chunkLine('stop')), 'stop\n');
  const long = `auth ${'x'.repeat(40)}`;
  const chunks = chunkLine(long);
  assert.deepEqual(chunks.map((c) => c.length), [20, 20, 6]);
  assert.equal(text(chunks), `${long}\n`);
  assert.equal(chunkLine(long, 100).length, 1);
});

test('formats drive lines within the limits and one default write', () => {
  assert.equal(driveLine(0.15, -0.05), 'drive 0.150 -0.050');
  assert.equal(driveLine(5, -5), 'drive 1.300 -0.400');
  assert.equal(driveLine(-5, -5), 'drive -1.300 -0.400');
  assert.equal(driveLine(0, -0.0001), 'drive 0 0');
  assert.equal(driveLine(NaN, Infinity), 'drive 0 0');
  assert.equal(driveLine(-0.0001, 0.1), 'drive 0.000 0.100');
  assert.equal(chunkLine(driveLine(-5, -5)).length, 1);
});
