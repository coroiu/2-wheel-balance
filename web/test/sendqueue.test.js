import assert from 'node:assert/strict';
import { test } from 'node:test';

import { SendQueue } from '../js/sendqueue.js';

const turn = () => new Promise((resolve) => setImmediate(resolve));

/** A link whose writes finish only when told to. */
function slowLink(options = {}) {
  const link = { sent: '', waiting: [], overlapped: false, fatal: null, time: 0 };
  link.queue = new SendQueue({
    write: (chunk) => new Promise((resolve, reject) => {
      if (link.waiting.length) link.overlapped = true;
      link.waiting.push({
        done: () => { link.sent += Buffer.from(chunk).toString(); resolve(); },
        fail: () => reject(new Error('GATT error')),
      });
    }),
    onFatal: (error) => { link.fatal = error; },
    now: () => link.time,
    ...options,
  });
  link.step = async (how = 'done') => {
    await turn();
    link.waiting.shift()[how]();
    await turn();
  };
  link.drain = async () => {
    await turn();
    while (link.waiting.length) await link.step();
    return link.sent.split('\n').slice(0, -1);
  };
  return link;
}

// The first line queued goes straight onto the link, so most tests start with a
// ping to hold it busy.

test('writes one at a time, in chunks, without splitting lines', async () => {
  const link = slowLink();
  link.queue.auth('a-rather-long-secret-token');
  link.queue.stop();
  assert.deepEqual(await link.drain(), ['auth a-rather-long-secret-token', 'stop']);
  assert.equal(link.overlapped, false);
});

test('keeps only the latest drive and ping', async () => {
  const link = slowLink();
  link.queue.command('hold on');
  for (let i = 1; i <= 5; i++) {
    link.queue.drive(`drive 0.${i} 0`);
    link.queue.ping();
  }
  assert.deepEqual(await link.drain(), ['hold on', 'ping', 'drive 0.5 0']);
});

test('stop jumps the queue and cancels arming and driving', async () => {
  const link = slowLink();
  link.queue.ping();
  link.queue.command('session');
  link.queue.command('hold on');
  link.queue.drive('drive 0.1 0');
  link.queue.stop();
  assert.deepEqual(await link.drain(), ['ping', 'stop']);
});

test('never overtakes authentication', async () => {
  const link = slowLink();
  link.queue.ping();
  link.queue.auth('t');
  link.queue.stop();
  assert.deepEqual(await link.drain(), ['ping', 'auth t', 'stop']);
});

test('drops stale motion but not a zero', async () => {
  for (const [line, expected] of [['drive 0.1 0', []], ['drive 0 0', ['drive 0 0']]]) {
    const link = slowLink();
    link.queue.ping();
    link.queue.drive(line);
    link.time = 1000;
    assert.deepEqual(await link.drain(), ['ping', ...expected]);
  }
});

test('retries a failed stop and terminates the leftover', async () => {
  const link = slowLink();
  link.queue.stop();
  await link.step('fail');
  assert.deepEqual(await link.drain(), ['', 'stop']);
  assert.equal(link.fatal, null);
});

test('gives up after repeated failures', async () => {
  const link = slowLink();
  link.queue.stop();
  await link.step('fail');
  await link.step('fail');
  await link.step('fail');
  assert.match(link.fatal.message, /GATT/);
  assert.equal(link.waiting.length, 0);
});

test('a hung write ends the link', async () => {
  const link = slowLink({ timeout: 10 });
  link.queue.ping();
  await new Promise((resolve) => setTimeout(resolve, 40));
  assert.equal(link.fatal.timedOut, true);
  await link.queue.idle();
});

test('uses a larger chunk size when given one', async () => {
  const link = slowLink({ chunkSize: () => 100 });
  link.queue.auth('x'.repeat(50));
  await turn();
  assert.equal(link.waiting.length, 1);
  await link.step();
  assert.equal(link.sent.length, 56);
});
