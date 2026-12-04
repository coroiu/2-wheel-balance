import assert from 'node:assert/strict';
import { test } from 'node:test';

import { SimRobot, openDemo } from '../js/demo.js';
import { RobotLink } from '../js/link.js';

const wait = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

test('talks to the demo robot from authentication to stop', async () => {
  const lines = [];
  let ended = null;
  const link = new RobotLink({
    open: openDemo,
    token: 'demo',
    onLine: (line) => lines.push(line),
    onClose: (reason) => { ended = reason; },
  });
  await link.start();
  link.session();
  await wait(1300);
  link.drive('drive 0.100 0.000');
  await wait(200);
  const rows = lines.filter((l) => l.type === 'telemetry');
  assert.equal(rows.at(-1).data.state, 'Running');
  assert.ok(rows.at(-1).data.speed_mps > 0);
  await link.disconnect();
  assert.equal(ended, 'disconnected');
  assert.ok(lines.some((l) => l.text === '# ok: session'));
});

test('sends auth first and stops on leaving only if it armed', async () => {
  for (const arm of [false, true]) {
    let sent = '';
    const link = new RobotLink({
      open: async () => ({ write: async (b) => { sent += Buffer.from(b).toString(); }, close() {} }),
      token: 'secret',
    });
    await link.start();
    if (arm) link.session();
    // Otherwise the stop on leaving cancels a session still in the queue.
    await link.queue.idle();
    await link.disconnect();
    assert.equal(sent, arm ? 'auth secret\nsession\nstop\n' : 'auth secret\n');
  }
});

test('learns a larger write size from long notifications', async () => {
  let notify;
  const link = new RobotLink({
    open: async ({ onData }) => { notify = onData; return { write: async () => {}, close() {} }; },
    token: 't',
  });
  await link.start();
  notify(new Uint8Array(20));
  assert.equal(link.chunkSize, 20);
  notify(new Uint8Array(90));
  assert.equal(link.chunkSize, 90);
  await link.disconnect();
});

test('the demo robot lapses a drive request and stops a silent client', () => {
  const robot = new SimRobot(() => {});
  const run = (seconds) => {
    for (let i = 0; i < seconds * 20; i++) robot.step(0.05);
  };
  robot.command('auth x');
  robot.command('session');
  run(1.2);
  robot.command('drive 0.1 0');
  run(0.3);
  assert.ok(robot.speed > 0);
  robot.command('ping');
  run(1);
  assert.equal(robot.speed, 0);
  assert.equal(robot.state, 'Running');
  run(2);
  assert.equal(robot.state, 'Disarmed');
});
