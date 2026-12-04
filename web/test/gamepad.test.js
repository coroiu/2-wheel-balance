import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  BUTTON, DriveRepeater, GamepadMapper, applyDeadzone, choosePad, readPad, stickCommand,
} from '../js/gamepad.js';

function sample({ buttons = [], axes = [0, 0, 0, 0], index = 0, standard = true } = {}) {
  const down = Array(17).fill(false);
  for (const i of buttons) down[i] = true;
  return { index, id: 'pad', standard, axes, buttons: down };
}

const close = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, `${a} != ${b}`);
const { A, B, Y, RB } = BUTTON;
const forward = [0, -1, 0, 0];

test('dead zone starts from zero and reaches full scale', () => {
  assert.equal(applyDeadzone(0.1, 0.12), 0);
  assert.equal(applyDeadzone(-0.12, 0.12), 0);
  close(applyDeadzone(0.56, 0.12), 0.5);
  close(applyDeadzone(-1.2, 0.12), -1);
  assert.equal(applyDeadzone(NaN, 0.12), 0);
});

test('left stick drives, right stick turns, with limits', () => {
  const full = stickCommand([1, -1, 1, 1]);
  close(full.speed, 0.15);
  close(full.turn, 0.08);
  const back = stickCommand([0, 1, -1, 0], { maxSpeed: 9, maxTurn: 9 });
  close(back.speed, -0.4);
  close(back.turn, -0.2);
  assert.deepEqual(stickCommand([1, 0.05, 0.05, 1]), { speed: 0, turn: 0 });
});

test('buttons act on edges only', () => {
  const mapper = new GamepadMapper();
  mapper.update(sample());
  assert.deepEqual(mapper.update(sample({ buttons: [A] })).actions, ['session']);
  assert.deepEqual(mapper.update(sample({ buttons: [A] })).actions, []);
  mapper.update(sample());
  assert.deepEqual(mapper.update(sample({ buttons: [Y] })).actions, ['toggleHold']);
  assert.deepEqual(mapper.update(sample({ buttons: [Y, B] })).actions, ['stop']);
});

test('stop wins over arming', () => {
  const mapper = new GamepadMapper();
  mapper.update(sample());
  assert.deepEqual(mapper.update(sample({ buttons: [A, B, Y] })).actions, ['stop']);
});

test('buttons held when the pad appears do nothing, except stop', () => {
  assert.deepEqual(new GamepadMapper().update(sample({ buttons: [A, Y] })).actions, []);
  assert.deepEqual(new GamepadMapper().update(sample({ buttons: [B] })).actions, ['stop']);
});

test('driving needs the right shoulder', () => {
  const mapper = new GamepadMapper();
  assert.equal(mapper.update(sample({ axes: forward })).drive, null);
  close(mapper.update(sample({ axes: forward, buttons: [RB] })).drive.speed, 0.15);
  assert.equal(mapper.update(sample({ axes: forward })).drive, null);
});

test('a shoulder held through a reset, interlock, stop or new pad must be released', () => {
  const held = sample({ axes: forward, buttons: [RB] });
  const mapper = new GamepadMapper();
  assert.equal(mapper.update(held).drive, null);
  const engage = () => {
    mapper.update(sample());
    assert.ok(mapper.update(held).drive);
  };
  engage();
  mapper.interlock();
  assert.equal(mapper.update(held).drive, null);
  engage();
  mapper.update(null);
  assert.equal(mapper.update(held).drive, null);
  engage();
  assert.equal(mapper.update({ ...held, index: 1 }).drive, null);
  mapper.reset();
  engage();
  assert.equal(mapper.update(sample({ buttons: [RB, B] })).drive, null);
  assert.equal(mapper.update(held).drive, null);
});

test('a non-standard mapping can only stop unless allowed', () => {
  const odd = (buttons) => sample({ standard: false, axes: forward, buttons });
  const mapper = new GamepadMapper();
  mapper.update(odd([]));
  assert.deepEqual(mapper.update(odd([A, RB])), { actions: [], drive: null });
  assert.deepEqual(mapper.update(odd([B])).actions, ['stop']);
  mapper.update(odd([]));
  assert.ok(mapper.update(odd([RB]), { allowNonStandard: true }).drive);
});

test('drive lines repeat at 10 Hz and end with one zero', () => {
  const repeater = new DriveRepeater();
  const drive = { speed: 0.1, turn: 0 };
  const sent = [];
  for (let now = 0; now <= 1000; now += 20) {
    const line = repeater.update(now, now < 500 ? drive : null);
    if (line) sent.push([now, line]);
  }
  assert.deepEqual(sent.map(([now]) => now), [0, 100, 200, 300, 400, 500]);
  assert.equal(sent.at(-1)[1], 'drive 0 0');
  assert.equal(sent[0][1], 'drive 0.100 0.000');
});

test('picks a standard pad and copies it', () => {
  const odd = { connected: true, mapping: '', index: 0 };
  const good = {
    connected: true, mapping: 'standard', index: 1, id: 'g', axes: [0], buttons: [{ pressed: true }],
  };
  assert.equal(choosePad([null, odd, good]), good);
  assert.equal(choosePad([odd]), odd);
  assert.equal(choosePad([null, { connected: false }]), null);
  assert.equal(choosePad(undefined), null);
  assert.deepEqual(readPad(good), { index: 1, id: 'g', standard: true, axes: [0], buttons: [true] });
});
