import assert from 'node:assert/strict';
import { test } from 'node:test';

import { openBle } from '../js/ble.js';
import { NOTIFY_UUID, SERVICE_UUID, WRITE_UUID } from '../js/protocol.js';

/** Just enough of Web Bluetooth for the transport. */
function fakeBluetooth() {
  const fake = { written: [], connected: false, asked: null };
  const notify = Object.assign(new EventTarget(), { startNotifications: async () => {} });
  const write = {
    properties: { write: true },
    writeValueWithResponse: async (bytes) => { fake.written.push(Buffer.from(bytes).toString()); },
  };
  const service = {
    getCharacteristic: async (uuid) => ({ [WRITE_UUID]: write, [NOTIFY_UUID]: notify })[uuid],
  };
  const device = new EventTarget();
  device.gatt = {
    connect: async () => {
      fake.connected = true;
      return { getPrimaryService: async (uuid) => (uuid === SERVICE_UUID ? service : null) };
    },
    disconnect: () => { fake.connected = false; },
  };
  fake.notify = (text) => {
    notify.value = new DataView(new TextEncoder().encode(`..${text}`).buffer, 2);
    notify.dispatchEvent(new Event('characteristicvaluechanged'));
  };
  fake.drop = () => device.dispatchEvent(new Event('gattserverdisconnected'));
  fake.bluetooth = { requestDevice: async (options) => { fake.asked = options; return device; } };
  return fake;
}

test('connects by name, passes bytes both ways and reports a lost link once', async () => {
  const fake = fakeBluetooth();
  Object.defineProperty(globalThis, 'navigator', {
    value: { bluetooth: fake.bluetooth }, configurable: true,
  });
  let received = '';
  let lost = 0;
  const transport = await openBle({
    onData: (bytes) => { received += Buffer.from(bytes).toString(); },
    onDisconnect: () => { lost += 1; },
  });
  assert.deepEqual(fake.asked, { filters: [{ name: 'danky' }], optionalServices: [SERVICE_UUID] });
  await transport.write(new TextEncoder().encode('ping\n'));
  assert.deepEqual(fake.written, ['ping\n']);
  fake.notify('# ok\n');
  assert.equal(received, '# ok\n');
  fake.drop();
  fake.drop();
  transport.close();
  assert.equal(lost, 1);
  assert.equal(fake.connected, false);
});
