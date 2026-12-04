// Web Bluetooth transport over the Nordic UART Service.

import { DEVICE_NAME, NOTIFY_UUID, SERVICE_UUID, WRITE_UUID } from './protocol.js';

const CONNECT_TIMEOUT_MS = 15000;

export function bleAvailable() {
  return Boolean(globalThis.navigator?.bluetooth);
}

/** Must be called from a user gesture: it opens the device chooser. */
export async function openBle({ onData, onDisconnect }) {
  const device = await navigator.bluetooth.requestDevice({
    filters: [{ name: DEVICE_NAME }],
    optionalServices: [SERVICE_UUID],
  });

  let notify = null;
  let closed = false;
  const received = (event) => {
    const value = event.target.value;
    onData(new Uint8Array(value.buffer, value.byteOffset, value.byteLength));
  };
  const lost = () => {
    close();
    onDisconnect();
  };
  function close() {
    if (closed) return;
    closed = true;
    device.removeEventListener('gattserverdisconnected', lost);
    notify?.removeEventListener('characteristicvaluechanged', received);
    device.gatt.disconnect();
  }

  async function setUp() {
    const server = await device.gatt.connect();
    const service = await server.getPrimaryService(SERVICE_UUID);
    const write = await service.getCharacteristic(WRITE_UUID);
    notify = await service.getCharacteristic(NOTIFY_UUID);
    notify.addEventListener('characteristicvaluechanged', received);
    await notify.startNotifications();
    return write;
  }

  device.addEventListener('gattserverdisconnected', lost);
  let timer;
  try {
    const write = await Promise.race([
      setUp(),
      new Promise((_, reject) => {
        timer = setTimeout(() => reject(new Error('connecting timed out')), CONNECT_TIMEOUT_MS);
      }),
    ]);
    if (closed) throw new Error('connection lost while connecting');
    // Writing with a response gives back pressure, so nothing piles up unseen,
    // but waits a round trip. Drive requests are replaced within moments, so
    // they go without.
    const withResponse = write.properties.write;
    const withoutResponse = write.properties.writeWithoutResponse;
    return {
      write: (bytes, { urgent = false } = {}) => (withResponse && !(urgent && withoutResponse)
        ? write.writeValueWithResponse(bytes)
        : write.writeValueWithoutResponse(bytes)),
      close,
    };
  } catch (error) {
    close();
    throw error;
  } finally {
    clearTimeout(timer);
  }
}
