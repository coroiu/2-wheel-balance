// A connection to the robot over some transport (Bluetooth or the demo):
// authentication, heartbeat, chunk sizes and line reassembly.

import { LineAssembler, MAX_CHUNK, MIN_CHUNK, PING_INTERVAL_MS } from './protocol.js';
import { SendQueue } from './sendqueue.js';
import { parseLine } from './telemetry.js';

const GOODBYE_TIMEOUT_MS = 700;

export class RobotLink {
  /**
   * `open({onData, onDisconnect})` resolves to a transport with `write(bytes)`
   * and `close()`. `onLine` receives parsed lines; `onClose(reason)` is called
   * once if the link ends after it was ready.
   */
  constructor({ open, token, onLine = () => {}, onClose = () => {} }) {
    Object.assign(this, { open, token, onLine, onClose });
    this.assembler = new LineAssembler();
    this.transport = null;
    this.queue = null;
    this.pinger = null;
    this.closed = false;
    this.armedIt = false;
    this.longestNotification = 0;
  }

  get ready() {
    return Boolean(this.queue) && !this.closed;
  }

  /** A notification longer than 20 bytes proves a larger MTU. */
  get chunkSize() {
    return Math.max(MIN_CHUNK, Math.min(MAX_CHUNK, this.longestNotification));
  }

  async start() {
    let transport;
    try {
      transport = await this.open({
        onData: (bytes) => this.receive(bytes),
        onDisconnect: () => this.finish('connection lost'),
      });
    } catch (error) {
      this.closed = true;
      throw error;
    }
    if (this.closed) {
      transport.close();
      throw new Error('connection abandoned');
    }
    this.transport = transport;
    this.queue = new SendQueue({
      write: (bytes, options) => transport.write(bytes, options),
      chunkSize: () => this.chunkSize,
      onFatal: (error) => this.finish(`write failed: ${error.message}`),
    });
    this.queue.auth(this.token);
    this.pinger = setInterval(() => this.queue.ping(), PING_INTERVAL_MS);
  }

  receive(bytes) {
    if (this.closed) return;
    this.longestNotification = Math.max(this.longestNotification, bytes.byteLength);
    for (const line of this.assembler.push(bytes)) this.onLine(parseLine(line));
  }

  session() {
    if (!this.ready) return false;
    this.armedIt = true;
    this.queue.command('session');
    return true;
  }

  stop() {
    if (!this.ready) return false;
    this.armedIt = false;
    this.queue.stop();
    return true;
  }

  hold(on) {
    if (!this.ready) return false;
    this.queue.command(on ? 'hold on' : 'hold off');
    return true;
  }

  drive(line) {
    if (this.ready) this.queue.drive(line);
  }

  /** Ends the link on request, stopping the robot first if this page armed it. */
  async disconnect() {
    if (this.closed) return;
    if (this.ready) {
      clearInterval(this.pinger);
      if (this.armedIt) this.stop();
      let timer;
      await Promise.race([
        this.queue.idle(),
        new Promise((resolve) => { timer = setTimeout(resolve, GOODBYE_TIMEOUT_MS); }),
      ]);
      clearTimeout(timer);
    }
    this.finish('disconnected');
  }

  finish(reason) {
    if (this.closed) return;
    const wasReady = this.ready;
    this.closed = true;
    clearInterval(this.pinger);
    this.queue?.close();
    this.transport?.close();
    if (wasReady) this.onClose(reason);
  }
}
