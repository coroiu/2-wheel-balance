// Outgoing lines. One write at a time, in this order: auth, stop, other
// commands, ping, drive. Only the latest ping and drive are kept.

import { MIN_CHUNK, chunkLine } from './protocol.js';

export const WRITE_TIMEOUT_MS = 2500;
export const DRIVE_STALE_MS = 300;
const MAX_FAILURES = 3;
const MAX_COMMANDS = 8;

export class SendQueue {
  /**
   * `write(bytes)` resolves when the bytes are sent. `onFatal(error)` is called
   * once when the link can no longer be trusted; the queue is then closed.
   */
  constructor({
    write,
    chunkSize = () => MIN_CHUNK,
    onFatal = () => {},
    onSent = () => {},
    now = () => Date.now(),
    timeout = WRITE_TIMEOUT_MS,
  }) {
    Object.assign(this, { write, chunkSize, onFatal, onSent, now, timeout });
    this.authLine = null;
    this.stopPending = false;
    this.commands = [];
    this.pingPending = false;
    this.driveSlot = null;
    this.busy = false;
    this.closed = false;
    this.failures = 0;
    // A line was cut off, so the robot may hold part of it.
    this.dirty = false;
    this.idleWaiters = [];
  }

  auth(token) {
    this.authLine = `auth ${token}`;
    this.pump();
  }

  command(line) {
    if (this.commands.length < MAX_COMMANDS) this.commands.push(line);
    this.pump();
  }

  /** Jumps the queue and cancels everything that could set the robot going. */
  stop() {
    this.commands = [];
    this.driveSlot = null;
    this.stopPending = true;
    this.pump();
  }

  ping() {
    this.pingPending = true;
    this.pump();
  }

  drive(line) {
    this.driveSlot = { line, at: this.now() };
    this.pump();
  }

  close() {
    this.closed = true;
    this.authLine = null;
    this.stopPending = false;
    this.commands = [];
    this.pingPending = false;
    this.driveSlot = null;
    this.settle();
  }

  /** Resolves when there is nothing left to send. */
  idle() {
    if (this.closed || (!this.busy && !this.hasWork())) return Promise.resolve();
    return new Promise((resolve) => this.idleWaiters.push(resolve));
  }

  hasWork() {
    return Boolean(
      this.authLine || this.stopPending || this.commands.length || this.pingPending || this.driveSlot,
    );
  }

  settle() {
    for (const resolve of this.idleWaiters.splice(0)) resolve();
  }

  take() {
    if (this.authLine) {
      const line = this.authLine;
      this.authLine = null;
      return { kind: 'auth', line };
    }
    if (this.stopPending) {
      this.stopPending = false;
      return { kind: 'stop', line: 'stop' };
    }
    if (this.commands.length) return { kind: 'command', line: this.commands.shift() };
    if (this.pingPending) {
      this.pingPending = false;
      return { kind: 'ping', line: 'ping' };
    }
    if (this.driveSlot) {
      const { line, at } = this.driveSlot;
      this.driveSlot = null;
      // Old motion is worse than none. A zero is always worth delivering.
      if (line === 'drive 0 0' || this.now() - at <= DRIVE_STALE_MS) return { kind: 'drive', line };
    }
    return null;
  }

  async pump() {
    if (this.busy || this.closed) return;
    this.busy = true;
    let item;
    while (!this.closed && (item = this.take())) {
      try {
        // A zero ends motion and must arrive.
        await this.send(item.line, { urgent: item.kind === 'drive' && item.line !== 'drive 0 0' });
        this.failures = 0;
        this.onSent(item.line, item.kind);
      } catch (error) {
        this.dirty = true;
        this.failures += 1;
        // A hung write blocks all later ones, and without auth nothing works.
        if (error.timedOut || item.kind === 'auth' || this.failures >= MAX_FAILURES) {
          if (!this.closed) {
            this.close();
            this.onFatal(error);
          }
        } else if (item.kind === 'stop') {
          this.stopPending = true;
        }
      }
    }
    this.busy = false;
    this.settle();
  }

  async send(line, options) {
    const chunks = chunkLine(line, this.chunkSize());
    // Terminate any leftover so it cannot merge with this line.
    if (this.dirty) chunks.unshift(new Uint8Array([10]));
    for (const chunk of chunks) {
      if (this.closed) return;
      await this.writeWithTimeout(chunk, options);
      this.dirty = false;
    }
  }

  writeWithTimeout(chunk, options) {
    let timer;
    const expired = new Promise((_, reject) => {
      timer = setTimeout(() => {
        reject(Object.assign(new Error('write timed out'), { timedOut: true }));
      }, this.timeout);
    });
    return Promise.race([Promise.resolve().then(() => this.write(chunk, options)), expired])
      .finally(() => clearTimeout(timer));
  }
}
