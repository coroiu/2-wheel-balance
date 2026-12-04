// A pretend robot behind the same byte-level interface as Bluetooth, for trying
// the page and the gamepad without hardware.

import { LineAssembler, MAX_DRIVE_MPS, MAX_TURN_MPS, chunkLine } from './protocol.js';
import { COLUMNS } from './telemetry.js';

const ENGAGE_S = 1;
const HEARTBEAT_S = 2;
const DRIVE_LIFETIME_S = 0.4;
const DRIVE_SLEW = 0.5;
const TURN_SLEW = 1;
const TICK_MS = 50;

const approach = (value, wanted, step) => value + Math.max(-step, Math.min(step, wanted - value));
const limit = (value, max) => Math.max(-max, Math.min(max, value));

export class SimRobot {
  constructor(send) {
    this.send = send;
    this.authed = false;
    this.state = 'Disarmed';
    this.session = false;
    this.time = 0;
    this.heard = 0;
    this.waited = 0;
    this.wanted = [0, 0];
    this.remaining = 0;
    this.speed = 0;
    this.turn = 0;
    this.position = 0;
  }

  disarm() {
    this.session = false;
    this.state = 'Disarmed';
  }

  command(line) {
    this.heard = this.time;
    if (!this.authed) {
      this.authed = line.startsWith('auth ');
      this.send(this.authed ? '# demo robot ready' : '# rejected: auth');
      if (this.authed) this.send(COLUMNS.join(','));
      return;
    }
    if (line === 'ping') return;
    const [name, ...rest] = line.split(/\s+/);
    if (name === 'drive') {
      const values = rest.map(Number);
      if (values.length === 2 && values.every(Number.isFinite)) {
        this.wanted = [limit(values[0], MAX_DRIVE_MPS), limit(values[1], MAX_TURN_MPS)];
        this.remaining = DRIVE_LIFETIME_S;
      } else {
        this.send(`# rejected: ${line}`);
      }
      return;
    }
    if (line === 'session') {
      this.session = true;
      this.state = 'Waiting';
      this.waited = 0;
    } else if (line === 'stop') {
      this.disarm();
    } else if (line !== 'hold on' && line !== 'hold off') {
      this.disarm();
      this.send(`# rejected: ${line}`);
      return;
    }
    this.send(`# ok: ${line}`);
  }

  step(dt) {
    this.time += dt;
    if (this.authed && this.session && this.time - this.heard > HEARTBEAT_S) {
      this.disarm();
      this.send('# stopped: client silent');
    }
    if (this.state === 'Waiting') {
      this.waited += dt;
      if (this.waited >= ENGAGE_S) this.state = 'Running';
    }
    this.remaining = Math.max(0, this.remaining - dt);
    if (this.remaining === 0) this.wanted = [0, 0];
    if (this.state === 'Running') {
      this.speed = approach(this.speed, this.wanted[0], DRIVE_SLEW * dt);
      this.turn = approach(this.turn, this.wanted[1], TURN_SLEW * dt);
    } else {
      this.wanted = [0, 0];
      this.speed = 0;
      this.turn = 0;
    }
    this.position += this.speed * dt;
  }

  telemetry() {
    const running = this.state === 'Running';
    const sway = Math.sin(this.time * 5);
    const angle = running ? 4.3 + 0.4 * sway + 6 * (this.wanted[0] - this.speed) : 25 + 0.05 * sway;
    const values = [
      angle, running ? 2 * Math.cos(this.time * 5) : 0, this.speed, this.speed / 2, 4.3,
      this.speed, this.position, 5.1, this.speed, this.turn,
    ];
    return [this.state, ...values.map((v) => v.toFixed(3))].join(',');
  }
}

export async function openDemo({ onData }) {
  let open = true;
  const robot = new SimRobot((line) => {
    // Later, and in pieces, like notifications.
    for (const chunk of chunkLine(line)) {
      setTimeout(() => open && onData(chunk), 5);
    }
  });
  const assembler = new LineAssembler();
  const timer = setInterval(() => {
    robot.step(TICK_MS / 1000);
    if (robot.authed) robot.send(robot.telemetry());
  }, TICK_MS);
  return {
    async write(bytes) {
      for (const line of assembler.push(bytes)) robot.command(line);
    },
    close() {
      open = false;
      clearInterval(timer);
    },
  };
}
