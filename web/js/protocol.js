// The line protocol spoken over the Nordic UART Service. See ../README.md.

export const SERVICE_UUID = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
export const WRITE_UUID = '6e400002-b5a3-f393-e0a9-e50e24dcca9e';
export const NOTIFY_UUID = '6e400003-b5a3-f393-e0a9-e50e24dcca9e';
export const DEVICE_NAME = 'danky';

export const MIN_CHUNK = 20;
export const MAX_CHUNK = 244;
export const MAX_LINE = 512;
export const PING_INTERVAL_MS = 500;

/** Limits enforced by the robot (balance-core/src/drive.rs). */
export const MAX_DRIVE_MPS = 1.3;
export const MAX_TURN_MPS = 0.4;

const encoder = new TextEncoder();

/** Bytes of `line` plus its newline, split into writes of at most `size`. */
export function chunkLine(line, size = MIN_CHUNK) {
  const bytes = encoder.encode(`${line}\n`);
  const chunks = [];
  for (let at = 0; at < bytes.length; at += size) {
    chunks.push(bytes.slice(at, at + size));
  }
  return chunks;
}

/**
 * Turns notifications, which may split or join lines, back into lines.
 * Overlong lines are dropped whole.
 */
export class LineAssembler {
  constructor(maxLine = MAX_LINE) {
    this.maxLine = maxLine;
    this.decoder = new TextDecoder();
    this.partial = '';
    this.discarding = false;
  }

  /** Returns the lines completed by these bytes. */
  push(bytes) {
    const parts = this.decoder.decode(bytes, { stream: true }).split('\n');
    const lines = [];
    for (let i = 0; i < parts.length; i++) {
      if (!this.discarding) this.partial += parts[i];
      if (this.partial.length > this.maxLine) {
        this.partial = '';
        this.discarding = true;
      }
      if (i < parts.length - 1) {
        const line = this.partial.replace(/\r$/, '');
        if (!this.discarding && line !== '') lines.push(line);
        this.partial = '';
        this.discarding = false;
      }
    }
    return lines;
  }
}

function number(value) {
  // Adding zero turns -0 into 0.
  return (Number(value.toFixed(3)) + 0).toFixed(3);
}

function clamp(value, limit) {
  return Number.isFinite(value) ? Math.max(-limit, Math.min(limit, value)) : 0;
}

/** A drive command, never beyond the robot's limits. At most 19 characters. */
export function driveLine(speed, turn) {
  const s = number(clamp(speed, MAX_DRIVE_MPS));
  const t = number(clamp(turn, MAX_TURN_MPS));
  if (Number(s) === 0 && Number(t) === 0) return 'drive 0 0';
  return `drive ${s} ${t}`;
}
