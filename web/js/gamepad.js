// Mapping from the standard Gamepad API layout to robot commands. Pure logic:
// the caller supplies samples and the time.

import { MAX_DRIVE_MPS, MAX_TURN_MPS, driveLine } from './protocol.js';

export const AXIS = { LEFT_X: 0, LEFT_Y: 1, RIGHT_X: 2, RIGHT_Y: 3 };
export const BUTTON = { A: 0, B: 1, X: 2, Y: 3, LB: 4, RB: 5 };
export const BUTTON_NAMES = [
  'A', 'B', 'X', 'Y', 'LB', 'RB', 'LT', 'RT', 'Select', 'Start', 'L3', 'R3',
  'Up', 'Down', 'Left', 'Right', 'Home',
];

export const DEFAULTS = { deadzone: 0.12, maxSpeed: 0.15, maxTurn: 0.08 };

export const DRIVE_INTERVAL_MS = 100;

/** The pad to use: the first with the standard mapping, else the first. */
export function choosePad(pads) {
  const present = Array.from(pads ?? []).filter((p) => p && p.connected);
  return present.find((p) => p.mapping === 'standard') ?? present[0] ?? null;
}

/** A plain copy of a Gamepad. */
export function readPad(pad) {
  if (!pad) return null;
  return {
    index: pad.index,
    id: pad.id,
    standard: pad.mapping === 'standard',
    axes: Array.from(pad.axes),
    buttons: Array.from(pad.buttons, (b) => b.pressed),
  };
}

/** Zero within the dead zone, then rising from zero to full deflection. */
export function applyDeadzone(value, deadzone) {
  if (!Number.isFinite(value)) return 0;
  const magnitude = Math.min(Math.abs(value), 1);
  if (magnitude <= deadzone) return 0;
  return Math.sign(value) * ((magnitude - deadzone) / (1 - deadzone));
}

/** Wanted speed (forward positive) and turn (right positive) in m/s. */
export function stickCommand(axes, settings = DEFAULTS) {
  const { deadzone, maxSpeed, maxTurn } = { ...DEFAULTS, ...settings };
  const forward = applyDeadzone(-(axes[AXIS.LEFT_Y] ?? 0), deadzone);
  const right = applyDeadzone(axes[AXIS.RIGHT_X] ?? 0, deadzone);
  return {
    speed: forward * Math.min(Math.max(maxSpeed, 0), MAX_DRIVE_MPS),
    turn: right * Math.min(Math.max(maxTurn, 0), MAX_TURN_MPS),
  };
}

/**
 * Turns successive samples into button actions and a driving request.
 *
 * Buttons act when they go down. Driving needs the right shoulder to be seen
 * released and then held, so that nothing starts moving just because the page,
 * the pad or the connection came back while it was held.
 */
export class GamepadMapper {
  constructor() {
    this.reset();
  }

  /** Forget the pad: for a new or lost pad, or after the page was away. */
  reset() {
    this.previous = null;
    this.index = null;
    this.released = false;
  }

  /** Require the right shoulder to be released before driving again. */
  interlock() {
    this.released = false;
  }

  /**
   * `sample` is from readPad, or null. Returns the actions to take now and
   * `drive`: {speed, turn} while driving is enabled, else null.
   */
  update(sample, settings = DEFAULTS) {
    if (!sample) {
      this.reset();
      return { actions: [], drive: null };
    }
    if (sample.index !== this.index) {
      this.reset();
      this.index = sample.index;
    }
    const down = (i) => Boolean(sample.buttons[i]);
    // On the first sample a held button is not news, except for stop.
    const pressed = (i) => down(i) && (this.previous ? !this.previous[i] : i === BUTTON.B);
    const trusted = sample.standard || Boolean(settings.allowNonStandard);

    const actions = [];
    if (pressed(BUTTON.B)) {
      actions.push('stop');
      this.released = false;
    } else if (trusted) {
      if (pressed(BUTTON.A)) actions.push('session');
      if (pressed(BUTTON.Y)) actions.push('toggleHold');
    }
    this.previous = sample.buttons.slice();

    if (!down(BUTTON.RB)) this.released = true;
    const enabled = trusted && this.released && down(BUTTON.RB) && !down(BUTTON.B);
    return { actions, drive: enabled ? stickCommand(sample.axes, settings) : null };
  }
}

/**
 * Decides when to send drive lines: repeatedly while driving, and a single zero
 * when it ends.
 */
export class DriveRepeater {
  constructor(interval = DRIVE_INTERVAL_MS) {
    this.interval = interval;
    this.driving = false;
    this.sentAt = -Infinity;
  }

  /** Returns a line to send now, or null. `drive` is from GamepadMapper. */
  update(now, drive) {
    if (!drive) {
      if (!this.driving) return null;
      this.driving = false;
      return driveLine(0, 0);
    }
    // A little slack, so that timer jitter does not stretch the interval.
    if (this.driving && now - this.sentAt < this.interval - 5) return null;
    this.driving = true;
    this.sentAt = now;
    return driveLine(drive.speed, drive.turn);
  }
}
