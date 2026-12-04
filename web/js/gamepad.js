// Mapping from the standard Gamepad API layout to robot commands. Pure logic:
// the caller supplies samples and the time.

import { MAX_DRIVE_MPS, MAX_TURN_MPS, driveLine } from './protocol.js';

export const AXIS = { LEFT_X: 0, LEFT_Y: 1, RIGHT_X: 2, RIGHT_Y: 3 };
export const BUTTON = { A: 0, B: 1, X: 2, Y: 3, LB: 4, RB: 5, LT: 6, RT: 7 };
export const BUTTON_NAMES = [
  'A', 'B', 'X', 'Y', 'LB', 'RB', 'LT', 'RT', 'Select', 'Start', 'L3', 'R3',
  'Up', 'Down', 'Left', 'Right', 'Home',
];

export const DEFAULTS = { deadzone: 0.12, maxSpeed: 0.15, maxTurn: 0.08 };
/** Triggers rest close to zero, so they need less dead zone than a stick. */
export const TRIGGER_DEADZONE = 0.05;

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
    values: Array.from(pad.buttons, (b) => b.value ?? (b.pressed ? 1 : 0)),
  };
}

/** Zero within the dead zone, then rising from zero to full deflection. */
export function applyDeadzone(value, deadzone) {
  if (!Number.isFinite(value)) return 0;
  const magnitude = Math.min(Math.abs(value), 1);
  if (magnitude <= deadzone) return 0;
  return Math.sign(value) * ((magnitude - deadzone) / (1 - deadzone));
}

/**
 * Wanted speed (forward positive) and turn (right positive) in m/s: the right
 * trigger drives forward, the left one backward, the left stick turns.
 */
export function padCommand(sample, settings = DEFAULTS) {
  const { deadzone, maxSpeed, maxTurn } = { ...DEFAULTS, ...settings };
  const trigger = (i) => applyDeadzone(sample.values?.[i] ?? 0, TRIGGER_DEADZONE);
  const forward = trigger(BUTTON.RT) - trigger(BUTTON.LT);
  const right = applyDeadzone(sample.axes[AXIS.LEFT_X] ?? 0, deadzone);
  return {
    speed: forward * Math.min(Math.max(maxSpeed, 0), MAX_DRIVE_MPS),
    turn: right * Math.min(Math.max(maxTurn, 0), MAX_TURN_MPS),
  };
}

/** Whether the triggers are released and the turning stick is centred. */
export function isNeutral(sample, settings = DEFAULTS) {
  const { deadzone } = { ...DEFAULTS, ...settings };
  const released = (i) => applyDeadzone(sample.values?.[i] ?? 0, TRIGGER_DEADZONE) === 0;
  return released(BUTTON.LT) && released(BUTTON.RT)
    && applyDeadzone(sample.axes[AXIS.LEFT_X] ?? 0, deadzone) === 0;
}

/**
 * Turns successive samples into button actions and a driving request.
 *
 * Buttons act when they go down. Driving needs the controls to be seen neutral
 * first, so that nothing starts moving just because the page, the pad or the
 * connection came back while a trigger or the stick was held.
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

  /** Require neutral controls before driving again. */
  interlock() {
    this.released = false;
  }

  /**
   * `sample` is from readPad, or null. Returns the actions to take now and
   * `drive`: {speed, turn} while the controls ask for motion, else null.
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

    const neutral = isNeutral(sample, settings);
    if (neutral) this.released = true;
    const enabled = trusted && this.released && !neutral && !down(BUTTON.B);
    return { actions, drive: enabled ? padCommand(sample, settings) : null };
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
