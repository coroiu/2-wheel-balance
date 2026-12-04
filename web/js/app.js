// The page: wires the gamepad, the buttons and the robot link to the display.

import { bleAvailable, openBle } from './ble.js';
import { openDemo } from './demo.js';
import {
  AXIS, BUTTON, BUTTON_NAMES, DEFAULTS, DriveRepeater, GamepadMapper, choosePad, readPad, padCommand,
} from './gamepad.js';
import { RobotLink } from './link.js';
import { driveLine } from './protocol.js';
import { holdFromMessage } from './telemetry.js';

const POLL_MS = 20;
const STALE_MS = 1000;
const MAX_MESSAGES = 50;
const TOKEN_KEY = 'robot-token';

const $ = (id) => document.getElementById(id);

const mapper = new GamepadMapper();
let repeater = new DriveRepeater();
// Deliberately not remembered: every visit starts slow.
const settings = { ...DEFAULTS, allowNonStandard: false };

let link = null;
let mode = 'off'; // off, busy, on, demo
let telemetry = null;
let telemetryAt = 0;
let hold = { wanted: false, confirmed: null };
let pad = null;
let wakeLock = null;

function addMessage(text, fromPage = false) {
  const item = document.createElement('li');
  if (fromPage) item.className = 'page';
  const time = document.createElement('time');
  time.textContent = new Date().toLocaleTimeString([], { hour12: false });
  item.append(time, text);
  const list = $('messages');
  list.prepend(item);
  while (list.children.length > MAX_MESSAGES) list.lastChild.remove();
}

function notice(text) {
  $('notice').textContent = text;
  $('notice').hidden = !text;
}

function storage(action) {
  try {
    return action(window.localStorage);
  } catch {
    return null;
  }
}

// Screen wake lock, while connected.

async function keepAwake() {
  if (!navigator.wakeLock || wakeLock || document.hidden || !link) return;
  try {
    const lock = await navigator.wakeLock.request('screen');
    if (!link || wakeLock) {
      lock.release();
      return;
    }
    wakeLock = lock;
    lock.addEventListener('release', () => {
      if (wakeLock === lock) wakeLock = null;
    });
  } catch (error) {
    addMessage(`page: no wake lock (${error.message})`, true);
  }
}

function letSleep() {
  wakeLock?.release();
  wakeLock = null;
}

// Connection.

function setMode(next) {
  mode = next;
  const badge = $('connection');
  badge.className = `badge ${next}`;
  badge.textContent = { off: 'Disconnected', busy: 'Connecting', on: 'Connected', demo: 'DEMO' }[next];
  const idle = next === 'off';
  $('connect').hidden = !idle;
  $('demo').hidden = !idle;
  $('token').hidden = !idle;
  $('disconnect').hidden = idle;
  $('arm').disabled = next !== 'on' && next !== 'demo';
  $('hold').disabled = $('arm').disabled;
}

function ended() {
  link = null;
  telemetry = null;
  mapper.interlock();
  repeater = new DriveRepeater();
  letSleep();
  setMode('off');
}

async function connect(demo) {
  if (link) return;
  const token = $('token').value.trim();
  if (!demo) {
    if (!bleAvailable()) {
      notice('This browser has no Web Bluetooth. Use Chrome on Android, over HTTPS.');
      return;
    }
    if (!token) {
      notice('Enter the robot token first.');
      return;
    }
    storage((s) => s.setItem(TOKEN_KEY, token));
  }
  notice('');
  const attempt = new RobotLink({
    open: demo ? openDemo : openBle,
    token: demo ? 'demo' : token,
    onLine: (line) => {
      if (link === attempt) received(line);
    },
    onClose: (reason) => {
      if (link !== attempt) return;
      addMessage(`page: ${reason}`, true);
      if (reason !== 'disconnected') {
        notice(`Link ended: ${reason}. If the robot is still running, use its button.`);
      }
      ended();
    },
  });
  link = attempt;
  setMode('busy');
  hold = { wanted: false, confirmed: null };
  try {
    await attempt.start();
  } catch (error) {
    if (link !== attempt) return;
    const cancelled = error.name === 'NotFoundError';
    notice(cancelled ? 'No device chosen.' : `Could not connect: ${error.message}`);
    ended();
    return;
  }
  if (link !== attempt) return;
  mapper.interlock();
  repeater = new DriveRepeater();
  setMode(demo ? 'demo' : 'on');
  addMessage(demo ? 'page: demo robot, nothing real moves' : 'page: connected', true);
  keepAwake();
}

async function disconnect() {
  const current = link;
  if (!current) return;
  if (!current.ready) {
    // Still connecting.
    current.closed = true;
    ended();
    return;
  }
  mapper.interlock();
  sendDrive(null);
  await current.disconnect();
}

function received(line) {
  if (line.type === 'telemetry') {
    telemetry = line.data;
    telemetryAt = performance.now();
  } else if (line.type === 'message') {
    addMessage(line.text);
    const held = holdFromMessage(line.text);
    if (held !== null) hold = { wanted: held, confirmed: held };
    if (/^# rejected: hold/.test(line.text)) hold.wanted = hold.confirmed ?? false;
    if (line.text === '# rejected: auth') notice('The robot rejected the token.');
  }
}

// Commands.

function stop() {
  mapper.interlock();
  if (link?.stop()) {
    addMessage('page: sent stop', true);
  } else {
    notice('Not connected, so stop was not sent. Use the button on the robot.');
  }
}

function arm() {
  if (link?.session()) addMessage('page: sent session', true);
  else notice('Not connected.');
}

function toggleHold() {
  const wanted = !hold.wanted;
  if (link?.hold(wanted)) {
    hold.wanted = wanted;
    addMessage(`page: sent hold ${wanted ? 'on' : 'off'}`, true);
  } else {
    notice('Not connected.');
  }
}

const ACTIONS = { stop, session: arm, toggleHold };

// Gamepad polling. Timers rather than animation frames, so that it does not
// depend on rendering.

function pageActive() {
  return !document.hidden && document.hasFocus();
}

function sendDrive(drive) {
  const line = repeater.update(performance.now(), drive);
  if (line) link?.drive(line);
}

function poll() {
  pad = readPad(choosePad(navigator.getGamepads?.()));
  const { actions, drive } = mapper.update(pad, settings);
  const active = pageActive();
  if (!active) mapper.interlock();
  for (const action of actions) {
    if (active || action === 'stop') ACTIONS[action]();
  }
  // A stop in this very sample ends driving too.
  const motion = active && !actions.includes('stop') ? drive : null;
  sendDrive(motion);
  showDrive(motion);
}

function halt() {
  mapper.reset();
  sendDrive(null);
  showDrive(null);
}

// Display.

function showDrive(drive) {
  const element = $('drive-state');
  element.classList.toggle('on', Boolean(drive));
  let text = 'RT forward, LT back, left stick turns';
  if (drive) text = 'DRIVING';
  else if (pad && !pad.standard && !settings.allowNonStandard) text = 'Driving blocked: unknown mapping';
  else if (pad && !mapper.released) text = 'Release triggers and stick first';
  element.textContent = text;
  const preview = drive ?? (pad ? padCommand(pad, settings) : null);
  $('preview').textContent = preview
    ? `${drive ? 'sending' : 'controls'}: ${driveLine(preview.speed, preview.turn)}`
    : '-';
}

let shownPad = '';

function renderPad() {
  const key = pad ? `${pad.index} ${pad.id} ${pad.buttons.length}` : '';
  if (key !== shownPad) {
    shownPad = key;
    $('pad-name').textContent = pad
      ? `${pad.id} (mapping: ${pad.standard ? 'standard' : 'NOT standard'})`
      : 'No gamepad. Press a button on it.';
    $('buttons').replaceChildren(...(pad?.buttons ?? []).map((_, i) => {
      const chip = document.createElement('span');
      chip.textContent = `${i} ${BUTTON_NAMES[i] ?? ''}`.trim();
      return chip;
    }));
  }
  $('nonstandard-label').hidden = !pad || pad.standard;
  Array.from($('buttons').children).forEach((chip, i) => {
    chip.classList.toggle('down', Boolean(pad?.buttons[i]));
    // Triggers are analog: show how far they are pressed.
    if (i === BUTTON.LT || i === BUTTON.RT) {
      chip.textContent = `${i} ${BUTTON_NAMES[i]} ${(pad?.values[i] ?? 0).toFixed(2)}`;
    }
  });
  $('axes').textContent = (pad?.axes ?? []).map((v, i) => `${i}:${v.toFixed(2)}`).join('  ');
  const dot = (id, x, y) => {
    const element = $(id);
    element.style.left = `${50 + 40 * (pad?.axes[x] ?? 0)}%`;
    element.style.top = `${50 + 40 * (pad?.axes[y] ?? 0)}%`;
  };
  dot('left-dot', AXIS.LEFT_X, AXIS.LEFT_Y);
  dot('right-dot', AXIS.RIGHT_X, AXIS.RIGHT_Y);
}

function show(id, value, digits, unit) {
  $(id).textContent = value === null || value === undefined ? '-' : `${value.toFixed(digits)} ${unit}`;
}

function renderRobot() {
  const stale = telemetry && performance.now() - telemetryAt > STALE_MS;
  const data = stale ? null : telemetry;
  const state = $('state');
  state.className = `state ${data?.state ?? 'unknown'}`;
  state.textContent = data?.state ?? (stale ? 'No telemetry' : 'No data');
  show('angle', data?.angle, 1, 'deg');
  show('speed', data?.speed_mps, 2, 'm/s');
  show('trim', data?.trim, 1, 'deg');
  show('position', data?.position_m, 2, 'm');
  show('duty', data?.duty, 2, '');
  show('max-dt', data?.max_dt_ms, 1, 'ms');
  const number = (v) => (v === null || v === undefined ? '-' : v.toFixed(2));
  $('driving').textContent = data ? `${number(data.drive_mps)} / ${number(data.turn_mps)} m/s` : '-';
  const lean = (v) => `rotate(${Math.max(-90, Math.min(90, v ?? 0))})`;
  $('body').setAttribute('transform', lean(data?.angle));
  $('balance-mark').setAttribute('transform', lean(data?.trim));
  let held = '-';
  if (link) {
    held = hold.wanted ? 'on' : 'off';
    if (hold.confirmed === null) held += hold.wanted ? ' (sent)' : ' (assumed)';
    else if (hold.confirmed !== hold.wanted) held += ' (sent)';
  }
  $('hold-state').textContent = held;
}

function render() {
  renderPad();
  renderRobot();
  requestAnimationFrame(render);
}

// Wiring.

function slider(id, key) {
  const input = $(id);
  const update = () => {
    settings[key] = Number(input.value);
    $(`${id}-value`).textContent = `${settings[key].toFixed(2)} m/s`;
  };
  input.value = String(DEFAULTS[key]);
  input.addEventListener('input', update);
  update();
}

/**
 * Arm and hold ignore clicks made without a pointer, in case a gamepad button
 * is also delivered as a key press to a focused button.
 */
function pointerOnly(id, action) {
  $(id).addEventListener('click', (event) => {
    event.currentTarget.blur();
    if (event.detail !== 0) action();
  });
}

$('token').value = storage((s) => s.getItem(TOKEN_KEY)) ?? '';
$('token').addEventListener('input', () => {
  const token = $('token').value.trim();
  storage((s) => (token ? s.setItem(TOKEN_KEY, token) : s.removeItem(TOKEN_KEY)));
});
$('connect').addEventListener('click', () => connect(false));
$('demo').addEventListener('click', () => connect(true));
$('disconnect').addEventListener('click', disconnect);
$('fullscreen').addEventListener('click', async () => {
  try {
    if (document.fullscreenElement) {
      await document.exitFullscreen();
    } else {
      await document.documentElement.requestFullscreen();
      await screen.orientation?.lock?.('landscape').catch(() => {});
    }
  } catch (error) {
    notice(`Full screen failed: ${error.message}`);
  }
});

// Stop acts as soon as it is touched; the click covers keyboards.
$('stop').addEventListener('pointerdown', stop);
$('stop').addEventListener('click', (event) => {
  event.currentTarget.blur();
  if (event.detail === 0) stop();
});
pointerOnly('arm', arm);
pointerOnly('hold', toggleHold);
$('notice').addEventListener('click', () => notice(''));

slider('max-speed', 'maxSpeed');
slider('max-turn', 'maxTurn');
$('nonstandard').addEventListener('change', (event) => {
  settings.allowNonStandard = event.target.checked;
  mapper.interlock();
});

document.addEventListener('visibilitychange', () => {
  halt();
  if (!document.hidden) keepAwake();
});
window.addEventListener('blur', () => {
  mapper.interlock();
  sendDrive(null);
});
window.addEventListener('gamepadconnected', (event) => {
  addMessage(`page: gamepad connected: ${event.gamepad.id}`, true);
});
window.addEventListener('gamepaddisconnected', () => {
  addMessage('page: gamepad disconnected', true);
  halt();
  poll();
});

setMode('off');
if (!bleAvailable()) notice('No Web Bluetooth in this browser. The demo and gamepad view still work.');
setInterval(poll, POLL_MS);
requestAnimationFrame(render);
