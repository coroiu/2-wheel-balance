// Parsing of the lines the robot sends.

export const STATES = ['Disarmed', 'Waiting', 'Running'];

export const COLUMNS = [
  'state', 'angle', 'rate', 'target_mps', 'duty', 'trim', 'speed_mps',
  'position_m', 'max_dt_ms', 'drive_mps', 'turn_mps',
];

/**
 * Returns {type: 'message', text} for `#` lines,
 * {type: 'telemetry', data} for CSV rows (missing or unreadable columns are
 * null, extra ones ignored), {type: 'header'} for the column names and
 * {type: 'other', text} for anything else.
 */
export function parseLine(line) {
  const text = line.trim();
  if (text.startsWith('#')) return { type: 'message', text };
  const fields = text.split(',').map((f) => f.trim());
  if (fields[0] === 'state') return { type: 'header' };
  if (!STATES.includes(fields[0]) || fields.length < 2) return { type: 'other', text };
  const data = { state: fields[0] };
  COLUMNS.slice(1).forEach((name, i) => {
    const field = fields[i + 1];
    const value = field === undefined || field === '' ? NaN : Number(field);
    data[name] = Number.isFinite(value) ? value : null;
  });
  return { type: 'telemetry', data };
}

/** What a `#` message says about position holding: true, false or null. */
export function holdFromMessage(text) {
  const match = /^# ok: hold (on|off)$/.exec(text);
  return match ? match[1] === 'on' : null;
}
