# Web remote

A static page for driving the robot from Chrome on Android over Web Bluetooth,
with a gamepad read through the Gamepad API (made for a GameSir G8+). No build
step and no dependencies. Pushes to `rust-rewrite` or `main` that touch `web/`
are tested and published to GitHub Pages by `.github/workflows/pages.yml`.

```bash
cd web
node --test                    # tests
python3 -m http.server 8000    # then open http://localhost:8000
```

Web Bluetooth needs HTTPS or `localhost`. **Demo** runs a pretend robot, and the
gamepad view works without any connection.

## Controls

| Gamepad            | Screen       | Effect                                    |
|--------------------|--------------|-------------------------------------------|
| right trigger      |              | drive forward, proportionally             |
| left trigger       |              | reverse, proportionally                   |
| left stick sides   |              | turn                                      |
| A                  | Arm          | `session`                                 |
| B                  | STOP         | `stop`                                    |
| Y                  | Hold         | toggle position hold                      |

Maximum speed starts at 0.5 m/s on every visit (up to 1.3), turning at
0.15 m/s (up to 0.4). The stick
dead zone is 0.12, the trigger dead zone 0.05. Press a button on the gamepad to
make the browser show it, and check the live view against this table: indices are
those of the standard mapping (A 0, B 1, Y 3, left trigger 6, right trigger 7;
left stick X axis 0). Pads with another mapping can only stop unless explicitly
allowed.

There is no separate enable button. Driving ends, with one zero, when the
triggers are released and the stick is centred, the page is hidden or loses
focus, the gamepad disconnects, or stop is pressed. After an interruption both
have to be seen neutral before anything moves again. None of that disarms the
robot, which keeps balancing; only B and STOP do. If Chrome throttles the timers
of a hidden page so far that pings stop, the robot's 2 s timeout applies.

The token is saved in `localStorage` as it is typed and filled in on the next
visit. Every page on the same origin can
read it, including other GitHub Pages sites of the same account.

## Protocol

This is what the page does and what the firmware has to implement.

### Bluetooth LE

Nordic UART Service. The robot advertises the name `danky` (the page filters on
the name only, so it must be in the advertisement or scan response).

| UUID                                   | Use                                   |
|----------------------------------------|---------------------------------------|
| `6e400001-b5a3-f393-e0a9-e50e24dcca9e` | service                               |
| `6e400002-b5a3-f393-e0a9-e50e24dcca9e` | page writes (write with response; without response is used only if that is all there is) |
| `6e400003-b5a3-f393-e0a9-e50e24dcca9e` | robot notifies                        |

No pairing or bonding is expected.

### Framing

UTF-8 text lines ending in `\n`, both ways. Writes and notifications may split
or join lines, so both ends buffer until the newline. The robot should accept a
trailing `\r`, ignore empty lines, accept lines of at least 128 bytes, and clear
its buffer on every new connection.

- The page writes at most 20 bytes at a time until it receives a notification
  longer than 20 bytes, which proves a larger MTU; it then writes up to the
  length of the longest one seen (at most 244). A robot that always notifies in
  20-byte pieces therefore always gets 20-byte writes. In practice only `auth`
  needs more than one write.
- Notifications must fit the negotiated MTU: split lines as needed, in order.
- One write is outstanding at a time. Only the latest `drive` and `ping` are
  kept while waiting, and a non-zero `drive` older than 300 ms is dropped.
- `stop` goes ahead of everything except `auth`, and discards queued `session`,
  `hold` and `drive` lines. A failed write of it is retried.
- After a failed write the page sends an extra `\n` before the next line, so a
  cut-off line may arrive as a line of its own (and be rejected).
- A write that takes over 2.5 s, or three failures in a row, makes the page
  disconnect.

### Page to robot

| Line                     | Meaning                                              |
|--------------------------|------------------------------------------------------|
| `auth <token>`           | first line of every connection                       |
| `ping`                   | every 500 ms; no reply                               |
| `session`                | arm, re-arming after falls, without time limit       |
| `stop`                   | disarm                                               |
| `hold on`, `hold off`    | return to position after pushes; off at startup      |
| `drive <speed> <turn>`   | m/s; no reply                                        |

`drive`: speed is positive forward (limit 1.3), turn positive to the right
(limit 0.4). Values have three decimals, except that zero is sent as
`drive 0 0`; the longest line, `drive -1.300 -0.400\n`, is 20 bytes. It is sent
every 50 ms while a trigger is pressed or the stick is turned, then
`drive 0 0` once, without a write response except for that zero. The robot
lapses a request after 0.4 s.

### Required of the robot

- Ignore everything until a correct `auth`. On a wrong token, send
  `# rejected: auth` and disconnect. Do not send telemetry before `auth`, and
  never echo the token. A reply to a correct `auth` is optional.
- Treat 2 s without any line as a lost client, and a disconnection likewise: if
  this client sent `session` (or `arm`) on this connection, stop. Otherwise
  leave a session started with the button alone. Dropping the connection on
  silence, as over Wi-Fi, is fine. The queued `stop` must not be lost.
- Reply `# ok: <line>` or `# rejected: <line>` to `session`, `stop` and
  `hold ...`. The page learns the hold state only from `# ok: hold on` and
  `# ok: hold off`; until then it assumes off.

When the user disconnects from the page, it first sends `stop` if it armed the
robot since its last `stop`.

### Robot to page

Lines starting with `#` are messages and are listed on the page. Telemetry is
CSV:

    state,angle,rate,target_mps,duty,trim,speed_mps,position_m,max_dt_ms,drive_mps,turn_mps

`state` is `Disarmed`, `Waiting` (armed, waiting to be held upright) or
`Running`. Angles are in degrees. Missing trailing columns show as unknown and
extra ones are ignored; a row needs at least the state and one more column. The
header row may be sent and is ignored, as are other lines.

The page shows "No telemetry" after 1 s without a row, so send at least a few a
second. The Wi-Fi rate of 50 rows a second (about 4 kB/s) is more than the page
needs and may be more than the link carries, especially at the default MTU:
10 to 20 a second is enough. Drop whole rows when the link is behind rather than
queueing them, but do not drop `#` lines, and never part of a line.
