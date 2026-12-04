//! Rules for a remote control connection that carries newline-terminated lines
//! in arbitrary pieces, as Bluetooth LE does: reassembly, authentication, the
//! heartbeat and what happens when a client is lost. The protocol is described
//! in `web/README.md`. Times are milliseconds on any steady clock.

use std::collections::VecDeque;

/// A client that has not completed a line for this long is lost.
pub const SILENCE_MS: u64 = 2000;
/// Time from connecting to a correct `auth`. Longer than the silence limit
/// because the client still has to discover services.
pub const AUTH_DEADLINE_MS: u64 = 10_000;
/// Longest accepted line, without its newline. Longer ones are dropped whole.
pub const MAX_LINE: usize = 160;
/// Commands waiting for the control loop.
pub const MAX_COMMANDS: usize = 16;

const STOP: &str = "stop";

/// Whether a command arms the robot, so that losing its sender must stop it.
pub fn arms(line: &str) -> bool {
    line == "arm" || line.split_whitespace().next() == Some("session")
}

/// Joins pieces back into lines.
#[derive(Default)]
pub struct LineBuffer {
    partial: Vec<u8>,
    /// The current line is too long: skip to its end.
    overlong: bool,
}

impl LineBuffer {
    /// Calls `line` for every line these bytes complete, without its line ending.
    /// Empty lines are skipped.
    pub fn push(&mut self, bytes: &[u8], mut line: impl FnMut(&str)) {
        for &byte in bytes {
            if byte != b'\n' {
                // One extra byte leaves room for a carriage return.
                if self.partial.len() > MAX_LINE {
                    self.overlong = true;
                } else {
                    self.partial.push(byte);
                }
                continue;
            }
            let text = self.partial.strip_suffix(b"\r").unwrap_or(&self.partial);
            if !self.overlong && text.len() <= MAX_LINE {
                let text = String::from_utf8_lossy(text);
                let text = text.trim();
                if !text.is_empty() {
                    line(text);
                }
            }
            self.partial.clear();
            self.overlong = false;
        }
    }
}

/// Commands on their way to the control loop. Bounded, and a `stop` always
/// gets in: when full, it replaces everything waiting.
#[derive(Default)]
pub struct Commands {
    waiting: VecDeque<String>,
}

impl Commands {
    pub fn push(&mut self, line: &str) {
        if self.waiting.len() >= MAX_COMMANDS {
            if line != STOP {
                return;
            }
            self.waiting.clear();
        }
        self.waiting.push_back(line.to_owned());
    }

    pub fn front(&self) -> Option<&str> {
        self.waiting.front().map(String::as_str)
    }

    /// Removes the front command, once it has been handed over.
    pub fn pop(&mut self) {
        self.waiting.pop_front();
    }

    pub fn is_empty(&self) -> bool {
        self.waiting.is_empty()
    }
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum Event {
    /// The client may now command the robot and receive its output.
    Authenticated,
    /// Wrong token: say so and disconnect. Nothing more is accepted.
    Rejected,
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
enum Phase {
    Unauthenticated,
    Authenticated,
    Closed,
}

/// One connection, from connect to disconnect.
pub struct Session {
    lines: LineBuffer,
    phase: Phase,
    /// This connection sent `arm` or `session`.
    armed: bool,
    /// When the connection opened or, once authenticated, last sent a line.
    heard_ms: u64,
}

impl Session {
    pub fn new(now_ms: u64) -> Self {
        Self {
            lines: LineBuffer::default(),
            phase: Phase::Unauthenticated,
            armed: false,
            heard_ms: now_ms,
        }
    }

    pub fn is_authenticated(&self) -> bool {
        self.phase == Phase::Authenticated
    }

    /// Takes received bytes. Commands from an authenticated client are queued.
    pub fn receive(
        &mut self,
        bytes: &[u8],
        token: &str,
        now_ms: u64,
        commands: &mut Commands,
    ) -> Option<Event> {
        let mut event = None;
        let Self {
            lines,
            phase,
            armed,
            heard_ms,
        } = self;
        lines.push(bytes, |line| {
            let mut words = line.splitn(2, ' ');
            let is_auth = words.next() == Some("auth");
            match *phase {
                Phase::Unauthenticated if is_auth => {
                    if !token.is_empty() && words.next() == Some(token) {
                        *phase = Phase::Authenticated;
                        *heard_ms = now_ms;
                        event = Some(Event::Authenticated);
                    } else {
                        *phase = Phase::Closed;
                        event = Some(Event::Rejected);
                    }
                }
                Phase::Authenticated => {
                    *heard_ms = now_ms;
                    // `auth` is never passed on: replies would echo the token.
                    if !is_auth && line != "ping" {
                        *armed |= arms(line);
                        commands.push(line);
                    }
                }
                Phase::Unauthenticated | Phase::Closed => {}
            }
        });
        event
    }

    /// Whether the client has been silent for too long and should be dropped.
    pub fn is_expired(&self, now_ms: u64) -> bool {
        let limit = match self.phase {
            Phase::Unauthenticated => AUTH_DEADLINE_MS,
            Phase::Authenticated => SILENCE_MS,
            Phase::Closed => return false,
        };
        now_ms.saturating_sub(self.heard_ms) >= limit
    }

    /// The client is gone, by disconnecting or by silence. Stops the robot if
    /// this connection armed it. Safe to call more than once.
    pub fn end(&mut self, commands: &mut Commands) {
        self.phase = Phase::Closed;
        if std::mem::take(&mut self.armed) {
            commands.push(STOP);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TOKEN: &str = "secret";

    fn lines(buffer: &mut LineBuffer, bytes: &[u8]) -> Vec<String> {
        let mut out = Vec::new();
        buffer.push(bytes, |line| out.push(line.to_owned()));
        out
    }

    fn drain(commands: &mut Commands) -> Vec<String> {
        let mut out = Vec::new();
        while let Some(line) = commands.front() {
            out.push(line.to_owned());
            commands.pop();
        }
        out
    }

    fn authenticated(commands: &mut Commands) -> Session {
        let mut session = Session::new(0);
        assert_eq!(
            session.receive(b"auth secret\n", TOKEN, 0, commands),
            Some(Event::Authenticated)
        );
        session
    }

    #[test]
    fn joins_split_and_joined_pieces() {
        let mut b = LineBuffer::default();
        assert!(lines(&mut b, b"dri").is_empty());
        assert_eq!(
            lines(&mut b, b"ve 0 0\r\n\n\r\nping\nst"),
            ["drive 0 0", "ping"]
        );
        assert_eq!(lines(&mut b, b"op\n"), ["stop"]);
    }

    #[test]
    fn accepts_long_lines_and_drops_overlong_ones_whole() {
        let mut b = LineBuffer::default();
        for length in [128, MAX_LINE] {
            let text = "x".repeat(length);
            assert_eq!(
                lines(&mut b, format!("{text}\r\n").as_bytes()),
                [text.as_str()]
            );
        }
        for length in [MAX_LINE + 1, MAX_LINE + 2, 5000] {
            let text = "x".repeat(length);
            assert_eq!(
                lines(&mut b, format!("{text}\nping\n").as_bytes()),
                ["ping"]
            );
        }
    }

    #[test]
    fn ignores_everything_before_auth() {
        let mut c = Commands::default();
        let mut s = Session::new(0);
        assert_eq!(s.receive(b"session\nstop\n\n", TOKEN, 0, &mut c), None);
        assert!(c.is_empty() && !s.is_authenticated());
        // In 20-byte pieces, as a client starts out.
        assert_eq!(s.receive(b"auth se", TOKEN, 0, &mut c), None);
        assert_eq!(
            s.receive(b"cret\nsession\n", TOKEN, 0, &mut c),
            Some(Event::Authenticated)
        );
        assert_eq!(drain(&mut c), ["session"]);
    }

    #[test]
    fn wrong_token_closes_the_connection() {
        for attempt in ["auth wrong\n", "auth\n", "auth secret2\n", "auth  secret\n"] {
            let mut c = Commands::default();
            let mut s = Session::new(0);
            assert_eq!(
                s.receive(attempt.as_bytes(), TOKEN, 0, &mut c),
                Some(Event::Rejected),
                "{attempt}"
            );
            assert_eq!(s.receive(b"auth secret\nsession\n", TOKEN, 0, &mut c), None);
            assert!(c.is_empty() && !s.is_authenticated());
        }
        let mut s = Session::new(0);
        assert_eq!(
            s.receive(b"auth \n", "", 0, &mut Commands::default()),
            Some(Event::Rejected)
        );
    }

    #[test]
    fn never_passes_on_pings_or_tokens() {
        let mut c = Commands::default();
        let mut s = authenticated(&mut c);
        s.receive(b"ping\nauth secret\nauth\nhold on\n", TOKEN, 0, &mut c);
        assert_eq!(drain(&mut c), ["hold on"]);
    }

    #[test]
    fn silence_expires() {
        let mut c = Commands::default();
        let s = Session::new(100);
        assert!(!s.is_expired(100 + AUTH_DEADLINE_MS - 1));
        assert!(s.is_expired(100 + AUTH_DEADLINE_MS));
        let mut s = authenticated(&mut c);
        s.receive(b"ping\n", TOKEN, 1500, &mut c);
        // Neither half a line nor an empty one is a sign of life.
        s.receive(b"\r\n\npi", TOKEN, 3000, &mut c);
        assert!(!s.is_expired(3499));
        assert!(s.is_expired(3500));
    }

    #[test]
    fn losing_a_client_stops_only_what_it_armed() {
        for (sent, stops) in [
            ("ping\ndrive 0.1 0\nhold on\n", false),
            ("session\n", true),
            ("session 30\n", true),
            ("arm\n", true),
        ] {
            let mut c = Commands::default();
            let mut s = authenticated(&mut c);
            s.receive(sent.as_bytes(), TOKEN, 0, &mut c);
            drain(&mut c);
            s.end(&mut c);
            s.end(&mut c);
            let expected: &[&str] = if stops { &["stop"] } else { &[] };
            assert_eq!(drain(&mut c), expected, "{sent}");
            // Nothing is accepted afterwards.
            s.receive(b"session\n", TOKEN, 0, &mut c);
            assert!(c.is_empty());
        }
    }

    #[test]
    fn goodbye_stop_survives_the_disconnect() {
        let mut c = Commands::default();
        let mut s = authenticated(&mut c);
        s.receive(b"session\nstop\n", TOKEN, 0, &mut c);
        s.end(&mut c);
        assert_eq!(drain(&mut c), ["session", "stop", "stop"]);
    }

    #[test]
    fn a_stop_is_never_dropped() {
        let mut c = Commands::default();
        let mut s = authenticated(&mut c);
        s.receive(b"session\n", TOKEN, 0, &mut c);
        for _ in 0..100 {
            s.receive(b"drive 0.1 0\n", TOKEN, 0, &mut c);
        }
        s.end(&mut c);
        assert_eq!(drain(&mut c), ["stop"]);
        let mut s = authenticated(&mut c);
        for _ in 0..100 {
            s.receive(b"hold on\n", TOKEN, 0, &mut c);
        }
        s.receive(b"stop\n", TOKEN, 0, &mut c);
        assert_eq!(drain(&mut c), ["stop"]);
    }
}
