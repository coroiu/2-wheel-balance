//! Output lines for a slow link that carries limited pieces, such as Bluetooth
//! LE notifications. Messages (lines starting with `#`) are all delivered.
//! Telemetry rows are thinned out, and only the newest one waits. A line that
//! has been started is always finished before the next.

use std::collections::VecDeque;

/// Shortest time between telemetry rows. Rows arriving every 20 ms come out at
/// about 17 a second.
pub const ROW_INTERVAL_MS: u64 = 55;
/// Only a link that has all but stopped gets this far behind. The oldest
/// message is then given up to bound memory.
pub const MAX_MESSAGES: usize = 64;

#[derive(Default)]
pub struct Outbox {
    messages: VecDeque<String>,
    row: Option<String>,
    /// The line being sent, with its newline.
    current: Vec<u8>,
    sent: usize,
    next_row_ms: u64,
}

impl Outbox {
    pub fn push(&mut self, line: &str, now_ms: u64) {
        if line.starts_with('#') {
            if self.messages.len() >= MAX_MESSAGES {
                self.messages.pop_front();
            }
            self.messages.push_back(line.to_owned());
        } else if now_ms >= self.next_row_ms {
            self.next_row_ms = now_ms + ROW_INTERVAL_MS;
            self.row = Some(line.to_owned());
        } else if self.row.is_some() {
            // The one waiting is stale by now.
            self.row = Some(line.to_owned());
        }
    }

    /// The next piece to send, at most `size` bytes. It stays the same until
    /// `advance` reports it as sent.
    pub fn piece(&mut self, size: usize) -> Option<&[u8]> {
        if self.sent >= self.current.len() {
            let line = self.messages.pop_front().or_else(|| self.row.take())?;
            self.current = line.into_bytes();
            self.current.push(b'\n');
            self.sent = 0;
        }
        let end = self.current.len().min(self.sent + size.max(1));
        Some(&self.current[self.sent..end])
    }

    pub fn advance(&mut self, bytes: usize) {
        self.sent = (self.sent + bytes).min(self.current.len());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn send(outbox: &mut Outbox, size: usize) -> Option<String> {
        let piece = outbox.piece(size)?.to_vec();
        assert!(piece.len() <= size);
        outbox.advance(piece.len());
        Some(String::from_utf8(piece).unwrap())
    }

    fn drain(outbox: &mut Outbox, size: usize) -> String {
        std::iter::from_fn(|| send(outbox, size)).collect()
    }

    #[test]
    fn splits_lines_in_order() {
        let mut o = Outbox::default();
        let row = "Running,1.23,-4.56,0.100,0.200,4.30,0.050,0.120,5.10,0.000,0.000";
        o.push("# ok: session", 0);
        o.push(row, 0);
        assert_eq!(drain(&mut o, 20), format!("# ok: session\n{row}\n"));
        o.push(row, 1000);
        assert_eq!(send(&mut o, 244), Some(format!("{row}\n")));
        assert_eq!(send(&mut o, 244), None);
    }

    #[test]
    fn retries_the_same_piece() {
        let mut o = Outbox::default();
        o.push("# version abc", 0);
        let first = o.piece(5).unwrap().to_vec();
        assert_eq!(o.piece(5).unwrap(), first);
        assert_eq!(drain(&mut o, 5), "# version abc\n");
    }

    #[test]
    fn messages_wait_for_a_started_row_then_go_first() {
        let mut o = Outbox::default();
        o.push("Running,1", 0);
        assert_eq!(send(&mut o, 4), Some("Runn".into()));
        o.push("Running,2", 100);
        o.push("# a", 100);
        o.push("# b", 100);
        assert_eq!(drain(&mut o, 4), "ing,1\n# a\n# b\nRunning,2\n");
    }

    #[test]
    fn drops_whole_rows_when_behind_but_no_messages() {
        let mut o = Outbox::default();
        for i in 0..50u64 {
            o.push(&format!("Running,{i}"), i * 20);
            if i % 10 == 0 {
                o.push(&format!("# {i}"), i * 20);
            }
        }
        assert_eq!(
            drain(&mut o, 20),
            "# 0\n# 10\n# 20\n# 30\n# 40\nRunning,49\n"
        );
    }

    #[test]
    fn thins_out_rows_on_a_fast_link() {
        let mut o = Outbox::default();
        let mut rows = 0;
        for i in 0..500u64 {
            // 50 rows a second for ten seconds.
            o.push("Running,0", i * 20);
            rows += drain(&mut o, 244).lines().count();
        }
        assert!((100..=200).contains(&rows), "{rows}");
    }

    #[test]
    fn bounds_memory_on_a_stuck_link() {
        let mut o = Outbox::default();
        for i in 0..1000 {
            o.push(&format!("# {i}"), 0);
        }
        let out = drain(&mut o, 244);
        assert_eq!(out.lines().count(), MAX_MESSAGES);
        assert!(out.ends_with("# 999\n"));
    }
}
