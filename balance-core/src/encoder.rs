//! Quadrature decoding that rejects impossible transitions.

/// Count change for each `(previous << 2) | current` state pair, where a state
/// is `(a << 1) | b`.
const STEPS: [i8; 16] = [0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0];

/// Count change between two `(a << 1) | b` states. `None` means both channels
/// changed at once.
pub fn step(previous: u8, next: u8) -> Option<i8> {
    if previous == next {
        return Some(0);
    }
    Some(STEPS[usize::from((previous << 2) | next)]).filter(|s| *s != 0)
}

pub fn encode(a: bool, b: bool) -> u8 {
    (u8::from(a) << 1) | u8::from(b)
}

#[derive(Default)]
pub struct Quadrature {
    state: u8,
    pub position: i32,
    /// Valid transitions.
    pub edges: u32,
    /// Transitions where both channels changed at once.
    pub invalid: u32,
}

impl Quadrature {
    pub fn new(a: bool, b: bool) -> Self {
        Self {
            state: encode(a, b),
            ..Self::default()
        }
    }

    pub fn update(&mut self, a: bool, b: bool) {
        let next = encode(a, b);
        if next == self.state {
            return;
        }
        match step(self.state, next) {
            Some(change) => {
                self.edges += 1;
                self.position += i32::from(change);
            }
            None => self.invalid += 1,
        }
        self.state = next;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_both_directions_and_cancels_bounce() {
        let mut q = Quadrature::new(false, false);
        for (a, b) in [(true, false), (true, true), (false, true), (false, false)] {
            q.update(a, b);
        }
        assert_eq!(q.position, 4);
        for (a, b) in [(false, true), (false, false), (false, true), (false, false)] {
            q.update(a, b);
        }
        assert_eq!(q.position, 4);
        q.update(true, true);
        assert_eq!(q.invalid, 1);
    }
}
