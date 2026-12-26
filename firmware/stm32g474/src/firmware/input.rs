use super::*;

/// Symmetric debounce for the charger-detect input. Both edges require
/// the same stable-count so a bouncing connector cannot generate
/// contradictory commands; only the debounced level ever reaches the
/// engine.
pub(crate) struct Debouncer {
    stable_count: u8,
    level: bool,
}

impl Debouncer {
    pub(crate) const fn new() -> Self {
        Self {
            stable_count: 0,
            level: false,
        }
    }

    /// Feeds one raw sample; returns `Some(level)` only when the
    /// debounced level actually changes.
    pub(crate) fn update(&mut self, raw: bool) -> Option<bool> {
        if raw == self.level {
            self.stable_count = 0;
            return None;
        }
        self.stable_count += 1;
        if self.stable_count >= board::CHARGER_DETECT_DEBOUNCE_TICKS {
            self.level = raw;
            self.stable_count = 0;
            Some(raw)
        } else {
            None
        }
    }
}
