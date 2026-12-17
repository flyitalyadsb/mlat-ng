//! Known clock edges for GPS-timed receivers (`--abs-time`, off by default).
//!
//! A hardware receiver whose timebase is locked to GPS writes GPS time into
//! its Beast timestamps (types.rs `AbsTime`); the device gateway registry
//! says which receivers do, with each one's 1-sigma error and fixed
//! receive-chain delay (relay/registry.rs). For two of them the clock pair
//! needs no estimating: at one instant s_b - s_a = delay_b - delay_a, with
//! variance sigma_a^2 + sigma_b^2 and no drift. With the flag on, the
//! engine's `edge()` returns that edge for any two receivers whose claims
//! are valid, even when they never heard the same ADS-B aircraft (no clock
//! pair at all): Mode-S-only aircraft over empty areas, and a lower-noise
//! backbone for the receivers around them. Bridges still come from ordinary
//! clock pairs only.
//!
//! Cross-check. GPS-GPS pairs keep their ADS-B clock pair as before. While it
//! is usable and both claims are valid, each sync point it takes compares the
//! pair's predicted theta with the known edge (`PairCheck::observe`): a
//! deviation beyond max(5 sigma, 300 ns) for `SUSPECT_AFTER` points in a row
//! makes the pair suspect, and its known edge is not used until
//! `CLEAR_AFTER` points in a row agree again, or until the declared delays
//! change. A suspect pair does not expire with time and is kept across
//! restarts (next to the survey file). The running mean and spread of the
//! deviation, per pair, are the receive-chain delay calibration read from
//! live traffic (`/abs.json`); they start over when the declared delays move.
//!
//! Boards. A receiver in `BOARD_SUSPECT_PAIRS` suspect pairs, or with at
//! least half of its (at least `BOARD_MIN_CHECKED`) checked pairs suspect,
//! is excluded: no known edge at all, in pairs without aircraft in common
//! too, until none of its pairs is suspect any more or its declared delay
//! changes (`board_suspect`, engine `render_abs`).
//!
//! With the flag off nothing here runs: claims are kept on the receivers but
//! never read, and every output is what it was without them.

/// Deviations beyond this many sigmas count against a known edge...
pub const DEV_SIGMAS: f64 = 5.0;
/// ...and never less than this (seconds): the model's own variance can get
/// small, the delays are calibrated to tens of ns.
pub const DEV_FLOOR: f64 = 300e-9;
/// Consecutive deviating sync points that make a pair suspect.
pub const SUSPECT_AFTER: u32 = 10;
/// Consecutive agreeing sync points that clear it.
pub const CLEAR_AFTER: u32 = 10;
/// A pair's check is forgotten after this long without a comparison (s),
/// unless it is suspect.
pub const KEEP: f64 = 3600.0;
/// Declared delays that moved by more than this (s) start a pair's check
/// over, and clear a suspect pair or board.
pub const EXPECTED_MOVE: f64 = 1e-9;
/// A board in this many suspect pairs is excluded...
pub const BOARD_SUSPECT_PAIRS: usize = 2;
/// ...and so is one with at least half of its checked pairs suspect, from
/// this many checked pairs.
pub const BOARD_MIN_CHECKED: usize = 2;

/// Whether a board with `suspect` suspect pairs out of `checked` is excluded.
pub fn board_suspect(suspect: usize, checked: usize) -> bool {
    suspect >= BOARD_SUSPECT_PAIRS || (suspect > 0 && checked >= BOARD_MIN_CHECKED && 2 * suspect >= checked)
}

/// An excluded board: its declared delay when it was excluded (None: no
/// valid claim then) and since when (wall time).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoardMark {
    pub delay: Option<f64>,
    pub since: f64,
}

/// A member's GPS timing in one group (engine `freeze`): its delay, its
/// variance, and its identity (the coverage id, stable across reconnects).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AbsNode {
    pub delay: f64,
    pub var: f64,
    pub id: u64,
}

/// What one comparison changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    None,
    /// The pair just became suspect.
    Suspect,
    /// The pair is no longer suspect.
    Cleared,
}

/// The cross-check of one GPS-GPS pair, kept by identity: (lower id, higher
/// id), deviations as theta - expected with theta = s_higher - s_lower.
#[derive(Debug, Clone, Default)]
pub struct PairCheck {
    /// Comparisons, and the running mean and sum of squares of the
    /// deviation (Welford), seconds.
    pub n: u64,
    mean: f64,
    m2: f64,
    bad_run: u32,
    good_run: u32,
    pub suspect: bool,
    /// Times it became suspect.
    pub flagged: u64,
    /// The expected edge (delay_higher - delay_lower) this series of
    /// comparisons is judged against; the latest deviation, its sigma, and
    /// wall time.
    pub expected: f64,
    pub dev: f64,
    pub sigma: f64,
    pub updated: f64,
}

impl PairCheck {
    /// The threshold a deviation with this sigma is held to.
    pub fn limit(sigma: f64) -> f64 {
        (DEV_SIGMAS * sigma).max(DEV_FLOOR)
    }

    /// A suspect pair as saved by the last run: judged against `expected`.
    pub fn restored(expected: f64, flagged: u64, now: f64) -> PairCheck {
        PairCheck { suspect: true, expected, flagged, updated: now, ..Default::default() }
    }

    /// Start over for a new expected edge (the declared delays moved): no
    /// comparisons, not suspect. True when it was suspect.
    pub fn rebase(&mut self, expected: f64) -> bool {
        let was = self.suspect;
        (self.n, self.mean, self.m2, self.bad_run, self.good_run, self.suspect) = (0, 0.0, 0.0, 0, 0, false);
        self.expected = expected;
        was
    }

    /// One comparison of the pair's predicted theta with the known edge:
    /// `dev` = theta - `expected`, `sigma` = sqrt(model variance + both
    /// claims' variances). Not a number: ignored.
    pub fn observe(&mut self, dev: f64, sigma: f64, expected: f64, now: f64) -> Change {
        if !(dev.is_finite() && sigma.is_finite() && expected.is_finite()) {
            return Change::None;
        }
        if self.n == 0 && !self.suspect {
            self.expected = expected;
        }
        let rebased = (expected - self.expected).abs() > EXPECTED_MOVE && self.rebase(expected);
        let change = self.compare(dev, sigma, now);
        if rebased && change == Change::None {
            Change::Cleared
        } else {
            change
        }
    }

    fn compare(&mut self, dev: f64, sigma: f64, now: f64) -> Change {
        self.n += 1;
        let d = dev - self.mean;
        self.mean += d / self.n as f64;
        self.m2 += d * (dev - self.mean);
        (self.dev, self.sigma, self.updated) = (dev, sigma, now);
        if dev.abs() > Self::limit(sigma) {
            self.good_run = 0;
            self.bad_run += 1;
            if !self.suspect && self.bad_run >= SUSPECT_AFTER {
                self.suspect = true;
                self.flagged += 1;
                return Change::Suspect;
            }
        } else {
            self.bad_run = 0;
            self.good_run += 1;
            if self.suspect && self.good_run >= CLEAR_AFTER {
                self.suspect = false;
                return Change::Cleared;
            }
        }
        Change::None
    }

    pub fn mean(&self) -> f64 {
        self.mean
    }

    /// Sample standard deviation of the deviation (0 below two comparisons).
    pub fn std(&self) -> f64 {
        if self.n < 2 {
            0.0
        } else {
            (self.m2 / (self.n - 1) as f64).sqrt()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pair_turns_suspect_after_a_run_and_clears_after_another() {
        let mut c = PairCheck::default();
        let sigma = 40e-9;
        // Within max(5 sigma, 300 ns): fine, however long.
        for i in 0..30 {
            assert_eq!(c.observe(250e-9, sigma, 0.0, i as f64), Change::None);
        }
        // Nine deviations, one good one, nine more: never ten in a row.
        for i in 0..9 {
            assert_eq!(c.observe(1e-6, sigma, 0.0, 100.0 + i as f64), Change::None);
        }
        c.observe(0.0, sigma, 0.0, 110.0);
        for i in 0..9 {
            assert_eq!(c.observe(-1e-6, sigma, 0.0, 120.0 + i as f64), Change::None);
        }
        assert!(!c.suspect);
        assert_eq!(c.observe(-1e-6, sigma, 0.0, 130.0), Change::Suspect);
        assert!(c.suspect && c.flagged == 1);
        // Still suspect while it deviates; nine good ones are not enough.
        for i in 0..9 {
            assert_eq!(c.observe(10e-9, sigma, 0.0, 140.0 + i as f64), Change::None);
        }
        assert!(c.suspect);
        assert_eq!(c.observe(10e-9, sigma, 0.0, 150.0), Change::Cleared);
        assert!(!c.suspect && c.flagged == 1);
    }

    #[test]
    fn the_limit_scales_with_sigma_above_its_floor() {
        assert_eq!(PairCheck::limit(10e-9), DEV_FLOOR);
        assert!((PairCheck::limit(100e-9) - 500e-9).abs() < 1e-18);
        let mut c = PairCheck::default();
        for i in 0..SUSPECT_AFTER {
            c.observe(450e-9, 100e-9, 0.0, i as f64);
        }
        assert!(!c.suspect, "450 ns is within 5 x 100 ns");
    }

    #[test]
    fn mean_and_spread_are_the_deviations() {
        let mut c = PairCheck::default();
        for (i, d) in [10e-9, 20e-9, 30e-9, 40e-9].into_iter().enumerate() {
            c.observe(d, 30e-9, 5e-9, i as f64);
        }
        assert_eq!(c.n, 4);
        assert!((c.mean() - 25e-9).abs() < 1e-18);
        assert!((c.std() - 12.909_944e-9).abs() < 1e-14, "{}", c.std());
        assert_eq!((c.expected, c.dev, c.updated), (5e-9, 40e-9, 3.0));
        // Within 1 ns of the same expected edge: the same series.
        c.observe(20e-9, 30e-9, 5.5e-9, 4.0);
        assert_eq!(c.n, 5);
        // The declared delays moved: it starts over.
        assert_eq!(c.observe(-30e-9, 30e-9, 9e-9, 5.0), Change::None);
        assert_eq!((c.n, c.mean(), c.std(), c.expected), (1, -30e-9, 0.0, 9e-9));
    }

    #[test]
    fn not_a_number_changes_nothing() {
        let mut c = PairCheck::default();
        for i in 0..SUSPECT_AFTER {
            c.observe(1e-6, 30e-9, 0.0, i as f64);
        }
        assert!(c.suspect);
        let before = (c.n, c.mean(), c.std(), c.updated);
        for (dev, sigma) in [(f64::NAN, 30e-9), (0.0, f64::NAN), (f64::INFINITY, 30e-9), (0.0, f64::INFINITY)] {
            for _ in 0..CLEAR_AFTER {
                assert_eq!(c.observe(dev, sigma, 0.0, 99.0), Change::None);
            }
        }
        assert!(c.suspect, "still suspect");
        assert_eq!(before, (c.n, c.mean(), c.std(), c.updated));
        assert_eq!(c.observe(0.0, 30e-9, f64::NAN, 99.0), Change::None);
        assert_eq!(c.n, before.0);
    }

    #[test]
    fn new_declared_delays_clear_a_suspect_pair() {
        let mut c = PairCheck::default();
        for i in 0..SUSPECT_AFTER {
            c.observe(2e-6, 30e-9, 40e-9, i as f64);
        }
        assert!(c.suspect);
        // Same delays, still off: still suspect.
        assert_eq!(c.observe(2e-6, 30e-9, 40.5e-9, 20.0), Change::None);
        assert!(c.suspect);
        // Corrected delays: cleared at the first comparison against them.
        assert_eq!(c.observe(0.0, 30e-9, 2040e-9, 21.0), Change::Cleared);
        assert!(!c.suspect && c.n == 1 && c.flagged == 1);
        // Directly (no comparison needed): rebase.
        let mut d = PairCheck { suspect: true, expected: 1e-6, ..Default::default() };
        assert!(d.rebase(0.0) && !d.suspect);
    }

    #[test]
    fn a_board_is_excluded_by_two_suspect_pairs_or_half_of_its_checked_ones() {
        assert!(!board_suspect(0, 0) && !board_suspect(0, 5));
        // One pair alone says only that the two disagree.
        assert!(!board_suspect(1, 1));
        assert!(board_suspect(1, 2));
        assert!(!board_suspect(1, 3));
        assert!(board_suspect(2, 10));
        assert!(board_suspect(2, 2));
    }
}
