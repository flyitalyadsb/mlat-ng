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
//! `CLEAR_AFTER` points in a row agree again. The running mean and spread of
//! the deviation, per pair, are the receive-chain delay calibration read from
//! live traffic (`/abs.json`).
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
/// A pair's check is forgotten after this long without a comparison (s).
pub const KEEP: f64 = 3600.0;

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
    /// The latest comparison: expected edge, deviation, its sigma, wall time.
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

    /// One comparison of the pair's predicted theta with the known edge:
    /// `dev` = theta - `expected`, `sigma` = sqrt(model variance + both
    /// claims' variances).
    pub fn observe(&mut self, dev: f64, sigma: f64, expected: f64, now: f64) -> Change {
        self.n += 1;
        let d = dev - self.mean;
        self.mean += d / self.n as f64;
        self.m2 += d * (dev - self.mean);
        (self.expected, self.dev, self.sigma, self.updated) = (expected, dev, sigma, now);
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
    }
}
