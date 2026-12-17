//! Where the feed's receivers are. The Beast feed carries only a receiver id
//! (the first 64 bits of the feeder's UUID); positions come from the
//! mlat-client handshakes of the same feeders, which the primary mlat-ng
//! publishes as `/receivers.json` (cluster-internal: it holds antenna
//! positions). Replay reads the same format from a file.
//!
//! GPS timing. The device gateway registry may add `"time"` to an entry: a
//! hardware receiver whose timestamps are GPS time (types.rs `AbsTime`),
//! `{"gps": true, "sigma_ns": <1-sigma vs true GPS time>, "delay_ns": <fixed
//! receive-chain delay>, "age_s": <seconds since the gateway last heard its
//! timing>}`. "clock" stays "beast". The claim holds `ABS_MAX_AGE - age_s`
//! seconds from the fetch; a malformed or `"gps": false` object only means
//! "not GPS-timed" (the entry itself is kept).

use crate::hashing::HashMap;

use serde::{Deserialize, Serialize};

use crate::types::{AbsTime, ClockType};

/// A GPS timing claim holds this long after the gateway last heard the
/// receiver's timing: its holdover budget (a TCXO drifting 3e-11/s is ~13 ns
/// off after 30 s).
pub const ABS_MAX_AGE: f64 = 30.0;
/// Floor on a declared sigma, seconds: a zero would weigh its edges infinitely.
const ABS_SIGMA_MIN: f64 = 10e-9;
/// Largest believable fixed delay, ns (1 ms): beyond it, a unit error.
const ABS_DELAY_MAX_NS: f64 = 1e6;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    /// 16 lowercase hex digits: the UUID without dashes, first 64 bits.
    pub key: String,
    pub user: String,
    pub lat: f64,
    pub lon: f64,
    /// metres
    pub alt: f64,
    pub clock: String,
    #[serde(default)]
    pub privacy: bool,
    /// GPS timing (see the module doc), read leniently by `abs_of`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub time: Option<serde_json::Value>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Doc {
    #[serde(default)]
    pub generated: f64,
    pub receivers: Vec<Entry>,
}

/// The relay id for a handshake UUID, as readsb derives it: hex digits only,
/// dashes skipped, the first 16 make the id. None when there are fewer.
pub fn key_of_uuid(uuid: &str) -> Option<u64> {
    let hex: String = uuid.chars().filter(|c| *c != '-' && *c != ' ').take(16).collect();
    if hex.len() < 16 || !hex.chars().all(|c| c.is_ascii_hexdigit()) {
        return None;
    }
    u64::from_str_radix(&hex, 16).ok()
}

#[derive(Debug, Clone)]
pub struct Receiver {
    pub user: String,
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
    pub clock: ClockType,
    pub privacy: bool,
    pub abs: Option<AbsTime>,
}

/// An entry's `"time"` as a GPS timing claim fetched at wall time `fetched`
/// (unix s; +inf for a file read once: it holds for the whole run), or None.
pub fn abs_of(time: &serde_json::Value, fetched: f64) -> Option<AbsTime> {
    if !time.get("gps")?.as_bool()? {
        return None;
    }
    let num = |k: &str| time.get(k)?.as_f64().filter(|v| v.is_finite());
    let (sigma_ns, delay_ns, age_s) = (num("sigma_ns")?, num("delay_ns")?, num("age_s")?.max(0.0));
    if sigma_ns < 0.0 || delay_ns.abs() > ABS_DELAY_MAX_NS || age_s > ABS_MAX_AGE {
        return None;
    }
    Some(AbsTime { sigma: (sigma_ns * 1e-9).max(ABS_SIGMA_MIN), delay: delay_ns * 1e-9, valid_until: fetched + (ABS_MAX_AGE - age_s) })
}

/// Parse a registry document fetched at wall time `fetched` into id ->
/// receiver. Entries with a bad key, an impossible position or an unknown
/// clock type are skipped.
pub fn parse(doc: &Doc, fetched: f64) -> HashMap<u64, Receiver> {
    let mut m = HashMap::default();
    for e in &doc.receivers {
        let Ok(k) = u64::from_str_radix(&e.key, 16) else { continue };
        if e.key.len() != 16 || !(-90.0..=90.0).contains(&e.lat) || !(-180.0..=180.0).contains(&e.lon) {
            continue;
        }
        if e.lat == 0.0 && e.lon == 0.0 {
            continue;
        }
        let Some(clock) = ClockType::parse(&e.clock) else { continue };
        let abs = e.time.as_ref().and_then(|t| abs_of(t, fetched));
        m.insert(k, Receiver { user: e.user.clone(), lat: e.lat, lon: e.lon, alt: e.alt, clock, privacy: e.privacy, abs });
    }
    m
}

/// Several registries in one (`--feed-receivers-url` with more than one URL): on the same id the later
/// source wins. The device gateway's registry (receivers with no mlat-client, positions averaged from
/// their own GNSS) goes after this instance's own.
pub fn merge(parts: &[HashMap<u64, Receiver>]) -> HashMap<u64, Receiver> {
    let mut m = HashMap::default();
    for part in parts {
        for (k, r) in part {
            m.insert(*k, r.clone());
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(key: &str, lat: f64, clock: &str) -> Entry {
        Entry { key: key.into(), user: "u".into(), lat, lon: 10.0, alt: 100.0, clock: clock.into(), privacy: true, time: None }
    }

    #[test]
    fn merge_later_source_wins_and_keeps_the_rest() {
        let own = parse(&Doc { generated: 0.0, receivers: vec![entry("00000000000000aa", 45.0, "dump1090"),
                                                               entry("00000000000000bb", 46.0, "beast")] }, 0.0);
        let devices = parse(&Doc { generated: 0.0, receivers: vec![entry("00000000000000bb", 46.5, "beast"),
                                                                   entry("abcdef0102038f1a", 47.0, "beast")] }, 0.0);
        let m = merge(&[own, devices]);
        assert_eq!(m.len(), 3);
        assert_eq!(m[&0xaa].lat, 45.0);
        assert_eq!(m[&0xbb].lat, 46.5);
        assert_eq!(m[&0xabcdef0102038f1a].clock, ClockType::Beast);
        assert!(merge(&[]).is_empty());
    }

    #[test]
    fn parse_skips_bad_entries() {
        let mut at_null_island = entry("00000000000000cc", 0.0, "beast");
        at_null_island.lon = 0.0; // 0,0 = no position
        let m = parse(&Doc { generated: 0.0, receivers: vec![entry("short", 45.0, "beast"),
                                                             at_null_island,
                                                             entry("00000000000000dd", 45.0, "nope")] }, 0.0);
        assert!(m.is_empty());
    }

    fn timed(key: &str, time: serde_json::Value) -> Entry {
        Entry { time: Some(time), ..entry(key, 45.0, "beast") }
    }

    #[test]
    fn gps_timing_is_read_with_its_validity() {
        let doc = Doc {
            generated: 0.0,
            receivers: vec![
                timed("00000000000000a1", serde_json::json!({"gps": true, "sigma_ns": 28.0, "delay_ns": -40.0, "age_s": 4.0})),
                timed("00000000000000a2", serde_json::json!({"gps": false, "sigma_ns": 28.0, "delay_ns": 0.0, "age_s": 1.0})),
                // Too old to hold at all, and a sigma of zero (floored).
                timed("00000000000000a3", serde_json::json!({"gps": true, "sigma_ns": 30.0, "delay_ns": 0.0, "age_s": 31.0})),
                timed("00000000000000a4", serde_json::json!({"gps": true, "sigma_ns": 0.0, "delay_ns": 5.0, "age_s": 0.0})),
                // Malformed: the receiver stays, without GPS timing.
                timed("00000000000000a5", serde_json::json!({"gps": true, "sigma_ns": "x", "delay_ns": 0.0, "age_s": 0.0})),
                timed("00000000000000a6", serde_json::json!({"gps": true, "sigma_ns": 20.0, "delay_ns": 5e9, "age_s": 0.0})),
                timed("00000000000000a7", serde_json::json!("gps")),
                entry("00000000000000a8", 45.0, "beast"),
            ],
        };
        let m = parse(&doc, 1000.0);
        assert_eq!(m.len(), 8, "a timing claim never drops a receiver");
        let a = m[&0xa1].abs.unwrap();
        assert!((a.sigma - 28e-9).abs() < 1e-15 && (a.delay + 40e-9).abs() < 1e-15);
        assert_eq!(a.valid_until, 1000.0 + ABS_MAX_AGE - 4.0);
        assert!(a.valid(1026.0) && !a.valid(1026.1));
        assert_eq!(m[&0xa4].abs.unwrap().sigma, ABS_SIGMA_MIN);
        for k in [0xa2, 0xa3, 0xa5, 0xa6, 0xa7, 0xa8] {
            assert!(m[&k].abs.is_none(), "{k:x}");
        }
        // A file read once: the claim holds for the whole run.
        assert!(parse(&doc, f64::INFINITY)[&0xa1].abs.unwrap().valid(1e12));
    }

    #[test]
    fn a_document_without_timing_reads_and_writes_as_before() {
        let text = r#"{"generated":1.0,"receivers":[{"key":"00000000000000aa","user":"u","lat":45.0,"lon":10.0,"alt":100.0,"clock":"beast","privacy":true}]}"#;
        let doc: Doc = serde_json::from_str(text).unwrap();
        assert_eq!(doc.receivers[0].time, None);
        assert_eq!(serde_json::to_string(&doc).unwrap(), text);
        // An unknown field inside "time" is ignored like any other.
        let doc: Doc = serde_json::from_str(r#"{"receivers":[{"key":"00000000000000aa","user":"u","lat":45.0,"lon":10.0,"alt":100.0,"clock":"beast","time":{"gps":true,"sigma_ns":30,"delay_ns":0,"age_s":2,"mode":"gps"}}]}"#).unwrap();
        assert!(parse(&doc, 0.0)[&0xaa].abs.is_some());
    }
}
