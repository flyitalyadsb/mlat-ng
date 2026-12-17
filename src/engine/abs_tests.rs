//! Known clock edges for GPS-timed receivers (`--abs-time`, abstime.rs).

use super::*;
use crate::types::ClockType;

const NOW: f64 = 10_000.0;
/// GPS seconds (mod the counter's wrap) around the test's instants.
const GPS_S: f64 = 1.0e7;

fn engine(abs_time: bool) -> Engine {
    let (out, _) = broadcast::channel(16);
    Engine::new(EngineConfig { shadow: true, mlat_delay: 1.0, holdout_every: 0 }, Arc::new(Stats::default()), out).with_abs_time(abs_time)
}

fn gps(delay_ns: f64, sigma_ns: f64, valid_until: f64) -> AbsTime {
    AbsTime { sigma: sigma_ns * 1e-9, delay: delay_ns * 1e-9, valid_until }
}

/// A hardware receiver on the feed: identity `id`, 0.3 degrees of longitude
/// per id.
fn info(id: u64, abs: Option<AbsTime>) -> ReceiverInfo {
    ReceiverInfo {
        user: format!("rx{id}~feed"),
        uuid: Some(format!("{id:016x}")),
        lat: 45.0,
        lon: 9.0 + 0.3 * id as f64,
        alt: 100.0,
        clock: ClockType::Beast,
        privacy: false,
        source_ip: "feed".into(),
        source_port: String::new(),
        client_version: "feed".into(),
        compress: "none",
        connection: String::new(),
        msgs: Default::default(),
        serve: None,
        abs,
    }
}

fn connect_at(e: &mut Engine, conn: ConnId, info: ReceiverInfo, now: f64) -> RxKey {
    let (tx, _) = mpsc::channel(1);
    e.handle_at(Event::Connect { conn, info, tx }, now);
    e.rx_by_conn[&conn]
}

fn connect(e: &mut Engine, conn: ConnId, info: ReceiverInfo) -> RxKey {
    connect_at(e, conn, info, NOW - 60.0)
}

/// The edge between the first two of `keys` as freeze reads it, at their
/// clock time `s` (a clock pair's edge is only good near its observations).
fn edge_at(e: &Engine, keys: &[RxKey], s: f64, now: f64) -> Option<(f64, f64, f64)> {
    let abs = e.abs_nodes(keys, now);
    e.edge(keys, &vec![s; keys.len()], 0, 1, now, &abs)
}

fn edge_of(e: &Engine, keys: &[RxKey], now: f64) -> Option<(f64, f64, f64)> {
    edge_at(e, keys, GPS_S, now)
}

fn close(e: Option<(f64, f64, f64)>, theta: f64, var: f64) -> bool {
    e.is_some_and(|(t, v, r)| (t - theta).abs() < 1e-15 && (v - var).abs() < 1e-24 && r == 0.0)
}

#[test]
fn a_known_edge_needs_no_clock_pair() {
    let mut e = engine(true);
    let a = connect(&mut e, 1, info(1, Some(gps(10.0, 30.0, NOW + 30.0))));
    let b = connect(&mut e, 2, info(2, Some(gps(-25.0, 40.0, NOW + 30.0))));
    assert!(e.pairs.is_empty());
    // s_j - s_i = d_j - d_i, both variances, no drift; either way round.
    assert!(close(edge_of(&e, &[a, b], NOW), -35e-9, 2500e-18), "{:?}", edge_of(&e, &[a, b], NOW));
    assert!(close(edge_of(&e, &[b, a], NOW), 35e-9, 2500e-18));
    // A group of the two normalises into one time, without bridges.
    let tau = GPS_S + 0.25;
    let g = Group { first_wall: NOW, copies: vec![(a, tau + 10e-9), (b, tau - 25e-9)], truth: None };
    let (keys, nodes, copies) = e.build(&g);
    let n = e.normalize(&keys, &nodes, &copies, NOW).expect("normalised by the known edge");
    assert_eq!((n.copies.len(), n.edges), (2, 1));
    // (an f64 resolves ~2 ns at 1e7 s, clock.rs)
    assert!((n.t[0] - n.t[1]).abs() < 4e-9, "{:?}", n.t);
    assert_eq!(e.stats.groups_bridged.load(Ordering::Relaxed), 0);
    assert!(e.stats.abs_edges.load(Ordering::Relaxed) >= 3);
}

#[test]
fn off_by_default_the_claims_are_never_read() {
    let (out, _) = broadcast::channel(16);
    let mut e = Engine::new(EngineConfig { shadow: true, mlat_delay: 1.0, holdout_every: 0 }, Arc::new(Stats::default()), out);
    assert!(!e.abs_time);
    let a = connect(&mut e, 1, info(1, Some(gps(0.0, 30.0, NOW + 30.0))));
    let b = connect(&mut e, 2, info(2, Some(gps(0.0, 30.0, NOW + 30.0))));
    assert!(e.abs_nodes(&[a, b], NOW).is_empty());
    assert_eq!(edge_of(&e, &[a, b], NOW), None);
    let g = Group { first_wall: NOW, copies: vec![(a, GPS_S), (b, GPS_S)], truth: None };
    let (keys, nodes, copies) = e.build(&g);
    assert!(e.normalize(&keys, &nodes, &copies, NOW).is_none(), "no clock pair, no edge");
    // Nor checked, nor shown.
    e.tick_at(NOW, true);
    assert_eq!(e.stats.abs_edges.load(Ordering::Relaxed), 0);
    assert_eq!(*e.stats.abs_json.lock().unwrap(), r#"{"enabled":false}"#);
}

#[test]
fn a_claim_holds_until_it_expires_or_is_withdrawn() {
    let mut e = engine(true);
    let a = connect(&mut e, 1, info(1, Some(gps(0.0, 30.0, NOW + 5.0))));
    let b = connect(&mut e, 2, info(2, Some(gps(20.0, 30.0, NOW + 5.0))));
    let c = connect(&mut e, 3, info(3, None));
    assert!(edge_of(&e, &[a, b], NOW + 5.0).is_some());
    assert_eq!(edge_of(&e, &[a, b], NOW + 5.5), None, "expired");
    // A refresh renews it...
    for conn in [1, 2] {
        e.handle_at(Event::Timing { conn, abs: Some(gps(0.0, 30.0, NOW + 35.0)) }, NOW + 5.5);
    }
    assert!(edge_of(&e, &[a, b], NOW + 5.5).is_some());
    // ...one without GPS timing ends it.
    e.handle_at(Event::Timing { conn: 2, abs: None }, NOW + 6.0);
    assert_eq!(edge_of(&e, &[a, b], NOW + 6.0), None);
    // A receiver without a claim never gets a known edge.
    assert_eq!(edge_of(&e, &[a, c], NOW + 6.0), None);
    // Too uncertain together (over MAX_SIGMA): no known edge either.
    e.handle_at(Event::Timing { conn: 1, abs: Some(gps(0.0, 1200.0, NOW + 35.0)) }, NOW + 6.0);
    e.handle_at(Event::Timing { conn: 2, abs: Some(gps(0.0, 1200.0, NOW + 35.0)) }, NOW + 6.0);
    assert_eq!(edge_of(&e, &[a, b], NOW + 6.0), None);
    // A reconnect takes the new connection's claim (the hybrid router
    // passes the feed's on, hybrid.rs).
    e.handle_at(Event::Disconnect { conn: 1 }, NOW + 7.0);
    connect_at(&mut e, 11, info(1, Some(gps(0.0, 30.0, NOW + 40.0))), NOW + 7.0);
    e.handle_at(Event::Timing { conn: 2, abs: Some(gps(0.0, 30.0, NOW + 40.0)) }, NOW + 7.0);
    assert_eq!(e.rx_by_conn[&11], a, "resumed");
    assert!(edge_of(&e, &[a, b], NOW + 8.0).is_some());
}

/// `n` sync points heard by a and b through the engine's pair update, every
/// 0.5 s of true time from `tau` and of wall time from `now`: receiver k's
/// clock reads tau + `off[k]`.
fn sync(e: &mut Engine, a: RxKey, b: RxKey, off: &HashMap<RxKey, f64>, tau: f64, n: usize, now: f64) {
    let p = llh_to_ecef(Llh { lat: 45.2, lon: 9.4, alt: 9000.0 });
    for i in 0..n {
        let t = tau + i as f64 * 0.5;
        let obs = |e: &Engine, k: RxKey| SyncObs { rx: k, tda: t + off[&k], tdb: t + 0.4 + off[&k], sb: t + 0.4 + off[&k], epoch: e.rxs[&k].epoch };
        let (oa, ob) = (obs(e, a), obs(e, b));
        e.pair_update(b, &ob, oa, now + i as f64 * 0.5, (p, p));
    }
}

fn abs_json(e: &Engine) -> serde_json::Value {
    serde_json::from_str(&e.stats.abs_json.lock().unwrap()).unwrap()
}

#[test]
fn a_pair_that_disagrees_is_suspect_until_it_agrees_again() {
    let mut e = engine(true);
    // The first to connect (the lower key) has the higher identity: the
    // check is kept by identity, so its orientation is the other way round.
    let valid = NOW + 1000.0;
    let a = connect(&mut e, 1, info(0x20, Some(gps(0.0, 30.0, valid))));
    let b = connect(&mut e, 2, info(0x10, Some(gps(40.0, 30.0, valid))));
    assert!(a < b && e.rxs[&a].cov > e.rxs[&b].cov);
    // True receive-chain delays: as declared.
    let off: HashMap<RxKey, f64> = [(a, GPS_S), (b, GPS_S + 40e-9)].into_iter().collect();
    sync(&mut e, a, b, &off, 100.0, 15, NOW - 20.0);
    assert!(e.pairs[&pair_key(a, b)].usable(NOW));
    e.tick_at(NOW, true);
    let j = abs_json(&e);
    let p = &j["pairs"][0];
    assert_eq!((p["a"].as_str(), p["b"].as_str()), (Some("0000000000000010"), Some("0000000000000020")));
    // expected = delay_b - delay_a in that orientation: 0 - 40 ns.
    assert_eq!(p["expected_ns"], -40.0);
    assert!(p["mean_dev_ns"].as_f64().unwrap().abs() < 1.0, "{p}");
    assert_eq!(p["suspect"], false);
    assert!(p["n"].as_u64().unwrap() >= 5);
    assert_eq!(j["receivers"].as_array().unwrap().len(), 2);
    assert!(close(edge_of(&e, &[a, b], NOW), 40e-9, 1800e-18));

    // The gateway's delay for b is off by 2 us: ten sync points in a row
    // say so, and the known edge gives way to the clock pair's.
    for conn in [1, 2] {
        let d = if conn == 2 { 2040.0 } else { 0.0 };
        e.handle_at(Event::Timing { conn, abs: Some(gps(d, 30.0, valid)) }, NOW);
    }
    sync(&mut e, a, b, &off, 110.0, abstime::SUSPECT_AFTER as usize - 1, NOW);
    assert!(edge_of(&e, &[a, b], NOW + 5.0).is_some_and(|x| (x.0 - 2040e-9).abs() < 1e-12), "nine are not enough");
    sync(&mut e, a, b, &off, 115.0, 1, NOW + 5.0);
    let (theta, var, _) = edge_at(&e, &[a, b], GPS_S + 115.4, NOW + 6.0).unwrap();
    assert!((theta - 40e-9).abs() < 5e-9 && (var - 1800e-18).abs() > 1e-20, "the clock pair's edge: {theta:e} {var:e}");
    assert_eq!(e.stats.abs_suspect_events.load(Ordering::Relaxed), 1);
    e.tick_at(NOW + 6.0, true);
    assert_eq!(abs_json(&e)["pairs"][0]["suspect"], true);
    assert_eq!(e.stats.abs_pairs_suspect.load(Ordering::Relaxed), 1);
    // Kept by identity: the pair going away does not bring the edge back.
    e.drop_pairs(a);
    assert_eq!(edge_of(&e, &[a, b], NOW + 6.0), None);

    // The delay corrected: ten agreeing sync points clear it.
    e.handle_at(Event::Timing { conn: 2, abs: Some(gps(40.0, 30.0, valid)) }, NOW + 7.0);
    sync(&mut e, a, b, &off, 120.0, 15 + abstime::CLEAR_AFTER as usize, NOW + 7.0);
    assert!(close(edge_of(&e, &[a, b], NOW + 30.0), 40e-9, 1800e-18));
    e.tick_at(NOW + 30.0, true);
    let p = &abs_json(&e)["pairs"][0];
    assert_eq!((p["suspect"].as_bool(), p["flagged"].as_u64()), (Some(false), Some(1)));
    assert_eq!(e.stats.abs_suspect_events.load(Ordering::Relaxed), 1);
}

#[test]
fn with_the_flag_off_nothing_is_checked() {
    let mut e = engine(false);
    let a = connect(&mut e, 1, info(1, Some(gps(0.0, 30.0, NOW + 1000.0))));
    let b = connect(&mut e, 2, info(2, Some(gps(2000.0, 30.0, NOW + 1000.0))));
    let off: HashMap<RxKey, f64> = [(a, GPS_S), (b, GPS_S)].into_iter().collect();
    sync(&mut e, a, b, &off, 100.0, 40, NOW - 30.0);
    assert!(e.abs_pairs.is_empty());
    assert_eq!(e.stats.abs_checks.load(Ordering::Relaxed), 0);
    // The ordinary pair, as always.
    let (theta, _, _) = edge_at(&e, &[a, b], GPS_S + 119.9, NOW).unwrap();
    assert!(theta.abs() < 5e-9);
}
