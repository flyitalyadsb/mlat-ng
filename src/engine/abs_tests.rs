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

    // The delay corrected: the pair starts over, no longer suspect (ten
    // agreeing sync points with the same delays would clear it too,
    // abstime.rs).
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

/// A GPS-timed board with identity `id`, its claim valid for long.
fn board(e: &mut Engine, conn: ConnId, id: u64, delay_ns: f64) -> RxKey {
    connect(e, conn, info(id, Some(gps(delay_ns, 30.0, NOW + 1e6))))
}

/// `n` comparisons of the pair of boards `a`, `b` (all delays 0): agreeing,
/// or 2 us off.
fn judge(e: &mut Engine, a: u64, b: u64, agree: bool, n: u32, now: f64) {
    let c = e.abs_pairs.entry(pair_key(a, b)).or_default();
    for _ in 0..n {
        c.observe(if agree { 0.0 } else { 2e-6 }, 50e-9, 0.0, now);
    }
}

fn boards_suspect(e: &Engine) -> Vec<u64> {
    let mut v: Vec<u64> = e.abs_boards.keys().copied().collect();
    v.sort_unstable();
    v
}

#[test]
fn a_board_in_two_suspect_pairs_gets_no_known_edges_at_all() {
    let mut e = engine(true);
    let k: Vec<RxKey> = (1..=5).map(|i| board(&mut e, i, i, 0.0)).collect();
    // Board 1 disagrees with 2 and 3; 2, 3 and 4 agree with each other; 5
    // shares no aircraft with anyone.
    judge(&mut e, 1, 2, false, abstime::SUSPECT_AFTER, NOW);
    judge(&mut e, 1, 3, false, abstime::SUSPECT_AFTER, NOW);
    for (a, b) in [(2, 3), (2, 4), (3, 4)] {
        judge(&mut e, a, b, true, 20, NOW);
    }
    e.tick_at(NOW, true);
    assert_eq!(boards_suspect(&e), vec![1], "2 and 3 are in one suspect pair out of three");
    // No known edge for it, with a board it was never compared with either.
    assert_eq!(edge_of(&e, &[k[0], k[4]], NOW), None);
    assert_eq!(edge_of(&e, &[k[0], k[3]], NOW), None);
    assert!(close(edge_of(&e, &[k[1], k[4]], NOW), 0.0, 1800e-18));
    let j = abs_json(&e);
    assert_eq!(j["boards_suspect"][0]["id"], "0000000000000001");
    let flags: Vec<bool> = j["receivers"].as_array().unwrap().iter().map(|r| r["board_suspect"].as_bool().unwrap()).collect();
    assert_eq!(flags, vec![true, false, false, false, false]);
    assert_eq!(j["receivers"][0]["pairs_suspect"], 2);
    assert_eq!(e.stats.abs_boards_suspect.load(Ordering::Relaxed), 1);
    assert_eq!(e.stats.abs_board_events.load(Ordering::Relaxed), 1);

    // Hours without a comparison: the agreeing pairs are forgotten, the
    // suspect ones and the board are not.
    let later = NOW + 3.0 * abstime::KEEP;
    e.tick_at(later, true);
    let mut left: Vec<_> = e.abs_pairs.iter().map(|(k, c)| (*k, c.suspect)).collect();
    left.sort_unstable();
    assert_eq!(left, vec![((1, 2), true), ((1, 3), true)]);
    assert_eq!(boards_suspect(&e), vec![1]);
    assert_eq!(edge_of(&e, &[k[0], k[4]], later), None);

    // Its declared delay corrected: its pairs start over, it is back.
    e.handle_at(Event::Timing { conn: 1, abs: Some(gps(40.0, 30.0, later + 30.0)) }, later);
    e.tick_at(later + 10.0, true);
    assert!(boards_suspect(&e).is_empty());
    assert!(e.abs_pairs.values().all(|c| !c.suspect && c.n == 0 && (c.expected + 40e-9).abs() < 1e-15));
    assert!(close(edge_of(&e, &[k[0], k[4]], later + 10.0), -40e-9, 1800e-18));
    assert_eq!(e.stats.abs_boards_suspect.load(Ordering::Relaxed), 0);
}

#[test]
fn half_of_its_checked_pairs_suspect_excludes_a_board_until_they_clear() {
    let mut e = engine(true);
    let k: Vec<RxKey> = (1..=3).map(|i| board(&mut e, i, i, 0.0)).collect();
    judge(&mut e, 1, 2, false, abstime::SUSPECT_AFTER, NOW);
    judge(&mut e, 2, 3, true, 20, NOW);
    e.tick_at(NOW, true);
    // 2: one of two; 1: one of one (one pair alone does not say which).
    // (With three boards in all, one wrong one makes the other two "one of
    // two" as well: all three lose their known edges.)
    assert_eq!(boards_suspect(&e), vec![2]);
    assert_eq!(edge_of(&e, &[k[1], k[2]], NOW), None);
    assert_eq!(edge_of(&e, &[k[0], k[1]], NOW), None);
    assert!(edge_of(&e, &[k[0], k[2]], NOW).is_some());
    // Ten agreeing comparisons with the same delays: the pair clears, and
    // with it the board.
    judge(&mut e, 1, 2, true, abstime::CLEAR_AFTER, NOW + 5.0);
    e.tick_at(NOW + 10.0, true);
    assert!(boards_suspect(&e).is_empty());
    assert!(edge_of(&e, &[k[0], k[1]], NOW + 10.0).is_some() && edge_of(&e, &[k[1], k[2]], NOW + 10.0).is_some());
}

fn engine_with_file(path: &str, abs_time: bool, abs_first: bool) -> Engine {
    let (out, _) = broadcast::channel(16);
    let e = Engine::new(EngineConfig { shadow: true, mlat_delay: 1.0, holdout_every: 0 }, Arc::new(Stats::default()), out);
    if abs_first {
        e.with_abs_time(abs_time).with_survey_file(path)
    } else {
        e.with_survey_file(path).with_abs_time(abs_time)
    }
}

#[test]
fn suspect_pairs_and_boards_survive_a_restart() {
    let dir = std::env::temp_dir().join(format!("mlat-ng-abs-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("survey.json.gz").to_string_lossy().to_string();
    let mut e = engine_with_file(&path, true, false);
    for i in 1..=4 {
        board(&mut e, i, i, 0.0);
    }
    judge(&mut e, 1, 2, false, abstime::SUSPECT_AFTER, NOW);
    judge(&mut e, 1, 3, false, abstime::SUSPECT_AFTER, NOW);
    for (a, b) in [(2, 3), (2, 4), (3, 4)] {
        judge(&mut e, a, b, true, 20, NOW);
    }
    e.tick_at(NOW, true);
    assert_eq!(boards_suspect(&e), vec![1]);
    e.save_state_now();

    // Restarted (builders the other way round): the suspect pairs with the
    // edge they were judged against, the excluded board; not the rest.
    let mut e2 = engine_with_file(&path, true, true);
    let mut pairs: Vec<_> = e2.abs_pairs.iter().map(|(k, c)| (*k, c.suspect, c.expected, c.flagged)).collect();
    pairs.sort_by_key(|x| x.0);
    assert_eq!(pairs, vec![((1, 2), true, 0.0, 1), ((1, 3), true, 0.0, 1)]);
    assert_eq!(e2.abs_boards.get(&1).map(|m| m.delay), Some(Some(0.0)));
    let k: Vec<RxKey> = [1, 2, 3, 5].into_iter().map(|i| board(&mut e2, i, i, 0.0)).collect();
    let later = NOW + 3.0 * abstime::KEEP;
    e2.tick_at(later, true);
    assert_eq!(boards_suspect(&e2), vec![1]);
    assert_eq!(edge_of(&e2, &[k[0], k[3]], later), None);
    assert!(edge_of(&e2, &[k[1], k[3]], later).is_some());

    // Without the flag nothing is read or written.
    assert!(engine_with_file(&path, false, false).abs_pairs.is_empty());
    let other = dir.join("other.json.gz").to_string_lossy().to_string();
    engine_with_file(&other, false, false).save_state_now();
    assert!(std::path::Path::new(&other).exists() && !std::path::Path::new(&format!("{other}.abs-suspect.json")).exists());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_clock_reset_withdraws_the_claim_until_the_next_refresh() {
    let mut e = engine(true);
    let (a, b) = (board(&mut e, 1, 1, 0.0), board(&mut e, 2, 2, 0.0));
    assert!(edge_of(&e, &[a, b], NOW).is_some());
    e.handle_at(Event::ClockReset { conn: 1, reason: "jump" }, NOW);
    assert!(e.rxs[&a].abs.is_none());
    assert_eq!(edge_of(&e, &[a, b], NOW), None);
    e.handle_at(Event::Timing { conn: 1, abs: Some(gps(0.0, 30.0, NOW + 30.0)) }, NOW + 1.0);
    assert!(edge_of(&e, &[a, b], NOW + 1.0).is_some());
}
