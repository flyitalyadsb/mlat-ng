//! End-to-end simulation of the whole pipeline: synthetic receivers with
//! drifting, offset clocks; ADS-B aircraft whose real DF17 frames drive clock
//! sync; Mode-S-only aircraft whose DF4 replies are multilaterated. The engine
//! is driven with a simulated clock and its SBS output is scored against the
//! simulated truth. This is the test that says the parts work together. The
//! synthetic world itself is in synth.rs.

#![cfg(test)]

use std::f64::consts::PI;
use std::sync::Arc;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use tokio::sync::{broadcast, mpsc};

use crate::engine::{Engine, EngineConfig, Stats};
use crate::geo::{dist, ecef_to_llh, haversine_m, llh_to_ecef, Ecef, Llh, C_AIR};
use crate::modes;
use crate::synth::*;
use crate::types::{ClockType, Event, ReceiverInfo};

#[derive(Debug)]
struct Scored {
    errs: Vec<f64>,
    /// Fix time (s from the start) of each error.
    times: Vec<f64>,
}

impl Scored {
    fn quantile(&self, q: f64) -> f64 {
        let mut e = self.errs.clone();
        e.sort_by(|a, b| a.partial_cmp(b).unwrap());
        e[((e.len() - 1) as f64 * q) as usize]
    }

    /// The errors of fixes in [from, to).
    fn between(&self, from: f64, to: f64) -> Scored {
        let (times, errs) = self.times.iter().zip(&self.errs).filter(|(t, _)| (from..to).contains(*t)).map(|(t, e)| (*t, *e)).unzip();
        Scored { errs, times }
    }
}

/// What a run does beyond the plain one (`run_sim`).
#[derive(Default)]
struct Script {
    /// Each receiver hears each ADS-B position pair with this probability
    /// (every one when None): sync as sparse as a served feeder's.
    sync_p: Option<f64>,
    /// The engine's reconnect grace, when not its default.
    grace: Option<f64>,
    reconnect: Option<Reconnect>,
}

/// At `at` s every receiver loses its connection, and `gap` s later it is
/// back as a new mlat-client session: a new connection id, the session's two
/// clock announcements, its first aircraft report 5-22 s later. `restart`:
/// its counter restarted meanwhile (readsb with it), by `RESTART_JUMP`.
struct Reconnect {
    at: f64,
    gap: f64,
    restart: bool,
}

/// Counter ticks a restarted receiver's clock moves by, at least (~-3.7 s
/// at 12 MHz; each receiver by its own multiple).
const RESTART_JUMP: f64 = -44_400_000.0;

fn run_sim(seed: u64, n_rx: usize, jitter: f64, duration: f64, modeac: bool) -> (Scored, Arc<Stats>, Vec<String>) {
    run_sim_with(seed, n_rx, jitter, duration, modeac, &Script::default())
}

fn run_sim_with(seed: u64, n_rx: usize, jitter: f64, duration: f64, modeac: bool, script: &Script) -> (Scored, Arc<Stats>, Vec<String>) {
    let mut rng = StdRng::seed_from_u64(seed);
    let epoch = 1_800_000_000.0;
    let rxs = receivers(&mut rng, n_rx);
    let mut acs = aircraft(&mut rng);
    if modeac {
        acs[ADSB_AIRCRAFT].squawk = Some(0x4721);
    }
    if modeac {
        acs.push(SimAc {
            icao: 0,
            start: Llh { lat: 45.5, lon: 9.3, alt: 0.0 },
            vel: (-150.0, 60.0),
            alt_ft: 18_000,
            adsb: false,
            squawk: Some(0x3456),
            modeac_only: true,
        });
    }

    let (tx, _rx) = mpsc::channel(1);
    let info = |i: usize| receiver_info(&rxs[i], i);
    let mut events = events(&mut rng, &rxs, &acs, &Traffic { duration, jitter, epoch, sync_p: script.sync_p }, &tx);
    if let Some(rc) = &script.reconnect {
        // Nothing arrives while the receivers are away, nor before their new
        // session has announced its input (mlat-client reads its receiver
        // only once connected); afterwards they are new connections.
        let (back, n) = (rc.at + rc.gap, rxs.len() as u64);
        // Each counter restarts from its own value: the pairs' offsets move.
        let jump = |conn: u64| if rc.restart { RESTART_JUMP * (1.0 + 0.37 * conn as f64) } else { 0.0 };
        events.retain(|(at, _)| !(rc.at..back + 0.2).contains(at));
        for (_, ev) in events.iter_mut().filter(|(at, _)| *at >= back) {
            match ev {
                Event::Sync { conn, et, ot, .. } => (*et, *ot, *conn) = (*et + jump(*conn), *ot + jump(*conn), *conn + n),
                Event::Mlat { conn, t, .. } => (*t, *conn) = (*t + jump(*conn), *conn + n),
                _ => {}
            }
        }
        for i in 0..rxs.len() {
            let conn = i as u64 + n;
            events.push((rc.at, Event::Disconnect { conn: i as u64 }));
            events.push((back, Event::Connect { conn, info: info(i), tx: tx.clone() }));
            events.push((back + 0.05, Event::ClockReset { conn, reason: "clientmsg: input connected" }));
            events.push((back + 0.1, Event::ClockReset { conn, reason: "clientmsg: clock_reset" }));
            events.push((back + 5.0 + 17.0 * rng.gen::<f64>(), Event::Seen { conn, icao: acs.iter().map(|a| a.icao).collect() }));
        }
    }
    events.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

    let stats = Arc::new(Stats::default());
    let (out, mut sbs) = broadcast::channel(1 << 16);
    let mut eng = Engine::new(EngineConfig { shadow: true, mlat_delay: 0.9, holdout_every: 20 }, stats.clone(), out);
    if let Some(g) = script.grace {
        eng = eng.with_reconnect_grace(g);
    }
    drive(&mut eng, events, epoch, duration);

    // Score the Mode-S-only aircraft after warm-up.
    let (mut errs, mut times) = (Vec::new(), Vec::new());
    let mut lines = Vec::new();
    while let Ok(line) = sbs.try_recv() {
        lines.push(line.to_string());
        let f: Vec<&str> = line.trim_end().split(',').collect();
        let icao = u32::from_str_radix(f[4], 16).unwrap_or(0);
        let Some(ac) = acs.iter().find(|a| a.icao == icao && !a.adsb) else { continue };
        let (lat, lon): (f64, f64) = (f[14].parse().unwrap(), f[15].parse().unwrap());
        // fix time from the SBS fields (date/time of the fix)
        let hms: Vec<f64> = f[7].split(':').map(|x| x.parse().unwrap()).collect();
        let sod = hms[0] * 3600.0 + hms[1] * 60.0 + hms[2];
        let t_fix = sod - (epoch % 86_400.0);
        if t_fix < 60.0 {
            continue;
        }
        let truth = ac.llh(t_fix);
        errs.push(haversine_m(lat, lon, truth.lat, truth.lon));
        times.push(t_fix);
    }
    (Scored { errs, times }, stats, lines)
}

#[test]
fn end_to_end_multilateration_is_accurate() {
    let (s, stats, _) = run_sim(7, 8, 0.3e-6, 180.0, false);
    let snap = |a: &std::sync::atomic::AtomicU64| a.load(std::sync::atomic::Ordering::Relaxed);
    eprintln!(
        "sync={} points={} pair_updates={} rejects={} resets={} groups={} clusters={} solves={} fixes={} tdoa={} outputs={} holdout={}/{} n_scored={}",
        snap(&stats.sync_msgs),
        snap(&stats.sync_points),
        snap(&stats.pair_updates),
        snap(&stats.pair_rejects),
        snap(&stats.pair_resets),
        snap(&stats.groups),
        snap(&stats.clusters),
        snap(&stats.solves),
        snap(&stats.fixes),
        snap(&stats.track_tdoa_updates),
        snap(&stats.outputs),
        snap(&stats.holdout_solved),
        snap(&stats.holdout_failed),
        s.errs.len()
    );
    assert!(s.errs.len() >= 100, "too few scored outputs: {}", s.errs.len());
    let (p50, p90) = (s.quantile(0.5), s.quantile(0.9));
    eprintln!("Mode-S-only error p50 {p50:.0} m p90 {p90:.0} m");
    assert!(p50 < 250.0, "p50 {p50}");
    assert!(p90 < 800.0, "p90 {p90}");
    assert!(snap(&stats.holdout_solved) > 20);
}

#[test]
fn mode_ac_is_associated_and_tracked() {
    let (s, stats, lines) = run_sim(11, 10, 0.3e-6, 180.0, true);
    let get = |a: &std::sync::atomic::AtomicU64| a.load(std::sync::atomic::Ordering::Relaxed);
    eprintln!(
        "modeac groups={} blacklisted={} fixes={} assoc={} outputs={} mode-s scored={}",
        get(&stats.modeac_groups),
        get(&stats.modeac_blacklisted),
        get(&stats.modeac_fixes),
        get(&stats.modeac_assoc),
        get(&stats.modeac_outputs),
        s.errs.len()
    );
    // The Mode S aircraft answering Mode A with its own squawk is recognised
    // as that aircraft, not turned into a second, fake target.
    assert!(get(&stats.modeac_assoc) > 50, "assoc {}", get(&stats.modeac_assoc));
    // The Mode A/C-only aircraft becomes a synthetic track near its truth.
    let ac_lines: Vec<&String> = lines.iter().filter(|l| l.split(',').nth(4).map(|a| a.starts_with('~')).unwrap_or(false)).collect();
    assert!(ac_lines.len() > 20, "Mode A/C outputs {}", ac_lines.len());
    let start = Llh { lat: 45.5, lon: 9.3, alt: 0.0 };
    let epoch = 1_800_000_000.0f64;
    let mut errs: Vec<f64> = ac_lines
        .iter()
        .map(|l| {
            let f: Vec<&str> = l.trim_end().split(',').collect();
            let hms: Vec<f64> = f[7].split(':').map(|x| x.parse().unwrap()).collect();
            let t = hms[0] * 3600.0 + hms[1] * 60.0 + hms[2] - (epoch % 86_400.0);
            let lat = start.lat + 60.0 * t / 111_320.0;
            let lon = start.lon - 150.0 * t / (111_320.0 * start.lat.to_radians().cos());
            haversine_m(f[14].parse().unwrap(), f[15].parse().unwrap(), lat, lon)
        })
        .collect();
    errs.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let p50 = errs[errs.len() / 2];
    eprintln!("Mode A/C-only track error p50 {p50:.0} m over {} outputs", errs.len());
    assert!(p50 < 1500.0, "p50 {p50}");
    // Mode A/C must never leak into the Mode S stream as a fake ICAO.
    assert!(!lines.iter().any(|l| l.split(',').nth(4).map(|a| a == "000000" || a.ends_with("00") && a.len() == 6 && modes::is_false_ac_address(u32::from_str_radix(a, 16).unwrap_or(1))).unwrap_or(false)));
}

#[test]
fn sparse_noisy_network_still_tracks() {
    // 5 receivers, RTL-SDR-class jitter: the case where TDOA updates and the
    // joint normalisation have to carry the network.
    let (s, stats, _) = run_sim(23, 5, 0.6e-6, 240.0, false);
    let get = |a: &std::sync::atomic::AtomicU64| a.load(std::sync::atomic::Ordering::Relaxed);
    eprintln!(
        "sparse: fixes={} tdoa={} rejects={} outputs={} scored={}",
        get(&stats.fixes),
        get(&stats.track_tdoa_updates),
        get(&stats.track_rejects),
        get(&stats.outputs),
        s.errs.len()
    );
    assert!(s.errs.len() >= 100, "scored {}", s.errs.len());
    let (p50, p90) = (s.quantile(0.5), s.quantile(0.9));
    eprintln!("sparse Mode-S-only error p50 {p50:.0} m p90 {p90:.0} m");
    assert!(p50 < 400.0 && p90 < 1500.0, "p50 {p50} p90 {p90}");
}

/// One takeover: every receiver gone at 120 s and back 3 s later as a new
/// session (so every clock pair has both ends announced as reset), with sync
/// as sparse as a served feeder's. Returns the scored fixes, the stats and
/// the first fix after the return (s).
fn takeover(grace: f64, restart: bool) -> (Scored, Arc<Stats>, f64) {
    let script = Script { sync_p: Some(0.3), grace: Some(grace), reconnect: Some(Reconnect { at: 120.0, gap: 3.0, restart }) };
    let (s, stats, _) = run_sim_with(31, 8, 0.3e-6, 200.0, false, &script);
    let first = s.times.iter().copied().filter(|&t| t >= 123.0).fold(f64::INFINITY, f64::min) - 123.0;
    (s, stats, first)
}

#[test]
fn takeover_results_resume_sooner_and_no_worse() {
    use std::sync::atomic::Ordering::Relaxed;
    let grace = crate::engine::RECONNECT_GRACE_S;
    // Before (pairs, aircraft and rates dropped on disconnect), with the
    // grace, and with the grace but every counter restarted meanwhile.
    let ((cold, cs, cold_first), (warm, ws, warm_first), (moved, ms, moved_first)) = std::thread::scope(|sc| {
        let c = sc.spawn(|| takeover(0.0, false));
        let w = sc.spawn(|| takeover(grace, false));
        let m = sc.spawn(|| takeover(grace, true));
        (c.join().unwrap(), w.join().unwrap(), m.join().unwrap())
    });
    let q = |s: &Scored| match s.errs.len() {
        0 => (0, f64::NAN, f64::NAN),
        n => (n, s.quantile(0.5), s.quantile(0.9)),
    };
    for (name, s, first) in [("cold", &cold, cold_first), ("warm", &warm, warm_first), ("restart", &moved, moved_first)] {
        eprintln!(
            "{name}: first fix {first:.1} s after the return; next 10 s {:.0?}; then 50 s {:.0?}; whole run {:.0?} (n, p50 m, p90 m)",
            q(&s.between(123.0, 133.0)),
            q(&s.between(133.0, 183.0)),
            q(s)
        );
    }
    // Before: nothing until the sessions' first aircraft reports (5-22 s).
    // With the grace: as soon as the pairs re-anchor; after a restart, as
    // soon as fresh offsets converge (what they brought still counts).
    assert!(warm_first <= 2.0 && warm_first + 3.0 <= cold_first, "warm {warm_first} cold {cold_first}");
    assert!(moved_first + 2.0 <= cold_first, "restart {moved_first} cold {cold_first}");
    assert_eq!(ws.rx_resumed.load(Relaxed), 8);
    assert!(ws.pair_reanchors.load(Relaxed) >= 20, "{}", ws.pair_reanchors.load(Relaxed));
    // A counter that moved is never re-anchored.
    assert_eq!(ms.rx_resumed.load(Relaxed), 8);
    assert_eq!(ms.pair_reanchors.load(Relaxed), 0);
    assert_eq!(cs.rx_resumed.load(Relaxed), 0);
    // No worse: where both have positions, and over the whole run.
    let (c, w, m) = (q(&cold.between(133.0, 183.0)), q(&warm.between(133.0, 183.0)), q(&moved.between(133.0, 183.0)));
    assert!(w.0 >= c.0 && w.1 <= c.1 + 3.0 && w.2 <= 1.2 * c.2, "{c:?} {w:?}");
    assert!(m.0 >= c.0 && m.1 <= c.1 + 3.0 && m.2 <= 1.2 * c.2, "{c:?} {m:?}");
    let (c, w) = (q(&cold), q(&warm));
    assert!(w.0 > c.0 && w.1 <= c.1 + 2.0 && w.2 <= 1.1 * c.2, "{c:?} {w:?}");
}

/// DF17 airborne position frame, for other modules' tests.
pub(crate) fn test_df17_position(icao: u32, lat: f64, lon: f64, alt_ft: i32, odd: bool) -> Vec<u8> {
    df17_position(icao, lat, lon, alt_ft, odd)
}

/// A clean DF11 acquisition squitter.
fn df11_squitter(icao: u32) -> Vec<u8> {
    let mut f = vec![0x5D, (icao >> 16) as u8, (icao >> 8) as u8, icao as u8, 0, 0, 0];
    set_parity(&mut f, 0);
    f
}

/// The feed path end to end: receivers whose readsb forwards only part of
/// what it hears (as `beast_reduce` does) send receiver-tagged frames; the
/// adapter turns them into engine events with no mlat-client involved.
/// Returns (Mode-S-only errors, bench errors, stats).
fn run_feed_sim(seed: u64, n_rx: usize, forward_p: f64, duration: f64) -> (Scored, Scored, Arc<Stats>) {
    use crate::relay::adapter::{Adapter, AdapterConfig, AdapterStats};
    use crate::relay::beast::Frame;
    use crate::relay::registry::Receiver;
    use crate::hashing::HashMap;

    let mut rng = StdRng::seed_from_u64(seed);
    let epoch = 1_800_000_000.0;
    let rxs = receivers(&mut rng, n_rx);
    let acs = aircraft(&mut rng);
    let registry: HashMap<u64, Receiver> = rxs
        .iter()
        .enumerate()
        .map(|(i, r)| {
            let l = ecef_to_llh(r.pos);
            (0x1000 + i as u64, Receiver { user: format!("rx{i}"), lat: l.lat, lon: l.lon, alt: l.alt, clock: ClockType::Dump1090, privacy: false, abs: None })
        })
        .collect();

    // (arrival wall, frame)
    let mut frames: Vec<(f64, Frame)> = Vec::new();
    let mut push = |rng: &mut StdRng, frames: &mut Vec<(f64, Frame)>, msg: &[u8], t: f64, pe: &Ecef, p: f64| {
        for (ri, r) in rxs.iter().enumerate() {
            if rng.gen::<f64>() >= p {
                continue;
            }
            let a = t + dist(pe, &r.pos) / C_AIR;
            let mut m = [0u8; 14];
            m[..msg.len()].copy_from_slice(msg);
            let f = Frame {
                rid: 0x1000 + ri as u64,
                ts: r.ticks(a, rng, 0.15e-6).round() as u64,
                sig: 0x40,
                kind: if msg.len() == 7 { b'2' } else { b'3' },
                len: msg.len() as u8,
                msg: m,
            };
            // readsb flush + WAN
            frames.push((a + 0.05 + rng.gen::<f64>() * 0.25, f));
        }
    };
    let mut t = 0.5;
    let mut odd = false;
    while t < duration {
        for ac in &acs {
            let p = ac.llh(t);
            let pe = llh_to_ecef(p);
            if ac.adsb {
                push(&mut rng, &mut frames, &df17_position(ac.icao, p.lat, p.lon, ac.alt_ft, odd), t, &pe, 0.9);
                if odd {
                    // a roll-call reply once a second: what the bench multilaterates
                    push(&mut rng, &mut frames, &df4_altitude(ac.icao, ac.alt_ft), t + 0.01, &pe, forward_p);
                }
            } else {
                push(&mut rng, &mut frames, &df4_altitude(ac.icao, ac.alt_ft), t, &pe, forward_p);
                if odd {
                    push(&mut rng, &mut frames, &df11_squitter(ac.icao), t + 0.02, &pe, forward_p);
                }
            }
        }
        odd = !odd;
        t += 0.25;
    }
    frames.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

    let stats = Arc::new(Stats::default());
    let (out, mut sbs) = broadcast::channel(1 << 16);
    let (bench, mut bench_rx) = broadcast::channel(1 << 16);
    let mut eng = Engine::new(EngineConfig { shadow: true, mlat_delay: 1.5, holdout_every: 20 }, stats.clone(), out).with_bench_output(bench);
    let cfg = AdapterConfig { sync_every: 2, bench_every: 1, probation: 10.0, ..Default::default() };
    let mut ad = Adapter::new(cfg, Arc::new(AdapterStats::default()));
    let mut evs = Vec::new();
    ad.set_registry(registry, &mut evs);
    let (mut next_tick, mut next_second, mut next_house) = (0.0, 0.0, 10.0);
    for (at, f) in frames {
        while next_tick <= at {
            eng.tick_at(epoch + next_tick, next_tick >= next_house);
            if next_tick >= next_house {
                next_house += 10.0;
            }
            if next_tick >= next_second {
                ad.tick(epoch + next_tick, &mut evs);
                next_second += 1.0;
            }
            for ev in evs.drain(..) {
                eng.handle_at(ev, epoch + next_tick);
            }
            next_tick += 0.05;
        }
        ad.on_frame(&f, epoch + at, &mut evs);
        for ev in evs.drain(..) {
            eng.handle_at(ev, epoch + at);
        }
    }
    eng.tick_at(epoch + duration + 5.0, true);

    let score = |rx: &mut broadcast::Receiver<Arc<str>>, want_adsb: bool| {
        let (mut errs, mut times) = (Vec::new(), Vec::new());
        while let Ok(line) = rx.try_recv() {
            let f: Vec<&str> = line.trim_end().split(',').collect();
            let icao = u32::from_str_radix(f[4], 16).unwrap_or(0);
            let Some(ac) = acs.iter().find(|a| a.icao == icao) else { continue };
            assert_eq!(ac.adsb, want_adsb, "{icao:06X} in the wrong output");
            let (lat, lon): (f64, f64) = (f[14].parse().unwrap(), f[15].parse().unwrap());
            let hms: Vec<f64> = f[7].split(':').map(|x| x.parse().unwrap()).collect();
            let t_fix = hms[0] * 3600.0 + hms[1] * 60.0 + hms[2] - (epoch % 86_400.0);
            if t_fix < 60.0 {
                continue;
            }
            let truth = ac.llh(t_fix);
            errs.push(haversine_m(lat, lon, truth.lat, truth.lon));
            times.push(t_fix);
        }
        Scored { errs, times }
    };
    let modes_only = score(&mut sbs, false);
    let bench_s = score(&mut bench_rx, true);
    (modes_only, bench_s, stats)
}

#[test]
fn feed_path_multilaterates_without_mlat_client() {
    let (m, b, stats) = run_feed_sim(11, 8, 0.7, 180.0);
    let snap = |a: &std::sync::atomic::AtomicU64| a.load(std::sync::atomic::Ordering::Relaxed);
    eprintln!(
        "feed sim: sync_points={} pair_updates={} groups={} fixes={} outputs={} bench_outputs={} modes-only n={} bench n={}",
        snap(&stats.sync_points),
        snap(&stats.pair_updates),
        snap(&stats.groups),
        snap(&stats.fixes),
        snap(&stats.outputs),
        snap(&stats.bench_outputs),
        m.errs.len(),
        b.errs.len()
    );
    assert!(m.errs.len() > 100, "too few Mode-S-only positions: {}", m.errs.len());
    assert!(b.errs.len() > 100, "too few bench positions: {}", b.errs.len());
    let (m50, m90, b50) = (m.quantile(0.5), m.quantile(0.9), b.quantile(0.5));
    eprintln!("feed sim: Mode-S-only p50 {m50:.0} m p90 {m90:.0} m; bench p50 {b50:.0} m");
    assert!(m50 < 150.0 && m90 < 600.0, "Mode-S-only p50 {m50:.0} p90 {m90:.0}");
    assert!(b50 < 150.0, "bench p50 {b50:.0}");
}

mod abs;
