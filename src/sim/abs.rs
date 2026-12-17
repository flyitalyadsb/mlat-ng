//! `--abs-time` end to end: GPS-timed hardware receivers (timestamps = GPS
//! time as a 12 MHz count, fixed receive-chain delays, no drift), alone or
//! among free-running RTL-SDR receivers.

use super::*;
use crate::types::AbsTime;

/// GPS seconds (modulo the counter's wrap) at the start of a run.
const GPS_BASE: f64 = 1.0e7;
/// Declared 1-sigma of a GPS-timed receiver against true GPS time.
const GPS_SIGMA: f64 = 30e-9;
/// Per-copy timestamp noise of a GPS-timed receiver before the 12 MHz
/// rounding (detection jitter).
const GPS_JITTER: f64 = 30e-9;

#[derive(Clone, Copy)]
struct AbsSim {
    seed: u64,
    /// GPS-timed receivers (the first ones) and free-running ones.
    gps: usize,
    rtl: usize,
    /// The GPS-timed receivers hear the ADS-B aircraft too; otherwise only
    /// the free-running ones do, and no clock pair between two GPS-timed
    /// receivers ever forms.
    gps_hear_adsb: bool,
    /// Their registry claims reach the engine.
    claims: bool,
    abs_time: bool,
    /// (receiver, seconds) a declared delay is wrong by.
    wrong_delay: Option<(usize, f64)>,
    duration: f64,
}

impl AbsSim {
    fn new(seed: u64, gps: usize, rtl: usize) -> AbsSim {
        AbsSim { seed, gps, rtl, gps_hear_adsb: true, claims: true, abs_time: true, wrong_delay: None, duration: 180.0 }
    }
}

struct Run {
    scored: Scored,
    stats: Arc<Stats>,
    lines: Vec<String>,
}

/// True receive-chain delay of GPS-timed receiver `i` (tens of ns, distinct).
fn delay_of(i: usize) -> f64 {
    -20e-9 + 15e-9 * i as f64
}

fn run_abs_sim(c: AbsSim) -> Run {
    let mut rng = StdRng::seed_from_u64(c.seed);
    let epoch = 1_800_000_000.0;
    let n = c.gps + c.rtl;
    // Receivers in a ~150 km disc around Milan, GPS-timed ones first.
    let rxs: Vec<SimRx> = (0..n)
        .map(|i| {
            let a = 2.0 * PI * i as f64 / n as f64 + rng.gen::<f64>() * 0.3;
            let r = 40e3 + rng.gen::<f64>() * 110e3;
            let lat = 45.46 + r * a.sin() / 111_320.0;
            let lon = 9.19 + r * a.cos() / (111_320.0 * 45.46f64.to_radians().cos());
            let pos = llh_to_ecef(Llh { lat, lon, alt: 100.0 + rng.gen::<f64>() * 300.0 });
            let (offset, drift) = (rng.gen::<f64>() * 5000.0, (rng.gen::<f64>() - 0.5) * 80e-6);
            if i < c.gps {
                SimRx { pos, offset: GPS_BASE + delay_of(i), drift: 0.0 }
            } else {
                SimRx { pos, offset, drift }
            }
        })
        .collect();
    let mut acs: Vec<SimAc> = Vec::new();
    for i in 0..8 {
        let a = rng.gen::<f64>() * 2.0 * PI;
        let start = Llh { lat: 45.2 + rng.gen::<f64>() * 0.6, lon: 8.8 + rng.gen::<f64>() * 0.8, alt: 0.0 };
        acs.push(SimAc { icao: 0x4C0000 + i, start, vel: (230.0 * a.cos(), 230.0 * a.sin()), alt_ft: 30_000 + 1000 * i as i32, adsb: true, squawk: None, modeac_only: false });
    }
    for i in 0..3 {
        let a = rng.gen::<f64>() * 2.0 * PI;
        let start = Llh { lat: 45.3 + rng.gen::<f64>() * 0.4, lon: 8.9 + rng.gen::<f64>() * 0.6, alt: 0.0 };
        acs.push(SimAc { icao: 0x3C1000 + i, start, vel: (200.0 * a.cos(), 200.0 * a.sin()), alt_ft: 24_000 + 2000 * i as i32, adsb: false, squawk: None, modeac_only: false });
    }
    let gps = |i: usize| i < c.gps;
    // GPS-timed: GPS time at 12 MHz (rounded to the tick); the others as in run_sim.
    let ticks = |i: usize, tau: f64, rng: &mut StdRng| {
        if gps(i) {
            rxs[i].ticks(tau, rng, GPS_JITTER).round()
        } else {
            rxs[i].ticks(tau, rng, 0.3e-6)
        }
    };

    let mut events: Vec<(f64, Event)> = Vec::new();
    let (tx, _rx) = mpsc::channel(1);
    for (i, r) in rxs.iter().enumerate() {
        let l = ecef_to_llh(r.pos);
        let wrong = c.wrong_delay.filter(|w| w.0 == i).map_or(0.0, |w| w.1);
        let abs = (gps(i) && c.claims).then(|| AbsTime { sigma: GPS_SIGMA, delay: delay_of(i) + wrong, valid_until: f64::INFINITY });
        let info = ReceiverInfo {
            user: format!("rx{i}"),
            uuid: Some(format!("{:016x}", 0x1000 + i)),
            lat: l.lat,
            lon: l.lon,
            alt: l.alt,
            clock: if gps(i) { ClockType::Beast } else { ClockType::Dump1090 },
            privacy: false,
            source_ip: "feed".into(),
            source_port: String::new(),
            client_version: "sim".into(),
            compress: "none",
            connection: String::new(),
            msgs: Default::default(),
            serve: None,
            abs,
        };
        events.push((0.0, Event::Connect { conn: i as u64, info, tx: tx.clone() }));
        events.push((0.01, Event::Seen { conn: i as u64, icao: acs.iter().map(|a| a.icao).collect() }));
    }
    let net = |rng: &mut StdRng| 0.02 + rng.gen::<f64>() * 0.08;
    let (mut t, mut odd) = (1.0, false);
    let mut last_even: Vec<Option<(f64, Vec<u8>)>> = vec![None; acs.len()];
    while t < c.duration {
        for (ai, ac) in acs.iter().enumerate() {
            let p = ac.llh(t);
            let pe = llh_to_ecef(p);
            if ac.adsb {
                let frame = df17_position(ac.icao, p.lat, p.lon, ac.alt_ft, odd);
                if !odd {
                    last_even[ai] = Some((t, frame));
                } else if let Some((te, fe)) = last_even[ai].clone() {
                    let pe_e = llh_to_ecef(ac.llh(te));
                    for (ri, r) in rxs.iter().enumerate() {
                        if gps(ri) && !c.gps_hear_adsb {
                            continue;
                        }
                        let (ae, ao) = (te + dist(&pe_e, &r.pos) / C_AIR, t + dist(&pe, &r.pos) / C_AIR);
                        let (et, ot) = (ticks(ri, ae, &mut rng), ticks(ri, ao, &mut rng));
                        events.push((ao + net(&mut rng), Event::Sync { conn: ri as u64, et, ot, em: fe.clone(), om: frame.clone() }));
                    }
                }
            } else {
                let frame = df4_altitude(ac.icao, ac.alt_ft);
                for (ri, r) in rxs.iter().enumerate() {
                    if rng.gen::<f64>() < 0.15 {
                        continue;
                    }
                    let a = t + dist(&pe, &r.pos) / C_AIR;
                    let tk = ticks(ri, a, &mut rng);
                    events.push((a + net(&mut rng), Event::Mlat { conn: ri as u64, t: tk, msg: frame.clone(), rx: 0.0 }));
                }
            }
        }
        odd = !odd;
        t += 0.25;
    }
    events.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

    let stats = Arc::new(Stats::default());
    let (out, mut sbs) = broadcast::channel(1 << 16);
    let mut eng = Engine::new(EngineConfig { shadow: true, mlat_delay: 0.9, holdout_every: 20 }, stats.clone(), out).with_abs_time(c.abs_time);
    let (mut next_tick, mut next_house) = (0.0, 10.0);
    for (at, ev) in events {
        let ev = match ev {
            Event::Mlat { conn, t, msg, .. } => Event::Mlat { conn, t, msg, rx: epoch + at },
            e => e,
        };
        while next_tick <= at {
            eng.tick_at(epoch + next_tick, next_tick >= next_house);
            if next_tick >= next_house {
                next_house += 10.0;
            }
            next_tick += 0.05;
        }
        eng.handle_at(ev, epoch + at);
    }
    eng.tick_at(epoch + c.duration + 5.0, true);

    let (mut errs, mut times, mut lines) = (Vec::new(), Vec::new(), Vec::new());
    while let Ok(line) = sbs.try_recv() {
        lines.push(line.to_string());
        let f: Vec<&str> = line.trim_end().split(',').collect();
        let icao = u32::from_str_radix(f[4], 16).unwrap_or(0);
        let Some(ac) = acs.iter().find(|a| a.icao == icao && !a.adsb) else { continue };
        let hms: Vec<f64> = f[7].split(':').map(|x| x.parse().unwrap()).collect();
        let t_fix = hms[0] * 3600.0 + hms[1] * 60.0 + hms[2] - (epoch % 86_400.0);
        if t_fix < 60.0 {
            continue;
        }
        let truth = ac.llh(t_fix);
        errs.push(haversine_m(f[14].parse().unwrap(), f[15].parse().unwrap(), truth.lat, truth.lon));
        times.push(t_fix);
    }
    Run { scored: Scored { errs, times }, stats, lines }
}

fn get(a: &std::sync::atomic::AtomicU64) -> u64 {
    a.load(std::sync::atomic::Ordering::Relaxed)
}

fn report(name: &str, r: &Run) -> (usize, f64, f64) {
    let s = &r.scored;
    let q = if s.errs.is_empty() { (0, f64::NAN, f64::NAN) } else { (s.errs.len(), s.quantile(0.5), s.quantile(0.9)) };
    let st = &r.stats;
    eprintln!(
        "{name}: scored={} p50={:.0} m p90={:.0} m outputs={} groups={} unnormalised={} pair_updates={} known_edges={} checks={} over={} suspect_events={}",
        q.0, q.1, q.2, get(&st.outputs), get(&st.groups), get(&st.groups_no_norm), get(&st.pair_updates),
        get(&st.abs_edges), get(&st.abs_checks), get(&st.abs_checks_over), get(&st.abs_suspect_events)
    );
    q
}

#[test]
fn gps_receivers_with_no_aircraft_in_common_multilaterate_only_with_abs_time() {
    // Four GPS-timed receivers and no ADS-B aircraft any two of them hear:
    // not a single clock pair.
    let base = AbsSim { gps_hear_adsb: false, ..AbsSim::new(41, 4, 0) };
    let (off, on) = std::thread::scope(|sc| {
        let off = sc.spawn(|| run_abs_sim(AbsSim { abs_time: false, ..base }));
        let on = sc.spawn(|| run_abs_sim(base));
        (off.join().unwrap(), on.join().unwrap())
    });
    let (n_off, _, _) = report("gps-only, flag off", &off);
    let (n_on, p50, p90) = report("gps-only, --abs-time", &on);
    assert_eq!(get(&on.stats.pair_updates), 0, "no clock pair at all");
    assert_eq!(n_off, 0);
    assert!(off.lines.is_empty(), "nothing to normalise with: no positions");
    assert!(n_on >= 100, "scored {n_on}");
    assert!(p50 < 100.0 && p90 < 400.0, "p50 {p50} p90 {p90}");
    assert!(get(&on.stats.abs_edges) > 0 && get(&on.stats.abs_checks) == 0);
}

#[test]
fn mixed_network_with_abs_time_is_no_worse_and_its_gps_pairs_agree() {
    // Four GPS-timed and four RTL-SDR receivers, all hearing everything: the
    // GPS pairs converge on ADS-B too, and cross-check their known edges.
    let base = AbsSim::new(43, 4, 4);
    let (off, on) = std::thread::scope(|sc| {
        let off = sc.spawn(|| run_abs_sim(AbsSim { abs_time: false, ..base }));
        let on = sc.spawn(|| run_abs_sim(base));
        (off.join().unwrap(), on.join().unwrap())
    });
    let (n_off, p50_off, p90_off) = report("mixed, flag off", &off);
    let (n_on, p50_on, p90_on) = report("mixed, --abs-time", &on);
    assert!(n_off >= 100 && n_on >= n_off * 9 / 10, "{n_off} {n_on}");
    assert!(p50_on <= p50_off + 5.0 && p90_on <= 1.1 * p90_off, "off {p50_off}/{p90_off} on {p50_on}/{p90_on}");
    assert!(get(&on.stats.abs_checks) > 100, "the GPS pairs are checked");
    assert_eq!(get(&on.stats.abs_suspect_events), 0, "and agree with their known edges");
}

#[test]
fn a_wrong_declared_delay_is_caught_by_the_cross_check() {
    // One GPS-timed receiver declares a delay 2 us off: its three GPS pairs
    // turn suspect and the receiver is excluded from known edges, the
    // positions stay as good as without the flag.
    let base = AbsSim { wrong_delay: Some((0, 2e-6)), ..AbsSim::new(43, 4, 4) };
    let (off, on) = std::thread::scope(|sc| {
        let off = sc.spawn(|| run_abs_sim(AbsSim { abs_time: false, ..base }));
        let on = sc.spawn(|| run_abs_sim(base));
        (off.join().unwrap(), on.join().unwrap())
    });
    let (_, p50_off, p90_off) = report("wrong delay, flag off", &off);
    let (n_on, p50_on, p90_on) = report("wrong delay, --abs-time", &on);
    assert_eq!(get(&on.stats.abs_suspect_events), 3, "the wrong receiver's GPS pairs, and only those");
    // /abs.json tells which receiver it is: the one in every suspect pair.
    let doc: serde_json::Value = serde_json::from_str(&on.stats.abs_json.lock().unwrap()).unwrap();
    let suspect: Vec<(String, u64)> =
        doc["receivers"].as_array().unwrap().iter().map(|r| (r["id"].as_str().unwrap().to_string(), r["pairs_suspect"].as_u64().unwrap())).collect();
    let mut expected: Vec<(String, u64)> = (0..4).map(|i| (format!("{:016x}", 0x1000 + i), if i == 0 { 3 } else { 1 })).collect();
    expected.sort();
    assert_eq!(suspect, expected);
    // ...and excludes it: no known edges for it at all; the other three
    // (one suspect pair out of three each) keep theirs.
    let excluded: Vec<&str> = doc["boards_suspect"].as_array().unwrap().iter().map(|b| b["id"].as_str().unwrap()).collect();
    assert_eq!(excluded, vec!["0000000000001000"]);
    assert_eq!((get(&on.stats.abs_boards_suspect), get(&on.stats.abs_board_events)), (1, 1));
    assert!(n_on >= 100 && p50_on <= p50_off + 10.0 && p90_on <= 1.2 * p90_off, "off {p50_off}/{p90_off} on {p50_on}/{p90_on}");
}

#[test]
fn with_the_flag_off_the_output_is_byte_identical() {
    // GPS claims present but the flag off, and the flag on with no claims,
    // give exactly the output of neither: the same lines, the same counters.
    let base = AbsSim { abs_time: false, claims: false, ..AbsSim::new(47, 4, 4) };
    let runs: Vec<Run> = std::thread::scope(|sc| {
        let h: Vec<_> = [base, AbsSim { claims: true, ..base }, AbsSim { abs_time: true, ..base }]
            .into_iter()
            .map(|c| sc.spawn(move || run_abs_sim(c)))
            .collect();
        h.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let (n, _, _) = report("identity, baseline", &runs[0]);
    assert!(n >= 100 && runs[0].lines.len() > 500, "a run with output: {n}");
    for r in &runs[1..] {
        assert!(r.lines == runs[0].lines, "different output: {} vs {} lines", r.lines.len(), runs[0].lines.len());
        for (a, b) in [(&r.stats.pair_updates, &runs[0].stats.pair_updates), (&r.stats.fixes, &runs[0].stats.fixes), (&r.stats.outputs, &runs[0].stats.outputs), (&r.stats.holdout_solved, &runs[0].stats.holdout_solved)] {
            assert_eq!(get(a), get(b));
        }
        assert_eq!(get(&r.stats.abs_edges), 0);
    }
}
