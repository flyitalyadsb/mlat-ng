//! Synthetic traffic: receivers with drifting, offset clocks around Milan,
//! aircraft with ADS-B (real DF17 frames, they drive clock sync) and aircraft
//! without (DF4 replies, multilaterated), and the engine driven on a simulated
//! clock. Shared by the end-to-end tests (sim.rs) and `mlat-ng demo` (demo.rs).

use std::f64::consts::PI;

use rand::rngs::StdRng;
use rand::Rng;
use tokio::sync::mpsc;

use crate::engine::Engine;
use crate::geo::{dist, ecef_to_llh, llh_to_ecef, Ecef, Llh, C_AIR, FT_TO_M};
use crate::modes;
use crate::types::{ClockType, Event, ReceiverInfo, ToClient};

/// Aircraft with ADS-B; `aircraft` lists them first, then those without.
pub(crate) const ADSB_AIRCRAFT: usize = 8;
pub(crate) const CPR_SCALE: f64 = 131_072.0;

pub(crate) fn nl(lat: f64) -> f64 {
    if lat.abs() >= 87.0 {
        return 1.0;
    }
    let a = 1.0 - (PI / 30.0).cos();
    let b = (PI / 180.0 * lat).cos().powi(2);
    (2.0 * PI / (1.0 - a / b).acos()).floor()
}

pub(crate) fn cpr_encode(lat: f64, lon: f64, odd: bool) -> (u32, u32) {
    let i = if odd { 1.0 } else { 0.0 };
    let dlat = 360.0 / (60.0 - i);
    let yz = (CPR_SCALE * lat.rem_euclid(dlat) / dlat + 0.5).floor();
    let rlat = dlat * (yz / CPR_SCALE + (lat / dlat).floor());
    let dlon = 360.0 / (nl(rlat) - i).max(1.0);
    let xz = (CPR_SCALE * lon.rem_euclid(dlon) / dlon + 0.5).floor();
    ((yz as u32) & 0x1ffff, (xz as u32) & 0x1ffff)
}

/// Q=1 altitude code, 25 ft steps.
pub(crate) fn alt_n(alt_ft: i32) -> u32 {
    ((alt_ft + 1000) / 25) as u32
}

pub(crate) fn set_parity(frame: &mut [u8], xor: u32) {
    let n = frame.len();
    frame[n - 3] = 0;
    frame[n - 2] = 0;
    frame[n - 1] = 0;
    let crc = modes::crc_residual(frame) ^ xor;
    frame[n - 3] = (crc >> 16) as u8;
    frame[n - 2] = (crc >> 8) as u8;
    frame[n - 1] = crc as u8;
}

pub(crate) fn df17_position(icao: u32, lat: f64, lon: f64, alt_ft: i32, odd: bool) -> Vec<u8> {
    let (yz, xz) = cpr_encode(lat, lon, odd);
    let n = alt_n(alt_ft);
    let ac12 = ((n & 0x7f0) << 1) | 0x010 | (n & 0x00f);
    // ME: TC(5)=11 SS(2)=0 SAF(1)=0 ALT(12) T(1)=0 F(1) LAT(17) LON(17)
    let me: u64 = (11u64 << 51) | ((ac12 as u64) << 36) | ((odd as u64) << 34) | ((yz as u64) << 17) | xz as u64;
    let mut f = vec![0u8; 14];
    f[0] = (17 << 3) | 5;
    f[1] = (icao >> 16) as u8;
    f[2] = (icao >> 8) as u8;
    f[3] = icao as u8;
    for i in 0..7 {
        f[4 + i] = (me >> (48 - 8 * i)) as u8;
    }
    set_parity(&mut f, 0);
    f
}

pub(crate) fn df4_altitude(icao: u32, alt_ft: i32) -> Vec<u8> {
    let n = alt_n(alt_ft);
    let ac13 = ((n & 0x7e0) << 2) | ((n & 0x010) << 1) | 0x0010 | (n & 0x00f);
    let mut f = vec![0u8; 7];
    f[0] = 4 << 3; // DF4, FS=0
    f[1] = 0; // DR, UM
    f[2] = (ac13 >> 8) as u8 & 0x1f;
    f[3] = ac13 as u8;
    set_parity(&mut f, icao);
    f
}

/// DF5 identity reply with the squawk's ID13 bits (C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4).
pub(crate) fn df5_identity(icao: u32, squawk: u16) -> Vec<u8> {
    let d = |i: u32| ((squawk as u32) >> (12 - 4 * i)) & 0xf; // decimal-looking octal digits A,B,C,D
    let (a, b, c, dd) = (d(0), d(1), d(2), d(3));
    let bit = |v: u32, k: u32| (v >> k) & 1;
    let id13 = (bit(c, 0) << 12) | (bit(a, 0) << 11) | (bit(c, 1) << 10) | (bit(a, 1) << 9) | (bit(c, 2) << 8)
        | (bit(a, 2) << 7) | (bit(b, 0) << 5) | (bit(dd, 0) << 4) | (bit(b, 1) << 3) | (bit(dd, 1) << 2)
        | (bit(b, 2) << 1) | bit(dd, 2);
    let mut f = vec![0u8; 7];
    f[0] = 5 << 3;
    f[2] = (id13 >> 8) as u8 & 0x1f;
    f[3] = id13 as u8;
    set_parity(&mut f, icao);
    f
}

/// mlat-client's false_ac frame for a Mode A/C payload written as 0xABCD.
pub(crate) fn false_ac_frame(code: u16) -> Vec<u8> {
    let digits = format!("{code:04x}");
    let v: u32 = format!("{digits}00").parse::<u32>().unwrap() % 1_000_000;
    vec![0x5d, (v >> 16) as u8, (v >> 8) as u8, v as u8, 0xa4, 0x92, 0x4f]
}

pub(crate) struct SimRx {
    pub(crate) pos: Ecef,
    pub(crate) offset: f64,
    pub(crate) drift: f64,
}

impl SimRx {
    /// Clock counter reading (12 MHz) for a true arrival time, with jitter.
    pub(crate) fn ticks(&self, tau: f64, rng: &mut StdRng, jitter: f64) -> f64 {
        let noise: f64 = (0..12).map(|_| rng.gen::<f64>() - 0.5).sum::<f64>() * jitter;
        ((tau + self.offset) * (1.0 + self.drift) + noise) * 12e6
    }
}

pub(crate) struct SimAc {
    pub(crate) icao: u32,
    pub(crate) start: Llh,
    /// m/s east, north
    pub(crate) vel: (f64, f64),
    pub(crate) alt_ft: i32,
    pub(crate) adsb: bool,
    /// Mode S identity (DF5) and Mode A replies with this code (0xABCD).
    pub(crate) squawk: Option<u16>,
    /// Mode A/C only: no Mode S frames at all.
    pub(crate) modeac_only: bool,
}

impl SimAc {
    pub(crate) fn llh(&self, t: f64) -> Llh {
        let dlat = self.vel.1 * t / 111_320.0;
        let dlon = self.vel.0 * t / (111_320.0 * self.start.lat.to_radians().cos());
        Llh { lat: self.start.lat + dlat, lon: self.start.lon + dlon, alt: self.alt_ft as f64 * FT_TO_M }
    }
}

/// Receivers in a ~150 km disc around Milan.
pub(crate) fn receivers(rng: &mut StdRng, n_rx: usize) -> Vec<SimRx> {
    (0..n_rx)
        .map(|i| {
            let a = 2.0 * PI * i as f64 / n_rx as f64 + rng.gen::<f64>() * 0.3;
            let r = 40e3 + rng.gen::<f64>() * 110e3;
            let lat = 45.46 + r * a.sin() / 111_320.0;
            let lon = 9.19 + r * a.cos() / (111_320.0 * 45.46f64.to_radians().cos());
            SimRx {
                pos: llh_to_ecef(Llh { lat, lon, alt: 100.0 + rng.gen::<f64>() * 300.0 }),
                offset: rng.gen::<f64>() * 5000.0,
                drift: (rng.gen::<f64>() - 0.5) * 80e-6,
            }
        })
        .collect()
}

/// Eight aircraft with ADS-B, then three without.
pub(crate) fn aircraft(rng: &mut StdRng) -> Vec<SimAc> {
    let mut acs: Vec<SimAc> = Vec::new();
    for i in 0..ADSB_AIRCRAFT as u32 {
        let a = rng.gen::<f64>() * 2.0 * PI;
        acs.push(SimAc {
            icao: 0x4C0000 + i,
            start: Llh { lat: 45.2 + rng.gen::<f64>() * 0.6, lon: 8.8 + rng.gen::<f64>() * 0.8, alt: 0.0 },
            vel: (230.0 * a.cos(), 230.0 * a.sin()),
            alt_ft: 30_000 + 1000 * i as i32,
            adsb: true,
            squawk: None,
            modeac_only: false,
        });
    }
    for i in 0..3 {
        let a = rng.gen::<f64>() * 2.0 * PI;
        acs.push(SimAc {
            icao: 0x3C1000 + i,
            start: Llh { lat: 45.3 + rng.gen::<f64>() * 0.4, lon: 8.9 + rng.gen::<f64>() * 0.6, alt: 0.0 },
            vel: (200.0 * a.cos(), 200.0 * a.sin()),
            alt_ft: 24_000 + 2000 * i as i32,
            adsb: false,
            squawk: None,
            modeac_only: false,
        });
    }
    acs
}

pub(crate) fn receiver_info(rx: &SimRx, i: usize) -> ReceiverInfo {
    let l = ecef_to_llh(rx.pos);
    ReceiverInfo {
        user: format!("rx{i}"),
        uuid: None,
        lat: l.lat,
        lon: l.lon,
        alt: l.alt,
        clock: ClockType::Dump1090,
        privacy: false,
        source_ip: "127.0.0.1".into(),
        source_port: String::new(),
        client_version: "sim".into(),
        compress: "none",
        connection: String::new(),
        msgs: Default::default(),
        serve: None,
        abs: None,
    }
}

pub(crate) struct Traffic {
    pub(crate) duration: f64,
    /// Timestamp noise, seconds.
    pub(crate) jitter: f64,
    /// Unix time of the simulation's start.
    pub(crate) epoch: f64,
    /// Each receiver hears each ADS-B position pair with this probability
    /// (every one when None).
    pub(crate) sync_p: Option<f64>,
}

/// What the receivers send, each event with its server arrival time (not
/// sorted).
pub(crate) fn events(rng: &mut StdRng, rxs: &[SimRx], acs: &[SimAc], tr: &Traffic, tx: &mpsc::Sender<ToClient>) -> Vec<(f64, Event)> {
    let mut events: Vec<(f64, Event)> = Vec::new();
    for i in 0..rxs.len() {
        events.push((0.0, Event::Connect { conn: i as u64, info: receiver_info(&rxs[i], i), tx: tx.clone() }));
        events.push((0.01, Event::Seen { conn: i as u64, icao: acs.iter().map(|a| a.icao).collect() }));
    }
    let net = |rng: &mut StdRng| 0.02 + rng.gen::<f64>() * 0.08;
    let mut t = 1.0;
    let mut odd = false;
    let mut last_even: Vec<Option<(f64, Vec<u8>)>> = vec![None; acs.len()];
    while t < tr.duration {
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
                        if tr.sync_p.is_some_and(|p| rng.gen::<f64>() >= p) {
                            continue;
                        }
                        let ae = te + dist(&pe_e, &r.pos) / C_AIR;
                        let ao = t + dist(&pe, &r.pos) / C_AIR;
                        events.push((
                            ao + net(rng),
                            Event::Sync {
                                conn: ri as u64,
                                et: r.ticks(ae, rng, tr.jitter),
                                ot: r.ticks(ao, rng, tr.jitter),
                                em: fe.clone(),
                                om: frame.clone(),
                            },
                        ));
                    }
                }
            } else {
                let mut frames = Vec::new();
                if !ac.modeac_only {
                    frames.push(df4_altitude(ac.icao, ac.alt_ft));
                }
                if let Some(sq) = ac.squawk {
                    if !ac.modeac_only && odd {
                        frames.push(df5_identity(ac.icao, sq));
                    }
                    frames.push(false_ac_frame(sq));
                }
                for frame in frames {
                for (ri, r) in rxs.iter().enumerate() {
                    if rng.gen::<f64>() < 0.15 {
                        continue; // not every receiver hears every reply
                    }
                    let a = t + dist(&pe, &r.pos) / C_AIR;
                    events.push((
                        a + net(rng),
                        Event::Mlat { conn: ri as u64, t: r.ticks(a, rng, tr.jitter), msg: frame.clone(), rx: tr.epoch + a },
                    ));
                }
                }
            }
        }
        odd = !odd;
        t += 0.25;
    }
    events
}

/// Feed sorted events to the engine on the simulated clock.
pub(crate) fn drive(eng: &mut Engine, events: Vec<(f64, Event)>, epoch: f64, duration: f64) {
    let mut next_tick = 0.0;
    let mut next_house = 10.0;
    for (at, ev) in events {
        // the Mlat events carry their own wall time; keep `rx` consistent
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
    eng.tick_at(epoch + duration + 5.0, true);
}
