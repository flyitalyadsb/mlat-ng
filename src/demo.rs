//! `mlat-ng demo`: the real engine on simulated traffic (synth.rs), no
//! receivers and no network needed. Prints where it placed the aircraft that
//! send no ADS-B, and how far that is from where the simulation had them.

use std::fmt::Write as _;
use std::sync::Arc;

use clap::Parser;
use rand::rngs::StdRng;
use rand::SeedableRng;
use tokio::sync::{broadcast, mpsc};

use crate::engine::{Engine, EngineConfig, Stats};
use crate::geo::haversine_m;
use crate::synth::{self, Traffic};

/// 2027-01-15 08:00 UTC: far enough from midnight for the longest run.
const EPOCH: f64 = 1_800_000_000.0;
/// Clock sync settles first; positions before this are not scored.
const WARM_UP_S: u32 = 60;

#[derive(Parser, Debug)]
#[command(name = "mlat-ng demo", about = "Run the engine on simulated traffic and print its accuracy")]
struct Args {
    /// Simulated receivers, within 150 km of Milan.
    #[arg(long, default_value_t = 8, value_parser = clap::value_parser!(u32).range(4..=30))]
    receivers: u32,
    /// Simulated seconds (the first 60 are warm-up). It runs much faster than real time.
    #[arg(long, default_value_t = 180, value_parser = clap::value_parser!(u32).range(90..=600))]
    seconds: u32,
    /// Timestamp noise of each receiver, in nanoseconds (1 sigma).
    #[arg(long, default_value_t = 300, value_parser = clap::value_parser!(u32).range(0..=5000))]
    noise_ns: u32,
    /// Another seed gives other receivers and aircraft; the same seed, the same output.
    #[arg(long, default_value_t = 7)]
    seed: u64,
}

struct Fix {
    icao: u32,
    clock: String,
    lat: f64,
    lon: f64,
    error_m: f64,
}

struct Track {
    icao: u32,
    alt_ft: i32,
}

/// Every scored position of the aircraft without ADS-B, oldest first.
fn simulate(args: &Args) -> anyhow::Result<(Vec<Track>, Vec<Fix>)> {
    let duration = args.seconds as f64;
    let mut rng = StdRng::seed_from_u64(args.seed);
    let rxs = synth::receivers(&mut rng, args.receivers as usize);
    let acs = synth::aircraft(&mut rng);
    let (tx, _rx) = mpsc::channel(1);
    let traffic = Traffic { duration, jitter: args.noise_ns as f64 * 1e-9, epoch: EPOCH, sync_p: None };
    let mut events = synth::events(&mut rng, &rxs, &acs, &traffic, &tx);
    events.sort_by(|a, b| a.0.total_cmp(&b.0));

    // Room for every line of the longest run: nothing reads until the end.
    let (out, mut sbs) = broadcast::channel(1 << 16);
    let mut eng = Engine::new(EngineConfig { shadow: true, mlat_delay: 0.9, holdout_every: 20 }, Arc::new(Stats::default()), out);
    synth::drive(&mut eng, events, EPOCH, duration);

    let mut fixes = Vec::new();
    loop {
        let line = match sbs.try_recv() {
            Ok(l) => l,
            Err(broadcast::error::TryRecvError::Lagged(n)) => anyhow::bail!("{n} positions lost: output buffer too small"),
            Err(_) => break,
        };
        let f: Vec<&str> = line.trim_end().split(',').collect();
        anyhow::ensure!(f.len() > 15, "short SBS line: {line}");
        let icao = u32::from_str_radix(f[4], 16).unwrap_or(0);
        let Some(ac) = acs.iter().find(|a| a.icao == icao && !a.adsb) else { continue };
        // The position's own time, as seconds from the start.
        let mut sod = 0.0;
        for part in f[7].split(':') {
            sod = sod * 60.0 + part.parse::<f64>()?;
        }
        let t = sod - EPOCH % 86_400.0;
        if t < WARM_UP_S as f64 {
            continue;
        }
        let (lat, lon): (f64, f64) = (f[14].parse()?, f[15].parse()?);
        let truth = ac.llh(t);
        fixes.push(Fix { icao, clock: f[7].to_string(), lat, lon, error_m: haversine_m(lat, lon, truth.lat, truth.lon) });
    }
    // HH:MM:SS.mmm of one day: text order is time order.
    fixes.sort_by(|a, b| a.clock.cmp(&b.clock));
    let tracks = acs.iter().filter(|a| !a.adsb).map(|a| Track { icao: a.icao, alt_ft: a.alt_ft }).collect();
    Ok((tracks, fixes))
}

fn quantile(errors: &mut [f64], q: f64) -> f64 {
    errors.sort_by(f64::total_cmp);
    errors[((errors.len() - 1) as f64 * q) as usize]
}

fn report(args: &Args) -> anyhow::Result<String> {
    let (tracks, fixes) = simulate(args)?;
    let mut o = String::new();
    writeln!(o, "mlat-ng {} demo: SIMULATED traffic, real engine\n", env!("CARGO_PKG_VERSION"))?;
    writeln!(o, "{} receivers around Milan, unsynchronised clocks, {} ns timestamp noise", args.receivers, args.noise_ns)?;
    writeln!(o, "{} aircraft with ADS-B: they synchronise the receivers' clocks", synth::ADSB_AIRCRAFT)?;
    writeln!(o, "{} aircraft without: located from the arrival times of their replies and their altitude\n", tracks.len())?;
    writeln!(o, "{:<8}{:>10}{:>11}{:>14}{:>12}", "aircraft", "altitude", "positions", "median error", "90% within")?;
    for t in &tracks {
        let mut e: Vec<f64> = fixes.iter().filter(|f| f.icao == t.icao).map(|f| f.error_m).collect();
        let alt = format!("{} ft", t.alt_ft);
        if e.is_empty() {
            writeln!(o, "{:06X}  {alt:>10}{:>11}{:>14}{:>12}", t.icao, 0, "-", "-")?;
        } else {
            let (n, p50, p90) = (e.len(), quantile(&mut e, 0.5), quantile(&mut e, 0.9));
            writeln!(o, "{:06X}  {alt:>10}{n:>11}{:>14}{:>12}", t.icao, format!("{p50:.0} m"), format!("{p90:.0} m"))?;
        }
    }
    if !fixes.is_empty() {
        writeln!(o, "\nLast positions (simulated time):")?;
        for f in &fixes[fixes.len().saturating_sub(5)..] {
            writeln!(o, "  {}  {:06X}  {:.4}, {:.4}  {:.0} m off", f.clock, f.icao, f.lat, f.lon, f.error_m)?;
        }
    }
    writeln!(o, "\nThe errors depend on the simulated noise and geometry. They are not a")?;
    writeln!(o, "measurement of a real network: for that see the README.")?;
    Ok(o)
}

pub fn main(argv: Vec<String>) -> anyhow::Result<()> {
    // The same seed must print the same output.
    crate::hashing::set_seed(0);
    print!("{}", report(&Args::parse_from(argv))?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(extra: &[&str]) -> Args {
        Args::try_parse_from(["demo"].iter().chain(extra)).unwrap()
    }

    #[test]
    fn default_run_locates_every_aircraft_without_adsb() {
        let (tracks, fixes) = simulate(&args(&[])).unwrap();
        assert_eq!(tracks.len(), 3);
        for t in &tracks {
            let mut e: Vec<f64> = fixes.iter().filter(|f| f.icao == t.icao).map(|f| f.error_m).collect();
            assert!(e.len() >= 100, "{:06X}: {} positions", t.icao, e.len());
            assert!(quantile(&mut e, 0.5) < 100.0);
        }
    }

    #[test]
    fn same_seed_same_report() {
        assert_eq!(report(&args(&[])).unwrap(), report(&args(&[])).unwrap());
        assert_ne!(report(&args(&[])).unwrap(), report(&args(&["--seed", "8"])).unwrap());
    }

    #[test]
    fn out_of_range_options_are_refused() {
        for bad in [["--receivers", "3"], ["--seconds", "60"], ["--noise-ns", "9999"]] {
            assert!(Args::try_parse_from(["demo"].iter().chain(&bad)).is_err(), "{bad:?}");
        }
    }
}
