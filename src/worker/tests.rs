use super::*;
use crate::solver::testutil::llh;

fn cold_start(longitude: f64) -> (Worker, broadcast::Receiver<Arc<str>>, Effects) {
    // Four sites, two Milan antennas 2.3 m apart, and a 20 us error at Genoa.
    let rx = [
        llh(45.46, 9.19, 150.0), llh(45.46, 9.19003, 150.0),
        llh(45.07, 7.687, 260.0), llh(44.494, 11.343, 80.0), llh(44.405, 8.946, 40.0),
    ];
    let truth = llh(45.5, longitude, 9000.0);
    let mut meas: Vec<_> = rx.iter().enumerate().map(|(i, rx)| Meas {
        rx: *rx, t: 1000.0 + dist(rx, &truth) / C_AIR + if i == 4 { 20e-6 } else { 0.0 },
    }).collect();
    meas.sort_by(|a, b| a.t.total_cmp(&b.t));
    let cov = DMatrix::from_diagonal_element(5, 5, (0.2e-6f64).powi(2));
    let (out, port) = broadcast::channel(4);
    let mut worker = Worker::new(Arc::new(Stats::default()), out);
    worker.aircraft.entry(1).or_default();
    let mut fx = Effects::default();
    let mut cx = Cx { alt_model: &AltModel::default(), coverage: &Coverage::default(), rx: &[], seeing: &[], fx: &mut fx };
    let ctx = GroupCtx { df: 4, clusters: 1, copies: 5, edges: 4, dropped: 0, sites: distinct_sites(&meas), t_clock: Some(1000.0) };
    worker.update_aircraft(1, &meas, &cov, Some((9000.0, 80.0)), 1000.0, 1001.0, &[1,2,3,4,5], &ctx, &mut cx);
    (worker, port, fx)
}

#[test]
fn dropping_the_fourth_site_cannot_start_a_track() {
    let (worker, mut port, fx) = cold_start(9.1);
    assert_eq!(worker.stats.tracks_refused_dof0.load(Ordering::Relaxed), 1);
    assert!(worker.aircraft[&1].track.is_none());
    assert!(fx.used.is_empty());
    assert!(port.try_recv().is_err());
}

#[test]
fn a_single_redundant_site_needs_track_confirmation() {
    // The first fit is 12 km from truth with an estimated error of only 162 m.
    let (worker, mut port, _) = cold_start(9.5);
    assert!(worker.aircraft[&1].track.is_some());
    assert!(port.try_recv().is_err());
}
