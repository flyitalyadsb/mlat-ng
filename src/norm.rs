//! Bring the arrival times of one transmission, measured by different
//! receivers on unsynchronised clocks, into one common timebase.
//!
//! mlat-server walks a minimum spanning tree of the clock pairs: k-1 edges out
//! of up to k(k-1)/2, so every other pair's information is thrown away and one
//! bad edge silently shifts a whole subtree. Here every usable pair is an
//! equation c_i - c_j = theta_ij (c = per-receiver correction to the common
//! timebase), solved jointly by weighted least squares. Redundant edges average
//! out noise, an inconsistent edge shows up as a large residual and is dropped,
//! and the solution comes with its covariance, which the solver uses in full:
//! corrections that share edges have correlated errors.
//!
//! Bridges. Receivers whose own clock pairs do not connect them to the rest
//! of the group used to be dropped: on a 60 s capture (2026-10-25) that was
//! 14% of all receiver copies, 41% of the 2-receiver groups (the typical
//! Mode-S-only aircraft) and a quarter of the 4-5 receiver groups fell below
//! the 4 a fix needs. The graph extends beyond the group, so the engine may
//! add up to two receivers that did NOT hear the transmission but hold usable
//! pairs with members in different components (`choose_bridges`): nodes
//! without copies that only carry clock offsets (2-hop paths). Only when the
//! group's own graph is disconnected: offered to every group, bridges made
//! even the already-connected ones worse (matched fixes p50 85 -> 90 m),
//! because each pair model carries its own small biases (receiver position,
//! reference geometry) that a direct edge shares with the measurement and a
//! 2-hop path does not; their predicted variances do not include them. As a
//! last resort for disconnected groups they recovered +3% fixes and +8.6%
//! Mode-S-only aircraft on a 10-minute capture, accuracy unchanged.
//!
//! Drift within a group. A group holds every copy of the same bytes over
//! `mlat_delay`, so a receiver can have several copies of repeated identical
//! frames (DF4/DF5/DF11 of an aircraft whose reply has not changed) up to
//! ~1 s apart. The edges are read at each node's first copy; applying that
//! one correction to the later copies too left them off by drift x elapsed
//! time (tens of ppm on RTL-SDR sticks: microseconds, kilometres of range).
//! `normalize_with_rates` solves the per-node rates from the pair drifts with
//! the same normal equations and carries each copy from its node's first one.

use crate::hashing::HashMap;
use std::hash::Hash;

use nalgebra::DMatrix;

use crate::geo::{dist, Ecef, C_AIR};

/// A receiver taking part in a group.
#[derive(Debug, Clone, Copy)]
pub struct Node {
    pub pos: Ecef,
    /// 1-sigma timestamp jitter of this receiver, seconds.
    pub jitter: f64,
}

/// One received copy: which node, and its local clock time in seconds.
#[derive(Debug, Clone, Copy)]
pub struct Copy {
    pub node: usize,
    pub s: f64,
}

#[derive(Debug, Clone)]
pub struct Normalized {
    /// Indices into the input `copies` that made it into the common timebase.
    pub copies: Vec<usize>,
    /// Arrival time of each of those copies in the common timebase, seconds.
    pub t: Vec<f64>,
    /// Covariance of `t`, seconds^2.
    pub cov: DMatrix<f64>,
    /// Edges used / dropped as inconsistent.
    pub edges: usize,
    pub dropped: usize,
}

/// Normalised residual (squared, in sigmas) above which an edge is treated as
/// inconsistent with the others and dropped.
const EDGE_OUTLIER2: f64 = 25.0;
/// Inconsistent edges dropped per group at most. 3 was too few for the large
/// groups seen in production, where several young pairs disagree at once.
const MAX_DROPPED: usize = 8;

struct Edge {
    i: usize,
    j: usize,
    theta: f64,
    var: f64,
    /// d(theta)/d(s_i), s/s.
    rate: f64,
}

fn components(n: usize, edges: &[Edge]) -> Vec<usize> {
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for e in edges {
        let (a, b) = (find(&mut parent, e.i), find(&mut parent, e.j));
        if a != b {
            parent[a] = b;
        }
    }
    (0..n).map(|x| find(&mut parent, x)).collect()
}

/// `edge(i, j)` for node indices i < j returns (theta, var) with
/// s_j - s_i ~= theta for simultaneous events, evaluated at node i's time of
/// this group, or None when that pair is not usable. Clocks are taken as not
/// drifting within the group: see `normalize_with_rates`.
pub fn normalize(
    nodes: &[Node],
    copies: &[Copy],
    mut edge: impl FnMut(usize, usize) -> Option<(f64, f64)>,
) -> Option<Normalized> {
    // A constant-offset edge is valid at any local time, including on bridges.
    let mut anchors = vec![0.0; nodes.len()];
    for c in copies {
        anchors[c.node] = c.s;
    }
    normalize_with_rates(nodes, copies, &anchors, |i, j| edge(i, j).map(|(theta, var)| (theta, var, 0.0)))
}

/// As `normalize`, with `edge(i, j)` = (theta, var, rate), rate =
/// d(theta)/d(s_i) in s/s. "Node i's time of this group" is its first copy in
/// `copies` (engine::freeze reads the edges there); a node's later copies are
/// carried from it with the per-node rate solved from the pair rates.
pub fn normalize_with_rates(
    nodes: &[Node],
    copies: &[Copy],
    anchors: &[f64],
    mut edge: impl FnMut(usize, usize) -> Option<(f64, f64, f64)>,
) -> Option<Normalized> {
    let n = nodes.len();
    if n < 2 || copies.len() < 2 || anchors.len() != n {
        return None;
    }
    let mut edges = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            if let Some((theta, var, rate)) = edge(i, j) {
                if var.is_finite() && var > 0.0 && theta.is_finite() && rate.is_finite() && rate > -1.0 {
                    edges.push(Edge { i, j, theta, var, rate });
                }
            }
        }
    }
    let mut dropped = 0;
    // Nodes that heard the transmission: bridge nodes (no copies) must not
    // make a component look bigger than it is.
    let mut has_copy = vec![false; n];
    for c in copies {
        has_copy[c.node] = true;
    }
    // A single pair already supplies the complete affine map into node 1.
    // Its offset uncertainty is shared by every copy converted from node 0.
    if n == 2 && has_copy[0] && has_copy[1] {
        let e = edges.first()?;
        let slope = 1.0 + e.rate;
        let t = copies.iter().map(|c| {
            if c.node == 0 { anchors[0] + e.theta + slope * (c.s - anchors[0]) } else { c.s }
        }).collect();
        let cov = DMatrix::from_fn(copies.len(), copies.len(), |i, j| {
            let shared = if copies[i].node == 0 && copies[j].node == 0 { e.var } else { 0.0 };
            let jitter = if copies[i].node == 0 { slope * nodes[0].jitter } else { nodes[1].jitter };
            shared + if i == j { jitter * jitter } else { 0.0 }
        });
        return Some(Normalized { copies: (0..copies.len()).collect(), t, cov, edges: 1, dropped: 0 });
    }
    loop {
        if edges.is_empty() {
            return None;
        }
        // Largest connected component of the usable-pair graph, counted in
        // nodes that heard the transmission.
        let comp = components(n, &edges);
        let mut size = vec![0usize; n];
        for (x, &c) in comp.iter().enumerate() {
            if has_copy[x] {
                size[c] += 1;
            }
        }
        let best = (0..n).max_by_key(|&c| size[c]).unwrap();
        if size[best] < 2 {
            return None;
        }
        let members: Vec<usize> = (0..n).filter(|&x| comp[x] == best).collect();
        let mut slot = vec![usize::MAX; n];
        // Reference = best-connected member (keeps the system well conditioned).
        let mut degree = vec![0usize; n];
        for e in &edges {
            if comp[e.i] == best {
                degree[e.i] += 1;
                degree[e.j] += 1;
            }
        }
        let reference = *members.iter().max_by_key(|&&m| degree[m]).unwrap();
        let mut k = 0;
        for &m in &members {
            if m != reference {
                slot[m] = k;
                k += 1;
            }
        }
        // The graph Laplacian serves both the relative clock slopes and the
        // normalized times of the anchors. The reference anchors both solves.
        let mut a = DMatrix::<f64>::zeros(k, k);
        let mut b = nalgebra::DVector::<f64>::zeros(k);
        let used: Vec<&Edge> = edges.iter().filter(|e| comp[e.i] == best).collect();
        for e in &used {
            let w = 1.0 / e.var;
            let (si, sj) = (slot[e.i], slot[e.j]);
            let rate_rhs = w * e.rate.ln_1p();
            if si != usize::MAX {
                a[(si, si)] += w;
                b[si] += rate_rhs;
            }
            if sj != usize::MAX {
                a[(sj, sj)] += w;
                b[sj] -= rate_rhs;
            }
            if si != usize::MAX && sj != usize::MAX {
                a[(si, sj)] -= w;
                a[(sj, si)] -= w;
            }
        }
        let chol = a.cholesky()?;
        let mut scales = vec![1.0; n];
        if b.iter().any(|&v| v != 0.0) {
            let log_scale = chol.solve(&b);
            for &m in &members {
                if m != reference {
                    scales[m] = log_scale[slot[m]].exp();
                }
            }
        }
        // At anchor i, j reads anchor_i + theta. Its elapsed time since
        // anchor j, scaled into reference seconds, is the difference between
        // the two normalized anchor times, even when they are 0.8 s apart.
        let delta = |e: &Edge| scales[e.j] * ((anchors[e.i] - anchors[e.j]) + e.theta);
        b.fill(0.0);
        for e in &used {
            let rhs = delta(e) / e.var;
            if e.i != reference {
                b[slot[e.i]] += rhs;
            }
            if e.j != reference {
                b[slot[e.j]] -= rhs;
            }
        }
        let c = chol.solve(&b);
        let corr = |m: usize| if m == reference { 0.0 } else { c[slot[m]] };

        // Robustness: with redundant edges, drop the single worst outlier and
        // re-solve. A spanning tree (edges == members - 1) has zero residuals
        // by construction, so nothing can be learnt there.
        if used.len() + 1 > members.len() {
            let mut worst = None;
            let mut worst_r2 = EDGE_OUTLIER2;
            for (idx, e) in edges.iter().enumerate() {
                if comp[e.i] != best {
                    continue;
                }
                let r = corr(e.i) - corr(e.j) - delta(e);
                let r2 = r * r / e.var;
                if r2 > worst_r2 {
                    worst_r2 = r2;
                    worst = Some(idx);
                }
            }
            if let Some(idx) = worst {
                if dropped < MAX_DROPPED {
                    edges.swap_remove(idx);
                    dropped += 1;
                    continue;
                }
            }
        }

        // Arrival times of the copies whose receiver is in the component.
        let sel: Vec<usize> = (0..copies.len()).filter(|&q| comp[copies[q].node] == best).collect();
        if sel.len() < 2 {
            return None;
        }
        let cov_c = chol.inverse();
        let m = sel.len();
        let mut t = Vec::with_capacity(m);
        let mut cov = DMatrix::<f64>::zeros(m, m);
        for (r, &q) in sel.iter().enumerate() {
            let node = copies[q].node;
            t.push(anchors[reference] + (corr(node) + scales[node] * (copies[q].s - anchors[node])));
            for (cidx, &q2) in sel.iter().enumerate() {
                let node2 = copies[q2].node;
                if node != reference && node2 != reference {
                    cov[(r, cidx)] = cov_c[(slot[node], slot[node2])];
                }
            }
            cov[(r, r)] += (scales[node] * nodes[node].jitter).powi(2);
        }
        return Some(Normalized { copies: sel, t, cov, edges: used.len(), dropped });
    }
}

/// Bridge receivers for a group whose own clock graph is disconnected.
///
/// `comp[i]` is the component of member i in the members' own usable-pair
/// graph; `links` are usable pairs (candidate, member index) with receivers
/// outside the group. Empty when the members are already connected. Else up
/// to `max` candidates that join at least two different components, those
/// joining the most first (then by key, for determinism).
pub fn choose_bridges<K: std::marker::Copy + Ord + Hash>(comp: &[usize], links: impl IntoIterator<Item = (K, usize)>, max: usize) -> Vec<K> {
    if max == 0 || comp.iter().all(|&c| c == comp[0]) {
        return Vec::new();
    }
    let mut joined: HashMap<K, Vec<usize>> = HashMap::default();
    for (k, member) in links {
        let Some(&c) = comp.get(member) else { continue };
        let v = joined.entry(k).or_default();
        if !v.contains(&c) {
            v.push(c);
        }
    }
    let mut c: Vec<(K, usize)> = joined.into_iter().map(|(k, v)| (k, v.len())).filter(|&(_, n)| n >= 2).collect();
    c.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    c.into_iter().take(max).map(|(k, _)| k).collect()
}

/// Components of `n` members under the edges for which `linked(i, j)`.
pub fn member_components(n: usize, mut linked: impl FnMut(usize, usize) -> bool) -> Vec<usize> {
    let mut edges = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            if linked(i, j) {
                edges.push(Edge { i, j, theta: 0.0, var: 1.0, rate: 0.0 });
            }
        }
    }
    components(n, &edges)
}

/// Split normalised copies into clusters that can be the same transmission.
///
/// Identical bytes do not mean one transmission: DF11 all-call replies repeat
/// bit for bit, and so do Mode A/C replies, so one message group can hold
/// several transmissions. Two copies can come from one transmission only if
/// their time difference is within the light time between the receivers
/// (plus margin). Clusters with fewer than `min` distinct receivers are
/// dropped. Returns indices into `norm.copies` / `norm.t`.
pub fn clusters(norm: &Normalized, copies: &[Copy], nodes: &[Node], min: usize) -> Vec<Vec<usize>> {
    let mut order: Vec<usize> = (0..norm.t.len()).collect();
    order.sort_by(|&a, &b| norm.t[a].partial_cmp(&norm.t[b]).unwrap_or(std::cmp::Ordering::Equal));
    let mut taken = vec![false; order.len()];
    let mut out = Vec::new();
    for start in 0..order.len() {
        let first = order[start];
        if taken[first] {
            continue;
        }
        let mut cl = vec![first];
        taken[first] = true;
        for &cand in &order[start + 1..] {
            if taken[cand] {
                continue;
            }
            // Sorted: once the gap exceeds the largest plausible light time
            // (2 ms ~ 600 km) nothing later can join.
            if norm.t[cand] - norm.t[first] > 2.5e-3 {
                break;
            }
            let nc = copies[norm.copies[cand]].node;
            let ok = cl.iter().all(|&m| {
                let nm = copies[norm.copies[m]].node;
                if nm == nc {
                    return false;
                }
                let d = dist(&nodes[nm].pos, &nodes[nc].pos);
                let variance = norm.cov[(m, m)] + norm.cov[(cand, cand)] - 2.0 * norm.cov[(m, cand)];
                let sigma = variance.max(0.0).sqrt();
                (norm.t[cand] - norm.t[m]).abs() <= (d * 1.05 + 1000.0) / C_AIR + 4.0 * sigma
            });
            if ok {
                cl.push(cand);
                taken[cand] = true;
            }
        }
        if cl.len() >= min {
            out.push(cl);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geo::{llh_to_ecef, Llh};

    fn node(lat: f64, lon: f64) -> Node {
        Node { pos: llh_to_ecef(Llh { lat, lon, alt: 100.0 }), jitter: 0.5e-6 }
    }

    #[test]
    fn joint_solution_recovers_offsets() {
        // True corrections c (s); local times s_i = tau - c_i.
        let c = [0.0, 0.25, -3.5, 10.0];
        let nodes: Vec<Node> = (0..4).map(|i| node(45.0 + i as f64 * 0.3, 9.0)).collect();
        let tau = 1000.0;
        let copies: Vec<Copy> = (0..4).map(|i| Copy { node: i, s: tau - c[i] }).collect();
        // theta_ij = s_j - s_i = c_i - c_j, with a little noise on one edge
        let n = normalize(&nodes, &copies, |i, j| {
            let noise = if (i, j) == (0, 3) { 0.3e-6 } else { 0.0 };
            Some((c[i] - c[j] + noise, (0.3e-6f64).powi(2)))
        })
        .unwrap();
        assert_eq!(n.t.len(), 4);
        for w in n.t.windows(2) {
            assert!((w[0] - w[1]).abs() < 0.2e-6, "{:?}", n.t);
        }
    }

    #[test]
    fn repeated_copies_follow_the_clock_drift() {
        // Local clocks s_i = a_i + (1 + k_i) tau, tens of ppm apart (RTL-SDR
        // sticks). The same frame is sent three times 0.4 s apart and every
        // receiver hears each one (propagation left out: arrivals simultaneous).
        let a = [0.0, 3.25, -7.5];
        let k = [0.0, 20e-6, -35e-6];
        let nodes: Vec<Node> = (0..3).map(|i| node(45.0, 9.0 + i as f64 * 0.1)).collect();
        let taus = [100.0, 100.4, 100.8];
        let mut copies = vec![];
        for &tau in &taus {
            for i in 0..3 {
                copies.push(Copy { node: i, s: a[i] + (1.0 + k[i]) * tau });
            }
        }
        // Edges as engine::freeze reads them: at each node's first copy.
        let s_first: Vec<f64> = (0..3).map(|i| a[i] + (1.0 + k[i]) * taus[0]).collect();
        let theta = |i: usize, j: usize, s_i: f64| a[j] + (1.0 + k[j]) * (s_i - a[i]) / (1.0 + k[i]) - s_i;
        let rate = |i: usize, j: usize| (1.0 + k[j]) / (1.0 + k[i]) - 1.0;
        let var = (30e-9f64).powi(2);
        let spread = |n: &Normalized| -> Vec<f64> {
            (0..taus.len()).map(|tx| {
                let ts: Vec<f64> = (0..3).map(|i| n.t[n.copies.iter().position(|&q| q == tx * 3 + i).unwrap()]).collect();
                ts.iter().cloned().fold(f64::MIN, f64::max) - ts.iter().cloned().fold(f64::MAX, f64::min)
            }).collect()
        };
        let fixed = normalize_with_rates(&nodes, &copies, &s_first, |i, j| Some((theta(i, j, s_first[i]), var, rate(i, j)))).unwrap();
        for (tx, d) in spread(&fixed).iter().enumerate() {
            assert!(*d < 1e-9, "transmission {tx}: copies {d:e} s apart after the rates");
        }
        // Without the rates only the first transmission lines up: the later
        // copies are off by drift x elapsed time (55 ppm x 0.8 s = 44 us).
        let stale = normalize(&nodes, &copies, |i, j| Some((theta(i, j, s_first[i]), var))).unwrap();
        let d = spread(&stale);
        assert!(d[0] < 1e-9 && d[1] > 10e-6 && d[2] > 30e-6, "{d:?}");
    }

    #[test]
    fn staggered_first_receptions_keep_consistent_clock_cycles() {
        let nodes = [node(45.0, 9.0); 3];
        let slopes = [1.0, 1.0 + 20e-6, 1.0 - 35e-6];
        let offsets = [10.0, 2000.0, 41.0];
        for order in [[0, 1, 2], [1, 2, 0], [2, 0, 1]] {
            let clock = |i: usize, t| offsets[order[i]] + slopes[order[i]] * t;
            let first = [100.0, 100.4, 100.8];
            let anchors = std::array::from_fn::<_, 3, _>(|i| clock(i, first[i]));
            let mut copies: Vec<_> = (0..3).map(|node| Copy { node, s: anchors[node] }).collect();
            copies.extend((0..3).map(|node| Copy { node, s: clock(node, 101.0) }));
            let edge = |i: usize, j: usize| {
                let theta = clock(j, first[i]) - anchors[i];
                Some((theta, (30e-9f64).powi(2), slopes[order[j]] / slopes[order[i]] - 1.0))
            };
            let norm = normalize_with_rates(&nodes, &copies, &anchors, edge).unwrap();
            assert_eq!(norm.dropped, 0);
            assert_eq!(norm.edges, 3);
            for i in 3..6 {
                assert!((norm.t[i] - norm.t[3]).abs() < 1e-9);
            }
            // Even with just one copy per node, the firsts can be from
            // different transmissions. Their spacing still needs clock rates.
            let singles = normalize_with_rates(&nodes, &copies[..3], &anchors, edge).unwrap();
            for i in 0..3 {
                let expected = (first[i] - first[2]) * slopes[order[2]];
                assert!((singles.t[i] - singles.t[2] - expected).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn drops_an_inconsistent_edge() {
        let c = [0.0, 1.0, 2.0, 3.0, 4.0];
        let nodes: Vec<Node> = (0..5).map(|i| node(45.0, 9.0 + i as f64 * 0.2)).collect();
        let copies: Vec<Copy> = (0..5).map(|i| Copy { node: i, s: 50.0 - c[i] }).collect();
        let n = normalize(&nodes, &copies, |i, j| {
            let bad = if (i, j) == (1, 3) { 20e-6 } else { 0.0 };
            Some((c[i] - c[j] + bad, (0.3e-6f64).powi(2)))
        })
        .unwrap();
        assert_eq!(n.dropped, 1);
        for w in n.t.windows(2) {
            assert!((w[0] - w[1]).abs() < 0.1e-6);
        }
    }

    #[test]
    fn largest_component_only() {
        let nodes: Vec<Node> = (0..4).map(|i| node(45.0, 9.0 + i as f64)).collect();
        let copies: Vec<Copy> = (0..4).map(|i| Copy { node: i, s: 1.0 }).collect();
        // 0-1-2 connected, 3 isolated
        let n = normalize(&nodes, &copies, |i, j| if j < 3 { Some((0.0, 1e-13)) } else { None }).unwrap();
        assert_eq!(n.copies, vec![0, 1, 2]);
    }

    #[test]
    fn bridges_only_for_disconnected_groups() {
        // Connected (one component): never, whatever the candidates.
        assert!(choose_bridges(&[0, 0, 0], [(10u64, 0), (10, 1), (11, 2)], 2).is_empty());
        // Two components {0,1} and {2}: a receiver linked to both is chosen,
        // one linked to a single component is not.
        let comp = member_components(3, |i, j| (i, j) == (0, 1));
        assert_ne!(comp[0], comp[2]);
        let b = choose_bridges(&comp, [(20u64, 0), (20, 2), (21, 0), (21, 1), (22, 1), (22, 2)], 2);
        assert_eq!(b, vec![20, 22]);
        // At most `max`, the one joining most components first.
        let comp = vec![0, 1, 2];
        let b = choose_bridges(&comp, [(5u64, 0), (5, 1), (6, 0), (6, 1), (6, 2), (7, 1), (7, 2)], 1);
        assert_eq!(b, vec![6]);
    }

    #[test]
    fn a_bridge_node_joins_copies_but_does_not_count_as_one() {
        // Nodes 0 and 1 heard it but share no pair; node 2 (a bridge, no
        // copy) has pairs with both. Corrections: c = [0, 1.0, 0.5].
        let c = [0.0, 1.0, 0.5];
        let nodes: Vec<Node> = (0..3).map(|i| node(45.0, 9.0 + i as f64 * 0.2)).collect();
        let copies = vec![Copy { node: 0, s: 10.0 - c[0] }, Copy { node: 1, s: 10.0 - c[1] }];
        let n = normalize(&nodes, &copies, |i, j| if (i, j) == (0, 1) { None } else { Some((c[i] - c[j], 1e-14)) }).unwrap();
        assert_eq!(n.copies, vec![0, 1]);
        assert!((n.t[0] - n.t[1]).abs() < 1e-9, "{:?}", n.t);
        // Without the bridge the two cannot be normalised together.
        let alone = normalize(&nodes[..2], &copies, |_, _| None);
        assert!(alone.is_none());
        // A component of bridges with a single member never wins over two
        // members: members 0, 1 linked; member 2 linked to bridges 3, 4.
        let nodes: Vec<Node> = (0..5).map(|i| node(45.0, 9.0 + i as f64 * 0.2)).collect();
        let copies: Vec<Copy> = (0..3).map(|i| Copy { node: i, s: 1.0 }).collect();
        let linked = |i: usize, j: usize| matches!((i, j), (0, 1) | (2, 3) | (2, 4) | (3, 4));
        let n = normalize(&nodes, &copies, |i, j| linked(i, j).then_some((0.0, 1e-14))).unwrap();
        assert_eq!(n.copies, vec![0, 1]);
    }

    #[test]
    fn common_clock_noise_cancels_in_the_clustering_gate() {
        let nodes = [node(45.0, 9.0); 2];
        let copies = [Copy { node: 0, s: 0.0 }, Copy { node: 1, s: 15e-6 }];
        let mut n = Normalized {
            copies: vec![0, 1], t: vec![0.0, 15e-6],
            cov: DMatrix::from_element(2, 2, 1e-10), edges: 1, dropped: 0,
        };
        assert!(clusters(&n, &copies, &nodes, 2).is_empty());
        n.cov[(0, 1)] = 0.0;
        n.cov[(1, 0)] = 0.0;
        assert_eq!(clusters(&n, &copies, &nodes, 2), vec![vec![0, 1]]);
    }

    #[test]
    fn clusters_split_repeated_transmissions() {
        let nodes: Vec<Node> = (0..3).map(|i| node(45.0, 9.0 + i as f64 * 0.1)).collect();
        // two transmissions 100 ms apart, each seen by all three receivers
        let mut copies = vec![];
        for tx in [0.0, 0.1] {
            for i in 0..3 {
                copies.push(Copy { node: i, s: 10.0 + tx + i as f64 * 10e-6 });
            }
        }
        let n = normalize(&nodes, &copies, |_, _| Some((0.0, 1e-14))).unwrap();
        let cl = clusters(&n, &copies, &nodes, 3);
        assert_eq!(cl.len(), 2);
        assert!(cl.iter().all(|c| c.len() == 3));
    }
}
