# Operating mlat-ng

The options beyond a plain server: a second input, GPS-timed receivers, a warm
standby and offline replays. For a first run see the [README](../README.md).
Every flag also reads an environment variable (`MLAT_NG_*`, see `--help`).

## Ports

| Port | What |
|---|---|
| 30100 | mlat-client connections (`--listen`). A PROXY v1 line is accepted from anyone, so the source address in the logs and in `/clients.json` is only as good as what is in front of the port |
| 31003 | BaseStation (SBS) MSG,3 results, mlat-server's layout; Mode A/C tracks as `~F0xxxx` |
| 9100 | HTTP, see below. **Keep it private** |
| 31004 | bench SBS output, only with `--bench-sbs-listen` |

| Path on 9100 | What |
|---|---|
| `/metrics` | Prometheus |
| `/healthz`, `/readyz` | liveness; readiness (see [warm standby](#serving-with-a-warm-standby)) |
| `/state.json` | engine state |
| `/receivers.json` | receiver positions by UUID |
| `/clients.json` | served feeders in mlat-server's clients.json layout, source addresses included |
| `/abs.json` | GPS-timed receivers |

`--shadow` is for an instance that gets a copy of another server's traffic: it
never asks clients for anything and never sends results. A server of your own
must run without it.

## Feed mode

`--feed a=readsb-ingest-a:4906,b=readsb-ingest-b:4906` adds a second input:
readsb-ingest's receiver-tagged Beast output, multilaterated with no
mlat-client involved (receiver positions from `--feed-receivers-url`, the
primary instance's `/receivers.json`; more registries can follow after a comma,
and on the same receiver id the later one wins). Each registry is re-read every
60 s, or every SECONDS with a `URL@SECONDS` suffix, e.g.
`http://mlat-ng:9100/receivers.json,http://gateway:8080/receivers.json@10`
(only digits after the last `@` of the last path segment are a refresh; any
other `@` belongs to the URL).
With `--bench-sbs-listen`, positions of
aircraft that also broadcast ADS-B go to a separate port, so they can be
scored against their own ADS-B. See [docs/PLAN.md](PLAN.md#feed-input).

### Hybrid mode

`--hybrid` merges each receiver's mlat-client connection and its feed into one
receiver. This is how FlyItalyADSB runs it. From 26 to 31 October 2026, on 106
hours of the same feeder traffic, compared with mlat-server on the same
aircraft at the same moment:

| | mlat-server | mlat-ng, hybrid |
|---|---|---|
| Closer to the aircraft's ADS-B position | 33% | 66% |
| Median error | 273 m | 177 m |
| Aircraft-minutes of aircraft without ADS-B | | +9.1% |
| Implausible positions | 0.85% | 0.53% |

These errors cannot be set against the ones in the README: the two comparisons
cover different aircraft.

## GPS-timed receivers (`--abs-time`)

Hardware receivers with a GNSS-disciplined timebase can write GPS time into
their Beast timestamps: a 12 MHz count of GPS nanoseconds since 1980-01-06
(`ticks = ns * 12 / 1000`), modulo `0xFF0000000000` so that it never reaches
readsb's marker values. It passes readsb and the feed adapter as any 12 MHz
counter does. The device gateway's registry marks them, with `"clock"` still
`"beast"` and one more field per entry:

```json
"time": {"gps": true, "sigma_ns": 30, "delay_ns": 12, "age_s": 4}
```

`sigma_ns` is the receiver's 1-sigma error against true GPS time, `delay_ns`
its fixed receive-chain delay (its timestamps read that much late), `age_s`
how long ago the gateway last heard its timing. A claim holds `30 - age_s`
seconds from the fetch (so that registry wants `@10`); `"gps": false`, a
missing or malformed object means "not GPS-timed", and instances without the
flag ignore the field.

With `--abs-time` (`MLAT_NG_ABS_TIME`, off by default), two receivers with
valid claims get a known clock edge, `s_b - s_a = delay_b - delay_a` with
variance `sigma_a^2 + sigma_b^2` and no drift, whether or not they ever heard
the same ADS-B aircraft: no clock pair needs to converge first. Bridges still
come from ordinary clock pairs only. Two GPS-timed receivers that do share
ADS-B aircraft keep their clock pair as before, as a cross-check: while it is
usable, each sync point compares its predicted offset with the known edge,
and a deviation beyond max(5 sigma, 300 ns) at 10 sync points in a row makes
the pair suspect (logged, counted): its known edge is not used until 10 in a
row agree again, or until the declared delays change. A suspect pair does not
expire with time; with `MLAT_NG_SURVEY_FILE` set, suspect pairs (with the
expected edge they were judged against) and excluded receivers are kept
across restarts in `<survey file>.abs-suspect.json`.

A receiver in 2 suspect pairs, or with at least half of its checked pairs
(at least 2) suspect, is excluded: no known edges at all, with receivers it
shares no aircraft with too, until none of its pairs is suspect or its
declared delay changes (logged, counted). With only three GPS-timed
receivers in common view, one wrong one excludes all three.

Off, GPS timing is never read, nothing is saved, and the output is what it
was without it (`src/sim/abs.rs` checks byte for byte). A clock reset
(timestamps jumping) drops a receiver's claim until the next registry
refresh.

`/abs.json` lists the receivers with valid claims (with how many of their
pairs are checked and suspect, and whether they are excluded), the excluded
receivers (`boards_suspect`), and per GPS-GPS pair (`a` the lower id) the
comparisons so far: `n`, `mean_dev_ns` and `std_dev_ns` of the deviation
(predicted offset minus `expected_ns` = `delay_b - delay_a`), the latest one,
and `suspect`. The mean is the delay calibration read from live traffic; it
starts over when the declared delays move by more than 1 ns. The cross-check
needs ADS-B aircraft in common: a pair that has none relies on the declared
delays and on the exclusion of receivers caught by their other pairs.

| Metric | |
|---|---|
| `mlat_ng_abs_receivers`, `mlat_ng_abs_pairs`, `mlat_ng_abs_pairs_suspect` | receivers with valid GPS timing, GPS-GPS pairs cross-checked, suspect ones (every 10 s) |
| `mlat_ng_abs_edges_total` | known clock edges offered to normalisation |
| `mlat_ng_abs_checks_total`, `mlat_ng_abs_checks_over_total`, `mlat_ng_abs_suspect_events_total` | cross-check comparisons, those beyond the limit, pairs turned suspect |
| `mlat_ng_abs_boards_suspect`, `mlat_ng_abs_board_suspect_events_total` | receivers excluded from known edges now, exclusions so far |

## Serving with a warm standby

With `--serve-listen` ([serve mode](PLAN.md#serve-mode)) a region can
run on two hybrid instances: mlat-proxy serves it from one and moves its
feeders to the other when that one fails or restarts. Both get the hub's
shadow copy of every feeder, so the standby stays warm. See
[docs/PLAN.md](PLAN.md#redundancy-a-warm-standby).

`GET /readyz` on the HTTP port is what the proxy and the readiness probe
poll. The proxy reads only the status, and whether the body starts with
`draining`:

| Answer | When |
|---|---|
| `200 ok` | warm: up at least `--ready-min-uptime-s`, an engine snapshot younger than 10 s, at least `--ready-min-usable` of the clock pairs usable, and with `--feed` a cell that delivered frames in the last 30 s and a non-empty registry. After the first 200, everything but draining and stalled (the latch) |
| `503 draining` | after SIGTERM: the proxy leaves this instance at once |
| `503 stalled: <why>` | the engine's snapshot is more than 10 s old |
| `503 warming: <why>` | before the first 200, any other criterion not met |

The warming criteria gate only the first 200, which also opens the serve
listener: a takeover's reconnect wave resets the clock pairs of the feeders
moving here, and their usable share dips for a few seconds. Re-checking it
would make the proxy mark the member that just took over down, and move
every served feeder back. The first 200 logs `ready: warm for the first
time`. `/healthz` stays a constant `ok` (liveness).

| Flag / env | Default | |
|---|---|---|
| `--ready-min-uptime-s` / `MLAT_NG_READY_MIN_UPTIME_S` | 120 | /readyz is 200 only after this many seconds |
| `--ready-min-usable` / `MLAT_NG_READY_MIN_USABLE` | 0.6 | share of clock pairs that must be usable (0 = no check) |
| `--ready-latch` / `MLAT_NG_READY_LATCH` | true | after the first 200, only draining and stalled answer 503; `false` re-checks the warming criteria every time |
| `--serve-gate-max-s` / `MLAT_NG_SERVE_GATE_MAX_S` | 240 | `--serve-listen` is bound once /readyz would be 200, or after this many seconds anyway (0 = at start) |
| `--drain-max-s` / `MLAT_NG_DRAIN_MAX_S` | 30 | after SIGTERM, how long the served feeders are kept while the proxy moves them |
| `--reconnect-grace-s` / `MLAT_NG_RECONNECT_GRACE_S` | 20 | a receiver whose connection ends keeps its clock pairs this long for the same receiver to come back (a takeover, a handover between its inputs, a quick reconnect); 0 = dropped at once |

On SIGTERM: `/readyz` answers `503 draining`, the serve listener closes (new
connects are refused), and the served feeders keep being served until none
is left or `--drain-max-s` passes. Then the process stops as before and
saves its state. Two instances on one volume need their own
`MLAT_NG_COVERAGE_FILE` and `MLAT_NG_SURVEY_FILE` paths.

A served feeder also arrives as the hub's shadow copy. With `--hybrid`, and
`--shadow` on `--listen` (that is how the copy is told from the served
connection), the router counts the two as one receiver and drops the copy.
Without `--hybrid` there is no router: do not tee a served feeder to the
instance that serves it.

When a feeder moves (to the standby, between its inputs, or back after a
quick reconnect) the engine keeps its receiver: its clock pairs are set
aside at the new session's clock reset and come back after two sync points
if its counter ran on, and it is asked for traffic at once from what it
reported before ([M3](PLAN.md#m3-a-takeover-keeps-the-receivers-clock-state)).

| Metric | |
|---|---|
| `mlat_ng_serve_first_start_seconds`, `mlat_ng_serve_first_result_seconds` | histograms: seconds from a served session's start to its first `start_sending` / result line |
| `mlat_ng_serve_sessions_opened_total`, `_closed_total`, `_closed_no_result_total`; `mlat_ng_serve_sessions_active` | served connections |
| `mlat_ng_hybrid_owner_serve`, `mlat_ng_hybrid_served_with_shadow` | keys owned by a served connection, and of those the ones whose shadow copy is connected too |
| `mlat_ng_hybrid_shadow_of_served_dropped_total` | events from the shadow copy of a served feeder, dropped |
| `mlat_ng_receivers_parked`; `mlat_ng_receiver_parks_total`, `_resumes_total`, `_resumed_pairs_total`, `_resumes_refused_total`, `_parks_expired_total` | receivers waiting for their next connection, and what became of them (M3) |
| `mlat_ng_pair_reanchors_total` | clock pairs set aside by a clock reset and restored because the counter had not moved |
| `mlat_ng_ready_latched`; `mlat_ng_ready_latch_held_total` | 1 once /readyz has answered 200 (with the latch on); verdicts the latch kept at 200 while a warming criterion was not met |

Each served session also logs `served: first result` with `first_start_ms`
and `first_result_ms`.

## Replay

```sh
mlat-ng replay \
  --capture capA.bin.gz@<start unix>@60 --capture capB.bin.gz@<start unix>@60 \
  --receivers registry.json --out summary.json --dump-sbs modes-only.sbs
```

Runs the real feed adapter and engine on captures of the 4906 stream
(`exec 3<>/dev/tcp/127.0.0.1/4906; timeout 60 cat <&3 | gzip -1` on each
ingest pod) on a simulated clock, and prints clock-sync figures, the bench
(error of ADS-B aircraft multilaterated from their non-ADS-B replies) and the
Mode-S-only output. Captures and registries hold feeder identities and
positions: keep them out of the repository. With `--abs-time`, GPS timing in
the registry file holds for the whole replay.
