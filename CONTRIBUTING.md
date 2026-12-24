# Contributing

Bug reports, questions and pull requests are welcome.

## Reporting a problem

Open an issue with the version (`mlat-ng --version`), the options you run it
with and the log lines around the problem. `/receivers.json`, `/clients.json`
and captures hold receiver identities, positions and addresses: do not attach
them.

## Pull requests

- `cargo test --locked` must pass. It includes end-to-end simulations and takes
  about a minute. The compiler is pinned in `rust-toolchain.toml`.
- Keep unrelated changes in separate pull requests: accuracy, speed and
  behaviour are easier to judge one at a time.
- If a change touches clock sync, the solver or tracking, say how you measured
  it. `mlat-ng replay` runs captures of your own network on a simulated clock
  and its output is deterministic, so two builds can be compared exactly. Look
  at coverage (aircraft located) as well as error: one is easily traded for the
  other.
- Put a change in what gets published behind an option, with today's behaviour
  as the default.

Contributions are under the project's licence, [AGPL-3.0-or-later](LICENSE).

## Where things are

| File | |
|---|---|
| `src/proto/` | wire protocol: PROXY, handshake, none/zlib/zlib2 framing, message parsing (network threads) |
| `src/modes/` | Mode S / ADS-B / Mode A/C decoding |
| `src/clock.rs` | per-pair clock Kalman filter |
| `src/abstime.rs` | known clock edges between GPS-timed receivers and their cross-check (`--abs-time`) |
| `src/norm.rs` | joint least-squares timestamp normalisation, transmission clustering |
| `src/solver.rs` | position solve with full time covariance |
| `src/track.rs` | EKF tracks with fix and direct TDOA updates |
| `src/engine.rs` | the single owner of all state: sync, holdout, groups, tracks, Mode A/C |
| `src/output.rs` | SBS server, HTTP server |
| `src/ready.rs` | `/readyz`, the gated serve listener, the drain on SIGTERM |
| `src/relay/` | feed input: Beast parser, receiver registry, frames-to-events adapter, cell readers |
| `src/replay.rs` | offline replay of feed captures |
| `src/synth.rs` | synthetic receivers, aircraft and traffic |
| `src/demo.rs` | `mlat-ng demo`: the engine on synthetic traffic |
| `src/sim.rs` | end-to-end simulation test |

## Releasing (maintainers)

1. Set the version in `Cargo.toml` and `Cargo.lock`, and add its section to
   `CHANGELOG.md`, in a pull request.
2. Tag the merge commit `vX.Y.Z-rc1` and push the tag. This publishes a
   pre-release: try its binaries and image.
3. Tag the same commit `vX.Y.Z`. This publishes the release and moves the
   image's `latest`.
