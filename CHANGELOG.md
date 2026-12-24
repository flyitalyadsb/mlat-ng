# Changelog

Versions follow [semantic versioning](https://semver.org). Before 1.0 a minor
version may change flags or output; such changes are listed here.

## 0.1.0

First tagged release.

- MLAT server for mlat-client 0.2.13 to 0.4.2: it chooses the traffic it asks
  each receiver for and sends the results back.
- Results as BaseStation (SBS) lines; Prometheus metrics, `/readyz` and
  `/clients.json` over HTTP.
- Aircraft heard by only two receivers, with `--two-site publish` (off by
  default).
- Optional inputs: receiver-tagged Beast from readsb (`--feed`), merged with the
  same receiver's mlat-client (`--hybrid`); receivers with GPS-timed clocks
  (`--abs-time`).
- Receiver position survey, warm standby and drain on SIGTERM.
- `mlat-ng demo`: the engine on simulated traffic, with nothing to set up.
- Linux binaries for x86_64 and aarch64 (glibc 2.31 or newer), and a container
  image for amd64 and arm64.
