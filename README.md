# mlat-ng

**A fast, accurate MLAT server for Mode S receivers. It works with the
mlat-client you already run.**

Many aircraft do not broadcast their position. When several receivers hear the
same reply, the differences in arrival time say where it came from: that is
multilateration (MLAT). mlat-ng is the server that does it, for a handful of
receivers or for thousands. It is written in Rust, runs as one process, and
serves every MLAT feeder of the [FlyItalyADSB](https://flyitalyadsb.com/en/?utm_source=github&utm_campaign=mlat-ng) network.

## Results

Both servers got the same traffic from our network's mlat-clients, and were
scored against the aircraft's own ADS-B positions:

| 26-31 October 2026, 110 hours | mlat-server | mlat-ng |
|---|---|---|
| Closer to the true position, same aircraft and moment | 32% | **67%** |
| Median error on those | 101 m | **60 m** |
| Implausible positions (impossible speeds, jumps) | 0.83% | **0.18%** |
| Time covered of aircraft without ADS-B | | **+5.1%** |

mlat-server is [our fork](https://github.com/flyitalyadsb/mlat-server) as we ran
it then. We did the test ourselves, on 342,671 pairs of positions; your errors
depend on your receivers and where they are. The method and the pass criteria,
written before the test, are in [docs/PLAN.md](docs/PLAN.md#the-test).

## Try it in a minute

No receivers needed. The real engine runs on simulated traffic:

```sh
docker run --rm ghcr.io/flyitalyadsb/mlat-ng:latest demo
```

```
aircraft  altitude  positions  median error  90% within
3C1000    24000 ft        197          17 m        35 m
3C1001    26000 ft        197          15 m        31 m
3C1002    28000 ft        197          17 m        25 m
```

`demo --help` lists what you can change: receivers, timestamp noise, duration, seed.

## Run a server

**1. Start it.** With Docker:

```sh
docker run -d --name mlat-ng \
  -p 30100:30100 -p 127.0.0.1:31003:31003 -p 127.0.0.1:9100:9100 \
  ghcr.io/flyitalyadsb/mlat-ng:latest
```

Or with a Linux binary (x86_64, aarch64) from the
[releases](https://github.com/flyitalyadsb/mlat-ng/releases):

```sh
./mlat-ng --sbs-listen 127.0.0.1:31003 --http-listen 127.0.0.1:9100
```

Only port 30100 needs to be reachable by your receivers. Keep 9100 private: it
shows their positions and addresses.

**2. Connect each receiver** with [mlat-client](https://github.com/wiedehopf/mlat-client),
0.2.13 to 0.4.2:

```sh
mlat-client --input-type dump1090 --input-connect localhost:30005 \
  --server YOUR_SERVER:30100 --user NAME \
  --lat 45.4642 --lon 9.1900 --alt 120 \
  --results beast,connect,localhost:30104
```

`--input-connect` is the Beast output of your readsb or dump1090. The position
must be the antenna's, as exact as you can: errors in it become errors in the
results. Altitude is in metres. `--results` hands the positions back to the
receiver's own readsb.

**3. Use the positions.** Port 31003 sends them as BaseStation (SBS) lines, in
mlat-server's layout. To put them on a [tar1090](https://github.com/wiedehopf/tar1090)
map, add this to the readsb behind it:

```
--net-connector=localhost,31003,sbs_in_mlat
```

**What to expect.** You need at least four receivers that hear the same
aircraft (five if it does not report its altitude); once it is tracked, two or
three keep it going. Some aircraft in common must send ADS-B, because they
synchronise the receivers' clocks. The first positions
should come within a minute or so. `/readyz` on port 9100 answers `ok` after two
minutes, once most clock pairs are in sync.

If you run a modified version for others, point `--source-url` at its source;
`--motd` sets the greeting your feeders see.

## How it differs from mlat-server

Compared with our fork as we ran it in October 2026.

| | mlat-server | mlat-ng |
|---|---|---|
| Process | one thread; a large network is split into regions | one process: network on every core, aircraft on several with `--workers` ([docs/MULTICORE.md](docs/MULTICORE.md)) |
| Clock pairs | windowed fit and PI drift loop | a Kalman filter per pair (offset and drift), whose variance grows with age |
| Timestamp normalisation | minimum spanning tree | joint weighted least squares over every usable pair |
| Solver | diagonal errors, numeric Jacobian | full time covariance, analytic Jacobian, multi-start with a mirror-solution check |
| Tracking | filter fed with fixes only | fed with fixes and directly with time differences, so 2 or 3 receivers keep a track alive |
| Aircraft heard by two receivers only | not located | located with `--two-site publish` (off by default) |
| Low ICAO addresses | hidden up to 0xF423F, real aircraft included | only the exact pattern of fake Mode A/C tracks is hidden |
| Self-check | none | 5% of ADS-B sync points are held out and located, for a continuous accuracy figure |
| Failover | none | a warm standby that takes over ([docs/OPERATING.md](docs/OPERATING.md#serving-with-a-warm-standby)) |

**Limits.** mlat-server can start from three receivers and an altitude; mlat-ng
wants a fourth, because three leave nothing to check the position with. mlat-client connects over TCP only, not UDP. mlat-ng does not ask
clients for Mode A/C. As with mlat-server there are no accounts: whoever reaches
port 30100 can send data.

## More

- [docs/OPERATING.md](docs/OPERATING.md): every port, readsb feeds as a second
  input, GPS-timed receivers, warm standby, replaying captures.
- [docs/PLAN.md](docs/PLAN.md) and [docs/MULTICORE.md](docs/MULTICORE.md): design notes and measurements.
- [CHANGELOG.md](CHANGELOG.md) and [CONTRIBUTING.md](CONTRIBUTING.md).
- [README in italiano](README.it.md).

To build it you need the Rust toolchain: `cargo build --release`, `cargo test`.

## The network behind it

FlyItalyADSB is a global community network, born in Italy in 2020, with about
3,200 receivers. They send us their data directly, open and unfiltered. If you
would rather join an MLAT network than run one,
[feed it](https://flyitalyadsb.com/en/community/feeder/?utm_source=github&utm_campaign=mlat-ng):
in return you get the API with Pro's limits and features, free. The positions are on the
[live map](https://map.flyitalyadsb.com/?utm_source=github&utm_campaign=mlat-ng) and in the
[API](https://github.com/flyitalyadsb/adsb-api).

## Credits

mlat-ng talks to [mlat-client](https://github.com/wiedehopf/mlat-client) and
keeps the behaviour feeders know from
[mlat-server](https://github.com/wiedehopf/mlat-server). Both were written by
Oliver Jowett ([mutability](https://github.com/mutability)) and are maintained
by wiedehopf. From mlat-server, mlat-ng ports the traffic selection and the
duplicate-receiver rules, and it keeps the `clients.json` layout. Thank you
to both.

## License

[AGPL-3.0-or-later](LICENSE). If you run a modified version for others, offer
them its source: mlat-ng does it in the greeting it sends to every mlat-client
(`--source-url`).
