# 🛰️ gnss-rcv — a software-defined GPS + Galileo receiver in Rust

[![Linux](https://github.com/mx4/gnss-rcv/actions/workflows/linux.yml/badge.svg)](https://github.com/mx4/gnss-rcv/actions/workflows/linux.yml)
[![MacOS](https://github.com/mx4/gnss-rcv/actions/workflows/macos.yml/badge.svg)](https://github.com/mx4/gnss-rcv/actions/workflows/macos.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

Turn raw SDR radio samples into a position fix. `gnss-rcv` implements the full
pipeline from scratch — signal acquisition, tracking, navigation message decoding
and least-squares positioning — for GPS/QZSS **L1 C/A**, Galileo **E1-B**
(BOC(1,1) + I/NAV) and **E5a** (F/NAV), plus **SBAS** corrections. Feed it
an IQ recording (several formats / sample rates) and it computes your latitude and
longitude — from GPS, from Galileo alone, or a mix. Live rtl-sdr input is
[in progress](#using-an-rtl-sdr-device).

```console
$ cargo run --release -- -f resources/gpssim_gen_2xi16 -t 2xi16 -x
file: resources/gpssim_gen_2xi16 -- 2xi16 350.4 MiB duration: 44.9 secs
G01: TRCK cn0=51.0 dopp=-2755 code_idx=  80 phi=-0.89 ts_sec=3.001
...
position fix: 46.207328,6.155321 h=0.4km  https://maps.google.com/?ll=46.21,6.16
```

…or a **Galileo-only** fix from the same L1 band with `--sig E1B`:

```console
$ cargo run --release -- -f resources/ION_LimeSDR_Bands-L1.2xi16 \
    -t 2xi16 --fs 10M --fi 420K --sig E1B
E01: Galileo ephemeris complete (GST week 947, toe 63600 s)
...
funnel: searched 36 -> acquired 5 -> tracked 5 -> ephemeris 5 -> used-in-fix 5
position fix: 52.148,4.460 h=0.1km   # 5 SVs (E01/E04/E09/E11/E19), Netherlands
```

## Screenshots

The live UI (`-u`) shows real-time tracking status, a sky plot, and per-SV
diagnostics:

<img src="./assets/gnss-rcv-ui.png" alt="gnss-rcv UI" style="max-width: none;">

The receiver also writes a diagnostic web page (`plots/index.html` + images,
enabled with `-p`) showing the decoder's internal state per satellite:

![diagnostic output](./assets/iq-output.png)

## What it focuses on

- **Readable, from-scratch DSP** — acquisition, tracking loops, nav decoders,
  Viterbi and the least-squares solver are all implemented here, in Rust, rather
  than pulled in from a GNSS library.
- **Tested against exact truth** — synthetic-signal scenes with a known position
  run from IQ samples to fix in CI on every push, no recording needed
  ([docs/testing.md](docs/testing.md)).
- **Mixed GPS + Galileo in one solve** — a single weighted least-squares solution
  with an inter-system bias state
  ([docs/gps-galileo-timing.md](docs/gps-galileo-timing.md)).
- **Galileo OSNMA** — navigation data is authenticated on any E1-B run, with the
  protocol and cryptography handled by the
  [`galileo-osnma`](https://github.com/daniestevez/galileo-osnma) crate
  ([docs/osnma.md](docs/osnma.md)).
- **SBAS corrections** — fast, long-term and ionospheric, applied to the fix as
  they are decoded ([docs/sbas.md](docs/sbas.md)).
- **Written-up debugging** — the hard bugs are documented from symptom to root
  cause, e.g. a [Doppler-proportional pseudorange bias](docs/dll-group-delay.md)
  and a [code loop that lost lock on a skewed clock](docs/dll-pi-loop.md).

## How it works

```mermaid
flowchart LR
  IQ["IQ samples<br/>(SDR / file)"] --> ACQ[Acquisition]
  ACQ --> TRK["Tracking<br/>FLL · PLL · DLL"]
  TRK --> NAV["Nav decode<br/>ephemeris"]
  NAV --> SOL["Position<br/>solve"]
  SOL --> FIX["lat / lon"]
```

1. **Acquisition** — an FFT search over code phase × Doppler finds which
   satellites are present and their rough frequency/phase.
2. **Tracking** — carrier (FLL/PLL) and code (DLL) loops lock onto each
   satellite and stay aligned as the signal drifts.
3. **Nav decode** — each satellite's navigation message is demodulated into its
   ephemeris (precise orbit + clock): GPS/QZSS **LNAV** (50 bps, parity-checked
   subframes) or Galileo **E1-B I/NAV** (250 sym/s → de-interleave → rate-1/2
   Viterbi → CRC-24Q pages).
4. **Position solve** — pseudoranges from ≥4 satellites are combined into a
   position fix by a weighted least-squares solver that handles mixed
   GPS + Galileo (with an inter-system bias state) and applies SBAS corrections;
   [gnss-rtk](https://github.com/rtk-rs/gnss-rtk) is the fallback.

The whole chain is exercised end-to-end by an integration test that simulates a
recording for a chosen date/location and checks the receiver recovers it (see
[Simulate a recording](#simulate-a-recording)).

## Requirements

- Rust stable (see `rust-toolchain.toml`).
- System libraries for the default (`ui` + `rtlsdr`) build: Linux
  `sudo apt install librtlsdr-dev libfontconfig1-dev`, macOS
  `brew install librtlsdr` — or build headless with
  `cargo build --release --no-default-features` (file replay / `rtl_tcp`
  streaming only, no system dependencies; see [Usage](#usage)).
- Network: normally not needed to process a recording. The exception is the
  gnss-rtk fallback solver, used when the default solver fails or rejects a
  solution (or when forced with `GNSS_SOLVER=rtk`): on first use it downloads
  ~50 MB of Earth-orientation/ephemeris kernels, then caches them (on Linux and
  macOS, in `~/.local/share/nyx-space/anise/`). One unit test loads the same
  kernels, so the first `cargo test` may download them too.

## Quickstart

```sh
cargo build --release

# Get a recording — either download a real capture...
./resources/fetch.py nov3          # 12.7 GiB real rtl-sdr capture (2xf32)
# ...or simulate one (needs gps-sdr-sim; downloads the ephemeris for you):
./resources/gen_gpssim.py          # ~350 MiB, Geneva, ends in a verified fix

# Run the receiver until it computes the first position fix:
cargo run --release -- -f resources/gpssim_gen_2xi16 -t 2xi16 -x
```

With no `-f`, it runs against the default development recording (2xf32,
2.046 MHz, zero IF).

## Usage

```sh
$ RUST_LOG=info cargo run --release -- -f path/to/recording.bin -t <format>
```

### Supported IQ formats (`-t`)
| `-t`          | sample layout                                       |
|---------------|-----------------------------------------------------|
| `2xf32`       | interleaved float32 I/Q (default)                   |
| `2xi16`       | interleaved int16 I/Q (e.g. `gps-sdr-sim -b 16`)    |
| `2xi8`        | interleaved signed int8 I/Q (e.g. HackRF)           |
| `i8`          | single int8, real-only                              |
| `rtlsdr-file` | interleaved uint8 I/Q (an `rtl_sdr` capture)        |
| `1bit`        | 8 hard-limited 1-bit real samples packed per byte   |
| `4bit`        | 2 signed 4-bit real samples packed per byte (SX3)   |
| `pocketsdr-raw16` | PocketSDR FE 4CH RAW16, channel 0 (L1/E1; image-rejected + downconverted) |
| `pocketsdr-raw16-ch2` | PocketSDR FE 4CH RAW16, channel 2 (L5/**E5a**, zero-IF 16 MHz) |

### Sample rate & intermediate frequency
The PRN code is resampled to the actual rate, so any sampling frequency works.
Set the rate with `--fs` and the intermediate frequency with `--fi` (in Hz, or
with a K/M/G suffix — `--fs 10M --fi 420K`; default 2.046 MHz / 0 Hz):
```sh
# 1-bit real recording sampled at 5.456 MHz (IF 4.092 MHz aliases to 1.364 MHz):
$ cargo run --release -- -f resources/gps.samples.1bit.I.fs5456.if4092.bin \
    -t 1bit --fs 5456000 --fi 1364000
```

### Other useful options
- `--sig <signal>`: which signal(s) to receive — `L1CA`, `E1B`, `E1C`, a comma
  list (`L1CA,E1B`), or `E5A` / `E5AQ` on an L5/E5a capture. By default it runs
  every L1 family the bandwidth admits: `L1CA` always, plus `E1B` at
  `--fs` ≥ 4.092 MHz, solved together. Selecting `E1B` alone switches the chain to the
  4 ms BOC(1,1) code and Galileo I/NAV decode, and **automatically verifies
  Galileo OSNMA** message authentication (anti-spoofing) — the trust anchor is
  picked from the decoded epoch (2023/2024/2025). See [docs/osnma.md](docs/osnma.md).
- `--e1c` (experimental): use the Galileo E1-C pilot. Two modes:
  - With `--sig E1B`: **combined** channel — the pilot folds into the data
    channel. Its 4-quadrant PLL drives the carrier (also disambiguating the E1-B
    data sign, so no half-rate false lock on the data), the DLL combines E1-B+E1-C,
    and E1-B still carries I/NAV. One measurement/ephemeris per SV.
  - With `--sig E1C`: **standalone** pilot — tracking-quality assessment only
    (dataless, no fix). Cuts carrier-phase jitter ~40% vs E1-B at equal C/N0.

  CS25 sync waits out the half-rate window; coherent length is tunable via
  `GNSS_E1C_COH_MS` (default 20 ms).
- `--num-msec N` / `--off-msec N`: process only N ms, or start N ms into the file.
- `--sats 1,11,30`: restrict acquisition to a subset of PRNs.
- `-p` / `--plots`: write per-SV diagnostic PNGs to `plots/` (off by default).
- `-x` / `--exit-on-fix`: stop as soon as the first position fix is computed.
- `--json <path>`: write a machine-readable end-of-run summary (fix, funnel,
  per-SV table, work counters) to `<path>` — `-` means stdout, so it pipes
  straight into `jq`. A file target still prints the human stats to stdout.
- `--nmea <path>`: write NMEA 0183 `GGA` + `RMC` sentences for each fix epoch
  (every 2 s of signal) to `<path>` — `-` means stdout. Time is UTC. The GGA
  altitude is the height above the WGS-84 ellipsoid, with a geoid separation of
  0.0, because the receiver has no geoid model. A failed solve, or fewer
  than 4 usable satellites after the first solve, gives a void pair. A fix that
  uses SBAS data has GGA quality 2 and RMC mode `D`.
- `-u`: open the UI; `-l <file>`: also write logs to a file.

Two cargo features, both on by default, cover the optional parts: `ui` (`-u` and
`-p`; egui + plotters) and `rtlsdr` (`-d`; links librtlsdr). For a headless build
that replays recordings or streams over `rtl_tcp` and needs neither:
```sh
$ cargo build --release --no-default-features
```

The JSON mirrors the `===== run stats =====` block, e.g.:
```sh
$ cargo run --release -- -f resources/gpssim_gen_2xi16 -t 2xi16 -x --json - | jq '.fix'
{ "lat": 46.2066, "lon": 6.1540, "alt_m": 622.6, "n_sv": 5 }
```
This is what turns a run into an assertion (truth check, regression diff) instead
of grepping logs.

## Getting sample data

### Download an existing recording
Use the helper script to fetch downloadable recordings into `resources/`:
```sh
$ ./resources/fetch.py            # list what's available (with constellation tags)
$ ./resources/fetch.py nov3       # the main dev recording (2xf32, 12.7 GiB)
$ ./resources/fetch.py cttc       # gnss-sdr's CTTC Spain capture (2xi16, ~1.1 GiB)
$ ./resources/fetch.py qzss       # every recording carrying QZSS (a tag, not a name)
$ ./resources/fetch.py all        # everything
```
Each recording is tagged by the constellations in its samples — `gps` (all),
`qzss` (verified present), `galileo` (E1-B decoded; the LimeSDR capture yields a
Galileo-only fix with `--sig E1B`). A positional argument can be a recording name,
a tag, or `all`; `--tag <t>` filters the listing.
The recording used for most of the development is `nov_3_time_18_48_st_ives`
([gypsum release](https://github.com/codyd51/gypsum/releases/download/1.0/nov_3_time_18_48_st_ives.zip),
unzip into `resources/`, `-t 2xf32`). Another good one is gnss-sdr's classic
[CTTC Spain capture](https://sourceforge.net/projects/gnss-sdr/files/data/2013_04_04_GNSS_SIGNAL_at_CTTC_SPAIN.tar.gz)
(complex int16, 4 MHz, `-t 2xi16 --fs 4000000`). A few other online SDR captures
at 1575.42 MHz:
- https://jeremyclark.ca/wp/telecom/rtl-sdr-for-satellite-gps/
- https://s-taka.org/en/gnss-sdr-with-rtl-tcp/
- https://destevez.net/2022/03/timing-sdr-recordings-with-gps/

Details on every recording: [resources/README.md](./resources/README.md).

### Recordings tried
Real-world IQ captures gnss-rcv has been run against, the exact settings, and the
result (a ✅ fix is the computed lat/lon vs. the recording's true location):

| recording | get it | settings | result |
|---|---|---|---|
| `gpssim_2xi16` (Geneva, simulated) | `gen_gpssim.py` | `-t 2xi16` | ✅ **46.207, 6.156** (truth 46.2075, 6.1557) |
| `nov_3_time_18_48_st_ives` | `fetch.py nov3` | `-t 2xf32` | ✅ **52.334, −0.081** — St Ives, Cambs UK |
| CTTC Spain 2013 | `fetch.py cttc` | `-t 2xi16 --fs 4000000` | ✅ **41.274, 1.986** — Castelldefels |
| ION rooftop RTL-SDR | `fetch.py ion-rtlsdr` | `-t rtlsdr-file --fs 2048000` | ✅ **52.177, 4.489** — Netherlands |
| ION LimeSDR (10 MHz, IF 420 kHz) | `fetch.py ion-lime` | `-t 2xi16 --fs 10000000 --fi 420000` | ✅ **52.177, 4.488** — Netherlands (non-zero IF) |
| ↳ same capture, **Galileo E1-B** | (as above) | `… --sig E1B` | ✅ **52.177, 4.490** — Galileo-only fix, 5 SVs (E01/E04/E09/E11/E19), ~110 m from the GPS truth |
| `clearsky_signal_C-1.bin` (Tampere, 50 MHz) | `fetch.py tuni2025` | `-t 2xi16-be --fs 50000000` | ✅ **61.450, 23.857** — Tampere 🇫🇮; **combined GPS+Galileo fix: 22 SVs (13 GPS + 9 Gal) in one pass**, ~15 m from truth, SBAS applied |
| [TEXBAT](https://rnl-data.ae.utexas.edu/datastore/texbat/) `cleanStatic` | manual (44 GB; ~70 s prefix is enough) | `-t 2xi16 --fs 25000000` | ✅ **30.287, −97.736** — Austin TX |
| `GPS-L1-2022-03-27.sigmf-data` | `fetch.py zenodo-sigmf` | `-t 2xi16 --fs 4000000` | tracks (G31 ≈ 45 dB-Hz); ~15 s — too short for a fix |
| ION BladeRF (10 MHz) | `fetch.py ion-bladerf` | `-t 2xi16 --fs 10000000` | tracks 13 SVs (≥40 dB-Hz); ~13 s — too short for a fix |
| ION SJTU L1/E1 (SX3, 4-bit) | `fetch.py sjtu` | `-t 4bit --fs 25000000 --fi 6250000` | ✅ **31.025, 121.439** — Shanghai 🇨🇳 (SJTU Minhang); tracks 15–29 SVs (45–50 dB-Hz) |
| [PocketSDR](https://github.com/tomojitakasu/PocketSDR) L1/L6 (Tokyo) | `fetch.py pocketsdr` | `-t i8 --fs 12000000 --fi 3000000 --qzss` | Tokyo 🇯🇵 — tracks 26 GPS + QZSS J194/J195/J199; decodes SF2–5 but ~30 s ends ~6 s short of an ephemeris |
| ION HackRF (10 MHz, IF 420 kHz) | `fetch.py ion-hackrf` | `-t 2xi8 --fs 10000000 --fi 420000` | tracks 11 SVs (45–51 dB-Hz), decodes some ephemeris; no full fix yet (intermittent nav decode — open) |
| `gps.samples.1bit…` | `fetch.py jks-1bit` | `-t 1bit --fs 5456000 --fi 1364000` | tracks ~7 SVs at a marginal ~30 dB-Hz; no fix |
| `gioveAandB_short.bin` | [gfix.dk](http://gfix.dk/matlab-gnss-sdr-book/gnss-signal-records/) (by hand) | `-t i8 --fs 16367600 --fi 4130400` | acquires/tracks; short — no fix |
| PocketSDR FE4CH **E5a** (Eindhoven) | `fetch.py pocketsdr-eindhoven` (CH2) | `-t pocketsdr-raw16-ch2 --fs 16000000 --fi 0 --sig E5A` | ✅ **51.449, 5.494** — Eindhoven 🇳🇱, **Galileo E5a-only** fix: 8 SVs acquire/track, F/NAV decoded, 4 SVs → fix (σ 1.0 m). Needs ~120 s (F/NAV pages are 10 s) |

Adding `--sig E1B` decodes Galileo E1-B I/NAV on the wideband captures too (e.g.
PocketSDR Tokyo: 7 SVs decode CRC-valid pages; SJTU Shanghai similarly) — the
LimeSDR capture above is the one long enough to complete ≥4 ephemerides and fix.

The [ION SDR sample collection](https://sdr.ion.org/api-sample-data.html) has more
L1 captures (BladeRF, HackRF, LimeSDR, SiGe…), each with a `.sdrx` metadata file
giving the rate/format/IF to map onto `-t`/`--fs`/`--fi`.

### Simulate a recording
[gps-sdr-sim](https://github.com/osqzss/gps-sdr-sim) generates an IQ recording
for a chosen date and location (2× int16 per sample, use `-t 2xi16`):
```sh
$ ./gps-sdr-sim -b 16 -d 45 -t 2026/04/28,17:00:00 -l 46.2075,6.1557,375 \
    -e brdc1180.26n -s 2046000          # Geneva, Jet d'Eau
```
`./resources/gen_gpssim.py [date,time] [lat,lon,alt]` automates this end-to-end:
it downloads the matching broadcast ephemeris and runs gps-sdr-sim for you.

## Using an rtl-sdr device

> **WIP / caveat:** no fix from a live dongle yet. The live path (`-d` / `-s`)
> used to insert zeros into the sample stream; that is fixed, and streaming a real
> rtl-sdr recording (the ION `ion-rtlsdr` sample above) over `rtl_tcp` now gives
> the same fix as reading the file. It still needs a test with a real dongle and
> antenna.

The default build links librtlsdr (even if you only replay files; see the
`rtlsdr` feature above to leave it out); see [Requirements](#requirements) for
the install commands.

<details>
<summary>Run directly off a connected dongle (<code>-d</code>)</summary>

With an rtl-sdr dongle and a GPS L1 antenna:
```sh
$ RUST_LOG=warn cargo run --release -- -d
```
</details>

<details>
<summary>Stream from a remote dongle over <code>rtl_tcp</code> (<code>-s</code>)</summary>

Run `rtl_tcp` on the host with the dongle, then connect from gnss-rcv on another
host (it auto-configures sample rate, center frequency, etc.):
```sh
$ rtl_tcp -a                                       # on the device host
$ RUST_LOG=warn cargo run --release -- -s <hostname>:1234   # rtl_tcp default port
```
</details>

<details>
<summary>Record to a file for later replay</summary>

```sh
$ rtl_biast -d 0 -b 1                               # power the GPS/LNA antenna
$ rtl_sdr -f 1575420000 -s 2046000 -n 20460000 output.bin   # 10 s of L1
```
</details>

## Documentation

Deep-dives on the interesting parts, in [`docs/`](docs/):

- **[Channel](docs/channel.md)** — the per-satellite state machine: acquisition, tracking, idle backoff
- **[Galileo E1](docs/galileo-e1.md)** — BOC(1,1) correlator, I/NAV FEC/de-interleave/Viterbi, the half-symbol-rate Costas false lock
- **[OSNMA](docs/osnma.md)** — Galileo message authentication: TESLA chain, ECDSA, DSM-KROOT reassembly
- **[GPS + Galileo timing](docs/gps-galileo-timing.md)** — how a mixed-constellation fix works: week rebase, anchor alignment, inter-system bias
- **[SBAS](docs/sbas.md)** — fast/long-term/ionospheric corrections, DO-229 decoding
- **[DLL group delay](docs/dll-group-delay.md)** — hunting down a Doppler-proportional pseudorange bias to its root cause
- **[DLL PI loop](docs/dll-pi-loop.md)** — fixing code-loop divergence on clock-skewed front ends
- **[Performance](docs/performance.md)** — CPU-cost optimizations: shared FFTs, decimation, parallel acquisition
- **[Ingest decimation](docs/ingest-decimation.md)** — filtering and downsampling wideband captures before processing
- **[Testing](docs/testing.md)** — the hermetic synthetic-signal regression architecture
- **[Multi-signal stepping](docs/multi-signal-stepping.md)** — per-family scheduler grids for mixed L1/E1/E5a sessions
- **[Datasets](docs/datasets.md)** — survey of public raw-IQ recordings, including manual downloads and rejected sources

## Resources
- [RTL-SDR](https://www.rtl-sdr.com/buy-rtl-sdr-dvb-t-dongles/)
- [Software Defined GPS](https://www.ocf.berkeley.edu/~marsy/resources/gnss/A%20Software-Defined%20GPS%20and%20Galileo%20Receiver.pdf)
- [GPS-SDR-SIM](https://github.com/osqzss/gps-sdr-sim)
- [Python GPS software: Gypsum](https://github.com/codyd51/gypsum)
- [SWIFT-NAV](https://github.com/swift-nav/libswiftnav)
- [Raw GPS Signal](http://www.jks.com/gps/gps.html)
- [PocketSDR](https://github.com/tomojitakasu/PocketSDR/)

### General info about GNSS
- [GPS Spec: IS-GPS-200N.pdf](https://www.gps.gov/technical/icwg/IS-GPS-200N.pdf)
- [GPS visualisation](https://ciechanow.ski/gps/)
- [GPS signal](https://www.e-education.psu.edu/geog862/node/1407)

## Contributing
Any code contribution is welcome! The checks are wrapped in the
[`justfile`](justfile):

- `just check` — formatting, clippy (`-D warnings`), rustdoc and the fast tests.
- `just test-all` — all tests, including the slower `#[ignore]`'d end-to-end
  ones. CI runs these too, so run both before pushing.
- `just validate` — acceptance checks against the recordings in `resources/`.

Tests skip cleanly when their input recording is absent. Development notes and
the detailed backlog live in [AGENTS.md](AGENTS.md).

## Status
Working today:
- [x] GPS and QZSS L1 C/A
- [x] Galileo E1-B, and E5a as a standalone band ([docs/galileo-e1.md](docs/galileo-e1.md))
- [x] Combined GPS + Galileo fix ([docs/gps-galileo-timing.md](docs/gps-galileo-timing.md))
- [x] SBAS L1: fast, long-term and ionospheric corrections decoded and applied to
      the fix; on by default, `--no-sbas` opts out ([docs/sbas.md](docs/sbas.md))
- [x] Galileo OSNMA message authentication ([docs/osnma.md](docs/osnma.md))
- [x] Assisted-GNSS (`--eph`, `--eph-date`) for a faster first fix
- [x] GPS week-rollover resolution
- [x] NMEA (`--nmea`) and JSON (`--json`) output

## TODO
Short list; the detailed backlog and feature roadmap live in
[AGENTS.md](AGENTS.md).
- [ ] offline/vendored ephemeris kernels for the gnss-rtk fallback path
      (currently downloads ~50 MB the first time the fallback runs; the default
      WLS solver needs no download)
- [ ] test + fix live rtl-sdr device support
- [ ] RINEX observation output
- [ ] dual-frequency L1 + E5a (ionosphere-free) solution
- [ ] BeiDou B1
- [ ] use the decoded almanac to predict which satellites are in view
