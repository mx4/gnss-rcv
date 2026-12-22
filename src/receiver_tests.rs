//! The receiver-level test suite — unit tests plus the hermetic
//! end-to-end regressions (GeoFeed synthetic scenes through the full
//! acquisition → tracking → decode → solve pipeline). Lives in its own
//! file (via `#[path]` in receiver.rs) purely for navigability; it is
//! still `receiver::tests`, with crate-internal visibility.

use super::*;

/// A channel snapshot pair, as the solve consumes it.
type Snap = (Measurement, RxEphemeris);
use crate::synth::{
    GeoFeed, SynthE1Sv, SynthSv, pick_geo_constellation, pick_geo_constellation_gal, synth_e1,
    synth_e5a, synth_l1ca,
};

#[test]
fn mock_reader_serves_slices_and_eof() {
    let samples: Vec<Complex32> = (0..100).map(|i| Complex32::new(i as f32, 0.0)).collect();
    let mut r = MockIQReader::new(samples);

    let a = r.read_iq_block(0, 10).unwrap();
    assert_eq!(a.len(), 10);
    assert_eq!(a[0], Complex32::new(0.0, 0.0));

    let b = r.read_iq_block(10, 10).unwrap();
    assert_eq!(b[0], Complex32::new(10.0, 0.0));

    assert!(
        r.read_iq_block(95, 10).is_err(),
        "reading past the end is EOF"
    );
}

// End-to-end DSP unit test with no recording or network: a synthetic clean
// signal must drive a channel from Acquisition into Tracking. This is the
// hermetic regression the file-based integration tests can't be in CI.
#[test]
fn synthetic_signal_acquires_and_tracks() {
    let (fs, fi) = (2_046_000.0, 0.0);
    let prn = 5u8;
    // noiseless single SV at code phase 200 chips, zero Doppler.
    let svs = [SynthSv::new(prn, 0.0, 200.0, 0.0)];
    let sig = synth_l1ca(&svs, fs, fi, 60, None); // 60 ms: enough to acquire + track

    let state = Arc::new(Mutex::new(GnssState::new()));
    let cfg = ReceiverConfig {
        sats: prn.to_string(),
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(MockIQReader::new(sig)),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        state,
    );
    rx.run_loop(0); // until the mock feed is exhausted

    let sv = SV::new(Constellation::GPS, prn);
    let ch = &rx.channels[&sv];
    assert!(
        ch.is_state_tracking(),
        "synthetic clean signal for {sv} should reach Tracking"
    );
    assert!(
        ch.cn0() > 45.0,
        "a noiseless signal should track at very high C/N0, got {:.1}",
        ch.cn0()
    );
}

// Pins the sign + scale of the accumulated carrier phase (Measurement::carrier_cyc),
// the observable the TDCP velocity solve differences. carrier_cyc = Σ f_doppler·τ,
// so over a continuous lock its time-average rate must equal the SV Doppler: a
// +2500 Hz (approaching) SV accumulates *positive* cycles, a −2500 Hz one negative.
// This is the convention the velocity solve relies on (Δρ = −λ·Δcarrier_cyc); if it
// ever flips, velocities come out with the wrong sign and this test catches it.
#[test]
fn carrier_phase_accumulates_with_doppler_sign() {
    let (fs, fi) = (2_046_000.0, 0.0);
    let svs = [
        SynthSv::new(5, 2500.0, 137.0, 0.0), // approaching: positive Doppler
        SynthSv::new(12, -2500.0, 512.0, 0.0), // receding: negative Doppler
    ];
    let sig = synth_l1ca(&svs, fs, fi, 200, None); // 200 ms: acquire + a long track arc

    let cfg = ReceiverConfig {
        sats: "5,12".to_string(),
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(MockIQReader::new(sig)),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);

    for s in &svs {
        let sv = SV::new(Constellation::GPS, s.prn);
        let ch = &rx.channels[&sv];
        let m = &ch.nav.meas;
        assert!(ch.is_state_tracking(), "{sv} should be tracking");
        assert_eq!(m.lock_id, 1, "{sv} locked once → lock generation 1");
        assert!(
            m.trk_phase > 0.1,
            "{sv} should have a substantial track arc, got {:.3}s",
            m.trk_phase
        );
        // Time-averaged carrier-phase rate over the lock ≈ the SV Doppler. Wide
        // tolerance absorbs the FLL/PLL pull-in transient; it only needs to pin
        // the sign and order of magnitude, not the steady-state rate.
        let rate_hz = m.carrier_cyc / m.trk_phase;
        assert!(
            (rate_hz - s.doppler_hz).abs() < 0.2 * s.doppler_hz.abs(),
            "{sv}: carrier_cyc rate {rate_hz:.0} Hz should track Doppler {:.0} Hz \
             (carrier_cyc={:.1} cyc over {:.3}s)",
            s.doppler_hz,
            m.carrier_cyc,
            m.trk_phase
        );
    }
}

// Point-4 regression at a realistic SNR: three SVs at different Doppler,
// code phase and strength share one AWGN realization; each must still
// acquire and hold tracking. Catches DSP regressions the noiseless test can
// hide, with no recording (runs in CI in well under a second).
#[test]
fn synthetic_noisy_multi_sv_acquires_and_tracks() {
    let (fs, fi) = (2_046_000.0, 0.0);
    let svs = [
        SynthSv::new(5, 1200.0, 137.0, 48.0),
        SynthSv::new(12, -3400.0, 512.0, 45.0),
        SynthSv::new(20, 700.0, 900.0, 50.0),
    ];
    let sig = synth_l1ca(&svs, fs, fi, 150, Some(0xC0FFEE)); // 150 ms in AWGN

    let cfg = ReceiverConfig {
        sats: "5,12,20".to_string(),
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(MockIQReader::new(sig)),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);

    for s in &svs {
        let sv = SV::new(Constellation::GPS, s.prn);
        let ch = &rx.channels[&sv];
        assert!(
            ch.is_state_tracking(),
            "{sv} ({} dB-Hz synth) should reach Tracking in AWGN",
            s.cn0_dbhz
        );
        assert!(
            ch.cn0() > 35.0,
            "{sv} C/N0 {:.1} should be above the lock threshold",
            ch.cn0()
        );
    }
}

// Hermetic Galileo E1-B regression: a synthetic BOC(1,1) signal must drive a
// channel from Acquisition into Tracking — the E1 analogue of
// `synthetic_signal_acquires_and_tracks`, exercising the BOC correlator and
// the signal-aware 4 ms code period with no recording.
#[test]
fn synthetic_e1_acquires_and_tracks() {
    let (fs, fi) = (4_092_000.0, 0.0); // 2 samples / BOC sub-chip
    let prn = 1u8;
    let svs = [SynthE1Sv::new(prn, 800.0, 1000.0, 0.0)]; // noiseless, some Doppler
    let sig = synth_e1(&svs, fs, fi, 400, None); // 400 ms: acquire + track E1's 4 ms code

    let cfg = ReceiverConfig {
        sats: prn.to_string(),
        sig: Signal::GalileoE1b,
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(MockIQReader::new(sig)),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);

    let sv = SV::new(Constellation::Galileo, prn);
    let ch = &rx.channels[&sv];
    assert!(
        ch.is_state_tracking(),
        "synthetic E1 signal for {sv} should reach Tracking"
    );
    assert!(
        ch.cn0() > 45.0,
        "a noiseless E1 signal should track at very high C/N0, got {:.1}",
        ch.cn0()
    );
}

// Hermetic Galileo E5a-I (second band) regression: a synthetic BPSK(10) signal
// at 10.23 Mcps / 1176.45 MHz must drive a channel from Acquisition into
// Tracking — the E5a analogue of `synthetic_e1_acquires_and_tracks`, exercising
// the LFSR-generated 10230-chip primary code and the wideband (20.46 Msps)
// BPSK(10) correlator with no recording. Phase 1: primary-code acquire+track
// only (no secondary/F-NAV).
#[test]
fn synthetic_e5a_acquires_and_tracks() {
    let (fs, fi) = (20_460_000.0, 0.0); // 2 samples / E5a chip
    let prn = 4u8;
    let svs = [SynthSv::new(prn, 1200.0, 3000.0, 0.0)]; // noiseless, some Doppler + code phase
    let sig = synth_e5a(&svs, fs, fi, 120, None); // 120 ms: acquire + track

    let cfg = ReceiverConfig {
        sats: prn.to_string(),
        sig: Signal::GalileoE5aI,
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(MockIQReader::new(sig)),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);

    let sv = SV::new(Constellation::Galileo, prn);
    let ch = &rx.channels[&sv];
    assert!(
        ch.is_state_tracking(),
        "synthetic E5a signal for {sv} should reach Tracking"
    );
    assert!(
        ch.cn0() > 45.0,
        "a noiseless E5a signal should track at very high C/N0, got {:.1}",
        ch.cn0()
    );
}

// E1-C pilot (--e1c): the dataless pilot, generated as the E1-C primary code
// overlaid with the CS25 secondary code at a non-zero start phase. The receiver
// must acquire on the primary, lock the carrier with the Costas loop, then sync
// the secondary-code phase and hold a coherent-integration track on the
// 4-quadrant pilot PLL. Heavy (several seconds at 4.092 Msps to clear the FLL +
// sync-settle window), so #[ignore]'d like the sibling geometry test; run with
// `cargo test -- --ignored synthetic_e1c_pilot`.
#[test]
#[ignore]
fn synthetic_e1c_pilot_syncs_and_tracks() {
    let (fs, fi) = (4_092_000.0, 0.0);
    let prn = 1u8;
    // CS25 secondary code, rotated to a non-zero start phase to exercise the search.
    let cs25: Vec<u8> = "0011100000001010110110010"
        .bytes()
        .map(|b| b - b'0')
        .collect();
    let phase0 = 7usize;
    let symbols: Vec<u8> = (0..cs25.len())
        .map(|i| cs25[(i + phase0) % cs25.len()])
        .collect();
    let svs = [SynthE1Sv::new(prn, 600.0, 1000.0, 0.0)
        .pilot()
        .with_symbols(symbols)];
    // ~12 s: sync waits out the half-rate-monitor window (E1C_SYNC_SETTLE_SEC ≈ 9 s)
    // before locking CS25, then a coherent-track tail. Clean signal → no half-rate
    // event, but the settle still gates sync.
    let sig = synth_e1(&svs, fs, fi, 12000, None);

    let cfg = ReceiverConfig {
        sats: prn.to_string(),
        sig: Signal::GalileoE1c,
        fs,
        fi,
        e1c_pilot: true,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(MockIQReader::new(sig)),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);

    let sv = SV::new(Constellation::Galileo, prn);
    let ch = &rx.channels[&sv];
    assert!(
        ch.is_state_tracking(),
        "E1-C pilot for {sv} should reach Tracking"
    );
    assert!(
        ch.e1c_secondary_synced(),
        "E1-C pilot should lock the CS25 secondary-code phase"
    );
    assert!(
        ch.cn0() > 45.0,
        "a noiseless E1-C pilot should track at very high C/N0, got {:.1}",
        ch.cn0()
    );
}

// Tier-2 combined channel on a synthetic combined E1 signal (E1-B data + CS25
// E1-C pilot, 50/50 power): the channel acquires on E1-B, then the pilot's
// 4-quadrant PLL drives the carrier while E1-B carries the data. Verifies it
// tracks and locks the secondary code on a real combined waveform. Heavy (sync
// waits out the half-rate window), so #[ignore].
#[test]
#[ignore]
fn synthetic_e1_combined_pilot_tracks() {
    let (fs, fi) = (4_092_000.0, 0.0);
    let prn = 1u8;
    // A small E1-B data pattern (flips every 5 periods); the pilot's CS25 is
    // applied internally by the generator.
    let symbols: Vec<u8> = (0..50).map(|i| (i / 5 % 2) as u8).collect();
    let svs = [SynthE1Sv::new(prn, 600.0, 1000.0, 0.0)
        .combined()
        .with_symbols(symbols)];
    let sig = synth_e1(&svs, fs, fi, 12000, None);
    let cfg = ReceiverConfig {
        sats: prn.to_string(),
        sig: Signal::GalileoE1b,
        fs,
        fi,
        e1c_pilot: true,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(MockIQReader::new(sig)),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);
    let sv = SV::new(Constellation::Galileo, prn);
    let ch = &rx.channels[&sv];
    assert!(
        ch.is_state_tracking(),
        "combined E1-B+E1-C channel for {sv} should track"
    );
    assert!(
        ch.e1c_secondary_synced(),
        "combined channel should lock the CS25 secondary-code phase"
    );
    assert!(
        ch.cn0() > 40.0,
        "combined noiseless track should be high C/N0, got {:.1}",
        ch.cn0()
    );
}

// Regression: a code phase of exactly 0 makes the first tracking step wrap
// `code_off_sec` below zero while corr_p is still empty. That used to panic
// (`corr_p.back().unwrap()` in get_code_and_carrier_phase); it must now track.
#[test]
fn tracks_at_code_phase_zero_without_panicking() {
    let (fs, fi) = (2_046_000.0, 0.0);
    let prn = 5u8;
    let svs = [SynthSv::new(prn, 0.0, 0.0, 0.0)]; // code phase exactly 0
    let sig = synth_l1ca(&svs, fs, fi, 60, None);
    let cfg = ReceiverConfig {
        sats: prn.to_string(),
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(MockIQReader::new(sig)),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);

    let sv = SV::new(Constellation::GPS, prn);
    assert!(rx.channels[&sv].is_state_tracking());
}

/// Build the standard 6-SV Geneva scene (synth::GeoFeed +
/// pick_geo_constellation), run the full real pipeline on it until the
/// first fix, and return the 3D fix error vs truth in metres. Shared by
/// the clean and noisy hermetic positioning regressions below.
fn run_geo_scene_fix_error_m(label: &str, cn0_dbhz: f64, seed: Option<u64>) -> f64 {
    let (fs, fi) = (2_046_000.0, 0.0);
    let truth = [4_396_463.3, 474_169.7, 4_581_510.0]; // the gpssim Geneva site
    let (week, toe) = (2348u32, 36_000u32);

    let ephs = pick_geo_constellation(truth, week, toe, 6);
    assert!(ephs.len() >= 5, "picked only {} SVs", ephs.len());
    let sats = ephs
        .iter()
        .map(|e| e.sv.prn.to_string())
        .collect::<Vec<_>>()
        .join(",");

    let feed = GeoFeed::new(&ephs, truth, fs, fi, 30_000, cn0_dbhz, seed);
    let state = Arc::new(Mutex::new(GnssState::new()));
    let cfg = ReceiverConfig {
        sats,
        fs,
        fi,
        exit_on_fix: true,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(feed),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        state.clone(),
    );
    rx.run_loop(0);

    let st = state.lock().unwrap();
    assert!(
        st.longitude != 0.0,
        "no fix from the {label} synthetic scene"
    );
    let (x, y, z) = map_3d::geodetic2ecef(
        st.latitude.to_radians(),
        st.longitude.to_radians(),
        st.height,
        map_3d::Ellipsoid::WGS84,
    );
    let (tlat, tlon, talt) =
        map_3d::ecef2geodetic(truth[0], truth[1], truth[2], map_3d::Ellipsoid::WGS84);
    let horiz = ((st.latitude.to_radians() - tlat) * 6.378e6)
        .hypot((st.longitude.to_radians() - tlon) * 6.378e6 * tlat.cos());
    let err = ((x - truth[0]).powi(2) + (y - truth[1]).powi(2) + (z - truth[2]).powi(2)).sqrt();
    eprintln!(
        "{label} synthetic fix error vs truth: {err:.2} m (horiz {horiz:.2} m, vert {:+.2} m)",
        st.height - talt
    );
    err
}

// TDCP velocity end-to-end: a *static* synthetic scene must report ~0 receiver
// velocity. The carrier phase is differenced across consecutive solve epochs and
// the predicted SV-motion range change is removed against the same fix, so a
// static receiver leaves only its (absorbed) clock drift — speed ≈ 0. A wrong
// carrier sign or a wrong predicted-range removal would surface ~2× the LOS rate
// (hundreds of m/s), so this pins the whole velocity chain. vel_fix_count
// guards against a false pass when the velocity never solved at all.
#[test]
#[ignore] // ~6 s — runs via `just test-all` / `cargo test -- --ignored`
fn synthetic_static_receiver_velocity_near_zero() {
    let (fs, fi) = (2_046_000.0, 0.0);
    let truth = [4_396_463.3, 474_169.7, 4_581_510.0]; // the gpssim Geneva site
    let ephs = pick_geo_constellation(truth, 2348, 36_000, 6);
    assert!(ephs.len() >= 5, "picked only {} SVs", ephs.len());
    let sats = ephs
        .iter()
        .map(|e| e.sv.prn.to_string())
        .collect::<Vec<_>>()
        .join(",");

    // No exit_on_fix: the velocity solve needs a second epoch (~2 s after the
    // first fix), so run a few seconds past the first fix.
    let feed = GeoFeed::new(&ephs, truth, fs, fi, 40_000, 45.0, None);
    let state = Arc::new(Mutex::new(GnssState::new()));
    let cfg = ReceiverConfig {
        sats,
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(feed),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        state.clone(),
    );
    rx.run_loop(0);

    let st = state.lock().unwrap();
    assert!(st.longitude != 0.0, "no fix from the static scene");
    assert!(
        st.vel_fix_count >= 1,
        "velocity never solved (need two consecutive fixes sharing ≥4 SVs)"
    );
    eprintln!(
        "static-scene TDCP velocity: speed {:.3} m/s (E/N/U {:+.3}/{:+.3}/{:+.3}, {} solves)",
        st.speed_mps, st.vel_enu[0], st.vel_enu[1], st.vel_enu[2], st.vel_fix_count
    );
    // Observed ~0.001 m/s on the clean scene; 0.5 keeps huge margin while still
    // catching a sign flip or frame bug (those surface at O(100) m/s).
    assert!(
        st.speed_mps < 0.5,
        "static receiver should report ~0 velocity, got {:.2} m/s (E/N/U {:+.2}/{:+.2}/{:+.2}, {} solves)",
        st.speed_mps,
        st.vel_enu[0],
        st.vel_enu[1],
        st.vel_enu[2],
        st.vel_fix_count,
    );
}

// TDCP velocity *accuracy*: fly the synthetic receiver at a known constant ENU
// velocity and check the solve recovers it. The static test pins velocity→0;
// this pins the scale/direction of a non-zero velocity (the thing no on-disk
// recording can validate — none are kinematic with a velocity truth). The
// injected velocity enters both code phase and carrier Doppler via GeoFeed's
// moving receiver, so a recovered match exercises the whole TDCP chain.
#[test]
#[ignore] // ~6 s — runs via `just test-all` / `cargo test -- --ignored`
fn synthetic_moving_receiver_velocity_recovered() {
    let (fs, fi) = (2_046_000.0, 0.0);
    let truth = [4_396_463.3, 474_169.7, 4_581_510.0]; // Geneva site
    let ephs = pick_geo_constellation(truth, 2348, 36_000, 6);
    assert!(ephs.len() >= 5, "picked only {} SVs", ephs.len());
    let sats = ephs
        .iter()
        .map(|e| e.sv.prn.to_string())
        .collect::<Vec<_>>()
        .join(",");

    // Known horizontal velocity: 10 m/s East, 5 m/s North (vertical is the
    // weakly-observed axis, so keep its truth at 0 and bound it loosely).
    let (ve, vn, vu) = (10.0, 5.0, 0.0);
    let (lat, lon, _) =
        map_3d::ecef2geodetic(truth[0], truth[1], truth[2], map_3d::Ellipsoid::WGS84);
    let (sp, cp, sl, cl) = (lat.sin(), lat.cos(), lon.sin(), lon.cos());
    // ENU → ECEF (transpose of the solver's ECEF→ENU rotation).
    let vel_ecef = [
        -sl * ve - sp * cl * vn + cp * cl * vu,
        cl * ve - sp * sl * vn + cp * sl * vu,
        cp * vn + sp * vu,
    ];

    let feed = GeoFeed::new(&ephs, truth, fs, fi, 40_000, 45.0, None).with_velocity(vel_ecef);
    let state = Arc::new(Mutex::new(GnssState::new()));
    let cfg = ReceiverConfig {
        sats,
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(feed),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        state.clone(),
    );
    rx.run_loop(0);

    let st = state.lock().unwrap();
    assert!(st.vel_fix_count >= 1, "velocity never solved");
    eprintln!(
        "moving-scene TDCP velocity: E {:+.2} (truth {ve:+.1})  N {:+.2} (truth {vn:+.1})  U {:+.2} (truth {vu:+.1})  speed {:.2} m/s, {} solves",
        st.vel_enu[0], st.vel_enu[1], st.vel_enu[2], st.speed_mps, st.vel_fix_count
    );
    // Recovered exact to 0.00/0.01 m/s on the clean scene; tight bounds make
    // this a real scale/direction regression (a wrong λ or geometry would miss).
    assert!(
        (st.vel_enu[0] - ve).abs() < 0.1 && (st.vel_enu[1] - vn).abs() < 0.1,
        "horizontal velocity should match truth ({ve},{vn}) m/s, got ({:+.2},{:+.2})",
        st.vel_enu[0],
        st.vel_enu[1],
    );
    assert!(
        st.vel_enu[2].abs() < 0.2,
        "vertical velocity (truth 0) should be small, got {:+.2} m/s",
        st.vel_enu[2],
    );
}

#[derive(Clone, Default)]
struct SharedBuf(Arc<Mutex<Vec<u8>>>);

impl std::io::Write for SharedBuf {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

// The NMEA stream must report the scene's true position, UTC time and velocity.
#[test]
#[ignore] // ~6 s — runs via `just test-all` / `cargo test -- --ignored`
fn synthetic_scene_nmea_matches_truth() {
    let fs = 2_046_000.0;
    let truth = [4_396_463.3, 474_169.7, 4_581_510.0];
    let ephs = pick_geo_constellation(truth, 2348, 36_000, 6);
    let sats: Vec<String> = ephs.iter().map(|e| e.sv.prn.to_string()).collect();
    let (lat, lon, _) =
        map_3d::ecef2geodetic(truth[0], truth[1], truth[2], map_3d::Ellipsoid::WGS84);
    let (ve, vn) = (10.0, 5.0);
    let vel_ecef = [
        -lon.sin() * ve - lat.sin() * lon.cos() * vn,
        lon.cos() * ve - lat.sin() * lon.sin() * vn,
        lat.cos() * vn,
    ];
    let feed = GeoFeed::new(&ephs, truth, fs, 0.0, 40_000, 45.0, None).with_velocity(vel_ecef);
    let cfg = ReceiverConfig {
        sats: sats.join(","),
        fs,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(feed),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    let buf = SharedBuf::default();
    rx.set_nmea_sink(NmeaSink::new(Box::new(buf.clone())), false);
    rx.run_loop(0);

    let text = String::from_utf8(buf.0.lock().unwrap().clone()).unwrap();
    eprintln!("{text}");
    let lines: Vec<Vec<&str>> = text.lines().map(|l| l.split(',').collect()).collect();
    assert_eq!(lines.len(), 2 * rx.stats.fix_attempts);
    assert!(rx.stats.fix_ok >= 2, "need two fixes for a velocity");

    let ttff = rx.stats.ttff_sec.unwrap();
    let gga = lines
        .iter()
        .find(|l| l[0] == "$GPGGA" && l[6] == "1")
        .unwrap();
    let hms: f64 = gga[1].parse().unwrap();
    let (h, m) = ((hms / 1e4).floor(), (hms / 100.0).floor() % 100.0);
    let utc_sod = h * 3600.0 + m * 60.0 + hms % 100.0;
    let want_sod = 36_000.0 - 18.0 + ttff;
    assert!(
        (utc_sod - want_sod).abs() < 0.05,
        "{utc_sod} vs {want_sod} s"
    );

    let dm = |s: &str, w: usize| -> f64 {
        s[..w].parse::<f64>().unwrap() + s[w..].parse::<f64>().unwrap() / 60.0
    };
    let north_m = (dm(gga[2], 2).to_radians() - lat) * 6.378e6 - vn * ttff;
    let east_m = (dm(gga[4], 3).to_radians() - lon) * 6.378e6 * lat.cos() - ve * ttff;
    assert!(
        north_m.hypot(east_m) < 15.0,
        "off by N {north_m:.1} E {east_m:.1} m"
    );
    assert_eq!((gga[3], gga[5]), ("N", "E"));

    let rmc = lines.last().unwrap();
    assert_eq!((rmc[0], rmc[2], rmc[9]), ("$GPRMC", "A", "050125"));
    let (sog, cog): (f64, f64) = (rmc[7].parse().unwrap(), rmc[8].parse().unwrap());
    assert!((sog - 21.73).abs() < 0.2, "speed {sog} kn");
    assert!((cog - 63.4).abs() < 0.6, "course {cog} deg");

    // With no usable SV left, void pairs continue every 2 s in step with the data.
    let t0 = rx.last_fix_sec;
    let sod = |t: &str| -> f64 {
        t[..2].parse::<f64>().unwrap() * 3600.0
            + t[2..4].parse::<f64>().unwrap() * 60.0
            + t[4..].parse::<f64>().unwrap()
    };
    let last_fix_sod = sod(rmc[1]);
    rx.channels.clear();
    buf.0.lock().unwrap().clear();
    for ms in 1..=5_000 {
        rx.compute_fix(t0 + ms as f64 * 1e-3);
    }
    let text = String::from_utf8(buf.0.lock().unwrap().clone()).unwrap();
    let lines: Vec<Vec<&str>> = text.lines().map(|l| l.split(',').collect()).collect();
    assert_eq!(lines.len(), 4, "{text}");
    for (k, pair) in lines.chunks(2).enumerate() {
        assert_eq!((pair[0][0], pair[0][2], pair[0][6]), ("$GPGGA", "", "0"));
        assert_eq!((pair[1][0], pair[1][2]), ("$GPRMC", "V"));
        let step = sod(pair[0][1]) - last_fix_sod;
        assert!((step - 2.0 * (k + 1) as f64).abs() < 0.02, "step {step} s");
    }
    assert_eq!(
        rx.last_fix_sec, t0,
        "a void pair must not delay the next solve"
    );
}

// The hermetic end-to-end positioning regression: a geometry-consistent
// synthetic scene (per-SV code phase, Doppler and LNAV timing all derived
// from true ranges — see synth::GeoFeed) must drive the full real pipeline
// (acquisition → tracking → bit/frame sync → ephemeris decode → tx anchor
// → gnss-rtk solve) to a position fix within metres of the known truth.
// No recording, no gps-sdr-sim, no network — the recording-based fix
// tests' hermetic twin, runnable anywhere including CI. Clean scene:
// measures the pipeline's systematic error alone (~2.5 m).
#[test]
#[ignore] // ~5 s — runs via `just test-all` / `cargo test -- --ignored`
fn synthetic_geometry_solves_to_truth() {
    let err = run_geo_scene_fix_error_m("clean", 45.0, None);
    assert!(err < 15.0, "fix error {err:.1} m vs truth");
}

// The SBAS corrections regression, on the only judge with exact truth:
// the synthetic scene broadcasts per-SV clock errors the signal itself
// does not have (GeoFeed::new_diverged — the real signal-in-space error
// situation SBAS measures), which corrupts the fix; feeding MT1+MT2 with
// PRC = −c·ε through the production path (GnssState → solver pr += PRC)
// must recover clean-scene accuracy. Locks the application sign: flipping
// it doubles the damage instead.
#[test]
#[ignore] // ~10 s — runs via `just test-all` / `cargo test -- --ignored`
fn sbas_fast_corrections_recover_broadcast_clock_errors() {
    use crate::constants::SPEED_OF_LIGHT;
    use crate::sbas_corr::test_msgs;
    let _ = env_logger::builder()
        .filter_level(log::LevelFilter::Warn)
        .try_init();

    let (fs, fi) = (2_046_000.0, 0.0);
    let truth = [4_396_463.3, 474_169.7, 4_581_510.0];
    let ephs = pick_geo_constellation(truth, 2348, 36_000, 6);
    assert!(ephs.len() >= 5);

    // Broadcast clock errors ±~10 m, differential across the SVs (a
    // common part would just fold into the receiver clock).
    let eps_ns: [f64; 6] = [30.0, -42.0, 18.0, -24.0, 36.0, -12.0];
    let mut bcast = ephs.clone();
    for (b, eps) in bcast.iter_mut().zip(eps_ns) {
        b.f0 += eps * 1e-9;
    }

    let run = |with_corrections: bool| -> f64 {
        let feed = GeoFeed::new_diverged(&ephs, &bcast, truth, fs, fi, 30_000, 45.0, None);
        let state = Arc::new(Mutex::new(GnssState::new()));
        if with_corrections {
            // MT1 mask slots are in ascending PRN order; PRC = −c·ε.
            let mut by_prn: Vec<(u16, f64)> = ephs
                .iter()
                .zip(eps_ns)
                .map(|(e, eps)| (e.sv.prn as u16, -eps * 1e-9 * SPEED_OF_LIGHT))
                .collect();
            by_prn.sort_unstable_by_key(|(prn, _)| *prn);
            let mask: Vec<u16> = by_prn.iter().map(|(p, _)| *p).collect();
            let prcs: Vec<f64> = by_prn.iter().map(|(_, c)| *c).collect();
            let mut st = state.lock().unwrap();
            st.sbas_corr.feed(&test_msgs::mt1(&mask), 0.0);
            // Receipt time mid-scene: fresh (±30 s) for the whole run.
            st.sbas_corr.feed(&test_msgs::mt_fast(2, &prcs), 15.0);
        }
        let sats = ephs
            .iter()
            .map(|e| e.sv.prn.to_string())
            .collect::<Vec<_>>()
            .join(",");
        let cfg = ReceiverConfig {
            sats,
            fs,
            fi,
            exit_on_fix: true,
            ..Default::default()
        };
        let mut rx = Receiver::with_feed(
            Box::new(feed),
            &cfg,
            Arc::new(AtomicBool::new(false)),
            state.clone(),
        );
        let buf = SharedBuf::default();
        rx.set_nmea_sink(NmeaSink::new(Box::new(buf.clone())), false);
        rx.run_loop(0);

        let text = String::from_utf8(buf.0.lock().unwrap().clone()).unwrap();
        let gga = text.lines().rfind(|l| l.contains("GGA")).unwrap();
        let quality = if with_corrections { "2" } else { "1" };
        assert_eq!(gga.split(',').nth(6), Some(quality), "{gga}");

        let st = state.lock().unwrap();
        assert!(st.longitude != 0.0, "no fix from the diverged scene");
        let (x, y, z) = map_3d::geodetic2ecef(
            st.latitude.to_radians(),
            st.longitude.to_radians(),
            st.height,
            map_3d::Ellipsoid::WGS84,
        );
        ((x - truth[0]).powi(2) + (y - truth[1]).powi(2) + (z - truth[2]).powi(2)).sqrt()
    };

    let uncorrected = run(false);
    let corrected = run(true);
    eprintln!(
        "broadcast clock errors ±10 m: fix error {uncorrected:.2} m uncorrected, \
             {corrected:.2} m with SBAS fast corrections"
    );
    assert!(
        uncorrected > 6.0,
        "injected SIS errors should corrupt the fix (got {uncorrected:.2} m)"
    );
    assert!(
        corrected < 3.5,
        "SBAS corrections should recover clean accuracy (got {corrected:.2} m)"
    );
}

// The Galileo twin of the hermetic positioning regression: a
// geometry-consistent E1-B scene (BOC(1,1) codes, full I/NAV pages with
// ICD-convention word-5 TOWs) must drive the real pipeline — including the
// I/NAV decoder's 2.0 s anchor-latency correction — to a Galileo-only fix
// within metres of the truth. Without the latency correction this scene
// carries a ~2 s common transmit-time error: the solve still converges (a
// common offset folds into the clock) but the absolute t_tx is wrong —
// exactly what broke the GPS+Galileo merge.
#[test]
#[ignore] // ~12 s — runs via `just test-all` / `cargo test -- --ignored`
fn synthetic_e1_geometry_solves_to_truth() {
    let (fs, fi) = (4_092_000.0, 0.0);
    let truth = [4_396_463.3, 474_169.7, 4_581_510.0];
    let ephs = pick_geo_constellation_gal(truth, 1300, 36_000, 6);
    assert!(ephs.len() >= 5, "picked only {} SVs", ephs.len());
    let sats = ephs
        .iter()
        .map(|e| e.sv.prn.to_string())
        .collect::<Vec<_>>()
        .join(",");

    let feed = GeoFeed::new_e1(&ephs, truth, fs, fi, 25_000, 45.0, None);
    let state = Arc::new(Mutex::new(GnssState::new()));
    let cfg = ReceiverConfig {
        sats,
        sig: Signal::GalileoE1b,
        fs,
        fi,
        exit_on_fix: true,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(feed),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        state.clone(),
    );
    rx.run_loop(0);

    let st = state.lock().unwrap();
    assert!(st.longitude != 0.0, "no fix from the synthetic E1 scene");
    let (x, y, z) = map_3d::geodetic2ecef(
        st.latitude.to_radians(),
        st.longitude.to_radians(),
        st.height,
        map_3d::Ellipsoid::WGS84,
    );
    let err = ((x - truth[0]).powi(2) + (y - truth[1]).powi(2) + (z - truth[2]).powi(2)).sqrt();
    eprintln!("synthetic E1 fix error vs truth: {err:.2} m");
    assert!(err < 15.0, "E1 fix error {err:.1} m vs truth");
}

// The same scene in AWGN at a realistic open-sky 44 dB-Hz (deterministic
// seed): adds acquisition/tracking/DLL noise on top of the systematic
// error, so the gate is looser. Locks the pipeline's noise robustness —
// a tracking-loop regression that only hurts in noise shows up here, not
// in the clean twin.
#[test]
#[ignore] // ~8 s — runs via `just test-all` / `cargo test -- --ignored`
fn synthetic_geometry_solves_to_truth_in_noise() {
    let err = run_geo_scene_fix_error_m("noisy", 44.0, Some(0x6E55));
    assert!(err < 30.0, "noisy fix error {err:.1} m vs truth");
}

/// Build a geometric scene for `ephs`, run the full receiver over it, and
/// measure each anchored channel's transmit-time error directly against
/// the generator's own ground truth: δ = true_t_tx − receiver_t_tx at the
/// channel's final snapshot. Solver-free — no least-squares absorption can
/// hide an anchor offset here.
fn anchor_deltas(
    ephs: &[crate::ephemeris::Ephemeris],
    truth: [f64; 3],
    sig: Signal,
    fs: f64,
    num_msec: usize,
) -> Vec<(SV, f64)> {
    use gnss_rtk::prelude::Duration;
    let mk = || match sig {
        Signal::L1ca => GeoFeed::new(ephs, truth, fs, 0.0, num_msec, 45.0, None),
        _ => GeoFeed::new_e1(ephs, truth, fs, 0.0, num_msec, 45.0, None),
    };
    let (feed, twin) = (mk(), mk());
    let sats = ephs
        .iter()
        .map(|e| e.sv.prn.to_string())
        .collect::<Vec<_>>()
        .join(",");
    let cfg = ReceiverConfig {
        sats,
        sig,
        fs,
        fi: 0.0,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(feed),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);

    let mut out: Vec<(SV, f64)> = rx
        .channels
        .values()
        .filter(|ch| ch.is_state_tracking() && ch.nav.meas.tx_anchored)
        .map(|ch| {
            let m = &ch.nav.meas;
            let rx_tx = m.tx_tow_gpst
                + Duration::from_seconds((m.trk_phase - m.code_off_sec) - m.tow_trk_phase);
            // The snapshot phase corresponds to the end of the channel's
            // last prompt window, at ts + code_off (sub-ms past ts).
            let t_snap = ch.ts_sec;
            let truth_tx = twin.true_transmit_time(ch.sv, t_snap).unwrap();
            (ch.sv, (truth_tx - rx_tx).to_seconds())
        })
        .collect();
    out.sort_by_key(|(sv, _)| *sv);
    out
}

// Direct, solver-free measurement of both nav decoders' transmit-time
// anchor conventions against synthetic ground truth. This is the
// instrument that resolves the 1.84 s inter-constellation offset the
// two-pass LimeSDR experiment measured: each decoder's absolute anchor
// latency, per SV, with no least-squares absorption in the way.
#[test]
#[ignore] // ~15 s — runs via `just test-all` / `cargo test -- --ignored`
fn tx_anchor_latency_measured_against_synthetic_truth() {
    let truth = [4_396_463.3, 474_169.7, 4_581_510.0];

    // Every decoder anchors at its full structural decode latency (LNAV
    // 0.160 s, I/NAV 2.000 s), so t_tx is absolutely correct: the measured
    // anchor delta vs synthetic truth must be zero. An absolute offset is
    // not harmless — its orbit-epoch part puts a λ·doppler·Δt per-SV bias
    // on every pseudorange (see LNAV_DECODE_LATENCY_SEC) — and the
    // GPS+Galileo merge additionally requires both decoders to agree.
    let expect = 0.0;

    let gps = pick_geo_constellation(truth, 2348, 36_000, 5);
    let dg = anchor_deltas(&gps, truth, Signal::L1ca, 2_046_000.0, 30_000);
    for (sv, d) in &dg {
        eprintln!("LNAV anchor delta {sv}: {:+.4} s", d);
        assert!(
            (d - expect).abs() < 0.01,
            "{sv}: LNAV anchor at {d:+.4} s (convention is {expect:+.3})"
        );
    }

    let gal = pick_geo_constellation_gal(truth, 1300, 36_000, 5);
    let de = anchor_deltas(&gal, truth, Signal::GalileoE1b, 4_092_000.0, 25_000);
    for (sv, d) in &de {
        eprintln!("I/NAV anchor delta {sv}: {:+.4} s", d);
        assert!(
            (d - expect).abs() < 0.01,
            "{sv}: I/NAV anchor at {d:+.4} s (convention is {expect:+.3})"
        );
    }

    // The merge-critical invariant: identical conventions across signals.
    let mean = |v: &[(SV, f64)]| v.iter().map(|(_, d)| d).sum::<f64>() / v.len() as f64;
    let cross = mean(&dg) - mean(&de);
    eprintln!("LNAV-INAV convention difference: {cross:+.4} s");
    assert!(
        cross.abs() < 0.005,
        "anchor conventions diverge across constellations: {cross:+.4} s"
    );
}

// The epoch-sensitivity question, settled: sweep a common shift on every
// tx anchor of a clean synthetic scene and solve each point with BOTH
// solvers — gnss-rtk and the frame-free wls_fix. Findings this test locks:
//  1. gnss-rtk is exonerated: it matches the independent solver to the
//     decimetre at every shift, so there is no coordinate/frame
//     integration issue (the EARTH_J2000 label is inert for SPP — ranges
//     are computed from our raw coordinates; the only ANISE transform
//     feeds el/az into bias models we disable).
//  2. The sensitivity itself is plain orbital physics: ~700 m of fix
//     error per second of common anchor-epoch offset (per-SV range-rate
//     spread), identical in both solvers.
//  3. The error minimum sits at shift 0, which — since the anchors pin at
//     the decoders' full structural latencies — is the true epoch (the
//     tx-anchor truth instrument measures the anchor delta as 0.000 s).
//     Historical note: when the anchors sat 0.16 s early "by convention",
//     this same minimum-at-zero was read as proof the offset was harmless
//     bookkeeping; it was actually the then-active doppler/fc·τ
//     measurement-path term (τ ≈ 0.16 s) cancelling the convention's
//     orbit-epoch bias at exactly that point.
#[test]
#[ignore] // ~7 s — runs via `just test-all` / `cargo test -- --ignored`
fn epoch_sensitivity_probe() {
    use gnss_rtk::prelude::Duration;
    let (fs, fi) = (2_046_000.0, 0.0);
    let truth = [4_396_463.3, 474_169.7, 4_581_510.0];
    let cons = pick_geo_constellation(truth, 2348, 36_000, 6);
    let sats = cons
        .iter()
        .map(|e| e.sv.prn.to_string())
        .collect::<Vec<_>>()
        .join(",");
    let feed = GeoFeed::new(&cons, truth, fs, fi, 30_000, 45.0, None);
    let cfg = ReceiverConfig {
        sats,
        fs,
        fi,
        ..Default::default()
    };
    let mut rx = Receiver::with_feed(
        Box::new(feed),
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    );
    rx.run_loop(0);
    let ephs: Vec<Snap> = rx
        .channels
        .values()
        .filter(|ch| ch.is_state_tracking() && ch.is_ephemeris_complete())
        .filter(|ch| ch.nav.meas.tx_anchored)
        .map(|ch| (ch.nav.meas, ch.nav.eph))
        .collect();
    assert!(ephs.len() >= 5);

    let err3 = |p: [f64; 3]| {
        ((p[0] - truth[0]).powi(2) + (p[1] - truth[1]).powi(2) + (p[2] - truth[2]).powi(2)).sqrt()
    };
    // Anchors pin at the decoders' full structural latencies, so shift 0
    // is the true epoch (see finding 3 above).
    let mut results: Vec<(f64, f64, Option<f64>)> = Vec::new();
    for shift in [-0.16, 0.0, 0.08, 0.16, 0.24, 0.32] {
        let mut e2 = ephs.clone();
        for (m, _) in &mut e2 {
            m.tx_tow_gpst += Duration::from_seconds(shift);
        }
        let (wx, _, _, _) = wls_fix(&e2, truth);
        let mut solver = PositionSolver::new(Arc::new(Mutex::new(GnssState::new())));
        let rtk_err = if solver.compute_position(30.0, &e2) {
            let (la, lo, al) = solver.last_fix_geodetic().unwrap();
            let (x, y, z) = map_3d::geodetic2ecef(
                la.to_radians(),
                lo.to_radians(),
                al,
                map_3d::Ellipsoid::WGS84,
            );
            Some(err3([x, y, z]))
        } else {
            None
        };
        let rtk = match rtk_err {
            Some(e) => format!("{e:8.1} m"),
            None => "  no fix".to_string(),
        };
        eprintln!(
            "anchor shift {shift:+.2} s:  wls {:8.1} m   gnss-rtk {rtk}",
            err3(wx)
        );
        results.push((shift, err3(wx), rtk_err));
    }

    // Lock finding 1: the two solvers agree at every epoch.
    for (shift, wls_err, rtk_err) in &results {
        let rtk_err = rtk_err.expect("gnss-rtk must solve every shifted set");
        assert!(
            (wls_err - rtk_err).abs() < 1.0,
            "solvers diverge at shift {shift:+.2}: wls {wls_err:.1} vs rtk {rtk_err:.1} m"
        );
    }
    // Lock finding 3: the consistency point is the anchor convention.
    let min = results.iter().min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
    assert_eq!(min.0, 0.0, "error minimum moved off the anchor convention");
    assert!(min.1 < 15.0, "consistency-point error {:.1} m", min.1);
}

/// Run one decode pass over the ION LimeSDR capture with the given signal
/// and PRN list for `steps` code periods, and return the fix-ready
/// ephemeris snapshots (tracking + complete + anchored — `compute_fix`'s
/// filter). Both signals' passes end at the same file time, so their
/// transmit-time snapshots share one receiver timeline and can be solved
/// jointly.
fn limesdr_pass(sig: Signal, sats: &str, steps: usize) -> Vec<Snap> {
    let cfg = ReceiverConfig {
        file: PathBuf::from("resources/ION_LimeSDR_Bands-L1.2xi16"),
        iq_file_type: IQFileType::TypePairInt16,
        fs: 10_000_000.0,
        fi: 420_000.0,
        sig,
        sats: sats.to_string(),
        ..Default::default()
    };
    let mut rx = Receiver::new(
        &cfg,
        Arc::new(AtomicBool::new(false)),
        Arc::new(Mutex::new(GnssState::new())),
    )
    .expect("open LimeSDR capture");
    rx.run_loop(steps);
    rx.channels
        .values()
        .filter(|ch| ch.is_state_tracking())
        .filter(|ch| ch.is_ephemeris_complete())
        .filter(|ch| ch.nav.meas.tx_anchored)
        .map(|ch| (ch.nav.meas, ch.nav.eph))
        .collect()
}

/// Solve a fix from `ephs` with a fresh solver; return (lat°, lon°, ECEF).
fn solve(ephs: &[Snap]) -> (f64, f64, [f64; 3]) {
    let mut solver = PositionSolver::new(Arc::new(Mutex::new(GnssState::new())));
    assert!(
        solver.compute_position(60.0, ephs),
        "no fix from {} SVs",
        ephs.len()
    );
    let (lat, lon, alt) = solver.last_fix_geodetic().unwrap();
    let (x, y, z) = map_3d::geodetic2ecef(
        lat.to_radians(),
        lon.to_radians(),
        alt,
        map_3d::Ellipsoid::WGS84,
    );
    (lat, lon, [x, y, z])
}

/// Horizontal error (m) vs the ION antenna site (52.177, 4.488 — published
/// to ~100 m precision, so gates against it are necessarily loose).
fn ion_site_error_m(lat: f64, lon: f64) -> f64 {
    let (tlat, tlon) = (52.177f64, 4.488f64);
    ((lat - tlat) * 111_000.0).hypot((lon - tlon) * 111_000.0 * tlat.to_radians().cos())
}

/// Weighted Gauss-Newton fix over (x, y, z, c·dt, c·ISB_gal) — an
/// independent cross-check of gnss-rtk, adding the two things it lacks for
/// a mixed pool: per-measurement weights (its measurement sigma is
/// literally `1.0 // TODO` in 0.8) and an inter-system bias state. Weights
/// are self-calibrated: solve once equal-weighted, set each
/// constellation's sigma to its residual RMS, solve again — no hand-tuned
/// constants. Returns (fix_ecef, c·dt m, c·ISB m, per-constellation σ m).
fn wls_fix(ephs: &[Snap], x0: [f64; 3]) -> ([f64; 3], f64, f64, HashMap<Constellation, f64>) {
    use crate::constants::{EARTH_ROTATION_RATE, SPEED_OF_LIGHT};
    use gnss_rtk::prelude::Duration;

    // Fixed per-SV quantities: the measurement (pr + c·clk) and the SV
    // position rotated into the reception frame (functions of t_tx/now
    // only, independent of the position iterate).
    let tx: Vec<_> = ephs
        .iter()
        .map(|(m, _)| {
            let elapsed = (m.trk_phase - m.code_off_sec) - m.tow_trk_phase;
            m.tx_tow_gpst + Duration::from_seconds(elapsed)
        })
        .collect();
    let now = *tx.iter().max().unwrap() + Duration::from_seconds(0.070);
    let (mut meas, mut svp, mut gal) = (Vec::new(), Vec::new(), Vec::new());
    for ((_, e), t_tx) in ephs.iter().zip(&tx) {
        let pr_sec = (now - *t_tx).to_seconds();
        let clk = crate::models::sv_clock_correction(e, now) * SPEED_OF_LIGHT;
        let s = crate::models::compute_sv_position_ecef(e, *t_tx);
        let w = EARTH_ROTATION_RATE * pr_sec;
        let (cw, sw) = (w.cos(), w.sin());
        meas.push(pr_sec * SPEED_OF_LIGHT + clk);
        svp.push([cw * s.0 + sw * s.1, -sw * s.0 + cw * s.1, s.2]);
        gal.push(e.sv.constellation == Constellation::Galileo);
    }

    // The math itself is the production solver (promoted to solver.rs as
    // the live path); this helper only prepares raw uncorrected
    // measurements from the snapshots.
    let sol =
        crate::wls::wls_solve(&meas, &svp, &gal, &vec![0.0; meas.len()], x0).expect("wls_solve");
    (sol.pos, sol.cdt_m, sol.isb_m, sol.sigma)
}

/// Per-SV pseudorange residual (m) of `ephs`' snapshots against a receiver
/// position: pr + c·clk − geometric range, the same t_tx / Sagnac math as
/// compute_position's RESID diagnostic. Within one constellation the
/// residual is ~constant (the common rx clock bias); spread = geometry
/// error, constellation-mean difference = apparent inter-system bias.
fn residuals(ephs: &[Snap], rx: [f64; 3]) -> Vec<(SV, f64)> {
    use crate::constants::{EARTH_ROTATION_RATE, SPEED_OF_LIGHT};
    use gnss_rtk::prelude::Duration;
    let tx: Vec<_> = ephs
        .iter()
        .map(|(m, _)| {
            let elapsed = (m.trk_phase - m.code_off_sec) - m.tow_trk_phase;
            m.tx_tow_gpst + Duration::from_seconds(elapsed)
        })
        .collect();
    let now = *tx.iter().max().unwrap() + Duration::from_seconds(0.070);
    ephs.iter()
        .zip(&tx)
        .map(|((_, e), t_tx)| {
            let pr_sec = (now - *t_tx).to_seconds();
            let pr = pr_sec * SPEED_OF_LIGHT;
            let clk = crate::models::sv_clock_correction(e, now) * SPEED_OF_LIGHT;
            let s = crate::models::compute_sv_position_ecef(e, *t_tx);
            let w = EARTH_ROTATION_RATE * pr_sec;
            let (cw, sw) = (w.cos(), w.sin());
            let (sx, sy) = (cw * s.0 + sw * s.1, -sw * s.0 + cw * s.1);
            let geom = ((sx - rx[0]).powi(2) + (sy - rx[1]).powi(2) + (s.2 - rx[2]).powi(2)).sqrt();
            (e.sv, pr + clk - geom)
        })
        .collect()
}

// The combined GPS + Galileo fix, without the multi-signal receiver: two
// single-signal passes over the same capture (one file = one sample clock,
// so the passes' tx anchors share a receiver timeline), merged into a
// single gnss-rtk solve. De-risks the solver-side constellation mixing
// before the receiver-side multi-signal stepping refactor.
//
// Findings this test locks in (ION LimeSDR, 2017):
//  1. The LNAV 10-bit week (+2048 pin) and the 12-bit GST week disagree by
//     exactly 1024 weeks on pre-2019 captures — fatal for a merge, invisible
//     within one constellation. (The "GPS week rollover" roadmap item.)
//  2. The two decoders' TOW->phase anchors disagreed by exactly 1.8400 s
//     (2.0 s I/NAV page minus 8 LNAV bits — the two structural decode
//     latencies, since measured directly against synthetic truth by
//     tx_anchor_latency_measured_against_synthetic_truth and corrected in
//     nav_anchor_tx). This test now asserts the corrected offset is in the
//     GGTO class.
//  3. With the weeks rebased, gnss-rtk solves the mixed 15-SV pool with no
//     special configuration; the leftover inter-system bias is tens of
//     metres (GGTO + inter-signal-delay class).
#[test]
#[ignore] // needs resources/ION_LimeSDR_Bands-L1.2xi16 (fetch.py ion-lime); ~1 min
fn combined_gps_galileo_fix_from_two_passes() {
    if !Path::new("resources/ION_LimeSDR_Bands-L1.2xi16").exists() {
        eprintln!("skipping combined_gps_galileo_fix_from_two_passes: recording absent");
        return;
    }
    // Surface the solver's warn-level diagnostics (fix failures, RESID).
    let _ = env_logger::builder()
        .filter_level(log::LevelFilter::Warn)
        .try_init();

    // 60 s of file time in both passes (60000 1 ms L1CA steps, 15000 4 ms
    // E1B steps), so the snapshots refer to the same receive instant. The
    // GPS PRN list is the set the in-run fix accepts on this capture
    // (G19/G25 also complete an ephemeris but carry inconsistent
    // pseudoranges the in-run solver never used).
    let mut gps = limesdr_pass(Signal::L1ca, "2,5,6,7,9,13,16,23,29,30", 60_000);
    let gal = limesdr_pass(Signal::GalileoE1b, "1,4,9,11,19", 15_000);
    assert!(gps.len() >= 4, "GPS pass yielded only {} SVs", gps.len());
    assert!(
        gal.len() >= 4,
        "Galileo pass yielded only {} SVs",
        gal.len()
    );

    // The capture is from 2017 (GPS week 1971) — outside the [2048, 3071]
    // window the 10-bit LNAV week is pinned to (the "GPS week rollover"
    // roadmap item): the GPS pass decodes week 2995 while the 12-bit GST
    // week gives the true epoch, leaving the two passes exactly 1024 weeks
    // apart. A common week error cancels within one constellation (why
    // both single fixes work) but breaks the merge; rebase the GPS epochs
    // onto the Galileo timeline (GST week w == continuous GPS week
    // w + 1024).
    use gnss_rtk::prelude::Duration;
    let dw = gps[0].1.week as i64 - (gal[0].1.week as i64 + 1024);
    if dw != 0 {
        eprintln!("rebasing GPS week by {dw} weeks (LNAV 10-bit week rollover)");
        let shift = Duration::from_seconds(dw as f64 * crate::constants::SECONDS_PER_WEEK as f64);
        for (m, e) in &mut gps {
            e.week = (e.week as i64 - dw) as u32;
            e.tow_gpst -= shift;
            e.toe_gpst -= shift;
            e.toc_gpst -= shift;
            m.tx_tow_gpst -= shift;
        }
    }

    let (glat, glon, _) = solve(&gps);
    let (elat, elon, _) = solve(&gal);
    let mut merged = gps.clone();
    merged.extend(gal.iter().copied());
    let merged = reject_cross_correlations(merged);
    let n = merged.len();

    // Solver-independent consistency check first: per-SV residuals vs the
    // (coarse) site truth. Within one constellation the residual must be
    // ~constant (the rx clock bias); the constellation-mean difference is
    // the apparent inter-system timing offset.
    let site = {
        let (x, y, z) = map_3d::geodetic2ecef(
            52.177f64.to_radians(),
            4.488f64.to_radians(),
            30.0,
            map_3d::Ellipsoid::WGS84,
        );
        [x, y, z]
    };
    let rs = residuals(&merged, site);
    for (sv, r) in &rs {
        eprintln!("  resid {sv}: {:.3} km", r / 1000.0);
    }
    let cmean = |c: Constellation| {
        let v: Vec<f64> = rs
            .iter()
            .filter(|(sv, _)| sv.constellation == c)
            .map(|(_, r)| *r)
            .collect();
        v.iter().sum::<f64>() / v.len() as f64
    };
    let delta_sec = (cmean(Constellation::Galileo) - cmean(Constellation::GPS))
        / crate::constants::SPEED_OF_LIGHT;
    eprintln!("inter-constellation timing offset: {delta_sec:+.4} s");

    let (clat, clon, cfix) = solve(&merged);

    eprintln!(
        "GPS-only  ({:2} SV): {glat:.6},{glon:.6}  err {:.0} m",
        gps.len(),
        ion_site_error_m(glat, glon)
    );
    eprintln!(
        "GAL-only  ({:2} SV): {elat:.6},{elon:.6}  err {:.0} m",
        gal.len(),
        ion_site_error_m(elat, elon)
    );
    eprintln!(
        "combined  ({n:2} SV): {clat:.6},{clon:.6}  err {:.0} m",
        ion_site_error_m(clat, clon)
    );

    // Per-constellation residual stats vs the combined fix. The mean
    // difference is the leftover GPS-Galileo system bias the mixed solve
    // absorbed; the per-constellation SPREAD is the smoking gun for the
    // anchor correction being an *epoch* correction: if +Δ had only fixed
    // the pseudoranges while the orbit epochs stayed 1.84 s early, the
    // Galileo model errors would spread ±1.5 km here (range-rate × Δ).
    let mut stats = HashMap::<Constellation, Vec<f64>>::new();
    for (sv, r) in residuals(&merged, cfix) {
        stats.entry(sv.constellation).or_default().push(r);
    }
    let mean = |c: Constellation| stats[&c].iter().sum::<f64>() / stats[&c].len() as f64;
    let spread = |c: Constellation| {
        let v = &stats[&c];
        v.iter().cloned().fold(f64::MIN, f64::max) - v.iter().cloned().fold(f64::MAX, f64::min)
    };
    let bias = mean(Constellation::GPS) - mean(Constellation::Galileo);
    eprintln!(
        "residual spread vs combined fix: GPS {:.0} m, GAL {:.0} m",
        spread(Constellation::GPS),
        spread(Constellation::Galileo)
    );
    eprintln!(
        "apparent GPS-GAL system bias after correction: {bias:+.1} m ({:+.1} ns)",
        bias / crate::constants::SPEED_OF_LIGHT * 1e9
    );

    // The weighted + ISB solve: what gnss-rtk's equal-weight, single-clock
    // model cannot do with this pool. Per-constellation sigmas are
    // self-calibrated from residual RMS; the ISB state absorbs the common
    // Galileo bias instead of letting it leak into position.
    let to_geo = |p: [f64; 3]| {
        let (la, lo, _) = map_3d::ecef2geodetic(p[0], p[1], p[2], map_3d::Ellipsoid::WGS84);
        (la.to_degrees(), lo.to_degrees())
    };
    let (wg, _, _, _) = wls_fix(&gps, site);
    let (wlat_g, wlon_g) = to_geo(wg);
    let (wc, _, wisb, wsig) = wls_fix(&merged, site);
    let (wlat, wlon) = to_geo(wc);
    let sig = |c: Constellation| wsig.get(&c).copied().unwrap_or(0.0);
    eprintln!(
        "WLS GPS-only : {wlat_g:.6},{wlon_g:.6}  err {:.0} m",
        ion_site_error_m(wlat_g, wlon_g)
    );
    eprintln!(
        "WLS combined : {wlat:.6},{wlon:.6}  err {:.0} m  ISB {wisb:+.1} m ({:+.1} ns)  sigma GPS {:.0} m / GAL {:.0} m",
        ion_site_error_m(wlat, wlon),
        wisb / crate::constants::SPEED_OF_LIGHT * 1e9,
        sig(Constellation::GPS),
        sig(Constellation::Galileo)
    );
    // The ISB decomposition: the broadcast GST-GPST offset (word-10 GGTO)
    // is the system-time part of the measured inter-system bias; the
    // remainder is the receiver's own inter-signal (BPSK vs BOC path)
    // hardware delay. Under our t_tx convention (GST epochs mapped
    // nominally), a positive GGTO makes Galileo pseudoranges short by
    // c*GGTO, so hw = ISB + c*GGTO.
    match gal.iter().find(|(_, e)| e.ggto_valid) {
        Some((_, g)) => {
            let ggto = crate::galileo_inav::ggto_at(g, g.week, g.tow as f64).unwrap();
            let isb_ns = wisb / crate::constants::SPEED_OF_LIGHT * 1e9;
            eprintln!(
                "broadcast GGTO {:+.2} ns; measured ISB {isb_ns:+.2} ns -> receiver inter-signal delay {:+.2} ns",
                ggto * 1e9,
                isb_ns + ggto * 1e9
            );
        }
        None => eprintln!("no word-10 GGTO decoded in this pass"),
    }

    // Weighted + ISB, the combined solve must not be dragged below the
    // quality of its best constituent (the point of this experiment).
    let (wg_err, wc_err) = (
        ion_site_error_m(wlat_g, wlon_g),
        ion_site_error_m(wlat, wlon),
    );
    assert!(
        wc_err <= wg_err + 30.0,
        "weighted combined fix degraded: {wc_err:.0} m vs WLS GPS-only {wg_err:.0} m"
    );

    // Gates lock the experimental facts, not accuracy (the site truth is
    // only ~100 m precise): with the decoders' structural anchor latencies
    // corrected (nav_anchor_tx), the inter-constellation timing offset must
    // be in the GGTO/inter-signal class (sub-µs), not the 1.84 s the
    // uncorrected anchors carried; the merged solve must use both
    // constellations and land within the single-constellation error class.
    assert!(
        delta_sec.abs() < 1e-5,
        "inter-constellation timing offset {delta_sec:+.6} s — anchor latency regression?"
    );
    assert!(n > gps.len().max(gal.len()), "merge must add SVs");
    let c_err = ion_site_error_m(clat, clon);
    assert!(c_err < 1000.0, "combined fix off by {c_err:.0} m");
    assert!(
        bias.abs() < 30.0,
        "system bias {bias:.0} m — GGTO/hardware class is metres (was 145 m \
             when the old BOC DLL calibration double-compensated the anchor fix)"
    );
}

fn eph(prn: u8, m0: f64, omg0: f64, f0: f64, cn0: f64) -> Snap {
    let mut e = RxEphemeris::new(SV::new(Constellation::GPS, prn));
    e.m0 = m0;
    e.omg0 = omg0;
    e.f0 = f0;
    (
        Measurement {
            cn0,
            ..Default::default()
        },
        e,
    )
}

#[test]
fn cross_correlation_dropped_keeps_strongest() {
    // G15 is the true strong SV; G16 cross-correlated onto it and decoded the
    // same nav data (identical m0/omg0/f0) at a lower C/N0. G24 is a distinct SV.
    let strong = eph(15, 0.5, -1.2, 1.0e-4, 52.0);
    let xcorr = eph(16, 0.5, -1.2, 1.0e-4, 35.6);
    let other = eph(24, -0.3, 0.8, -4.7e-4, 55.0);

    let kept = reject_cross_correlations(vec![xcorr, strong, other]);

    assert_eq!(
        kept.len(),
        2,
        "the cross-correlation duplicate must be dropped"
    );
    assert!(
        kept.iter().any(|(_, e)| e.sv.prn == 15),
        "the strong (true) SV is kept"
    );
    assert!(
        kept.iter().any(|(_, e)| e.sv.prn == 24),
        "the distinct SV is kept"
    );
    assert!(
        !kept.iter().any(|(_, e)| e.sv.prn == 16),
        "the weaker cross-correlation lock is dropped"
    );
}

#[test]
fn sat_list_tags_constellations_and_appends_blocks() {
    // Bare PRN list: constellation inferred from signal type.
    let l = build_sat_list("1,32,120,138,193,202", Signal::L1ca, false, false);
    assert_eq!(
        l.iter().map(|s| s.constellation).collect::<Vec<_>>(),
        vec![
            Constellation::GPS,
            Constellation::GPS,
            Constellation::SBAS,
            Constellation::SBAS,
            Constellation::QZSS,
            Constellation::QZSS,
        ]
    );

    // Prefixed format: constellation explicit, independent of --sig.
    let l = build_sat_list("G3,E11,G7", Signal::L1ca, false, false);
    assert_eq!(l[0], SV::new(Constellation::GPS, 3));
    assert_eq!(l[1], SV::new(Constellation::Galileo, 11));
    assert_eq!(l[2], SV::new(Constellation::GPS, 7));

    // Prefixed Galileo PRNs even when --sig is L1CA.
    let l = build_sat_list("E4,E9,E21", Signal::L1ca, false, false);
    assert!(l.iter().all(|s| s.constellation == Constellation::Galileo));
    assert_eq!(l.iter().map(|s| s.prn).collect::<Vec<_>>(), vec![4, 9, 21]);

    // --sbas appends the 120-138 block (19 PRNs) on the GPS default.
    let l = build_sat_list("", Signal::L1ca, true, false);
    assert_eq!(l.len(), 32 + 19);
    assert_eq!(
        l.iter()
            .filter(|s| s.constellation == Constellation::SBAS)
            .count(),
        19
    );

    // --qzss appends the 193-202 block (10 PRNs).
    let l = build_sat_list("", Signal::L1ca, false, true);
    assert_eq!(l.len(), 32 + 10);
    assert_eq!(
        l.iter()
            .filter(|s| s.constellation == Constellation::QZSS)
            .count(),
        10
    );

    // --sbas / --qzss append on top of an *explicit* --sats list too: this is
    // how validate_fix.py searches the GEOs (`--sats 1 --sbas`). The block
    // must follow the selection, not get dropped when --sats is non-empty.
    let l = build_sat_list("1", Signal::L1ca, true, true);
    assert_eq!(l.len(), 1 + 19 + 10);
    assert_eq!(l[0], SV::new(Constellation::GPS, 1));
    assert_eq!(
        l.iter()
            .filter(|s| s.constellation == Constellation::SBAS)
            .count(),
        19
    );
    assert_eq!(
        l.iter()
            .filter(|s| s.constellation == Constellation::QZSS)
            .count(),
        10
    );

    // Default Galileo block: 1..=36, all tagged Galileo.
    let l = build_sat_list("", Signal::GalileoE1b, false, false);
    assert_eq!(l.len(), 36);
    assert!(l.iter().all(|s| s.constellation == Constellation::Galileo));

    // Bare PRN with Galileo signal → Galileo constellation (backward compat).
    let l = build_sat_list("4,11", Signal::GalileoE1c, false, false);
    assert_eq!(l.len(), 2);
    assert_eq!(l[0], SV::new(Constellation::Galileo, 4));
    assert_eq!(l[1], SV::new(Constellation::Galileo, 11));

    // SBAS/QZSS are L1 C/A signals: an E1 session must drop them instead
    // of panicking in Channel::new ("no spreading code for E1B PRN 120" —
    // the tuni2025 UI crash, where the sticky --sbas flag followed a
    // signal switch to E1B). Both the appended blocks and explicit tokens.
    let l = build_sat_list("4", Signal::GalileoE1b, true, true);
    assert_eq!(l, vec![SV::new(Constellation::Galileo, 4)]);
    let l = build_sat_list("4,S120,J193", Signal::GalileoE1b, false, false);
    assert_eq!(l, vec![SV::new(Constellation::Galileo, 4)]);
}

#[test]
fn distinct_svs_all_kept() {
    // Distinct satellites (different orbital/clock params) are never merged,
    // even if some fields coincide.
    let a = eph(5, 0.1, 0.2, 1.0e-4, 46.0);
    let b = eph(10, 0.1, 0.9, 2.0e-4, 49.0); // same m0, different omg0/f0
    let c = eph(12, 0.7, 0.2, 3.0e-4, 50.0); // same omg0, different m0/f0

    let kept = reject_cross_correlations(vec![a, b, c]);
    assert_eq!(kept.len(), 3, "distinct SVs must all be retained");
}
