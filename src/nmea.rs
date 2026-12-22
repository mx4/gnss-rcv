//! NMEA 0183 output: one GGA + RMC pair per solve epoch.

use gnss_rs::constellation::Constellation;
use gnss_rtk::prelude::{Duration, Epoch};
use std::io::Write;

const MPS_TO_KNOTS: f64 = 3600.0 / 1852.0;
/// Below this ground speed the course is noise, so RMC leaves it empty.
const MIN_COURSE_SPEED_MPS: f64 = 0.5;

/// A solved position, as the sentences need it.
#[derive(Clone, Copy, Debug)]
pub struct NmeaFix {
    pub lat_deg: f64,
    pub lon_deg: f64,
    /// Height above the WGS-84 ellipsoid (the receiver has no geoid model).
    pub height_m: f64,
    pub hdop: f64,
    pub n_sv: usize,
    /// East and north velocity (m/s), when this epoch solved one.
    pub vel_en: Option<[f64; 2]>,
    /// The solve used SBAS (differential) data.
    pub sbas: bool,
}

/// Talker ID for the constellations in a solve; a mixed pool is `GN`.
pub fn talker(constellations: impl IntoIterator<Item = Constellation>) -> &'static str {
    let mut id = None;
    for c in constellations {
        let t = match c {
            Constellation::GPS => "GP",
            Constellation::Galileo => "GA",
            Constellation::QZSS => "GQ",
            _ => "GN",
        };
        if *id.get_or_insert(t) != t {
            return "GN";
        }
    }
    id.unwrap_or("GN")
}

/// Render the GGA + RMC pair; `fix = None` gives the void (no-fix) form.
pub fn sentences(talker: &str, epoch: Epoch, fix: Option<&NmeaFix>) -> String {
    // Round before splitting, so 59.996 s carries into the minute.
    let (year, month, day, h, m, s, ns) = epoch
        .round(Duration::from_milliseconds(10.0))
        .to_gregorian_utc();
    let time = format!("{h:02}{m:02}{s:02}.{:02}", ns / 10_000_000);
    let date = format!("{day:02}{month:02}{:02}", year.rem_euclid(100));

    let Some(f) = fix else {
        return frame(&format!("{talker}GGA,{time},,,,,0,00,,,M,,M,,"))
            + &frame(&format!("{talker}RMC,{time},V,,,,,,,{date},,,N"));
    };
    let pos = format!(
        "{},{}",
        angle(f.lat_deg, 2, 'N', 'S'),
        angle(f.lon_deg, 3, 'E', 'W')
    );
    let (sog, cog) = f.vel_en.map_or_else(Default::default, |[e, n]| {
        let speed = e.hypot(n);
        let cog = if speed >= MIN_COURSE_SPEED_MPS {
            let tenths = (e.atan2(n).to_degrees().rem_euclid(360.0) * 10.0).round() as u32 % 3600;
            format!("{}.{}", tenths / 10, tenths % 10)
        } else {
            String::new()
        };
        (format!("{:.2}", speed * MPS_TO_KNOTS), cog)
    });
    let (quality, mode) = if f.sbas { (2, 'D') } else { (1, 'A') };
    // Separation 0.0 keeps altitude + separation equal to the ellipsoid height.
    frame(&format!(
        "{talker}GGA,{time},{pos},{quality},{:02},{:.1},{:.1},M,0.0,M,,",
        f.n_sv, f.hdop, f.height_m
    )) + &frame(&format!(
        "{talker}RMC,{time},A,{pos},{sog},{cog},{date},,,{mode}"
    ))
}

/// Degrees to `ddmm.mmmmm,H`, rounded first so minutes never print as 60.
fn angle(deg: f64, width: usize, pos: char, neg: char) -> String {
    let units = (deg.abs() * 6_000_000.0).round() as u64;
    let hemi = if deg < 0.0 && units > 0 { neg } else { pos };
    let (d, m) = (units / 6_000_000, units % 6_000_000);
    format!("{d:0width$}{:02}.{:05},{hemi}", m / 100_000, m % 100_000)
}

/// Wrap a sentence body in `$`, checksum and CRLF.
fn frame(body: &str) -> String {
    let sum = body.bytes().fold(0u8, |a, b| a ^ b);
    format!("${body}*{sum:02X}\r\n")
}

/// Destination for the sentences; stops after the first write error.
pub struct NmeaSink {
    out: Option<Box<dyn Write + Send>>,
}

impl NmeaSink {
    pub fn new(out: Box<dyn Write + Send>) -> Self {
        Self { out: Some(out) }
    }

    /// Write one epoch and flush it, so a live reader sees it at once.
    pub fn write_epoch(&mut self, talker: &str, epoch: Epoch, fix: Option<&NmeaFix>) {
        let Some(out) = &mut self.out else { return };
        let text = sentences(talker, epoch, fix);
        if let Err(e) = out.write_all(text.as_bytes()).and_then(|()| out.flush()) {
            log::error!("NMEA output stopped: {e}");
            self.out = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use gnss_rtk::prelude::TimeScale;

    fn fix(lat_deg: f64, lon_deg: f64, vel_en: Option<[f64; 2]>) -> NmeaFix {
        NmeaFix {
            lat_deg,
            lon_deg,
            height_m: 412.34,
            hdop: 1.26,
            n_sv: 7,
            vel_en,
            sbas: false,
        }
    }

    fn gpst(h: u8, m: u8, s: u8, ns: u32) -> Epoch {
        Epoch::from_gregorian(2025, 1, 5, h, m, s, ns, TimeScale::GPST)
    }

    #[test]
    fn checksum_matches_published_sentence() {
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
        assert_eq!(frame(body), format!("${body}*47\r\n"));
    }

    #[test]
    fn renders_fix_in_utc_with_velocity() {
        let f = fix(46.2075, 6.1557, Some([10.0, 5.0]));
        let text = sentences("GP", gpst(10, 0, 0, 0), Some(&f));
        let bodies: Vec<&str> = text.lines().map(|l| l.split('*').next().unwrap()).collect();
        assert_eq!(
            bodies,
            [
                "$GPGGA,095942.00,4612.45000,N,00609.34200,E,1,07,1.3,412.3,M,0.0,M,,",
                "$GPRMC,095942.00,A,4612.45000,N,00609.34200,E,21.73,63.4,050125,,,A",
            ]
        );
    }

    #[test]
    fn utc_offset_moves_the_date_back_at_gps_midnight() {
        let text = sentences("GP", gpst(0, 0, 5, 0), None);
        assert!(text.contains("RMC,235947.00,V,"), "{text}");
        assert!(text.contains(",040125,"), "{text}");
    }

    #[test]
    fn rounding_carries_instead_of_printing_sixty() {
        assert_eq!(angle(9.999_999_999, 2, 'N', 'S'), "1000.00000,N");
        assert_eq!(angle(-179.999_999_999, 3, 'E', 'W'), "18000.00000,W");
        let text = sentences("GP", gpst(10, 0, 17, 996_000_000), None);
        assert!(text.starts_with("$GPGGA,100000.00,"), "{text}");
        let north = fix(1.0, 1.0, Some([-0.001, 10.0]));
        let text = sentences("GP", gpst(10, 0, 0, 0), Some(&north));
        assert!(text.contains(",19.44,0.0,"), "{text}");
    }

    #[test]
    fn southern_and_western_hemispheres() {
        assert_eq!(angle(-33.8688, 2, 'N', 'S'), "3352.12800,S");
        assert_eq!(angle(-0.081, 3, 'E', 'W'), "00004.86000,W");
        assert_eq!(angle(-1e-12, 2, 'N', 'S'), "0000.00000,N");
    }

    #[test]
    fn no_fix_is_void_and_carries_no_position() {
        let text = sentences("GN", gpst(10, 0, 0, 0), None);
        let bodies: Vec<&str> = text.lines().map(|l| l.split('*').next().unwrap()).collect();
        assert_eq!(
            bodies,
            [
                "$GNGGA,095942.00,,,,,0,00,,,M,,M,,",
                "$GNRMC,095942.00,V,,,,,,,050125,,,N",
            ]
        );
    }

    #[test]
    fn course_is_empty_without_motion_and_speed_without_a_solve() {
        let slow = fix(1.0, 1.0, Some([0.1, 0.0]));
        let text = sentences("GP", gpst(10, 0, 0, 0), Some(&slow));
        assert!(text.contains(",E,0.19,,050125,"), "{text}");
        let none = fix(1.0, 1.0, None);
        let text = sentences("GP", gpst(10, 0, 0, 0), Some(&none));
        assert!(text.contains(",E,,,050125,"), "{text}");
    }

    #[test]
    fn sbas_fix_reports_differential_quality_and_mode() {
        let mut f = fix(1.0, 1.0, None);
        let text = sentences("GP", gpst(10, 0, 0, 0), Some(&f));
        assert!(
            text.contains(",E,1,07,") && text.contains(",,,A*"),
            "{text}"
        );
        f.sbas = true;
        let text = sentences("GP", gpst(10, 0, 0, 0), Some(&f));
        assert!(
            text.contains(",E,2,07,") && text.contains(",,,D*"),
            "{text}"
        );
    }

    #[test]
    fn talker_reflects_the_pool() {
        use Constellation::{GPS, Galileo, QZSS};
        assert_eq!(talker([GPS, GPS]), "GP");
        assert_eq!(talker([Galileo]), "GA");
        assert_eq!(talker([QZSS]), "GQ");
        assert_eq!(talker([GPS, Galileo]), "GN");
    }

    #[test]
    fn sink_stops_after_a_write_error() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicUsize, Ordering};
        struct Broken(Arc<AtomicUsize>);
        impl Write for Broken {
            fn write(&mut self, _: &[u8]) -> std::io::Result<usize> {
                self.0.fetch_add(1, Ordering::SeqCst);
                Err(std::io::ErrorKind::BrokenPipe.into())
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Ok(())
            }
        }
        let calls = Arc::new(AtomicUsize::new(0));
        let mut sink = NmeaSink::new(Box::new(Broken(calls.clone())));
        sink.write_epoch("GP", gpst(10, 0, 0, 0), None);
        sink.write_epoch("GP", gpst(10, 0, 2, 0), None);
        assert_eq!(calls.load(Ordering::SeqCst), 1);
    }
}
