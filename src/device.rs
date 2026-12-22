use rustfft::num_complex::Complex32;
use std::sync::Arc;
use std::thread;

use crate::code::Signal;
use crate::iq_queue::IqQueue;
use crate::receiver::IQReader;

pub struct RtlSdrDevice {
    controller: rtlsdr_mt::Controller,
    queue: Arc<IqQueue>,
}

impl Drop for RtlSdrDevice {
    fn drop(&mut self) {
        log::warn!(
            "rtlsdr: stopping read. num_samples={}/{}",
            self.queue.num_pending(),
            self.queue.num_total()
        );

        self.controller.cancel_async_read();
    }
}

impl IQReader for RtlSdrDevice {
    fn read_iq_block(
        &mut self,
        _off_samples: usize,
        num_samples: usize,
    ) -> Result<Vec<Complex32>, Box<dyn std::error::Error>> {
        self.queue
            .read(num_samples)
            .ok_or_else(|| "rtl-sdr stream closed".into())
    }
}

impl RtlSdrDevice {
    #[allow(clippy::result_unit_err)]
    pub fn new(sig: Signal, fs: f64) -> Result<RtlSdrDevice, ()> {
        let devices = rtlsdr_mt::devices();

        for dev in devices {
            log::warn!("found rtl-sdr: {:?}", dev);
        }

        let (ctl, mut reader) = rtlsdr_mt::open(0)?;
        let mut m = Self {
            controller: ctl,
            queue: Arc::default(),
        };

        let mut tunes = rtlsdr_mt::TunerGains::default();
        let gains = m.controller.tuner_gains(&mut tunes);
        log::warn!("gain: {:?}", gains);
        let g_max = gains.iter().max().unwrap();

        log::warn!("Using gain: {g_max}");

        //m.controller.enable_agc().expect("Failed to enable agc");
        m.controller
            .set_tuner_gain(*g_max)
            .expect("Failed to enable agc");
        m.controller
            .set_bias_tee(1)
            .expect("Failed to set bias tee");
        m.controller
            .set_center_freq(sig.carrier_hz() as u32)
            .expect("Failed to change center freq");
        m.controller
            .set_sample_rate(fs as u32)
            .expect("Failed to change sample rate");
        m.controller.reset_buffer().expect("Failed to reset buffer");
        let ppm = m.controller.ppm();

        log::warn!("ppm={ppm}");

        let queue = m.queue.clone();
        thread::spawn(move || {
            loop {
                log::warn!("starting async_read");
                reader
                    .read_async(0, 0, |bytes| queue.push_rtlsdr_bytes(bytes))
                    .unwrap();
            }
        });

        Ok(m)
    }
}
