use core::sync::atomic::Ordering;
use rustfft::num_complex::Complex32;
use std::io::Read;
use std::io::Write;
use std::net::TcpStream;
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::thread;
use std::thread::JoinHandle;
use std::time::Instant;

use crate::code::Signal;
use crate::iq_queue::IqQueue;
use crate::receiver::IQReader;

pub struct RtlSdrTcp {
    queue: Arc<IqQueue>,
    read_th: Option<JoinHandle<()>>,
    ts: Instant,
}

impl Drop for RtlSdrTcp {
    fn drop(&mut self) {
        let tot = self.queue.num_total();
        log::warn!(
            "num_samples={}/{} -- {:.2} sec. rate={:.1}/sec",
            self.queue.num_pending(),
            tot,
            self.ts.elapsed().as_secs_f64(),
            tot as f64 / self.ts.elapsed().as_secs_f64()
        );
    }
}

impl IQReader for RtlSdrTcp {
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

fn rtl_sdr_send_cmd(socket: &mut TcpStream, cmd: u8, param: u32) -> std::io::Result<()> {
    let res = socket.write(&cmd.to_be_bytes())?;
    assert_eq!(res, 1);
    let res = socket.write(&param.to_be_bytes())?;
    assert_eq!(res, 4);
    Ok(())
}

impl RtlSdrTcp {
    pub fn new(
        hostname: &str,
        exit_req: Arc<AtomicBool>,
        sig: Signal,
        fs: f64,
    ) -> std::io::Result<RtlSdrTcp> {
        let mut socket = TcpStream::connect(hostname)?;

        let mut m = RtlSdrTcp {
            queue: Arc::default(),
            read_th: None,
            ts: Instant::now(),
        };

        let queue = m.queue.clone();

        // set bias-t
        rtl_sdr_send_cmd(&mut socket, 0xe, 1)?;
        // set automatic gain control
        rtl_sdr_send_cmd(&mut socket, 0x8, 1)?;
        // set center frequency
        rtl_sdr_send_cmd(&mut socket, 0x1, sig.carrier_hz() as u32)?;
        // set sample rate
        rtl_sdr_send_cmd(&mut socket, 0x2, fs as u32)?;

        // set tuner gain
        //rtl_sdr_send_cmd(&mut socket, 0x4, 480)?;

        let th = thread::spawn(move || {
            loop {
                let mut data = [0u8; 2036 * 2];
                let res = socket.read_exact(&mut data);
                if res.is_err() {
                    log::warn!("Failed to read from rtl-sdr");
                    exit_req.store(true, Ordering::SeqCst);
                    queue.close();
                    break;
                }

                queue.push_rtlsdr_bytes(&data);
            }
        });
        m.read_th = Some(th);

        Ok(m)
    }
}
