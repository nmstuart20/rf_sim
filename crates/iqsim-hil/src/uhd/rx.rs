//! Single-channel finite timed acquisition through uhd-rs bindings.
use super::*;
use iqsim_contracts::hil::RadioModel;
use std::time::Instant;

/// Owns the RX metadata and streamer for one sc16 channel.
pub struct Rx {
    device: UhdDevice,
    stream: sys::uhd_rx_streamer_handle,
    md: sys::uhd_rx_metadata_handle,
}

// SAFETY: like UhdDevice, all handles move together and are used exclusively.
unsafe impl Send for Rx {}
impl Drop for Rx {
    fn drop(&mut self) {
        // SAFETY: each non-null handle was allocated once, including on partial setup.
        unsafe {
            if !self.md.is_null() {
                sys::uhd_rx_metadata_free(&mut self.md);
            }
            if !self.stream.is_null() {
                sys::uhd_rx_streamer_free(&mut self.stream);
            }
        }
    }
}
impl Rx {
    /// Open a serial-selected radio, tune in Hz and verify the negotiated settings.
    pub fn open(
        model: RadioModel,
        serial: &str,
        ch: usize,
        rate: f64,
        hz: f64,
        gain: f64,
    ) -> Result<Self, HilError> {
        let mut d = UhdDevice::open(serial, &format!("serial={serial}"))?;
        if !model.matches_mboard(&d.mboard_name()?) || d.serial()? != serial {
            return Err(HilError::setup(serial, "RX model or serial mismatch"));
        }
        let mut req = sys::uhd_tune_request_t {
            target_freq: hz,
            rf_freq_policy: sys::uhd_tune_request_policy_t::UHD_TUNE_REQUEST_POLICY_AUTO,
            rf_freq: 0.,
            dsp_freq_policy: sys::uhd_tune_request_policy_t::UHD_TUNE_REQUEST_POLICY_AUTO,
            dsp_freq: 0.,
            args: ptr::null_mut(),
        };
        let mut res = sys::uhd_tune_result_t {
            clipped_rf_freq: 0.,
            target_rf_freq: 0.,
            actual_rf_freq: 0.,
            target_dsp_freq: 0.,
            actual_dsp_freq: 0.,
        };
        // SAFETY: owned device, initialized tune structs and static empty gain name.
        unsafe {
            d.ok(sys::uhd_usrp_set_rx_rate(d.usrp, rate, ch))?;
            d.ok(sys::uhd_usrp_set_rx_freq(d.usrp, &mut req, ch, &mut res))?;
            d.ok(sys::uhd_usrp_set_rx_gain(d.usrp, gain, ch, c"".as_ptr()))?;
            let actual = d.f64_out(|h, v| sys::uhd_usrp_get_rx_rate(h, ch, v))?;
            let center = d.f64_out(|h, v| sys::uhd_usrp_get_rx_freq(h, ch, v))?;
            let level = d.f64_out(|h, v| sys::uhd_usrp_get_rx_gain(h, ch, c"".as_ptr(), v))?;
            if !((actual - rate).abs() <= rate * 1e-12
                && (center - hz).abs() <= 1.
                && (level - gain).abs() <= 1e-6)
            {
                return Err(HilError::setup(
                    serial,
                    format!("RX coerced to {actual} S/s, {center} Hz, gain {level} dB"),
                ));
            }
        }
        let mut rx = Self {
            device: d,
            stream: ptr::null_mut(),
            md: ptr::null_mut(),
        };
        let mut channel = ch;
        let mut args = sys::uhd_stream_args_t {
            cpu_format: c"sc16".as_ptr().cast_mut(),
            otw_format: c"sc16".as_ptr().cast_mut(),
            args: c"".as_ptr().cast_mut(),
            channel_list: &mut channel,
            n_channels: 1,
        };
        // SAFETY: UHD copies the stream arguments. Handles live until Drop.
        unsafe {
            rx.device.ok(sys::uhd_rx_streamer_make(&mut rx.stream))?;
            rx.device.ok(sys::uhd_rx_metadata_make(&mut rx.md))?;
            rx.device.ok(sys::uhd_usrp_get_rx_stream(
                rx.device.usrp,
                &mut args,
                rx.stream,
            ))?;
        }
        Ok(rx)
    }
    /// Arm a finite burst at a whole device second, returning the estimated
    /// monotonic instant and exact device timestamp in ps.
    pub fn start(&mut self, samples: u64) -> Result<(Instant, i64), HilError> {
        let before = Instant::now();
        let now = self.device.time_now()?;
        let midpoint = before + before.elapsed() / 2;
        let start = now.plus(Duration::from_millis(250)).ceil_secs();
        let ps = start
            .full_secs
            .checked_mul(1_000_000_000_000)
            .ok_or_else(|| HilError::setup(&self.device.name, "RX device time outside ps range"))?;
        let command = sys::uhd_stream_cmd_t {
            stream_mode: sys::uhd_stream_mode_t::UHD_STREAM_MODE_NUM_SAMPS_AND_DONE,
            num_samps: usize::try_from(samples)
                .map_err(|_| HilError::setup(&self.device.name, "RX count overflow"))?,
            stream_now: false,
            time_spec_full_secs: start.full_secs,
            time_spec_frac_secs: 0.,
        };
        // SAFETY: the streamer is configured and the command outlives this call.
        self.device
            .ok(unsafe { sys::uhd_rx_streamer_issue_stream_cmd(self.stream, &command) })?;
        Ok((
            midpoint
                + Duration::from_secs_f64((start.full_secs - now.full_secs) as f64 - now.frac_secs),
            ps,
        ))
    }
    /// Receive one packet or fragment and its first sample's device time in ps.
    pub fn receive(&mut self, out: &mut [[i16; 2]]) -> Result<(usize, i64), HilError> {
        let mut buf = out.as_mut_ptr().cast::<c_void>();
        let (mut n, mut code, mut timed, mut sec, mut frac) = (0, 0, false, 0, 0.);
        // SAFETY: exactly one sc16 channel with space for out.len() pairs. The
        // streamer and metadata are exclusively owned. Outputs live across calls.
        unsafe {
            self.device.ok(sys::uhd_rx_streamer_recv(
                self.stream,
                &mut buf,
                out.len(),
                &mut self.md,
                2.,
                true,
                &mut n,
            ))?;
            self.device
                .ok(sys::uhd_rx_metadata_error_code(self.md, &mut code))?;
            self.device
                .ok(sys::uhd_rx_metadata_has_time_spec(self.md, &mut timed))?;
            if code != 0 || !timed {
                return Err(HilError::transport(
                    &self.device.name,
                    format!(
                        "RX metadata error {code:#x} (0x8 overflow), timestamp present: {timed}"
                    ),
                ));
            }
            self.device
                .ok(sys::uhd_rx_metadata_time_spec(self.md, &mut sec, &mut frac))?;
        }
        let ps = sec as i128 * 1_000_000_000_000 + (frac * 1e12).round() as i128;
        Ok((
            n,
            i64::try_from(ps)
                .map_err(|_| HilError::transport(&self.device.name, "RX timestamp overflow"))?,
        ))
    }
}
