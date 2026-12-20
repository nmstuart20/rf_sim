//! [`TxDevice`] over libuhd's C API (`uhd-sys`, feature `uhd`; contracts §27).
//!
//! This is the crate's only unsafe code. Every call goes through the C API declared in
//! `uhd.h`, whose handles are opaque pointers that UHD allocates and frees:
//!
//! - A [`UhdDevice`] owns one `uhd_usrp_handle`, at most one `uhd_tx_streamer_handle`
//!   and one `uhd_async_metadata_handle`. They are created in [`UhdDevice::open`] and
//!   [`TxDevice::open_stream`], never shared or copied, and freed in `Drop` in reverse
//!   order (streamer before the USRP).
//! - Strings passed in are `CString`s that outlive the call. Strings coming out are
//!   written by UHD into buffers whose length we pass, and are read up to the first
//!   NUL inside that buffer.
//! - `uhd_usrp_tx_info_t` is filled by UHD and released with `uhd_usrp_tx_info_free`
//!   exactly once.
//! - Send buffers are slices that outlive the call. UHD reads `samps_per_buff` sc16
//!   samples (4 bytes each) from each, and the slices hold that many.
//!
//! UHD's multi_usrp is not documented as thread-safe across concurrent calls, so a
//! `UhdDevice` is used from one thread at a time (`&mut self`); moving it between
//! threads is allowed (`Send`), as UHD's threading notes permit.

#![allow(unsafe_code)]

use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_void};
use std::ptr;
use std::time::Duration;

use uhd_sys as sys;

use crate::HilError;
use crate::device::{AsyncEvent, EventCode, SendMeta, TimeSpec, TuneResult, TxDevice};

const TEXT: usize = 512;

fn c_string(device: &str, s: &str) -> Result<CString, HilError> {
    CString::new(s).map_err(|_| HilError::setup(device, format!("\"{s}\" contains a NUL byte")))
}

fn text(buf: &[c_char]) -> String {
    let bytes: Vec<u8> = buf
        .iter()
        .take_while(|&&c| c != 0)
        .map(|&c| c as u8)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

/// The last error UHD recorded on this thread.
fn last_error() -> String {
    let mut buf = [0 as c_char; TEXT];
    // SAFETY: UHD writes at most `TEXT` bytes, NUL-terminated, into `buf`.
    unsafe { sys::uhd_get_last_error(buf.as_mut_ptr(), TEXT) };
    text(&buf)
}

/// `uhd_get_version_string`: the loaded libuhd's version.
pub fn version() -> String {
    let mut buf = [0 as c_char; TEXT];
    // SAFETY: as in `last_error`.
    unsafe { sys::uhd_get_version_string(buf.as_mut_ptr(), TEXT) };
    text(&buf)
}

/// `uhd_usrp_find`: the device address strings matching `args`.
pub fn find(args: &str) -> Result<Vec<String>, HilError> {
    let a = c_string("find", args)?;
    let mut v: sys::uhd_string_vector_handle = ptr::null_mut();
    // SAFETY: `v` receives a vector UHD allocates; it is freed below on every path.
    unsafe {
        check("find", sys::uhd_string_vector_make(&mut v))?;
        let found = (|| {
            check("find", sys::uhd_usrp_find(a.as_ptr(), &mut v))?;
            let mut out = Vec::new();
            let mut n = 0usize;
            check("find", sys::uhd_string_vector_size(v, &mut n))?;
            for i in 0..n {
                let mut buf = [0 as c_char; TEXT];
                check(
                    "find",
                    sys::uhd_string_vector_at(v, i, buf.as_mut_ptr(), TEXT),
                )?;
                out.push(text(&buf));
            }
            Ok(out)
        })();
        sys::uhd_string_vector_free(&mut v);
        found
    }
}

fn check(device: &str, code: sys::uhd_error::Type) -> Result<(), HilError> {
    if code == sys::uhd_error::UHD_ERROR_NONE {
        Ok(())
    } else {
        let detail = last_error();
        Err(HilError::setup(
            device,
            if detail.is_empty() {
                format!("UHD error {code}")
            } else {
                format!("UHD error {code}: {detail}")
            },
        ))
    }
}

/// One radio opened through libuhd.
pub struct UhdDevice {
    name: String,
    usrp: sys::uhd_usrp_handle,
    streamer: sys::uhd_tx_streamer_handle,
    async_md: sys::uhd_async_metadata_handle,
    channels: usize,
    stream_width: usize,
}

// SAFETY: the handles are owned exclusively by this value and only used through
// `&mut self`; UHD permits using a multi_usrp from a thread other than the one that
// created it.
unsafe impl Send for UhdDevice {}

impl UhdDevice {
    /// Opens the radio matching `args` (`uhd_usrp_make`). `name` labels errors.
    pub fn open(name: &str, args: &str) -> Result<Self, HilError> {
        let a = c_string(name, args)?;
        let mut usrp: sys::uhd_usrp_handle = ptr::null_mut();
        // SAFETY: `usrp` receives a handle UHD allocates; on failure UHD leaves it
        // null or valid, and `uhd_usrp_free` accepts both.
        let made = unsafe { sys::uhd_usrp_make(&mut usrp, a.as_ptr()) };
        if made != sys::uhd_error::UHD_ERROR_NONE {
            let detail = last_error();
            if !usrp.is_null() {
                // SAFETY: frees the handle allocated above, once.
                unsafe { sys::uhd_usrp_free(&mut usrp) };
            }
            return Err(HilError::setup(
                name,
                format!(
                    "cannot open a radio with \"{args}\": {detail} (check `uhd_find_devices`, the USB or network link, and UHD_IMAGES_DIR)"
                ),
            ));
        }
        let mut async_md: sys::uhd_async_metadata_handle = ptr::null_mut();
        // SAFETY: allocates the async metadata handle freed in Drop.
        let r = unsafe { sys::uhd_async_metadata_make(&mut async_md) };
        let mut dev = Self {
            name: name.to_owned(),
            usrp,
            streamer: ptr::null_mut(),
            async_md,
            channels: 0,
            stream_width: 0,
        };
        check(name, r)?;
        let mut n = 0usize;
        // SAFETY: valid handle; UHD writes one usize.
        check(name, unsafe {
            sys::uhd_usrp_get_tx_num_channels(dev.usrp, &mut n)
        })?;
        dev.channels = n;
        Ok(dev)
    }

    fn ok(&self, code: sys::uhd_error::Type) -> Result<(), HilError> {
        if code == sys::uhd_error::UHD_ERROR_NONE {
            return Ok(());
        }
        let mut buf = [0 as c_char; TEXT];
        // SAFETY: valid handle; UHD writes at most TEXT bytes.
        unsafe { sys::uhd_usrp_last_error(self.usrp, buf.as_mut_ptr(), TEXT) };
        let detail = text(&buf);
        Err(HilError::setup(
            &self.name,
            format!("UHD error {code}: {detail}"),
        ))
    }

    fn f64_out(
        &self,
        f: impl FnOnce(sys::uhd_usrp_handle, *mut f64) -> sys::uhd_error::Type,
    ) -> Result<f64, HilError> {
        let mut v = 0.0;
        self.ok(f(self.usrp, &mut v))?;
        Ok(v)
    }
}

impl Drop for UhdDevice {
    fn drop(&mut self) {
        // SAFETY: each handle was allocated by UHD in this value and is freed once,
        // the streamer before the USRP that owns it.
        unsafe {
            if !self.streamer.is_null() {
                sys::uhd_tx_streamer_free(&mut self.streamer);
            }
            if !self.async_md.is_null() {
                sys::uhd_async_metadata_free(&mut self.async_md);
            }
            if !self.usrp.is_null() {
                sys::uhd_usrp_free(&mut self.usrp);
            }
        }
    }
}

impl TxDevice for UhdDevice {
    fn mboard_name(&mut self) -> Result<String, HilError> {
        let mut buf = [0 as c_char; TEXT];
        // SAFETY: valid handle; UHD writes at most TEXT bytes.
        self.ok(unsafe { sys::uhd_usrp_get_mboard_name(self.usrp, 0, buf.as_mut_ptr(), TEXT) })?;
        Ok(text(&buf))
    }

    fn serial(&mut self) -> Result<String, HilError> {
        // SAFETY: zeroed is a valid empty info (all null pointers); UHD fills it with
        // strings it allocates, released once by `uhd_usrp_tx_info_free`.
        unsafe {
            let mut info: sys::uhd_usrp_tx_info_t = std::mem::zeroed();
            self.ok(sys::uhd_usrp_get_tx_info(self.usrp, 0, &mut info))?;
            let serial = if info.mboard_serial.is_null() {
                String::new()
            } else {
                CStr::from_ptr(info.mboard_serial)
                    .to_string_lossy()
                    .into_owned()
            };
            sys::uhd_usrp_tx_info_free(&mut info);
            Ok(serial)
        }
    }

    fn num_tx_channels(&mut self) -> Result<usize, HilError> {
        Ok(self.channels)
    }

    fn set_clock_source(&mut self, source: &str) -> Result<(), HilError> {
        let s = c_string(&self.name, source)?;
        // SAFETY: valid handle and NUL-terminated string living past the call.
        self.ok(unsafe { sys::uhd_usrp_set_clock_source(self.usrp, s.as_ptr(), 0) })
    }

    fn set_time_source(&mut self, source: &str) -> Result<(), HilError> {
        let s = c_string(&self.name, source)?;
        // SAFETY: as above.
        self.ok(unsafe { sys::uhd_usrp_set_time_source(self.usrp, s.as_ptr(), 0) })
    }

    fn ref_locked(&mut self) -> Result<Option<bool>, HilError> {
        let name = c_string(&self.name, "ref_locked")?;
        // SAFETY: the sensor value handle is allocated and freed here; the USRP
        // handle is valid. A missing sensor is reported as an error code, which we
        // map to `None`.
        unsafe {
            let mut value: sys::uhd_sensor_value_handle = ptr::null_mut();
            self.ok(sys::uhd_sensor_value_make(&mut value))?;
            let got = sys::uhd_usrp_get_mboard_sensor(self.usrp, name.as_ptr(), 0, &mut value);
            let mut locked = false;
            let result = if got == sys::uhd_error::UHD_ERROR_NONE {
                self.ok(sys::uhd_sensor_value_to_bool(value, &mut locked))
                    .map(|()| Some(locked))
            } else {
                Ok(None)
            };
            sys::uhd_sensor_value_free(&mut value);
            result
        }
    }

    fn master_clock_rate(&mut self) -> Result<f64, HilError> {
        // SAFETY: valid handle; UHD writes one f64.
        self.f64_out(|h, v| unsafe { sys::uhd_usrp_get_master_clock_rate(h, 0, v) })
    }

    fn set_tx_rate(&mut self, rate: f64, channel: usize) -> Result<(), HilError> {
        // SAFETY: valid handle.
        self.ok(unsafe { sys::uhd_usrp_set_tx_rate(self.usrp, rate, channel) })
    }

    fn tx_rate(&mut self, channel: usize) -> Result<f64, HilError> {
        // SAFETY: valid handle; UHD writes one f64.
        self.f64_out(|h, v| unsafe { sys::uhd_usrp_get_tx_rate(h, channel, v) })
    }

    fn tune(&mut self, freq_hz: f64, channel: usize) -> Result<TuneResult, HilError> {
        let mut req = sys::uhd_tune_request_t {
            target_freq: freq_hz,
            rf_freq_policy: sys::uhd_tune_request_policy_t::UHD_TUNE_REQUEST_POLICY_AUTO,
            rf_freq: 0.0,
            dsp_freq_policy: sys::uhd_tune_request_policy_t::UHD_TUNE_REQUEST_POLICY_AUTO,
            dsp_freq: 0.0,
            args: ptr::null_mut(),
        };
        let mut res = sys::uhd_tune_result_t {
            clipped_rf_freq: 0.0,
            target_rf_freq: 0.0,
            actual_rf_freq: 0.0,
            target_dsp_freq: 0.0,
            actual_dsp_freq: 0.0,
        };
        // SAFETY: valid handle; both structs live past the call (null args = none).
        self.ok(unsafe { sys::uhd_usrp_set_tx_freq(self.usrp, &mut req, channel, &mut res) })?;
        Ok(TuneResult {
            rf_freq_hz: res.actual_rf_freq,
            dsp_freq_hz: res.actual_dsp_freq,
        })
    }

    fn tx_freq(&mut self, channel: usize) -> Result<f64, HilError> {
        // SAFETY: valid handle; UHD writes one f64.
        self.f64_out(|h, v| unsafe { sys::uhd_usrp_get_tx_freq(h, channel, v) })
    }

    fn set_tx_gain(&mut self, gain_db: f64, channel: usize) -> Result<(), HilError> {
        let all = c_string(&self.name, "")?;
        // SAFETY: valid handle; empty gain name selects the overall gain.
        self.ok(unsafe { sys::uhd_usrp_set_tx_gain(self.usrp, gain_db, channel, all.as_ptr()) })
    }

    fn tx_gain(&mut self, channel: usize) -> Result<f64, HilError> {
        let all = c_string(&self.name, "")?;
        // SAFETY: as above; UHD writes one f64.
        self.f64_out(|h, v| unsafe { sys::uhd_usrp_get_tx_gain(h, channel, all.as_ptr(), v) })
    }

    fn set_tx_antenna(&mut self, antenna: &str, channel: usize) -> Result<(), HilError> {
        let a = c_string(&self.name, antenna)?;
        // SAFETY: valid handle and string.
        self.ok(unsafe { sys::uhd_usrp_set_tx_antenna(self.usrp, a.as_ptr(), channel) })
    }

    fn set_tx_bandwidth(&mut self, bandwidth_hz: f64, channel: usize) -> Result<(), HilError> {
        // SAFETY: valid handle.
        self.ok(unsafe { sys::uhd_usrp_set_tx_bandwidth(self.usrp, bandwidth_hz, channel) })
    }

    fn tx_bandwidth(&mut self, channel: usize) -> Result<f64, HilError> {
        // SAFETY: valid handle; UHD writes one f64.
        self.f64_out(|h, v| unsafe { sys::uhd_usrp_get_tx_bandwidth(h, channel, v) })
    }

    fn set_time_now(&mut self, time: TimeSpec) -> Result<(), HilError> {
        // SAFETY: valid handle.
        self.ok(unsafe { sys::uhd_usrp_set_time_now(self.usrp, time.full_secs, time.frac_secs, 0) })
    }

    fn set_time_next_pps(&mut self, time: TimeSpec) -> Result<(), HilError> {
        // SAFETY: valid handle.
        self.ok(unsafe {
            sys::uhd_usrp_set_time_next_pps(self.usrp, time.full_secs, time.frac_secs, 0)
        })
    }

    fn time_now(&mut self) -> Result<TimeSpec, HilError> {
        let (mut s, mut f) = (0i64, 0.0f64);
        // SAFETY: valid handle; UHD writes one i64 and one f64.
        self.ok(unsafe { sys::uhd_usrp_get_time_now(self.usrp, 0, &mut s, &mut f) })?;
        Ok(TimeSpec::new(s, f))
    }

    fn time_last_pps(&mut self) -> Result<TimeSpec, HilError> {
        let (mut s, mut f) = (0i64, 0.0f64);
        // SAFETY: as above.
        self.ok(unsafe { sys::uhd_usrp_get_time_last_pps(self.usrp, 0, &mut s, &mut f) })?;
        Ok(TimeSpec::new(s, f))
    }

    fn open_stream(&mut self, channels: &[usize]) -> Result<(), HilError> {
        if !self.streamer.is_null() {
            return Err(HilError::setup(
                &self.name,
                "the TX streamer is already open",
            ));
        }
        if channels.is_empty()
            || channels.len() > self.channels
            || channels.iter().any(|&ch| ch >= self.channels)
        {
            return Err(HilError::setup(&self.name, "invalid TX channel list"));
        }
        let cpu = c_string(&self.name, "sc16")?;
        let otw = c_string(&self.name, "sc16")?;
        let args = c_string(&self.name, "")?;
        let mut list: Vec<usize> = channels.to_vec();
        let mut sa = sys::uhd_stream_args_t {
            cpu_format: cpu.as_ptr() as *mut c_char,
            otw_format: otw.as_ptr() as *mut c_char,
            args: args.as_ptr() as *mut c_char,
            channel_list: list.as_mut_ptr(),
            n_channels: list.len() as std::os::raw::c_int,
        };
        // SAFETY: the streamer handle is allocated here and freed in Drop; the stream
        // arguments point at strings and a channel list that outlive the call (UHD
        // copies them).
        unsafe {
            let made = sys::uhd_tx_streamer_make(&mut self.streamer);
            self.ok(made)?;
            self.ok(sys::uhd_usrp_get_tx_stream(
                self.usrp,
                &mut sa,
                self.streamer,
            ))?;
        }
        self.stream_width = channels.len();
        Ok(())
    }

    fn send(
        &mut self,
        buffers: &[&[i16]],
        meta: SendMeta,
        timeout: Duration,
    ) -> Result<usize, HilError> {
        if self.stream_width == 0 {
            return Err(HilError::transport(&self.name, "no TX streamer"));
        }
        let samples = buffers.first().map_or(0, |b| b.len() / 2);
        if buffers.len() != self.stream_width || buffers.iter().any(|b| b.len() != 2 * samples) {
            return Err(HilError::transport(
                &self.name,
                "TX buffers differ in length",
            ));
        }
        let mut ptrs: Vec<*const c_void> = buffers.iter().map(|b| b.as_ptr().cast()).collect();
        let (has_time, full, frac) = meta
            .time
            .map_or((false, 0, 0.0), |t| (true, t.full_secs, t.frac_secs));
        let mut md: sys::uhd_tx_metadata_handle = ptr::null_mut();
        let mut sent = 0usize;
        // SAFETY: the metadata handle is allocated and freed here; each buffer holds
        // at least `samples` sc16 samples and outlives the call; the streamer is valid.
        unsafe {
            self.ok(sys::uhd_tx_metadata_make(
                &mut md,
                has_time,
                full,
                frac,
                meta.start_of_burst,
                meta.end_of_burst,
            ))?;
            let r = sys::uhd_tx_streamer_send(
                self.streamer,
                ptrs.as_mut_ptr(),
                samples,
                &mut md,
                timeout.as_secs_f64(),
                &mut sent,
            );
            sys::uhd_tx_metadata_free(&mut md);
            if r != sys::uhd_error::UHD_ERROR_NONE {
                let e = self.ok(r).unwrap_err();
                return Err(HilError::transport(
                    &self.name,
                    format!("send failed: {}", e.message),
                ));
            }
        }
        Ok(sent)
    }

    fn poll_event(&mut self, timeout: Duration) -> Result<Option<AsyncEvent>, HilError> {
        if self.stream_width == 0 {
            return Ok(None);
        }
        let mut valid = false;
        // SAFETY: the streamer and async metadata handles are valid; UHD writes into
        // them and into the out parameters.
        unsafe {
            let r = sys::uhd_tx_streamer_recv_async_msg(
                self.streamer,
                &mut self.async_md,
                timeout.as_secs_f64(),
                &mut valid,
            );
            self.ok(r)?;
            if !valid {
                return Ok(None);
            }
            let mut code: sys::uhd_async_metadata_event_code_t::Type = 0;
            self.ok(sys::uhd_async_metadata_event_code(self.async_md, &mut code))?;
            let mut channel = 0usize;
            self.ok(sys::uhd_async_metadata_channel(self.async_md, &mut channel))?;
            let mut has_time = false;
            self.ok(sys::uhd_async_metadata_has_time_spec(
                self.async_md,
                &mut has_time,
            ))?;
            let time = if has_time {
                let (mut s, mut f) = (0i64, 0.0f64);
                self.ok(sys::uhd_async_metadata_time_spec(
                    self.async_md,
                    &mut s,
                    &mut f,
                ))?;
                Some(TimeSpec::new(s, f))
            } else {
                None
            };
            Ok(Some(AsyncEvent {
                code: EventCode::from_code(code),
                channel,
                time,
            }))
        }
    }
}

/// An [`crate::device::Opener`] for real radios.
pub fn opener() -> Box<crate::device::Opener> {
    Box::new(|args: &str| Ok(Box::new(UhdDevice::open(args, args)?) as Box<dyn TxDevice>))
}

mod rx;
pub use rx::Rx;
