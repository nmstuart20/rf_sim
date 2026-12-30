//! The link query: what an antenna on another platform sees from an emission, at
//! link-budget level (contracts §16.3).
//!
//! This crate defines the question and the answer. The runtime answers it with the
//! same light-time solver, phase centres, patterns, polarization and blockage the
//! renderer uses, so behavior and rendering agree on geometry without this crate
//! depending on the antenna code.

use iqsim_core::{TruthDuration, TruthTime};

/// An antenna installation registered with the link model (a platform, a mount and
/// its pattern). The runtime assigns the numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct AntennaId(pub u32);

/// A link query: radiate `power_w` at `carrier_uhz` from `tx` at `emit_time`; what
/// does `rx` see?
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkRequest {
    /// Transmitting antenna.
    pub tx: AntennaId,
    /// Receiving antenna.
    pub rx: AntennaId,
    /// Emission instant (the transmitter is evaluated here).
    pub emit_time: TruthTime,
    /// Carrier, µHz (patterns are built at it).
    pub carrier_uhz: i64,
    /// Power at the transmit antenna input, W.
    pub power_w: f64,
}

/// The answer to a [`LinkRequest`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkReport {
    /// The emission instant asked about.
    pub emit_time: TruthTime,
    /// Light time τ (forward solution from the emission instant), s.
    pub delay_s: f64,
    /// Arrival: `emit_time + τ`, rounded up to the next picosecond, so an event at
    /// this time never precedes the physical arrival.
    pub arrival: TruthTime,
    /// Phase-centre range, m (`c·τ`).
    pub range_m: f64,
    /// Free-space power factor `(λ/(4π·R))²`.
    pub free_space: f64,
    /// Transmit pattern gain toward the receiver, linear.
    pub tx_gain: f64,
    /// Receive pattern gain toward the transmitter, linear.
    pub rx_gain: f64,
    /// Polarization efficiency, 0 to 1.
    pub polarization: f64,
    /// Product of the shadow-loss factors (1 when neither end is blocked), power.
    pub shadow: f64,
    /// The transmit ray is blocked by the transmitter's airframe.
    pub tx_blocked: bool,
    /// The receive ray is blocked by the receiver's airframe.
    pub rx_blocked: bool,
    /// The direct ray is obstructed by terrain or the Earth (contracts §26.2). Always
    /// false without propagation.
    pub obstructed: bool,
    /// Applied direct-ray diffraction loss, dB (0 when clear or without
    /// propagation), as the renderer applies it (contracts §26.8).
    pub diffraction_loss_db: f64,
    /// Received power at the receive antenna output, W:
    /// `P_t · free_space · tx_gain · rx_gain · polarization · shadow ·
    /// 10^(−diffraction_loss_db/10)`. A multipath link reports its direct ray only:
    /// a reflection never changes a listener's timing or sensitivity (§26.8).
    pub received_power_w: f64,
}

/// When an emission's pulse train can arrive at a receiver, over every modelled
/// path (contracts §16.2, §26.8).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArrivalSpan {
    /// Direct-ray arrival of the first pulse start (rounded up to 1 ps, as
    /// [`LinkReport::arrival`]). No path arrives earlier than `early` before it.
    pub first: TruthTime,
    /// Direct-ray delay of the first pulse start, s: the light time plus any
    /// atmospheric group delay.
    pub first_delay_s: f64,
    /// No path delivers any part of the last pulse end later than this.
    pub last: TruthTime,
    /// How much earlier than `first` another modelled path could arrive (zero unless
    /// an atmosphere delays paths differently, contracts §32.5).
    pub early: TruthDuration,
}

/// Answers link queries. Implementations are pure: the same request gives the same
/// report, so behavior stays deterministic.
pub trait LinkQuery {
    /// What `request.rx` sees from the emission (an error names what failed, for
    /// example a light-time solution or an unknown antenna).
    fn query(&self, request: &LinkRequest) -> Result<LinkReport, String>;

    /// The arrivals of an emission whose first pulse starts at `request.emit_time`
    /// and whose last pulse ends at `last_emit` (not before it). The default asks
    /// [`query`](Self::query) at both instants, which is exact for a single path:
    /// arrival `t + τ(t)` increases with `t`. A model with delayed paths (a
    /// reflection) must extend `last` to cover them.
    fn arrival_span(
        &self,
        request: &LinkRequest,
        last_emit: TruthTime,
    ) -> Result<ArrivalSpan, String> {
        let first = self.query(request)?;
        let last = self.query(&LinkRequest {
            emit_time: last_emit,
            ..*request
        })?;
        Ok(ArrivalSpan {
            first: first.arrival,
            first_delay_s: first.delay_s,
            last: last.arrival,
            early: TruthDuration::ZERO,
        })
    }

    /// Geodetic position, pressure altitude and local motion at emission.
    fn aircraft(
        &self,
        _antenna: AntennaId,
        _at: TruthTime,
    ) -> Result<iqsim_waveform::mode_s::Aircraft, String> {
        Err("this link model has no aircraft state".into())
    }

    /// The ISA pressure altitude, ft, of the platform carrying `antenna` at `at`
    /// (its origin, through the run's geoid and local pressure: contracts §12.6). A
    /// Mode C transponder encodes it. The default has no world model and fails.
    fn pressure_altitude_ft(&self, antenna: AntennaId, at: TruthTime) -> Result<f64, String> {
        let _ = (antenna, at);
        Err("this link model has no altitude model".to_owned())
    }
}
