//! Version 1 operator interface. All times are signed truth picoseconds.
//! Identities are opaque strings, scoped to one run.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// The native and future web adapters use this same protocol.
pub const VERSION: u32 = 1;

/// A single JSON frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct Envelope {
    /// Must be 1.
    #[schemars(range(min = 1, max = 1))]
    pub schema_version: u32,
    /// Stable across reconnects and unique per client session.
    #[schemars(length(min = 1, max = 128))]
    pub client_session_id: String,
    /// Request identifier, echoed in the response.
    #[schemars(length(min = 1, max = 128))]
    pub id: String,
    /// Message discriminator and typed payload.
    #[serde(flatten)]
    pub body: Message,
}

/// Wire message types.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(
    tag = "msg_type",
    content = "payload",
    rename_all = "snake_case",
    deny_unknown_fields
)]
pub enum Message {
    /// Submit a command.
    Command(Command),
    /// Read current state and optionally recover an acknowledgement.
    Status {
        /// Command ID in this session.
        #[serde(default)]
        command_id: Option<String>,
    },
    /// Durable outcome.
    Ack(Ack),
    /// Complete state after a status query.
    Snapshot(Snapshot),
    /// Best effort operator broadcast.
    Telemetry(Snapshot),
    /// Invalid frame or unavailable service.
    Error {
        /// Reason.
        message: String,
    },
}

/// One time-tagged operator action.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Command {
    /// Requested truth time.
    pub requested_ps: i64,
    /// Change to perform.
    pub action: Action,
}

/// Changes at an exclusive boundary. Entity names refer to emitters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Action {
    /// Start the prepared run at epoch zero.
    Start {},
    /// Close admission and drain committed blocks.
    Stop {},
    /// Append a flight primitive.
    Maneuver {
        /// Moving platform.
        platform: String,
        /// Replacement plan from the effective time.
        primitive: Maneuver,
    },
    /// Add an isotropic CW emitter on an existing platform.
    AddEntity(Source),
    /// Inject a narrowband CW jammer or band-limited Gaussian source.
    Inject {
        /// Emitter configuration.
        source: Source,
        /// Noise sample rate in Hz. Omit for a tone.
        #[serde(default)]
        noise_rate_hz: Option<u64>,
    },
    /// Retire a named emitter for the remainder of the run.
    RemoveEntity {
        /// Emitter name.
        target: String,
    },
    /// Resume future emissions.
    Enable {
        /// Emitter name.
        target: String,
    },
    /// Suppress future emissions.
    Disable {
        /// Emitter name.
        target: String,
    },
    /// Change a single parameter atomically.
    Set {
        /// Emitter name.
        target: String,
        /// New value.
        parameter: Parameter,
    },
}

/// Emitter on a platform origin.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Source {
    /// Unique emitter name.
    pub name: String,
    /// Existing platform.
    pub platform: String,
    /// Carrier in microhertz.
    pub frequency_uhz: i64,
    /// Transmit power in watts.
    pub power_w: f64,
}

/// One flight primitive using SI units or degrees.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Maneuver {
    /// Change true airspeed in metres per second.
    SpeedMps(f64),
    /// Turn to a heading in degrees.
    Turn {
        /// Heading relative to north.
        heading_deg: f64,
        /// Bank magnitude.
        bank_deg: f64,
    },
    /// Continue straight and level for the given picoseconds.
    StraightPs(i64),
}

/// Mutable emitter parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Parameter {
    /// Four octal digits.
    Squawk(String),
    /// Primary channel watts.
    PowerW(f64),
    /// Carrier in microhertz.
    FrequencyUhz(i64),
}

/// Original outcome returned unchanged on retry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Ack {
    /// Unique command number.
    pub ingress: u64,
    /// Effective time of the request.
    pub effective_ps: i64,
    /// Null for acceptance, otherwise the rejection reason.
    pub rejection: Option<String>,
    /// Stop only, exclusive sample indices after draining.
    pub final_output: BTreeMap<String, u64>,
}

/// Complete operator state. Never forwarded to IQ consumers.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Snapshot {
    /// Sequence of the last published snapshot.
    pub sequence: u64,
    /// Waiting, running, draining, finished or incomplete.
    pub state: String,
    /// Exclusive dependency boundary.
    pub commit_ps: i64,
    /// Processed behavior horizon.
    pub processed_ps: i64,
    /// Ordered render indices.
    pub render: BTreeMap<String, u64>,
    /// Required blocks delivered.
    pub delivered_blocks: u64,
    /// Latest readiness margin.
    pub render_margin_ns: Option<u64>,
    /// Latest delivery margin.
    pub delivery_margin_ns: Option<u64>,
    /// Latest command delay.
    pub command_delay_ps: Option<u64>,
    /// Missed readiness deadlines.
    pub underruns: u64,
    /// Failed command reply sends.
    pub reply_failures: u64,
    /// Current per-emitter state.
    pub entities: BTreeMap<String, BTreeMap<String, serde_json::Value>>,
    /// Latest received power in watts by transmitter and listener.
    pub links: BTreeMap<String, f64>,
    /// Recovered acknowledgement if requested and known.
    pub command: Option<Ack>,
    /// Exclusive output indices when known.
    pub final_output: BTreeMap<String, u64>,
}

/// Where a platform is. Privileged truth for the operator, and not part of the v1
/// messages: only the map editor shows it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct PlatformPosition {
    /// WGS84 latitude, degrees.
    pub lat: f64,
    /// WGS84 longitude, degrees.
    pub lon: f64,
    /// Height above the ellipsoid, metres.
    pub alt_m: f64,
    /// Course over ground, degrees from north. `None` below 0.1 m/s.
    pub course_deg: Option<f64>,
}

/// Snapshot provider shared by native and web transports.
pub trait StatusProvider {
    /// Publish increments the telemetry sequence. A query reads its current value.
    fn snapshot(&self, publish: bool) -> Snapshot;

    /// The platforms by name at the end of the last delivered block, without the
    /// satellites of `[gnss]`. The default has none.
    fn platforms(&self) -> BTreeMap<String, PlatformPosition> {
        BTreeMap::new()
    }
}

/// Runtime interface. Admission completes before the transport attempts delivery.
pub trait CommandHandler: StatusProvider {
    /// Dispatch one request. The callback returns whether delivery was queued.
    fn handle(&self, request: Envelope, reply: &mut dyn FnMut(Message) -> bool);

    /// Dispatch requests that were already queued together, so the runtime can
    /// make one durable sync cover several admissions. `reply(i, message)`
    /// answers `requests[i]`; each request gets exactly one reply. The default
    /// handles them one at a time.
    fn handle_batch(&self, requests: Vec<Envelope>, reply: &mut dyn FnMut(usize, Message) -> bool) {
        for (i, request) in requests.into_iter().enumerate() {
            self.handle(request, &mut |m| reply(i, m));
        }
    }
}

/// One bounded service iteration on the adapter's owning thread.
pub trait ControlService: Send {
    /// Poll for a request and publish due telemetry.
    fn poll(&mut self, handler: &dyn CommandHandler) -> Result<(), String>;
    /// Publish a final snapshot on success or failure.
    fn finish(&mut self, snapshot: Snapshot) -> Result<(), String>;
}

/// Published schema, including requests, replies and telemetry.
pub fn schema_json() -> String {
    let mut schema = schemars::schema_for!(Envelope);
    schema.insert("unevaluatedProperties".into(), false.into());
    serde_json::to_string_pretty(&schema).expect("control schema serializes") + "\n"
}

#[test]
fn published_schema_is_current() {
    assert_eq!(
        schema_json(),
        include_str!("../../../docs/control.schema.json"),
        "run cargo xtask schema"
    );
}
