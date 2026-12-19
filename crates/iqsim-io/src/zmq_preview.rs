//! Best-effort raw ZMQ PUB preview (contracts §7, `docs/transport.md`).
//!
//! One PUB socket per channel. Each message is one block of raw interleaved
//! little-endian samples (`sc16`: i16 I, i16 Q; `fc32`: f32 I, f32 Q), with no header,
//! which is what GNU Radio's *ZMQ SUB Source* expects (item size 4 for `sc16` as two
//! shorts or as `interleaved short`, 8 for `gr_complex`; "pass tags" off).
//!
//! Delivery is best effort. A send never blocks: when the socket's high-water mark is
//! reached ZMQ drops the message, and [`PreviewPublisher::publish`] counts the drop. A
//! subscriber that joins late gets blocks from then on. PUB also drops silently, per
//! subscriber, when one subscriber's own queue fills while others keep up, and that
//! drop is not observable here: the counters cover only what this side can see.

/// Failure to open a preview socket.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PreviewError(pub String);

impl std::fmt::Display for PreviewError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "preview: {}", self.0)
    }
}

impl std::error::Error for PreviewError {}

impl From<zmq::Error> for PreviewError {
    fn from(e: zmq::Error) -> Self {
        Self(e.to_string())
    }
}

/// One preview channel's PUB socket.
pub struct PreviewPublisher {
    _ctx: zmq::Context,
    socket: zmq::Socket,
    sent: u64,
    dropped: u64,
}

impl std::fmt::Debug for PreviewPublisher {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreviewPublisher")
            .field("sent", &self.sent)
            .field("dropped", &self.dropped)
            .finish_non_exhaustive()
    }
}

impl PreviewPublisher {
    /// Binds a PUB socket at `endpoint` with a high-water mark of `queue_blocks`
    /// messages and no linger.
    pub fn bind(endpoint: &str, queue_blocks: u32) -> Result<Self, PreviewError> {
        let ctx = zmq::Context::new();
        let socket = ctx.socket(zmq::PUB)?;
        socket.set_linger(0)?;
        socket.set_sndhwm(i32::try_from(queue_blocks.max(1)).unwrap_or(i32::MAX))?;
        socket.bind(endpoint)?;
        Ok(Self {
            _ctx: ctx,
            socket,
            sent: 0,
            dropped: 0,
        })
    }

    /// The bound endpoint (resolves a wildcard port).
    pub fn endpoint(&self) -> Result<String, PreviewError> {
        self.socket
            .get_last_endpoint()?
            .map_err(|_| PreviewError("endpoint is not UTF-8".into()))
    }

    /// Publishes one block without blocking. Returns whether ZMQ accepted it.
    pub fn publish(&mut self, payload: &[u8]) -> bool {
        match self.socket.send(payload, zmq::DONTWAIT) {
            Ok(()) => {
                self.sent += 1;
                true
            }
            Err(_) => {
                self.dropped += 1;
                false
            }
        }
    }

    /// Blocks accepted by ZMQ.
    pub fn sent(&self) -> u64 {
        self.sent
    }

    /// Blocks ZMQ refused (high-water mark reached). Per-subscriber drops are not
    /// counted (module docs).
    pub fn dropped(&self) -> u64 {
        self.dropped
    }
}

/// A reference preview subscriber (SUB, all messages), as GNU Radio's ZMQ SUB Source
/// would connect.
pub struct PreviewSubscriber {
    _ctx: zmq::Context,
    socket: zmq::Socket,
}

impl std::fmt::Debug for PreviewSubscriber {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreviewSubscriber").finish_non_exhaustive()
    }
}

impl PreviewSubscriber {
    /// Connects to a preview endpoint and subscribes to everything. `queue` is the
    /// receive high-water mark in messages (0: unlimited).
    pub fn connect(endpoint: &str, queue: i32) -> Result<Self, PreviewError> {
        let ctx = zmq::Context::new();
        let socket = ctx.socket(zmq::SUB)?;
        socket.set_linger(0)?;
        socket.set_rcvhwm(queue)?;
        socket.set_subscribe(b"")?;
        socket.connect(endpoint)?;
        Ok(Self { _ctx: ctx, socket })
    }

    /// The next message, or `None` after `timeout` without one.
    pub fn recv(&self, timeout: std::time::Duration) -> Result<Option<Vec<u8>>, PreviewError> {
        let ms = i64::try_from(timeout.as_millis()).unwrap_or(i64::MAX);
        if self.socket.poll(zmq::POLLIN, ms)? == 0 {
            return Ok(None);
        }
        Ok(Some(self.socket.recv_bytes(0)?))
    }
}
