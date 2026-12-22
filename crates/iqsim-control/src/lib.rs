//! Transport adapters for the shared control interface.
//! Per the plan section "Interfaces" (Control plane), this crate adapts commands,
//! acknowledgements, and status to transports and dispatches to a contracts handler trait.
//! It defines no simulation logic and has no dependency on runtime.
//!
//! Dependencies: iqsim-core, iqsim-contracts.

#![forbid(unsafe_code)]

pub mod web;

use iqsim_contracts::control::{
    CommandHandler, ControlService, Envelope, Message, Snapshot, VERSION,
};
use std::time::Instant;

/// Decode a single request independently of the transport.
pub fn decode(bytes: &[u8]) -> Result<Envelope, String> {
    let env: Envelope =
        serde_json::from_slice(bytes).map_err(|e| format!("invalid request: {e}"))?;
    let wire: serde_json::Value = serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
    if wire.as_object().is_none_or(|m| m.len() != 5) {
        return Err("expected exactly the five envelope fields".into());
    }
    if env.schema_version != VERSION {
        return Err("expected schema_version 1".into());
    }
    for s in [&env.client_session_id, &env.id] {
        if !(1..=128).contains(&s.chars().count()) {
            return Err("client_session_id and id must contain 1 to 128 characters".into());
        }
    }
    if !matches!(env.body, Message::Status { .. } | Message::Command(_)) {
        return Err("expected a command or status request".into());
    }
    Ok(env)
}

/// One ROUTER and an optional, independent operator PUB socket.
pub struct Server {
    router: zmq::Socket,
    publisher: Option<zmq::Socket>,
    next: Instant,
}

fn error(e: zmq::Error) -> String {
    format!("control socket: {e}")
}

impl Server {
    /// Bind operator endpoints before waiting for Start.
    pub fn bind(endpoint: &str, telemetry: Option<&str>) -> Result<Self, String> {
        let context = zmq::Context::new();
        let router = context.socket(zmq::ROUTER).map_err(error)?;
        router.set_router_mandatory(true).map_err(error)?;
        router.set_linger(100).map_err(error)?;
        router.set_sndhwm(64).map_err(error)?;
        router.set_rcvhwm(64).map_err(error)?;
        router.set_maxmsgsize(65536).map_err(error)?;
        router.set_sndtimeo(10).map_err(error)?;
        router.bind(endpoint).map_err(error)?;
        let publisher = if let Some(address) = telemetry {
            let s = context.socket(zmq::PUB).map_err(error)?;
            s.set_sndhwm(4).map_err(error)?;
            s.set_linger(0).map_err(error)?;
            s.bind(address).map_err(error)?;
            Some(s)
        } else {
            None
        };
        Ok(Self {
            router,
            publisher,
            next: Instant::now(),
        })
    }

    fn publish(&self, snapshot: Snapshot) {
        if let Some(s) = &self.publisher {
            let env = Envelope {
                schema_version: VERSION,
                client_session_id: "sim".into(),
                id: snapshot.sequence.to_string(),
                body: Message::Telemetry(snapshot),
            };
            let _ = s.send(
                serde_json::to_vec(&env).expect("typed telemetry"),
                zmq::DONTWAIT,
            );
        }
    }
}

/// Requests already queued at the ROUTER that one poll hands to the runtime
/// together, so they can share one durable journal sync.
pub const MAX_BATCH: usize = 16;

// The client identity a reply needs, recovered from a malformed request when possible.
fn identity(data: &[u8]) -> (String, String) {
    let v = serde_json::from_slice::<serde_json::Value>(data).unwrap_or_default();
    let field = |name: &str| {
        v[name]
            .as_str()
            .filter(|s| !s.is_empty() && s.chars().count() <= 128)
            .unwrap_or("unknown")
            .to_owned()
    };
    (field("client_session_id"), field("id"))
}

/// One routed request: peer identity, decoded envelope and the raw frame.
type Received = (Vec<u8>, Result<Envelope, String>, Vec<u8>);

impl Server {
    // One routed request: peer identity, then exactly one JSON frame.
    fn receive(&self, flags: i32) -> Result<Option<Received>, String> {
        let peer = match self.router.recv_bytes(flags) {
            Ok(peer) => peer,
            Err(zmq::Error::EAGAIN) => return Ok(None),
            Err(e) => return Err(error(e)),
        };
        let data = self.router.recv_bytes(0).map_err(error)?;
        let mut request = decode(&data);
        while self.router.get_rcvmore().map_err(error)? {
            self.router.recv_msg(0).map_err(error)?;
            request = Err("expected one JSON frame".into());
        }
        Ok(Some((peer, request, data)))
    }

    fn send(&self, peer: &[u8], session: &str, id: &str, body: Message) -> bool {
        let env = Envelope {
            schema_version: VERSION,
            client_session_id: session.to_owned(),
            id: id.to_owned(),
            body,
        };
        let bytes = serde_json::to_vec(&env).expect("typed control reply");
        match self.router.send_multipart([peer, &bytes], 0) {
            Ok(()) => true,
            Err(e) => {
                eprintln!("control reply {session:?}/{id:?} failed: {e}");
                false
            }
        }
    }
}

impl ControlService for Server {
    fn poll(&mut self, handler: &dyn CommandHandler) -> Result<(), String> {
        if self.publisher.is_some() && Instant::now() >= self.next {
            self.publish(handler.snapshot(true));
            self.next = Instant::now() + std::time::Duration::from_millis(25);
        }
        if self.router.poll(zmq::POLLIN, 5).map_err(error)? == 0 {
            return Ok(());
        }
        // Drain what is already queued, without waiting for more.
        let mut peers = Vec::new();
        let mut requests = Vec::new();
        let mut flags = 0;
        while requests.len() < MAX_BATCH {
            let Some((peer, request, data)) = self.receive(flags)? else {
                break;
            };
            flags = zmq::DONTWAIT;
            match request {
                Ok(env) => {
                    peers.push((peer, env.client_session_id.clone(), env.id.clone()));
                    requests.push(env);
                }
                Err(message) => {
                    let (session, id) = identity(&data);
                    self.send(&peer, &session, &id, Message::Error { message });
                }
            }
        }
        if !requests.is_empty() {
            handler.handle_batch(requests, &mut |i, body| {
                let (peer, session, id) = &peers[i];
                self.send(peer, session, id, body)
            });
        }
        Ok(())
    }
    fn finish(&mut self, snapshot: Snapshot) -> Result<(), String> {
        self.publish(snapshot);
        Ok(())
    }
}

#[test]
fn strict_request() {
    let good = r#"{"schema_version":1,"client_session_id":"s","id":"1","msg_type":"command","payload":{"requested_ps":0,"action":{"kind":"start"}}}"#;
    assert!(decode(good.as_bytes()).is_ok());
    for s in [
        good.replace("start", "oops"),
        good.replace("1,", "2,"),
        good.replace("\"id\"", "\"x\":0,\"id\""),
        good.replace("\"kind\"", "\"x\":0,\"kind\""),
    ] {
        assert!(decode(s.as_bytes()).is_err(), "{s}");
    }
}
