//! Per-run HTTP and WebSocket bridge to the same actor as the native adapter.
//! Network tasks never hold the scheduler lock. Only the latest broadcast is kept.

use super::{MAX_BATCH, decode, identity};
use axum::extract::ws::{Message as Frame, WebSocket};
use iqsim_contracts::control::{
    Ack, CommandHandler, ControlService, Envelope, Message, PlatformPosition, Snapshot, VERSION,
};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};
use tokio::sync::{oneshot, watch};
use tokio::time::timeout;

/// Same frame bound as native commands.
pub const MAX_REQUEST: usize = 65536;
type Request = (Envelope, oneshot::Sender<Message>);
type Outcomes = Arc<Mutex<BTreeMap<(String, String), Ack>>>;
type Platforms = Arc<Mutex<BTreeMap<String, PlatformPosition>>>;

/// How often the platforms' positions are refreshed.
const PLATFORM_PERIOD: Duration = Duration::from_millis(200);

/// Cloneable browser endpoint for exactly one run.
#[derive(Clone)]
pub struct WebControl {
    queue: mpsc::SyncSender<Request>,
    latest: watch::Receiver<Option<Snapshot>>,
    outcomes: Outcomes,
    platforms: Platforms,
}

/// Scheduler side of the bridge.
pub struct WebService {
    requests: Option<mpsc::Receiver<Request>>,
    publish: watch::Sender<Option<Snapshot>>,
    outcomes: Outcomes,
    next: Instant,
    platforms: Platforms,
    next_platforms: Instant,
}

/// Create a bounded request queue and a coalescing telemetry feed.
pub fn channel() -> (WebControl, WebService) {
    let (queue, requests) = mpsc::sync_channel(64);
    let (publish, latest) = watch::channel(None);
    let outcomes = Outcomes::default();
    let platforms = Platforms::default();
    (
        WebControl {
            queue,
            latest,
            outcomes: outcomes.clone(),
            platforms: platforms.clone(),
        },
        WebService {
            requests: Some(requests),
            publish,
            outcomes,
            next: Instant::now(),
            platforms,
            next_platforms: Instant::now(),
        },
    )
}

impl ControlService for WebService {
    fn poll(&mut self, handler: &dyn CommandHandler) -> Result<(), String> {
        if Instant::now() >= self.next {
            self.publish.send_replace(Some(handler.snapshot(true)));
            self.next = Instant::now() + Duration::from_millis(25);
        }
        if Instant::now() >= self.next_platforms {
            let platforms = handler.platforms();
            *self.platforms.lock().unwrap() = platforms;
            self.next_platforms = Instant::now() + PLATFORM_PERIOD;
        }
        let requests = self.requests.as_ref().ok_or("run closed")?;
        let first = match requests.recv_timeout(Duration::from_millis(5)) {
            Ok(r) => r,
            Err(mpsc::RecvTimeoutError::Timeout) => return Ok(()),
            Err(_) => return Err("editor closed".into()),
        };
        let mut batch = Vec::new();
        let mut replies = Vec::new();
        for (env, tx) in std::iter::once(first)
            .chain(requests.try_iter())
            .take(MAX_BATCH)
        {
            replies.push(((env.client_session_id.clone(), env.id.clone()), Some(tx)));
            batch.push(env);
        }
        handler.handle_batch(batch, &mut |i, body| {
            let (key, tx) = &mut replies[i];
            // Retain durable results for status recovery after the actor exits.
            if let Message::Ack(ack) = &body {
                self.outcomes
                    .lock()
                    .unwrap()
                    .insert(key.clone(), ack.clone());
            }
            tx.take().unwrap().send(body).is_ok()
        });
        Ok(())
    }

    fn finish(&mut self, snapshot: Snapshot) -> Result<(), String> {
        self.publish.send_replace(Some(snapshot));
        // Close admission before the potentially slow export and manifest writes.
        self.requests.take();
        Ok(())
    }
}

impl WebControl {
    /// Where the run's platforms last were (operator truth, outside the v1 messages).
    pub fn platforms(&self) -> BTreeMap<String, PlatformPosition> {
        self.platforms.lock().unwrap().clone()
    }

    /// Decode and dispatch one complete JSON request (either transport).
    pub async fn request(&self, bytes: &[u8]) -> Envelope {
        let parsed = if bytes.len() > MAX_REQUEST {
            Err("request exceeds 65536 bytes".into())
        } else {
            decode(bytes)
        };
        let mut env = match parsed {
            Ok(env) => env,
            Err(message) => {
                let (client_session_id, id) = identity(bytes.get(..MAX_REQUEST).unwrap_or(bytes));
                return Envelope {
                    schema_version: VERSION,
                    client_session_id,
                    id,
                    body: Message::Error { message },
                };
            }
        };
        let (tx, rx) = oneshot::channel();
        env.body = match self.queue.try_send((env.clone(), tx)) {
            Ok(()) => match timeout(Duration::from_secs(30), rx).await {
                Ok(Ok(body)) => body,
                Ok(Err(_)) => self.closed(&env),
                Err(_) => Message::Error {
                    message: "command timeout, recover by status with command_id".into(),
                },
            },
            Err(mpsc::TrySendError::Full(_)) => Message::Error {
                message: "command queue full".into(),
            },
            Err(_) => self.closed(&env),
        };
        env
    }

    fn closed(&self, env: &Envelope) -> Message {
        if let Message::Status { command_id } = &env.body
            && let Some(mut snap) = self.latest.borrow().clone()
            && matches!(snap.state.as_str(), "finished" | "incomplete")
        {
            snap.command = command_id.as_ref().and_then(|id| {
                self.outcomes
                    .lock()
                    .unwrap()
                    .get(&(env.client_session_id.clone(), id.clone()))
                    .cloned()
            });
            return Message::Snapshot(snap);
        }
        Message::Error {
            message: "run is closed".into(),
        }
    }

    /// Serve v1 text envelopes and best-effort operator telemetry. A stalled
    /// connection loses updates without blocking admission or other subscribers.
    pub async fn socket(mut self, mut socket: WebSocket) {
        self.latest.mark_changed();
        loop {
            let env = tokio::select! {
                input = socket.recv() => match input {
                    Some(Ok(Frame::Text(data))) => self.request(data.as_bytes()).await,
                    Some(Ok(Frame::Ping(_) | Frame::Pong(_))) => continue,
                    _ => break,
                },
                result = self.latest.changed() => {
                    if result.is_err() {break}
                    let Some(snapshot) = self.latest.borrow_and_update().clone() else {continue};
                    Envelope {schema_version: VERSION,client_session_id:"sim".into(),id:snapshot.sequence.to_string(),body:Message::Telemetry(snapshot)}
                }
            };
            let frame = Frame::Text(serde_json::to_string(&env).expect("typed envelope").into());
            if !matches!(
                timeout(Duration::from_secs(2), socket.send(frame)).await,
                Ok(Ok(()))
            ) {
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[tokio::test]
    async fn rejects_invalid_and_excess_requests_without_waiting_for_the_actor() {
        let (control, mut service) = channel();
        let mut request = json!({"schema_version":2,"client_session_id":"console","id":"retry",
            "msg_type":"status","payload":{}});
        let response = control.request(request.to_string().as_bytes()).await;
        assert_eq!(response.id, "retry");
        assert!(matches!(response.body, Message::Error { .. }));
        request["schema_version"] = json!(1);
        let frame = request.to_string();
        let env = decode(frame.as_bytes()).unwrap();
        for _ in 0..64 {
            control
                .queue
                .try_send((env.clone(), oneshot::channel().0))
                .unwrap();
        }
        assert!(
            matches!(control.request(frame.as_bytes()).await.body,Message::Error{message} if message.contains("full"))
        );
        let status = Snapshot {
            state: "finished".into(),
            sequence: 8,
            ..Default::default()
        };
        service.finish(status.clone()).unwrap();
        assert_eq!(
            control.request(frame.as_bytes()).await.body,
            Message::Snapshot(status)
        );
    }
}
