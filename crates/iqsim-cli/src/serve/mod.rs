//! Offline, loopback-only editor. Static assets and operator routes only.

mod draft;
mod positions;
mod relief;
mod settings;

use settings::{Config, Settings};

use axum::{
    Json, Router,
    body::Bytes,
    extract::{DefaultBodyLimit, Path, Request, State, WebSocketUpgrade},
    http::{HeaderValue, Method, StatusCode, header},
    middleware::{self, Next},
    response::{Html, IntoResponse, Response},
    routing::{get, post},
};
use iqsim_control::web::{self, WebControl};
use iqsim_runtime::RunOptions;
use serde::Serialize;
use serde_json::{Value, json};
use std::ffi::OsString;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::{Arc, Mutex, atomic::AtomicU64};
use tokio::sync::Semaphore;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error + Send + Sync>>;
type Http<T> = std::result::Result<T, (StatusCode, String)>;
type Shared = Arc<App>;

// Each run shares configured device handles and gets fresh planning and receiver state.
#[derive(Serialize)]
struct Renderer {
    id: String,
    label: String,
    #[serde(skip)]
    options: RunOptions,
}

fn renderers(choice: &str, options: RunOptions) -> Vec<Renderer> {
    let mut choices = Vec::new();
    let mut label = "CPU".to_owned();
    if let Some(backend) = &options.backend {
        if let Some(reason) = &backend.fallback {
            label = format!("CPU fallback · {reason}");
        } else {
            let mut names = Vec::new();
            for device in &backend.devices {
                let d = device.desc();
                names.push(d.id.as_str());
                if choice == "auto" {
                    let mut single = backend.clone();
                    single.devices = vec![device.clone()];
                    single.device = Some(d.name.clone());
                    choices.push(Renderer {
                        id: d.id.clone(),
                        label: format!("{} · {}", d.id, d.name),
                        options: RunOptions {
                            threads: options.threads,
                            backend: Some(single),
                        },
                    });
                }
            }
            label = names.join(", ");
        }
    }
    if choice == "auto" {
        choices.push(Renderer {
            id: "cpu".into(),
            label: "CPU".into(),
            options: RunOptions::with_threads(options.threads),
        });
        label = format!("Auto · {label}");
    }
    choices.insert(
        0,
        Renderer {
            id: choice.to_owned(),
            label,
            options,
        },
    );
    choices
}

impl Renderer {
    /// The devices the real-time estimate is for.
    fn devices(&self) -> Vec<String> {
        self.options.backend.as_ref().map_or_else(
            || vec!["cpu".to_owned()],
            |b| b.devices.iter().map(|d| d.desc().id.clone()).collect(),
        )
    }
}

const JOBS: u32 = 4;

struct App {
    config: Mutex<Arc<Config>>,
    // Unique run URLs even when switching output directories.
    next: AtomicU64,
    current: Mutex<Option<Run>>,
    jobs: Arc<Semaphore>,
}

struct Run {
    id: String,
    control: WebControl,
    renderer: String,
    live: Vec<Value>,
    result: Option<std::result::Result<(PathBuf, iqsim_contracts::BackendRecord), String>>,
}

impl Run {
    fn status(&self) -> Value {
        let mut status = json!({"id":self.id,"done":self.result.is_some(),"renderer":self.renderer,"live":self.live,"platforms":self.control.platforms()});
        match &self.result {
            Some(Ok((path, backend))) => {
                status["manifest"] = json!(path);
                status["backend"] = json!(backend);
            }
            Some(Err(e)) => status["error"] = json!(e),
            None => {}
        }
        status
    }
}

impl App {
    fn config(&self) -> Arc<Config> {
        self.config.lock().unwrap().clone()
    }

    fn control(&self, id: &str) -> Http<WebControl> {
        self.current
            .lock()
            .unwrap()
            .as_ref()
            .filter(|r| r.id == id)
            .map(|r| r.control.clone())
            .ok_or((StatusCode::NOT_FOUND, "unknown run".into()))
    }

    fn start(self: &Arc<Self>, saved: &draft::Saved, renderer: &Renderer) -> Result<()> {
        let mut current = self.current.lock().unwrap();
        if current.as_ref().is_some_and(|r| r.result.is_none()) {
            return Err("a run is already active".into());
        }
        let (control, mut service) = web::channel();
        let file = saved.file.clone();
        let realtime = saved.realtime;
        let options = renderer.options.clone();
        let app = self.clone();
        std::thread::Builder::new()
            .name("editor-run".into())
            .spawn(move || {
                let out = file.parent().unwrap().join("output");
                let result =
                    iqsim_runtime::run_controlled(&file, &out, options, realtime, &mut service)
                        .map(|manifest| (out.join("run/manifest.json"), manifest.backend))
                        .map_err(|e| e.to_string());
                app.current.lock().unwrap().as_mut().unwrap().result = Some(result);
            })?;
        if let Some(positions) = &self.config().positions {
            positions.clear();
        }
        *current = Some(Run {
            id: saved.id.clone(),
            renderer: renderer.id.clone(),
            live: saved.live.clone(),
            control,
            result: None,
        });
        Ok(())
    }
}

async fn work<T: Send + 'static>(
    app: Shared,
    permits: u32,
    f: impl FnOnce(&Shared) -> Result<T> + Send + 'static,
) -> Http<T> {
    let permit = app
        .jobs
        .clone()
        .try_acquire_many_owned(permits)
        .map_err(|_| (StatusCode::TOO_MANY_REQUESTS, "editor busy".into()))?;
    tokio::task::spawn_blocking(move || {
        let _permit = permit;
        f(&app)
    })
    .await
    .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, e.to_string()))?
    .map_err(|e| (StatusCode::BAD_REQUEST, e.to_string()))
}

async fn edit(
    State(app): State<Shared>,
    Path(action): Path<String>,
    Json(mut draft): Json<Value>,
) -> Http<Json<Value>> {
    if !matches!(action.as_str(), "save" | "dry-run" | "prepare") {
        return Err((StatusCode::NOT_FOUND, "unknown editor action".into()));
    }
    work(app, 1, move |app| {
        let config = app.config();
        if let Some(revision) = draft
            .as_object_mut()
            .and_then(|d| d.remove("settings_revision"))
        {
            config.check_revision(serde_json::from_value(revision)?)?;
        }
        // A per-run choice is transport metadata, never scenario TOML.
        let renderer = if action != "save"
            && let Some(id) = draft.get("backend")
        {
            let id = id.as_str().ok_or("backend must be a string")?;
            let selected = config
                .renderers
                .iter()
                .find(|r| r.id == id)
                .ok_or_else(|| format!("backend {id:?} is not available on this server"))?;
            draft.as_object_mut().unwrap().remove("backend");
            selected
        } else {
            &config.renderers[0]
        };
        let mut saved = config.save(draft, &app.next)?;
        match action.as_str() {
            "dry-run" => {
                let options = iqsim_runtime::DryRunOptions {
                    profile: config.profile.clone(),
                    threads: Some(renderer.options.threads),
                    devices: Some(renderer.devices()),
                    ..Default::default()
                };
                let report = iqsim_runtime::dry_run(&saved.file, options)?;
                saved.data["report"] = json!(report.text());
                saved.data["failed"] = json!(report.has_errors());
            }
            "prepare" => {
                if saved.realtime {
                    // Advice only (contracts §34). A run that cannot be prepared reports
                    // its own error.
                    let limit = std::time::Duration::from_secs(1);
                    saved.data["estimate"] =
                        iqsim_runtime::prepare_run(&saved.file, renderer.options.clone(), true)
                            .and_then(|run| run.estimate(config.profile.as_ref(), limit))
                            .map_or(Value::Null, |e| {
                                json!(format!("Real time, {}:\n{}", e.basis(), e.text()))
                            });
                }
                app.start(&saved, renderer)?;
                saved.data["renderer"] = json!(renderer.id);
                saved.data["live"] = json!(saved.live);
            }
            _ => {}
        }
        Ok(Json(saved.data))
    })
    .await
}

async fn control(
    State(app): State<Shared>,
    Path(id): Path<String>,
    data: Bytes,
) -> Http<impl IntoResponse> {
    Ok(Json(app.control(&id)?.request(&data).await))
}

async fn socket(
    State(app): State<Shared>,
    Path(id): Path<String>,
    ws: WebSocketUpgrade,
) -> Http<Response> {
    let client = app.control(&id)?;
    Ok(ws
        .max_message_size(web::MAX_REQUEST)
        .max_frame_size(web::MAX_REQUEST)
        .on_upgrade(move |stream| client.socket(stream)))
}

async fn shade(State(app): State<Shared>, Json(view): Json<relief::View>) -> Http<Vec<u8>> {
    work(app, 1, move |app| {
        app.config()
            .terrain
            .as_ref()
            .ok_or("no terrain loaded")?
            .shade(view)
    })
    .await
}

async fn status(State(app): State<Shared>) -> Json<Value> {
    Json(
        app.current
            .lock()
            .unwrap()
            .as_ref()
            .map_or(Value::Null, Run::status),
    )
}

async fn config(State(app): State<Shared>) -> Json<Value> {
    Json(app.config().describe())
}

async fn configure(State(app): State<Shared>, Json(settings): Json<Settings>) -> Http<Json<Value>> {
    // Take all work slots so no save or preparation can cross a settings change.
    // Status and position reads remain available while opening files and devices.
    work(app, JOBS, move |app| {
        if app
            .current
            .lock()
            .unwrap()
            .as_ref()
            .is_some_and(|r| r.result.is_none())
        {
            return Err("Finish the active run before changing editor settings.".into());
        }
        let next = app.config().replace(settings)?;
        let response = next.describe();
        *app.config.lock().unwrap() = Arc::new(next);
        Ok(Json(response))
    })
    .await
}

async fn fixes(State(app): State<Shared>, Path(after): Path<usize>) -> Http<Json<Value>> {
    let config = app.config();
    let positions = config.positions.as_ref();
    Ok(Json(
        positions
            .ok_or((StatusCode::NOT_FOUND, "no --positions listener".into()))?
            .since(after),
    ))
}

// Do not accept commands from a foreign website or a rebound hostname.
async fn local(State(host): State<String>, req: Request, next: Next) -> Response {
    let h = req.headers();
    let origin = h.get(header::ORIGIN);
    if h.get(header::HOST).is_none_or(|v| v != &host)
        || origin.is_some_and(|v| v != format!("http://{host}").as_str())
        || (h.contains_key(header::UPGRADE) && origin.is_none())
        || (req.method() == Method::POST
            && h.get(header::CONTENT_TYPE)
                .is_none_or(|v| v != "application/json"))
    {
        return StatusCode::FORBIDDEN.into_response();
    }
    let mut res = next.run(req).await;
    let h = res.headers_mut();
    h.insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    h.insert(header::CONTENT_SECURITY_POLICY,HeaderValue::from_str(&format!(
        "default-src 'self'; connect-src 'self' ws://{host}; frame-ancestors 'none'; object-src 'none'; base-uri 'none'")).unwrap());
    res
}

async fn listen(port: &str, settings: Settings, options: RunOptions) -> Result<()> {
    let port = port.parse::<u16>()?;
    let app = Arc::new(App {
        config: Mutex::new(Arc::new(settings.open(options, None)?)),
        next: AtomicU64::new(1),
        current: Mutex::new(None),
        jobs: Arc::new(Semaphore::new(JOBS as usize)),
    });
    let listener = tokio::net::TcpListener::bind(("127.0.0.1", port)).await?;
    let addr = listener.local_addr()?;
    let router = Router::new()
        .route("/", get(async || Html(include_str!("index.html"))))
        .route("/wiki", get(async || Html(include_str!("wiki.html"))))
        .route(
            "/wiki.css",
            get(async || {
                (
                    [(header::CONTENT_TYPE, "text/css")],
                    include_str!("wiki.css"),
                )
            }),
        )
        .route(
            "/editor.css",
            get(async || {
                (
                    [(header::CONTENT_TYPE, "text/css")],
                    include_str!("editor.css"),
                )
            }),
        )
        .route(
            "/editor.js",
            get(async || {
                (
                    [(header::CONTENT_TYPE, "text/javascript")],
                    include_str!("editor.js"),
                )
            }),
        )
        .route(
            "/mounts.mjs",
            get(async || {
                (
                    [(header::CONTENT_TYPE, "text/javascript")],
                    include_str!("mounts.mjs"),
                )
            }),
        )
        .route(
            "/tracks.mjs",
            get(async || {
                (
                    [(header::CONTENT_TYPE, "text/javascript")],
                    include_str!("tracks.mjs"),
                )
            }),
        )
        .route(
            "/scenario.schema.json",
            get(async || {
                (
                    [(header::CONTENT_TYPE, "application/json")],
                    include_str!("../../../../schema/scenario.schema.json"),
                )
            }),
        )
        .route("/api/config", get(config).post(configure))
        .route("/api/relief", post(shade))
        .route("/api/edit/{action}", post(edit))
        .route("/api/run", get(status))
        .route("/api/positions/{after}", get(fixes))
        .route(
            "/api/runs/{id}/control",
            post(control).layer(DefaultBodyLimit::max(web::MAX_REQUEST)),
        )
        .route("/api/runs/{id}/ws", get(socket))
        .layer(DefaultBodyLimit::max(1024 * 1024))
        .layer(middleware::from_fn_with_state(addr.to_string(), local))
        .with_state(app);
    println!("http://{addr}/");
    axum::serve(listener, router).await?;
    Ok(())
}

pub(super) fn serve(args: &[OsString]) -> ExitCode {
    let mut remaining = args.to_vec();
    let threads = match crate::take_threads(&mut remaining) {
        Ok(options) => options.threads,
        Err(e) => return crate::usage_error(&format!("serve: {e}")),
    };
    let parsed = match crate::Args::parse(&remaining, &[]).and_then(|a| {
        a.check(
            &[
                "port",
                "backend",
                "partition",
                "finalize",
                "library",
                "out",
                "terrain",
                "profile",
                "navigation",
                "live-iq",
                "positions",
            ],
            0,
        )?;
        for name in ["backend", "partition", "finalize"] {
            if a.options.iter().filter(|(k, _)| k == name).count() > 1 {
                return Err(format!("--{name} given twice"));
            }
        }
        Ok(a)
    }) {
        Ok(a) => a,
        Err(e) => return crate::usage_error(&e),
    };
    let settings = Settings::from_args(&parsed, threads);
    let options = match settings.options(None) {
        Ok(o) => o,
        Err(crate::backend::Refusal::Usage(e)) => {
            return crate::usage_error(&format!("serve: {e}"));
        }
        Err(crate::backend::Refusal::Unavailable(e)) => {
            eprintln!("sim serve: error: {e}");
            return ExitCode::FAILURE;
        }
    };
    let result = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .map_err(Into::into)
        .and_then(|rt| {
            rt.block_on(listen(
                parsed.value("port").unwrap_or("8080"),
                settings,
                options,
            ))
        });
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("sim serve: {e}");
            ExitCode::FAILURE
        }
    }
}
