# Prompt 31b — Configure the running editor (2026-12-31)

The user requested setup inside the web editor, particularly for GPS, while retaining CLI arguments. They approved changing [§31](../contracts.md#31-offline-editor-and-browser-control-prompt-28) to let the local operator change settings.

## Changes

- `sim serve` opens the editor with **GPS** visible. If the server has no navigation file, **GPS** opens the settings dialog with the example RINEX path when available. **Use GNSS-SDR ports** fills both loopback addresses. **Apply & load GPS** loads the starter. The operator can supply another RINEX file or leave either connection blank. [Walkthrough](../quickstart.md#live-positions-on-the-map).
- **Editor settings** also configures an existing draft. Selecting a different navigation file for a GPS draft updates its epoch, offset and matching atmosphere preset. Clearing navigation removes satellites and atmosphere. The other controls cover terrain, ordered extra library paths, output directory, profile, renderer list, worker threads, partition and finalizer. The page refreshes the catalog, controls, terrain shading and position polling without reloading. Cancel discards pending changes.
- `iqsim-cli/src/serve/settings.rs` builds the same configuration from launch arguments and the [settings API](../transport.md#browser-control). `GET /api/config` returns the existing fields plus settings and example path. `POST /api/config` accepts the edited settings. It takes all four editor work slots during validation and replacement so a preparation cannot overlap. Busy, active-run and stale-revision errors leave the current settings in place. The browser also supplies the revision on save, dry run and preparation. Existing clients can omit it.
- The renderer selector uses the CLI device opener and reuses the current handles when the selector is unchanged. A new output root shares the server's monotonic revision counter. Position polling discards late responses from a previous listener. The UDP receive task ends when its listener is dropped. Reapplying its bound address reuses the listener and tracks.

## Scope and limitations

- Only the web server port remains startup-only because it determines the browser origin. CLI arguments initialize shared in-memory settings. Restarting restores the launch defaults. Other tabs must reload after a change. Browser draft storage is unchanged.
- Use a trusted host. The existing loopback, Host, Origin, JSON and draft field checks remain. The settings route lets local users choose paths accessible to the server and bind IQ or UDP on other interfaces. Explicit library roots are checked as directories. Navigation and profile inputs must be files. IQ endpoint syntax is checked at apply time. The actual ZMQ bind still happens at run time.
- No changes to simulation, command protocol, consumer metadata, numeric or schema versions. No dependencies, graph edges or golden changes. No new open question.

## Verification

- Unit checks cover defaults, repeated library options, invalid thread counts and policies, and malformed endpoints.
- All five CPU editor integration tests passed. A server started without GPS arguments gained the same starter and atmosphere presets as a CLI-configured server. Tests exercised a GPS survey, ZMQ subscription, UDP fixes and port release, failed replacement, unchanged listener history, active-run rejection, stale tabs, output changes, generated DTED, catalog changes, machine profile and manifest thread count.
- Headless Firefox opened the GPS dialog from a server without GPS or live arguments, used the example and loopback controls with a dynamically assigned UDP port, dry-ran 5 ms, rejected a missing navigation file, disabled both connections, selected CPU and recorded 20,000 samples with no underrun. Replay matched. The settings survived a page reload. This check did not run an external GNSS-SDR decode.
- All six CUDA editor tests passed on an RTX 3060 and GTX 1660 SUPER. The same server switched from two-way split with host finalization to whole channels with owner finalization, then CPU and Auto. Reference samples and replay matched.
- JavaScript syntax, the existing Node mount tests and `git diff --check` passed. The sandbox blocked the native compiler cache, so builds and socket tests ran outside it. Running CUDA tests during the first workspace CI replaced `target/debug/sim` during a CPU-only assertion. Run the two builds sequentially when sharing the target directory.
- Final `cargo xtask ci` passed in isolation with 1,094 passing tests and 9 ignored, including the default build check. Formatting, Clippy, rustdoc and dependency boundaries passed.

## Follow-up on run and map controls

The user asked for a visible stop action, a map reset and a way to zoom to a track.

- **Stop run** replaces **Start run** in the header while a run is active. It uses the existing v1 Stop request with requested time zero. The button disables while the request is pending and committed samples drain. The page reports **Stopped** for a recognized stop after output finalization. The next run uses the normal Start button.
- **Zoom to track** lists draft and simulated platforms separately from receiver reports. A live platform's latest position takes precedence over the draft point. `tracks.mjs` also handles clicking the closest live marker, framing an ellipse or showing about 1 km across the short axis without covariance. Zooming preserves follow mode. Panning, Fit all and Reset map release it.
- **Reset map** clears the paths and reports displayed in this tab, cancels placement and frames the authored scenario. It keeps the report cursor and the current draft. New points can appear immediately. Reloading can recover reports from the server. Fit all still includes the displayed paths.
- No change to the control protocol, server position retention, simulation, dependencies, goldens or versions. No new open questions.
- Node tests cover plain and ellipse zoom, marker hit testing, name collisions and falling back to draft positions. The editor integration test stopped a running Mode A/C scenario after delivery had begun and matched both manifest sample counts to the acknowledgement. Replay verified the shortened run.
- Firefox followed two successive UDP reports without covariance and selected a simulated aircraft of the same name separately. Reset restored the original map center, cleared the old fixes and displayed a new report. Stopping from the Report tab delivered 265 blocks (2,650,000 samples on each channel), with zero underruns and successful replay.
- A second Firefox test followed the moving GPS starter aircraft with satellites turned off, reset the map while IQ delivery continued, reloaded mid-run and clicked Stop twice. The journal contained exactly one Start and one Stop. Delivery finished at 5,372 blocks with no underrun. The toolbar also fit at 530 px width.
- Final `cargo xtask ci` passed with 1,095 tests passing and 9 ignored. The six JavaScript tests, syntax check and `git diff --check` passed.
