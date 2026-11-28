// SPDX-License-Identifier: Apache-2.0

//! The running app: AppManager's start_app, stop_current_app and status
//! (apps/manager.py), the runtime half of it. One app at a time, run from
//! the apps venv as `python -u -m <module>`, holding the app slot
//! (app_lock.rs). Installing, listing and updating apps stay the sidecar's,
//! which asks here for the running app and to stop it.
//!
//! The clients' JSON-RPC lands here too (Backend._jsonrpc_handler and the
//! relay): apps.start, stop, restart and status are answered here, the
//! other apps.* go to the sidecar, anything else to the app's own /rpc
//! (app_rpc.rs).

use std::cell::RefCell;
use std::collections::VecDeque;
use std::ffi::OsStr;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::time::Duration;

use gstreachymini::pose::{IDENTITY, INIT_ANTENNAS, SLEEP_HEAD_POSE, magic_distance};
use serde_json::{Value, json};
use soup::gio;
use soup::prelude::*;

use crate::api::app_lock::{self, Mode};
use crate::api::protocol::{GotoTask, Interpolation};
use crate::api::rest::{reply, route};
use crate::api::sdk::Reply;
use crate::control::motors::Motors;

/// stop_current_app's grace before the app's process group is killed.
const STOP_TIMEOUT: Duration = Duration::from_secs(20);
/// Lines of stderr kept for a crashed app's error.
const TAIL: usize = 10;
/// SLEEP_POSE_MAGIC_DISTANCE: closer, the app left the robot asleep.
const AT_SLEEP: f64 = 10.0;
/// The daemon's own, or what points at its venv: the app starts from the
/// apps venv's interpreter with a clean environment (manager.py's scrub, plus
/// this daemon's GStreamer and ORT shim settings).
const SCRUB: [&str; 16] = [
    "GST_PLUGIN_PATH_1_0",
    "GST_PLUGIN_SYSTEM_PATH_1_0",
    "GST_REGISTRY_1_0",
    "GST_PLUGIN_SCANNER_1_0",
    "GI_TYPELIB_PATH",
    "PYGI_DLL_DIRS",
    "XDG_DATA_DIRS",
    "XDG_CONFIG_DIRS",
    "PYTHONPATH",
    "GST_PYTHONPATH_1_0",
    "GST_REGISTRY",
    "GST_DEBUG",
    "GST_DEBUG_DUMP_DOT_DIR",
    "LD_LIBRARY_PATH",
    "REACHY_SIDECAR",
    "RUST_LOG",
];

#[derive(Clone, Copy, PartialEq, Debug)]
enum State {
    Starting,
    Running,
    Done,
    Stopping,
    Error,
}

impl State {
    fn as_str(self) -> &'static str {
        match self {
            State::Starting => "starting",
            State::Running => "running",
            State::Done => "done",
            State::Stopping => "stopping",
            State::Error => "error",
        }
    }
}

#[derive(Clone)]
struct App {
    name: String,
    state: State,
    error: Option<String>,
    process: gio::Subprocess,
    /// Its custom_app_url, where its /rpc is.
    url: Option<String>,
}

thread_local! {
    static CURRENT: RefCell<Option<App>> = const { RefCell::new(None) };
    static MOTORS: RefCell<Option<Rc<Motors>>> = const { RefCell::new(None) };
}

unsafe extern "C" {
    fn prctl(option: i32, ...) -> i32;
    fn setpgid(pid: i32, pgid: i32) -> i32;
    fn kill(pid: i32, sig: i32) -> i32;
}

const PR_SET_PDEATHSIG: i32 = 1;
const SIGINT: i32 = 2;
const SIGKILL: i32 = 9;
const SIGTERM: i32 = 15;

/// In a child between fork and exec (async-signal-safe): SIGTERM when the
/// daemon dies, however it dies, so nothing it spawned outlives it.
pub fn die_with_daemon() {
    // SAFETY: prctl with integer arguments, on the calling process.
    unsafe { prctl(PR_SET_PDEATHSIG, SIGTERM) };
}

/// Main loop, at startup.
pub fn init(motors: &Rc<Motors>) {
    MOTORS.set(Some(motors.clone()));
}

fn venv() -> PathBuf {
    std::env::var_os("REACHY_APPS_VENV")
        .map_or_else(|| PathBuf::from("/venvs/apps_venv"), PathBuf::from)
}

/// The venv's site-packages (lib/python3.x/site-packages).
fn site_packages(venv: &Path) -> Option<PathBuf> {
    std::fs::read_dir(venv.join("lib"))
        .ok()?
        .flatten()
        .map(|d| d.path().join("site-packages"))
        .find(|p| p.is_dir())
}

/// get_app_module: the module of `name`'s `reachy_mini_apps` entry point,
/// read from the installed distributions' entry_points.txt.
fn entry_module(site: &Path, name: &str) -> Option<String> {
    std::fs::read_dir(site).ok()?.flatten().find_map(|d| {
        let text = std::fs::read_to_string(d.path().join("entry_points.txt")).ok()?;
        module_in(&text, name)
    })
}

fn module_in(entry_points: &str, name: &str) -> Option<String> {
    let mut in_group = false;
    for line in entry_points.lines().map(str::trim) {
        if line.starts_with('[') {
            in_group = line == "[reachy_mini_apps]";
        } else if in_group
            && let Some((key, value)) = line.split_once('=')
            && key.trim() == name
        {
            let module = value.trim().split([':', ' ', '[']).next()?;
            return (!module.is_empty()).then(|| module.to_owned());
        }
    }
    None
}

/// _get_custom_app_url_from_file: `custom_app_url ... = "<url>"` in the
/// app's main.py.
// shortcut: copy installs only (site-packages/<app>/main.py); an editable
// install has none there, so its /rpc isn't reachable. Ask its interpreter
// (find_spec) when one shows up.
fn custom_url(site: &Path, name: &str) -> Option<String> {
    url_in(&std::fs::read_to_string(site.join(name).join("main.py")).ok()?)
}

fn url_in(source: &str) -> Option<String> {
    source.match_indices("custom_app_url").find_map(|(i, key)| {
        let rest = source[i + key.len()..].trim_start();
        if !rest.starts_with([':', '=']) {
            return None;
        }
        let value = rest[rest.find('=')? + 1..].trim_start();
        let quote = value.chars().next().filter(|c| matches!(c, '"' | '\''))?;
        let end = value[1..].find(quote)?;
        Some(value[1..=end].to_owned())
    })
}

/// is_app_running: what holds the slot, a crashed app included until stopped.
pub fn running() -> bool {
    CURRENT.with_borrow(|c| c.as_ref().is_some_and(|a| a.state != State::Done))
}

/// The running app's custom_app_url, for app_rpc.rs.
pub fn url() -> Option<String> {
    CURRENT.with_borrow(|c| c.as_ref().filter(|a| a.state != State::Done)?.url.clone())
}

/// AppStatus, as the REST routes answer it.
fn status(a: &App) -> Value {
    json!({
        "info": {"name": a.name, "source_kind": "installed", "description": "", "url": null, "extra": {}},
        "state": a.state.as_str(),
        "error": a.error,
    })
}

/// The relay's _status_dict, as JSON-RPC answers it.
fn rpc_status(a: &App) -> Value {
    json!({
        "state": a.state.as_str(),
        "error": a.error,
        "info": {"name": a.name, "description": "", "url": null},
    })
}

/// Why an app didn't start: the JSON-RPC reason clients branch on, and the
/// message. Only a taken slot is `already_running`, as the relay's.
type StartError = (&'static str, String);

/// start_app. Main loop.
fn start(name: &str, mode: Mode) -> Result<App, StartError> {
    let internal = |m: String| ("internal_error", m);
    if running() {
        return Err(("already_running", "An app is already running".into()));
    }
    let venv = venv();
    let site = site_packages(&venv)
        .ok_or_else(|| internal(format!("App '{name}' venv not found or invalid")))?;
    let module = entry_module(&site, name)
        .ok_or_else(|| internal(format!("No entry point found for app '{name}'")))?;
    app_lock::acquire(name, mode).map_err(|e| ("already_running", e.to_owned()))?;
    let launcher = gio::SubprocessLauncher::new(
        gio::SubprocessFlags::STDOUT_PIPE | gio::SubprocessFlags::STDERR_PIPE,
    );
    for key in SCRUB {
        launcher.unsetenv(key);
    }
    for (key, _) in std::env::vars_os() {
        if key.to_string_lossy().starts_with("ORT_SHIM_") {
            launcher.unsetenv(&key);
        }
    }
    // The app dies with the daemon, and its group can be killed whole.
    launcher.set_child_setup(|| {
        die_with_daemon();
        // SAFETY: async-signal-safe, on the calling process.
        unsafe { setpgid(0, 0) };
    });
    let python = venv.join("bin/python");
    let argv = [
        python.as_os_str(),
        OsStr::new("-u"),
        OsStr::new("-m"),
        OsStr::new(&module),
    ];
    let process = match launcher.spawn(&argv) {
        Ok(p) => p,
        Err(e) => {
            app_lock::release();
            return Err(internal(format!("App '{name}' did not start: {e}")));
        }
    };
    eprintln!("apps: starting {name} ({module})");
    let app = App {
        name: name.to_owned(),
        state: State::Starting,
        error: None,
        process: process.clone(),
        url: custom_url(&site, name),
    };
    CURRENT.set(Some(app.clone()));
    let tail = Rc::new(RefCell::new(VecDeque::new()));
    if let Some(out) = process.stdout_pipe() {
        log(name, out, None);
    }
    if let Some(err) = process.stderr_pipe() {
        log(name, err, Some(tail.clone()));
    }
    glib::MainContext::default().spawn_local(async move {
        if CURRENT.with_borrow(|c| c.as_ref().is_some_and(|a| a.process == process)) {
            set_state(&process, State::Running, None);
        }
        let _ = process.wait_future().await;
        exited(&process, &tail.borrow());
    });
    Ok(app)
}

/// The app's output to the daemon's log, stderr's last lines kept. Read as
/// bytes: stopping at a non-UTF-8 line would leave the pipe full and the
/// app blocked on its next write.
fn log(name: &str, stream: gio::InputStream, tail: Option<Rc<RefCell<VecDeque<String>>>>) {
    let (name, lines) = (name.to_owned(), gio::DataInputStream::new(&stream));
    glib::MainContext::default().spawn_local(async move {
        while let Ok(Some(bytes)) = lines.read_line_future(glib::Priority::DEFAULT).await {
            let line = String::from_utf8_lossy(&bytes);
            eprintln!("app {name}: {line}");
            if let Some(tail) = &tail {
                let mut t = tail.borrow_mut();
                if t.len() == TAIL {
                    t.pop_front();
                }
                t.push_back(line.to_string());
            }
        }
    });
}

fn set_state(process: &gio::Subprocess, state: State, error: Option<String>) {
    CURRENT.with_borrow_mut(|c| {
        if let Some(a) = c.as_mut().filter(|a| a.process == *process) {
            (a.state, a.error) = (state, error);
        }
    });
}

/// The app's process is gone: done or crashed, unless stopped on purpose
/// (stop() clears it). The slot is free either way, as Python's monitor.
fn exited(process: &gio::Subprocess, tail: &VecDeque<String>) {
    let state = CURRENT.with_borrow(|c| {
        c.as_ref()
            .filter(|a| a.process == *process)
            .map(|a| (a.name.clone(), a.state))
    });
    let Some((name, state)) = state else { return };
    crate::api::app_rpc::forget();
    app_lock::release();
    if state == State::Stopping {
        return;
    }
    let code = if process.has_signaled() {
        -process.term_sig()
    } else {
        process.exit_status()
    };
    if code == 0 {
        eprintln!("apps: {name} finished");
        set_state(process, State::Done, None);
    } else {
        let last: Vec<&str> = tail.iter().map(String::as_str).collect();
        let error = format!("Process exited with code {code}\n{}", last.join("\n"));
        eprintln!("apps: {name} exited with code {code}");
        set_state(process, State::Error, Some(error));
    }
}

/// stop_current_app: SIGINT (the app template's KeyboardInterrupt), its
/// group killed after STOP_TIMEOUT; then back to the init pose unless the
/// app left the robot asleep. Main loop.
async fn stop() -> Result<(), String> {
    let Some(app) = CURRENT.with_borrow(Clone::clone) else {
        return Err("No app is currently running".into());
    };
    if matches!(app.state, State::Done | State::Stopping) {
        return Err("No app is currently running".into());
    }
    eprintln!("apps: stopping {}", app.name);
    let crashed = app.state == State::Error;
    set_state(&app.process, State::Stopping, app.error.clone());
    if !crashed {
        // Its SDK connection closing must not start the idle reset: the
        // robot goes back to init here, not to sleep (#1488).
        crate::control::idle::hold_off(STOP_TIMEOUT);
        let pid: Option<i32> = app.process.identifier().and_then(|p| p.parse().ok());
        app.process.send_signal(SIGINT);
        let p = app.process.clone();
        let late = glib::timeout_add_local_once(STOP_TIMEOUT, move || {
            eprintln!("apps: did not stop within {STOP_TIMEOUT:?}, killed");
            if let Some(pid) = pid {
                // SAFETY: a signal to the app's own process group.
                unsafe { kill(-pid, SIGKILL) };
            }
            p.force_exit();
        });
        let _ = app.process.wait_future().await;
        // Removing an already-fired source panics: only if it hasn't.
        if glib::MainContext::default()
            .find_source_by_id(&late)
            .is_some()
        {
            late.remove();
        }
    }
    back_to_init().await;
    // Down to a disconnect noticed late; then idle resets apply again.
    crate::control::idle::hold_off(Duration::ZERO);
    CURRENT.with_borrow_mut(|c| {
        if c.as_ref().is_some_and(|a| a.process == app.process) {
            *c = None;
        }
    });
    Ok(())
}

/// stop_current_app's reset_to_init: what the app left running stopped, then
/// back to the init pose.
async fn back_to_init() {
    let Some(m) = MOTORS.with_borrow(Clone::clone) else {
        return;
    };
    crate::control::idle::quiesce(&m).await;
    let (_, pose) = m.measured();
    if pose.len() >= 16 && magic_distance(&pose, &SLEEP_HEAD_POSE) <= AT_SLEEP {
        m.set_torque(false, None);
        return eprintln!("apps: robot asleep, left limp");
    }
    m.set_torque(true, None);
    // wake_up's scaling: a short lift when close, never a crawl from far.
    let far = if pose.len() >= 16 {
        magic_distance(&pose, &IDENTITY)
    } else {
        0.0
    };
    let init = GotoTask {
        head: Some(IDENTITY.to_vec()),
        antennas: Some(INIT_ANTENNAS.to_vec()),
        duration: (far * 20.0 / 1000.0).clamp(0.3, 1.5),
        method: Interpolation::MinJerk,
        body_yaw: None,
    };
    crate::control::moves::play(
        &m,
        crate::control::moves::Move::Goto(&init),
        Box::new(|_, err| {
            if let Some(e) = err {
                eprintln!("apps: no return to init: {e}");
            }
        }),
    );
}

async fn restart(mode: Mode) -> Result<App, StartError> {
    let not_running = |m: String| ("not_running", m);
    let name = CURRENT
        .with_borrow(|c| c.as_ref().filter(|_| running()).map(|a| a.name.clone()))
        .ok_or_else(|| not_running("No app is currently running".into()))?;
    stop().await.map_err(not_running)?;
    start(&name, mode)
}

/// The daemon is quitting: the app with it (it would be SIGTERMed anyway).
pub fn stop_on_exit() {
    if let Some(app) = CURRENT.with_borrow(Clone::clone)
        && running()
    {
        app.process.send_signal(SIGINT);
    }
}

/// The apps routes the daemon answers itself; soup prefers them to the
/// sidecar's /api/apps prefix.
pub fn register(server: &soup::Server) {
    route(server, "POST", "/api/apps/start-app", |msg, path| {
        let rest = path.trim_start_matches("/api/apps/start-app/");
        let (name, mode) = match rest.strip_suffix("/no-evict") {
            Some(name) => (name, Mode::Try),
            None => (rest, Mode::Evict),
        };
        match start(name, mode) {
            Ok(a) => reply(msg, 200, &status(&a)),
            Err((_, e)) => reply(msg, 400, &json!({"detail": e})),
        }
    });
    route(server, "POST", "/api/apps/stop-current-app", |msg, _| {
        later(msg, async { stop().await.map(|()| Value::Null) });
    });
    route(server, "POST", "/api/apps/restart-current-app", |msg, _| {
        later(msg, async {
            restart(Mode::Evict)
                .await
                .map(|a| status(&a))
                .map_err(|(_, e)| e)
        });
    });
    route(server, "GET", "/api/apps/current-app-status", |msg, _| {
        let s = CURRENT.with_borrow(|c| c.as_ref().map_or(Value::Null, status));
        reply(msg, 200, &s);
    });
}

/// A route that answers once `f` is done.
fn later(
    msg: &soup::ServerMessage,
    f: impl std::future::Future<Output = Result<Value, String>> + 'static,
) {
    msg.pause();
    let msg = msg.clone();
    glib::MainContext::default().spawn_local(async move {
        match f.await {
            Ok(v) => reply(&msg, 200, &v),
            Err(e) => reply(&msg, 400, &json!({"detail": e})),
        }
        msg.unpause();
    });
}

/// io/jsonrpc.make_error.
pub fn rpc_error(id: &Value, code: i32, message: &str, reason: &str) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {"code": code, "message": message, "data": {"reason": reason}},
    })
}

/// A client's JSON-RPC frame. Main loop.
// shortcut: apps.start doesn't know the sidecar's install/update jobs, so it
// can start an app whose files are being changed (the sidecar refuses the
// other way round); ask the sidecar if that bites.
pub fn rpc(frame: &Value, reply: Reply) {
    let method = frame["method"].as_str().unwrap_or_default().to_owned();
    if !["apps.start", "apps.stop", "apps.restart", "apps.status"].contains(&method.as_str()) {
        return if method.starts_with("apps.") {
            crate::api::sidecar::rpc(frame, reply)
        } else {
            crate::api::app_rpc::call(frame, reply)
        };
    }
    // A notification acts too, unanswered.
    let id = frame.get("id").filter(|i| !i.is_null()).cloned();
    let answer = move |r: Result<Value, (i32, &str, String)>| {
        if let Some(id) = &id {
            reply(match r {
                Ok(result) => json!({"jsonrpc": "2.0", "id": id, "result": result}),
                Err((code, reason, message)) => rpc_error(id, code, &message, reason),
            });
        }
    };
    let name = frame["params"]["name"]
        .as_str()
        .unwrap_or_default()
        .to_owned();
    // io/jsonrpc's codes: error_from_exc's for an unexpected failure.
    let failed = |(reason, message): StartError| {
        let code = if reason == "internal_error" {
            -32603
        } else {
            -32000
        };
        (code, reason, message)
    };
    match method.as_str() {
        "apps.start" if name.is_empty() => answer(Err((
            -32602,
            "invalid_params",
            "apps.start requires a 'name'".into(),
        ))),
        // keep: the client asking will drive the app; its session stays.
        "apps.start" => answer(
            start(&name, Mode::Keep)
                .map(|a| rpc_status(&a))
                .map_err(failed),
        ),
        "apps.stop" => {
            glib::MainContext::default().spawn_local(async move {
                answer(
                    stop()
                        .await
                        .map(|()| json!({"stopped": true}))
                        .map_err(|e| (-32000, "not_running", e)),
                );
            });
        }
        "apps.restart" if !running() => answer(Err((
            -32000,
            "not_running",
            "No app is currently running".into(),
        ))),
        "apps.restart" => {
            glib::MainContext::default().spawn_local(async move {
                answer(
                    restart(Mode::Keep)
                        .await
                        .map(|a| rpc_status(&a))
                        .map_err(failed),
                );
            });
        }
        _ => {
            let s = CURRENT.with_borrow(|c| {
                c.as_ref().filter(|_| running()).map_or(
                    json!({"state": "idle", "info": null, "error": null}),
                    rpc_status,
                )
            });
            answer(Ok(s));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_module_is_the_entry_points() {
        let text = "[console_scripts]\nfoo = other:main\n\n[reachy_mini_apps]\nmy_app = my_app.main:MyApp\nplain=plain_mod\n";
        assert_eq!(module_in(text, "my_app").as_deref(), Some("my_app.main"));
        assert_eq!(module_in(text, "plain").as_deref(), Some("plain_mod"));
        assert_eq!(module_in(text, "foo"), None, "another group's entry");
    }

    /// An app that isn't installed is an internal error, not "already
    /// running": clients show the reason.
    #[test]
    fn a_missing_app_is_not_a_busy_slot() {
        let venv = std::env::temp_dir().join(format!("rmd-apps-{}", std::process::id()));
        std::fs::create_dir_all(venv.join("lib/python3.12/site-packages")).unwrap();
        // SAFETY: only this test reads it.
        unsafe { std::env::set_var("REACHY_APPS_VENV", &venv) };
        let got = Rc::new(RefCell::new(Vec::new()));
        let g = got.clone();
        let frame =
            json!({"jsonrpc": "2.0", "id": 3, "method": "apps.start", "params": {"name": "nope"}});
        rpc(&frame, Rc::new(move |v| g.borrow_mut().push(v)));
        std::fs::remove_dir_all(&venv).unwrap();
        let reply = &got.borrow()[0];
        assert_eq!(reply["id"], 3);
        assert_eq!(reply["error"]["code"], -32603);
        assert_eq!(reply["error"]["data"]["reason"], "internal_error");
        assert!(!running());
    }

    #[test]
    fn the_url_is_main_py_s() {
        let src =
            "class A(ReachyMiniApp):\n    custom_app_url: str | None = \"http://0.0.0.0:7860/\"\n";
        assert_eq!(url_in(src).as_deref(), Some("http://0.0.0.0:7860/"));
        assert_eq!(
            url_in("custom_app_url = 'http://x:1/'").as_deref(),
            Some("http://x:1/")
        );
        assert_eq!(
            url_in("# custom_app_url is set below\ncustom_app_url = None"),
            None
        );
    }
}
