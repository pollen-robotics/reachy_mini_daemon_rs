// SPDX-License-Identifier: Apache-2.0

//! Reachy Mini daemon: GStreamer pipelines as the orchestrator, one GLib main
//! loop for the API. See ARCHITECTURE.md.
//!
//!     reachy-mini-daemon [--serialport /dev/ttyAMA3] [--mock-bus] [--fastapi-port 8000]
//!
//! `--mock-bus` runs the motor pipeline on a simulated bus (gstreachymini's
//! mockbus), for clients without a robot.

mod api;
mod config;
mod control;
mod graph;
mod mdns;
mod media;

use std::cell::Cell;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use gst::prelude::*;
use soup::prelude::*;

use api::{apps, guard, logs, protocol, rest, sdk, sidecar, sounds, volume};
use control::{hub, idle, imu, motors, moves};
use media::{channel, speaker, turn};

static QUIT: AtomicBool = AtomicBool::new(false);

unsafe extern "C" {
    fn signal(signum: i32, handler: extern "C" fn(i32)) -> usize;
}

/// SIGINT/SIGTERM: only flags it (an atomic store is async-signal-safe); a
/// timer on the main loop picks it up. glib 0.22 has no unix signal source.
extern "C" fn on_signal(_: i32) {
    QUIT.store(true, Ordering::SeqCst);
}

struct Args {
    serialport: String,
    mock_bus: bool,
    port: u16,
}

/// The Python daemon's flag names, so launchers keep working.
fn args() -> Result<Args, String> {
    let mut a = Args {
        serialport: "/dev/ttyAMA3".into(),
        mock_bus: false,
        port: 8000,
    };
    let mut it = std::env::args().skip(1);
    while let Some(flag) = it.next() {
        let mut value = || it.next().ok_or(format!("{flag} needs a value"));
        match flag.as_str() {
            "-p" | "--serialport" => a.serialport = value()?,
            "--mock-bus" => a.mock_bus = true,
            "--fastapi-port" => a.port = value()?.parse().map_err(|e| format!("{e}"))?,
            _ => return Err(format!("unknown option {flag}")),
        }
    }
    Ok(a)
}

fn main() {
    let a = args().unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(2)
    });
    gst::init().expect("GStreamer init");
    gstreachymini::plugin_register_static().expect("reachymini elements");
    gstrsinter::plugin_register_static().expect("intersink/intersrc");

    let mock = a.mock_bus.then(gstreachymini::mockbus::Bus::start);
    let port = mock
        .as_ref()
        .map_or(a.serialport.clone(), |m| m.port.clone());

    // The .asoundrc dmix device the Python daemon plays to; none on the mock.
    let speaker = speaker::Speaker::new((!a.mock_bus).then_some("reachymini_audio_sink"));
    let motors = Rc::new(motors::Motors::new(
        &port,
        speaker,
        Box::new(|j| sdk::broadcast_from_thread(sdk::joint_positions(j))),
        Box::new(|p| sdk::broadcast_from_thread(sdk::head_pose(p))),
    ));
    let main_loop = glib::MainLoop::new(None, false);
    // No camera only costs media: the motors and the API run without it.
    let media = media::Media::start(a.mock_bus, motors.speaker.output(), motors.mixer());

    // handle_default_bus_message: errors end the daemon, warnings are logged,
    // latency changes redistributed.
    let bus = motors.pipeline.bus().unwrap();
    let _watch = {
        let (main_loop, pipeline, motors) =
            (main_loop.clone(), motors.pipeline.clone(), motors.clone());
        bus.add_watch_local(move |_, msg| {
            use gst::MessageView;
            match msg.view() {
                MessageView::Error(e) => {
                    eprintln!("motor pipeline: {} ({:?})", e.error(), e.debug());
                    main_loop.quit();
                }
                MessageView::Warning(w) => eprintln!("motor pipeline: {}", w.error()),
                MessageView::Element(e)
                    if e.structure()
                        .is_some_and(|s| s.name() == "reachymix-move-ended") =>
                {
                    if let Some(on_end) = motors.move_ended() {
                        on_end(&motors);
                    }
                }
                MessageView::Latency(_) => {
                    let _ = pipeline.recalculate_latency();
                }
                // Graph with negotiated caps, if GST_DEBUG_DUMP_DOT_DIR is set.
                MessageView::StateChanged(c)
                    if c.src() == Some(pipeline.upcast_ref())
                        && c.current() == gst::State::Playing =>
                {
                    graph::dump(&pipeline, &[]);
                }
                _ => (),
            }
            glib::ControlFlow::Continue
        })
        .expect("bus watch")
    };
    motors
        .pipeline
        .set_state(gst::State::Playing)
        .expect("motor pipeline to PLAYING");

    let wireless = !a.mock_bus;
    let server = soup::Server::builder().build();
    guard::install(&server);
    channel::install(motors.clone(), media.clone());
    sdk::register(&server, motors.clone(), media.clone(), wireless);
    rest::register(&server, motors.clone(), wireless);
    moves::register(&server, motors.clone());
    sounds::register(&server, motors.clone(), media.clone());
    volume::register(&server);
    logs::register(&server);
    channel::register(&server);
    apps::init(&motors);
    apps::register(&server);
    sidecar::start(&server);
    volume::init();
    server
        .listen_all(a.port.into(), soup::ServerListenOptions::empty())
        .unwrap_or_else(|e| panic!("listen on :{}: {e}", a.port));
    turn::start();
    let imu = wireless.then(imu::start).flatten();
    let doa = wireless.then(media::doa::start).flatten();
    hub::start_updates();
    // No avahi (a laptop container) only costs discovery.
    let _mdns = mdns::publish(a.port, wireless)
        .inspect_err(|e| eprintln!("mDNS: not published: {e}"))
        .ok();
    {
        let motors = motors.clone();
        glib::timeout_add_local(Duration::from_secs(1), move || {
            sdk::broadcast(&sdk::daemon_status_json(&motors, wireless));
            glib::ControlFlow::Continue
        });
    }

    unsafe {
        signal(2 /* SIGINT */, on_signal);
        signal(15 /* SIGTERM */, on_signal);
    }
    idle::init(&motors);
    {
        // Daemon.stop's reset_to_sleep: back to sleep, limp, then quit; never
        // longer than EXIT_SLEEP, a stuck move can't hold the exit.
        const EXIT_SLEEP: Duration = Duration::from_secs(10);
        // The signalling server's check (1 s) and central's relay to the
        // client, before the media goes (Python's relay-first stop, bounded).
        const TELL_CENTRAL: Duration = Duration::from_millis(2500);
        let (main_loop, motors) = (main_loop.clone(), motors.clone());
        glib::timeout_add_local(Duration::from_millis(100), move || {
            if !QUIT.load(Ordering::SeqCst) {
                return glib::ControlFlow::Continue;
            }
            apps::stop_on_exit();
            sidecar::stop();
            // Quits once both the reset and the clients' notice are over.
            let pending = Rc::new(Cell::new(2));
            let finish = {
                let (pending, main_loop) = (pending.clone(), main_loop.clone());
                move || {
                    pending.set(pending.get() - 1);
                    if pending.get() == 0 {
                        main_loop.quit();
                    }
                }
            };
            let wait = if channel::leave() {
                TELL_CENTRAL
            } else {
                Duration::ZERO
            };
            let told = finish.clone();
            glib::timeout_add_local_once(wait, told);
            idle::reset_for_exit(&motors, finish);
            let late = main_loop.clone();
            glib::timeout_add_local_once(EXIT_SLEEP, move || late.quit());
            glib::ControlFlow::Break
        });
    }

    println!(
        "reachy-mini-daemon {} (API {}): /ws/sdk and /api on :{}, motors on {port}",
        env!("CARGO_PKG_VERSION"),
        protocol::API_VERSION,
        a.port
    );
    main_loop.run();
    let _ = motors.pipeline.set_state(gst::State::Null);
    // gst::deinit waits for every pipeline: a playing one would hang it.
    motors.speaker.stop();
    media.stop();
    if let Some(doa) = doa {
        let _ = doa.set_state(gst::State::Null);
    }
    if let Some(imu) = imu {
        let _ = imu.set_state(gst::State::Null);
    }
    // As gst-launch does: tracers write their files when GStreamer goes down.
    // Nothing touches GStreamer after this; the process ends.
    unsafe { gst::deinit() };
}
