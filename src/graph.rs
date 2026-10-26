// SPDX-License-Identifier: Apache-2.0

//! The whole daemon in one diagram: GStreamer's DOT of the motor pipeline
//! and of the sounds playing, plus the API around them, with arrows into the
//! elements each part drives or reads. Written as `daemon.dot` next to
//! GStreamer's own dumps, only when GST_DEBUG_DUMP_DOT_DIR is set.

use std::cell::RefCell;

use gst::prelude::*;

thread_local! {
    // Long-lived pipelines besides the motor one (the camera), by name.
    static OTHERS: RefCell<Vec<(&'static str, gst::Pipeline)>> = const { RefCell::new(Vec::new()) };
}

/// Draws `pipeline` too, as `<name>.dot` and a box in `daemon.dot`; it
/// replaces one drawn under that name (a camera taken back).
pub fn add(name: &'static str, pipeline: &gst::Pipeline) {
    OTHERS.with_borrow_mut(|o| {
        o.retain(|(n, _)| *n != name);
        o.push((name, pipeline.clone()));
    });
}

/// Stops drawing the pipeline under `name` (a client gone).
pub fn remove(name: &'static str) {
    OTHERS.with_borrow_mut(|o| o.retain(|(n, _)| *n != name));
}

/// A sway's hop, if `source` has one: its wobble intersink to its own
/// intersrc in the motor pipeline. (from, to, clip) for an edge.
fn sway(source: &gst::Pipeline, motor: &gst::Pipeline) -> Option<(String, String, String)> {
    let producer: String = source.by_name("wobble")?.property("producer-name");
    let (from, out) = anchor(source, "wobble", None)?;
    let (to, into) = anchor(motor, &format!("sway_{producer}"), None)?;
    Some((
        from,
        to,
        format!(", ltail={out}, lhead={into}, style=dashed"),
    ))
}

/// GStreamer's DOT id of an object: canonical name + address
/// (gstdebugutils.c, debug_dump_make_object_name).
fn id(o: &impl IsA<gst::Object>) -> String {
    let name: String = o
        .name()
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    format!("node_{name}_{:p}", o.as_ptr())
}

/// A node inside the element's box (one of its pads) and the box itself,
/// for an edge that stops at the box (`lhead`/`ltail`).
fn anchor(pipeline: &gst::Pipeline, element: &str, pad: Option<&str>) -> Option<(String, String)> {
    let e = pipeline.by_name(element)?;
    let p = match pad {
        Some(name) => e.static_pad(name)?,
        None => e.pads().into_iter().next()?,
    };
    let node = format!("{}_{}", id(&e), id(&p));
    let cluster = format!("cluster_{}", id(&e));
    Some((node, cluster))
}

/// A pipeline's DOT body, as a box inside another graph.
fn cluster(pipeline: &gst::Pipeline, name: &str, label: &str) -> String {
    let dot = pipeline
        .debug_to_dot_data(gst::DebugGraphDetails::all())
        .to_string();
    let (start, end) = (dot.find('{').unwrap() + 1, dot.rfind('}').unwrap());
    // The label after the body, which sets its own.
    format!(
        "  subgraph cluster_{name} {{\n{}\n    label=\"{label}\"; style=\"rounded,dashed\"; color=\"#2060c0\";\n  }}\n",
        &dot[start..end]
    )
}

/// The motor pipeline's DOT with the sounds playing, the API cluster and
/// its edges added.
pub fn dot(pipeline: &gst::Pipeline, sounds: &[gst::Pipeline]) -> String {
    let mut dot = pipeline
        .debug_to_dot_data(gst::DebugGraphDetails::all())
        .to_string();
    let mut api = String::from(
        r##"
  compound=true;
  subgraph cluster_api {
    label="SoupServer :8000, behind the guard (Host, Origin, CORS)";
    style="filled,rounded"; fillcolor="#fff4e0"; color="#c08020";
    node [shape=box, style="filled,rounded", fillcolor="#ffe8c0", fontname="sans"];
    api_ws_sdk [label="/ws/sdk\n(Python SDK)"];
    api_dc [label="WebRTC data + pose channels\n(JS SDK, via webrtcsink)"];
    api_move [label="/api/move/*\nplay/wake_up, play/goto_sleep, recorded,\nset_target, ws/set_target, ws/updates"];
    api_motors [label="/api/motors/*\nstatus, set_mode"];
    api_state [label="/api/state/*\nfull, ws/full, imu, doa"];
    api_status [label="/api/daemon/status\n+ 1 Hz daemon_status"];
    api_docs [label="/openapi.json, /docs\n(from the Rust types)"];
  }
  node [shape=box, style="filled,rounded", fillcolor="#e0ecff", fontname="sans"];
  daemon_bus [label="bus watch\n(main loop)"];
  daemon_mdns [label="avahi-daemon (D-Bus)\n_reachy-mini._tcp"];
  api_status -> daemon_mdns [style=dashed, label="robot name"];
  daemon_bus -> api_ws_sdk [label="task_progress"];
  daemon_bus -> api_move [label="move_completed"];
"##,
    );
    // `clip` stops the arrow at an element's box: lhead=<box> or ltail=<box>.
    let mut edge = |from: &str, to: &str, label: &str, clip: String| {
        api.push_str(&format!(
            "  {from} -> {to} [label=\"{label}\", color=\"#c08020\"{clip}];\n"
        ));
    };
    if let Some((n, c)) = anchor(pipeline, "mix", None) {
        let clip = format!(", lhead={c}");
        edge(
            "api_ws_sdk",
            &n,
            "set_target, speech offsets, pin",
            clip.clone(),
        );
        edge("api_move", &n, "set_target", clip);
    }
    if let Some((n, c)) = anchor(pipeline, "mix", Some("move")) {
        // Moves build the move bin; without one, show where it plugs in.
        let (to, clip, how) = match anchor(pipeline, "move", Some("src")) {
            Some((bin, bin_box)) => (bin, format!(", lhead={bin_box}"), "creates"),
            None => (n.clone(), String::new(), "creates the move bin here"),
        };
        edge(
            "api_ws_sdk",
            &to,
            &format!("goto task: {how}"),
            clip.clone(),
        );
        edge(
            "api_move",
            &to,
            &format!("wake_up, goto_sleep, recorded: {how}"),
            clip,
        );
        edge(
            &n,
            "daemon_bus",
            "reachymix-move-ended",
            format!(", ltail={c}"),
        );
    }
    if let Some((n, c)) = anchor(pipeline, "motors", None) {
        let clip = format!(", lhead={c}");
        edge(
            "api_ws_sdk",
            &n,
            "set_torque: mode, set-torque-ids",
            clip.clone(),
        );
        edge("api_motors", &n, "mode", clip);
    }
    for (tap, msg) in [
        ("joints", "joint_positions 50 Hz"),
        ("pose", "head_pose 50 Hz"),
    ] {
        if let Some((n, c)) = anchor(pipeline, tap, None) {
            let clip = format!(", ltail={c}");
            edge(&n, "api_ws_sdk", msg, clip.clone());
            edge(&n, "api_state", "last-sample", clip.clone());
            edge(&n, "api_dc", "get_state, PoseFrame 30 Hz", clip.clone());
            if tap == "pose" {
                edge(&n, "api_move", "last-sample: where moves start", clip);
            }
        }
    }
    if let Some((n, c)) = anchor(pipeline, "record_gate", None) {
        let clip = format!(", lhead={c}");
        edge("api_ws_sdk", &n, "start/stop_recording: drop", clip);
    }
    if let Some((n, c)) = anchor(pipeline, "record", None) {
        edge(&n, "api_ws_sdk", "recorded_data", format!(", ltail={c}"));
    }

    // Sounds: one short pipeline each, into ALSA's dmix.
    let mut nodes = String::new();
    for (name, other) in OTHERS.with_borrow(|o| o.clone()) {
        nodes.push_str(&cluster(
            &other,
            name,
            &format!("{name} pipeline (system clock)"),
        ));
        if let Some((from, to, clip)) = sway(&other, pipeline) {
            edge(
                &from,
                &to,
                "speech offsets when heard\\nintersink → intersrc",
                clip,
            );
        }
        if name == "client_audio"
            && let Some((n, c)) = anchor(&other, "speaker", None)
        {
            edge(&n, "snd_dmix", "", format!(", ltail={c}"));
        }
        if name == "imu"
            && let Some((n, c)) = anchor(&other, "imu", None)
        {
            let clip = format!(", ltail={c}");
            edge(&n, "api_ws_sdk", "imu_data 50 Hz", clip.clone());
            edge(&n, "api_state", "imu, full?with_imu", clip.clone());
            edge(&n, "api_dc", "get_imu, state.imu", clip);
        }
    }
    if let Some((n, c)) = OTHERS
        .with_borrow(|o| {
            o.iter()
                .find(|(name, _)| *name == "media")
                .map(|(_, p)| p.clone())
        })
        .and_then(|camera| anchor(&camera, "ipc", None))
    {
        nodes.push_str("  cam_socket [label=\"/tmp/reachymini_camera_socket\\napps on the robot: SDK LOCAL backend, face tracking\", fillcolor=\"#e0f0e0\"];\n");
        edge(
            &n,
            "cam_socket",
            "raw YUY2 frames, 10 fps",
            format!(", ltail={c}"),
        );
        edge(
            "api_status",
            "cam_socket",
            "no_media=false while it streams",
            String::new(),
        );
    }
    // The tracker's aim: intersink to intersrc, a link no pipeline's DOT shows.
    if let Some(((from, out), (to, into))) = OTHERS
        .with_borrow(|o| {
            o.iter()
                .find(|(name, _)| *name == "media")
                .map(|(_, p)| p.clone())
        })
        .and_then(|media| anchor(&media, "aim", None))
        .zip(anchor(pipeline, "tracking_aim", None))
    {
        edge(
            &from,
            &to,
            "tracking aim, 50 Hz\\nintersink → intersrc (tracking-aim)",
            format!(", ltail={out}, lhead={into}, style=dashed"),
        );
    }
    nodes.push_str(
        "  snd_dmix [label=\"ALSA dmix: reachymini_audio_sink\\nmixes every sound and other processes\", fillcolor=\"#e0f0e0\"];\n",
    );
    let sync = "a recorded move's sidecar sound:\\nbase time = the move clocksync's ts-offset";
    if sounds.is_empty() {
        nodes.push_str("  snd_none [label=\"sound pipelines\\n(one per sound, while it plays)\", style=\"rounded,dashed\"];\n");
        edge("api_move", "snd_none", sync, String::new());
        edge("snd_none", "snd_dmix", "", String::new());
    }
    for (i, sound) in sounds.iter().enumerate() {
        nodes.push_str(&cluster(
            sound,
            &format!("sound{i}"),
            "a sound (one pipeline each, system clock)",
        ));
        if let Some((n, c)) = anchor(sound, "src", None) {
            edge("api_move", &n, sync, format!(", lhead={c}"));
        }
        if let Some((n, c)) = anchor(sound, "speaker", None) {
            edge(&n, "snd_dmix", "", format!(", ltail={c}"));
        }
        if let Some((from, to, clip)) = sway(sound, pipeline) {
            edge(
                &from,
                &to,
                "speech offsets when heard\\nintersink → intersrc",
                clip,
            );
        }
    }
    let end = dot.rfind('}').expect("a DOT graph");
    dot.insert_str(end, &(nodes + &api));
    dot
}

/// Writes `motor.dot` and `sound.dot` (GStreamer's own, the last sound
/// playing) and `daemon.dot` if GST_DEBUG_DUMP_DOT_DIR is set.
pub fn dump(pipeline: &gst::Pipeline, sounds: &[gst::Pipeline]) {
    pipeline.debug_to_dot_file(gst::DebugGraphDetails::all(), "motor");
    for (name, other) in OTHERS.with_borrow(|o| o.clone()) {
        other.debug_to_dot_file(gst::DebugGraphDetails::all(), name);
    }
    for sound in sounds {
        sound.debug_to_dot_file(gst::DebugGraphDetails::all(), "sound");
    }
    if let Some(dir) = std::env::var_os("GST_DEBUG_DUMP_DOT_DIR") {
        let path = std::path::Path::new(&dir).join("daemon.dot");
        if let Err(e) = std::fs::write(&path, dot(pipeline, sounds)) {
            eprintln!("graph: {}: {e}", path.display());
        }
    }
}
