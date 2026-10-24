"""The JS SDK's data channel, as a WebRTC consumer gets it: commands on
`data` answered there in Python's shapes, and PoseFrames on `pose` after
subscribe_pose. A webrtcsrc consumer stands in for the browser.

Run with reachy_mini's venv and gst-plugins-rs on GST_PLUGIN_PATH:

    GST_PLUGIN_PATH=... <reachy_mini>/.venv/bin/python -I tests/compat/datachannel.py [host]
"""

import base64
import gzip
import io
import json
import sys
import time
import wave

import gi

gi.require_version("Gst", "1.0")
from gi.repository import GLib, Gst  # noqa: E402

from reachy_mini.media.webrtc_utils import find_producer_peer_id_by_name  # noqa: E402

host = sys.argv[1] if len(sys.argv) > 1 else "localhost"
Gst.init([])
loop = GLib.MainLoop()

src = Gst.ElementFactory.make("webrtcsrc")
signaller = src.get_property("signaller")
signaller.set_property("producer-peer-id", find_producer_peer_id_by_name(host, 8443, "reachymini"))
signaller.set_property("uri", f"ws://{host}:8443")
pipeline = Gst.Pipeline()
pipeline.add(src)


def on_pad(_, pad):
    sink = Gst.ElementFactory.make("fakesink")
    pipeline.add(sink)
    sink.sync_state_with_parent()
    pad.link(sink.get_static_pad("sink"))


src.connect("pad-added", on_pad)

replies, pose_frames, data = [], [], {}


def on_data_message(_, text):
    replies.append(json.loads(text))


def on_pose_message(_, text):
    pose_frames.append((time.monotonic(), json.loads(text)))


def on_channel(_, channel):
    label = channel.get_property("label")
    if label == "data":
        data["channel"] = channel
        channel.connect("on-message-string", on_data_message)
    elif label == "pose":
        channel.connect("on-message-string", on_pose_message)


def on_element(_, _bin, element):
    if element.get_factory() and element.get_factory().get_name() == "webrtcbin":
        element.connect("on-data-channel", on_channel)


src.connect("deep-element-added", on_element)


def send(cmd):
    data["channel"].emit("send-string", json.dumps(cmd))


def ask(cmd, timeout=3.0, match=None):
    """Sends `cmd`, returns the first new reply that `match`es."""
    seen = len(replies)
    send(cmd)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        GLib.MainContext.default().iteration(False)
        for r in replies[seen:]:
            if match is None or match(r):
                return r
        time.sleep(0.005)
    raise AssertionError(f"no reply to {cmd}")


def pump(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        GLib.MainContext.default().iteration(False)
        time.sleep(0.005)


pipeline.set_state(Gst.State.PLAYING)
end = time.monotonic() + 15
while "channel" not in data or data["channel"].get_property("ready-state").value_nick != "open":
    assert time.monotonic() < end, "no data channel"
    pump(0.05)
print("data channel open")

# Clients gate features on it: the mobile app needs 1.10.0 to talk.
version = ask({"type": "get_version"})["version"]
assert tuple(int(p) for p in version.split(".")[:2]) >= (1, 10), version
robot = ask({"type": "get_robot_name"})
assert robot["command"] == "get_robot_name" and "name" in robot, robot
state = ask({"type": "get_state"})["state"]
for key in ("head_pose", "antennas", "head_joint_positions", "body_yaw", "motor_mode", "is_move_running"):
    assert key in state, (key, state)
assert len(state["head_pose"]) == 4 and len(state["head_joint_positions"]) == 7, state
# The IMU, where the robot has one (null on the mock bus, as Python's sim).
imu = ask({"type": "get_imu"}, match=lambda r: r.get("command") == "get_imu")["imu"]
if imu is not None:
    assert len(imu["quaternion"]) == 4 and 9.0 < sum(a * a for a in imu["accelerometer"]) ** 0.5 < 10.6, imu
    assert state["imu"] is not None and len(state["imu"]["quaternion"]) == 4, state["imu"]
print(f"get_imu: {'none' if imu is None else [round(v, 3) for v in imu['quaternion']]}")
bad = ask({"type": "set_motor_mode", "mode": "floppy"})
assert bad["command"] == "set_motor_mode" and "error" in bad, bad
# Python's reply has no `command` here; this daemon's has, so a JS SDK call fails fast.
assert "error" in ask({"type": "no_such_command"}), replies[-1]
assert "error" in ask({"type": "set_target", "head": "nope"}), replies[-1]

ok = ask({"type": "subscribe_pose"})
assert ok == {"status": "ok", "command": "subscribe_pose"}, ok
pump(2.0)
assert len(pose_frames) >= 40, f"{len(pose_frames)} pose frames in 2 s"
seqs = [f["seq"] for _, f in pose_frames]
assert seqs == sorted(seqs), "pose seq not increasing"
rate = (len(pose_frames) - 1) / (pose_frames[-1][0] - pose_frames[0][0])
ask({"type": "unsubscribe_pose"})
pump(0.3)
n = len(pose_frames)
pump(0.5)
assert len(pose_frames) == n, "pose frames after unsubscribe"
print(f"pose: {n} frames at {rate:.1f} Hz, seq {seqs[0]}..{seqs[-1]}")

head = [v for row in state["head_pose"] for v in row]
t0 = time.monotonic()
done = ask(
    {"type": "goto_target", "head": head, "duration": 0.5},
    match=lambda r: r.get("command") == "goto_target",
)
assert done == {"status": "ok", "command": "goto_target", "completed": True}, done
print(f"goto_target completed after {time.monotonic() - t0:.2f} s")

# Settings: each written back with its present value, so the robot keeps them.
hw = ask({"type": "get_hardware_id"})
assert "hardware_id" in hw, hw
name = ask({"type": "get_robot_name"})["name"]
if name:
    renamed = ask({"type": "set_robot_name", "name": f"  {name} "})
    assert renamed == {"command": "set_robot_name", "status": "ok", "name": name}, renamed
woke = ask({"type": "get_first_wake_up"})
assert isinstance(woke["is_completed"], bool), woke
again = ask({"type": "set_first_wake_up", "is_completed": woke["is_completed"]})
assert again == {"command": "set_first_wake_up", "status": "ok", "is_completed": woke["is_completed"]}, again
tele = ask({"type": "get_telemetry"})
assert tele["status"] == "ok" and isinstance(tele["enabled"], bool) and "disabled_by_env" in tele, tele
same = ask({"type": "set_telemetry", "enabled": tele["enabled"]})
assert same == {**tele, "command": "set_telemetry"}, same
print(f"settings: name {name!r}, hardware id {hw['hardware_id']}, first wake-up {woke['is_completed']}, telemetry {tele['enabled']}")

# Volumes, written back unchanged.
for get, put in (("get_volume", "set_volume"), ("get_microphone_volume", "set_microphone_volume")):
    vol = ask({"type": get})
    assert vol["command"] == get and 0 <= vol["volume"] <= 100, vol
    over = ask({"type": put, "volume": 101})
    # Written back before judging: a daemon that took 101 changed the robot.
    same = ask({"type": put, "volume": vol["volume"]})
    assert same == {"status": "ok", "command": put, "volume": vol["volume"]}, same
    assert "error" in over, over
    print(f"{get}: {vol['volume']}")

# The journal: no ack, lines (the last 100 at once), none after unsubscribing.
seen = len(replies)
send({"type": "subscribe_logs"})
pump(3.0)
logs = [r for r in replies[seen:] if r.get("type") == "log_line"]
assert len(logs) >= 20 and all(r["timestamp"][:2] == "20" for r in logs), replies[seen:][:3]
assert not [r for r in replies[seen:] if r.get("type") not in ("log_line",)], replies[seen:][-3:]
send({"type": "unsubscribe_logs"})
pump(0.5)
n = len(replies)
pump(1.5)
assert not [r for r in replies[n:] if r.get("type") == "log_line"], "lines after unsubscribe"
print(f"subscribe_logs: {len(logs)} lines, last {logs[-1]['line'][:50]!r}")

# Uploads: a 2 s move holding the present pose, gzip+base64 in 12 KB chunks
# as the JS SDK sends it; a silent WAV for the audio path.
def upload(kind, upload_id, payload, **start):
    chunks = [payload[i : i + 12 * 1024] for i in range(0, len(payload), 12 * 1024)] or [""]
    send({"type": f"upload_{kind}_start", "upload_id": upload_id, "total_chunks": len(chunks), **start})
    for i, c in enumerate(chunks):
        send({"type": f"upload_{kind}_chunk", "upload_id": upload_id, "chunk_index": i, "chunk": c})
    send({"type": f"upload_{kind}_finish", "upload_id": upload_id})


def event(kind, upload_id, key, timeout=6.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        for r in replies:
            if r.get("type") == kind and r.get("upload_id") == upload_id and key in r:
                return r
        pump(0.02)
    raise AssertionError(f"no {kind} {key} for {upload_id}: {[r for r in replies if r.get('upload_id') == upload_id]}")


frame = {"head": state["head_pose"], "antennas": state["antennas"], "body_yaw": state["body_yaw"]}
move = {"description": "compat", "time": [i / 50 for i in range(101)], "set_target_data": [frame] * 101}
packed = base64.b64encode(gzip.compress(json.dumps(move).encode())).decode()
rate = 16000
wav = io.BytesIO()
with wave.open(wav, "wb") as w:
    w.setnchannels(1), w.setsampwidth(2), w.setframerate(rate)
    w.writeframes(b"\0\0" * rate)
silence = base64.b64encode(wav.getvalue()).decode()

upload("move", "ucompat1", packed, encoding="gzip+base64")
pump(0.3)
send({"type": "play_uploaded_move", "upload_id": "ucompat1"})
started = event("play_uploaded_move", "ucompat1", "started")
assert abs(started["duration_s"] - 2.0) < 0.05 and started["has_audio"] is False, started
t0 = time.monotonic()
done = event("play_uploaded_move", "ucompat1", "finished")
print(f"play_uploaded_move: {started['duration_s']:.2f} s move finished after {time.monotonic() - t0:.2f} s")

upload("move", "ucompat2", json.dumps(move))
upload("audio", "ucompat2", silence, encoding="wav-base64")
pump(0.3)
send({"type": "play_uploaded_move", "upload_id": "ucompat2"})
assert event("play_uploaded_move", "ucompat2", "started")["has_audio"] is True
pump(0.5)
send({"type": "cancel_move", "upload_id": "ucompat2"})
cancelled = event("play_uploaded_move", "ucompat2", "cancelled")
assert cancelled["has_audio"] is True, cancelled
send({"type": "play_uploaded_move", "upload_id": "ucompat2"})
assert "error" in event("play_uploaded_move", "ucompat2", "error"), "played twice"
print("play_uploaded_move: json + audio, cancelled; single use")

upload("audio", "ucompat3", silence)
pump(0.3)
send({"type": "play_uploaded_audio", "upload_id": "ucompat3"})
event("play_uploaded_audio", "ucompat3", "started")
send({"type": "cancel_audio", "upload_id": "ucompat3"})
send({"type": "play_uploaded_audio", "upload_id": "nope"})
event("play_uploaded_audio", "nope", "error")
print("play_uploaded_audio: started, cancelled; unknown id refused")

# preload_dataset: cache-first, so the robot's cached library answers at once.
emotions = "pollen-robotics/reachy-mini-emotions-library"
pre = ask({"type": "preload_dataset", "dataset_name": emotions}, timeout=30, match=lambda r: r.get("command") == "preload_dataset")
assert pre["status"] == "ok" and pre["dataset_name"] == emotions and "snapshots" in pre["local_path"], pre
print(f"preload_dataset: {pre['local_path'][-60:]}")

# stop_move cuts a running goto; the goto still answers.
seen = len(replies)
send({"type": "goto_target", "head": head, "duration": 3.0})
pump(0.5)
assert ask({"type": "get_state"}, match=lambda r: "state" in r)["state"]["is_move_running"]
stop = ask({"type": "stop_move"}, match=lambda r: r.get("command") == "stop_move")
assert stop == {"status": "ok", "command": "stop_move", "stopped": True}, stop
pump(0.3)
gotos = [r for r in replies[seen:] if r.get("command") == "goto_target"]
assert gotos and gotos[0].get("completed"), f"goto never answered: {replies[seen:]}"
assert not ask({"type": "get_state"}, match=lambda r: "state" in r)["state"]["is_move_running"]
again = ask({"type": "stop_move"}, match=lambda r: r.get("command") == "stop_move")
assert again["stopped"] is False, again
print("stop_move: cut a 3 s goto after 0.5 s")

pipeline.set_state(Gst.State.NULL)
print("OK")
