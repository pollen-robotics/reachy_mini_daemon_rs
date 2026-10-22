"""The JS SDK's data channel, as a WebRTC consumer gets it: commands on
`data` answered there in Python's shapes, and PoseFrames on `pose` after
subscribe_pose. A webrtcsrc consumer stands in for the browser.

Run with reachy_mini's venv and gst-plugins-rs on GST_PLUGIN_PATH:

    GST_PLUGIN_PATH=... <reachy_mini>/.venv/bin/python -I tests/compat/datachannel.py [host]
"""

import json
import sys
import time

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

assert "version" in ask({"type": "get_version"}), replies
robot = ask({"type": "get_robot_name"})
assert robot["command"] == "get_robot_name" and "name" in robot, robot
state = ask({"type": "get_state"})["state"]
for key in ("head_pose", "antennas", "head_joint_positions", "body_yaw", "motor_mode", "is_move_running"):
    assert key in state, (key, state)
assert len(state["head_pose"]) == 4 and len(state["head_joint_positions"]) == 7, state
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
