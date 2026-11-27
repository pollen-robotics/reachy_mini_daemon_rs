"""The running app, as clients drive it: JSON-RPC on the data channel
(apps.* answered by the daemon or its sidecar, the app's own methods relayed
to its /rpc, its notifications back), then the REST start/stop routes. Starts
and stops a real app: the robot moves (back to the init pose on stop).

Run with reachy_mini's venv and gst-plugins-rs on GST_PLUGIN_PATH:

    GST_PLUGIN_PATH=... <reachy_mini>/.venv/bin/python -I tests/compat/apps.py host [app]

app defaults to reachy_mini_conversation_app.
"""

import json
import sys
import time
import urllib.error
import urllib.request

import gi

gi.require_version("Gst", "1.0")
from gi.repository import GLib, Gst  # noqa: E402

from reachy_mini.media.webrtc_utils import find_producer_peer_id_by_name  # noqa: E402

host = sys.argv[1]
app = sys.argv[2] if len(sys.argv) > 2 else "reachy_mini_conversation_app"
base = f"http://{host}:8000/api/apps"
Gst.init([])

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
frames, data = [], {}


def on_channel(_, channel):
    if channel.get_property("label") == "data":
        data["channel"] = channel
        channel.connect("on-message-string", lambda _, text: frames.append(json.loads(text)))


def on_element(_, _bin, element):
    if element.get_factory() and element.get_factory().get_name() == "webrtcbin":
        element.connect("on-data-channel", on_channel)


src.connect("deep-element-added", on_element)


def pump(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        GLib.MainContext.default().iteration(False)
        time.sleep(0.005)


calls = iter(range(1, 10**6))


def rpc(method, timeout=10.0, **params):
    """A JSON-RPC call on the data channel; its reply (result or error)."""
    rid = f"c{next(calls)}"
    data["channel"].emit("send-string", json.dumps({"jsonrpc": "2.0", "id": rid, "method": method, "params": params}))
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        for f in frames:
            if f.get("id") == rid:
                return f
        pump(0.02)
    raise AssertionError(f"no reply to {method}")


def http(method, path):
    req = urllib.request.Request(base + path, data=b"" if method == "POST" else None, method=method)
    try:
        with urllib.request.urlopen(req, timeout=40) as r:
            return r.status, json.loads(r.read() or b"null")
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


pipeline.set_state(Gst.State.PLAYING)
end = time.monotonic() + 15
while "channel" not in data or data["channel"].get_property("ready-state").value_nick != "open":
    assert time.monotonic() < end, "no data channel"
    pump(0.05)
print("data channel open")

idle = rpc("apps.status")["result"]
assert idle == {"state": "idle", "info": None, "error": None}, idle
none = rpc("conversation.status")
assert none["error"]["data"]["reason"] == "not_running", none
installed = rpc("apps.list_installed", timeout=30)["result"]["apps"]
assert app in [a["name"] for a in installed], installed
print(f"idle; app methods refused; the sidecar lists {len(installed)} installed")

started = rpc("apps.start", name=app)["result"]
assert started["state"] == "starting" and started["info"]["name"] == app, started
again = rpc("apps.start", name=app)
assert again["error"]["data"]["reason"] == "already_running", again
assert rpc("apps.status")["result"]["state"] == "running"
t0 = time.monotonic()
while "result" not in (status := rpc("conversation.status")):
    assert time.monotonic() - t0 < 60, status
    pump(1.0)
print(f"{app} started; its /rpc answered after {time.monotonic() - t0:.1f} s: {sorted(status['result'])[:4]}...")
seen = len(frames)
pump(10.0)
notes = [f["method"] for f in frames[seen:] if "method" in f and "id" not in f]
assert notes, "no notification from the app in 10 s"
print(f"notifications in 10 s: {len(notes)} ({sorted(set(notes))})")

stopped = rpc("apps.stop", timeout=40)["result"]
assert stopped == {"stopped": True}, stopped
assert rpc("apps.status")["result"]["state"] == "idle"
assert rpc("apps.stop")["error"]["data"]["reason"] == "not_running"
print("stopped over JSON-RPC")

code, status = http("POST", f"/start-app/{app}")
assert code == 200 and status["state"] == "starting", (code, status)
assert http("POST", f"/start-app/{app}")[0] == 400
pump(3.0)
code, status = http("GET", "/current-app-status")
assert code == 200 and status["state"] == "running" and status["info"]["name"] == app, status
code, _ = http("POST", "/stop-current-app")
assert code == 200
assert http("POST", "/stop-current-app") == (400, {"detail": "No app is currently running"})
assert http("GET", "/current-app-status") == (200, None)
print("started and stopped over REST")

pipeline.set_state(Gst.State.NULL)
print("OK")
