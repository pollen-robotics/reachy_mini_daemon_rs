# reachy_mini_daemon

Rust rewrite of the Reachy Mini daemon, GStreamer pipelines as the
orchestrator, drop-in compatible with the Python and JS SDKs.

- Read `ARCHITECTURE.md` first: it is the living design doc and the roadmap.
  **A change to the process layout, a pipeline, the wire contract or the
  migration path updates it in the same commit.**
- Dependencies stay in one family: the gtk-rs train (gstreamer, glib, gio,
  soup3), serde, and the Pollen crates. Adding a crate is a design decision,
  recorded in `ARCHITECTURE.md`.
- Elements live in `../reachy_mini_gst`, one job each, with a Python reference
  script and a `gst_check::Harness` test. This crate assembles them.
- The wire contract is the Python daemon's `io/protocol.py` and its routes; a
  reply shape that differs from Python's breaks a shipped SDK.
- Build and test through the Docker images (README). Before committing:
  `cargo fmt`, `cargo clippy --all-targets -- -D warnings`, `cargo test`.
- Nothing runs on the robot without asking. Deploy and swap daemons with
  `scripts/deploy.sh` and `scripts/robot/{start,restore}.sh` (README, "Try it
  on a robot"); always restore the Python daemon after a test.
- Bugs or cheap wins found in the Python daemon while porting: tell the
  user (where, what breaks, the fix); they are tracked outside this repo.
