#!/bin/sh
# On the robot: stops the Rust daemon (it puts the robot to sleep first) and
# the signalling server, then starts the Python daemon again.
set -u
pidof reachy-mini-daemon | xargs -r kill -TERM
# Its exit sleep takes up to 12.5 s.
for _ in $(seq 150); do
    pidof reachy-mini-daemon >/dev/null || break
    sleep 0.1
done
pidof reachy-mini-signalling | xargs -r kill -TERM
sudo ${SUDO_ASKPASS:+-A} systemctl start reachy-mini-daemon
echo "Python daemon: $(systemctl is-active reachy-mini-daemon)"
