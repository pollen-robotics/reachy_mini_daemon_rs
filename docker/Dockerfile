# Build envs on Debian trixie, like ReachyMiniOS, so glibc, GStreamer and
# libsoup match. The amd64 and arm64 -dev packages conflict, hence two targets:
#   docker build --target native ...  # x86_64 build + tests
#   docker build --target cross ...   # aarch64 binary for the robot
FROM rust:1-trixie AS base
# Containers run as the host user so the target dir isn't root-owned.
RUN rustup component add clippy rustfmt && chmod -R a+rwX /usr/local/rustup

FROM base AS native
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev libgstreamer-plugins-bad1.0-dev \
      libsoup-3.0-dev glib-networking \
      gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad libonnxruntime1.21 \
      gstreamer1.0-tools graphviz \
 && rm -rf /var/lib/apt/lists/*

FROM base AS cross
# libpsl-dev:arm64 (pulled by libsoup) ships a man page differing from the
# amd64 one already installed; it's documentation, let dpkg overwrite it.
RUN dpkg --add-architecture arm64 \
 && apt-get update \
 && apt-get install -y --no-install-recommends -o Dpkg::Options::=--force-overwrite \
      gcc-aarch64-linux-gnu libc6-dev-arm64-cross \
      libgstreamer1.0-dev:arm64 libgstreamer-plugins-base1.0-dev:arm64 libgstreamer-plugins-bad1.0-dev:arm64 \
      libsoup-3.0-dev:arm64 \
 && rm -rf /var/lib/apt/lists/* \
 && rustup target add aarch64-unknown-linux-gnu
ENV CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc \
    PKG_CONFIG_PATH_aarch64_unknown_linux_gnu=/usr/lib/aarch64-linux-gnu/pkgconfig \
    PKG_CONFIG_ALLOW_CROSS=1
