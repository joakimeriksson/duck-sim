# Linux for robotd on a Mac. Pollen's scripts/dev-build.Dockerfile (rust:1-bookworm + libudev) plus
# what running it here needs: socat to bridge a pty to duck-sim's TCP bus, Python with
# onnxruntime for the libonnxruntime robotd dlopens, and curl for the policy download.
# On Apple silicon this is native arm64, like the robot.
FROM rust:1-bookworm
RUN apt-get update \
    && apt-get install -y --no-install-recommends libudev-dev pkg-config socat python3 python3-venv curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /opt/ort && /opt/ort/bin/pip install --no-cache-dir onnxruntime
ENV PATH="/opt/ort/bin:${PATH}"
