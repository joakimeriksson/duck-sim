#!/bin/sh
# Fetch what duck-sim is built from and against, into upstream/ (not redistributed here):
#
#   microduck      Pollen's robot software (Apache-2.0): robotd, duck-control, robotctl. The daemon
#                  this repository exists to run unmodified.
#   microduck_rl   Pollen's training repo: the MJCF and meshes of the body (models CC-BY-NC-SA-4.0).
#   rustypot       the Dynamixel crate robotd drives the bus with (reference for the wire format).
#   policies       Pollen's ONNX policy set (Hugging Face pollen-robotics/microduck-policies, the
#                  version robotd's seed-policies.sh pins): velstand walks, alpha_sitstand sits.
#   console-<rel>  the console page (mediad/webclient/index.html) and its API version from the
#                  daemon release the duck's image ships (DUCK_DAEMON): what a duckctl of that
#                  release serves, so the page and the duck agree (no version-skew banner).
#
# Tarballs rather than clones: no git hooks or config get written, and REF pins a revision.
#   REF=<sha> sh scripts/fetch-upstream.sh
set -eu
cd "$(dirname "$0")/.."
REF="${REF:-HEAD}"
mkdir -p upstream
for repo in microduck microduck_rl; do
    if [ -d "upstream/$repo" ] && [ -z "${FORCE:-}" ]; then
        echo "upstream/$repo exists (FORCE=1 to refetch)"; continue
    fi
    echo "fetching pollen-robotics/$repo@$REF"
    rm -rf "upstream/$repo" && mkdir -p "upstream/$repo"
    curl -fsSL "https://codeload.github.com/pollen-robotics/$repo/tar.gz/$REF" |
        tar xz -C "upstream/$repo" --strip-components 1 --exclude='*/.claude/*' 2>/dev/null || true
    [ -f "upstream/$repo/README.md" ] || { echo "fetching $repo failed" >&2; exit 1; }
done
RUSTYPOT="$(grep -A1 'name = "rustypot"' upstream/microduck/Cargo.lock | sed -n 's/^version = "\(.*\)"/\1/p')"
if [ ! -d upstream/rustypot ]; then
    echo "fetching rustypot $RUSTYPOT (crates.io)"
    mkdir -p upstream/rustypot
    curl -fsSL "https://static.crates.io/crates/rustypot/rustypot-$RUSTYPOT.crate" |
        tar xz -C upstream/rustypot --strip-components 1
fi
POLICY_VERSION="$(sed -n 's/^POLICY_VERSION="\${POLICY_VERSION:-\(v[0-9]*\)}"/\1/p' upstream/microduck/scripts/seed-policies.sh)"
mkdir -p upstream/policies
for f in velstand alpha_sitstand alpha_ground_pick ball_kick_left ball_kick_right roulade; do
    [ -f "upstream/policies/$f.onnx" ] && continue
    echo "fetching policy $f ($POLICY_VERSION)"
    curl -fsSL -o "upstream/policies/$f.onnx" \
        "https://huggingface.co/pollen-robotics/microduck-policies/resolve/$POLICY_VERSION/$f.onnx"
done
# microduck-os v1.5.0 (scripts/microduck-image.sh) ships daemon 0.24.2
DUCK_DAEMON="${DUCK_DAEMON:-daemon-v0.24.2}"
if [ ! -f "upstream/console-$DUCK_DAEMON/index.html" ]; then
    echo "fetching the console page of $DUCK_DAEMON"
    mkdir -p "upstream/console-$DUCK_DAEMON"
    RAW="https://raw.githubusercontent.com/pollen-robotics/microduck/$DUCK_DAEMON"
    curl -fsSL -o "upstream/console-$DUCK_DAEMON/index.html" "$RAW/mediad/webclient/index.html"
    curl -fsSL -o "upstream/console-$DUCK_DAEMON/ipc-lib.rs" "$RAW/duck-ipc-proto/src/lib.rs"
fi
echo "ok: $(ls upstream | tr '\n' ' ')"
