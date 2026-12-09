#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

BUILD_PROFILE="${BARECONFIG_PROFILE:-release}"
CARGO_ARGS=(--manifest-path "$SCRIPT_DIR/Cargo.toml" -p bareconfig-gui --bin bareconfig)

if [[ "$BUILD_PROFILE" == "release" ]]; then
    CARGO_ARGS+=(--release)
fi

exec cargo run "${CARGO_ARGS[@]}" -- "$@"
