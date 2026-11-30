#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

if [[ -f "$WORKSPACE_DIR/Cargo.toml" ]] && grep -q '"bareConfig"' "$WORKSPACE_DIR/Cargo.toml"; then
    MANIFEST="$WORKSPACE_DIR/Cargo.toml"
else
    MANIFEST="$SCRIPT_DIR/Cargo.toml"
fi

BUILD_PROFILE="${BARECONFIG_PROFILE:-release}"
CARGO_ARGS=(--manifest-path "$MANIFEST" -p bareconfig)

if [[ "$BUILD_PROFILE" == "release" ]]; then
    CARGO_ARGS+=(--release)
fi

exec cargo run "${CARGO_ARGS[@]}" -- "$@"
