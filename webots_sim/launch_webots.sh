#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec webots "$SCRIPT_DIR/worlds/scara_world.wbt" "$@"
