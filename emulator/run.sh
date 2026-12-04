#!/usr/bin/env bash
# Build the pattern emulator (only what changed) and run it.
# Any arguments go to the emulator, e.g.  ./emulator/run.sh plasma --clock
#
# Builds into ~/.cache rather than the project folder: much faster than
# building on the Windows drive from WSL, and keeps build files out of
# Google Drive.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
build="${CLOCK_EMULATOR_BUILD:-$HOME/.cache/ultimate-clock-emulator}"

cmake -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=RelWithDebInfo > /dev/null
cmake --build "$build" --parallel "$(nproc)"

exec "$build/clock-emulator" "$@"
