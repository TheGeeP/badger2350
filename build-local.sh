#!/usr/bin/env bash
# Local firmware build, reusing upstream's CI functions from ci/micropython.sh.
#   ./build-local.sh          configure (first run fetches deps) + build
#   ./build-local.sh clean    wipe the build dir (keeps fetched deps)
# Output: ../.build/badger.uf2
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_ROOT="$(realpath "$PROJECT_ROOT/..")/.build"
TOOLCHAIN="$HOME/.local/opt/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi/bin"

export PATH="$TOOLCHAIN:$PATH"
export CI_USE_ENV=1 CI_PROJECT_ROOT="$PROJECT_ROOT" CI_BUILD_ROOT="$BUILD_ROOT"
export CI_RELEASE_FILENAME=badger
export GITHUB_ENV=/dev/null   # CI helpers append to this; locally we don't care

mkdir -p "$BUILD_ROOT"
cd "$BUILD_ROOT"

# The CI script isn't written for `set -u`.
set +u
# shellcheck source=ci/micropython.sh
source "$PROJECT_ROOT/ci/micropython.sh"

if [ "${1:-}" = "clean" ]; then
    rm -rf "$BUILD_ROOT/build-$BOARD"
    exit 0
fi

# One-time: Python venv and the upstream dependencies (micropython, pimoroni-pico, picovector, tools).
if [ ! -d "$BUILD_ROOT/venv" ]; then
    python3 -m venv "$BUILD_ROOT/venv"
fi
source "$BUILD_ROOT/venv/bin/activate"

if [ ! -d "$BUILD_ROOT/micropython" ]; then
    ci_prepare_all
fi
if [ ! -f "$BUILD_ROOT/venv/.deps-ok" ]; then
    # littlefs-python has no Python 3.14 wheel: needs python3-dev to compile.
    ci_python_prepare && touch "$BUILD_ROOT/venv/.deps-ok"
fi

if [ ! -f "$BUILD_ROOT/build-$BOARD/CMakeCache.txt" ]; then
    ci_cmake_configure
fi

# Editor support: clangd (Zed, VS Code...) reads compile_commands.json to find headers.
if ! grep -q 'CMAKE_EXPORT_COMPILE_COMMANDS:BOOL=ON' "$BUILD_ROOT/build-$BOARD/CMakeCache.txt"; then
    cmake -DCMAKE_EXPORT_COMPILE_COMMANDS=ON "$BUILD_ROOT/build-$BOARD" > /dev/null
fi
ln -sf "$BUILD_ROOT/build-$BOARD/compile_commands.json" "$PROJECT_ROOT/compile_commands.json"

# CI builds with -j 2; build with every core first, so ci_cmake_build
# finds nothing left to compile and just copies the .uf2 out.
ci_genversion
cmake --build "$BUILD_ROOT/build-$BOARD" -j "$(nproc)"
ci_cmake_build
ls -la "$BUILD_ROOT"/badger*.uf2
