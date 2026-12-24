#!/bin/sh
# Build the AI-64 R5F listener ELF. Usage: ./build.sh [mb-trigger]
# The ELF is loaded by U-Boot (rproc load/start) into R5FSS1 core0; it is not committed.
set -e
cd "$(dirname "$0")"
rustup target add armv7r-none-eabi >/dev/null 2>&1 || true
if [ "${1:-}" = mb-trigger ]; then
    cargo build --release --features mb-trigger
else
    cargo build --release
fi
echo "target/armv7r-none-eabi/release/ai64-r5-reset"
