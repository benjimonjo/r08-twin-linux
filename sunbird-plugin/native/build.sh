#!/bin/sh
# Builds the Sunbird capture library, and a copy of sunbird-plugin/r08-twin-capture.js that loads exactly it: its
# release URL and SHA-256 filled in.
#
# usage: sunbird-plugin/native/build.sh [out-dir]       (default: target/native/out)
#
# The URL is where the GitHub release of this version keeps the library. Sunbird downloads it from there only when it
# has no copy yet, so a build that was never released can be tried by giving Sunbird the copy first (printed below).
set -eu

root=$(cd "$(dirname "$0")/../.." && pwd)
out=${1:-$root/target/native/out}
version=$(sed -n 's/^version = "\(.*\)"/\1/p' "$root/Cargo.toml" | head -n 1)
library=r08-twin-capture-linux-x86_64.so
url="https://github.com/benjimonjo/r08-twin-linux/releases/download/v$version/$library"

CARGO_TARGET_DIR="$root/target/native" cargo build --release --locked -j "${JOBS:-4}" \
    --manifest-path "$root/sunbird-plugin/native/Cargo.toml"
mkdir -p "$out"
cp "$root/target/native/release/libr08_twin_capture.so" "$out/$library"
sha=$(sha256sum "$out/$library" | cut -d ' ' -f 1)

sed -e "s|^    url: \"\",\$|    url: \"$url\",|" -e "s|^    sha256: \"\",\$|    sha256: \"$sha\",|" \
    "$root/sunbird-plugin/r08-twin-capture.js" >"$out/r08-twin-capture.js"
if ! grep -q "sha256: \"$sha\"" "$out/r08-twin-capture.js" || ! grep -q "url: \"$url\"" "$out/r08-twin-capture.js"; then
    echo "r08-twin-capture.js has no empty url and sha256 lines to fill in" >&2
    exit 1
fi

echo "Built $out/$library"
echo "  SHA-256 $sha"
echo "and $out/r08-twin-capture.js, which loads it."
echo
echo "To try it before it is released, give Sunbird its copy, then install the .js from a file in Sunbird's settings:"
# Spelled out, so that it can be pasted into any shell (fish has no ${...:-...}).
echo "  cp '$out/$library' '${XDG_DATA_HOME:-$HOME/.local/share}/discord-phoenix/sunbird/native/$sha.so'"
