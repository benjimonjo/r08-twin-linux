#!/bin/sh
# Copy the plugin into an Equicord source folder and build it.
# Usage: equicord-plugin/install.sh [EQUICORD_FOLDER]   (default: ~/Equicord)
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
equicord=${1:-"$HOME/Equicord"}

if [ ! -f "$equicord/scripts/build/build.mjs" ]; then
    echo "$equicord is not an Equicord source folder." >&2
    echo "Get one with: git clone https://github.com/Equicord/Equicord \"$equicord\"" >&2
    exit 1
fi
command -v pnpm >/dev/null || { echo "pnpm is missing." >&2; exit 1; }

target=$equicord/src/userplugins/r08Twin
mkdir -p "$target"
cp "$here"/r08Twin/* "$target/"
cd "$equicord"
[ -d node_modules ] || pnpm install --frozen-lockfile
pnpm build

echo
echo "Built. If Discord does not use this folder yet, run \"pnpm inject\" in $equicord."
echo "Then restart Discord completely and enable R08Twin under Equicord > Plugins."
