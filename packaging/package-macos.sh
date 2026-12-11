#!/bin/sh
# Make R08 Twin.app from the two release builds, as one program for Apple silicon and Intel Macs, and zip it into
# dist/R08_Twin-LABEL-macos.zip. Run on a Mac, after:
#
#   cargo build --release --locked --features bundled-sdl --target aarch64-apple-darwin
#   cargo build --release --locked --features bundled-sdl --target x86_64-apple-darwin
#
# Usage: packaging/package-macos.sh LABEL     LABEL is a tag such as v0.1.4, or a commit for test builds.
# The app is signed ad hoc only: on first start macOS asks to allow it in System Settings › Privacy & Security.
set -eu

label=${1:?usage: packaging/package-macos.sh LABEL}
cd "$(dirname "$0")/.."
version=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -n 1)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
app="$work/R08 Twin.app"
mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources" dist

lipo -create -output "$app/Contents/MacOS/r08-twin" \
    target/aarch64-apple-darwin/release/r08-twin target/x86_64-apple-darwin/release/r08-twin

# The icon, at every size macOS asks for.
set_dir="$work/r08-twin.iconset"
mkdir "$set_dir"
for s in 16 32 128 256; do
    sips -z $s $s assets/logo/r08-twin.png --out "$set_dir/icon_${s}x${s}.png" >/dev/null
    d=$((s * 2))
    sips -z $d $d assets/logo/r08-twin.png --out "$set_dir/icon_${s}x${s}@2x.png" >/dev/null
done
iconutil -c icns "$set_dir" -o "$app/Contents/Resources/r08-twin.icns"

cat >"$app/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleName</key><string>R08 Twin</string>
    <key>CFBundleDisplayName</key><string>R08 Twin</string>
    <key>CFBundleIdentifier</key><string>io.github.benjimonjo.r08-twin</string>
    <key>CFBundleExecutable</key><string>r08-twin</string>
    <key>CFBundleIconFile</key><string>r08-twin</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>$version</string>
    <key>CFBundleVersion</key><string>$version</string>
    <key>LSMinimumSystemVersion</key><string>11.0</string>
    <key>NSHighResolutionCapable</key><true/>
    <key>NSScreenCaptureUsageDescription</key>
    <string>R08 Twin reads the robot's number table from the window that shows the stream.</string>
</dict>
</plist>
EOF

cp README.md LICENSE "$app/Contents/Resources/"
cp assets/fonts/LICENSE "$app/Contents/Resources/LICENSE-DejaVu-font"
cp -R equicord-plugin "$app/Contents/Resources/"
mkdir -p "$app/Contents/Resources/sunbird-plugin"
cp sunbird-plugin/r08-twin.js sunbird-plugin/README.md "$app/Contents/Resources/sunbird-plugin/"
codesign --force --deep --sign - "$app"
ditto -c -k --keepParent "$app" "dist/R08_Twin-$label-macos.zip"
echo "dist/R08_Twin-$label-macos.zip"
