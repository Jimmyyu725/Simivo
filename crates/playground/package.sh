#!/bin/bash
# Build a self-contained, ad-hoc signed arm64 application with no installed services.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
dest="${1:?usage: package.sh NEW_DIRECTORY}"
[[ "$(uname -sm)" == "Darwin arm64" ]] || { echo "arm64 macOS required" >&2; exit 1; }
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
[[ "$(rustc -Vv)" == *"host: aarch64-apple-darwin"* ]] || exit 1
mkdir "$dest"
dest="$(cd "$dest" && pwd)"
app="$dest/Simivo Playground.app"
mac="$app/Contents/MacOS"
res="$app/Contents/Resources"
mkdir -p "$res" "$mac" "$dest/Playground.iconset"
export MACOSX_DEPLOYMENT_TARGET=14.0
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$root/target/playground-build}"
export CARGO_BUILD_JOBS="${CARGO_BUILD_JOBS:-4}"
cache="$CARGO_TARGET_DIR/swift-cache"
mkdir -p "$cache"
cd "$root"
cargo build --release --locked -p simivo-playground
cp "$CARGO_TARGET_DIR/release/simivo-playground" "$mac/"
xcrun -sdk macosx metal -std=metal3.1 -mmacosx-version-min=14.0 -c "$here/mac/Map.metal" -o "$dest/Map.air"
xcrun -sdk macosx metallib "$dest/Map.air" -o "$res/Map.metallib"
swiftc -swift-version 5 -target arm64-apple-macos14.0 -module-cache-path "$cache" \
    -O -whole-module-optimization "$here"/mac/*.swift -o "$mac/SimivoPlayground"
cp "$here/mac/icon.swift.in" "$dest/icon.swift"
swift -module-cache-path "$cache" "$dest/icon.swift" "$dest/Playground.iconset"
iconutil -c icns "$dest/Playground.iconset" -o "$res/Playground.icns"
cp "$here/mac/Info.plist" "$app/Contents/"
rev="${SIMIVO_SOURCE:-$(git -C "$root" rev-parse HEAD)}"
/usr/bin/plutil -replace SimivoSource -string "$rev" "$app/Contents/Info.plist"
plutil -lint "$app/Contents/Info.plist"
for binary in "$mac/SimivoPlayground" "$mac/simivo-playground"; do
    [[ "$(lipo -archs "$binary")" == arm64 ]]
    codesign --force --sign - --timestamp=none "$binary"
    file "$binary"
done
codesign --force --sign - --timestamp=none "$app"
codesign --verify --deep --strict --verbose=2 "$app"
(cd "$dest" && find 'Simivo Playground.app' -type f -print0 | xargs -0 shasum -a 256 > SHA256SUMS)
echo "$app"
