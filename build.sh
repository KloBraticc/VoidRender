#!/bin/sh
set -e
root="$(cd "$(dirname "$0")" && pwd)"
build="${BUILD_DIR:-$root/build/linux}"
cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --parallel
case "$(uname -s)" in
  Darwin) dest="$root/prebuilt/macos"; lib="libvoidrender.dylib" ;;
  *) dest="$root/prebuilt/linux-x64"; lib="libvoidrender.so" ;;
esac
mkdir -p "$dest"
cp "$build/$lib" "$dest/$lib"
echo "built $dest/$lib"
