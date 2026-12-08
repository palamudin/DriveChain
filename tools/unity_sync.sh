#!/bin/bash
# Copy the native DriveChain core and the car files into the Unity URP project (unity-urp/).
#   Linux:   make build/libdrivechain.so && tools/unity_sync.sh
#   Windows: tools/build_windows.sh (or any build that leaves build/win64/drivechain.dll) && tools/unity_sync.sh
# On Windows without bash: copy build\win64\drivechain.dll to unity-urp\Assets\Plugins\x86_64\ and cars\*.ini to
# unity-urp\Assets\StreamingAssets\cars\ by hand.
set -euo pipefail
cd "$(dirname "$0")/.."
DST=unity-urp/Assets
mkdir -p "$DST/Plugins/x86_64" "$DST/StreamingAssets/cars"
n=0
for f in build/libdrivechain.so build/win64/drivechain.dll build/libdrivechain.dylib; do
  if [ -f "$f" ]; then cp "$f" "$DST/Plugins/x86_64/"; echo "copied $f"; n=$((n+1)); fi
done
cp cars/*.ini "$DST/StreamingAssets/cars/"
echo "copied cars/*.ini"
[ "$n" -gt 0 ] || echo "no native library found: build one first (make build/libdrivechain.so or tools/build_windows.sh)"
