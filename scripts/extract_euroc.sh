#!/usr/bin/env bash
# Extract the ASL-format inner zips (not the ROS1 .bag copies) to data/euroc/<SEQ>/mav0 and record SHA256.
set -euo pipefail
R="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$R/data/euroc"
for outer in "$R"/data/raw/*.zip; do
  for inner in $(unzip -Z1 "$outer" | grep -E '/[A-Z0-9_a-z]+/[A-Z0-9_a-z]+\.zip$'); do
    seq=$(basename "$inner" .zip)
    [ -f "$R/data/euroc/$seq/mav0/imu0/data.csv" ] && continue
    unzip -o -q -j "$outer" "$inner" -d "$R/data/euroc/_tmp"
    (cd "$R/data/euroc/_tmp" && sha256sum "$seq.zip" >> "$R/data/euroc/SHA256SUMS")
    mkdir -p "$R/data/euroc/$seq" && unzip -o -q "$R/data/euroc/_tmp/$seq.zip" -d "$R/data/euroc/$seq"
    rm -f "$R/data/euroc/_tmp/$seq.zip"; echo "extracted $seq"
  done
done
