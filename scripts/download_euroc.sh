#!/usr/bin/env bash
# Download EuRoC MAV (ASL format, with images) from the ETH Research Collection
# (handle 20.500.11850/690084, DSpace 7 REST API; sizes and MD5 taken from the
# API's bitstream metadata on 2026-11-27). Parallel ranged download, MD5 verified.
set -euo pipefail
D="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$D/../data/raw" && cd "$D/../data/raw"
API=https://www.research-collection.ethz.ch/server/api/core/bitstreams
WANT=" ${*:-machine_hall.zip vicon_room1.zip vicon_room2.zip} "
while read -r name id size md5; do
  case "$WANT" in *" $name "*) ;; *) continue;; esac
  grep -q "^$name: OK" MD5_VERIFIED.txt 2>/dev/null && continue
  python3 "$D/pdownload.py" "$API/$id/content" "$name" "$size" "$md5" | tee -a MD5_VERIFIED.txt
done <<'L'
vicon_room1.zip 02ecda9a-298f-498b-970c-b7c44334d880 6042263426 5ce06b405827e453a82523d3ca9c2fd0
machine_hall.zip 7b2419c1-62b5-4714-b7f8-485e5fe3e5fe 12683729426 363f5c2502b469cdd97ef85997714806
vicon_room2.zip ea12bc01-3677-4b4c-853d-87c7870b8c44 6013384949 c6347f4e0476aaa9a43a919c163c49c5
L
