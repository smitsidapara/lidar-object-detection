#!/usr/bin/env bash
# Downloads KITTI drives into data/, several at once. Keeps only the LiDAR scans and the labels.
#
#   tools/download_drives.sh 0005 0009
#   CAMERA=1 tools/download_drives.sh 0051     also keeps the camera images, for tools/make_demo.py
set -euo pipefail
cd "$(dirname "$0")/.."
DAY=2011_09_26
URL=https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data

fetch() {
  local name=${DAY}_drive_$1 folder=data/$DAY/${DAY}_drive_$1_sync
  if [[ -f $folder/.complete && ( -z ${CAMERA:-} || -d $folder/image_02 ) ]]; then echo "$1: already there"; return; fi
  local temp
  temp=$(mktemp -d "data/download_$1_XXXX")
  curl -fsS --retry 3 -o "$temp/scans.zip" "$URL/$name/${name}_sync.zip"
  curl -fsS --retry 3 -o "$temp/labels.zip" "$URL/$name/${name}_tracklets.zip"
  unzip -qo "$temp/scans.zip" "*/velodyne_points/*" -d data
  unzip -qo "$temp/labels.zip" -d data
  if [[ -n ${CAMERA:-} ]]; then
    unzip -qo "$temp/scans.zip" "*/image_02/*" -d data
    curl -fsS --retry 3 -o "$temp/calib.zip" "$URL/${DAY}_calib.zip"
    unzip -qo "$temp/calib.zip" -d data
    rm "$temp/calib.zip"
  fi
  rm "$temp/scans.zip" "$temp/labels.zip"
  rmdir "$temp"
  touch "$folder/.complete"
  echo "$1: $(ls "$folder/velodyne_points/data" | wc -l) scans"
}

[[ $# -gt 0 ]] || { echo "Usage: tools/download_drives.sh <drive number>..."; exit 2; }
mkdir -p data
jobs=()
for drive in "$@"; do fetch "$drive" & jobs+=($!); done
for job in "${jobs[@]}"; do wait "$job"; done
