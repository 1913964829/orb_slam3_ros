#!/usr/bin/env bash
set -euo pipefail

data_root=${1:-/home/orbslam3_regression_data}
repo=/home/orbslam3_ws/src/orb_slam3_ros
mkdir -p "$data_root/archives"

download_and_extract() {
  name=$1
  url=$2
  archive="$data_root/archives/${name}.tgz"
  dataset="$data_root/$name"

  if [[ ! -f "$archive" && ! -d "$dataset" ]]; then
    curl --fail --location --retry 3 --continue-at - \
      --output "$archive" "$url"
  fi

  if [[ ! -d "$dataset" ]]; then
    tar -xzf "$archive" -C "$data_root"
  fi

  test -f "$dataset/rgb.txt"
  test -f "$dataset/depth.txt"
  test -f "$dataset/groundtruth.txt"

  python3 "$repo/tools/tum_associate.py" \
    "$dataset/rgb.txt" \
    "$dataset/depth.txt" \
    "$dataset/associations.txt"

  if [[ -f "$archive" ]]; then
    sha256sum "$archive" > "$archive.sha256"
    rm -f "$archive"
  fi
}

download_and_extract \
  rgbd_dataset_freiburg1_xyz \
  https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_xyz.tgz

download_and_extract \
  rgbd_dataset_freiburg1_desk \
  https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_desk.tgz

du -sh "$data_root"/*
