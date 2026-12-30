#!/bin/bash
# Hilti SLAM Challenge 2021, sequence LAB_Survey_2 (8.9 GB, public, no account), with resume.
# Usage: docker/fetch_hilti_lab.sh <data>/hilti
set -euo pipefail
dir=${1:?usage: fetch_hilti_lab.sh <folder>}
base=https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2021/resolve/main
mkdir -p "$dir"
curl -fSL --retry 10 -C - -o "$dir/LAB_Survey_2_imu.txt" "$base/ground_truth/LAB_Survey_2_imu.txt"
curl -fSL --retry 10 -C - -o "$dir/LAB_Survey_2.bag" "$base/rosbags/LAB_Survey_2.bag"
echo "0741eafa504743fb294ebc6eb4464ac87c195adca2a11a68b1f79abf2d18da89  $dir/LAB_Survey_2.bag" | sha256sum -c
