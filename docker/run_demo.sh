#!/bin/bash
# Runs MAD-ICP on the sequences of Table II found under $DATA_DIR and compares the RPE.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
DATA_DIR=${DATA_DIR:-/data}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
SEQS=${SEQS:-lab quad_easy 05 00}
MODES=${MODES:-full}
KF=${NUM_KEYFRAMES:-16}
CORES=${NUM_CORES:-2}
TAG=${TAG:-}
export OMP_WAIT_POLICY=${OMP_WAIT_POLICY:-passive}
runner=/opt/mad_icp_build/apps/cpp_runners/bin_runner
conf=$here/../mad_icp/configurations
ran=0 failed=0

for seq in $SEQS; do
  case $seq in
    lab)       dir=$DATA_DIR/hilti; dataset=hilti_2021; topic=/os_cloud_node/points; paper=0.76
               gt=$dir/LAB_Survey_2_imu.txt ;;
    quad_easy) dir=$DATA_DIR/newer_college/quad_easy; dataset=newer_college_os0; topic=/os_cloud_node/points; paper=2.64
               gt=$(find "$dir" -name '*.tum' 2>/dev/null | head -1 || true) ;;
    05)        dir=$DATA_DIR/kitti/sequences/05/velodyne; dataset=kitti; topic=; paper=0.48; gt=$DATA_DIR/kitti/poses/05.txt ;;
    00)        dir=$DATA_DIR/kitti/sequences/00/velodyne; dataset=kitti; topic=; paper=0.73; gt=$DATA_DIR/kitti/poses/00.txt ;;
    *) echo "unknown sequence $seq"; exit 2 ;;
  esac
  if [ ! -d "$dir" ] || [ ! -f "$gt" ]; then echo "[demo] $seq: no data, skipped"; continue; fi

  eval_args=()
  if [ -n "$topic" ]; then
    stamps=$OUT_DIR/$seq.stamps
    [ -s "$stamps" ] || python3 "$here/bag_stamps.py" "$dir" "$topic" "$stamps"
    eval_args=(--stamps "$stamps" --short)
  fi

  for mode in $MODES; do
    name=${seq}_${mode}${TAG}
    out=$OUT_DIR/$name; mkdir -p "$out"
    echo "[demo] $name: start $(date +%T), load $(cut -d' ' -f1-3 /proc/loadavg), keyframes $KF, threads $CORES"
    SECONDS=0 status=0
    if [ "$dataset" = kitti ]; then
      flags=(); [ "$mode" = realtime ] && flags=(-realtime)
      "$runner" -data_path "$dir" -estimate_path "$out" -dataset_config "$conf/datasets/kitti.cfg" \
        -mad_icp_config "$conf/default.cfg" -num_cores "$CORES" -num_keyframes "$KF" -kitti "${flags[@]}" > "$out/log.txt" 2>&1 || status=$?
    else
      flags=(); [ "$mode" = realtime ] && flags=(--realtime)
      mad_icp --data-path "$dir" --estimate-path "$out" --dataset-config "$dataset" \
        --num-cores "$CORES" --num-keyframes "$KF" --noviz "${flags[@]}" > "$out/log.txt" 2>&1 || status=$?
    fi
    echo "[demo] $name: end $(date +%T), $SECONDS s, load $(cut -d' ' -f1-3 /proc/loadavg)"
    ran=$((ran + 1))
    if [ "$status" != 0 ]; then
      echo "[demo] $name: the runner ended with exit code $status after $(wc -l < "$out/estimate.txt") poses"
      failed=$((failed + 1)); continue
    fi
    paper_args=(); [ "$mode" = full ] && paper_args=(--paper "$paper")
    line=$(python3 "$here/evaluate.py" "$name" "$out/estimate.txt" "$gt" "${eval_args[@]}" "${paper_args[@]}" \
      --log "$out/log.txt" --json "$OUT_DIR/results.jsonl")
    echo "$line"
    if grep -q ' FAIL' <<< "$line"; then failed=$((failed + 1)); fi
    if [ "$seq" = quad_easy ]; then
      # For information, no limit: other ways to pair scans and ground truth (see REPLICATION_LOG.md)
      python3 "$here/evaluate.py" "${name}_paired_by_line" "$out/estimate.txt" "$gt" --by-line --short | sed -n 1p
      python3 "$here/evaluate.py" "${name}_ground_truth_0.05s_later" "$out/estimate.txt" "$gt" "${eval_args[@]}" --offset 0.05 | sed -n 1p
    fi
  done
done

if [ "$ran" = 0 ]; then exec python3 "$here/self_check.py"; fi
if [ "$failed" = 0 ]; then echo "[demo] RESULT: PASS ($ran runs)"; else echo "[demo] RESULT: FAIL ($failed of $ran runs)"; exit 1; fi
