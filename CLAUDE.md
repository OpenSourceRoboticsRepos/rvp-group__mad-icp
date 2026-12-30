# CLAUDE.md

## What this is

MAD-ICP (Ferrari, Di Giammarino, Brizi, Grisetti, IEEE RA-L 2024): LiDAR odometry that matches
the leaves of a PCA-based kd-tree of the current scan against a forest of kd-trees (the last
`num_keyframes` keyframes) with a point-to-plane error. A keyframe is added when fewer than `p_th`
of the leaves match; the frame with the lowest pose uncertainty is chosen.

## Build

```bash
pip install .                                                   # Python package, command `mad_icp`
cmake -S mad_icp -B build -DCOMPILE_CPP_APPS=ON && cmake --build build -j2   # C++ `bin_runner`
```

`pyproject.toml` uses `cmake.verbose`, which scikit-build-core >= 1.0 rejects (0.10 to 0.12 only warn): constrain it to
0.9.x (the Dockerfile does this with `PIP_CONSTRAINT`). The C++ runner needs a system yaml-cpp.

## Run

```bash
mad_icp --data-path <bags or .bin folder> --estimate-path <out> --dataset-config hilti_2021 \
        --num-cores 16 --num-keyframes 16 --noviz [--realtime]
bin_runner -data_path <velodyne> -estimate_path <out> -dataset_config mad_icp/configurations/datasets/kitti.cfg \
        -mad_icp_config mad_icp/configurations/default.cfg -num_cores 16 -num_keyframes 16 -kitti [-realtime]
```

Both write `<out>/estimate.txt`, KITTI format, already in the frame of the ground truth
(`lidar_to_base` of the dataset configuration). `--realtime` stops the ICP iterations when the scan
period minus 5 ms is used up, so the result then depends on CPU speed and load; it is off by default.
Known problem in that mode: `matched_` (`mad_tree.h`) has no initial value and `pipeline.cpp` clears it
only before the 15th iteration, so when the loop stops earlier the share of matched leaves is wrong and
keyframes are added too late; after a loss of tracking `best_frame` can be null (segmentation fault).

## Architecture

- `mad_icp/src/tools/mad_tree.*`: kd-tree; `lie_algebra.h`, `frame.h`.
- `mad_icp/src/odometry/pipeline.*`: deskew, prediction, ICP loop (15 iterations), keyframe choice.
- `mad_icp/src/odometry/mad_icp.*`: linear system, one OpenMP thread per keyframe tree.
- `mad_icp/src/odometry/vel_estimator.*`: smoothed velocity.
- `mad_icp/src/pybind`: Python modules; `mad_icp/apps`: runners and readers.
- `mad_icp/configurations`: sensor and algorithm parameters.

## Docker (replication)

```bash
docker build -t mad-icp:demo .
docker run --rm mad-icp:demo                                    # synthetic self-check, no data
docker run --rm -v <data>:/data:ro -v <out>:/out -e OUT_DIR=/out mad-icp:demo    # Table II sequences
```

- `docker/run_demo.sh`: runs the sequences found under `/data` (layout in the Dockerfile header),
  `SEQS`, `MODES` (`full`, `realtime`, `kiss`), `NUM_KEYFRAMES`, `NUM_CORES`.
- `docker/evaluate.py`: KITTI relative pose error; `docker/bag_stamps.py`: scan stamps of a bag.
- `docker/run_kiss.py`: KISS-ICP 0.4.0 baseline; `docker/self_check.py`: check without data.
- `docker/fetch_hilti_lab.sh`: downloads Hilti 2021 LAB_Survey_2 (8.9 GB).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/rvp-group__mad-icp:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/rvp-group__mad-icp:demo osrr/rvp-group__mad-icp:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
