---
venue: RAL
year: 2024
repo: rvp-group__mad-icp
url: https://github.com/rvp-group/mad-icp
commit: cb47d83
paper: "MAD-ICP: It Is All About Matching Data – Robust and Informed LiDAR Odometry"
languages: C++, Python
ros: none (reads ROS 1/2 bags)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/evaluate.py, docker/bag_stamps.py, docker/run_kiss.py, docker/self_check.py, docker/fetch_hilti_lab.sh
base_image: ubuntu:22.04
gpu_required: "no"
data: "Hilti 2021 LAB_Survey_2 (8.9 GB, public download); Newer College quad easy (10.8 GB) and KITTI odometry 00 and 05 (13.5 GB) were already available locally; none is bundled"
demo: "runs the authors' runners on complete sequences of Table II and compares the KITTI relative pose error with the paper; without data a synthetic self-check"
run_command: "docker build -t mad-icp:demo . && docker run --rm --cpus=2 --memory=24g -v <data>:/data:ro -v <out>:/out -e OUT_DIR=/out mad-icp:demo"
result: success
result_detail: "Table II, RPE ours / paper: KITTI 00 0.731 / 0.73, KITTI 05 0.490 / 0.48, Newer College quad easy 1.375 / 2.64 (2.639 when poses are paired by line number instead of time), Hilti lab 0.494 / 0.76; 4 of 36 sequences run; realtime mode with 16 keyframes on 2 CPUs loses track and crashes on KITTI (0.484 on 05 with a two-line fix)"
fixes: "scikit-build-core pinned to 0.9.10 (pip install . fails with 1.0 or newer); yaml-cpp from apt for the C++ runner; Python packages pinned; own evaluator, because the repository has none"
image_size: 2.5 GB
build_minutes: 6
work_minutes: 215
date: "2026-12-30"
---

## Summary

MAD-ICP estimates the motion of a LiDAR by matching each scan with kd-trees of earlier keyframes. The released code with
its default parameters gives **the KITTI values of Table II** (00: 0.731 %, paper 0.73; 05: 0.490 %, paper 0.48). On two sequences
with handheld sensors the error is **lower than in the paper** (Newer College quad easy 1.37 against 2.64, Hilti lab 0.49 against
0.76). For quad easy the published 2.64 comes back exactly (2.639) when estimate and ground truth are paired by line number instead of by
time; the ground truth starts three scans later than the bag. Only 4 of the 36 sequences of the table were run.

## Repository

- `mad_icp/src/tools/mad_tree.*`: kd-tree split along the principal axes; `src/odometry/pipeline.*`: prediction, 15 ICP iterations,
  choice of keyframes; `src/odometry/mad_icp.*`: linear system, one thread per keyframe tree.
- `mad_icp/apps/mad_icp.py` (command `mad_icp`: bags or `.bin`) and `apps/cpp_runners/bin_runner.cpp` (`.bin`, flag `-kitti`).
- `mad_icp/configurations`: one parameter set for all data and one file per sensor. They hold the values of Section IV-A of the paper.
- No evaluation script. In issue #9 the authors name the KITTI odometry development kit.

## Steps

1. **Criterion**, written before the first build and not changed (kept in a separate file): KITTI relative pose
   error (translation, %) of the column "Ours" of Table II. Limit per sequence: 0.10 points or 15 % of the paper's value, whichever is larger. A lower
   error than that interval counts as a pass but must be named. Lengths as in Section IV-B: 100 to 800 m for KITTI, 10 to 80 m for the other two.
2. **Data.** KITTI 00 and 05 and the original quad easy bag were available locally. `LAB_Survey_2` was downloaded from the Hugging Face page of Hilti
   (no account; checksum verified). The Newer College and MulRan pages use a request form, so their other sequences (among them "stairs", the
   strongest case of the paper) were not fetched. "drone" (5.3 GB) would have exceeded the download limit of this replication (10 GB).
3. **Build.** `pip install .` stops with `ERROR: Use build.verbose instead of cmake.verbose for scikit-build-core >= 0.10`. The
   image sets scikit-build-core 0.9.10 through `PIP_CONSTRAINT`. The C++ runner uses yaml-cpp from apt (see Observations).
4. **Settings.** Default parameters, `num_keyframes=16` as the README says for the experiments, real-time limit off (the default). The paper
   used 16 threads, here 2; on the lab sequence 2 and 16 threads give the same error to three decimals, and a repeated run is identical.
5. **Evaluator.** `docker/evaluate.py` is ours. On the KITTI trajectories it agrees with the KITTI metric of the kiss-icp package to six
   decimals. For the bags the ground truth is taken at the time stamp of each scan.
6. **First version of our self-check was wrong**: it printed PASS with invalid (NaN) poses. Corrected before the final image; the
   sequence results do not depend on it.

## Result

Real-time limit off, 16 keyframes, 2 CPUs, complete sequences:

| Sequence | Scans | RPE ours (%) | RPE paper (%) | Limit | ATE ours (m) | ms per scan |
| --- | --- | --- | --- | --- | --- | --- |
| KITTI 00 | 4541 | 0.731 | 0.73 | 0.62 to 0.84 | 5.08 | 281 |
| KITTI 05 | 2761 | 0.490 | 0.48 | 0.38 to 0.58 | 2.37 | 326 |
| Newer College quad easy | 1991 | 1.375 | 2.64 | 2.24 to 3.04, lower counts | 0.086 | 351 |
| Hilti lab | 1357 | 0.494 | 0.76 | 0.65 to 0.87, lower counts | 0.034 | 39 to 68 |

So KITTI is inside the interval, and the other two pass only because lower errors count.

**Why quad easy differs.** The bag has 1991 scans and the ground truth 1988 poses; the first three scans have no pose. Pairing line by line
(first pose with first scan, a shift of 0.3 s) gives the numbers of the paper for two independent methods:

| Quad easy | paired by time | paired by line | paper |
| --- | --- | --- | --- |
| MAD-ICP | 1.375 | 2.639 | 2.64 |
| KISS-ICP 0.4.0 | 1.367 | 2.636 | 2.64 |

The KITTI development kit, which the authors use (issue #9), reads pose files without time stamps, so this pairing would be easy to
get. Whether it happened in the paper, and in its other Newer College sequences, only the authors can say.

**Hilti lab.** The path is 40 m, so only the lengths 10, 20 and 30 m exist (193 pairs), and the number depends on the pairing: shifting
the ground truth by a few hundredths of a second gives 0.45 to 0.74. The cause of 0.76 was not found.

**Baseline** KISS-ICP 0.4.0 (default parameters, deskewing off, same range limits), ours / paper: KITTI 00 0.534 / 0.51, KITTI 05 0.298 / 0.30,
quad easy 1.367 / 2.64, lab 0.884 / 2.13. The order of the paper holds: KISS-ICP is better on KITTI, equal on quad easy, worse
in the lab. F-LOAM, MULLS and CT-ICP were not run.

**Real-time limit** (`-realtime`, 95 ms per scan at 10 Hz). Two CPUs of a shared computer with a load of 5 to 15 from other jobs:

| Sequence | limit off, 16 keyframes | limit on, 16 keyframes, 16 threads | limit on, 2 keyframes, 2 threads |
| --- | --- | --- | --- |
| Hilti lab | 0.494 | 0.493 (48 ms) | 0.496 (46 ms) |
| quad easy | 1.375 | 1.404 (86 ms) | 1.327 (88 ms) |
| KITTI 05 | 0.490 | crash, 3 of 3 runs (after 937, 581 and 910 scans) | 0.597 (75 ms) |
| KITTI 00 | 0.731 | crash, 1 of 1 run (after 658 scans) | 0.788 (70 ms) |

The 16-keyframe column is not a test of the paper's machine: it had 16 threads on 2 CPUs. The crash has a cause in the code, see below.

```
[eval] 05_full: RPE=0.490 % paper=0.48 tol=0.100 PASS
[eval] 00_full: RPE=0.731 % paper=0.73 tol=0.110 PASS
[eval] quad_easy_full: RPE=1.375 % paper=2.64 tol=0.396 PASS (better than the paper by more than the tolerance)
[eval] lab_full: RPE=0.494 % paper=0.76 tol=0.114 PASS (better than the paper by more than the tolerance)
```

## Observations for the authors

- **Real-time mode counts matched leaves wrongly.** `matched_` has no initial value (`mad_tree.h:92`) and is cleared only before the last
  of the 15 iterations (`pipeline.cpp:172`). When the time limit ends the loop earlier, it still holds the matches of all earlier iterations,
  the share of matched leaves is too high and new keyframes come too late. In the runs above the pose left the reference by more than 1 m between
  scans 420 and 460. With `matched_ = false` as initial value and the flag cleared in every iteration, the same command on the same loaded
  computer completes: KITTI 05 0.484 % and KITTI 00 0.772 % (one run each).
- **Null pointer after tracking is lost.** `best_frame` stays null when no frame has a weight below the maximum, and `pipeline.cpp:261` then
  reads it (backtrace taken with gdb on KITTI 05). A check before `keyframes_.push_back(best_frame)` would avoid the segmentation fault.
- **`pip install .` fails** with scikit-build-core 1.0 or newer (July 2026): `cmake.verbose` in `pyproject.toml` is now `build.verbose`.
  Versions 0.10 to 0.12 only print a warning.
- **yaml-cpp is not fetched** when it is missing. After a failed `find_package` the variable `yaml-cpp_FOUND` is defined (as false), so `if(NOT DEFINED
  yaml-cpp_FOUND)` skips the download, and `bin_runner` stops at `yaml-cpp/yaml.h: No such file or directory` (tested without the package).
- The KITTI configuration has the calibration of sequences 00 to 02 for all sequences. With its own calibration KITTI 05 gives 0.481 instead of 0.490.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/rvp-group__mad-icp.git
cd rvp-group__mad-icp
docker build -t mad-icp:demo .
docker run --rm mad-icp:demo                        # synthetic self-check, no data

docker/fetch_hilti_lab.sh <data>/hilti              # 8.9 GB, no account
mkdir -p <out> && chmod 777 <out>                   # absolute paths
docker run --rm --cpus=2 --memory=24g -v <data>:/data:ro -v <out>:/out -e OUT_DIR=/out mad-icp:demo
```

Layout of `<data>` for the other sequences: `newer_college/quad_easy/` with the original bag and its `.tum` ground truth, `kitti/sequences/{00,05}/velodyne`
and `kitti/poses/{00,05}.txt`. Add `-e MODES="full kiss"` for the baseline (not in the pull request branch), `-e MODES=realtime -e NUM_CORES=16` for the
time limit, `-e SEQS="05"` to choose sequences. On 2 CPUs the four sequences need about 75 minutes (the Hilti bag is compressed with bz2: about 8 minutes per reading).

## Limitations / notes

- 4 of the 36 sequences of Table II; averages, Table III (area under the curve) and Table I (ablation) were not computed. The
  comparison without the information-aware map update has no switch in the code.
- Run times are not comparable with Fig. 7: 2 CPUs of an i7-11700KF, shared with other jobs.
- In the secondary lab runs the bag was first rewritten without compression (same messages); the repeated error is identical.
- Containers ran with `--cpus=2 --memory=24g` and no GPU, builds with 2 jobs.
- KITTI, Newer College and Hilti data have their own licences; no data is in the repository or in the image.


## Reviewer note (main session, 2026-12-30)

- Computed the relative pose error again from the stored trajectories with a separate script: KITTI 00 0.731, KITTI 05 0.490, quad easy 1.375;
  KISS-ICP 0.534, 0.298 and 1.367; runs with the two-line fix 0.772 and 0.484. All equal to the values above. Table II was read from the page image.
- **Quad easy, pairing by line**: 2.640 for MAD-ICP and 2.636 for KISS-ICP (paper: 2.64 for both), so the explanation above is confirmed as far as our data
  can show it. In addition, the error is lowest, 0.90 and 0.88, when the estimate is one scan (0.1 s) earlier than in the pairing by time stamp. The time stamps of
  scans and ground truth may thus differ by up to one scan, and 1.375 is not a firm value of the accuracy either.
- **Hilti lab**: with the nearest ground-truth pose instead of the interpolated one the error is 0.594 (194 pairs), still below the paper's 0.76. The value depends on such details.
- The faults in `mad_tree.h:92`, `pipeline.cpp:172` and `pipeline.cpp:261` and the yaml-cpp condition were read in the source; the backtrace shows `best_frame = 0x0`.
- The result stays `success`: every complete sequence that was run meets the limit set before the first run. Two of the four meet it only because a lower error counts,
  and 32 sequences of the table, all averages and the real-time claim on the paper's hardware were not tested.

## Test of this branch (2026-12-30)

This branch is a smaller version of the files described above: the KISS-ICP baseline is left out, and the demo prints two more
values for quad easy, without a limit (paired by line, and with the ground truth 0.05 s later). The authors' files, the criterion and the
evaluation of the four sequences are unchanged. Tests with 2 CPUs and no GPU; complete sequences, 16 keyframes, 2 threads, real-time limit off:

```
[self-check] 100 synthetic scans, max position error 0.0076 m (limit 0.10 m)
[demo] RESULT: PASS (synthetic self-check only; mount /data for the paper's sequences)
[eval] 05_full: RPE=0.490 % paper=0.48 tol=0.100 PASS
[eval] quad_easy_full: RPE=1.375 % paper=2.64 tol=0.396 PASS (better than the paper by more than the tolerance)
[eval] quad_easy_full_paired_by_line: RPE=2.639 %
[eval] quad_easy_full_ground_truth_0.05s_later: RPE=0.902 %
[eval] lab_full: RPE=0.494 % paper=0.76 tol=0.114 PASS (better than the paper by more than the tolerance)
[demo] RESULT: PASS (3 runs)
```

**Time stamps of quad easy.** The ground truth used here is `gt-nc-quad-easy.tum` from the authors' MAD-BA repository. Its 1988 stamps are equal to the stamps
of the scans 4 to 1991 of the bag.

- The stamp of a scan message is the start of the scan: the times of the points go from 0 to 0.100 s after it (first five scans).
- We compared the rotation rate between consecutive poses with the gyroscope of the bag, for shifts of -0.3 to 0.3 s in steps of 0.01 s. The ground truth
  agrees best at -0.01 s (correlation 0.993), so it is the pose at the start of the scan. The estimates of MAD-ICP and KISS-ICP, both without
  deskewing, agree best at +0.07 s (0.963 and 0.981). A second IMU in the bag gives the same shifts.
- This explains why the error is lowest when the ground truth is taken a little later than the stamp:

| Ground truth taken at stamp + | -0.10 s | 0 | 0.05 s | 0.10 s | 0.15 s | 0.20 s | 0.30 s |
| --- | --- | --- | --- | --- | --- | --- | --- |
| MAD-ICP | 2.139 | 1.375 | 0.902 | 0.897 | 1.356 | 1.976 | 2.635 |
| KISS-ICP 0.4.0 | 2.137 | 1.367 | 0.886 | 0.874 | 1.353 | 1.983 | 2.632 |

Pairing by line is the same as a shift of three scans (2.639 and 2.636). We looked at these shifts after the comparison with the paper; the criterion uses only the time stamps.

**Real-time mode**, runs repeated on the same computer with less load (1.5 to 3.5). In `pipeline.cpp` the condition `if (icp_iteration == MAX_ICP_ITS - 1)` around the loop that
clears `matched_` was removed, and `matched_` got the initial value `false`. All runs with `-realtime` and complete sequences:

| Sequence, keyframes = threads | released code | with the change |
| --- | --- | --- |
| KITTI 05, 16 | segmentation fault after 911 scans | 0.490 |
| KITTI 00, 16 | segmentation fault after 2813 scans | 0.773 |
| KITTI 05, 2 | 0.597 (run above) | 0.594 |
| KITTI 00, 2 | 0.788 (run above) | 0.786 |

- Before the crash the released code had left the trajectory of the run without limit by more than 5 m (from scan 514 on KITTI 05, and from scan 600 on KITTI 00).
- With only a check for the null `best_frame` (return before the map update), the released code completes KITTI 05 without a crash, but the track is still lost (error 427 %).
- Without the real-time limit the change has no effect: the first 400 poses of KITTI 05 are equal to those of the released code within 1e-11.
- 16 threads on 2 CPUs reach the limit much more often than the 16 cores of the paper. We do not know if the fault ever appears there.

**Building with current versions** (clean Ubuntu 22.04 with CMake 3.22 and Ubuntu 24.04 with CMake 3.28, same results on both):

- `pip install .` and `pip install mad-icp` (0.0.10, only a source archive on PyPI) stop with scikit-build-core 1.2.1: `Use build.verbose instead of cmake.verbose for scikit-build-core >= 0.10`.
  In its source code this is a warning up to version 0.12.2 and an error from 1.0.0 (July 2026).
- With the line `cmake.verbose = false` removed, the package builds with scikit-build-core 1.2.1 and with 0.9.10. `build.verbose = false` also builds with 1.2.1.
- Without yaml-cpp in the system, `bin_runner` stops at `yaml-cpp/yaml.h: No such file or directory`. With `if(NOT yaml-cpp_FOUND)` in
  `mad_icp/apps/cpp_runners/CMakeLists.txt` version 0.8.0 is downloaded and `bin_runner` builds.

KITTI 00 with this branch, the KISS-ICP runs and the download script were not repeated.

## Reviewer note, pull request (2026-12-30)
Checked for the pull request: the results of the final test (KITTI 05 0.490, quad easy 1.375 and 2.639 paired by line, lab 0.494) and of the real-time runs in the run logs; the released code ended with a segmentation fault in all six runs with 16 keyframes, the changed code completed all four. The one-scan shift that I found for quad easy has an explanation: both odometries run without deskewing, so their poses fit the motion some hundredths of a second after the stamp at the start of the scan. The result stays `success`.
