# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Reference implementation of "An Analytical Solution to the IMU Initialization Problem for Visual-Inertial
Systems" (Zuniga-Noel, Moreno, Gonzalez-Jimenez, RA-L 2021, arXiv:2103.03389). Given up-to-scale keyframe
poses plus IMU preintegration, it estimates gyro bias (small iterative problem), then accelerometer bias,
gravity direction and metric scale in closed form (constrained quadratic -> 6th-order polynomial in the
Lagrange multiplier, roots via companion-matrix eigenvalues). Compared against Campos et al.'s inertial-only
optimization (ORB-SLAM3, Ceres) with/without the 1e5 acc-bias prior, and the MQH "fast initialization"
linear method. Pure C++11, no ROS, CPU only.

## Architecture

- `include/methods.h` - all methods (header-only): `gyroscope_only()`, `analytic_accelerometer()` (the
  proposed method; arg `prior` = 1e5 or 0), `iterative()` (inertial-only, Ceres), `mqh_accelerometer()`.
  `ResultType` holds `success, solve_ns, velocities_ns, scale, bias_g, bias_a, gravity`.
- `include/imu_ceres.h` - Ceres cost functions for the iterative baseline.
- `include/imu_preintegration.h`, `src/imu_preintegration.cc` - preintegration adapted from ORB-SLAM3.
- `include/polynomial.h`, `src/polynomial.cc` - polynomial roots; `src/so3.cc` - SO(3) helpers.
- `include/io.h` - EuRoC CSV readers (`state_groundtruth_estimate0/data.csv`, `imu0/data.csv`) and
  TUM-format `KeyFrameTrajectory.txt` (ORB-SLAM2 monocular output, loop closure/culling off).
- Experiments (one `main` each, gflags-style args via `util/args.h`):
  - `src/experiment01.cc` - groundtruth poses, KFs at 4 Hz, k = 5/10/20/50/75, an attempt every 0.5 s;
    writes `<seq>_<k>_{ours,ours_noprior,iterative,iterative_noprior,mqh}.csv` (6 cols: scale %, gyro %,
    gyro deg, acc %, acc deg, gravity deg) -> paper Table I.
  - `src/experiment02.cc --nframes=20` - ORB-SLAM2 keyframes; `<seq>_<method>.csv` with a leading time
    column (ns, preintegration + solve) -> paper Table II.
  - `src/experiment01c.cc` - timings (solve, velocities, preintegration ns) vs k = 20..240 -> paper Fig. 1.
  - CSVs are written to the current working directory; glog files to `--logs_dir` (default `./logs/`).
- `scripts/*.sh` run each binary over the 11 EuRoC sequences; `scripts/matlab/*.m` average CSVs into the
  tables / plot (MATLAB string arrays, not Octave compatible -> ported to `docker/summarize.py`).
- `data/` bundles the needed EuRoC IMU + groundtruth CSVs and ORB-SLAM2 keyframe trajectories for all 11
  sequences (the `*2` dirs are alternative ORB-SLAM2 runs), and `data/experiments.zip` = the authors' CSVs
  and MATLAB result logs.
- `Thirparty/ORB_SLAM2` - only the modified ORB-SLAM2 used to produce `KeyFrameTrajectory.txt`; not built.

## Build / run (native)

Deps: CMake, Boost (filesystem, system), Eigen3, gflags, glog, Ceres 2.0.0.

```bash
bash build.sh -j3                       # -> build/experiment01, experiment01c, experiment02
bash scripts/experiment02.sh            # run from repo root; CSVs land in cwd
```

## Docker

```bash
docker build --progress=plain -t osrr/dzunigan__imu_initialization:demo .
docker run --rm --name osrr_imuinit osrr/dzunigan__imu_initialization:demo          # exp02+exp01+exp01c, ~4-5 min
docker run --rm -e EXPERIMENTS=exp02 -u $(id -u):$(id -g) -v $PWD/out:/out osrr/dzunigan__imu_initialization:demo
```

- Base `ubuntu:22.04` (apt Ceres is exactly 2.0.0). `.dockerignore` excludes `.git`, `build`, `logs`.
- `docker/run_demo.sh` runs the selected experiments (env `EXPERIMENTS`, `SEQUENCES`) into `/out/<exp>/` (one dir each: exp01 and exp01c write identical file names), then
  `docker/summarize.py` prints per-sequence / mean tables, the authors' means (from `data/experiments.zip`,
  unpacked to `/imu_init/reference`) and the paper's Table I/II averages. PASS = all CSVs produced, mean
  accuracy metrics within 5% of the authors' CSVs, and the proposed method beats inertial-only on scale (exp02).
- Timing note: experiment02 time column includes preintegration, so it is not the paper's "Solve" time.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/dzunigan__imu_initialization:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/dzunigan__imu_initialization:demo osrr/dzunigan__imu_initialization:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
