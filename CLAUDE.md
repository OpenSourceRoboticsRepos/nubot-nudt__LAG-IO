# CLAUDE.md

## What this is

LAG-IO (Zhou, Chen, Yu, Xiao, Lu, Chen, "LAG-IO: Multi-IMU State Estimation for Legged Robots Using Factor
Graphs", IROS 2026): an offline factor-graph estimator for a Unitree Go2 that fuses a body IMU, four leg-mounted
(calf) IMUs and joint encoders in a fixed-lag smoother (GTSAM `IncrementalFixedLagSmoother`). Per-leg IMU tracks
are preintegrated; a KDE-based contact detector on the leg IMU accelerations triggers keyframes with ZUPT factors
(covariance scaled by contact likelihood) and kinematic relative-position factors linking each leg IMU pose to the
body pose. Pure C++17, no ROS, CPU only.

## Layout

- `src/main.cpp` - `lag_io <sequence.yaml>`; `src/config/` YAML loading/validation (strict key whitelist).
- `src/graph/system.*` - main loop: alignment, keyframe construction, ZUPT / leg-position factors, output.
- `src/graph/IMUTrack.*` - per-IMU buffer, KDE contact detection, preintegration; `GraphRunner.*` - smoother.
- `src/factors/` - `ZUPTFactor`, `LegPositionFactor`; `src/fileio/` - float64 binary loaders, trajectory writers.
- `config/estimator.yaml` (shared parameters) + one manifest per sequence (`Parkinglots`, `asphalt road`, `Grass`,
  `Construction site`, `Offroad`): data/output paths (relative to `config/`), files, start/end time.
- `ThirdParty/` - vendored GTSAM 4.2.0 (with gtsam_unstable), yaml-cpp 0.7.0, Abseil 20220623.1.
- `scripts/plot_trajectory.py` - plot `Body_traj.txt` vs `gt_tum_*.txt` (no metrics).
- `docs/data-format.md` - binary formats (IMU rows of 7 float64, robot rows of 29 float64), output formats.

## Build / run (upstream)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j3
./build/lag_io config/Parkinglots.yaml          # needs data/ extracted in the repo root
```

Outputs go to `output/<sequence>/`: `<Body|FL|FR|RL|RR>_traj.txt` (time x y z vx vy vz roll pitch yaw[deg]),
`<label>_imuerror.txt`, and an `estimator.yaml` snapshot. The dataset (~300 MB, Google Drive folder linked in the
README) has `data/20250211`, `20250218-1`, `20250218-2`, `20250219`, each with `FL/ FR/ RL/ RR/ gins/ robot/`.

## Docker (replication)

- `Dockerfile` (`ubuntu:22.04`, apt `build-essential cmake libboost-all-dev python3-numpy python3-matplotlib`):
  builds only the `lag_io` target (with `-j3`, `JOBS` build arg) and runs as non-root user `lagio`.
- `docker/run_demo.sh` (entrypoint): with the dataset mounted at `/opt/lag_io/data` it runs the given sequences
  (default `Parkinglots`, `all` = all five), writing to `$OUTPUT_DIR` (`/out`), then `docker/evaluate.py` (APE
  RMSE vs GT, origin-aligned and SE(3)-aligned, 3D and XY; start-end gap for the loop sequence Grass) and the
  upstream plot script; prints `[demo] RESULT: PASS|FAIL`. Without data it runs a stationary synthetic smoke test
  (`docker/make_synthetic.py`). Sequence manifests are rewritten with absolute paths in a temp dir; upstream
  files are untouched.

```bash
docker build -t osrr/nubot-nudt__lag-io:demo .
docker run --rm -v <data>:/opt/lag_io/data:ro -v <out>:/out osrr/nubot-nudt__lag-io:demo all
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/nubot-nudt__lag-io:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/nubot-nudt__lag-io:demo osrr/nubot-nudt__lag-io:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
