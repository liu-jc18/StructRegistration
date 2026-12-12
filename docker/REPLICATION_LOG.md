---
venue: RAL
year: 2022
repo: liu-jc18__StructRegistration
url: https://github.com/liu-jc18/StructRegistration
commit: 520e1a1
paper: Point cloud registration leveraging structural regularity in Manhattan world
languages: C++
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/headless_demo.cpp, docker/run_demo.sh
base_image: ubuntu:18.04
gpu_required: "no"
data: bundled (data/room1, target GMM + 7 scans with ground truth)
demo: registers the 7 bundled room1 scans against the structured target GMM (EM with Manhattan-plane E step) and checks the rotation and translation error against the ground truth
run_command: docker build -t osrr/liu-jc18__structregistration:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/liu-jc18__structregistration:demo
result: partial
result_detail: "room1: 7/7 scans registered from initial offsets of 12-34 deg / 0.17-1.41 m to mean 0.044 deg / 1.4 mm error (max 0.105 deg, 2.7 mm), 0.17-1.1 s per scan; upstream examples/structreg on scan 3 gives the same Err_t 0.00271 m"
fixes: Ubuntu 18.04 pinned (PCL 1.8, because -std=c++11 is hard-coded and PCL >= 1.10 needs C++14); CMake 3.10 has no -S/-B so build with mkdir/cd; headless copy of demo.cpp without the PCLVisualizer (vis.spin() blocks and segfaults without X); acos argument clamped in the headless demo
image_size: 1.8 GB
build_minutes: 3
work_minutes: 25
date: "2026-12-13"
---

## Summary

StructRegistration (RA-L 2022) builds in Docker on Ubuntu 18.04 with PCL 1.8, without changes to
the upstream code. A headless copy of the upstream demo registers all 7 bundled room1 source scans
against the target structured GMM. The scans start 12-34 deg and 0.17-1.41 m away from the
target. All 7 reach sub-0.11 deg and sub-3 mm error against the ground truth, 0.17-1.1 s per scan on CPU.

**How the paper was identified:** the index had no title, URL or DOI. The repository README,
section "1. Related Publication", cites: J. Liu, Y. Liu and Z. Meng, "Point cloud registration
leveraging structural regularity in Manhattan world", IEEE RA-L 2022, doi 10.1109/LRA.2022.3185782.
The method described in the README (EM registration with structural regularity, plane-aware E step,
degraded GMM for coplanar points) matches `src/Register.cpp`. Confidence: high.

## Repository

- One commit (`520e1a1 Add accuracy evaluation`). C++11, CMake, depends on Eigen3, PCL, yaml-cpp and OpenMP.
- `src/`: `Register` (EM loop with `StructAlignment` structural E step and Manhattan-frame
  closed-form update, then plain GMM `RegEstep`/`RegMstep`), GMM component, plane fitting, loaders.
- `examples/demo.cpp`: loads config (`data/euroc.yaml`: `base_path`, `TestNumber`), registers one
  scan, prints `Err_angle`/`Err_t`, then opens a PCLVisualizer window. `examples/structreg` is a
  prebuilt binary tracked in git. `examples/PrepareData.cpp` is empty ("Pre-processing: coming soon").
- `data/room1/`: `GMM.txt` (584 components = 3-level octree GMM), `PlaneFlag.txt`, `Planes.txt`
  (6 planes), `target.pcd`, 7 source scans `0..6.pcd` (32,915 pts each) with ground-truth poses `0..6.txt`.
- No Dockerfile, no ROS, no neural networks.

## Steps

1. Read README, CMakeLists and demo. Paper is cited in the README. The data is bundled.
   `CMakeLists.txt` forces `-std=c++11`. PCL >= 1.10 (Ubuntu 20.04+) needs C++14, so I pinned
   `ubuntu:18.04` (PCL 1.8.1, VTK 6.3, Eigen 3.3, yaml-cpp 0.5). The README says it was tested on 16.04 / PCL 1.7.
2. The demo ends in `vis.spin()`, which needs a display. I wrote `docker/headless_demo.cpp`: the same
   calls (`LoadPoseGroundtruth`, `Register(GMM, PlaneFlag, Planes)`, `SetInputCloud`, `run`,
   `ErrT = mPose * gt` metric) without the viewer, looping over scans 0..6, with PASS thresholds of
   2 deg / 0.10 m. It is compiled against the upstream `libstruct_reg.so`.
3. First build: `CMake Error: The source directory "/structreg/build" does not exist.` CMake 3.10
   does not support `-S/-B`. Switched to `mkdir build && cd build && cmake ..`. The second build
   succeeded in about 3 min. The only warnings were PCL 1.8 `std::auto_ptr` deprecation warnings.
4. Ran the default container (non-root user `structreg`): 7/7 PASS in about 3 s total.
5. Cross-check: I ran the upstream `examples/structreg data/euroc.yaml` (scan 3), rebuilt from source.
   It prints `Err_angle: 0`, `Err_t: 0.00270907`, identical to the headless demo for scan 3. Then
   it segfaults (exit 139) at the VTK window: `vtkXOpenGLRenderWindow: bad X server connection`. This is expected without X11.

## Result

```
[demo] scan 0: 32915 pts, initial offset 12.28 deg / 0.510 m -> Err_angle 0.097 deg, Err_t 0.0013 m, time 0.204 s  OK
[demo] scan 1: 32915 pts, initial offset 34.37 deg / 1.407 m -> Err_angle 0.000 deg, Err_t 0.0010 m, time 1.128 s  OK
[demo] scan 2: 32915 pts, initial offset 15.21 deg / 0.168 m -> Err_angle 0.000 deg, Err_t 0.0023 m, time 0.257 s  OK
[demo] scan 3: 32915 pts, initial offset 15.17 deg / 0.267 m -> Err_angle 0.000 deg, Err_t 0.0027 m, time 0.295 s  OK
[demo] scan 4: 32915 pts, initial offset 14.96 deg / 0.577 m -> Err_angle 0.040 deg, Err_t 0.0010 m, time 0.225 s  OK
[demo] scan 5: 32915 pts, initial offset 14.98 deg / 0.558 m -> Err_angle 0.069 deg, Err_t 0.0009 m, time 0.175 s  OK
[demo] scan 6: 32915 pts, initial offset 34.14 deg / 1.410 m -> Err_angle 0.105 deg, Err_t 0.0009 m, time 0.319 s  OK
[demo] 7/7 scans registered within 2.00 deg / 0.100 m; mean Err_angle 0.044 deg, mean Err_t 0.0014 m, mean time 0.372 s
[demo] RESULT: PASS
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/liu-jc18__StructRegistration.git
cd liu-jc18__StructRegistration
docker build -t osrr/liu-jc18__structregistration:demo .
docker run --rm osrr/liu-jc18__structregistration:demo
# one scan, custom thresholds:  docker run --rm osrr/liu-jc18__structregistration:demo docker/run_demo.sh 2.0 0.10 3
# upstream demo with viewer (X11 host):
xhost +local:docker
docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
    osrr/liu-jc18__structregistration:demo ./examples/structreg data/euroc.yaml
```

## Limitations / notes

- Only the bundled room1 sequence is available. The pre-processing that builds the GMM, plane flags
  and plane priors from a map is not released (`PrepareData.cpp` is empty). So the method cannot be
  run on new data, and the paper's other datasets and baseline comparisons cannot be reproduced. The demo
  checks only the registration step on the authors' prepared inputs.
- `Err_angle 0.000` on some scans: the rotation error is below float precision of the trace formula
  (the upstream binary also prints `Err_angle: 0`). The headless demo clamps the `acos` argument to avoid NaN.
- The build overwrites the tracked prebuilt `examples/structreg` and creates `lib/` inside the image
  only. The working tree is untouched.
- `PROCESSOR_COUNT` is undefined in CMakeLists, so `-DOPENMP_NUM_THREADS=` is empty. This is harmless; OpenMP uses all cores.
- The viewer path (upstream demo) was not exercised. Headless it segfaults at the VTK window after printing the results.

**Result note (reviewer):** recorded as *partial*, not *success*: registration works very accurately on the bundled room1 sequence (7/7 scans, mean 0.044 deg / 1.4 mm), but only on the authors' pre-processed inputs. The pre-processing step is not released (`PrepareData.cpp` is empty), so the method cannot be run on new data, and the paper's other datasets and baseline comparisons were not reproduced.
