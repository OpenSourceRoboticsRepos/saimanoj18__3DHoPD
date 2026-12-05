# CLAUDE.md

## What this is

Source code for **3DHoPD: A Fast Low-Dimensional 3-D Descriptor** (S. M. Prakhya et al., IEEE RA-L 2017,
doi:10.1109/LRA.2017.2667721). 3DHoPD describes a keypoint by (a) its 3-D position expressed in a SHOT-like
Local Reference Frame computed on the centred support patch, and (b) a 15-bin Histogram of Point Distributions
(5 bins along each LRF axis of the rotated patch). Matching is two-stage: a radius search on the 3-D LRF
position (threshold 0.0075 in the demo) prunes candidates, then the nearest 15-D histogram wins. RANSAC
(`CorrespondenceRejectorSampleConsensus`) removes the remaining false matches.

## Layout

- `include/3DHoPD/3DHoPD.h` - the whole method, header-only class `threeDHoPD`:
  `detect_uniform_keypoints_on_cloud(leaf)` (VoxelGrid keypoints), `JUST_REFERENCE_FRAME_descriptors(radius)`
  (descriptor computation, needs `kdtree.setInputCloud(cloud)` first), `get_local_rf` (SHOT LRF code).
- `src/3DHoPD.cpp` - demo: scene005 (Kinect) vs mario model, 0.01 m keypoints, 0.06 m support radius,
  prints keypoint counts, descriptor time, correspondences, RANSAC transform, then opens a PCLVisualizer (blocking loop).
- `src/3DHoPD_robustness_to_rotations.cpp` - same on Stanford Scene4 vs Happy Buddha with an extra 90 deg rotation of the model.
- `sample_data/` - ASCII PCDs: Stanford models (bunny, happy buddha) and synthetic scenes `Scene{0,4,6}_0.1`
  (rigidly transformed + noisy copies with identical point order, so ground truth is derivable by index),
  plus a Kinect scene `scene005_0` with models mario / PeterRabbit / Doll (no ground truth bundled).
- `*.cpp~`, `*.h~` are editor backups; ignore.

## Build / run (native)

PCL 1.7.2 is required (CMakeLists hard-codes `PCL_DIR=/home/sai/...`; override with `-DPCL_DIR=...`).
`mkdir build && cd build && cmake .. && make && ./3DHoPD` - binaries read `../sample_data/*.pcd`, so run them from `build/`.

## Docker (replication add-on; upstream files untouched)

- `Dockerfile` - Ubuntu 16.04 + distro `libpcl-dev` (PCL 1.7.2), builds the upstream CMake project and the
  evaluation driver. Fix: symlink for the missing `/usr/lib/libvtkproj4.so` referenced by xenial's PCLConfig.
- `docker/eval_3dhopd.cpp` + `docker/CMakeLists.txt` - headless driver: runs the upstream pipeline on all 6 bundled
  pairs, plus PCL SHOT and FPFH baselines on the same keypoints/radius; reports descriptor time, precision/recall
  against index-derived ground truth (Stanford synthetic scenes), RANSAC pose error; prints `[demo] RESULT: PASS|FAIL`.
- `docker/run_demo.sh` - default CMD: runs both upstream binaries under Xvfb (killed by timeout after they print
  their results) then the evaluation driver. `SKIP_UPSTREAM=1`, `TAU=<m>`, `UPSTREAM_TIMEOUT=<s>` env vars.

```
docker build --progress=plain -t osrr/saimanoj18__3dhopd:demo .
docker run --rm --name osrr_3dhopd osrr/saimanoj18__3dhopd:demo
```
CPU only, no GPU needed.
