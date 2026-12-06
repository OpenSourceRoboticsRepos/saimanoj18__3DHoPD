---
venue: RAL
year: 2017
repo: saimanoj18__3DHoPD
url: https://github.com/saimanoj18/3DHoPD
commit: 8debace
paper: "3DHoPD: A Fast Low-Dimensional 3-D Descriptor"
languages: C++
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/eval_3dhopd.cpp, docker/CMakeLists.txt, docker/run_demo.sh
base_image: ubuntu:16.04
gpu_required: "no"
data: "bundled (sample_data: Stanford bunny/buddha + 3 synthetic noisy scenes, Kinect scene005 + 3 models, 19 MB)"
demo: upstream 3DHoPD binaries under Xvfb (text output, viewer killed by timeout) + headless driver matching 6 bundled scene/model pairs with 3DHoPD vs PCL SHOT/FPFH, precision/recall vs index-derived GT, RANSAC pose error
run_command: docker build --progress=plain -t osrr/saimanoj18__3dhopd:demo . && docker run --rm --name osrr_3dhopd osrr/saimanoj18__3dhopd:demo
result: partial
result_detail: "upstream demos run (scene005/mario 362 RANSAC inliers; Buddha+90deg 491); Stanford synthetic: 3DHoPD precision 0.915/0.895/0.907 vs SHOT 0.854/0.512/0.792 vs FPFH 0.555/0.144/0.505, pose err <=0.5 deg/<1 mm; descriptor time 3.5-13 s CPU, about equal to SHOT (speed advantage not seen); [demo] RESULT: PASS (reviewer: partial because the paper's speed claim was not reproduced; matching precision was)"
fixes: system PCL 1.7.2 from xenial instead of hard-coded /home/sai PCL_DIR (-DPCL_DIR); symlink missing /usr/lib/libvtkproj4.so; Xvfb+timeout for blocking PCLVisualizer loop; headless eval driver added in docker/
image_size: 1.74 GB
build_minutes: 27 (26 of them slow apt download of 306 MB)
work_minutes: 75
date: "2026-12-05"
---

## Summary

3DHoPD (header-only PCL C++ descriptor: 3-D keypoint position in a SHOT-style LRF + 15-bin histogram of point distributions)
builds unchanged against the distro PCL 1.7.2 of Ubuntu 16.04 (the exact version the CMakeLists asks for). Both upstream
demo programs run headless under Xvfb and print their results before entering the visualizer loop, which is killed by a
timeout. A headless evaluation driver (`docker/eval_3dhopd.cpp`, using the upstream class and the upstream matching scheme
verbatim) runs all six bundled scene/model pairs and compares with PCL SHOT and FPFH on the same keypoints and support
radius. On the three Stanford synthetic scenes (where ground truth can be derived because the scene is a rigidly
transformed noisy copy of the model with the same point order) 3DHoPD gives the highest matching precision
(0.90-0.92 vs SHOT 0.51-0.85, FPFH 0.14-0.56) and a RANSAC pose within 0.5 deg / 1 mm. CPU only; GPU not used.

## Repository

- `include/3DHoPD/3DHoPD.h`: class `threeDHoPD` (VoxelGrid keypoints, `JUST_REFERENCE_FRAME_descriptors`, `get_local_rf`).
- `src/3DHoPD.cpp` (scene005 Kinect vs mario), `src/3DHoPD_robustness_to_rotations.cpp` (Scene4 vs Happy Buddha rotated 90 deg).
  Both hard-code `../sample_data/...`, print stats, then block in a PCLVisualizer loop.
- `sample_data/`: 9 ASCII PCDs (19 MB). No ground truth files; no larger benchmark scripts.
- CMakeLists hard-codes `PCL_DIR=/home/sai/workspace/pcl-pcl-1.7.2/build/`, requires PCL 1.7.2.

## Steps

1. Read the code. Noted: hard-coded PCL_DIR, blocking viewer, scenes `Scene{0,4,6}_0.1` have the same point count as their
   models and are rigidly transformed copies with small noise, so a GT pose can be fitted by Umeyama on index-aligned points
   (mean residual 0.23 mm, i.e. the added noise).
2. Dockerfile: `ubuntu:16.04` + `libpcl-dev` (1.7.2) + Xvfb. Pre-emptive fix for xenial's broken PCLConfig referencing
   `/usr/lib/libvtkproj4.so` (symlink). Upstream project configured with `-DPCL_DIR=/usr/lib/x86_64-linux-gnu/cmake/pcl`
   (no source edits). Built first time; only build time was the very slow archive.ubuntu.com download (~26 min for 306 MB).
3. Wrote `docker/eval_3dhopd.cpp`: same keypoints (0.01 m voxel), same support radius (0.06 m), same two-stage matching
   (LRF-position radius 0.0075, then NN on 15-D HoPD), plus PCL SHOT352 and FPFH33 (normals k=10, single thread, NN via FLANN),
   GT precision/recall with tau = 0.015 m, RANSAC (0.02 m, 5000 it).
4. First run: PASS criterion failed on Happy Buddha (6.5 deg) because `getBestTransformation()` is the minimal-sample
   hypothesis; added least-squares SVD refinement on the RANSAC inliers -> all 3 GT poses < 0.5 deg. Also line-buffered stdout.

## Result

Upstream binaries (headless, Xvfb):
```
./3DHoPD: Keypoints on Model: 860 / Scene: 14572; Time taken for Feature Descriptor Extraction: 9.2
          No. of Reciprocal Correspondences : 860; True correspondences after RANSAC : 362
./3DHoPD_robustness_to_rotations: Keypoints 640 / 671; Time 4.26; correspondences 640; after RANSAC 491
```
Evaluation driver (t_desc = CPU s for model+scene descriptors; precision = correct/matches; recall = correct/matchable; rot/trans = refined RANSAC pose error vs GT):
```
=== Stanford synthetic: Bunny (Scene0_0.1)
descriptor                     t_desc[s]  matches  correct precision   recall   ransac  rot[deg]  trans[m]
3DHoPD (15-D + 3-D LRF pos)        3.653      761      696     0.915    0.915      707      0.20    0.0003
SHOT (352-D, NN)                   3.089      761      650     0.854    0.854      658      1.06    0.0015
FPFH (33-D, NN)                  100.070      761      422     0.555    0.555      445      1.55    0.0031
=== Stanford synthetic: Happy Buddha (Scene4_0.1)
3DHoPD (15-D + 3-D LRF pos)        4.411      640      573     0.895    0.895      586      0.49    0.0005
SHOT (352-D, NN)                   4.200      640      328     0.512    0.512      336      4.10    0.0014
FPFH (33-D, NN)                  136.200      640       92     0.144    0.144      121    158.03    0.0242
=== Stanford synthetic: Bunny (2) (Scene6_0.1)
3DHoPD (15-D + 3-D LRF pos)        3.543      761      690     0.907    0.907      705      0.30    0.0008
SHOT (352-D, NN)                   3.224      761      603     0.792    0.792      612      1.07    0.0012
FPFH (33-D, NN)                  131.575      761      384     0.505    0.505      432      2.26    0.0023
=== Kinect scene005 (no GT; RANSAC inliers only)   3DHoPD / SHOT / FPFH
Mario        t_desc 9.6 / 9.3 / 164.9 s   inliers 362 / 645 / 317
PeterRabbit  t_desc 13.2 / 12.5 / 178.2 s inliers  28 / 192 / 123
Doll         t_desc 10.6 / 8.9 / 157.1 s  inliers 140 / 372 / 160
[demo] pairs processed: 6, pairs with 3DHoPD matches: 6, GT pairs: 3, GT pairs where 3DHoPD+RANSAC pose is correct (<5 deg, <2 cm): 3
[demo] RESULT: PASS
```
Total run 18 min (dominated by FPFH baseline).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/saimanoj18__3DHoPD.git
cd saimanoj18__3DHoPD
docker build --progress=plain -t osrr/saimanoj18__3dhopd:demo .
docker run --rm --name osrr_3dhopd osrr/saimanoj18__3dhopd:demo
# options: -e SKIP_UPSTREAM=1, -e TAU=0.01, -e UPSTREAM_TIMEOUT=30
```
Build log: /data/ecervera/replication_scratch/saimanoj18__3DHoPD/build.log; run log: run2.log in the same folder.

## Limitations / notes

- **Reviewer note (result changed from success to partial):** the descriptor's matching precision beats SHOT and FPFH as in the paper, but its main claim (a fast descriptor, orders of magnitude quicker than SHOT) was not seen: descriptor time here was about equal to SHOT.

- Paper numbers could not be retrieved for a direct comparison (IEEE Xplore paywalled/empty to the fetcher, project site
  sites.google.com/site/3dhopd behind a Google login). Qualitatively, the paper's precision claim (3DHoPD at least as
  discriminative as SHOT at far lower dimensionality) is reproduced on the bundled Stanford synthetic scenes. The
  speed claim is NOT reproduced with this released code: 3DHoPD descriptor time is about equal to PCL SHOT (both
  ~3.5-13 s CPU single thread for both clouds). The released implementation builds a new kd-tree per keypoint inside
  `get_local_rf` and copies each patch, which likely dominates; timing protocols may also differ from the paper.
- SHOT timing excludes normal estimation (FPFH likewise); 3DHoPD needs no normals. FPFH is slow here because PCL
  recomputes SPFH for every support-surface neighbour of each keypoint with radius 0.06 on dense clouds.
- On the real Kinect scene (no GT), SHOT gets more RANSAC inliers than 3DHoPD (e.g. PeterRabbit 192 vs 28); precision
  could not be computed there.
- No external benchmark (UWA, Bologna, full Stanford random-views) was downloaded: the paper's synthetic scenes ship
  with the repo, and the original Bologna/UWA download pages need manual retrieval; skipped to stay within the time box.
- Matching in 3DHoPD returns one match per model keypoint whenever any LRF-position neighbour exists, so precision equals
  recall here (every model keypoint is matchable at tau=0.015 m on the synthetic scenes).
- `.dockerignore` added at the repo root (excludes .git and build dirs); no tracked files modified.
