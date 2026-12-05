#!/bin/bash
# Headless 3DHoPD demo:
#  1) runs the two UPSTREAM binaries (src/3DHoPD.cpp, src/3DHoPD_robustness_to_rotations.cpp) under Xvfb;
#     they print keypoints / descriptor time / RANSAC result and then open a PCLVisualizer loop,
#     which is killed by `timeout` after the text output has been produced;
#  2) runs docker/eval_3dhopd on all 6 bundled scene/model pairs: 3DHoPD vs PCL SHOT and FPFH
#     (descriptor time, precision/recall against index-derived ground truth, RANSAC pose error)
#     and prints "[demo] RESULT: PASS|FAIL".
set -u
cd /3DHoPD/build   # upstream binaries load ../sample_data/*.pcd
if [ "${SKIP_UPSTREAM:-0}" != "1" ]; then
  for b in 3DHoPD 3DHoPD_robustness_to_rotations; do
    echo "=================== upstream ./$b (viewer killed after ${UPSTREAM_TIMEOUT:-60}s) ==================="
    timeout -s KILL "${UPSTREAM_TIMEOUT:-60}" xvfb-run -a -s "-screen 0 640x480x24" ./$b 2>&1 | grep -v -i -E "vtk|^$" | head -40
  done
fi
echo "=================== headless evaluation (3DHoPD vs SHOT vs FPFH) ==================="
/3DHoPD/docker/build/eval_3dhopd /3DHoPD/sample_data "${TAU:-0.015}"
