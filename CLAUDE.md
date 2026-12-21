# CLAUDE.md

## What this is

Outram (ICRA 2024, Yin et al., NTU): one-shot LiDAR global localization. A single semantically
labelled scan is clustered into car / trunk / pole instances, triangles of cluster centroids
("triangulated scene graph", built on STD descriptors) are matched against the same triangles of a
prebuilt semantic cluster map, and the resulting correspondences are pruned by a maximum clique
(PMC) plus a TEASER-style GNC-TLS solver to give the 6-DoF pose of the scan in the map.

## Build

ROS 1 catkin package `outram` (Ubuntu 20.04 / Noetic). Dependencies: PCL, OpenCV, Eigen, Boost,
Ceres >= 2.1 (uses `ceres::Manifold`), OpenMP. `CMakeLists.txt` downloads PMC
(github.com/jingnanshi/pmc) at configure time via `pmc/pmc.CMakeLists.txt.in`.

    cd ~/catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

Produces one executable: `global_localization`.

## Run

`roslaunch outram global_localization.launch` loads `config/global_localization.yaml` and starts
the node plus RViz. The node reads, relative to the package directory, `test_data/bin`,
`test_data/label` (SemanticKITTI-style .bin / .label lists `*_filelist.txt`), `test_data/pose.txt`
(KITTI-style 3x4 poses), `test_data/semantic_cluster_map/{cluster_map.pcd,covariances.bin}` and
`test_data/GlobalFullMapSpar.pcd`. With `step_stop: true` it evaluates `eva_frame_num` frames from
`begin_index` and waits for Enter (`getchar()`) after each; otherwise it runs every scan. For every
frame it prints `Outram Translation Error = ... meter.` / `Rotational Error = ... deg.`; success is
e_t < 5 m and e_r < 10 deg (paper Sec. IV).

Sample data: MCD ntu_night_13 (data.zip, 3.0 GB, Google Drive link in README.md).

## Architecture

- `examples/global_localization.cpp` — main loop: load map clusters, build map STDs, then per scan:
  merge labels, cluster (`include/cluster_manager.hpp`), build scan STDs, search correspondences,
  solve, evaluate RPE (`include/eval.hpp`), publish visualisation.
- `src/STDesc.cpp`, `include/desc/STDesc.h` — triangle descriptors and semantic correspondence search.
- `src/semantic_teaser.cpp`, `src/registration.cc`, `src/graph.cc`, `include/teaser/` — TEASER++
  derived max-clique + GNC-TLS registration.
- `include/nano_gicp/`, `src/nano_gicp/` — NanoGICP / nanoflann (only nanoflann is built).

## Docker (replication)

- `Dockerfile` — `ros:noetic-perception-focal`, ROS apt source switched to packages.ros.org,
  Ceres 2.1.0 from source, `catkin_make -j3`, non-root user `outram`.
- `docker/run_demo.sh` — starts roscore, loads the upstream config plus
  `docker/headless_params.yaml` (no visualisation, data paths pointing to `/data`), runs the node
  with stdin from /dev/null, then `docker/evaluate.py` prints success rate, ATE/ARE over successes
  and `[demo] RESULT: PASS|FAIL` (PASS if success rate >= `PASS_RATE`, default 90 %).

      docker build -t osrr/pamphlett__outram:demo .
      docker run --rm --cpus=3 -v <data>:/data:ro osrr/pamphlett__outram:demo            # 200 frames
      docker run --rm --cpus=3 -v <data>:/data:ro -e FRAMES=0 osrr/pamphlett__outram:demo  # all
