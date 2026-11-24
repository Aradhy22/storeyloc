# Phase 0 results — workspace setup (2026-11-24)

All numbers are copied from real command output (logs were in `log/`, which is not committed).

## Pinned sources (`storeyloc.repos`)
| Repo | Commit |
|---|---|
| EasyNavigation/StrataSLAM | `e3bde356b60c61c10756867e478c6786c6095612` |
| rsasaki0109/lidar_localization_ros2 | `a1d56ecbde0eb65ad6e238bca124aac95a226c30` |
| rsasaki0109/ndt_omp_ros2 (branch `humble`, builds fine on Jazzy) | `17ce1e19831447a1f5bc5a68a4522fa8087f8933` |

small_gicp comes from the apt package `ros-jazzy-small-gicp-vendor` 2.1.0 (lidar_localization_ros2: "small_gicp support enabled (SMALL_GICP, SMALL_VGICP)"). StrataSLAM still builds its own private v1.0.0 copy via FetchContent.

## Native build (Ubuntu 24.04, ROS 2 Jazzy, 16 cores, 23 GB RAM)
`MAKEFLAGS=-j6 colcon build --symlink-install --parallel-workers 3 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON`

- Build: `Summary: 7 packages finished [4min 11s]` (warnings only)
- Test: `Summary: 7 packages finished [14min 46s]`
- Result: **`Summary: 577 tests, 0 errors, 0 failures, 16 skipped`**

| Package | Tests | Errors | Failures | Skipped |
|---|---|---|---|---|
| strataslam_core | 268 | 0 | 0 | 0 |
| strataslam_tools | 102 | 0 | 0 | 16 |
| lidar_localization_ros2 | 86 | 0 | 0 | 0 |
| strataslam_ros | 60 | 0 | 0 | 0 |
| strataslam_sim | 51 | 0 | 0 | 0 |
| ndt_omp_ros2 | 10 | 0 | 0 | 0 |
| strataslam_msgs | 0 | 0 | 0 | 0 |

The 16 skips are pytest tests in strataslam_tools (not yet investigated).

## Clean Docker build (`docker build --target test -f docker/Dockerfile .`)
Sources imported inside the image from the pinned commits; no host sources used.

- Dependencies (apt + rosdep): 369 s
- Build: `Summary: 7 packages finished [4min 8s]`
- Test: `Summary: 7 packages finished [14min 2s]`
- Result: **`Summary: 577 tests, 0 errors, 0 failures, 16 skipped`**, exit code 0
- Wall clock ≈ 28 min; image content size 2.06 GB

## Reproduce
```bash
scripts/import_sources.sh && scripts/setup_deps.sh && scripts/build.sh && scripts/test.sh
# or
docker build --target test -f docker/Dockerfile -t storeyloc:test .
```
