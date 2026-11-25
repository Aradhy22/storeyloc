# storeyloc

ROS 2 Jazzy workspace for multi-storey LiDAR SLAM and localization, built on pinned upstream sources
(StrataSLAM, lidar_localization_ros2, ndt_omp_ros2).

## Layout

- `storeyloc.repos` - pinned upstream repositories (vcstool), imported into `src/upstream/`
- `src/` - workspace packages (`src/upstream/` is not tracked)
- `scripts/` - `import_sources.sh`, `setup_deps.sh`, `build.sh`, `test.sh`
- `docker/` - `Dockerfile`, `compose.yaml`
- `docs/PROJECT_PLAN.md` - project plan: see [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md)

## Results so far (simulation, real runs)

| Phase | What | Headline | Details |
|---|---|---|---|
| 0 | Workspace, pinned sources, Docker, CI | 577 tests, 0 failures (native, Docker, fresh clone) | [phase0.md](docs/results/phase0.md) |
| 1 | Multi-floor Gazebo building + recordings; StrataSLAM baseline | 3/3 floors, return to floor 0 recognised; ATE 0.31 m; stairs misclassified | [phase1.md](docs/results/phase1.md) |
| 2 | Localization inside a saved StrataSLAM map (new C++ map server + lidar_localization_ros2) | **1.7 cm ATE on a separate run** (featureless corridor 1.4 cm); target was < 10 cm | [phase2.md](docs/results/phase2.md) |
| 3 | Multi-floor localization through stairs and elevator in a 3-floor StrataSLAM map (floor estimator + coordinator + lidar_localization_ros2) | **4.6 cm ATE on the final held-out run (0 lost, 6/6 rides recovered in < 0.1 s)**; with injected barometer drift also 4.6 cm and 0 lost (slowest recovery 1.84 s); strict floor accuracy 97.7-98.3 % (below the 99 % target; tolerant >= 99.7 %); tuned on s01-s04, s07, s08 after two earlier held-out failures; simulation only | [phase3.md](docs/results/phase3.md) |

## Quickstart (native, Ubuntu 24.04 + ROS 2 Jazzy)

```bash
scripts/import_sources.sh   # vcs import + verify pinned SHAs (needs python3-vcstool)
scripts/setup_deps.sh       # apt + rosdep
scripts/build.sh            # colcon build (JOBS=N to override parallelism)
scripts/test.sh             # colcon test + results
```

## Quickstart (Docker)

```bash
docker compose -f docker/compose.yaml run --rm dev    # interactive shell, repo mounted at /ws
docker compose -f docker/compose.yaml run --rm ci     # build + test
```

The dev container keeps its own `build/`, `install/` and `log/` in named volumes (shadowing the host's), so it uses
the image-built install. Run `scripts/build.sh` inside the container to rebuild after editing code. Because the bind
mount replaces the image's `src`, import sources on the host first (`scripts/import_sources.sh`).
`docker compose -f docker/compose.yaml down -v` resets the volumes.

## License

Apache-2.0 (see `LICENSE`). Upstream licences: StrataSLAM Apache-2.0, lidar_localization_ros2 BSD-2-Clause,
ndt_omp_ros2 BSD-2-Clause.
lidar_localization_ros2 also bundles `third_party/bbs3d` under MIT (declared in its `package.xml`).
