# storeyloc

ROS 2 Jazzy workspace for multi-storey LiDAR SLAM and localization, built on pinned upstream sources
(StrataSLAM, lidar_localization_ros2, ndt_omp_ros2).

## Layout

- `storeyloc.repos` - pinned upstream repositories (vcstool), imported into `src/upstream/`
- `src/` - workspace packages (`src/upstream/` is not tracked)
- `scripts/` - `import_sources.sh`, `setup_deps.sh`, `build.sh`, `test.sh`
- `docker/` - `Dockerfile`, `compose.yaml`
- `docs/PROJECT_PLAN.md` - project plan: see [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md)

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
