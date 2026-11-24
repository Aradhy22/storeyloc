# syntax=docker/dockerfile:1.7
FROM ros:jazzy-ros-base-noble AS base
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /ws

# Keep downloaded debs in the cache mount.
RUN rm -f /etc/apt/apt.conf.d/docker-clean \
 && echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

# Sources list first so dependency layers cache well.
COPY storeyloc.repos /ws/storeyloc.repos
COPY scripts /ws/scripts

# Tools needed to import the pinned upstream sources.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends git ca-certificates python3-vcstool

RUN scripts/import_sources.sh

# First-party packages (src/upstream is dockerignored; imported above). Must precede rosdep.
COPY src /ws/src

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    scripts/setup_deps.sh

FROM base AS build
RUN scripts/build.sh

# `docker build --target test` runs the tests; or `docker run <img> scripts/test.sh`.
FROM build AS test
RUN scripts/test.sh

FROM build AS final
CMD ["bash"]
