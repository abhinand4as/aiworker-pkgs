# syntax=docker/dockerfile:1
# CI image: ros:jazzy plus everything scripts/setup.sh installs (apt packages, ruff, the rosdeps of
# every package under workspace/src). Without it each CI run spent about 14 of its 22 minutes
# downloading and installing 1,152 apt packages (877 MB).
#
# Built by .github/workflows/ci.yml only when its tag changes (a hash of this file, setup.sh,
# deps.sh, deps.repos, the ai_worker submodule commit, every package.xml and the month); the
# context is a checkout with submodules. CI still runs setup.sh, which finds everything present
# and installs only what an older image lacks.
FROM ros:jazzy

ARG SOURCE_URL
# Links the GHCR package to the repository, so the workflow's GITHUB_TOKEN can push and pull it.
LABEL org.opencontainers.image.source="${SOURCE_URL}"

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# git: actions/checkout needs it inside the container (without it, no submodules).
# ccache: the workflow caches compiler output between runs.
RUN apt-get update \
    && apt-get install -y --no-install-recommends ccache git \
    && rm -rf /var/lib/apt/lists/*

# The checkout is mounted, not copied: setup.sh imports deps.repos into it and runs rosdep over
# it, and its writes, the sources and the checkout's credentials stay out of the image. The
# mounted files belong to the runner user, hence safe.directory. The apt lists stay: if the image
# is older than a rosdep rule, CI's rosdep install still finds the package.
RUN --mount=type=bind,source=.,target=/src,rw \
    git config --global --add safe.directory '*' \
    && /src/scripts/setup.sh --ci
