# Simulator image: rSim (team fork) + rSoccer + the vsss package.
# All commands are run from the REPO ROOT.
#
# Build (several minutes, it compiles rSim):
#   docker build -t vsss-sim software/
#
# Smoke test, no window:
#   docker run --rm vsss-sim
#
# Dev container: mounts software/ so host edits run inside the container.
# Mount software/, NOT the repo root: the editable install points to /app/software.
#
# macOS (XQuartz: enable "Allow connections from network clients", then `xhost +localhost`):
#   docker run -it --rm \
#     -e DISPLAY=host.docker.internal:0 \
#     -e SDL_FRAMEBUFFER_ACCELERATION=0 \
#     -e SDL_AUDIODRIVER=dummy \
#     -v "$(pwd)/software":/app/software \
#     vsss-sim bash
#
# Linux (X11) -- UNTESTED. First run `xhost +local:docker`, then:
#   docker run -it --rm \
#     -e DISPLAY="$DISPLAY" \
#     -v /tmp/.X11-unix:/tmp/.X11-unix \
#     -e SDL_AUDIODRIVER=dummy \
#     -v "$(pwd)/software":/app/software \
#     vsss-sim bash
#
# Inside the container: python3 scripts/view_match.py --duration 10
#
# After changing RSIM_REF, rebuild with --no-cache (Docker caches the rSim install).

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    ninja-build \
    pkg-config \
    git \
    python3 \
    python3-dev \
    python3-pip \
    python3-setuptools \
    python3-wheel \
    python3-pygame \
    libode-dev \
    libgl1 \
    libx11-6 \
    libglib2.0-0 \
    libsm6 \
    libxext6 \
    libxrender1 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app/software
COPY . /app/software


RUN pip3 install --break-system-packages --ignore-installed "numpy>=2" \
    && pip3 install --break-system-packages scikit-build setuptools-scm poetry \
    && pip3 install --break-system-packages --no-build-isolation "rc-robosim @ git+https://github.com/Roborregos-VSSS2-2027/rSim.git" \
    && pip3 install --break-system-packages --no-build-isolation -e .

CMD ["python3", "scripts/view_match.py", "--yellow", "still"]

