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

WORKDIR /app/team-template
COPY . /app/team-template

# opencv-python needs numpy >= 2 and Ubuntu's numpy (apt) is 1.26: pip can't
# uninstall it, so we install pip's numpy on top before everything else.
RUN pip3 install --break-system-packages --ignore-installed "numpy>=2" \
    && pip3 install --break-system-packages scikit-build setuptools-scm poetry \
    && pip3 install --break-system-packages --no-build-isolation "rc-robosim @ git+https://github.com/Roborregos-VSSS2-2027/rSim.git" \
    && pip3 install --break-system-packages --no-build-isolation -e .

CMD ["python3", "scripts/view_match.py", "--yellow", "still"]

