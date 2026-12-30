# MAD-ICP: LiDAR odometry (Ferrari et al., RA-L 2024). CPU only.
#
# Build:
#   docker build -t mad-icp:demo .
#
# Self-check without any data (a few seconds, synthetic room, plumbing only):
#   docker run --rm mad-icp:demo
#
# Sequences of Table II of the paper (mount what you have; missing ones are skipped):
#   docker run --rm --cpus=2 --memory=24g -v <data>:/data:ro -v <out>:/out -e OUT_DIR=/out mad-icp:demo
#   <data>/hilti/LAB_Survey_2.bag and LAB_Survey_2_imu.txt  (docker/fetch_hilti_lab.sh <data>/hilti, 8.9 GB)
#   <data>/newer_college/quad_easy/*.bag and *.tum
#   <data>/kitti/sequences/{00,05}/velodyne and <data>/kitti/poses/{00,05}.txt
#
# Settings: SEQS="lab quad_easy 05 00", MODES="full" (also: realtime), NUM_KEYFRAMES=16, NUM_CORES=2
#           (realtime needs NUM_CORES >= NUM_KEYFRAMES)
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates curl \
        libeigen3-dev libyaml-cpp-dev \
        python3 python3-dev python3-pip \
        libgl1 libgomp1 libglib2.0-0 libx11-6 libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Packages of the authors' runner (pyproject.toml) and of the evaluation. Open3D is
# imported by the runner even with --noviz.
RUN python3 -m pip install --upgrade "pip==24.0" \
    && python3 -m pip install \
        "numpy==1.26.4" "scipy==1.11.4" "open3d==0.18.0" "matplotlib==3.8.4" "PyYAML==6.0.1" \
        "rosbags==0.9.23" "typer==0.12.3" "click==8.1.7" "natsort==8.4.0" "rich==13.7.1" \
        "pybind11==2.12.1"

WORKDIR /mad-icp
COPY pyproject.toml README.md LICENSE ./
COPY mad_icp mad_icp

# PIP_CONSTRAINT also reaches the isolated build environment: pyproject.toml uses cmake.verbose,
# which scikit-build-core >= 1.0 rejects.
RUN printf 'scikit-build-core==0.9.10\npybind11==2.12.1\nsetuptools==69.5.1\n' > /opt/constraints.txt \
    && PIP_CONSTRAINT=/opt/constraints.txt CMAKE_BUILD_PARALLEL_LEVEL=2 python3 -m pip install .

# C++ runner for KITTI-style .bin folders
RUN cmake -S mad_icp -B /opt/mad_icp_build -DCOMPILE_CPP_APPS=ON \
        -Dpybind11_DIR="$(python3 -m pybind11 --cmakedir)" \
    && cmake --build /opt/mad_icp_build -j2 --target bin_runner

COPY docker docker
RUN useradd --create-home demo && chmod +x docker/*.sh
USER demo
CMD ["/mad-icp/docker/run_demo.sh"]
