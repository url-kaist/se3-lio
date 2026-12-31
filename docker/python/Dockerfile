# Python-only image built FROM THIS SOURCE TREE (C++ core + pybind), no ROS.
# Released versions are also on PyPI: pip install "se3-lio[viz,rerun]".
# Build (context = repo root):  docker build -f docker/python/Dockerfile -t se3_lio:py .
FROM nvidia/cuda:11.8.0-base-ubuntu22.04
ENV DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC
ENV NVIDIA_DRIVER_CAPABILITIES=all
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3 python3-pip python3-dev \
      build-essential cmake git ninja-build libgomp1 libeigen3-dev \
      libgl1 libglu1-mesa libxext6 libxrender1 \
      libx11-6 libxrandr2 libxinerama1 libxcursor1 libxi6 \
    && rm -rf /var/lib/apt/lists/*
RUN pip install --no-cache-dir scikit-build-core pybind11 ninja
WORKDIR /src
COPY cpp ./cpp
COPY python ./python
COPY README.md ./README.md
# --build-arg BODY_GRAVITY=ON builds the body-frame gravity state (SE3_LIO_BODY_GRAVITY).
ARG BODY_GRAVITY=OFF
RUN SKBUILD_CMAKE_DEFINE="SE3_LIO_BODY_GRAVITY=${BODY_GRAVITY}" \
    pip install --no-cache-dir --no-build-isolation "./python[viz,rerun]"
WORKDIR /ws
CMD ["bash"]
