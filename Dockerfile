# coVoxSLAM (ICRA 2025): GPU-accelerated volumetric SLAM. C++23 / CUDA 12.8, no ROS.
#
# Build (from the repo root):
#   docker build --progress=plain -t covoxslam:demo .
# Demo (synthetic hall with exact ground truth, about 1 min, NVIDIA GPU needed):
#   docker run --rm --gpus all covoxslam:demo
# Flight of NTU VIRAL (see docker/run_ntu_viral.sh for the files expected in <data>):
#   docker run --rm --gpus all -v <data>:/data covoxslam:demo docker/run_ntu_viral.sh eee_01
#
# The two libraries that the CMake options covoxslam_enable_urd and covoxslam_enable_pgo ask for are
# fetched from the author's GitHub (EmiHoess/urd, EmiHoess/abseil; the latter is a pose-graph
# solver, not Google's Abseil) at fixed commits.

FROM ubuntu:24.04 AS toolchain

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get -o Acquire::Retries=5 update \
    && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
        build-essential ca-certificates curl git gnupg python3 python3-numpy python3-scipy \
        python3-pip python3-venv \
    && rm -rf /var/lib/apt/lists/*

# CMakeLists.txt asks for CMake 3.30.4 (Ubuntu 24.04 has 3.28).
RUN python3 -m venv /opt/cmake \
    && /opt/cmake/bin/pip install --no-cache-dir --retries 10 cmake==3.31.6 \
    && ln -s /opt/cmake/bin/cmake /usr/local/bin/cmake \
    && ln -s /opt/cmake/bin/ctest /usr/local/bin/ctest

# Only the compiler and the runtime headers of CUDA (CMakeLists.txt asks for 12.6 or newer).
RUN curl -fsSL --retry 10 https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/3bf863cc.pub \
        | gpg --dearmor -o /usr/share/keyrings/cuda.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/cuda.gpg] https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/ /" \
        > /etc/apt/sources.list.d/cuda.list \
    && apt-get -o Acquire::Retries=5 update \
    && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
        cuda-nvcc-12-8 cuda-cudart-dev-12-8 cuda-cccl-12-8 \
    && rm -rf /var/lib/apt/lists/*
ENV PATH=/usr/local/cuda-12.8/bin:$PATH

RUN git clone -q https://github.com/EmiHoess/urd.git /opt/urd \
    && git -C /opt/urd checkout -q 002827d \
    && git clone -q https://github.com/EmiHoess/abseil.git /opt/abseil \
    && git -C /opt/abseil checkout -q b19cabd

FROM toolchain AS build

ARG JOBS=2
ARG CUDA_ARCH=75;86;89
COPY . /src
# The pose-graph solver stops with "rejection_limit" after 8 steps in a row that do not lower the cost,
# and marks that solution as usable. coVoxSLAM refuses it ("native solver failure cannot publish
# poses"), which stopped every run with --pgo cpu that we tried. Accept it like "maximum_iterations".
RUN python3 /src/docker/accept_rejection_limit.py /src/src/pgo/solver.cpp
# <cstdint> is missing in src/native_cuda_cold/solver.cu of the solver library (error with CUDA 12.8
# and GCC 13.3).
RUN cmake -S /src -B /build -DCMAKE_BUILD_TYPE=Release \
        -Dcovoxslam_enable_cuda=ON -Dcovoxslam_enable_pgo=ON -Dcovoxslam_enable_urd=ON \
        -Dcovoxslam_abseil_path=/opt/abseil -Dcovoxslam_urd_path=/opt/urd \
        "-DCMAKE_CUDA_ARCHITECTURES=${CUDA_ARCH}" "-DCMAKE_CUDA_FLAGS=-include cstdint" \
    && make -C /build -j${JOBS} \
    && g++ -std=c++23 -O2 -I/opt/abseil/include /src/docker/solver_parity.cpp -o /build/solver_parity \
        /build/external/abseil/libabseil.a -L/usr/local/cuda-12.8/lib64 -lcudart_static -ldl -lrt -lpthread

FROM ubuntu:24.04

RUN apt-get -o Acquire::Retries=5 update \
    && apt-get -o Acquire::Retries=5 install -y --no-install-recommends python3 python3-numpy python3-scipy \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /build/covoxslam /build/covoxslam_cuda /build/solver_parity /usr/local/bin/
COPY --from=build /usr/local/cuda-12.8/lib64/libcudart.so.12 /usr/local/lib/
RUN ldconfig
COPY docker /opt/demo/docker
ENV PYTHONDONTWRITEBYTECODE=1 NVIDIA_DRIVER_CAPABILITIES=compute,utility
WORKDIR /opt/demo
RUN id 1000 > /dev/null 2>&1 || useradd --create-home --uid 1000 demo
USER 1000
CMD ["docker/run_demo.sh"]
