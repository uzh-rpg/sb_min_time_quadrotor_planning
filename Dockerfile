# Minimum-Time Quadrotor Waypoint Flight in Cluttered Environments (Penicka & Scaramuzza, RA-L 2022)
# Sampling-based planner (topological PRM -> point-mass search -> guided multi-goal SST), headless, CPU only.
#
# Build:   docker build -t osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo .
#          (MAKE_JOBS defaults to 3: --build-arg MAKE_JOBS=8 to change it)
#
# Run the demo (Forest test case 0 of Table II, 3 planner runs, stopping conditions of the paper):
#          docker run --rm osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo
#
#   Environment variables of the demo (docker run -e NAME=value):
#          SCENARIO=forest0|racing   forest0: start (0,-6,1.3) -> goal (0,7.5,1.3) in random_columns
#                                    racing:  7-gate track with obstacles (Table IV, "w"), long run
#          RUNS=3                    number of planner runs (each run is seeded by the wall clock)
#          MAX_ITERS_WO_IMPR=200000  stop after this many iterations without improvement (paper: 2e5)
#          OUT_DIR=<dir>             where results.log, path.csv and path_dense.csv go (default: a temp dir)
#          TIME_LIMIT=0              seconds per run (0: none); on SIGINT the planner stops and keeps
#                                    the best trajectory found so far (used for the long racing case)
#
# Other entry points:
#          docker run --rm -it osrr/uzh-rpg__sb_min_time_quadrotor_planning:demo bash
#          (inside: cd to a directory holding sst.yaml and drone.yaml, then /opt/sb_planner/main)
#
# Notes: the ESDF maps (*.obj.npy) of random_columns and arena_track_obstacles_multistory are
# generated at build time with python/map.py. The upstream Makefile adds -march=native; this image
# builds with CXXFLAGS="-std=c++17 -O3" so the binary runs on any x86-64 CPU.

FROM ubuntu:20.04

ARG MAKE_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake pkg-config ccache git ca-certificates \
        zlib1g-dev libomp-dev libyaml-cpp-dev libhdf5-dev libgtest-dev liblz4-dev \
        liblog4cxx-dev libeigen3-dev \
        python3 python3-pip python3-dev python3-wheel \
        libegl1 libgl1 libgl1-mesa-dri libglu1-mesa libglib2.0-0 xvfb xauth \
    && rm -rf /var/lib/apt/lists/*

# Python side: only used to turn the Blender meshes into ESDF voxel maps (python/map.py)
RUN python3 -m pip install --upgrade "pip<24" \
    && python3 -m pip install "numpy==1.22.4" "scipy==1.8.1" "scikit-learn==1.0.2" \
        "scikit-image==0.19.3" "trimesh==3.9.43" "matplotlib==3.5.2" \
        "pyopengl==3.1.0" "pyglet==1.5.27" "pyrender==0.1.45" "networkx==2.6.3" "pyyaml==6.0" \
    && python3 -m pip install --no-deps "mesh-to-sdf==0.0.14"
# mesh-to-sdf 0.0.14 depends on the retired "sklearn" PyPI name: its real dependencies are installed
# above (scikit-learn, scikit-image, trimesh, pyrender) and the package itself with --no-deps.

WORKDIR /opt/sb_planner
COPY Makefile LICENSE README.md sst.yaml drone.yaml ./
COPY Mk Mk
COPY include include
COPY src src
COPY lib lib

# The submodules (lib/cnpy, lib/flann) are empty in a plain clone: fetch them at the commits
# recorded by the repository, then build them like `make dependencies` does (but with MAKE_JOBS).
RUN rm -rf lib/cnpy lib/flann \
    && git clone https://github.com/rogersce/cnpy.git lib/cnpy \
    && git -C lib/cnpy checkout 4e8810b1a8637695171ed346ce68f6984e585ef4 \
    && git clone https://github.com/penickar/flann.git lib/flann \
    && git -C lib/flann checkout 6e297f0118e961c7f5afe41b9b4eae1a78cd3fe1 \
    && cmake -S lib/cnpy -B lib/cnpy/build -DCMAKE_INSTALL_PREFIX="$PWD/lib/cnpy/install" \
    && cmake --build lib/cnpy/build -j"${MAKE_JOBS}" --target install \
    && cmake -S lib/flann -B lib/flann/build -DCMAKE_INSTALL_PREFIX="$PWD/lib/flann/install" \
        -DBUILD_PYTHON_BINDINGS=OFF -DBUILD_MATLAB_BINDINGS=OFF -DBUILD_EXAMPLES=OFF \
        -DBUILD_TESTS=OFF -DBUILD_DOC=OFF \
    && cmake --build lib/flann/build -j"${MAKE_JOBS}" --target install \
    && rm -rf lib/cnpy/build lib/flann/build

RUN mkdir -p obj && CCACHE_DISABLE=1 make -j"${MAKE_JOBS}" CXXFLAGS="-std=c++17 -O3" \
    && test -x main

COPY python python
COPY blender blender
# ESDF maps (0.05 m voxels) for the Forest (random_columns) and Racing (arena) environments.
# mesh_to_sdf imports pyrender, whose viewer needs a pyglet window at import time: run under Xvfb
# (nothing is rendered: surface_point_method="sample" samples the mesh directly).
RUN cd python \
    && xvfb-run -a python3 -u map.py ../blender/random_columns.obj \
    && xvfb-run -a python3 -u map.py ../blender/arena_track_obstacles_multistory.obj \
    && ls -la ../blender/*.npy

COPY docker docker
RUN chmod +x docker/run_demo.sh \
    && useradd -m -s /bin/bash planner
USER planner
WORKDIR /home/planner

CMD ["/opt/sb_planner/docker/run_demo.sh"]
