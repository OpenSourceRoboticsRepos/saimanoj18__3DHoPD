# 3DHoPD: A Fast Low-Dimensional 3-D Descriptor (Prakhya et al., RA-L 2017) -- replication image.
#
# Ubuntu 16.04 ships PCL 1.7.2 (the exact version the upstream CMakeLists asks for), so no PCL build is needed.
# CPU only. Headless: the upstream binaries end in a PCLVisualizer loop; the demo runs them under Xvfb
# with a timeout, then runs a headless evaluation driver (docker/eval_3dhopd.cpp).
#
# Build:   docker build --progress=plain -t osrr/saimanoj18__3dhopd:demo .
# Run:     docker run --rm --name osrr_3dhopd osrr/saimanoj18__3dhopd:demo
#          docker run --rm -e SKIP_UPSTREAM=1 osrr/saimanoj18__3dhopd:demo        # only the evaluation table
#          docker run --rm -e TAU=0.01 osrr/saimanoj18__3dhopd:demo               # stricter correctness threshold
#          docker run --rm -v /my/pcds:/d osrr/saimanoj18__3dhopd:demo /3DHoPD/docker/build/eval_3dhopd /d
# Interactive viewer (X11 host):
#          xhost +local:docker && docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#              -w /3DHoPD/build osrr/saimanoj18__3dhopd:demo ./3DHoPD
FROM ubuntu:16.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libpcl-dev libproj-dev xvfb xauth libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/* \
    # xenial's PCLConfig/VTK6 references /usr/lib/libvtkproj4.so which is not shipped
    && ln -sf /usr/lib/x86_64-linux-gnu/libvtkCommonCore-6.2.so /usr/lib/libvtkproj4.so

COPY . /3DHoPD
WORKDIR /3DHoPD
# Upstream build, unchanged (its hard-coded PCL_DIR does not exist; we point cmake at the system PCL).
RUN mkdir -p build && cd build \
    && cmake -DPCL_DIR=/usr/lib/x86_64-linux-gnu/cmake/pcl .. \
    && make -j"$(nproc)" \
    && mkdir -p /3DHoPD/docker/build && cd /3DHoPD/docker/build \
    && cmake .. && make -j"$(nproc)"

CMD ["/3DHoPD/docker/run_demo.sh"]
