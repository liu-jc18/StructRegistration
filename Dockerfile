# StructRegistration (RA-L 2022, "Point cloud registration leveraging structural
# regularity in Manhattan world") - C++ library + headless registration demo.
#
# Build:   docker build -t osrr/liu-jc18__structregistration:demo .
#
# Run the headless demo (registers the 7 bundled room1 scans against the target
# GMM and compares with the ground-truth poses; prints "[demo] RESULT: PASS|FAIL"):
#          docker run --rm osrr/liu-jc18__structregistration:demo
#          docker run --rm osrr/liu-jc18__structregistration:demo docker/run_demo.sh 2.0 0.10 3
#
# Run the upstream demo with its PCL viewer (Linux host with X11; scan from data/euroc.yaml):
#          xhost +local:docker
#          docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#              osrr/liu-jc18__structregistration:demo ./examples/structreg data/euroc.yaml
#
# No GPU is needed (CPU + OpenMP). Ubuntu 18.04 ships PCL 1.8, which still builds with
# the -std=c++11 flag hard-coded in CMakeLists.txt (PCL >= 1.10 needs C++14).

FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libeigen3-dev libpcl-dev libyaml-cpp-dev \
    && rm -rf /var/lib/apt/lists/*

COPY . /structreg
WORKDIR /structreg

# Upstream library + examples/structreg (rebuilt in place, replacing the tracked binary),
# then the headless demo linked against the same library.
# (CMake 3.10 on 18.04 has no -S/-B, hence the mkdir/cd.)
RUN mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release \
    && make -j"$(nproc)" && cd .. \
    && PCL_INC="$(ls -d /usr/include/pcl-*)" \
    && g++ -std=c++11 -O3 -fopenmp -DOPENMP -Iinclude -I/usr/include/eigen3 -I"$PCL_INC" \
           -I/usr/include/vtk-6.3 docker/headless_demo.cpp -o examples/structreg_headless \
           -Llib -lstruct_reg -Wl,-rpath,/structreg/lib \
           -lpcl_io -lpcl_common -lyaml-cpp -lboost_system \
    && rm -rf build

RUN useradd --create-home --uid 1000 structreg
USER structreg

CMD ["/structreg/docker/run_demo.sh"]
