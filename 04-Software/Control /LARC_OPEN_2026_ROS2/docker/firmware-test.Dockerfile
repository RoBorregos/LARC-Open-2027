# Host-side firmware unit tests (PlatformIO native env + Unity) for machines without a host g++.
#   docker build -f docker/firmware-test.Dockerfile -t larc-fw-test .
#   docker run --rm larc-fw-test
FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends g++ && rm -rf /var/lib/apt/lists/* \
 && pip install --no-cache-dir "platformio==6.1.*" numpy
WORKDIR /repo
COPY firmware /repo/firmware
COPY tools/gen_golden.py /repo/tools/gen_golden.py
COPY ros2_ws/src/larc_core/larc_core/protocol.py ros2_ws/src/larc_core/larc_core/kinematics.py \
     /repo/ros2_ws/src/larc_core/larc_core/
RUN touch /repo/ros2_ws/src/larc_core/larc_core/__init__.py && rm -rf /repo/firmware/.pio
# golden.h must match the Python protocol it was generated from, then the native tests run
CMD ["sh", "-c", "python tools/gen_golden.py --check && cd firmware && pio test -e native"]
