# LARC OPEN 2026 ROS 2 stack: nodes + MuJoCo headless sim + AI detector (ONNX Runtime) + WebUI.
#
#   docker compose build
#   docker compose up sim                 # full stack, WebUI on http://localhost:8080
#   docker compose run --rm e2e           # one-command end-to-end check (exit code + report)
#   docker compose run --rm test          # colcon test (unit tests of every package)
#
# ROS_DISTRO=humble also builds (Ubuntu 22.04 / Python 3.10): docker compose build --build-arg ROS_DISTRO=humble
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base

ARG ROS_DISTRO
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    MUJOCO_GL=osmesa \
    PYOPENGL_PLATFORM=osmesa

# OSMesa (CPU) + EGL (GPU, with the NVIDIA runtime) for headless MuJoCo rendering
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-yaml python3-pytest python3-numpy \
        libosmesa6 libegl1 libgl1 libglx-mesa0 libgles2 \
        ros-${ROS_DISTRO}-xacro ros-${ROS_DISTRO}-robot-state-publisher \
        ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-rosgraph-msgs \
        curl \
    && rm -rf /var/lib/apt/lists/*

# Python deps not packaged by ROS. numpy stays at the distro version (rclpy / message arrays use it).
COPY docker/requirements.txt /tmp/requirements.txt
# numpy stays pinned to the Debian/ROS build: the ROS message extensions are compiled against numpy 1.x
# and do not load under numpy 2, so pip must pick wheels (mujoco, opencv, onnxruntime) that accept it.
RUN python3 -c "import numpy; print('numpy==' + numpy.__version__)" > /tmp/constraints.txt \
    && python3 -m pip install -c /tmp/constraints.txt -r /tmp/requirements.txt \
    && python3 -c "import mujoco, onnxruntime, cv2, fastapi; print('mujoco', mujoco.__version__, 'ort', onnxruntime.__version__)"

WORKDIR /ws
COPY ros2_ws/src /ws/src
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --symlink-install --event-handlers console_cohesion- \
    && rm -rf build/*/build log

COPY docker/entrypoint.sh docker/e2e.sh /usr/local/bin/
RUN chmod +x /usr/local/bin/entrypoint.sh /usr/local/bin/e2e.sh \
    && echo ". /opt/ros/${ROS_DISTRO}/setup.bash && . /ws/install/setup.bash" >> /root/.bashrc

EXPOSE 8080
HEALTHCHECK --interval=10s --timeout=3s --start-period=60s --retries=3 \
    CMD curl -fs http://127.0.0.1:8080/api/health || exit 1
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["ros2", "launch", "larc_bringup", "sim.launch.py", "detector:=ai", "backend:=onnx"]
