# Pluto swarm platform: GCS (monitoring/gcs) + the Gazebo simulation (sim/sim2real on the firmware SITL in sim/ros, stock
# MagisV2 3.9.1) + the failsafe sims (sim/elq) + swarm / control / localization in one image.
# Linux host: run with docker/run.sh (host network for the drones' router and the phone tethering, X11 for Gazebo/RViz).
#   docker build -t pluto-swarm .        (from the repo root; docker/run.sh build does this)
# Stage 1: the GUI frontend, built from source ( monitoring/gcs/frontend -> dist/ ).
FROM node:20-slim AS gui
WORKDIR /gui
COPY monitoring/gcs/frontend/package.json monitoring/gcs/frontend/package-lock.json ./
RUN npm ci --no-audit --no-fund
COPY monitoring/gcs/frontend/ ./
RUN npm run build

# Stage 2: the platform.
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    PLUTO_ROOT=/opt/pluto \
    PLUTO_GCS_CONFIG=/opt/pluto/docker/gcs_config \
    PLUTO_GCS_DATA=/data/gui \
    ROS_DOMAIN_ID=42

# ROS 2 Humble packages the simulation uses (Gazebo Fortress through ros_gz), plus the tools the flights use
# (adb for the phone, iproute2 for the relay, gcc for the sim library). Full list: requirements.txt.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ros-gz ros-humble-actuator-msgs \
        ros-humble-apriltag-ros ros-humble-apriltag-msgs \
        ros-humble-cv-bridge ros-humble-rqt-image-view ros-humble-rqt-plot \
        ros-humble-tf2-ros ros-humble-rviz2 \
        python3-pip python3-numpy python3-scipy python3-yaml python3-pytest python3-matplotlib \
        python3-colcon-common-extensions \
        build-essential iproute2 iputils-ping procps adb usbutils xdg-utils dfu-util curl \
    && (apt-get install -y --no-install-recommends ros-humble-apriltag-draw || echo "apriltag_draw not in apt: draw:=false") \
    && rm -rf /var/lib/apt/lists/*

# Python packages: into ROS's system python ( the links and the runner import rclpy from the same interpreter ).
COPY requirements.txt /tmp/requirements.txt
RUN python3 -m pip install --no-cache-dir -r /tmp/requirements.txt

WORKDIR /opt/pluto
COPY . /opt/pluto
COPY --from=gui /gui/dist /opt/pluto/monitoring/gcs/frontend/dist

# Build sim/ros once ( install/ at the repo root, as ./build.sh does; magis_sitl = stock 3.9.1 ), the host copy of the onboard
# controller for the sim tests ( sim/elq ), and the Docker GCS config ( config/gcs + this image's paths ).
RUN find . -name "*.sh" -exec sed -i 's/\r$//' {} + \
    && find . -name "*.sh" -exec chmod +x {} + \
    && bash -c "HOME=/tmp ./build.sh" \
    && (bash sim/elq/build_lib.sh || echo "sim/elq library not built ( sim tests skip )") \
    && python3 docker/scripts/make_config.py \
    && mkdir -p /data

EXPOSE 8000
ENTRYPOINT ["/opt/pluto/docker/scripts/entrypoint.sh"]
CMD ["gui"]
