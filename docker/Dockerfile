# syntax=docker/dockerfile:1
# offline_slam のイメージ。ビルドの文脈はリポジトリの直下（docker-compose.yml の build.context: ..）。
# 動かすときはネットワークなし（network_mode: none）。ビルドのときだけ apt と GitHub に取りに行く。
FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# ---------- 依存（PCL・g2o・yaml-cpp・rosbag2 の sqlite3・gtest） ----------
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
    libpcl-dev \
    libyaml-cpp-dev \
    ros-humble-pcl-conversions \
    ros-humble-libg2o \
    ros-humble-rosbag2-cpp \
    ros-humble-rosbag2-storage-default-plugins \
    ros-humble-sensor-msgs \
    ros-humble-geometry-msgs \
    ros-humble-ament-cmake-gtest && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

# ---------- ndt_omp_ros2（lidarslam_ros2 のサブモジュールと同じコミット） ----------
# このコミットは今のどのブランチにも無い（clone では取れない）ので、SHA を指定して fetch する
ARG NDT_OMP_COMMIT=41bdfba539bb4fe8becd4bc6cf9cd5e5ad35dab1
RUN mkdir -p /ws/src/ndt_omp_ros2 && cd /ws/src/ndt_omp_ros2 && \
    git init -q && \
    git remote add origin https://github.com/rsasaki0109/ndt_omp_ros2.git && \
    git fetch -q --depth 1 origin ${NDT_OMP_COMMIT} && \
    git checkout -q FETCH_HEAD && \
    rm -rf .git && \
    cd /ws && source /opt/ros/humble/setup.bash && \
    colcon build --packages-select ndt_omp_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release

# ---------- offline_slam（ビルドして gtest を通す。通らなければイメージを作らない） ----------
COPY src/offline_slam /ws/src/offline_slam
RUN cd /ws && source /opt/ros/humble/setup.bash && \
    colcon build --packages-select offline_slam --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    colcon test --packages-select offline_slam --event-handlers console_direct+ && \
    colcon test-result --verbose --test-result-base build/offline_slam

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["offline_slam"]
