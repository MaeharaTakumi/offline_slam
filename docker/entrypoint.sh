#!/bin/bash
# ROS の環境を読み込んでから、引数のコマンドを実行する（ノードは使わない。rosbag2 と型のライブラリのため）
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
exec "$@"
