#!/bin/bash
# 第 1 题：sh start_vision.sh
# 第 2 题：sh start_vision.sh 2
# 先开传感器、定位和 px4ctrl，飞机停在 H 点。小车发车后自动起飞。
if [ -f "$HOME/real_drone_400/devel/setup.bash" ]; then
  . "$HOME/real_drone_400/devel/setup.bash"
elif [ -f /home/reallab/real_drone_400/devel/setup.bash ]; then
  . /home/reallab/real_drone_400/devel/setup.bash
elif [ -f "$HOME/桌面/REAL_DRONE_400-main/devel/setup.bash" ]; then
  . "$HOME/桌面/REAL_DRONE_400-main/devel/setup.bash"
else
  echo "找不到 devel/setup.bash"
  exit 1
fi

mission=1
if [ -n "$1" ]; then
  mission=$1
fi
roslaunch uav_vision vision_drone.launch mission:="$mission"
