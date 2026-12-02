#!/bin/bash
set -e

# Docker creates the workspace parents as root when mounting the checkout.
sudo chown user:user ~/test_ws ~/test_ws/src
# pip's editable install writes egg-info into the mounted checkout, which on CI
# belongs to the runner's UID.
sudo chown -R user:user ~/test_ws/src/xbot2_py_bridge/python

source ~/env/bin/activate
export HHCM_FOREST_CLONE_DEFAULT_PROTO=https
export PYTHONUNBUFFERED=1

cd ~/test_ws
forest init
source /opt/ros/"${ROS_DISTRO}"/setup.bash
if [ -f /opt/xbot/setup.sh ]; then
    source /opt/xbot/setup.sh
fi
source setup.bash

if [ ! -d recipes/multidof_recipes ]; then
    forest add-recipes https://github.com/advrhumanoids/multidof_recipes.git -t ros2
fi

# The mounted checkout may belong to a different UID on the host.
git config --global --add safe.directory "$HOME/test_ws/src/xbot2_py_bridge"
forest grow nlohmann_json --verbose --clone-depth 1 -j "${FOREST_JOBS:-1}"
# Use the image's bundled XBot2; never fetch or build it from source.
forest grow xbot2_py_bridge --no-deps --verbose --clone-depth 1 -j "${FOREST_JOBS:-1}"
